/*
 * teleop_planner.cpp -- online Cartesian reference generator for Omega7 / LWR.
 * Simulation prototype, NOT a safety-rated controller.
 * Input target is TCP; measured feedback is flange, both in lwr_base_link.
 * Planning is performed at the calibrated gripper TCP; output is TCP PoseStamped or legacy flange PoseRPY.
 * Default: Fast profile, preview only. Explicit publish_robot_commands=true
 * enables command output. Free mode is an opt-in simulation-only direct pose
 * reference; it does not certify target feasibility or physical stopping.
 * Free command output additionally requires confirm_gazebo_only=true.
 * Run only one command source for the inverse kinematics controller.
 *
 * INPUTS:
 *   /teleop/target_tcp_pose                         PoseStamped (desired TCP)
 *   /teleop/enabled, /teleop/clutch             Bool (independent heartbeats)
 *   /cartesian_position/pose/end_effector      PoseRPYStamped (actual flange)
 *   /lwr/joint_states                          JointState (q and q_dot)
 * OUTPUTS:
 *   /teleop/planner_pose, /teleop/planner_tcp_pose   PoseStamped
 *   /teleop/planner_active, /teleop/planner_fault    Bool
 *   /lwr/one_task_inverse_kinematics/command        PoseRPY (opt-in only)
 *
 * FRAME CONVENTION: T_AB maps coordinates expressed in B into A.
 *   B = robot base; F = flange; G = calibrated gripper TCP.
 *   T_BG = T_BF * T_FG; T_BF = T_BG * inverse(T_FG).
 * All linear quantities are in SI metres; angles are in radians.
 * Planning limits constrain the reference, not guaranteed physical motion.
 * DLS is a local prediction, not the actual downstream IK controller.
 *
 * DEFAULT CONFIGURATION (installed package share/config):
 *   robot_description.yaml   -- existing robot URDF, supplied by the user
 *   teleop_planner.yaml      -- gains, limits, calibration, preview mode
 * Both are loaded automatically by main(); explicit ROS arguments follow
 * the default files, allowing normal launch-time parameter overrides.
 */
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>  // Locate installed YAML files.
#include <fstream>                                                // Check parameter files before startup.
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <lwr_controllers/msg/pose_rpy.hpp>
#include <lwr_controllers/msg/pose_rpy_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <urdf/model.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

class TeleopPlanner : public rclcpp::Node
{
    // =============================================================
    // 1. Type aliases and state-machine definition
    // =============================================================
    // A monotonic clock is used for watchdogs and elapsed time. ROS time
    // (which may pause or jump in Gazebo) is used only for message stamps.
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    // Fixed-size Eigen types: Cartesian vectors have 3 or 6 components;
    // the LWR has 7 joints, and its geometric Jacobian is 6 x 7.
    // Pose is a rigid-body transform, containing both translation and rotation.
    using V3 = Eigen::Vector3d;
    using V6 = Eigen::Matrix<double,6,1>;
    using V7 = Eigen::Matrix<double,7,1>;
    using M67 = Eigen::Matrix<double,6,7>;
    using Pose = Eigen::Isometry3d;
    using Bool = std_msgs::msg::Bool;
    using Target = geometry_msgs::msg::PoseStamped;
    using Feedback = lwr_controllers::msg::PoseRPYStamped;
    using Command = lwr_controllers::msg::PoseRPY;
    using Joint = sensor_msgs::msg::JointState;
    // IDLE: wait for feedback and a fresh release/press handshake.
    // ACTIVE: follow the streamed target (Fast: bounded online; Free: direct).
    // STOPPING: discard the old goal and ramp reference velocity to zero.
    // HOLD: keep the final reference after stopping.
    // FAULT: latch a fault, attempt a measured-pose hold if feedback exists.
    // Recovery requires a released pedal, valid feedback and a new press.
    enum class State { IDLE, ACTIVE, STOPPING, HOLD, FAULT };
public:
    TeleopPlanner() : Node("teleop_planner")
    {
        // =========================================================
        // 2. Load and validate startup parameters
        // =========================================================
        // Values in declare_parameter are fallback defaults; the YAML files
        // loaded by main() supply parameter overrides at startup.
        // Parameters are read once here, not dynamically applied at runtime.
        frequency_ = positive("planning_frequency",100.0);
        if (frequency_ > 500.0 || frequency_ < 10.0) throw std::runtime_error("Unsupported planning frequency");
        // Proportional gains (1/s) turn position/orientation errors into
        // desired velocities. They do not replace the downstream IK gains.
        kp_ = positive("position_gain",8.0); kr_ = positive("orientation_gain",8.0);
        // Limits are on TCP linear/angular velocity norms, not individual axes.
        vmax_ = positive("max_linear_velocity",0.2); wmax_ = positive("max_angular_velocity",0.5);
        // Acceleration limits constrain changes in the reference velocities.
        amax_ = positive("max_linear_acceleration",0.3); alphamax_ = positive("max_angular_acceleration",2.0);
        stop_a_=positive("stop_linear_acceleration",0.8);
        stop_alpha_=positive("stop_angular_acceleration",3.0);
        if(stop_a_>1.0||stop_alpha_>4.0) throw std::runtime_error("Unsupported experimental stop acceleration");
        // Deadbands stop commanding motion for very small reference errors.
        ptol_ = positive("position_tolerance",0.005); rtol_ = positive("orientation_tolerance",0.02);
        // Maximum age of received input messages (seconds).
        timeout_ = positive("communication_timeout",0.2);
        // Half-width of a fixed Cartesian cube in the base frame, centred
        // on the first valid flange feedback. This is not a collision model.
        radius_ = positive("workspace_radius",1.5);
        // Maximum allowed flange tracking error in metres and radians.
        max_pe_ = positive("max_position_error",0.2); max_re_ = positive("max_orientation_error",1.0);
        // FK consistency tolerances: compare measured flange pose to URDF FK.
        fk_pe_ = positive("fk_position_tolerance",0.01); fk_re_ = positive("fk_orientation_tolerance",0.05);
        // Shrink the URDF joint position range by a margin on both sides.
        margin_ = positive("joint_limit_margin",0.174532925);
        joint_speed_cap_ = positive("max_joint_velocity",1.0);
        // Short prediction horizon for a local joint-limit extrapolation.
        prediction_horizon_ = positive("prediction_horizon",0.2);
        // SVD warning and critical thresholds; damping grows near singularity.
        sigma_warn_ = positive("sigma_warning",0.1); sigma_critical_ = positive("sigma_critical",0.01);
        lambda_min_ = positive("lambda_min",0.01); lambda_max_ = positive("lambda_max",0.3);
        if (sigma_critical_ >= sigma_warn_ || lambda_min_ > lambda_max_) throw std::runtime_error("Invalid SVD settings");
        root_ = declare_parameter<std::string>("root_name","lwr_base_link");
        tip_ = declare_parameter<std::string>("tip_name","lwr_7_link");
        // Preview mode is the default: no downstream motion publisher exists.
        // Explicit opt-in is intended only for controlled Gazebo testing.
        send_commands_ = declare_parameter<bool>("publish_robot_commands",false);
        const auto backend=declare_parameter<std::string>("controller_backend","tcp");
        if(backend!="tcp" && backend!="flange") throw std::runtime_error("Invalid controller_backend");
        tcp_backend_=backend=="tcp";
        // Fast remains the default. Free publishes the mapped TCP target after conversion to flange
        // without active-motion interpolation, while keeping the state machine.
        // Operator confirmation and ROS simulation time are only configuration
        // guards; physically isolate the simulator from all hardware endpoints.
        free_mode_ = declare_parameter<bool>("free_mode",false);
        const bool gazebo_confirmed = declare_parameter<bool>("confirm_gazebo_only",false);
        if (free_mode_ && !get_parameter("use_sim_time").as_bool())
            throw std::runtime_error("Free mode requires use_sim_time=true");
        const auto deployment=declare_parameter<std::string>("deployment_mode","simulation");
        const bool authorized=declare_parameter<bool>("hardware_motion_enabled",false);
        if(deployment!="simulation"&&deployment!="hardware") throw std::runtime_error("Invalid deployment_mode");
        hardware_mode_=deployment=="hardware";
        if(hardware_mode_ && get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Hardware requires system time");
        if(hardware_mode_ && (free_mode_||!tcp_backend_||(send_commands_&&!authorized))) throw std::runtime_error("Hardware profile requires Fast TCP and reviewed motion configuration");
        if(send_commands_&&!hardware_mode_&&!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Simulation command output requires simulation time");
        if (free_mode_ && send_commands_ && !gazebo_confirmed)
            throw std::runtime_error("Free command output requires confirm_gazebo_only=true");
        // CAD-derived flange-to-gripper transformation for this Gazebo tool.
        // The translation is expressed in the flange frame. The rotation
        // matrix is stored row-major in YAML (9 scalar entries).
        const auto offset = declare_parameter<std::vector<double>>("tcp_translation",hardware_mode_?std::vector<double>{}:std::vector<double>{0.0,-0.4115,0.098});
        const auto rot = declare_parameter<std::vector<double>>("tcp_rotation_matrix",hardware_mode_?std::vector<double>{}:std::vector<double>{0.,-1.,0.,0.,0.,-1.,1.,0.,0.});
        if (offset.size()!=3 || rot.size()!=9) throw std::runtime_error("Invalid TCP parameter dimensions");
        for(int i=0;i<3;++i) { T_FG_.translation()(i)=offset[i]; for(int j=0;j<3;++j) T_FG_.linear()(i,j)=rot[3*i+j]; }
        // Reject non-finite transforms, non-orthonormal rotations and
        // reflections (determinant -1). Only proper SO(3) rotations are valid.
        if (!T_FG_.matrix().allFinite() || !(T_FG_.linear().transpose()*T_FG_.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-8) || std::abs(T_FG_.linear().determinant()-1)>1e-8)
            throw std::runtime_error("TCP transform is not a valid rigid transform");
        // Build KDL solvers before creating ROS interfaces. Missing or invalid
        // robot_description is fatal: never guess joint limits or geometry.
        initKinematics(declare_parameter<std::string>("robot_description",""));
        // =========================================================
        // 3. ROS 2 interfaces
        // =========================================================
        // Depth one for streamed goals/signals: keep the latest queued sample.
        // The two Boolean signals are independent; both must be fresh and true
        // before tracking begins. SensorDataQoS accepts best-effort feedback.
        target_sub_=create_subscription<Target>("/teleop/target_tcp_pose",1,[this](Target::SharedPtr m){targetCallback(*m);});
        enable_sub_=create_subscription<Bool>("/teleop/enabled",1,[this](Bool::SharedPtr m){signalCallback(m->data,false);});
        clutch_sub_=create_subscription<Bool>("/teleop/clutch",1,[this](Bool::SharedPtr m){signalCallback(m->data,true);});
        pose_sub_=create_subscription<Feedback>("/cartesian_position/pose/end_effector",rclcpp::SensorDataQoS(),[this](Feedback::SharedPtr m){poseCallback(*m);});
        joint_sub_=create_subscription<Joint>("/lwr/joint_states",rclcpp::SensorDataQoS(),[this](Joint::SharedPtr m){jointCallback(*m);});
        // Create the actual robot-command publisher only when explicitly enabled.
        // Preview and state topics are always available for diagnosis.
        if(send_commands_) {
            if(tcp_backend_) tcp_command_pub_=create_publisher<Target>("/lwr/tcp_inverse_kinematics/command",1);
            else command_pub_=create_publisher<Command>("/lwr/one_task_inverse_kinematics/command",1);
        }
        preview_pub_=create_publisher<Target>("/teleop/planner_pose",1);
        tcp_pub_=create_publisher<Target>("/teleop/planner_tcp_pose",1);
        active_pub_=create_publisher<Bool>("/teleop/planner_active",1);
        fault_pub_=create_publisher<Bool>("/teleop/planner_fault",1);
        // Single-threaded rclcpp::spin serializes timer and subscriber callbacks.
        // The wall timer drives planning even when the target stream pauses.
        timer_=create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0/frequency_)),[this]{tick();});
        RCLCPP_INFO(get_logger(),"Planner profile: %s",free_mode_?"FREE / DIRECT (Gazebo only)":"FAST / ONLINE");
        RCLCPP_INFO(get_logger(),"Planner started: %.1f Hz, %s. Release pedal before enabling.",frequency_,send_commands_?"COMMAND OUTPUT (check deployment profile)":"PREVIEW ONLY");
    }
private:
    // =============================================================
    // 4. ROS handles, configuration and persistent planner state
    // =============================================================
    rclcpp::Subscription<Target>::SharedPtr target_sub_;
    rclcpp::Subscription<Bool>::SharedPtr enable_sub_,clutch_sub_;
    rclcpp::Subscription<Feedback>::SharedPtr pose_sub_;
    rclcpp::Subscription<Joint>::SharedPtr joint_sub_;
    rclcpp::Publisher<Command>::SharedPtr command_pub_;
    rclcpp::Publisher<Target>::SharedPtr preview_pub_,tcp_pub_,tcp_command_pub_;
    bool tcp_backend_=true;
    rclcpp::Publisher<Bool>::SharedPtr active_pub_,fault_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    // Startup configuration (SI units). Abbreviations:
    // kp/kr = translation/rotation gains; vmax/wmax = speed caps;
    // amax/alphamax = acceleration caps; ptol/rtol = tracking deadbands;
    // max_pe/max_re = maximum flange error; fk_pe/fk_re = FK tolerances.
    Time fault_entered_{};
    double stop_a_=0.8,stop_alpha_=3.0;
    double frequency_,kp_,kr_,vmax_,wmax_,amax_,alphamax_,ptol_,rtol_,timeout_,radius_,max_pe_,max_re_,fk_pe_,fk_re_,margin_,joint_speed_cap_,prediction_horizon_,sigma_warn_,sigma_critical_,lambda_min_,lambda_max_;
    std::string root_,tip_;
    bool send_commands_=false;
    bool hardware_mode_=false;
    bool free_mode_=false;
    // Defer initialization of direct-mode braking until the next timer tick,
    // where fresh FK/Jacobian and joint velocity feedback are available.
    bool free_stop_pending_=false;
    bool free_target_rejected_=false; // Latch only the hold reference, not a fault.
    State state_=State::IDLE;
    // Validity flags are separate from signal values: false can be a valid
    // heartbeat, while an unseen signal must never enable motion.
    bool pose_ok_=false,joint_ok_=false,target_ok_=false,enable_seen_=false,clutch_seen_=false;
    // Activation handshake: observe a release and a low enable signal,
    // then a fresh rising clutch edge before accepting a new goal.
    bool enabled_=false,pressed_=false,release_seen_=false,enable_low_seen_=false,armed_=false;
    // Initialization latches. FK is checked each cycle but logged once.
    bool workspace_set_=false,reference_set_=false,fault_hold_set_=false,fk_logged_=false;
    // Receive times (not message header stamps). arm_time_ marks the most
    // recent accepted pedal edge; last_tick_ measures planner scheduling.
    Time pose_time_{},joint_time_{},target_time_{},enable_time_{},clutch_time_{},arm_time_{},last_tick_{};
    // T_FG_: fixed calibration. actual_, fk_, fault_hold_ are flange transforms.
    // target_ and reference_ are TCP transforms in the base frame.
    // Keeping these conventions distinct prevents applying the offset twice.
    Pose T_FG_=Pose::Identity(),actual_=Pose::Identity(),target_=Pose::Identity(),reference_=Pose::Identity(),fault_hold_=Pose::Identity(),fk_=Pose::Identity();
    // Reference TCP linear/angular velocities expressed in base axes.
    // center_ is the fixed flange workspace centre, not the clutch reference.
    V3 v_=V3::Zero(),w_=V3::Zero(),center_=V3::Zero();
    // KDL chain and solvers share the URDF joint order. q_/qd_ contain
    // measured joint angles and velocities; lo_/hi_ are soft limits.
    // speed_ is the smaller of the configured and URDF joint velocity caps.
    KDL::Chain chain_;
    KDL::JntArray kq_{7}; KDL::Jacobian kj_{7};
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
    std::vector<std::string> names_;
    V7 q_=V7::Zero(),qd_=V7::Zero(),lo_=V7::Zero(),hi_=V7::Zero(),speed_=V7::Zero();
    // Keep the original URDF limits separately from the conservative Fast
    // margins. Free never treats a measured hard-limit violation as a warning.
    V7 hard_lo_=V7::Zero(),hard_hi_=V7::Zero(),hard_speed_=V7::Zero();
    // Flange geometric Jacobian [linear; angular], its damped pseudoinverse,
    // smallest singular value and current damping coefficient.
    M67 J_=M67::Zero(); Eigen::Matrix<double,7,6> pinv_=Eigen::Matrix<double,7,6>::Zero();
    double sigma_=0,lambda_=0;

    // =============================================================
    // 5. Parameter, watchdog and mathematical helpers
    // =============================================================
    // Read a positive finite scalar, rejecting invalid startup overrides.
    double positive(const std::string& n, double d)
    {
        double x = declare_parameter<double>(n, d);
        if (!std::isfinite(x) || x <= 0)
            throw std::runtime_error("Invalid parameter: " + n);
        return x;
    }
    // Receive-time watchdog: detects missing messages but cannot detect a
    // malfunctioning driver that keeps republishing stale measurements.
    bool fresh(bool ok,Time t) const { return ok && std::chrono::duration<double>(Clock::now()-t).count()<timeout_; }
    bool feedbackReady() const { return fresh(pose_ok_,pose_time_)&&fresh(joint_ok_,joint_time_); }
    bool signalsReady() const { return fresh(enable_seen_,enable_time_)&&fresh(clutch_seen_,clutch_time_); }
    // ZYX Euler convention: R = Rz(yaw) * Ry(pitch) * Rx(roll).
    // Use RPY only at the legacy interface, not for trajectory integration.
    static Eigen::Matrix3d rpy(double r,double p,double y) { return (Eigen::AngleAxisd(y,V3::UnitZ())*Eigen::AngleAxisd(p,V3::UnitY())*Eigen::AngleAxisd(r,V3::UnitX())).toRotationMatrix(); }
    // SO(3) logarithm as a rotation vector (axis times angle, radians).
    // R_desired * R_current^T yields an error expressed in base axes.
    static V3 logR(const Eigen::Matrix3d& R) { Eigen::AngleAxisd aa(R); return aa.axis()*aa.angle(); }
    // SO(3) exponential: turn an angular displacement vector into a rotation.
    // A small-angle guard avoids normalizing a zero vector.
    static Eigen::Matrix3d expR(const V3& x) { double a=x.norm(); if(a<1e-12)return Eigen::Matrix3d::Identity(); return Eigen::AngleAxisd(a,x/a).toRotationMatrix(); }
    // Clamp a vector magnitude while preserving its direction.
    static V3 clampNorm(const V3& x,double max) { double n=x.norm(); if(n>max)return x*(max/n); return x; }
    // Move the previous velocity toward the desired velocity by at most
    // acceleration_limit * dt in Euclidean norm.
    static V3 approach(const V3& x,const V3& goal,double step) { return x+clampNorm(goal-x,step); }
    // Proportional velocity with a speed cap and a braking-distance cap:
    //   speed <= sqrt(2 * acceleration * max(0, distance - tolerance)).
    // This is a local stopping heuristic, not a proof of zero overshoot for
    // a moving 3D goal or a guarantee of physical stopping distance.
    static V3 desiredVelocity(const V3& error,double gain,double speed,double accel,double tol)
    {
        double d = error.norm();
        if (d <= tol) return V3::Zero();
        const double braking_speed = std::sqrt(2 * accel * std::max(0.0, d - tol));
        return clampNorm(gain * error, std::min(speed, braking_speed));
    }

    // =============================================================
    // 6. URDF and KDL initialization
    // =============================================================
    // Parse robot_description, extract the 7-joint base-to-flange chain,
    // obtain joint names in chain order and derive soft limits from URDF.
    void initKinematics(const std::string& xml)
    {
        // The FRI URDF and operating envelope are supplied by the hardware profile.
        const bool real_model = (xml.find("lwr_hw/LWRSystemHardware") != std::string::npos || xml.find("lwr_hw/LWRHWFRI") != std::string::npos);
        const bool gazebo_model = xml.find("lwr_hw/LWRHWGazebo") != std::string::npos;
        if(hardware_mode_ && (!real_model || gazebo_model))
            throw std::runtime_error("Hardware profile requires the expanded FRI URDF");
        if(!hardware_mode_ && real_model)
            throw std::runtime_error("Simulation profile cannot use FRI robot_description");
        const auto op_lo=declare_parameter<std::vector<double>>("joint_lower_limits",std::vector<double>{});
        const auto op_hi=declare_parameter<std::vector<double>>("joint_upper_limits",std::vector<double>{});
        if(hardware_mode_&&(op_lo.size()!=7||op_hi.size()!=7))throw std::runtime_error("Missing hardware joint envelope");
        urdf::Model model; KDL::Tree tree;
        if(xml.empty()||!model.initString(xml)||!kdl_parser::treeFromString(xml,tree)||!tree.getChain(root_,tip_,chain_)||chain_.getNrOfJoints()!=7)
            throw std::runtime_error("Invalid robot_description or KDL chain; provide the correct URDF");
        // Fixed segments do not consume a joint index. Never assume that
        // /joint_states lists joints in the same order as the KDL chain.
        for(unsigned i=0;i<chain_.getNrOfSegments();++i) {
            const auto& j=chain_.getSegment(i).getJoint(); if(j.getType()==KDL::Joint::None)continue;
            const auto name=j.getName(); auto u=model.getJoint(name); const auto k=names_.size();
            if(!u||!u->limits||u->type!=urdf::Joint::REVOLUTE||k>=7)throw std::runtime_error("Invalid joint: "+name);
            // Preserve KDL order. Apply the same position margin on each side;
            // use the more conservative joint velocity limit.
            names_.push_back(name);
            hard_lo_(k)=u->limits->lower; hard_hi_(k)=u->limits->upper;
            hard_speed_(k)=u->limits->velocity;
            if(hardware_mode_) {
                if(name!=std::vector<std::string>{"lwr_a1_joint","lwr_a2_joint","lwr_e1_joint","lwr_a3_joint","lwr_a4_joint","lwr_a5_joint","lwr_a6_joint"}[k]||!std::isfinite(op_lo[k])||!std::isfinite(op_hi[k])||op_lo[k]<hard_lo_(k)||op_hi[k]>hard_hi_(k)) throw std::runtime_error("Invalid hardware joint envelope/order");
                hard_lo_(k)=op_lo[k];hard_hi_(k)=op_hi[k];
            }
            lo_(k)=hard_lo_(k)+margin_; hi_(k)=hard_hi_(k)-margin_;
            speed_(k)=std::min(joint_speed_cap_,hard_speed_(k));
            if(!std::isfinite(lo_(k))||!std::isfinite(hi_(k))||!std::isfinite(u->limits->velocity)||lo_(k)>=hi_(k)||speed_(k)<=0)throw std::runtime_error("Invalid limits: "+name);
            RCLCPP_INFO(get_logger(),"KDL joint %s: [%.4f, %.4f], velocity %.4f",name.c_str(),lo_(k),hi_(k),speed_(k));
        }
        if(names_.size()!=7)throw std::runtime_error("Expected 7 movable joints");
        fk_solver_=std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_); jac_solver_=std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    }
    // =============================================================
    // 7. Input callbacks (validate and cache; do not generate commands)
    // =============================================================
    // Actual flange pose, in the robot base frame. Empty frame_id is accepted
    // for the legacy driver; continuous FK checks test this assumption.
    void poseCallback(const Feedback& m)
    {
        const auto& p=m.pose.position; const auto& r=m.pose.orientation;
        V3 pos(p.x,p.y,p.z),angles(r.roll,r.pitch,r.yaw);
        pose_ok_=pos.allFinite()&&angles.allFinite()&&(m.header.frame_id.empty()||m.header.frame_id==root_);
        if(!pose_ok_)return;
        actual_.translation()=pos; actual_.linear()=rpy(r.roll,r.pitch,r.yaw); pose_time_=Clock::now();
    }
    // Desired TCP pose from omega_kuka_mapping. Rotation Lock is already
    // applied upstream, so this node does not need its own keyboard input.
    // Reject a wrong frame, non-finite position or invalid quaternion.
    void targetCallback(const Target& m)
    {
        const auto& p=m.pose.position; const auto& o=m.pose.orientation;
        V3 pos(p.x,p.y,p.z); Eigen::Quaterniond quat(o.w,o.x,o.y,o.z);
        target_ok_=m.header.frame_id==root_&&pos.allFinite()&&quat.coeffs().allFinite()&&std::isfinite(quat.norm())&&quat.norm()>1e-8;
        if(!target_ok_)return;
        target_.translation()=pos; target_.linear()=quat.normalized().toRotationMatrix(); target_time_=Clock::now();
    }
    // Reorder feedback by joint name, because ROS joint order may differ
    // from KDL order. Require both finite position and velocity feedback.
    void jointCallback(const Joint& m)
    {
        joint_ok_=false; V7 p,d;
        for(size_t i=0;i<names_.size();++i) {
            auto it=std::find(m.name.begin(),m.name.end(),names_[i]); if(it==m.name.end())return;
            size_t k=std::distance(m.name.begin(),it);
            if(k>=m.position.size()||k>=m.velocity.size())return;
            p(i)=m.position[k]; d(i)=m.velocity[k];
        }
        if(!p.allFinite()||!d.allFinite())return;
        q_=p; qd_=d; joint_ok_=true; joint_time_=Clock::now();
    }
    // Handle independent clutch and enable heartbeats. A stale signal clears
    // any previous activation handshake. The pedal rising edge arms tracking,
    // but does not immediately publish a motion command.
    void signalCallback(bool value,bool clutch)
    {
        const auto now=Clock::now();
        if(clutch) {
            // Test the old receive time before updating it, otherwise a gap
            // would be hidden by the newly received heartbeat.
            const bool previous=pressed_, valid=fresh(clutch_seen_,clutch_time_);
            pressed_=value; clutch_seen_=true; clutch_time_=now;
            if(!valid){armed_=false;release_seen_=false;enable_low_seen_=false; if(state_==State::ACTIVE||state_==State::STOPPING)enterFault("Clutch heartbeat gap");}
            // Release discards the old goal and initiates controlled braking.
            // A new press must follow a valid release and low enable state.
            if(!value) { release_seen_=true; armed_=false; if(state_==State::ACTIVE)beginStop(); }
            else if(valid&&!previous&&release_seen_&&enable_low_seen_) { armed_=true; arm_time_=now; release_seen_=false; enable_low_seen_=false; }
        } else {
            // A low enable signal also stops tracking, even while the clutch
            // remains pressed (e.g. an upstream safety check has failed).
            const bool valid=fresh(enable_seen_,enable_time_);
            enabled_=value; enable_seen_=true; enable_time_=now;
            if(!valid){armed_=false;release_seen_=false;enable_low_seen_=false; if(state_==State::ACTIVE||state_==State::STOPPING)enterFault("Enable heartbeat gap");}
            if(!value) { if(!pressed_)enable_low_seen_=true; if(state_==State::ACTIVE){armed_=false;beginStop();} }
        }
    }
    // =============================================================
    // 8. Forward kinematics, Jacobian and adaptive DLS
    // =============================================================
    // Recompute from the latest measured joint angles. KDL's tip is the
    // flange, so compare against flange feedback, not against the TCP.
    bool updateKinematics()
    {
        if(!feedbackReady())return false;
        kq_.data=q_; KDL::Frame f;
        if(fk_solver_->JntToCart(kq_,f)<0||jac_solver_->JntToJac(kq_,kj_)<0)return false;
        double x,y,z,w; f.M.GetQuaternion(x,y,z,w);
        fk_.linear()=Eigen::Quaterniond(w,x,y,z).normalized().toRotationMatrix(); fk_.translation()=V3(f.p.x(),f.p.y(),f.p.z());
        // Verify FK position and geodesic orientation errors. This detects
        // some chain, joint-order, frame and robot-description mismatches.
        double pe=(fk_.translation()-actual_.translation()).norm(),re=logR(fk_.linear()*actual_.linear().transpose()).norm();
        if(!std::isfinite(pe)||!std::isfinite(re)||pe>fk_pe_||re>fk_re_) { RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"FK mismatch: %.5f m / %.5f rad",pe,re); return false; }
        if(!fk_logged_){RCLCPP_INFO(get_logger(),"FK verified: %.6f m / %.6f rad",pe,re);fk_logged_=true;}
        J_=kj_.data; if(!J_.allFinite())return false;
        // J = U * S * V^T. For a 6x7 Jacobian there are six singular values;
        // the smallest indicates loss of local Cartesian controllability.
        // Damping grows smoothly as sigma_min falls below sigma_warning.
        Eigen::JacobiSVD<M67> svd(J_,Eigen::ComputeFullU|Eigen::ComputeFullV);
        auto s=svd.singularValues(); sigma_=s(5); if(!s.allFinite())return false;
        double ratio=std::clamp(sigma_/sigma_warn_,0.0,1.0); lambda_=lambda_min_+(lambda_max_-lambda_min_)*std::pow(1-ratio,2);
        // DLS inverse: J# = V * diag(sigma/(sigma^2+lambda^2)) * U^T.
        // Damping bounds amplification near singularities; the critical
        // threshold causes a fault in Fast; Free reports singularity diagnostics.
        V6 d; for(int i=0;i<6;++i)d(i)=s(i)/(s(i)*s(i)+lambda_*lambda_);
        pinv_=svd.matrixV().leftCols<6>()*d.asDiagonal()*svd.matrixU().transpose(); return pinv_.allFinite();
    }
    // =============================================================
    // 9. Measured-state and candidate-command safety checks
    // =============================================================
    // This cube constrains FLANGE position, not the entire arm or tool volume.
    // The workspace centre is captured once and is not reset by the clutch.
    bool inside(const V3& p) const { return p.allFinite()&&(!workspace_set_||((p-center_).array().abs()<=radius_).all()); }
    // Measured joint position/velocity limits, flange workspace and
    // critical singularity check. All must pass before normal planning.
    // URDF limits are the outer measured-state envelope, not a proof of
    // downstream enforcement. The simulator/controller must enforce its own limits.
    bool hardPositionSafe(const V7& q) const
    {
        return q.allFinite() && (q.array()>=hard_lo_.array()).all() &&
               (q.array()<=hard_hi_.array()).all();
    }
    bool hardMeasuredSafe() const
    {
        return hardPositionSafe(q_) && qd_.allFinite() &&
               (qd_.array().abs()<=hard_speed_.array()).all();
    }
    bool measuredSafe()
    {
        const bool soft = sigma_>sigma_critical_ &&
            (q_.array()>=lo_.array()).all() && (q_.array()<=hi_.array()).all() &&
            (qd_.array().abs()<=speed_.array()).all() && inside(actual_.translation());
        if (!free_mode_) {
            // Measured soft-limit proximity is advisory; candidateSafe still
            // enforces soft bounds. Actual hard bounds and critical singularity
            // remain faults, as does leaving the configured flange workspace.
            if (!soft) RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,
                "FAST: measured soft bound; limiting candidate motion");
            return hardMeasuredSafe() && sigma_>sigma_critical_ && inside(actual_.translation());
        }
        if (!soft || sigma_<sigma_warn_)
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,
                "FREE: measured soft bound or singularity warning (sigma_min=%.5f); monitoring only",sigma_);
        return hardMeasuredSafe();
    }
    // Validate the candidate BEFORE committing it to reference_.
    // Convert TCP reference back to flange because the KDL Jacobian and
    // downstream PoseRPY command both describe flange motion.
    bool candidateSafe(const Pose& next_tcp,const Pose& previous_tcp,double dt) const
    {
        const Pose F=next_tcp*T_FG_.inverse(),prev=previous_tcp*T_FG_.inverse();
        if(!F.matrix().allFinite()||!inside(F.translation()))return false;
        // Flange pose error in base axes (translation, rotation vector).
        // Reject excessive planned-to-measured error before linearizing.
        V6 e,twist; e.head<3>()=F.translation()-fk_.translation(); e.tail<3>()=logR(F.linear()*fk_.linear().transpose());
        if(e.head<3>().norm()>max_pe_||e.tail<3>().norm()>max_re_)return false;
        // Estimate the candidate flange twist from two successive references.
        // The tool lever arm is included via the TCP-to-flange conversion.
        twist.head<3>()=(F.translation()-prev.translation())/dt; twist.tail<3>()=logR(F.linear()*prev.linear().transpose())/dt;
        // Local DLS prediction: dq ~= J# * pose_error; qdot ~= J# * twist.
        // Check the candidate joint position, extrapolated commanded position
        // and extrapolated measured motion. This does not model the actual
        // controller's null-space policy or nonlinear future kinematics.
        V7 dq=pinv_*e, qvel=pinv_*twist, qp=q_+dq, qfuture=qp+qvel*prediction_horizon_, measured_future=q_+qd_*prediction_horizon_;
        if(!dq.allFinite()||!qvel.allFinite()||(qvel.array().abs()>speed_.array()).any())return false;
        auto safe=[this](const V7& a){return a.allFinite()&&(a.array()>=lo_.array()).all()&&(a.array()<=hi_.array()).all();};
        return safe(qp)&&safe(qfuture)&&safe(measured_future);
    }
    // Free mode separates numerical validity from advisory DLS predictions.
    // A soft prediction is diagnostic, not a latched fault. A predicted target
    // beyond the URDF position range is rejected without latching, so the
    // operator can move back into a feasible region without cycling the pedal.
    // DLS is only a local approximation, especially for large direct steps.
    enum class FreeCandidate { ACCEPT, REJECT, INVALID };
    FreeCandidate inspectFreeCandidate(const Pose& next_tcp,const Pose& previous_tcp,double dt)
    {
        const Pose F=next_tcp*T_FG_.inverse(), prev=previous_tcp*T_FG_.inverse();
        if (!F.matrix().allFinite() || !prev.matrix().allFinite() ||
            !std::isfinite(dt) || dt<=0.0) return FreeCandidate::INVALID;
        V6 e,twist;
        e.head<3>()=F.translation()-fk_.translation();
        e.tail<3>()=logR(F.linear()*fk_.linear().transpose());
        twist.head<3>()=(F.translation()-prev.translation())/dt;
        twist.tail<3>()=logR(F.linear()*prev.linear().transpose())/dt;
        if (!e.allFinite() || !twist.allFinite()) return FreeCandidate::INVALID;
        const V7 qp=q_+pinv_*e, qvel=pinv_*twist;
        const V7 future=qp+qvel*prediction_horizon_;
        const V7 measured_future=q_+qd_*prediction_horizon_;
        if (!qp.allFinite() || !qvel.allFinite() || !future.allFinite() ||
            !measured_future.allFinite()) return FreeCandidate::INVALID;
        const auto soft_position=[this](const V7& q){
            return (q.array()>=lo_.array()).all() && (q.array()<=hi_.array()).all();
        };
        // The direct-reference derivative can be much larger than the actual
        // robot velocity. Do not mistake this diagnostic for measured speed.
        if (sigma_<sigma_warn_ || !soft_position(qp) || !soft_position(future) ||
            !soft_position(measured_future) || (qvel.array().abs()>speed_.array()).any())
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,
                "FREE: DLS prediction warning (sigma_min=%.5f, predicted max |qdot|=%.3f rad/s); no latch",
                sigma_,qvel.cwiseAbs().maxCoeff());
        if (!hardPositionSafe(qp)) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,
                "FREE: predicted target outside URDF position limits; rejecting target without fault latch");
            return FreeCandidate::REJECT;
        }
        return FreeCandidate::ACCEPT;
    }

    // Initialize normal Free-mode braking from the measured TCP pose and
    // twist, not from a possibly distant direct target or its discontinuous
    // derivative. J*qdot gives the flange twist in base axes. Shift its
    // linear component to the TCP: v_G = v_F + omega cross r_FG_in_base.
    // This resets the reference to measured pose at release; it can introduce
    // a reference discontinuity but avoids chasing the abandoned target.
    bool initializeFreeStop()
    {
        reference_=actual_*T_FG_;
        const V6 flange_twist=J_*qd_;
        w_=flange_twist.tail<3>();
        const V3 lever=actual_.linear()*T_FG_.translation();
        v_=flange_twist.head<3>()+w_.cross(lever);
        free_stop_pending_=false;
        return reference_.matrix().allFinite() && v_.allFinite() && w_.allFinite();
    }

    // =============================================================
    // 10. State transitions and command/status publication
    // =============================================================
    // A normal stop keeps the current reference velocity, then decelerates
    // it in runCycle(). Free initializes braking from measured TCP motion.
    void beginStop()
    {
        if (state_ != State::ACTIVE) return;
        state_ = State::STOPPING;
        // Rebase braking on measured TCP pose/twist rather than the old goal.
        free_stop_pending_ = free_mode_ || tcp_backend_;
        target_ok_=false;
        armed_ = false;
        RCLCPP_INFO(get_logger(), "STOPPING: decelerating reference");
    }
    // Fault handling is distinct from a normal stop: clear the planned
    // velocities and require re-arming. A later cycle may capture a measured
    // hold pose. This is NOT a certified emergency stop or torque disable.
    void enterFault(const char* reason)
    {
        if(state_!=State::FAULT) fault_entered_=Clock::now();
        if(state_!=State::FAULT)RCLCPP_ERROR(get_logger(),"FAULT: %s. Release and re-press after recovery.",reason);
        free_stop_pending_=false;
        state_=State::FAULT; armed_=false; release_seen_=false; enable_low_seen_=false; v_.setZero(); w_.setZero(); fault_hold_set_=false; reference_set_=false;
    }
    // Publish flange and TCP references for monitoring, then optionally
    // convert the flange reference to the existing PoseRPY controller API.
    // Quaternions are normalized for diagnostics. id=0 requests full pose.
    // Euler conversion can still be ill-conditioned near gimbal lock.
    void publishPose(const Pose& F,const Pose& G)
    {
        auto msg=[this](const Pose& P){Target m;m.header.stamp=now();m.header.frame_id=root_;m.pose.position.x=P.translation().x();m.pose.position.y=P.translation().y();m.pose.position.z=P.translation().z();Eigen::Quaterniond q(P.linear());q.normalize();m.pose.orientation.x=q.x();m.pose.orientation.y=q.y();m.pose.orientation.z=q.z();m.pose.orientation.w=q.w();return m;};
        preview_pub_->publish(msg(F));tcp_pub_->publish(msg(G));
        // Generic controller receives ACTIVE, STOPPING and HOLD references.
        // On FAULT stop streaming; the downstream watchdog brakes stale input.
        if(tcp_command_pub_ && state_!=State::FAULT && state_!=State::IDLE)
            tcp_command_pub_->publish(msg(G));
        if(command_pub_) { Command m;m.id=0;m.position.x=F.translation().x();m.position.y=F.translation().y();m.position.z=F.translation().z();const auto& R=F.linear();m.orientation.roll=std::atan2(R(2,1),R(2,2));m.orientation.pitch=std::atan2(-R(2,0),std::hypot(R(2,1),R(2,2)));m.orientation.yaw=std::atan2(R(1,0),R(0,0));command_pub_->publish(m); }
    }
    // ACTIVE indicates goal tracking only, not physical robot motion.
    // STOPPING can still send motion references with ACTIVE=false.
    void publishStatus() { Bool a,f;a.data=state_==State::ACTIVE;f.data=state_==State::FAULT;active_pub_->publish(a);fault_pub_->publish(f); }
    // Always publish status, including when a cycle exits early on a fault.
    void tick() { runCycle(); publishStatus(); }
    // =============================================================
    // 11. Main online planning loop (nominal 100 Hz)
    // =============================================================
    // Order: timing -> exclusive command source -> feedback/FK -> safety ->
    // state machine -> goal velocity -> bounded acceleration -> integration ->
    // predictive safety -> commit and publish.
    void runCycle()
    {
        // Measure wall-clock elapsed time. A long scheduling gap while moving
        // is treated as a fault. Cap integration at the nominal period to
        // avoid a large reference jump following a delayed cycle.
        const auto t=Clock::now(); double dt=last_tick_==Time{}?1.0/frequency_:std::chrono::duration<double>(t-last_tick_).count();last_tick_=t;
        const bool moving=state_==State::ACTIVE||state_==State::STOPPING;
        // ROS graph check is advisory (discovery can lag). Stop competing
        // publishers such as smooth_traj before running command mode.
        if((command_pub_ && count_publishers("/lwr/one_task_inverse_kinematics/command")>1) ||
           (tcp_command_pub_ && count_publishers("/lwr/tcp_inverse_kinematics/command")>1)){
            if(state_!=State::FAULT)enterFault("Multiple command publishers; stop the other command source");
            armed_=false;release_seen_=false;enable_low_seen_=false;
            return; // Do not compete with another motion command source.
        }
        // The rising edge must be followed promptly by a fresh enabled goal.
        if(armed_ && std::chrono::duration<double>(t-arm_time_).count()>timeout_){
            armed_=false;release_seen_=false;enable_low_seen_=false;
            RCLCPP_WARN(get_logger(),"Activation handshake expired; release and press again");
        }
        if(moving&&(!std::isfinite(dt)||dt>timeout_)){enterFault("Planner scheduling timeout");return;}
        dt=std::clamp(dt,1e-6,1.0/frequency_); // conservative integration on delayed cycles
        // Without valid feedback and FK, even a measured-pose hold cannot be
        // constructed reliably. Returning does not cancel a downstream goal;
        // an independent robot stop/watchdog is needed for real hardware.
        bool kine=updateKinematics();
        if(!kine) {
            if(state_!=State::IDLE&&state_!=State::FAULT)enterFault("Feedback unavailable or FK inconsistent; external stop required");
            if(state_==State::FAULT){fault_hold_set_=false;RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"No valid feedback: cannot issue a reliable hold; external stop required");}
            return;
        }
        // Lock workspace to the first valid flange pose for this process.
        // Restarting the planner establishes a new centre.
        if(!workspace_set_){center_=actual_.translation();workspace_set_=true;}
        const bool safe=measuredSafe();
        if(!safe&&state_!=State::FAULT)
            enterFault(free_mode_?"Measured URDF joint position/velocity limit":"Measured joint/workspace limit or critical singularity");
        if(!signalsReady()&&state_!=State::IDLE&&state_!=State::FAULT)enterFault("Clutch or enable communication timeout");
        if(state_==State::ACTIVE&&(!pressed_||!enabled_))beginStop();
        if(state_==State::ACTIVE&&!fresh(target_ok_,target_time_))enterFault("Target timeout or invalid target");
        // FAULT: use one captured actual flange pose as the hold goal.
        // This is an attempted hold, not a validated recovery trajectory.
        // The fault can clear only with safe feedback, released clutch,
        // low upstream enable, and nearly stationary measured joints.
        if(state_==State::FAULT){
            // Capture one measured flange pose only; never chase a moving measurement.
            if(!fault_hold_set_){fault_hold_=actual_;fault_hold_set_=true;}
            // Do not generate a new pose command from a measured hard-limit
            // violation in Free mode. An independent simulator/controller stop
            // is required if the last downstream goal remains active.
            if (!hardMeasuredSafe()) {
                fault_hold_set_=false;
                armed_=false; release_seen_=false; enable_low_seen_=false;
                RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,
                    "Measured URDF limit violated; downstream stop required");
                return;
            }
            publishPose(fault_hold_,fault_hold_*T_FG_);
            if(!safe||!signalsReady()) {armed_=false;release_seen_=false;enable_low_seen_=false;return;}
            if(!hardware_mode_&&!pressed_&&!enabled_&&qd_.cwiseAbs().maxCoeff()<=0.03&&std::chrono::duration<double>(Clock::now()-fault_entered_).count()>timeout_){release_seen_=true;enable_low_seen_=true;state_=State::HOLD;reference_=actual_*T_FG_;reference_set_=true;RCLCPP_INFO(get_logger(),"Fault cleared while released; new press required");}
            return;
        }
        // IDLE/HOLD: wait for an explicit new activation. Reject targets
        // received before the latest arming edge to reduce stale-goal reuse.
        // Since these are independent topics, this is a receive-time handshake,
        // not an atomic synchronization or end-to-end sequence guarantee.
        if(state_==State::IDLE||state_==State::HOLD){
            if(!signalsReady()){armed_=false;release_seen_=false;enable_low_seen_=false;return;}
            if(!pressed_&&!enabled_){release_seen_=true;enable_low_seen_=true;}
            if(!reference_set_){reference_=actual_*T_FG_;reference_set_=true;}
            if(armed_&&pressed_&&enabled_&&fresh(target_ok_,target_time_)&&target_time_>=arm_time_){
                // Require nearly stationary joints before capturing a new reference.
                if(qd_.cwiseAbs().maxCoeff()>0.03){armed_=false;RCLCPP_WARN(get_logger(),"Robot not stationary; release and press again");return;}
                reference_=actual_*T_FG_;v_.setZero();w_.setZero();free_target_rejected_=false;state_=State::ACTIVE;armed_=false;RCLCPP_INFO(get_logger(),"ACTIVE");
            } else {
                if(state_==State::HOLD) {
                    if (free_mode_) {
                        const auto result=inspectFreeCandidate(reference_,reference_,dt);
                        if (result==FreeCandidate::INVALID) {enterFault("Invalid Free hold prediction");return;}
                        if (result==FreeCandidate::REJECT) reference_=actual_*T_FG_;
                    } else if(!candidateSafe(reference_,reference_,dt)) {
                        enterFault("Hold reference unsafe");return;
                    }
                    publishPose(reference_*T_FG_.inverse(),reference_);
                }
                return;
            }
        }
        // Free ACTIVE is deliberately a direct TCP-target reference, not
        // the Fast trajectory generator with arbitrarily large numeric caps.
        // Keep the TCP representation for diagnostics and later stop handling.
        // The original target stream remains visible even if a candidate is
        // rejected. A valid next target can resume tracking automatically.
        if (free_mode_ && state_==State::ACTIVE) {
            const Pose next=target_;
            const auto result=inspectFreeCandidate(next,reference_,dt);
            if (result==FreeCandidate::INVALID) {enterFault("Invalid Free target prediction");return;}
            if (result==FreeCandidate::REJECT) {
                // Freeze at a measured pose on the first rejected target,
                // rather than continuing to chase a previous moving goal.
                if (!free_target_rejected_) reference_=actual_*T_FG_;
                free_target_rejected_=true;
                publishPose(reference_*T_FG_.inverse(),reference_);
                return;
            }
            free_target_rejected_=false;
            reference_=next;
            // No reference-velocity integration during direct tracking.
            // Measured TCP velocity is captured separately when stopping.
            v_.setZero(); w_.setZero();
            publishPose(reference_*T_FG_.inverse(),reference_);
            RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,
                "FREE DIRECT | sigma_min %.5f | lambda %.4f",sigma_,lambda_);
            return;
        }
        if (state_==State::STOPPING && free_stop_pending_) {
            if (!initializeFreeStop()) {enterFault("Invalid measured TCP braking state");return;}
        }
        // STOPPING uses zero desired velocities and ignores the last target.
        // ACTIVE calculates desired velocities from the reference-to-goal
        // error in TCP space, while checking the flange target separately.
        V3 vd=V3::Zero(),wd=V3::Zero();
        if(state_==State::ACTIVE){
            const Pose goal_flange = target_*T_FG_.inverse();
            if(!goal_flange.matrix().allFinite()){
                enterFault("Invalid flange target");return;
            }
            // Do not fault merely because the operator moves the goal faster
            // than the robot. Bound each *reference* candidate against actual
            // feedback. Outside-workspace goals request braking instead.
            if(!inside(goal_flange.translation())) {
                RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,
                    "FAST: target outside workspace; braking reference");
            } else {
            // The mapping node now supplies the TCP goal directly.
            // Do not multiply by T_FG_ again.
            const Pose goal=target_;
            vd=desiredVelocity(goal.translation()-reference_.translation(),kp_,vmax_,amax_,ptol_);
            wd=desiredVelocity(logR(goal.linear()*reference_.linear().transpose()),kr_,wmax_,alphamax_,rtol_);
            // Slow both components near singularities without changing the
            // TCP goal or its locked position.
            const double scale=std::clamp(sigma_/sigma_warn_,0.0,1.0);
            vd*=scale; wd*=scale;
            }
        }
        // Acceleration limits act on vector norms. Integrate with trapezoidal velocity.
        // ||v_new-v_old|| <= a_max*dt and likewise for angular velocity.
        // Translation integrates the average velocity. Orientation uses the
        // SO(3) exponential and left multiplication (base-frame angular rate).
        const double a=state_==State::STOPPING?stop_a_:amax_;
        const double alpha=state_==State::STOPPING?stop_alpha_:alphamax_;
        V3 vn=approach(v_,vd,a*dt),wn=approach(w_,wd,alpha*dt);
        Pose next = reference_;
        next.translation() += 0.5 * (v_ + vn) * dt;
        next.linear() = expR(0.5 * (w_ + wn) * dt) * reference_.linear();
        // Re-normalize to reduce numerical rotation-matrix drift.
        next.linear()=Eigen::Quaterniond(next.linear()).normalized().toRotationMatrix();
        // Never commit a rejected candidate. Predictive checks run during
        // braking as well as during normal goal tracking.
        if (free_mode_) {
            const auto result=inspectFreeCandidate(next,reference_,dt);
            if (result==FreeCandidate::INVALID) {enterFault("Invalid Free braking prediction");return;}
            if (result==FreeCandidate::REJECT) {
                if(tcp_backend_) {enterFault("TCP braking prediction rejected; watchdog stop");return;}
                // If the local hard-limit prediction rejects braking, abandon
                // this reference trajectory and attempt a measured-pose hold.
                // This exceptional fallback does not guarantee smooth braking.
                reference_=actual_*T_FG_; v_.setZero(); w_.setZero();
                state_=State::HOLD; armed_=false;
                RCLCPP_WARN(get_logger(),"FREE: braking candidate rejected; measured-pose hold requested");
                publishPose(reference_*T_FG_.inverse(),reference_);
                return;
            }
        } else if(!candidateSafe(next,reference_,dt)) {
            // Try progressively slower goals, including a bounded braking
            // step. Recompute the trapezoidal increment each time; never
            // scale the integrated pose independently of its velocity state.
            bool accepted=false;
            for (const double scale : {0.5, 0.25, 0.125, 0.0}) {
                const V3 cv=approach(v_,scale*vd,a*dt);
                const V3 cw=approach(w_,scale*wd,alpha*dt);
                Pose trial=reference_;
                trial.translation()+=0.5*(v_+cv)*dt;
                trial.linear()=expR(0.5*(w_+cw)*dt)*reference_.linear();
                trial.linear()=Eigen::Quaterniond(trial.linear()).normalized().toRotationMatrix();
                if(candidateSafe(trial,reference_,dt)) {
                    next=trial; vn=cv; wn=cw; accepted=true; break;
                }
            }
            if(accepted) {
                RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,
                    "FAST: predicted soft limit; reduced reference speed");
            } else {
                if(state_==State::STOPPING && tcp_backend_) {
                    enterFault("No safe TCP braking reference; watchdog stop");return;
                }
                // No acceleration-bounded candidate passed. Freeze the last
                // accepted reference if still safe. This exceptional hold is
                // NOT an acceleration-bounded stop or physical E-stop.
                // Keep ACTIVE while clutch is pressed so a feasible target
                // can resume without a new clutch edge.
                if(!candidateSafe(reference_,reference_,dt)) {
                    const Pose measured_tcp=actual_*T_FG_;
                    if(!candidateSafe(measured_tcp,measured_tcp,dt)) {
                        enterFault("No safe Fast hold reference");return;
                    }
                    reference_=measured_tcp;
                }
                v_.setZero(); w_.setZero();
                publishPose(reference_*T_FG_.inverse(),reference_);
                if(state_==State::STOPPING) {state_=State::HOLD;armed_=false;}
                RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,
                    "FAST: no feasible braking candidate; holding reference");
                return;
            }
        }
        // Commit all reference state only after the candidate passes.
        // The outgoing legacy controller command is an absolute flange pose.
        reference_ = next;
        v_ = vn;
        w_ = wn;
        publishPose(reference_ * T_FG_.inverse(), reference_);
        // When reference velocities reach zero, freeze the stopped reference.
        // This is reference standstill, not proof of actual joint standstill.
        if(state_==State::STOPPING&&v_.norm()<1e-10&&w_.norm()<1e-10){state_=State::HOLD;armed_=false;RCLCPP_INFO(get_logger(),"HOLD: reference stopped; release then press to resume");}
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"TCP speed %.4f m/s | %.4f rad/s | sigma_min %.5f | lambda %.4f",v_.norm(),w_.norm(),sigma_,lambda_);
    }
};

// =============================================================
// 12. Default YAML loading and process entry point
// =============================================================
// Resolve the installed package path using the ament index rather than a
// hard-coded home directory. Both YAML files are required; a missing file
// stops startup before any robot command publisher can be created.
//
// The default ROS argument scope ends with "--". User-supplied arguments
// are appended afterwards, so the usual --ros-args -p ... overrides can
// still be used. Keep the existing robot_description YAML scoped to
// teleop_planner (or /**), not to smooth_traj_node.
int main(int argc, char** argv)
{
    bool initialized = false;
    try
    {
        bool hardware_file_only=false;
        for(int i=1;i<argc;++i) if(std::string(argv[i])=="--hardware-profile") hardware_file_only=true;
        const std::string share=ament_index_cpp::get_package_share_directory("omega_teleop_gripper");
        const std::string robot_yaml=share+"/config/robot_description.yaml";
        const std::string planner_yaml=share+"/config/teleop_planner.yaml";
        std::vector<std::string> arguments{argv[0]};
        if(!hardware_file_only) {
            for(const auto& file:{robot_yaml,planner_yaml}) {std::ifstream input(file);if(!input.good())throw std::runtime_error("Missing parameter file: "+file);}
            arguments.insert(arguments.end(),{"--ros-args","--params-file",robot_yaml,"--params-file",planner_yaml,"--"});
        }
        bool supplied_file=false;
        for(int i=1;i<argc;++i) {
            const std::string arg(argv[i]);if(arg=="--hardware-profile")continue;
            if(arg=="--params-file")supplied_file=true;
            arguments.emplace_back(arg);
        }
        if(hardware_file_only&&!supplied_file)throw std::runtime_error("Complete hardware parameter file required");

        std::vector<const char*> ros_argv;
        ros_argv.reserve(arguments.size() + 1);
        for (const auto& argument : arguments)
            ros_argv.push_back(argument.c_str());
        ros_argv.push_back(nullptr);

        rclcpp::init(static_cast<int>(arguments.size()), ros_argv.data());
        initialized = true;
        auto logger = rclcpp::get_logger("teleop_planner");
        if(hardware_file_only) RCLCPP_INFO(logger,"Using supplied hardware configuration only");
        else {RCLCPP_INFO(logger,"Default robot YAML: %s",robot_yaml.c_str());RCLCPP_INFO(logger,"Default planner YAML: %s",planner_yaml.c_str());}

        // Use the single-threaded executor: callbacks share planner state.
        rclcpp::spin(std::make_shared<TeleopPlanner>());
        rclcpp::shutdown();
        return 0;
    }
    catch (const std::exception& e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("teleop_planner"), "%s", e.what());
        if (initialized && rclcpp::ok())
            rclcpp::shutdown();
        return 1;
    }
}
