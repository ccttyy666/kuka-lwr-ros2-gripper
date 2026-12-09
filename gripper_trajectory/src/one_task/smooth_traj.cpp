/***********************************************************************
 * Author: Tingyu
 * Filename: smooth_traj.cpp
 * Function: This node is the upper node of one_task_inverse_kinematics, 
 *           which publishes validated TCP commands to the generic TCP controller.
 *           
 *           
 * Node:     ros2 run gripper_trajectory smooth_traj
 ************************************************************************/
/*
 * File: smooth_traj.cpp
 * Author: Tingyu Chen
 *
 * Description:
 *   High-level Cartesian trajectory generation node for the KUKA LWR4+
 *   robot using the generic TCP inverse kinematics controller.
 *
 * Control Mode:
 *   TCP Base control with 6-DoF relative motion commands.
 *
 *   - Translation is expressed along the Base coordinate axes.
 *   - Rotation is performed about Base-aligned axes passing through
 *     the Tool Center Point (TCP).
 *   - Translation and rotation are calculated independently to avoid
 *     unintended TCP displacement during pure rotational commands.
 *
 * Motion Commands:
 *   1. Relative TCP displacement:
 *      linear.x/y/z  -> dx, dy, dz             [m]
 *      angular.x/y/z -> droll, dpitch, dyaw    [rad]
 *      These values represent finite increments, not velocities.
 *
 *   2. Absolute flange pose:
 *      Full Cartesian position and orientation command (id = 0),
 *      internally converted into the corresponding TCP target pose.
 *
 * Trajectory Generation:
 *   - Fifth-order polynomial time scaling.
 *   - Linear interpolation of TCP position.
 *   - Quaternion SLERP for TCP orientation interpolation.
 *   - Homogeneous transformations between flange and TCP frames.
 *   - Dynamic trajectory duration calculation based on translational
 *     and rotational velocity and acceleration limits.
 *
 * Safety Mechanisms:
 *   - Maximum translational and rotational step limits.
 *   - Joint position, velocity and acceleration monitoring.
 *   - Forward kinematics consistency verification.
 *   - Jacobian singularity detection using SVD.
 *   - Damped Least Squares (DLS) inverse kinematics.
 *   - Pre-execution trajectory feasibility validation.
 *   - Predictive safety checks during trajectory execution.
 *   - Feedback timeout detection and fault handling.
 *   - Target convergence verification and settling timeout.
 *
 * Execution:
 *   Each accepted command generates a point-to-point Cartesian
 *   trajectory from the current TCP pose to the desired TCP pose.
 *   At each trajectory step, the original flange-space safety check is retained,
 *   then the absolute TCP pose is published to the generic controller.
 *   After convergence, the controller retains the final target pose
 *   until a new valid motion command is received.
 *
 * Subscribed Topics:
 *   /ee_action
 *       geometry_msgs/msg/Twist
 *
 *   /ee_target_pose
 *       lwr_controllers/msg/PoseRPY
 *
 *   /cartesian_position/pose/end_effector
 *       lwr_controllers/msg/PoseRPYStamped
 *
 *   /lwr/joint_states
 *       sensor_msgs/msg/JointState
 *
 * Published Topic:
 *   /lwr/tcp_inverse_kinematics/command
 *       geometry_msgs/msg/PoseStamped (absolute TCP, base frame)
 *
 * ROS2 Execution:
 *   ros2 run gripper_trajectory smooth_traj
 */

#include "rclcpp/rclcpp.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdlib>
#include <fstream>
#include "std_msgs/msg/float64.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lwr_controllers/msg/pose_rpy.hpp"
#include "lwr_controllers/msg/pose_rpy_stamped.hpp"

#include "geometry_msgs/msg/twist.hpp"
//  kuka-lwr Controllers Msgs
#include "lwr_controllers/msg/arm_state.hpp"
//  Eigen lib
#include <Eigen/Core>
#include <Eigen/Geometry>   // AngleAxisd, rotation-matrix composition

#include <math.h>
#include <cmath>
#include <algorithm>
#include <functional>
#include <memory>
#include "sensor_msgs/msg/joint_state.hpp"
#include <array>
#include <string>
#include <map>
#include <urdf/model.h>
#include <stdexcept>
#include <chrono>

// for calculating the joint limit
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <Eigen/SVD>
#include <limits>
#include <vector>
#include "std_msgs/msg/header.hpp"


using namespace std;

class SmoothTrajNode {

private:
    rclcpp::Node::SharedPtr nh = std::make_shared<rclcpp::Node>("smooth_traj_node");
    rclcpp::SubscriptionBase::SharedPtr sub_pose;    // current EE pose
    rclcpp::SubscriptionBase::SharedPtr sub_action;  // incoming 6-DoF action
    rclcpp::SubscriptionBase::SharedPtr sub_target_pose; // absolute target pose



    Eigen::Matrix3d rpy_to_rotation(double roll, double pitch, double yaw) {
        return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())
            * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())
            * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    }


    // Flange -> Gripper TCP translation [m]
    Eigen::Vector3d p_FG{0.0, -0.4115, 0.098};

    // Flange -> Gripper TCP orientation
    Eigen::Matrix3d R_FG =
        (Eigen::Matrix3d() <<
            0.0, -1.0,  0.0,
            0.0,  0.0, -1.0,
            1.0,  0.0,  0.0
        ).finished();

    bool hardware_mode_ = false;
    bool motion_authorized_ = false;
    double hardware_joint_cap_=0.5;
    std::vector<double> hardware_lo_,hardware_hi_;
    void load_tcp_profile() {
        const auto deployment=nh->declare_parameter<std::string>("deployment_mode","simulation");
        if(deployment!="simulation"&&deployment!="hardware") throw std::runtime_error("Invalid deployment_mode");
        hardware_mode_=deployment=="hardware";
        // Validate the deployment profile and clock configuration.
        const bool authorized =
            nh->declare_parameter<bool>("hardware_motion_enabled", false);

        if (nh->get_parameter("use_sim_time").as_bool() == hardware_mode_) {
            throw std::runtime_error(
                "Smooth trajectory profile/clock mismatch");
        }

        // Allow read-only hardware initialization without motion authorization.
        motion_authorized_ = !hardware_mode_ || authorized;

        if (!motion_authorized_) {
            RCLCPP_WARN(
                nh->get_logger(),
                "Hardware preview mode: motion commands disabled.");
        }
        const std::vector<double> sim_p{p_FG(0),p_FG(1),p_FG(2)};
        std::vector<double> sim_R;for(int i=0;i<3;++i)for(int j=0;j<3;++j)sim_R.push_back(R_FG(i,j));
        const auto p=nh->declare_parameter<std::vector<double>>("tcp_translation",hardware_mode_?std::vector<double>{}:sim_p);
        const auto R=nh->declare_parameter<std::vector<double>>("tcp_rotation_matrix",hardware_mode_?std::vector<double>{}:sim_R);
        if(p.size()!=3||R.size()!=9)throw std::runtime_error("Invalid TCP calibration dimensions");
        for(int i=0;i<3;++i){p_FG(i)=p[i];for(int j=0;j<3;++j) R_FG(i,j)=R[3*i+j];}
        if(!p_FG.allFinite()||!R_FG.allFinite()||!(R_FG.transpose()*R_FG).isApprox(Eigen::Matrix3d::Identity(),1e-8)||std::abs(R_FG.determinant()-1)>1e-8)
            throw std::runtime_error("Invalid TCP calibration");
        auto positive=[&](const char* key,double fallback){const double v=nh->declare_parameter<double>(key,hardware_mode_?std::numeric_limits<double>::quiet_NaN():fallback);if(!std::isfinite(v)||v<=0.)throw std::runtime_error(std::string("Invalid trajectory parameter: ")+key);return v;};
        TIME_SCALE=positive("time_scale",3.0);
        MIN_DURATION=positive("min_duration",0.5);
        MAX_LINEAR_SPEED=positive("max_linear_velocity",0.05);
        MAX_ANGULAR_SPEED=positive("max_angular_velocity",0.3);
        MAX_LINEAR_ACC=positive("max_linear_acceleration",0.1);
        MAX_ANGULAR_ACC=positive("max_angular_acceleration",0.5);
        MAX_LINEAR_STEP=positive("max_linear_step",0.3);
        MAX_ANGULAR_STEP=positive("max_angular_step",0.3);
        POSITION_TOLERANCE=positive("position_tolerance",0.001);
        ORIENTATION_TOLERANCE=positive("orientation_tolerance",0.01);
        SETTLING_TIMEOUT=positive("settling_timeout",10.0);
        SETTLING_DURATION=positive("settling_duration",0.1);
        JOINT_LIMIT_MARGIN=positive("joint_limit_margin",0.174532925);
        JOINT_STATE_TIMEOUT=positive("joint_state_timeout",0.2);
        POSE_TIMEOUT=positive("pose_timeout",0.2);
        SIGMA_WARNING=positive("sigma_warning",0.1);
        SIGMA_CRITICAL=positive("sigma_critical",0.01);
        LAMBDA_MIN=positive("lambda_min",0.01);
        LAMBDA_MAX=positive("lambda_max",0.3);
        hardware_joint_cap_=positive("max_joint_velocity",0.5);
        hardware_lo_=nh->declare_parameter<std::vector<double>>("joint_lower_limits",std::vector<double>{});
        hardware_hi_=nh->declare_parameter<std::vector<double>>("joint_upper_limits",std::vector<double>{});
        if(SIGMA_CRITICAL>=SIGMA_WARNING||LAMBDA_MIN>LAMBDA_MAX) throw std::runtime_error("Invalid DLS parameters");
        if(hardware_mode_&&(hardware_lo_.size()!=7||hardware_hi_.size()!=7||hardware_joint_cap_>0.5))throw std::runtime_error("Invalid hardware joint envelope");
    }

    Eigen::Isometry3d get_flange_to_tcp() const
    {
        Eigen::Isometry3d T =
            Eigen::Isometry3d::Identity();

        T.linear() = R_FG;
        T.translation() = p_FG;

        return T;
    }

    Eigen::Isometry3d get_current_flange_pose() {
        // Direct matrix extraction avoids an Euler-angle round trip.
        Eigen::Isometry3d T_BF = Eigen::Isometry3d::Identity();
        for (int i = 0; i < 3; ++i) {
            T_BF.translation()(i) = kdl_ee_frame.p(i);
            for (int j = 0; j < 3; ++j) T_BF.linear()(i,j) = kdl_ee_frame.M(i,j);
        }
        return T_BF;
    }

    Eigen::Isometry3d get_current_tcp_pose()
    {
        return get_current_flange_pose()
            * get_flange_to_tcp();
    }

    void publish_tooltip_pose(
        const std_msgs::msg::Header& header)
    {
        Eigen::Isometry3d T_BG =
            get_current_tcp_pose();

        lwr_controllers::msg::PoseRPYStamped msg;

        msg.header = header;

        msg.pose.id = 0;

        // TCP position in Base Frame
        msg.pose.position.x = T_BG.translation().x();
        msg.pose.position.y = T_BG.translation().y();
        msg.pose.position.z = T_BG.translation().z();

        // TCP orientation in Base Frame
        Eigen::Quaterniond q(T_BG.linear());
        q.normalize();

        KDL::Rotation R = KDL::Rotation::Quaternion(
            q.x(),
            q.y(),
            q.z(),
            q.w()
        );

        R.GetRPY(
            msg.pose.orientation.roll,
            msg.pose.orientation.pitch,
            msg.pose.orientation.yaw
        );

        pub_tooltip->publish(msg);
    }

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_command;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_stop;
    bool completed_hold=false;

    bool command_link_ready() const {
        return pub_command->get_subscription_count()==1 &&
               nh->count_publishers("/lwr/tcp_inverse_kinematics/command")==1;
    }

    // Retain flange candidates internally for the original preflight and
    // predictive safety model. Convert only at the output boundary.
    void publish_tcp_command(const lwr_controllers::msg::PoseRPY& flange) {
        // Never publish robot commands in read-only preview mode.
        if (!motion_authorized_) {
            return;
        }
        
        if(motion_fault) return;
        if(!command_link_ready() || nh->now().nanoseconds()<=0) {
            trigger_motion_fault("TCP command link or clock invalid");return;
        }
        Eigen::Isometry3d F=Eigen::Isometry3d::Identity();
        F.translation()=Eigen::Vector3d(flange.position.x,flange.position.y,flange.position.z);
        F.linear()=rpy_to_rotation(flange.orientation.roll,flange.orientation.pitch,flange.orientation.yaw);
        const Eigen::Isometry3d G=F*get_flange_to_tcp();
        if(!G.matrix().allFinite()) {trigger_motion_fault("Invalid TCP command");return;}
        const Eigen::Quaterniond q=Eigen::Quaterniond(G.linear()).normalized();
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp=nh->now();msg.header.frame_id="lwr_base_link";
        msg.pose.position.x=G.translation().x();msg.pose.position.y=G.translation().y();msg.pose.position.z=G.translation().z();
        msg.pose.orientation.x=q.x();msg.pose.orientation.y=q.y();msg.pose.orientation.z=q.z();msg.pose.orientation.w=q.w();
        pub_command->publish(msg);
    }
    rclcpp::Publisher<lwr_controllers::msg::PoseRPYStamped>::SharedPtr pub_tooltip;


    lwr_controllers::msg::PoseRPY command_msg;

    // ── current EE state ────────────────────────────────────────────────────
    double ee_x, ee_y, ee_z;
    double ee_roll, ee_pitch, ee_yaw;

    // ── step execution state ─────────────────────────────────────────────────
    bool pose_initialized = false;  // true after valid internal FK
    bool action_pending   = false;  // a new action has been received
    bool executing        = false;  // currently interpolating a step
    bool settling          = false;  // trajectory finished


    // Goal tolerance and settling timeout
    double POSITION_TOLERANCE = 0.001;    // m
    double ORIENTATION_TOLERANCE = 0.01;  // rad
    double SETTLING_TIMEOUT = 10.0;         // s
    double SETTLING_DURATION = 0.1;        // s

    bool motion_fault = false;
    bool within_tolerance = false;

    rclcpp::Time settling_start_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time tolerance_start_time{0, 0, RCL_ROS_TIME};

    // start pose for the current step
    double xs, ys, zs;

    // target pose for the current step (rt/pt/yt_ kept for logging only)
    double xt, yt, zt, rt, pt, yt_;

    // start/target orientation, interpolated via slerp (avoids Euler-angle
    // wraparound and gimbal-lock artefacts that independent roll/pitch/yaw
    // interpolation is prone to)
    Eigen::Quaterniond q_start, q_target;

    // wall-clock time the current step began; timing is driven off elapsed
    // time, not a per-callback counter, so it stays correct regardless of the
    // actual /cartesian_position/pose/end_effector publish rate (measured
    // ~200 Hz here, not the 100 Hz previously assumed)
    rclcpp::Time step_start_time{0, 0, RCL_ROS_TIME};

    // ── trajectory parameters ────────────────────────────────────────────────
    // Trajectory parameters
    double T = 1.0;

    double TIME_SCALE = 3.0; //this para enlongs the traj during time 

    double MIN_DURATION = 0.5;       // s
    double MAX_LINEAR_SPEED = 0.2;  // m/s
    double MAX_ANGULAR_SPEED = 0.8;  // rad/s
    double MAX_LINEAR_ACC = 0.1;    // m/s^2
    double MAX_ANGULAR_ACC = 0.5;   // rad/s^2

    // ── safety limits ────────────────────────────────────────────────────────
    // Edit these two values to change the per-step safety thresholds.
    // The incoming /ee_action is silently clamped to these magnitudes;
    // direction is preserved.
    double MAX_LINEAR_STEP = 0.5;  // [m]   max translation magnitude per step
    double MAX_ANGULAR_STEP = 0.5;  // [rad] max rotation magnitude per step
    // static constexpr double MAX_LINEAR_STEP  = 0.05;  // [m]   max translation magnitude per step
    // static constexpr double MAX_ANGULAR_STEP = 0.10;  // [rad] max rotation magnitude per step

    void capture_start_pose()
    {
        Eigen::Isometry3d T_BG =
            get_current_tcp_pose();

        xs = T_BG.translation().x();
        ys = T_BG.translation().y();
        zs = T_BG.translation().z();

        q_start = Eigen::Quaterniond(
            T_BG.linear()
        ).normalized();
    }

    double calculate_duration()
    {
        double linear_distance =
            Eigen::Vector3d(
                xt - xs,
                yt - ys,
                zt - zs
            ).norm();

        double angular_distance =
            q_start.angularDistance(q_target);

        double tool_length = p_FG.norm();

        constexpr double V_FACTOR = 1.875;
        constexpr double A_FACTOR =
            10.0 / 1.7320508075688772;

        // Conservative flange path length bound
        double effective_distance =
            linear_distance +
            tool_length * angular_distance;

        // Include centripetal acceleration
        double acceleration_factor =
            A_FACTOR * effective_distance +
            V_FACTOR * V_FACTOR *
            tool_length *
            angular_distance * angular_distance;

        double t_linear_vel =
            V_FACTOR * effective_distance /
            MAX_LINEAR_SPEED;

        double t_linear_acc =
            std::sqrt(
                acceleration_factor / MAX_LINEAR_ACC
            );

        double t_angular_vel =
            V_FACTOR * angular_distance /
            MAX_ANGULAR_SPEED;

        double t_angular_acc =
            std::sqrt(
                A_FACTOR * angular_distance /
                MAX_ANGULAR_ACC
            );

        return TIME_SCALE*std::max({
            MIN_DURATION,
            t_linear_vel,
            t_linear_acc,
            t_angular_vel,
            t_angular_acc
        });
    }

    double calculate_position_error()
    {
        Eigen::Isometry3d T_BG =
            get_current_tcp_pose();

        Eigen::Vector3d p_target(xt, yt, zt);

        return (
            p_target - T_BG.translation()
        ).norm();
    }

    double calculate_orientation_error()
    {
        Eigen::Isometry3d T_BG =
            get_current_tcp_pose();

        Eigen::Quaterniond q_current(
            T_BG.linear()
        );

        return q_current.normalized()
                        .angularDistance(q_target);
    }

    bool is_target_reached() {
        double position_error = calculate_position_error();
        double orientation_error = calculate_orientation_error();

        return position_error <= POSITION_TOLERANCE && orientation_error <= ORIENTATION_TOLERANCE;
    }

    bool can_accept_action() {
        
        if (!motion_authorized_) {
            RCLCPP_WARN(
                nh->get_logger(),
                "Hardware preview mode. Action rejected.");
            return false;
        }
        
        if (motion_fault) {
            RCLCPP_WARN(nh->get_logger(), "Motion fault. Ignoring action.");
            return false;
        }
        if (!refresh_internal_feedback()) {
            if (completed_hold || executing || settling || action_pending)
                trigger_motion_fault("Internal FK or joint feedback invalid/stale");
            RCLCPP_WARN(nh->get_logger(), "Internal FK feedback not ready. Ignoring action.");
            return false;
        }
        if(!command_link_ready() || nh->now().nanoseconds()<=0) {
            RCLCPP_WARN(nh->get_logger(),"TCP controller link not ready; stop other command publishers");return false;
        }
        if (!pose_initialized) {
            RCLCPP_WARN(nh->get_logger(), "Pose not initialized. Ignoring action.");
            return false;
        }

        if (motion_fault) {
            RCLCPP_WARN(nh->get_logger(), "Motion fault. Ignoring action.");
            return false;
        }

        if (executing || action_pending || settling) {
            RCLCPP_WARN(nh->get_logger(), "Previous action not completed. Ignoring action.");
            return false;
        }

        if (!joint_state_initialized) {
            RCLCPP_WARN(nh->get_logger(), "Joint states not initialized. Ignoring action.");
            return false;
        }

        if (!check_motion_safety()) {
            RCLCPP_WARN(nh->get_logger(), "Motion safety check failed. Ignoring action.");
            return false;
        }

        return true;
    }

    // Joint state feedback
    rclcpp::SubscriptionBase::SharedPtr sub_joint_states;

    static constexpr size_t NUM_JOINTS = 7;

    const std::array<std::string, NUM_JOINTS> joint_names = {
        "lwr_a1_joint", "lwr_a2_joint", "lwr_e1_joint", "lwr_a3_joint",
        "lwr_a4_joint", "lwr_a5_joint", "lwr_a6_joint"
    };

    Eigen::Matrix<double, 7, 1> joint_positions = Eigen::Matrix<double, 7, 1>::Zero();
    Eigen::Matrix<double, 7, 1> joint_velocities = Eigen::Matrix<double, 7, 1>::Zero();

    bool joint_state_initialized = false;

    std::chrono::steady_clock::time_point last_joint_state_time;

    // Joint limits from URDF
    Eigen::Matrix<double, 7, 1> joint_lower_limits;
    Eigen::Matrix<double, 7, 1> joint_upper_limits;
    Eigen::Matrix<double, 7, 1> joint_velocity_limits;
    // Safe joint position limits
    Eigen::Matrix<double, 7, 1> joint_safe_lower_limits;
    Eigen::Matrix<double, 7, 1> joint_safe_upper_limits;

    bool joint_limits_initialized = false;

    // Load joint limits from URDF
    void load_joint_limits() {
        std::string robot_description = nh->declare_parameter<std::string>("robot_description", "");

        if (robot_description.empty()) {
            throw std::runtime_error("robot_description is empty.");
        }

        const bool real_model=(robot_description.find("lwr_hw/LWRSystemHardware")!=std::string::npos || robot_description.find("lwr_hw/LWRHWFRI")!=std::string::npos);
        const bool gazebo_model=robot_description.find("lwr_hw/LWRHWGazebo")!=std::string::npos;
        if((hardware_mode_&&(!real_model||gazebo_model))||(!hardware_mode_&&real_model)) throw std::runtime_error("Robot model/profile mismatch");
        urdf::Model model;
        if (!model.initString(robot_description)) {
            throw std::runtime_error("Failed to parse robot_description.");
        }

        for (size_t i = 0; i < NUM_JOINTS; ++i) {
            auto joint = model.getJoint(joint_names[i]);

            if (!joint || !joint->limits || joint->type != urdf::Joint::REVOLUTE) {
                throw std::runtime_error("Invalid joint or missing limits: " + joint_names[i]);
            }

            joint_lower_limits(i) = joint->limits->lower;
            joint_upper_limits(i) = joint->limits->upper;
            joint_velocity_limits(i) = joint->limits->velocity;

            if (!std::isfinite(joint_lower_limits(i)) || !std::isfinite(joint_upper_limits(i)) || !std::isfinite(joint_velocity_limits(i)) ||
                joint_lower_limits(i) >= joint_upper_limits(i) || joint_velocity_limits(i) <= 0.0) {
                throw std::runtime_error("Invalid joint limits: " + joint_names[i]);
            }

            // RCLCPP_INFO(nh->get_logger(), "%s: lower=%.4f rad, upper=%.4f rad, velocity=%.4f rad/s", joint_names[i].c_str(), joint_lower_limits(i), joint_upper_limits(i), joint_velocity_limits(i));
        
            if(hardware_mode_) {
                if(!std::isfinite(hardware_lo_[i])||!std::isfinite(hardware_hi_[i])||hardware_lo_[i]<joint_lower_limits(i)||hardware_hi_[i]>joint_upper_limits(i)) throw std::runtime_error("Invalid hardware joint bounds");
                joint_lower_limits(i)=hardware_lo_[i];joint_upper_limits(i)=hardware_hi_[i];
                joint_velocity_limits(i)=std::min(joint_velocity_limits(i),hardware_joint_cap_);
            }
            // Calculate safe joint limits
            joint_safe_lower_limits(i) = joint_lower_limits(i) + JOINT_LIMIT_MARGIN;
            joint_safe_upper_limits(i) = joint_upper_limits(i) - JOINT_LIMIT_MARGIN;

            if (joint_safe_lower_limits(i) >= joint_safe_upper_limits(i)) {
                throw std::runtime_error("Invalid joint safety margin: " + joint_names[i]);
            }

            RCLCPP_INFO(nh->get_logger(), "%s: safe range [%.4f, %.4f] rad", joint_names[i].c_str(), joint_safe_lower_limits(i), joint_safe_upper_limits(i));
        }

        joint_limits_initialized = true;
        RCLCPP_INFO(nh->get_logger(), "Joint limits initialized successfully.");
    }

    // Joint safety parameters
    double JOINT_LIMIT_MARGIN = 0.174532925; // 10 deg
    // Feedback safety parameters
    double JOINT_STATE_TIMEOUT = 0.2; // s
    double POSE_TIMEOUT = 20;        // s

    std::chrono::steady_clock::time_point last_pose_time;
    // INTERNAL_FK_FEEDBACK_V1: all members are accessed on one executor thread.
    std_msgs::msg::Header joint_header_, external_header_;
    std::string feedback_root_ = "lwr_base_link";
    std::size_t joint_generation_ = 0, fk_generation_ = 0;
    std::size_t validated_joint_generation_ = 0;
    std::size_t external_generation_ = 0, compared_external_generation_ = 0;
    bool fk_command_initialized_ = false, external_pose_valid_ = false;
    Eigen::Vector3d external_position_ = Eigen::Vector3d::Zero();
    Eigen::Quaterniond external_rotation_ = Eigen::Quaterniond::Identity();
    bool monitor_stationary_ = false;
    std::size_t external_mismatch_count_ = 0;
    std::chrono::steady_clock::time_point monitor_stationary_since_{};
    Eigen::Matrix<double, 7, 1> monitor_anchor_ = Eigen::Matrix<double, 7, 1>::Zero();

    // Check receive freshness using a monotonic clock, independently of ROS time.
    bool joint_feedback_fresh() {
        if (!joint_state_initialized) return false;
        const double age = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_joint_state_time).count();
        if (!std::isfinite(age) || age < 0.0 || age > JOINT_STATE_TIMEOUT) {
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 1000,
                "Joint state feedback timeout: age=%.6f s, limit=%.6f s",
                age, JOINT_STATE_TIMEOUT);
            return false;
        }
        return true;
    }

    bool check_feedback() {
        return joint_feedback_fresh() && pose_initialized && kinematics_valid &&
               svd_valid && dls_valid && fk_generation_ == joint_generation_;
    }

    bool check_motion_safety() {
        if (!joint_limits_initialized) return false;
        if (!check_feedback()) return false;
        if (!check_joint_limits()) return false;

        return true;
    }

    // Trigger and latch a motion fault
    void trigger_motion_fault(const std::string& reason) {
        if (motion_fault) return;

        executing = false;
        settling = false;
        action_pending = false;
        within_tolerance = false;
        motion_fault = true;

        hold_pose_initialized = false;

        RCLCPP_ERROR(nh->get_logger(), "Motion fault: %s", reason.c_str());

        completed_hold=false;
        // Stop streaming stale targets. Generic controller watchdog performs
        // joint braking. This is not an instantaneous physical E-stop.
        RCLCPP_ERROR(nh->get_logger(),"TCP command stream stopped; verify downstream stop");
    }


    // Check measured joint positions against safe limits
    bool check_joint_limits() {
        if (!joint_state_initialized || !joint_limits_initialized) return false;

        for (size_t i = 0; i < NUM_JOINTS; ++i) {
            double q = joint_positions(i);
            if(hardware_mode_&&(!std::isfinite(joint_velocities(i))||std::abs(joint_velocities(i))>joint_velocity_limits(i))) return false;

            if (!std::isfinite(q) || q < joint_safe_lower_limits(i) || q > joint_safe_upper_limits(i)) {
                RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 1000, "Joint limit warning: %s, q=%.4f rad, safe range=[%.4f, %.4f] rad", joint_names[i].c_str(), q, joint_safe_lower_limits(i), joint_safe_upper_limits(i));
                return false;
            }
        }

        return true;
    }

    // Default robot description configuration


    rclcpp::TimerBase::SharedPtr safety_timer;

    //for protecting the joint never approach to the limitation angle
    // KDL kinematics
    KDL::Tree kdl_tree;
    KDL::Chain kdl_chain;

    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver;

    KDL::JntArray kdl_joint_positions;
    KDL::Jacobian kdl_jacobian;

    bool kinematics_initialized = false;

    // Initialize KDL chain and kinematics solvers
    void initialize_kinematics() {
        std::string robot_description = nh->get_parameter("robot_description").as_string();
        std::string root_name = nh->declare_parameter<std::string>("root_name", "lwr_base_link");
        std::string tip_name = nh->declare_parameter<std::string>("tip_name", "lwr_7_link");

        if (!kdl_parser::treeFromString(robot_description, kdl_tree)) {
            throw std::runtime_error("Failed to construct KDL tree.");
        }

        if (!kdl_tree.getChain(root_name, tip_name, kdl_chain)) {
            throw std::runtime_error("Failed to extract KDL chain.");
        }

        if (kdl_chain.getNrOfJoints() != NUM_JOINTS) {
            throw std::runtime_error("Unexpected number of KDL joints.");
        }

        // Verify joint order
        size_t joint_index = 0;

        for (unsigned int i = 0; i < kdl_chain.getNrOfSegments(); ++i) {
            const auto& joint = kdl_chain.getSegment(i).getJoint();

            if (joint.getType() == KDL::Joint::None) continue;

            if (joint.getName() != joint_names[joint_index]) {
                throw std::runtime_error("KDL joint order mismatch: " + joint.getName());
            }

            RCLCPP_INFO(nh->get_logger(), "KDL joint %zu: %s", joint_index, joint.getName().c_str());
            ++joint_index;
        }

        kdl_joint_positions.resize(NUM_JOINTS);
        kdl_jacobian.resize(NUM_JOINTS);

        fk_solver = std::make_unique<KDL::ChainFkSolverPos_recursive>(kdl_chain);
        jac_solver = std::make_unique<KDL::ChainJntToJacSolver>(kdl_chain);

        kinematics_initialized = true;

        RCLCPP_INFO(nh->get_logger(), "KDL initialized. Root: %s, Tip: %s, Joints: %u, Segments: %u", root_name.c_str(), tip_name.c_str(), kdl_chain.getNrOfJoints(), kdl_chain.getNrOfSegments());
    }

    // Kinematics results
    KDL::Frame kdl_ee_frame;
    Eigen::Matrix<double, 6, 7> jacobian;

    bool kinematics_valid = false;
    bool fk_verified = false;
    // Update forward kinematics and Jacobian
    bool update_kinematics() {
        kinematics_valid = false;

        if (!kinematics_initialized || !joint_state_initialized) return false;

        // Convert Eigen joint positions to KDL joint array
        kdl_joint_positions.data = joint_positions;

        // Forward kinematics
        if (fk_solver->JntToCart(kdl_joint_positions, kdl_ee_frame) < 0) {
            RCLCPP_ERROR(nh->get_logger(), "Forward kinematics failed.");
            return false;
        }

        // Jacobian calculation
        if (jac_solver->JntToJac(kdl_joint_positions, kdl_jacobian) < 0) {
            RCLCPP_ERROR(nh->get_logger(), "Jacobian calculation failed.");
            return false;
        }

        jacobian = kdl_jacobian.data;

        if (!jacobian.allFinite()) return false;

        kinematics_valid = true;
        return true;
    }

    // Compare KDL forward kinematics with measured EE pose
    // External pose is an asynchronous diagnostic, NOT the trajectory clock.
    // Cartesian Position Node stamps its publication at reception; the stamps
    // do not establish that the two nodes evaluated the exact same joint sample.
    // Compare only fresh, nearly contemporaneous, near-stationary observations.
    // A credible paired stationary discrepancy latches a software fault.
    void verify_forward_kinematics() {
        const auto now = std::chrono::steady_clock::now();
        // A stationary window avoids comparing in-flight observations during
        // motion or immediately after a stop. It is not a hardware safety proof.
        if (joint_velocities.cwiseAbs().maxCoeff() > 0.01) {
            monitor_stationary_ = false;
            external_mismatch_count_ = 0;
            return;
        }
        if (!monitor_stationary_ ||
            (joint_positions - monitor_anchor_).cwiseAbs().maxCoeff() > 0.001) {
            monitor_anchor_ = joint_positions;
            monitor_stationary_since_ = now;
            monitor_stationary_ = true;
            external_mismatch_count_ = 0;
        }
        if (!external_pose_valid_) {
            external_mismatch_count_ = 0;
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 5000,
                "External flange pose unavailable; internal FK remains the feedback source.");
            return;
        }
        const double age = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_pose_time).count();
        if (!std::isfinite(age) || age < 0.0 || age > POSE_TIMEOUT) {
            external_mismatch_count_ = 0;
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 5000,
                "External flange pose stale (%.3f s); internal FK feedback in use.", age);
            return;
        }
        if (external_generation_ == compared_external_generation_ ||
            !pose_initialized || !kinematics_valid ||
            std::chrono::duration<double>(now - monitor_stationary_since_).count() < 0.2) return;
        if (external_header_.frame_id != feedback_root_ ||
            joint_header_.stamp.sec < 0 || external_header_.stamp.sec < 0 ||
            joint_header_.stamp.nanosec >= 1000000000U ||
            external_header_.stamp.nanosec >= 1000000000U) {
            external_mismatch_count_ = 0;
            return;
        }
        const auto clock_type = nh->get_clock()->get_clock_type();
        const rclcpp::Time jt(joint_header_.stamp, clock_type);
        const rclcpp::Time et(external_header_.stamp, clock_type);
        if (jt.nanoseconds() <= 0 || et.nanoseconds() <= 0 ||
            std::abs((et - jt).seconds()) > 0.02) {
            external_mismatch_count_ = 0;
            return;
        }
        compared_external_generation_ = external_generation_;
        const Eigen::Isometry3d fk = get_current_flange_pose();
        const double pe = (fk.translation() - external_position_).norm();
        const double re = Eigen::Quaterniond(fk.linear()).normalized().angularDistance(external_rotation_);
        if (!std::isfinite(pe) || !std::isfinite(re)) return;
        // Diagnostic thresholds, not certified real-robot safety limits.
        if (pe > 0.01 || re > 0.05) {
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 1000,
                "External FK consistency warning: position=%.6f m, orientation=%.6f rad; verify model/frames before motion.", pe, re);
            // Fail closed on a credible stationary discrepancy. If feedback is
            // absent or unpaired, no claim of independent verification is made.
            if (++external_mismatch_count_ >= 3)
                trigger_motion_fault("Repeated stationary external flange pose inconsistency");
        } else {
            external_mismatch_count_ = 0;
            if (!fk_verified) {
                RCLCPP_INFO(nh->get_logger(),
                    "External FK comparison: position=%.6f m, orientation=%.6f rad", pe, re);
                fk_verified = true;
            }
        }
    }

    // Called only by the single-threaded executor's timer or action preflight.
    // Reuse a computed state if no newer valid joint sample has arrived.
    bool refresh_internal_feedback() {
        if (!joint_feedback_fresh()) {
            pose_initialized = false;
            kinematics_valid = svd_valid = dls_valid = false;
            monitor_stationary_ = false;
            external_mismatch_count_ = 0;
            return false;
        }
        if (pose_initialized && kinematics_valid && svd_valid && dls_valid &&
            fk_generation_ == joint_generation_) return true;
        pose_initialized = false;
        kinematics_valid = svd_valid = dls_valid = false;
        if (!update_kinematics() || !analyze_jacobian()) return false;
        ee_x = kdl_ee_frame.p.x();
        ee_y = kdl_ee_frame.p.y();
        ee_z = kdl_ee_frame.p.z();
        kdl_ee_frame.M.GetRPY(ee_roll, ee_pitch, ee_yaw);
        if (!std::isfinite(ee_x) || !std::isfinite(ee_y) || !std::isfinite(ee_z) ||
            !std::isfinite(ee_roll) || !std::isfinite(ee_pitch) || !std::isfinite(ee_yaw) ||
            !get_current_flange_pose().matrix().allFinite()) {
            kinematics_valid = svd_valid = dls_valid = false;
            return false;
        }
        // Recheck receive age after computation, not only before it.
        if (!joint_feedback_fresh()) return false;
        fk_generation_ = joint_generation_;
        pose_initialized = true;
        if (!fk_command_initialized_) {
            command_msg.id = 0;
            command_msg.position.x = ee_x;
            command_msg.position.y = ee_y;
            command_msg.position.z = ee_z;
            command_msg.orientation.roll = ee_roll;
            command_msg.orientation.pitch = ee_pitch;
            command_msg.orientation.yaw = ee_yaw;
            fk_command_initialized_ = true;
            RCLCPP_INFO(nh->get_logger(), "Internal FK feedback initialized. Waiting for /ee_action ...");
        }
        monitor_singularity();
        return true;
    }

    // SVD results
    Eigen::Matrix<double, 6, 1> singular_values;

    double sigma_min = 0.0;
    double sigma_max = 0.0;
    double condition_number = 0.0;

    bool svd_valid = false;

    // Singularity thresholds
    double SIGMA_WARNING = 0.1;
    double SIGMA_CRITICAL = 0.01;
    static constexpr double SVD_EPSILON = 1e-8;

    // Analyze Jacobian and calculate adaptive DLS pseudoinverse
    bool analyze_jacobian() {
        svd_valid = false;
        dls_valid = false;

        if (!kinematics_valid || !jacobian.allFinite()) return false;

        Eigen::JacobiSVD<Eigen::Matrix<double, 6, 7>> svd(jacobian, Eigen::ComputeFullU | Eigen::ComputeFullV);

        singular_values = svd.singularValues();

        if (!singular_values.allFinite()) return false;

        sigma_max = singular_values(0);
        sigma_min = singular_values(5);

        condition_number = (sigma_min > SVD_EPSILON) ? sigma_max / sigma_min : std::numeric_limits<double>::infinity();

        svd_valid = true;

        // Calculate adaptive damping
        damping_lambda = calculate_adaptive_damping();

        // Calculate damped inverse singular values
        Eigen::Matrix<double, 6, 1> damped_singular_values;

        for (size_t i = 0; i < 6; ++i) {
            double sigma = singular_values(i);

            damped_singular_values(i) = sigma / (sigma * sigma + damping_lambda * damping_lambda);
        }

        // Construct DLS pseudoinverse
        jacobian_pinv = svd.matrixV().leftCols<6>() * damped_singular_values.asDiagonal() * svd.matrixU().transpose();

        if (!jacobian_pinv.allFinite()) return false;

        dls_valid = true;

        return true;
    }

    // Monitor singularity risk and adaptive damping
    void monitor_singularity() {
        if (!svd_valid || !dls_valid) return;

        if (sigma_min <= SIGMA_CRITICAL) {
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 2000, "Critical singularity: sigma_min=%.6f, lambda=%.4f", sigma_min, damping_lambda);
        }
        else if (sigma_min < SIGMA_WARNING) {
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 2000, "Near singularity: sigma_min=%.6f, lambda=%.4f", sigma_min, damping_lambda);
        }
        else {
            RCLCPP_INFO_ONCE(nh->get_logger(), "DLS initialized: sigma_min=%.6f, lambda=%.4f", sigma_min, damping_lambda);
        }
    }

    // Adaptive DLS parameters
    double LAMBDA_MIN = 0.01;
    double LAMBDA_MAX = 0.3;

    double damping_lambda = LAMBDA_MIN;

    Eigen::Matrix<double, 7, 6> jacobian_pinv;

    bool dls_valid = false;

    // Calculate adaptive damping coefficient
    double calculate_adaptive_damping() const {
        if (sigma_min >= SIGMA_WARNING) {
            return LAMBDA_MIN;
        }

        double ratio = std::clamp(sigma_min / SIGMA_WARNING, 0.0, 1.0);

        return LAMBDA_MIN + (LAMBDA_MAX - LAMBDA_MIN) * std::pow(1.0 - ratio, 2);
    }

    // Joint motion prediction results
    Eigen::Matrix<double, 6, 1> cartesian_error;
    Eigen::Matrix<double, 7, 1> predicted_joint_increment;
    Eigen::Matrix<double, 7, 1> predicted_joint_positions;

    bool prediction_valid = false;

    // Calculate Cartesian pose error in the base frame
    bool calculate_cartesian_error(const lwr_controllers::msg::PoseRPY& target_pose) {
        if (!kinematics_valid) return false;

        KDL::Vector target_position(target_pose.position.x, target_pose.position.y, target_pose.position.z);

        KDL::Rotation target_rotation = KDL::Rotation::RPY(target_pose.orientation.roll, target_pose.orientation.pitch, target_pose.orientation.yaw);

        KDL::Frame target_frame(target_rotation, target_position);

        KDL::Twist pose_error = KDL::diff(kdl_ee_frame, target_frame);

        for (size_t i = 0; i < 3; ++i) {
            cartesian_error(i) = pose_error.vel(i);
            cartesian_error(i + 3) = pose_error.rot(i);
        }

        return cartesian_error.allFinite();
    }

    // Predict joint motion using adaptive DLS
    bool predict_joint_motion(const lwr_controllers::msg::PoseRPY& target_pose) {
        prediction_valid = false;

        if (!kinematics_valid || !dls_valid || !joint_state_initialized) return false;
        if (!check_feedback()) return false;
        if (!calculate_cartesian_error(target_pose)) return false;

        // Predict joint displacement
        predicted_joint_increment = jacobian_pinv * cartesian_error;

        // Predict joint positions
        predicted_joint_positions = joint_positions + predicted_joint_increment;

        if (!predicted_joint_increment.allFinite() || !predicted_joint_positions.allFinite()) return false;

        prediction_valid = true;

        return true;
    }

    // Check predicted joint positions against safe limits
    bool check_predicted_joint_limits() {
        if (!prediction_valid || !joint_limits_initialized) return false;

        for (size_t i = 0; i < NUM_JOINTS; ++i) {
            double q_pred = predicted_joint_positions(i);

            if (!std::isfinite(q_pred) || q_pred < joint_safe_lower_limits(i) || q_pred > joint_safe_upper_limits(i)) {
                RCLCPP_ERROR(nh->get_logger(), "Predicted joint limit violation: %s, actual=%.4f rad, predicted=%.4f rad, safe range=[%.4f, %.4f] rad", joint_names[i].c_str(), joint_positions(i), q_pred, joint_safe_lower_limits(i), joint_safe_upper_limits(i));
                return false;
            }
        }

        return true;
    }

    // Evaluate the safety of a candidate Cartesian command
    bool check_predictive_safety(const lwr_controllers::msg::PoseRPY& target_pose) {
        if (!check_motion_safety()) return false;
        if (!kinematics_valid || !svd_valid || !dls_valid) return false;

        if (sigma_min <= SIGMA_CRITICAL) {
            RCLCPP_ERROR(nh->get_logger(), "Predictive safety failed: critical singularity.");
            return false;
        }

        if (!predict_joint_motion(target_pose)) {
            RCLCPP_ERROR(nh->get_logger(), "Joint motion prediction failed.");
            return false;
        }

        if (!check_predicted_joint_limits()) return false;

        return true;
    }


    // Pre-motion validation: local IK continuation along the entire Cartesian path.
    static constexpr double PREFLIGHT_SIGMA_MIN = 0.05;
    static constexpr double PREFLIGHT_EXTRA_MARGIN = 0.0872664626; // 5 deg
    static constexpr double PREFLIGHT_LINEAR_STEP = 0.005; // m, path spacing
    static constexpr double PREFLIGHT_ANGULAR_STEP = 0.02; // rad, path spacing
    static constexpr double IK_POSITION_TOL = 0.0001; // m
    static constexpr double IK_ROTATION_TOL = 0.001; // rad
    static constexpr double IK_MAX_INCREMENT = 0.03; // rad per iteration
    static constexpr int IK_MAX_ITERATIONS = 80;
    static constexpr double PREFLIGHT_MAX_TIME = 0.10; // steady-clock seconds
    static constexpr double PREFLIGHT_MAX_START_SPEED = 0.01; // rad/s
    using JointVector = Eigen::Matrix<double, 7, 1>;
    using SteadyClock = std::chrono::steady_clock;
    JointVector validated_start_joints = JointVector::Zero();
    SteadyClock::time_point validated_at;

    // Shared path geometry: linear translation and quaternion SLERP.
    KDL::Frame trajectory_frame(double s) const
    {
        // 1. Interpolate TCP orientation
        Eigen::Quaterniond q_tcp =
            q_start.slerp(s, q_target).normalized();

        // 2. Interpolate TCP position in Base Frame
        Eigen::Vector3d p_tcp(
            xs + (xt - xs) * s,
            ys + (yt - ys) * s,
            zs + (zt - zs) * s
        );

        // 3. Desired TCP pose in base frame
        Eigen::Isometry3d T_BG =
            Eigen::Isometry3d::Identity();

        T_BG.linear() =
            q_tcp.toRotationMatrix();

        T_BG.translation() = p_tcp;

        // 4. Convert TCP pose into flange pose
        Eigen::Isometry3d T_BF =
            T_BG * get_flange_to_tcp().inverse();

        // 5. Convert Eigen pose into KDL frame
        Eigen::Quaterniond q_flange(T_BF.linear());
        q_flange.normalize();

        Eigen::Vector3d p_flange =
            T_BF.translation();

        return KDL::Frame(
            KDL::Rotation::Quaternion(
                q_flange.x(),
                q_flange.y(),
                q_flange.z(),
                q_flange.w()
            ),
            KDL::Vector(
                p_flange.x(),
                p_flange.y(),
                p_flange.z()
            )
        );
    }

    bool check_preflight_joints(const JointVector& q, std::string& reason) const {
        if (!q.allFinite()) { reason = "Non-finite virtual joint state"; return false; }
        for (size_t i = 0; i < NUM_JOINTS; ++i) {
            if (q(i) < joint_safe_lower_limits(i) + PREFLIGHT_EXTRA_MARGIN ||
                q(i) > joint_safe_upper_limits(i) - PREFLIGHT_EXTRA_MARGIN) {
                reason = "Predicted joint margin: " + joint_names[i] + " q=" + std::to_string(q(i));
                return false;
            }
        }
        return true;
    }

    // Solve one waypoint using the preceding virtual joint solution as seed.
    // Never modify measured feedback, live Jacobian or command_msg.
    bool solve_local_ik(const KDL::Frame& target, JointVector& q, double& min_sigma,
                        std::string& reason, const SteadyClock::time_point& deadline) {
        KDL::JntArray q_kdl(NUM_JOINTS);
        KDL::Jacobian J(NUM_JOINTS);
        KDL::Frame current;
        for (int iter = 0; iter <= IK_MAX_ITERATIONS; ++iter) {
            if (SteadyClock::now() >= deadline) { reason = "Preflight computation timeout"; return false; }
            if (!check_preflight_joints(q, reason)) return false;
            q_kdl.data = q;
            if (fk_solver->JntToCart(q_kdl, current) < 0 || jac_solver->JntToJac(q_kdl, J) < 0 || !J.data.allFinite()) {
                reason = "Virtual FK/Jacobian failed"; return false;
            }
            Eigen::Matrix<double, 6, 7> J_fixed = J.data;
            Eigen::JacobiSVD<Eigen::Matrix<double, 6, 7>> svd(J_fixed, Eigen::ComputeFullU | Eigen::ComputeFullV);
            const auto sigma = svd.singularValues();
            if (!sigma.allFinite()) { reason = "Invalid virtual SVD"; return false; }
            min_sigma = std::min(min_sigma, sigma(5));
            if (sigma(5) <= PREFLIGHT_SIGMA_MIN) {
                reason = "Predicted singularity: sigma_min=" + std::to_string(sigma(5)); return false;
            }
            KDL::Twist error = KDL::diff(current, target);
            Eigen::Matrix<double, 6, 1> e;
            for (int i = 0; i < 3; ++i) { e(i) = error.vel(i); e(i + 3) = error.rot(i); }
            if (!e.allFinite()) { reason = "Invalid virtual pose error"; return false; }
            if (e.head<3>().norm() <= IK_POSITION_TOL && e.tail<3>().norm() <= IK_ROTATION_TOL) return true;
            if (iter == IK_MAX_ITERATIONS) break;
            double ratio = std::clamp(sigma(5) / SIGMA_WARNING, 0.0, 1.0);
            double lambda = LAMBDA_MIN + (LAMBDA_MAX - LAMBDA_MIN) * (1.0 - ratio) * (1.0 - ratio);
            Eigen::Matrix<double, 6, 1> weights;
            for (int i = 0; i < 6; ++i) weights(i) = sigma(i) / (sigma(i) * sigma(i) + lambda * lambda);
            JointVector dq = svd.matrixV().leftCols<6>() * weights.asDiagonal() * svd.matrixU().transpose() * e;
            if (!dq.allFinite() || dq.norm() < 1e-10) { reason = "Virtual IK stalled"; return false; }
            double max_dq = dq.cwiseAbs().maxCoeff();
            if (max_dq > IK_MAX_INCREMENT) dq *= IK_MAX_INCREMENT / max_dq;
            q += dq;
        }
        reason = "Virtual IK did not converge";
        return false;
    }

    // Reject the whole action before publishing any new trajectory point.
    bool validate_trajectory() {
        if (!check_motion_safety() || !kinematics_valid || !dls_valid || !std::isfinite(T) || T <= 0.0 ||
            !q_start.coeffs().allFinite() || !q_target.coeffs().allFinite() ||
            joint_velocities.cwiseAbs().maxCoeff() > PREFLIGHT_MAX_START_SPEED) {
            RCLCPP_WARN(nh->get_logger(), "Action rejected: invalid or moving initial state.");
            return false;
        }
        const auto start = SteadyClock::now();
        const auto deadline = start + std::chrono::milliseconds(static_cast<int>(PREFLIGHT_MAX_TIME * 1000));
        const JointVector initial_q = joint_positions;
        JointVector q = initial_q;
        double distance = Eigen::Vector3d(xt - xs, yt - ys, zt - zs).norm();
        double angle = q_start.angularDistance(q_target);
        if (!std::isfinite(distance) || !std::isfinite(angle) || distance > MAX_LINEAR_STEP + 1e-9 || angle > MAX_ANGULAR_STEP + 1e-9) {
            RCLCPP_WARN(nh->get_logger(), "Action rejected: invalid path size."); return false;
        }
        double flange_distance_bound =
            distance + p_FG.norm() * angle;

        int samples = std::max({
            1,
            static_cast<int>(
                std::ceil(
                    flange_distance_bound /
                    PREFLIGHT_LINEAR_STEP
                )
            ),
            static_cast<int>(
                std::ceil(
                    angle / PREFLIGHT_ANGULAR_STEP
                )
            )
        });
        double min_sigma = std::numeric_limits<double>::infinity();
        std::string reason;
        for (int i = 0; i <= samples; ++i) {
            double s = static_cast<double>(i) / samples;
            if (!solve_local_ik(trajectory_frame(s), q, min_sigma, reason, deadline)) {
                RCLCPP_WARN(nh->get_logger(), "Action rejected at waypoint %d/%d (%.1f%%): %s", i, samples, 100.0 * s, reason.c_str());
                return false;
            }
        }
        if (!check_feedback() || SteadyClock::now() >= deadline) {
            RCLCPP_WARN(nh->get_logger(), "Action rejected: preflight expired or feedback stale."); return false;
        }
        validated_start_joints = initial_q;
        validated_at = SteadyClock::now();
        validated_joint_generation_ = joint_generation_;
        RCLCPP_INFO(nh->get_logger(), "Trajectory preflight passed: %d waypoints, minimum sigma=%.6f, elapsed=%.3f s", samples + 1, min_sigma, std::chrono::duration<double>(validated_at - start).count());
        return true;
    }

    // Fault pose hold
    lwr_controllers::msg::PoseRPY hold_pose;
    bool hold_pose_initialized = false;

    // Capture the current EE pose for fault holding
    bool capture_hold_pose() {
        if (!pose_initialized || !check_feedback()) return false;

        hold_pose.id = 0;

        hold_pose.position.x = ee_x;
        hold_pose.position.y = ee_y;
        hold_pose.position.z = ee_z;

        hold_pose.orientation.roll = ee_roll;
        hold_pose.orientation.pitch = ee_pitch;
        hold_pose.orientation.yaw = ee_yaw;

        hold_pose_initialized = true;

        RCLCPP_WARN(nh->get_logger(), "Current EE pose latched for holding.");

        return true;
    }

public:
    rclcpp::Node::SharedPtr node() { return nh; }

    SmoothTrajNode() {
        load_tcp_profile();
        load_joint_limits();
        initialize_kinematics();
        feedback_root_ = nh->get_parameter("root_name").as_string();

        sub_pose = nh->create_subscription<lwr_controllers::msg::PoseRPYStamped>("/cartesian_position/pose/end_effector", rclcpp::SensorDataQoS().keep_last(1), std::bind(&SmoothTrajNode::callback_pose, this, std::placeholders::_1));
        sub_action = nh->create_subscription<geometry_msgs::msg::Twist>(
            "/ee_action", 1, std::bind(&SmoothTrajNode::callback_action, this, std::placeholders::_1));

        pub_command = nh->create_publisher<geometry_msgs::msg::PoseStamped>("/lwr/tcp_inverse_kinematics/command", 1);
        sub_stop = nh->create_subscription<std_msgs::msg::Bool>("/smooth_traj/stop",1,
            [this](std_msgs::msg::Bool::ConstSharedPtr m){if(m->data) trigger_motion_fault("Operator stop requested");});
        
        pub_tooltip = nh->create_publisher<lwr_controllers::msg::PoseRPYStamped>("/cartesian_position/pose/gripper_tooltip",10);

        sub_target_pose = nh->create_subscription<lwr_controllers::msg::PoseRPY>("/ee_target_pose",1,std::bind(&SmoothTrajNode::callback_target_pose, this, std::placeholders::_1));
        
        sub_joint_states = nh->create_subscription<sensor_msgs::msg::JointState>("/lwr/joint_states", rclcpp::SensorDataQoS().keep_last(1), std::bind(&SmoothTrajNode::callback_joint_states, this, std::placeholders::_1));

        RCLCPP_INFO(nh->get_logger(), "[smooth_traj_node] Ready. Waiting for valid joint feedback and internal FK...");

        safety_timer = nh->create_wall_timer(std::chrono::milliseconds(20), std::bind(&SmoothTrajNode::callback_safety, this));

    }

    // Periodic safety watchdog
    void callback_safety() {
        const bool ready = refresh_internal_feedback();
        if (ready) {
            auto header = joint_header_;
            header.frame_id = feedback_root_;
            publish_tooltip_pose(header);
            verify_forward_kinematics();
        }
        if (motion_fault) return;
        const bool active = executing || settling || action_pending || completed_hold;
        if (!ready) {
            if (active) trigger_motion_fault("Internal FK or joint feedback invalid/stale");
            return;
        }
        if (!active) return;
        if (!command_link_ready()) {trigger_motion_fault("TCP command source/link changed");return;}
        if (completed_hold && !executing && !settling && !action_pending) {
            if (!check_predictive_safety(command_msg)) {trigger_motion_fault("Final TCP hold unsafe");return;}
            publish_tcp_command(command_msg);
            return;
        }
        if (motion_fault) return;

        if (executing || settling || action_pending) {
            if (!check_motion_safety()) {
                if (action_pending && !executing && !settling) {
                    action_pending = false;
                    RCLCPP_WARN(nh->get_logger(), "Action rejected: safety state changed before execution.");
                } else {
                    trigger_motion_fault("Motion safety check failed.");
                }
                return;
            }
        }

        // ── start executing when a new action has been latched ────────────────
        if (action_pending) {
            // Preflight ran synchronously. Require a newer measured sample
            // before starting, then retain all original start-state checks.
            if (joint_generation_ == validated_joint_generation_) {
                if (std::chrono::duration<double>(SteadyClock::now() - validated_at).count() > 0.2) {
                    action_pending = false;
                    RCLCPP_WARN(nh->get_logger(), "Action rejected: no fresh joint sample after preflight.");
                }
                return;
            }
            Eigen::Isometry3d T_BG_current =
                get_current_tcp_pose();

            Eigen::Vector3d p_start(xs, ys, zs);

            Eigen::Quaterniond q_current(
                T_BG_current.linear()
            );
            if (std::chrono::duration<double>(SteadyClock::now() - validated_at).count() > 0.2 ||
                (joint_positions - validated_start_joints).cwiseAbs().maxCoeff() > 0.002 ||
                joint_velocities.cwiseAbs().maxCoeff() > PREFLIGHT_MAX_START_SPEED ||
                (T_BG_current.translation() - p_start).norm()
                > 0.001 || q_current.normalized().angularDistance(q_start)> 0.01) 
                {
                action_pending = false;
                RCLCPP_WARN(nh->get_logger(), "Action rejected: initial state changed after preflight.");
                return;
            }
            action_pending  = false;
            completed_hold  = false;
            executing       = true;
            step_start_time = nh->now();
            RCLCPP_INFO(nh->get_logger(), "[smooth_traj_node] Executing step (T=%.2f s) ...", T);
        }

        // ── interpolate and publish ───────────────────────────────────────────
        // Interpolate using elapsed ROS time, not the number of timer ticks.
        if (executing) {
            double elapsed = (nh->now() - step_start_time).seconds();
            double Rho      = elapsed / T;
            bool   finished  = Rho >= 1.0;
            Rho = std::min(std::max(Rho, 0.0), 1.0);

            // Same 5th-order polynomial timing law as smooth_traj.h, now
            // parameterised directly by time fraction Rho instead of a step
            // count, and shared by both position and the orientation slerp.
            double Sigma = 10.0*std::pow(Rho,3) - 15.0*std::pow(Rho,4) + 6.0*std::pow(Rho,5);

            KDL::Frame frame = trajectory_frame(Sigma);
            lwr_controllers::msg::PoseRPY candidate;
            candidate.id = 0;
            candidate.position.x = frame.p.x();
            candidate.position.y = frame.p.y();
            candidate.position.z = frame.p.z();
            double roll, pitch, yaw;
            frame.M.GetRPY(roll, pitch, yaw);
            candidate.orientation.roll = roll;
            candidate.orientation.pitch = pitch;
            candidate.orientation.yaw = yaw;

            if (!check_predictive_safety(candidate)) {
                trigger_motion_fault("Predictive safety check failed during execution.");
                return;
            }
            command_msg = candidate;
            publish_tcp_command(command_msg);
            if(motion_fault) return;

            if (finished) {
            executing = false;
            settling = true;
            within_tolerance = false;
            settling_start_time = nh->now();

            RCLCPP_INFO(nh->get_logger(), "Interpolation completed. Waiting for convergence...");
        }
        }
        else if (settling) {
            double settling_elapsed = (nh->now() - settling_start_time).seconds();

            if (is_target_reached()) {
                if (!within_tolerance) {
                    within_tolerance = true;
                    tolerance_start_time = nh->now();
                }

                if ((nh->now() - tolerance_start_time).seconds() >= SETTLING_DURATION) {
                    settling = false;
                    completed_hold = true;
                    within_tolerance = false;

                    RCLCPP_INFO(nh->get_logger(), "Target reached. Position error: %.6f m, orientation error: %.6f rad", calculate_position_error(), calculate_orientation_error());
                }
            } else {
                within_tolerance = false;
            }

            if (settling && settling_elapsed >= SETTLING_TIMEOUT) {
                RCLCPP_ERROR(nh->get_logger(), "Motion timeout. Position error: %.6f m, orientation error: %.6f rad", calculate_position_error(), calculate_orientation_error());
                trigger_motion_fault("Target convergence timeout.");
                return;
            }

            if (settling) {
                if (!check_predictive_safety(command_msg)) {
                    trigger_motion_fault("Predictive safety check failed during settling.");
                    return;
                }
                publish_tcp_command(command_msg);
            if(motion_fault) return;
            }
        }
        // Idle after convergence: safety timer streams the final TCP hold.
    }


    // ── action callback ───────────────────────────────────────────────────────
    void callback_action(const geometry_msgs::msg::Twist::ConstSharedPtr  msg) {
        if (!can_accept_action()) return;
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) || !std::isfinite(msg->linear.z) ||
            !std::isfinite(msg->angular.x) || !std::isfinite(msg->angular.y) || !std::isfinite(msg->angular.z)) {
            RCLCPP_WARN(nh->get_logger(), "Action rejected: non-finite input.");
            return;
        }

        // TCP Base control: all increments are expressed in Base axes.
        // Rotation center is the TCP, not the Base origin.
        capture_start_pose();
        Eigen::Matrix3d R_cur = q_start.toRotationMatrix();

        if(hardware_mode_ && (Eigen::Vector3d(msg->linear.x,msg->linear.y,msg->linear.z).norm()>MAX_LINEAR_STEP ||
            Eigen::Vector3d(msg->angular.x,msg->angular.y,msg->angular.z).norm()>MAX_ANGULAR_STEP)) {
            RCLCPP_WARN(nh->get_logger(),"Hardware action exceeds configured step bounds");return;
        }
        // ── Safety clamping ───────────────────────────────────────────────────
        // Linear: preserve direction, clamp magnitude to MAX_LINEAR_STEP
        Eigen::Vector3d dp_base(msg->linear.x, msg->linear.y, msg->linear.z);
        {
            double lin_norm = dp_base.norm();
            if (lin_norm > MAX_LINEAR_STEP) {
                dp_base *= MAX_LINEAR_STEP / lin_norm;
                RCLCPP_WARN(nh->get_logger(), "[smooth_traj_node] Linear step clamped: "
                         "%.4f m -> %.4f m (MAX_LINEAR_STEP)", lin_norm, MAX_LINEAR_STEP);
            }
        }

        // Angular: preserve direction, clamp magnitude to MAX_ANGULAR_STEP
        Eigen::Vector3d da(msg->angular.x, msg->angular.y, msg->angular.z);
        {
            double ang_norm = da.norm();
            if (ang_norm > MAX_ANGULAR_STEP) {
                da *= MAX_ANGULAR_STEP / ang_norm;
                RCLCPP_WARN(nh->get_logger(), "[smooth_traj_node] Angular step clamped: "
                         "%.4f rad -> %.4f rad (MAX_ANGULAR_STEP)", ang_norm, MAX_ANGULAR_STEP);
            }
        }

        // TCP translation along Base axes, independent of rotation.
        xt = xs + dp_base.x();
        yt = ys + dp_base.y();
        zt = zs + dp_base.z();

        // Rotate about Base-aligned axes through the TCP.
        Eigen::Matrix3d R_delta = rpy_to_rotation(da.x(), da.y(), da.z());
        Eigen::Matrix3d R_new = R_delta * R_cur;

        // Extract ZYX Euler angles — must match KDL::Rotation::GetRPY()
        // (kept only for the log line below; interpolation uses q_start/q_target)
        yt_ = std::atan2( R_new(1,0),  R_new(0,0));
        pt  = std::atan2(-R_new(2,0),  std::sqrt(R_new(2,1)*R_new(2,1)
                                                + R_new(2,2)*R_new(2,2)));
        rt  = std::atan2( R_new(2,1),  R_new(2,2));

        q_target = Eigen::Quaterniond(R_new).normalized();
        // Take the shorter arc: q and -q represent the same rotation, but
        // slerp between them is not equivalent — pick whichever target sign
        // is nearest q_start so we never spin the "long way around".
        if (q_start.dot(q_target) < 0.0) {
            q_target.coeffs() *= -1.0;
        }

        T = calculate_duration();
        if (!validate_trajectory()) return;
        action_pending = true;

        RCLCPP_INFO(nh->get_logger(), "Calculated trajectory duration: %.3f s", T);

        RCLCPP_INFO(nh->get_logger(), "[smooth_traj_node] New action received (after clamping):");
        RCLCPP_INFO(nh->get_logger(), "  delta  : dx=%.4f  dy=%.4f  dz=%.4f  "
                 "droll=%.4f  dpitch=%.4f  dyaw=%.4f",
                 dp_base(0), dp_base(1), dp_base(2),
                 da(0), da(1), da(2));
        RCLCPP_INFO(nh->get_logger(), "  target : x=%.4f  y=%.4f  z=%.4f  "
                 "roll=%.4f  pitch=%.4f  yaw=%.4f",
                 xt, yt, zt, rt, pt, yt_);
    }

    void callback_target_pose(const lwr_controllers::msg::PoseRPY::ConstSharedPtr msg) {
        if (!can_accept_action()) return;

        if (msg->id != 0) {
            RCLCPP_WARN(nh->get_logger(), "Only full pose commands (id=0) are supported.");
            return;
        }

        // Capture current EE pose
        capture_start_pose();

        // Read absolute target position
        xt = msg->position.x;
        yt = msg->position.y;
        zt = msg->position.z;

        // Read absolute target orientation
        rt = msg->orientation.roll;
        pt = msg->orientation.pitch;
        yt_ = msg->orientation.yaw;

        // Validate target pose
        if (!std::isfinite(xt) || !std::isfinite(yt) || !std::isfinite(zt) ||
            !std::isfinite(rt) || !std::isfinite(pt) || !std::isfinite(yt_)) {
            RCLCPP_WARN(nh->get_logger(), "Invalid target pose.");
            return;
        }

        // Convert target orientation to quaternion
        q_target = Eigen::Quaterniond(rpy_to_rotation(rt, pt, yt_)).normalized();

        // Absolute target topic still represents flange pose
        Eigen::Isometry3d T_BF_target =
            Eigen::Isometry3d::Identity();

        T_BF_target.linear() =
            q_target.toRotationMatrix();

        T_BF_target.translation() =
            Eigen::Vector3d(xt, yt, zt);

        // Convert absolute flange target to TCP target
        Eigen::Isometry3d T_BG_target =
            T_BF_target * get_flange_to_tcp();

        xt = T_BG_target.translation().x();
        yt = T_BG_target.translation().y();
        zt = T_BG_target.translation().z();

        q_target = Eigen::Quaterniond(
            T_BG_target.linear()
        ).normalized();

        // Check translation and rotation distance
        double linear_distance = Eigen::Vector3d(xt - xs, yt - ys, zt - zs).norm();
        double angular_distance = q_start.angularDistance(q_target);

        if (linear_distance > MAX_LINEAR_STEP || angular_distance > MAX_ANGULAR_STEP) {
            RCLCPP_WARN(nh->get_logger(), "Target exceeds step limits: %.4f m, %.4f rad.", linear_distance, angular_distance);
            return;
        }

        // Select shortest rotation arc
        if (q_start.dot(q_target) < 0.0) {
            q_target.coeffs() *= -1.0;
        }

        T = calculate_duration();
        if (!validate_trajectory()) return;
        action_pending = true;

        RCLCPP_INFO(nh->get_logger(), "Calculated trajectory duration: %.3f s", T);

        RCLCPP_INFO(nh->get_logger(), "Absolute flange target converted: TCP x=%.4f, y=%.4f, z=%.4f, flange roll=%.4f, pitch=%.4f, yaw=%.4f", xt, yt, zt, rt, pt, yt_);
    }

    // Joint state callback
    void callback_joint_states(const sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        if (msg->name.size() != msg->position.size() || msg->name.size() != msg->velocity.size()) {
            joint_state_initialized = false;
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 1000, "Invalid joint state message.");
            return;
        }

        // Map joint names to message indices
        std::map<std::string, size_t> index;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            index[msg->name[i]] = i;
        }

        Eigen::Matrix<double, 7, 1> positions, velocities;

        // Reorder joint states according to the expected joint order
        for (size_t i = 0; i < NUM_JOINTS; ++i) {
            auto it = index.find(joint_names[i]);

            if (it == index.end()) {
                joint_state_initialized = false;
                RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 1000, "Missing joint: %s", joint_names[i].c_str());
                return;
            }

            positions(i) = msg->position[it->second];
            velocities(i) = msg->velocity[it->second];
        }

        if (!positions.allFinite() || !velocities.allFinite()) {
            joint_state_initialized = false;
            RCLCPP_WARN(nh->get_logger(), "Non-finite joint state received.");
            return;
        }

        joint_positions = positions;
        joint_velocities = velocities;
        last_joint_state_time = std::chrono::steady_clock::now();

        if (!joint_state_initialized) {
            joint_state_initialized = true;
            RCLCPP_INFO(nh->get_logger(), "Joint states initialized successfully.");
        }

        // Only store the measured sample. Timer/action performs FK and SVD.
        joint_header_ = msg->header;
        ++joint_generation_;
    }


    // ── pose callback (runs at whatever rate /cartesian_position/pose/end_effector
    //    publishes, measured ~200 Hz — trajectory timing does not depend on this) ──
    // Optional external pose subscription: store only; never execute motion here.
    void callback_pose(const lwr_controllers::msg::PoseRPYStamped::ConstSharedPtr pose_msg) {
        const auto& p = pose_msg->pose;
        const Eigen::Vector3d xyz(p.position.x, p.position.y, p.position.z);
        const Eigen::Vector3d rpy(p.orientation.roll, p.orientation.pitch, p.orientation.yaw);
        if (!xyz.allFinite() || !rpy.allFinite()) {
            external_pose_valid_ = false;
            RCLCPP_WARN_THROTTLE(nh->get_logger(), *nh->get_clock(), 1000,
                "Invalid external flange pose; diagnostic sample ignored.");
            return;
        }
        external_position_ = xyz;
        external_rotation_ = Eigen::Quaterniond(rpy_to_rotation(rpy.x(), rpy.y(), rpy.z())).normalized();
        external_header_ = pose_msg->header;
        last_pose_time = std::chrono::steady_clock::now();
        external_pose_valid_ = external_rotation_.coeffs().allFinite();
        ++external_generation_;
    }
};

int main(int argc, char **argv)
{
    try {
        std::vector<std::string> args(argv,argv+argc);
        if(std::find(args.begin(),args.end(),"--params-file")==args.end()) {
            bool real_requested=false;
            for(const auto& arg:args) {
                if(arg=="use_sim_time:=false") real_requested=true;
                else if(arg=="use_sim_time:=true") real_requested=false;
            }
            std::string yaml=ament_index_cpp::get_package_share_directory("gripper_trajectory")+"/config/robot_description.yaml";
            if(real_requested) {
                const char* home=std::getenv("HOME");
                if(!home) throw std::runtime_error("HOME not set");
                yaml=std::string(home)+"/.config/lwr_tcp/generated/smooth_traj_real.yaml";
                if(!std::ifstream(yaml).good()) throw std::runtime_error("Complete the one-time TCP setup first");
            }
            const auto pos=std::find(args.begin(),args.end(),"--ros-args");
            if(pos!=args.end()) args.insert(pos+1,{"--params-file",yaml});
            else args.insert(args.begin()+1,{"--ros-args","--params-file",yaml,"--"});
        }
        std::vector<const char*> av;for(const auto& a:args) av.push_back(a.c_str());av.push_back(nullptr);
        rclcpp::init(static_cast<int>(args.size()),av.data());
        SmoothTrajNode node;rclcpp::spin(node.node());rclcpp::shutdown();return 0;
    } catch(const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("smooth_traj_node"),"%s",e.what());
        if(rclcpp::ok())rclcpp::shutdown();return 1;
    }
}
