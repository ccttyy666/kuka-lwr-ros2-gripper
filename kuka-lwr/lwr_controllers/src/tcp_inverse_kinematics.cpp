#include <lwr_controllers/tcp_inverse_kinematics.h>
#include <pluginlib/class_list_macros.hpp>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

namespace lwr_controllers {
TcpInverseKinematics::V3 TcpInverseKinematics::logR(const Eigen::Matrix3d& R) {
    Eigen::AngleAxisd a(R); return a.axis()*a.angle();
}
TcpInverseKinematics::V3 TcpInverseKinematics::cap(const V3& v,double max) {
    const double n=v.norm(); if(n>max) return v*(max/n); return v;
}
bool TcpInverseKinematics::fresh(Time t,Time now,double timeout) {
    return t!=Time{} && std::chrono::duration<double>(now-t).count()<=timeout;
}
bool TcpInverseKinematics::configure(NodeParameters& n) {
    if(!controller_interface::KinematicChainControllerBase<PositionInterface>::configure(n)) return false;
    if(kdl_chain_.getNrOfJoints()!=7) return false;
    bool sim=false; n.getParam("use_sim_time",sim);
    std::string deployment="simulation";
    n.getParam("deployment_mode",deployment);
    if(deployment!="simulation" && deployment!="hardware") return false;
    hardware_mode_=deployment=="hardware";
    bool authorized=false; n.getParam("hardware_motion_enabled",authorized);
    if(sim==hardware_mode_ || (hardware_mode_ && !authorized)) {
        RCLCPP_ERROR(n.node()->get_logger(),"TCP profile/clock mismatch or hardware motion disabled");return false;
    }
    std::string root,tip,xml;
    if(!n.getParam("root_name",root)||!n.getParam("tip_name",tip)||!n.getParam("robot_description",xml)||root!="lwr_base_link"||tip!="lwr_7_link") return false;
    const bool real_model=(xml.find("lwr_hw/LWRSystemHardware")!=std::string::npos || xml.find("lwr_hw/LWRHWFRI")!=std::string::npos);
    const bool gazebo_model=xml.find("lwr_hw/LWRHWGazebo")!=std::string::npos;
    if((hardware_mode_ && (!real_model || gazebo_model)) || (!hardware_mode_ && real_model)) {
        RCLCPP_ERROR(n.node()->get_logger(),"TCP profile does not match robot_description hardware plugin");return false;
    }
    auto param=[&](const char* key,double& value,double ceiling=0.) {
        const bool supplied=n.getParam(key,value);
        if((hardware_mode_ && !supplied)||!std::isfinite(value)||value<=0.|| (ceiling>0. && value>ceiling))
            throw std::runtime_error(std::string("Invalid/missing TCP parameter: ")+key);
    };
    param("max_joint_velocity",joint_cap_,0.5); param("max_joint_acceleration",joint_acc_,2.0);
    param("joint_limit_margin",margin_); param("sigma_critical",sigma_stop_); param("sigma_warning",sigma_warn_);
    param("max_joint_position_lead",max_lead_,0.02);
    param("max_tcp_linear_velocity",tcp_v_,0.12); param("max_tcp_angular_velocity",tcp_w_,0.35);
    param("max_position_error",max_pe_,0.35); param("max_orientation_error",max_re_,1.5);
    param("max_update_period",max_dt_,0.05); param("lambda_min",lambda_min_);param("lambda_max",lambda_max_);
    param("max_activation_joint_speed",start_speed_,0.03);
    if(sigma_stop_>=sigma_warn_ || lambda_min_>lambda_max_) return false;
    std::vector<double> op_lo,op_hi;
    if(hardware_mode_ && (!n.getParam("joint_lower_limits",op_lo)||!n.getParam("joint_upper_limits",op_hi)||op_lo.size()!=7||op_hi.size()!=7)) return false;
    std::vector<double> p,R;
    if(!n.getParam("tcp_translation",p)||!n.getParam("tcp_rotation_matrix",R)||p.size()!=3||R.size()!=9) return false;
    for(int i=0;i<3;++i){T_FG_.translation()(i)=p[i];for(int j=0;j<3;++j)T_FG_.linear()(i,j)=R[3*i+j];}
    if(!T_FG_.matrix().allFinite()||!(T_FG_.linear().transpose()*T_FG_.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-8)||std::abs(T_FG_.linear().determinant()-1)>1e-8)return false;
    param("tcp_position_gain",kp_,10.);param("tcp_orientation_gain",kr_,10.);param("tcp_position_weight",weight_,4.);
    param("command_timeout",timeout_,0.2);param("feedforward_linear_cap",ff_v_,0.2);param("feedforward_angular_cap",ff_w_,0.5);
    if(!std::isfinite(kp_)||kp_<=0||kp_>10||!std::isfinite(kr_)||kr_<=0||kr_>10||!std::isfinite(weight_)||weight_<1||weight_>4||!std::isfinite(timeout_)||timeout_<0.05||timeout_>0.2||!std::isfinite(ff_v_)||ff_v_<=0||ff_v_>0.2||!std::isfinite(ff_w_)||ff_w_<=0||ff_w_>0.5)return false;
    urdf::Model model;if(!model.initString(xml))return false;
    for(int i=0;i<7;++i){auto j=model.getJoint(joint_handles_[i].name);if(!j||!j->limits||!std::isfinite(j->limits->velocity)||j->limits->velocity<=0)return false;lo_(i)=joint_limits_.min(i);hi_(i)=joint_limits_.max(i);hard_speed_(i)=j->limits->velocity;speed_(i)=std::min(joint_cap_,hard_speed_(i));if(!std::isfinite(lo_(i))||!std::isfinite(hi_(i))||hi_(i)-lo_(i)<=2*margin_)return false;}
    operating_lo_=lo_;operating_hi_=hi_;
    const std::vector<std::string> expected_joints{"lwr_a1_joint","lwr_a2_joint","lwr_e1_joint","lwr_a3_joint","lwr_a4_joint","lwr_a5_joint","lwr_a6_joint"};
    if(hardware_mode_) for(int i=0;i<7;++i) {
        if(joint_handles_[i].name!=expected_joints[i])return false;
        if(!std::isfinite(op_lo[i])||!std::isfinite(op_hi[i])||op_lo[i]<lo_(i)||op_hi[i]>hi_(i)||op_hi[i]-op_lo[i]<=2*margin_) return false;
        operating_lo_(i)=op_lo[i];operating_hi_(i)=op_hi[i];
    }
    fk_=std::make_unique<KDL::ChainFkSolverPos_recursive>(kdl_chain_);jac_=std::make_unique<KDL::ChainJntToJacSolver>(kdl_chain_);
    goal_sub_=n.node()->create_subscription<Target>("~/command",1,
        [this](Target::ConstSharedPtr m){goal(*m);});
    RCLCPP_INFO(n.node()->get_logger(),"Generic TCP IK configured; verify deployment profile and independent stop");return true;
}
void TcpInverseKinematics::starting(const rclcpp::Time&) {
    std::lock_guard<std::mutex> lock(mutex_);input_=Input{};snapshot_=Input{};hard_fault_=false;watchdog_latched_=false;bad_stream_.store(false);resume_after_=Clock::now();tracking_=false;braking_=false;qprev_.setZero();
    for(int i=0;i<7;++i){qcmd_(i)=joint_handles_[i].getPosition();if(!std::isfinite(qcmd_(i))||qcmd_(i)<lo_(i)||qcmd_(i)>hi_(i))throw std::runtime_error("Invalid joint state at TCP controller activation");}
    if(hardware_mode_) {
        if(emergency_stop_.load()) throw std::runtime_error("Emergency stop asserted");
        for(int i=0;i<7;++i) {
            const double v=joint_handles_[i].getVelocity();
            if(!std::isfinite(v)||std::abs(v)>start_speed_||qcmd_(i)<operating_lo_(i)||qcmd_(i)>operating_hi_(i))
                throw std::runtime_error("Hardware activation requires stationary joints within approved envelope");
        }
    }
    write(qcmd_);
}
// Do not use the legacy adapter's automatic starting() reset on E-stop.
// A hardware stop remains latched until deliberate controller reactivation.
controller_interface::return_type TcpInverseKinematics::update(const rclcpp::Time& t,const rclcpp::Duration& p) {
    if(!hardware_mode_) return controller_interface::KinematicChainControllerBase<PositionInterface>::update(t,p);
    try {update_command(t,p);return controller_interface::return_type::OK;}
    catch(const std::exception& e){RCLCPP_ERROR(nh_.node()->get_logger(),"TCP update failed: %s",e.what());return controller_interface::return_type::ERROR;}
}
void TcpInverseKinematics::goal(const Target& m) {
    const auto now=Clock::now();std::lock_guard<std::mutex> lock(mutex_);auto& s=input_;
    // A receive gap is also detected if callbacks resume before update sees it.
    if(hardware_mode_ && s.valid && !fresh(s.gt,now,timeout_)) bad_stream_.store(true);
    // Advisory ROS graph guard: both planners must never publish concurrently.
    if(emergency_stop_.load() || nh_.node()->count_publishers("/lwr/tcp_inverse_kinematics/command")!=1) {
        if(hardware_mode_) bad_stream_.store(true);
        s.valid=false; s.ff.setZero(); return;
    }
    Eigen::Quaterniond q(m.pose.orientation.w,m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z);
    V3 p(m.pose.position.x,m.pose.position.y,m.pose.position.z);
    const double stamp=static_cast<double>(m.header.stamp.sec)+1e-9*m.header.stamp.nanosec;
    const double age=nh_.node()->now().seconds()-stamp;
    if(m.header.frame_id!="lwr_base_link"||!p.allFinite()||!q.coeffs().allFinite()||std::abs(q.norm()-1)>0.01||stamp<=0||!std::isfinite(age)||age < -0.05||age>timeout_){if(hardware_mode_) bad_stream_.store(true);s.valid=false;s.ff.setZero();return;}
    Pose next=Pose::Identity();next.translation()=p;next.linear()=q.normalized().toRotationMatrix();
    V6 ff=V6::Zero();const double dt=stamp-s.stamp;
    // Differentiate only successive fresh reference poses. First command and
    // stale/repeated timestamps have zero feedforward; clamp both norms.
    if(s.valid&&fresh(s.gt,now,timeout_)&&dt>0.001&&dt<=0.1){ff.head<3>()=cap((p-s.goal.translation())/dt,ff_v_);ff.tail<3>()=cap(logR(next.linear()*s.goal.linear().transpose())/dt,ff_w_);}
    s.ff=ff;s.goal=next;s.stamp=stamp;s.gt=now;s.valid=true;
}
void TcpInverseKinematics::write(const V7& q) {for(int i=0;i<7;++i)joint_handles_[i].setCommand(q(i));}
void TcpInverseKinematics::stopAt(const V7& q) {qcmd_=q.cwiseMax(lo_).cwiseMin(hi_);qprev_.setZero();tracking_=false;braking_=false;write(qcmd_);}
void TcpInverseKinematics::update_command(const rclcpp::Time&,const rclcpp::Duration& period) {
    V7 q,qd;for(int i=0;i<7;++i){q(i)=joint_handles_[i].getPosition();qd(i)=joint_handles_[i].getVelocity();}
    const double dt=period.seconds();const auto now=Clock::now();
    if(!q.allFinite()||!qd.allFinite()){hard_fault_=true;tracking_=false;braking_=false;qprev_.setZero();write(qcmd_);return;}
    {std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);if(lock.owns_lock())snapshot_=input_;}
    const auto& s=snapshot_;
    if(hard_fault_) {
        RCLCPP_ERROR_THROTTLE(nh_.node()->get_logger(),*nh_.node()->get_clock(),2000,"TCP controller fault latched; verify independent robot stop before recovery");
        write(qcmd_);return;
    }
    if(!std::isfinite(dt)||dt<=0||dt>max_dt_||emergency_stop_.load()||(q.array()<lo_.array()).any()||(q.array()>hi_.array()).any()||(qd.array().abs()>hard_speed_.array()).any()||
       (hardware_mode_ && ((q.array()<operating_lo_.array()).any()||(q.array()>operating_hi_.array()).any()||(qd.array().abs()>speed_.array()).any()))) {hard_fault_=true;stopAt(q);return;}
    qk_.data=q;KDL::Frame f;
    if(fk_->JntToCart(qk_,f)<0||jac_->JntToJac(qk_,J_)<0||!J_.data.allFinite()){hard_fault_=true;stopAt(q);return;}
    const M67 JF=J_.data;Eigen::JacobiSVD<M67> sf(JF,Eigen::ComputeFullU|Eigen::ComputeFullV);
    const double sig=sf.singularValues().minCoeff();
    if(!std::isfinite(sig)||sig<sigma_stop_){hard_fault_=true;stopAt(q);return;}
    const bool live=!watchdog_latched_ && !bad_stream_.load() && s.valid && fresh(s.gt,now,timeout_) && s.gt>resume_after_;
    if(hardware_mode_ && bad_stream_.load() && !tracking_ && !braking_) {hard_fault_=true;stopAt(q);return;}
    V7 desired=V7::Zero();
    // Watchdog/invalid input: abandon stale target and brake measured motion.
    // Commands arriving during braking cannot interrupt it.
    if(!live && tracking_) {
        if(hardware_mode_) {watchdog_latched_=true;RCLCPP_ERROR(nh_.node()->get_logger(),"TCP watchdog: reactivation required after stop");}
        tracking_=false;braking_=true;qcmd_=q;
        qprev_=qd.cwiseMax(-speed_).cwiseMin(speed_);
    }
    if(braking_) {
        // desired remains zero until the bounded joint braking step finishes.
    } else if(!live) {
        write(qcmd_);return;
    } else {
        if(!tracking_){qcmd_=q;qprev_.setZero();tracking_=true;}
        double x,y,z,w;f.M.GetQuaternion(x,y,z,w);Pose F=Pose::Identity();F.linear()=Eigen::Quaterniond(w,x,y,z).normalized().toRotationMatrix();F.translation()=V3(f.p.x(),f.p.y(),f.p.z());
        const Pose G=F*T_FG_;const V3 r=F.linear()*T_FG_.translation();
        M67 JG=JF;
        // Shift the Jacobian reference point, retaining base-frame axes.
        for(int i=0;i<7;++i){const V3 omega=JF.block<3,1>(3,i);JG.block<3,1>(0,i)+=omega.cross(r);}
        V6 e;e.head<3>()=s.goal.translation()-G.translation();e.tail<3>()=logR(s.goal.linear()*G.linear().transpose());
        if(!e.allFinite()||e.head<3>().norm()>max_pe_||e.tail<3>().norm()>max_re_){hard_fault_=true;stopAt(q);return;}
        V6 twist;twist.head<3>()=cap(s.ff.head<3>()+kp_*e.head<3>(),tcp_v_);twist.tail<3>()=cap(s.ff.tail<3>()+kr_*e.tail<3>(),tcp_w_);
        // Weighted DLS gives TCP position more influence, not strict task priority.
        JG.topRows<3>()*=weight_;twist.head<3>()*=weight_;
        Eigen::JacobiSVD<M67> svd(JG,Eigen::ComputeFullU|Eigen::ComputeFullV);
        const auto singular=svd.singularValues();const double ratio=std::clamp(sig/sigma_warn_,0.,1.);
        const double damping=lambda_min_+(lambda_max_-lambda_min_)*(1-ratio)*(1-ratio);
        V6 inv;for(int i=0;i<6;++i)inv(i)=singular(i)/(singular(i)*singular(i)+damping*damping);
        desired=svd.matrixV().leftCols<6>()*inv.asDiagonal()*svd.matrixU().transpose()*twist;
        if(!desired.allFinite()){hard_fault_=true;stopAt(q);return;}
        // Scale the entire joint velocity vector, preserving its direction.
        double scale=1.;for(int i=0;i<7;++i)if(std::abs(desired(i))>speed_(i))scale=std::min(scale,speed_(i)/std::abs(desired(i)));
        desired*=scale*ratio;
    }
    // Acceleration-bounded change; safety clamps below override smoothness.
    const V7 dv=desired-qprev_;const double peak=dv.cwiseAbs().maxCoeff();
    V7 velocity=qprev_+dv*std::min(1.,joint_acc_*dt/std::max(peak,1e-12));
    double scale=1.;for(int i=0;i<7;++i){if(velocity(i)>0)scale=std::min(scale,std::clamp((operating_hi_(i)-std::max(q(i),qcmd_(i)))/margin_,0.,1.));else if(velocity(i)<0)scale=std::min(scale,std::clamp((std::min(q(i),qcmd_(i))-operating_lo_(i))/margin_,0.,1.));}
    velocity*=scale;
    V7 next=(qcmd_+velocity*dt).cwiseMax(q-V7::Constant(max_lead_)).cwiseMin(q+V7::Constant(max_lead_)).cwiseMax(operating_lo_).cwiseMin(operating_hi_);
    if(hardware_mode_ && (!next.allFinite()||((next-qcmd_).array().abs()>speed_.array()*dt+1e-10).any())) {
        hard_fault_=true;tracking_=false;braking_=false;qprev_.setZero();write(qcmd_);
        RCLCPP_ERROR(nh_.node()->get_logger(),"Joint setpoint step exceeded hardware envelope; independent stop/check required");return;
    }
    qprev_=(next-qcmd_)/dt;qcmd_=next;write(qcmd_);
    if(braking_&&velocity.cwiseAbs().maxCoeff()<1e-6){braking_=false;qprev_.setZero();resume_after_=Clock::now();if(watchdog_latched_) hard_fault_=true;}
}
}
PLUGINLIB_EXPORT_CLASS(lwr_controllers::TcpInverseKinematics,controller_interface::ControllerInterface)
