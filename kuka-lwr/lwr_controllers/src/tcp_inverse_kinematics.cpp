#include <lwr_controllers/tcp_inverse_kinematics.h>
#include <pluginlib/class_list_macros.hpp>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

namespace lwr_controllers {
namespace {
constexpr double joint_cap=0.5; // Preserve original controller's joint speed cap.
constexpr double joint_acc=2.0; // Preserve original joint acceleration cap.
constexpr double margin=0.0873;
constexpr double sigma_stop=0.01;
constexpr double sigma_warn=0.1;
constexpr double max_lead=0.02; // Bound position setpoint lead over measured joints.
}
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
    if(!sim) {RCLCPP_ERROR(n.node()->get_logger(),"TCP controller requires simulation configuration");return false;}
    std::string root,tip,xml;
    if(!n.getParam("root_name",root)||!n.getParam("tip_name",tip)||!n.getParam("robot_description",xml)||root!="lwr_base_link"||tip!="lwr_7_link") return false;
    std::vector<double> p,R;
    if(!n.getParam("tcp_translation",p)||!n.getParam("tcp_rotation_matrix",R)||p.size()!=3||R.size()!=9) return false;
    for(int i=0;i<3;++i){T_FG_.translation()(i)=p[i];for(int j=0;j<3;++j)T_FG_.linear()(i,j)=R[3*i+j];}
    if(!T_FG_.matrix().allFinite()||!(T_FG_.linear().transpose()*T_FG_.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-8)||std::abs(T_FG_.linear().determinant()-1)>1e-8)return false;
    n.getParam("tcp_position_gain",kp_);n.getParam("tcp_orientation_gain",kr_);n.getParam("tcp_position_weight",weight_);
    n.getParam("command_timeout",timeout_);n.getParam("feedforward_linear_cap",ff_v_);n.getParam("feedforward_angular_cap",ff_w_);
    if(!std::isfinite(kp_)||kp_<=0||kp_>10||!std::isfinite(kr_)||kr_<=0||kr_>10||!std::isfinite(weight_)||weight_<1||weight_>4||!std::isfinite(timeout_)||timeout_<0.05||timeout_>0.2||!std::isfinite(ff_v_)||ff_v_<=0||ff_v_>0.2||!std::isfinite(ff_w_)||ff_w_<=0||ff_w_>0.5)return false;
    urdf::Model model;if(!model.initString(xml))return false;
    for(int i=0;i<7;++i){auto j=model.getJoint(joint_handles_[i].name);if(!j||!j->limits||!std::isfinite(j->limits->velocity)||j->limits->velocity<=0)return false;lo_(i)=joint_limits_.min(i);hi_(i)=joint_limits_.max(i);hard_speed_(i)=j->limits->velocity;speed_(i)=std::min(joint_cap,hard_speed_(i));if(!std::isfinite(lo_(i))||!std::isfinite(hi_(i))||hi_(i)-lo_(i)<=2*margin)return false;}
    fk_=std::make_unique<KDL::ChainFkSolverPos_recursive>(kdl_chain_);jac_=std::make_unique<KDL::ChainJntToJacSolver>(kdl_chain_);
    goal_sub_=n.node()->create_subscription<Target>("/lwr/tcp_inverse_kinematics/command",1,[this](Target::ConstSharedPtr m){goal(*m);});
    clutch_sub_=n.node()->create_subscription<Bool>("/teleop/clutch",1,[this](Bool::ConstSharedPtr m){signal(m->data,0);});
    enable_sub_=n.node()->create_subscription<Bool>("/teleop/enabled",1,[this](Bool::ConstSharedPtr m){signal(m->data,1);});
    active_sub_=n.node()->create_subscription<Bool>("/teleop/planner_active",1,[this](Bool::ConstSharedPtr m){signal(m->data,2);});
    RCLCPP_INFO(n.node()->get_logger(),"Experimental TCP IK configured (Gazebo only). Release pedal before enabling.");return true;
}
void TcpInverseKinematics::starting(const rclcpp::Time&) {
    std::lock_guard<std::mutex> lock(mutex_);input_=Input{};snapshot_=Input{};blocked_epoch_=0;tracking_=false;braking_=false;qprev_.setZero();
    for(int i=0;i<7;++i){qcmd_(i)=joint_handles_[i].getPosition();if(!std::isfinite(qcmd_(i))||qcmd_(i)<lo_(i)||qcmd_(i)>hi_(i))throw std::runtime_error("Invalid joint state at TCP controller activation");}
    write(qcmd_);
}
void TcpInverseKinematics::signal(bool value,int which) {
    const auto now=Clock::now();std::lock_guard<std::mutex> lock(mutex_);auto& s=input_;
    // Any heartbeat gap invalidates the current arm. A fresh release and low
    // enable heartbeat must be observed before another rising pedal edge.
    Time old=which==0?s.ct:which==1?s.et:s.at;
    if(old!=Time{}&&!fresh(old,now,timeout_)){s.armed=false;s.valid=false;s.release=false;s.low=false;}
    if(which==0){const bool previous=s.clutch;s.clutch=value;s.ct=now;
        if(!value){s.release=true;s.armed=false;s.valid=false;s.ff.setZero();}
        else if(!previous&&s.release&&s.low){++s.epoch;s.armed=true;s.valid=false;s.release=false;s.low=false;}
    }else if(which==1){s.enabled=value;s.et=now;if(!value){if(!s.clutch)s.low=true;else s.armed=false;s.valid=false;s.ff.setZero();}}
    else{const bool was=s.active;s.active=value;s.at=now;if(!value){s.valid=false;s.ff.setZero();if(was&&s.clutch)s.armed=false;}}
}
void TcpInverseKinematics::goal(const Target& m) {
    const auto now=Clock::now();std::lock_guard<std::mutex> lock(mutex_);auto& s=input_;
    if(!s.armed||!s.clutch||!s.enabled||!s.active||!fresh(s.ct,now,timeout_)||!fresh(s.et,now,timeout_)||!fresh(s.at,now,timeout_))return;
    Eigen::Quaterniond q(m.pose.orientation.w,m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z);
    V3 p(m.pose.position.x,m.pose.position.y,m.pose.position.z);
    const double stamp=static_cast<double>(m.header.stamp.sec)+1e-9*m.header.stamp.nanosec;
    if(m.header.frame_id!="lwr_base_link"||!p.allFinite()||!q.coeffs().allFinite()||std::abs(q.norm()-1)>0.01||stamp<=0){s.valid=false;s.armed=false;return;}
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
    if(!q.allFinite()||!qd.allFinite()){blocked_epoch_=snapshot_.epoch;tracking_=false;braking_=false;qprev_.setZero();write(qcmd_);return;}
    {std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);if(lock.owns_lock())snapshot_=input_;}
    const auto& s=snapshot_;
    if(!std::isfinite(dt)||dt<=0||dt>0.05||emergency_stop_.load()||(q.array()<lo_.array()).any()||(q.array()>hi_.array()).any()||(qd.array().abs()>hard_speed_.array()).any()) {blocked_epoch_=s.epoch;stopAt(q);return;}
    qk_.data=q;KDL::Frame f;
    if(fk_->JntToCart(qk_,f)<0||jac_->JntToJac(qk_,J_)<0||!J_.data.allFinite()){blocked_epoch_=s.epoch;stopAt(q);return;}
    const M67 JF=J_.data;Eigen::JacobiSVD<M67> sf(JF,Eigen::ComputeFullU|Eigen::ComputeFullV);
    const double sig=sf.singularValues().minCoeff();
    if(!std::isfinite(sig)||sig<sigma_stop){blocked_epoch_=s.epoch;stopAt(q);return;}
    const bool live=s.armed&&s.epoch!=blocked_epoch_&&s.clutch&&s.enabled&&s.active&&s.valid&&fresh(s.ct,now,timeout_)&&fresh(s.et,now,timeout_)&&fresh(s.at,now,timeout_)&&fresh(s.gt,now,timeout_);
    V7 desired=V7::Zero();
    if(braking_ && live) blocked_epoch_=s.epoch; // Require a new press after braking.
    if(!live){
        if(tracking_){ // Quick stop: abandon the old Cartesian target. Brake from measured motion.
            blocked_epoch_=s.epoch;tracking_=false;braking_=true;qcmd_=q;qprev_=qd.cwiseMax(-speed_).cwiseMin(speed_);
        }
        if(!braking_){write(qcmd_);return;}
    }else if(!braking_){
        if(!tracking_){qcmd_=q;qprev_.setZero();tracking_=true;}
        double x,y,z,w;f.M.GetQuaternion(x,y,z,w);Pose F=Pose::Identity();F.linear()=Eigen::Quaterniond(w,x,y,z).normalized().toRotationMatrix();F.translation()=V3(f.p.x(),f.p.y(),f.p.z());
        const Pose G=F*T_FG_;const V3 r=F.linear()*T_FG_.translation();
        M67 JG=JF;
        // Shift the Jacobian reference point, retaining base-frame axes.
        for(int i=0;i<7;++i){const V3 omega=JF.block<3,1>(3,i);JG.block<3,1>(0,i)+=omega.cross(r);}
        V6 e;e.head<3>()=s.goal.translation()-G.translation();e.tail<3>()=logR(s.goal.linear()*G.linear().transpose());
        if(!e.allFinite()||e.head<3>().norm()>0.35||e.tail<3>().norm()>1.5){blocked_epoch_=s.epoch;stopAt(q);return;}
        V6 twist;twist.head<3>()=cap(s.ff.head<3>()+kp_*e.head<3>(),0.12);twist.tail<3>()=cap(s.ff.tail<3>()+kr_*e.tail<3>(),0.35);
        // Weighted DLS gives TCP position more influence, not strict task priority.
        JG.topRows<3>()*=weight_;twist.head<3>()*=weight_;
        Eigen::JacobiSVD<M67> svd(JG,Eigen::ComputeFullU|Eigen::ComputeFullV);
        const auto singular=svd.singularValues();const double ratio=std::clamp(sig/sigma_warn,0.,1.);
        const double damping=0.01+0.29*(1-ratio)*(1-ratio);
        V6 inv;for(int i=0;i<6;++i)inv(i)=singular(i)/(singular(i)*singular(i)+damping*damping);
        desired=svd.matrixV().leftCols<6>()*inv.asDiagonal()*svd.matrixU().transpose()*twist;
        if(!desired.allFinite()){blocked_epoch_=s.epoch;stopAt(q);return;}
        // Scale the entire joint velocity vector, preserving its direction.
        double scale=1.;for(int i=0;i<7;++i)if(std::abs(desired(i))>speed_(i))scale=std::min(scale,speed_(i)/std::abs(desired(i)));
        desired*=scale*ratio;
    }
    // Acceleration-bounded change; safety clamps below override smoothness.
    const V7 dv=desired-qprev_;const double peak=dv.cwiseAbs().maxCoeff();
    V7 velocity=qprev_+dv*std::min(1.,joint_acc*dt/std::max(peak,1e-12));
    double scale=1.;for(int i=0;i<7;++i){if(velocity(i)>0)scale=std::min(scale,std::clamp((hi_(i)-std::max(q(i),qcmd_(i)))/margin,0.,1.));else if(velocity(i)<0)scale=std::min(scale,std::clamp((std::min(q(i),qcmd_(i))-lo_(i))/margin,0.,1.));}
    velocity*=scale;
    V7 next=(qcmd_+velocity*dt).cwiseMax(q-V7::Constant(max_lead)).cwiseMin(q+V7::Constant(max_lead)).cwiseMax(lo_).cwiseMin(hi_);
    qprev_=(next-qcmd_)/dt;qcmd_=next;write(qcmd_);
    if(braking_&&velocity.cwiseAbs().maxCoeff()<1e-6){braking_=false;qprev_.setZero();}
}
}
PLUGINLIB_EXPORT_CLASS(lwr_controllers::TcpInverseKinematics,controller_interface::ControllerInterface)
