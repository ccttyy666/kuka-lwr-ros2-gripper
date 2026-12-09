#ifndef LWR_CONTROLLERS_TCP_INVERSE_KINEMATICS_H
#define LWR_CONTROLLERS_TCP_INVERSE_KINEMATICS_H
#include "KinematicChainControllerBase.h"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <chrono>
#include <memory>
#include <mutex>

namespace lwr_controllers {
// Generic experimental TCP position controller with separate commissioning profiles.
// Commands are absolute TCP poses in lwr_base_link. No task-specific inputs.
class TcpInverseKinematics final : public controller_interface::KinematicChainControllerBase<PositionInterface> {
public:
    bool configure(NodeParameters&) override;
    void starting(const rclcpp::Time&) override;
    controller_interface::return_type update(const rclcpp::Time&,const rclcpp::Duration&) override;
    void update_command(const rclcpp::Time&, const rclcpp::Duration&) override;
private:
    using Clock=std::chrono::steady_clock;
    using Time=Clock::time_point;
    using V3=Eigen::Vector3d;
    using V6=Eigen::Matrix<double,6,1>;
    using V7=Eigen::Matrix<double,7,1>;
    using M67=Eigen::Matrix<double,6,7>;
    using Pose=Eigen::Isometry3d;
    using Target=geometry_msgs::msg::PoseStamped;
    using Bool=std_msgs::msg::Bool;
    struct Input {
        bool valid=false;
        Time gt{};
        Pose goal=Pose::Identity();
        V6 ff=V6::Zero();
        double stamp=0.;
    };
    std::mutex mutex_;
    Input input_,snapshot_;
    // Hard failures latch until controller reactivation. A watchdog stop
    // may resume only on a command received after braking has completed.
    bool hard_fault_=false;
    bool hardware_mode_=false, watchdog_latched_=false;
    std::atomic<bool> bad_stream_{false};
    V7 operating_lo_=V7::Zero(), operating_hi_=V7::Zero();
    double joint_cap_=0.5,joint_acc_=2.0,margin_=0.0873,sigma_stop_=0.01,sigma_warn_=0.1,max_lead_=0.02;
    double tcp_v_=0.12,tcp_w_=0.35,max_pe_=0.35,max_re_=1.5,max_dt_=0.05;
    double lambda_min_=0.01,lambda_max_=0.3,start_speed_=0.01;
    Time resume_after_{};
    bool tracking_=false,braking_=false;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
    KDL::Jacobian J_{7};
    KDL::JntArray qk_{7};
    Pose T_FG_=Pose::Identity();
    V7 qcmd_=V7::Zero(),qprev_=V7::Zero(),lo_=V7::Zero(),hi_=V7::Zero(),speed_=V7::Zero(),hard_speed_=V7::Zero();
    double kp_=6.,kr_=4.,weight_=2.,timeout_=0.15,ff_v_=0.08,ff_w_=0.2;
    rclcpp::Subscription<Target>::SharedPtr goal_sub_;
    static V3 logR(const Eigen::Matrix3d& R);
    static V3 cap(const V3& v,double max);
    static bool fresh(Time t,Time now,double timeout);
    void goal(const Target& m);
    void write(const V7& q);
    void stopAt(const V7& q);
};
}
#endif
