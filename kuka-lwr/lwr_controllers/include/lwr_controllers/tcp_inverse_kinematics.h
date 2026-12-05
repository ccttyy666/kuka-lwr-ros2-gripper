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
// Gazebo-only experimental position-interface controller. A command is a TCP
// pose in lwr_base_link, NOT a flange pose. Independent clutch, mapping-enable
// and planner-active heartbeats gate motion. No physical E-stop guarantee.
class TcpInverseKinematics final : public controller_interface::KinematicChainControllerBase<PositionInterface> {
public:
    bool configure(NodeParameters&) override;
    void starting(const rclcpp::Time&) override;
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
        bool clutch=false,enabled=false,active=false,release=false,low=false,armed=false,valid=false;
        unsigned long long epoch=0;
        Time ct{},et{},at{},gt{};
        Pose goal=Pose::Identity();
        V6 ff=V6::Zero();
        double stamp=0.;
    };
    std::mutex mutex_;
    Input input_,snapshot_;
    unsigned long long blocked_epoch_=0;
    bool tracking_=false,braking_=false;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
    KDL::Jacobian J_{7};
    KDL::JntArray qk_{7};
    Pose T_FG_=Pose::Identity();
    V7 qcmd_=V7::Zero(),qprev_=V7::Zero(),lo_=V7::Zero(),hi_=V7::Zero(),speed_=V7::Zero(),hard_speed_=V7::Zero();
    double kp_=6.,kr_=4.,weight_=2.,timeout_=0.15,ff_v_=0.08,ff_w_=0.2;
    rclcpp::Subscription<Target>::SharedPtr goal_sub_;
    rclcpp::Subscription<Bool>::SharedPtr clutch_sub_,enable_sub_,active_sub_;
    static V3 logR(const Eigen::Matrix3d& R);
    static V3 cap(const V3& v,double max);
    static bool fresh(Time t,Time now,double timeout);
    void signal(bool value,int which);
    void goal(const Target& m);
    void write(const V7& q);
    void stopAt(const V7& q);
};
}
#endif
