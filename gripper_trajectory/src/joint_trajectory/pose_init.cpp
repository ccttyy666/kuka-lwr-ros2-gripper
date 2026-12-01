/***********************************************************************
 * Author: Tingyu
 * Filename: pose_init.cpp
 * Function: Move the KUKA LWR arm to a safe home joint configuration
 *           by publishing a single-point trajectory to
 *           joint_trajectory_controller.
 * Node:     rosrun gripper_trajectory pose_init
 ************************************************************************/

#include "rclcpp/rclcpp.hpp"
#include "ultrasound_trajectory/ros_rate.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "control_msgs/msg/joint_trajectory_controller_state.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <vector>
#include <string>
#include <map>

class PoseInit
{
private:
    // ROS 1: ros::init(argc, argv, "pose_init_node") + default NodeHandle
    rclcpp::Node::SharedPtr nh_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_joint_traj_;
    // ROS 2: handshake with joint_trajectory_controller through its ~/state topic
    // (see the constructor and sendTrajectory())
    rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr sub_jtc_state_;
    bool jtc_state_received_ = false;
    // next two parameters decide the tolerance whtheter the robot reaches to the desired pose
    // velocity inquire whether the robot is still running

    // Dynamic trajectory parameters
    double min_trajectory_duration_;
    double max_joint_velocity_;
    double max_joint_acceleration_;
    double duration_safety_factor_;
    double execution_timeout_margin_;
    // Trajectory parameters
    std::vector<std::string> joint_names_;
    std::vector<double> target_joint_positions_;

    double trajectory_duration_;

    // Execution parameters
    double position_tolerance_;
    double velocity_tolerance_;
    double execution_timeout_;
    control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr jtc_state_;
    

    double calculateTrajectoryDuration() const
    {
        if (!jtc_state_)
            throw std::runtime_error("No joint state received.");

        const auto &actual = jtc_state_->actual.positions;
        const auto &velocity = jtc_state_->actual.velocities;

        std::map<std::string, size_t> index;

        for (size_t i = 0; i < jtc_state_->joint_names.size(); ++i)
            index[jtc_state_->joint_names[i]] = i;

        double required_duration = 0.0;

        for (size_t j = 0; j < joint_names_.size(); ++j)
        {
            auto it = index.find(joint_names_[j]);

            if (it == index.end())
                throw std::runtime_error("Joint name not found.");

            size_t i = it->second;

            if (i >= actual.size() || i >= velocity.size())
                throw std::runtime_error("Invalid joint state.");

            if (!std::isfinite(actual[i]) || !std::isfinite(velocity[i]))
                throw std::runtime_error("Invalid joint position or velocity.");

            // Require approximately stationary robot
            if (std::fabs(velocity[i]) > 0.01)
                throw std::runtime_error("Robot is not stationary.");

            // Calculate joint displacement
            double delta_q = std::fabs(target_joint_positions_[j] - actual[i]);

            // Calculate duration based on velocity and acceleration limits
            double T_velocity = 1.5 * delta_q / max_joint_velocity_;
            double T_acceleration = std::sqrt(6.0 * delta_q / max_joint_acceleration_);
            double T_joint = std::max(T_velocity, T_acceleration);

            // Find the most demanding joint
            required_duration = std::max(required_duration, T_joint);

            RCLCPP_INFO(nh_->get_logger(), "%s: delta_q=%.4f rad, T_v=%.3f s, T_a=%.3f s", joint_names_[j].c_str(), delta_q, T_velocity, T_acceleration);
        }

        double duration = std::max(min_trajectory_duration_, duration_safety_factor_ * required_duration);

        if (!std::isfinite(duration))
            throw std::runtime_error("Invalid calculated trajectory duration.");

        return duration;
    }


    void loadParameters()
    {
        joint_names_ =
            nh_->declare_parameter<std::vector<std::string>>(
                "joint_names",
                std::vector<std::string>{}
            );

        target_joint_positions_ =
            nh_->declare_parameter<std::vector<double>>(
                "target_joint_positions",
                std::vector<double>{}
            );

        position_tolerance_ =
            nh_->declare_parameter<double>(
                "position_tolerance", 0.01
            );

        velocity_tolerance_ =
            nh_->declare_parameter<double>(
                "velocity_tolerance", 0.01
            );

        min_trajectory_duration_ =
            nh_->declare_parameter<double>(
                "min_trajectory_duration", 3.0);

        max_joint_velocity_ =
            nh_->declare_parameter<double>(
                "max_joint_velocity", 0.2);

        max_joint_acceleration_ =
            nh_->declare_parameter<double>(
                "max_joint_acceleration", 0.5);

        duration_safety_factor_ =
            nh_->declare_parameter<double>(
                "duration_safety_factor", 1.2);

        execution_timeout_margin_ =
            nh_->declare_parameter<double>(
                "execution_timeout_margin", 5.0);
    }

    bool validateParameters() const
    {
        if (joint_names_.size() != 7)
        {
            RCLCPP_ERROR(
                nh_->get_logger(),
                "Expected 7 joint names."
            );

            return false;
        }

        if (target_joint_positions_.size() != 7)
        {
            RCLCPP_ERROR(
                nh_->get_logger(),
                "Expected 7 target joint positions."
            );

            return false;
        }

        for (double position : target_joint_positions_)
        {
            if (!std::isfinite(position))
                return false;
        }

        if (!std::isfinite(position_tolerance_) ||
            position_tolerance_ <= 0.0)
            return false;

        if (!std::isfinite(velocity_tolerance_) ||
            velocity_tolerance_ <= 0.0)
            return false;

        if (!std::isfinite(min_trajectory_duration_) ||
            min_trajectory_duration_ <= 0.0)
            return false;

        if (!std::isfinite(max_joint_velocity_) ||
            max_joint_velocity_ <= 0.0)
            return false;

        if (!std::isfinite(max_joint_acceleration_) ||
            max_joint_acceleration_ <= 0.0)
            return false;

        if (!std::isfinite(duration_safety_factor_) ||
            duration_safety_factor_ < 1.0)
            return false;

        if (!std::isfinite(execution_timeout_margin_) ||
            execution_timeout_margin_ <= 0.0)
            return false;
        
        return true;
    }
    // TODO(ros2-migration): ROS 1 delivered the message for sure once the TCP connection was
    // up. In DDS the controller may match this publisher only after the first message, which
    // is then silently dropped (measured in Gazebo: first message lost 3/15, a second one 3 s
    // later from the same publisher always taken), and Humble has no API to see that match.
    // The handshake is therefore completed at application level: the controller's ~/state
    // shows that it took the trajectory (desired velocity non-zero while it interpolates, or
    // desired position already at the target). Until then the same trajectory is resent, as
    // a TCP retransmission would do.
    bool trajectoryTaken(const trajectory_msgs::msg::JointTrajectory &traj) const
    {
        if (!jtc_state_) return false;
        std::map<std::string, size_t> index;
        for (size_t i = 0; i < jtc_state_->joint_names.size(); ++i) index[jtc_state_->joint_names[i]] = i;
        bool moving = false, at_target = true;
        for (size_t j = 0; j < traj.joint_names.size(); ++j)
        {
            const auto it = index.find(traj.joint_names[j]);
            if (it == index.end() || it->second >= jtc_state_->desired.positions.size()) return false;
            if (it->second < jtc_state_->desired.velocities.size() &&
                std::fabs(jtc_state_->desired.velocities[it->second]) > 1e-6) moving = true;
            if (std::fabs(jtc_state_->desired.positions[it->second] - traj.points.back().positions[j]) > 1e-3)
                at_target = false;
        }
        return moving || at_target;
    }

    bool trajectoryReached(const trajectory_msgs::msg::JointTrajectory &traj) const
    {
        if (!jtc_state_ || traj.points.empty())
            return false;

        const auto &target = traj.points.back().positions;
        const auto &actual = jtc_state_->actual.positions;
        const auto &velocity = jtc_state_->actual.velocities;

        if (target.size() != traj.joint_names.size())
            return false;

        std::map<std::string, size_t> index;

        for (size_t i = 0;
            i < jtc_state_->joint_names.size(); ++i)
        {
            index[jtc_state_->joint_names[i]] = i;
        }

        for (size_t j = 0; j < traj.joint_names.size(); ++j)
        {
            auto it = index.find(traj.joint_names[j]);

            if (it == index.end())
                return false;

            size_t i = it->second;

            if (i >= actual.size() || i >= velocity.size())
                return false;

            if (!std::isfinite(actual[i]) ||
                !std::isfinite(velocity[i]) ||
                !std::isfinite(target[j]))
                return false;

            double position_error =
                std::fabs(target[j] - actual[i]);

            double joint_speed =
                std::fabs(velocity[i]);

            if (position_error > position_tolerance_)
                return false;

            if (joint_speed > velocity_tolerance_)
                return false;
        }

        return true;
    }



    void sendTrajectory(const trajectory_msgs::msg::JointTrajectory &traj)
    {
        rclcpp::Clock steady(RCL_STEADY_TIME);
        const auto retransmission_timeout = rclcpp::Duration::from_seconds(0.5);
        jtc_state_.reset();
        pub_joint_traj_->publish(traj);
        rclcpp::Time sent = steady.now();
        while (rclcpp::ok() && !trajectoryTaken(traj))
        {
            rclcpp::spin_some(nh_);
            if (steady.now() - sent > retransmission_timeout)
            {
                RCLCPP_WARN(nh_->get_logger(), "[pose_init] joint_trajectory_controller has not taken the trajectory yet, sending it again");
                pub_joint_traj_->publish(traj);
                sent = steady.now();
            }
            rclcpp::sleep_for(std::chrono::milliseconds(1));
        }
        
    }

    void createNode()
    {
        std::string package_path =ament_index_cpp::get_package_share_directory("gripper_trajectory");
        std::string yaml_path =package_path + "/config/pose_init.yaml";

        rclcpp::NodeOptions options;
        options.arguments({
            "--ros-args",
            "--params-file",
            yaml_path
        });

        nh_ = std::make_shared<rclcpp::Node>(
            "pose_init_node",
            options
        );

        RCLCPP_INFO(nh_->get_logger(),"Loading YAML file: %s",yaml_path.c_str());
    }

public:
    // ----------------------------------------------------------------
    // initJoints()
    // Publish a single-point JointTrajectory to bring the arm to a safe
    // home configuration.
    //
    // Target joint angles (all well within joint limits):
    //   A1 =   0°  (±170°)   base centred
    //   A2 = +30°  (±120°)   shoulder slightly tilted
    //   E1 =   0°  (±170°)   elbow centred
    //   A3 = -90°  (±120°)   forearm bent downward
    //   A4 =   0°  (±170°)   wrist 1 centred
    //   A5 = +30°  (±120°)   wrist 2 slightly bent
    //   A6 =   0°  (±170°)   tool roll centred
    // ----------------------------------------------------------------
    void initJoints()
    {
        trajectory_msgs::msg::JointTrajectory traj;
        // ros::Time(0) tells the controller to start executing from the moment
        // the message is received, not from when it was stamped here.
        // This avoids the trajectory being rejected as "in the past" on real
        // hardware where FRI scheduling or network latency can introduce a gap
        // between stamp time and receipt time.
        traj.header.stamp = rclcpp::Time(0, 0, nh_->get_clock()->get_clock_type());
        traj.joint_names = joint_names_;
        trajectory_msgs::msg::JointTrajectoryPoint pt;
        // pt.positions = {
        //     -M_PI / 3.0,    // A1 =   0°
        //      M_PI / 6.0,    // A2 = +30°
        //      0.0,           // E1 =   0°
        //     -M_PI / 2.0,    // A3 = -90°
        //      0.0,           // A4 =   0°
        //      M_PI / 6.0,    // A5 = +30°
        //      0.0            // A6 =   0°
        // };
        pt.positions = target_joint_positions_;
        pt.velocities.assign(joint_names_.size(), 0.0);

        // Update controller state
        rclcpp::spin_some(nh_);

        // Calculate trajectory duration and execution timeout
        trajectory_duration_ = calculateTrajectoryDuration();
        execution_timeout_ = trajectory_duration_ + execution_timeout_margin_;

        pt.time_from_start = rclcpp::Duration::from_seconds(trajectory_duration_);

        RCLCPP_INFO(nh_->get_logger(), "Calculated trajectory duration: %.3f s", trajectory_duration_);
        RCLCPP_INFO(nh_->get_logger(), "Execution timeout: %.3f s", execution_timeout_);

        traj.points.push_back(pt);
        sendTrajectory(traj);

        RCLCPP_INFO(nh_->get_logger(), "[pose_init] Home configuration sent to joint_trajectory_controller.");
        RCLCPP_INFO(nh_->get_logger(), "[pose_init]   A1=0  A2=+30deg  E1=0  A3=-90deg  A4=0  A5=+30deg  A6=0");
        RCLCPP_INFO(nh_->get_logger(), "[pose_init] Waiting 6 s for the arm to reach home ...");
        // ROS 1 ros::Duration(6.0).sleep() follows ROS time; roscpp updates it from /clock in
        // its own thread. The rclcpp clock only advances while the node processes /clock, so
        // wait on the node clock while spinning (the node also stays alive meanwhile).
        // As ros::Duration::sleep(), a zero start time (no /clock received yet) restarts the
        // wait once the time is valid, so the full duration is always slept.
        rclcpp::Clock steady(RCL_STEADY_TIME);
        auto start = steady.now();
        bool success = false;
        while (rclcpp::ok())
        {
            rclcpp::spin_some(nh_);
            if (trajectoryReached(traj))
            {
                success = true;
                break;
            }
            if ((steady.now() - start).seconds() > execution_timeout_)
            {
                RCLCPP_ERROR(nh_->get_logger(),"[pose_init] Execution timeout.");
                break;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(10)
            );
        }
        if (success)
        {
            RCLCPP_INFO(nh_->get_logger(),"[pose_init] Target position reached.");
        }
        else
        {
            RCLCPP_ERROR(nh_->get_logger(),"[pose_init] Initialization failed.");
        }
    }

    PoseInit()
    {
        createNode();
        loadParameters();
        if (!validateParameters())
        {
            throw std::runtime_error(
                "Invalid pose initialization parameters."
            );
        }

            // TODO(ros2-migration): the Humble joint_trajectory_controller subscribes to
        // ~/joint_trajectory, not ~/command (see MIGRATION_NOTES)
        pub_joint_traj_ = nh_->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/lwr/joint_trajectory_controller/joint_trajectory", 1);

        // Wait until joint_trajectory_controller has actually subscribed.
        // A blind sleep is unreliable on real hardware: FRI initialisation and
        // controller-manager startup take longer than in simulation, so a fixed
        // 1-second wait often fires before any subscriber exists and the message
        // is silently dropped (non-latched publisher).
        // ROS 2: besides seeing the controller's subscription, wait for the controller's
        // ~/state (same topic name as in ROS 1): the controller has discovered this node too.
        sub_jtc_state_ = nh_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
            "/lwr/joint_trajectory_controller/state", 1,
            [this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr msg) {
                jtc_state_received_ = true;
                jtc_state_ = msg;
            });

        RCLCPP_INFO(nh_->get_logger(), "[pose_init] Waiting for joint_trajectory_controller to subscribe ...");
        ultrasound_trajectory::RosRate wait_rate(nh_, 10);   // 10 Hz poll — low CPU cost
        while (rclcpp::ok() && (pub_joint_traj_->get_subscription_count() == 0 || !jtc_state_received_))
        {
            rclcpp::spin_some(nh_);
            wait_rate.sleep();
        }
        initJoints();
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    PoseInit pose_init;
    rclcpp::shutdown();
    return 0;
}
