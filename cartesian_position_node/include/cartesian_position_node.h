#ifndef CARTESIAN_POSITION_NODE
#define CARTESIAN_POSITION_NODE

#include "sensor_msgs/msg/joint_state.hpp"
#include "lwr_controllers/msg/pose_rpy_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "forward_kinematics.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iterator>
#include <stdexcept>
#include <string>

// Publishes flange and calibrated TCP states from measured joint states.
// All positions, orientations and twists are expressed in lwr_base_link.
class CartesianPositionNode
{
public:
    CartesianPositionNode(rclcpp::Node::SharedPtr n, std::string subname)
        : fk_(), n_(n)
    {
        tt_pub_ = n->create_publisher<lwr_controllers::msg::PoseRPYStamped>(
            "/cartesian_position/pose/tooltip", 10);
        ee_pub_ = n->create_publisher<lwr_controllers::msg::PoseRPYStamped>(
            "/cartesian_position/pose/end_effector", 10);
        tt_vel_pub_ = n->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/cartesian_position/vel/tooltip", 10);
        ee_vel_pub_ = n->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/cartesian_position/vel/end_effector", 10);

        if (!fk_.init(n))
            throw std::runtime_error("Failed to initialize KDL kinematics.");

        // The existing KDL chain must end at the flange, not the TCP.
        const std::string root = n_->get_parameter("lwr.root").as_string();
        const std::string tip = n_->get_parameter("lwr.tip").as_string();
        if (root != "lwr_base_link" || tip != "lwr_7_link")
            throw std::runtime_error("Expected KDL chain lwr_base_link -> lwr_7_link.");

        // Load the flange-to-TCP calibration. Legacy tools may omit RPY.
        // Translation is stored in mm; rotation is stored in radians.
        const std::string tooltip_name =
            n->declare_parameter<std::string>("tooltip", "sim_tooltip");
        const std::string tool_config =
            ament_index_cpp::get_package_share_directory("cartesian_position_node") +
            "/config/tool_configuration.yaml";
        const YAML::Node tooltip = YAML::LoadFile(tool_config)[tooltip_name];
        if (!tooltip)
            throw std::runtime_error("No tooltip '" + tooltip_name + "' in " + tool_config);

        tool_offset_ = KDL::Vector(tooltip["x"].as<double>(),
                                   tooltip["y"].as<double>(),
                                   tooltip["z"].as<double>()) / 1000.0;
        const double roll = tooltip["roll"].as<double>(0.0);
        const double pitch = tooltip["pitch"].as<double>(0.0);
        const double yaw = tooltip["yaw"].as<double>(0.0);
        if (!std::isfinite(tool_offset_.x()) || !std::isfinite(tool_offset_.y()) ||
            !std::isfinite(tool_offset_.z()) || !std::isfinite(roll) ||
            !std::isfinite(pitch) || !std::isfinite(yaw))
            throw std::runtime_error("Invalid tooltip transformation.");

        tool_rotation_ = KDL::Rotation::RPY(roll, pitch, yaw);
        RCLCPP_INFO(n_->get_logger(),
            "Tooltip %s in flange frame [m]: %.6f %.6f %.6f (%s)",
            tooltip_name.c_str(), tool_offset_.x(), tool_offset_.y(),
            tool_offset_.z(), tool_config.c_str());
        RCLCPP_INFO(n_->get_logger(), "TCP RPY in flange frame [rad]: %.6f %.6f %.6f",
                    roll, pitch, yaw);

        // Subscribe only after all kinematic and calibration data are ready.
        sub_ = n->create_subscription<sensor_msgs::msg::JointState>(
            subname, 10, std::bind(&CartesianPositionNode::callback, this,
                                  std::placeholders::_1));
    }

    void callback(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
    {
        // Preserve the existing receive-time convention for downstream nodes.
        const auto received_time = n_->now();

        // Match joint names explicitly instead of assuming publisher ordering.
        static const std::array<std::string, 7> joint_names = {
            "lwr_a1_joint", "lwr_a2_joint", "lwr_e1_joint", "lwr_a3_joint",
            "lwr_a4_joint", "lwr_a5_joint", "lwr_a6_joint"};
        if (msg->name.size() != msg->position.size())
        {
            RCLCPP_WARN_THROTTLE(n_->get_logger(), *n_->get_clock(), 1000,
                                 "Incomplete joint position message.");
            return;
        }
        // JointState velocity is optional. Do not invent measured velocities.
        bool velocity_valid = msg->velocity.size() == msg->name.size();
        KDL::JntArray q(7), q_dot(7);
        for (size_t i = 0; i < joint_names.size(); ++i)
        {
            const auto it = std::find(msg->name.begin(), msg->name.end(), joint_names[i]);
            if (it == msg->name.end() ||
                std::find(std::next(it), msg->name.end(), joint_names[i]) != msg->name.end())
            {
                RCLCPP_WARN_THROTTLE(n_->get_logger(), *n_->get_clock(), 1000,
                    "Missing or duplicate joint: %s", joint_names[i].c_str());
                return;
            }
            const auto index = static_cast<size_t>(std::distance(msg->name.begin(), it));
            q(i) = msg->position[index];
            if (!std::isfinite(q(i)))
            {
                RCLCPP_WARN_THROTTLE(n_->get_logger(), *n_->get_clock(), 1000,
                                     "Non-finite joint position.");
                return;
            }
            if (velocity_valid && std::isfinite(msg->velocity[index]))
                q_dot(i) = msg->velocity[index];
            else
            {
                velocity_valid = false;
                q_dot(i) = 0.0;
            }
        }
        // Zero rates are used solely to evaluate pose if velocity is unavailable.
        // No velocity message is published in that case.
        if (!velocity_valid)
            for (size_t i = 0; i < joint_names.size(); ++i) q_dot(i) = 0.0;

        KDL::Frame T_BF;
        KDL::Twist flange_twist;
        if (!fk_.computeFlangeState(q, q_dot, T_BF, flange_twist))
        {
            RCLCPP_WARN_THROTTLE(n_->get_logger(), *n_->get_clock(), 1000,
                                 "KDL forward kinematics failed.");
            return;
        }

        // Full rigid transformation, including orientation: T_BG = T_BF * T_FG.
        const KDL::Frame T_FG(tool_rotation_, tool_offset_);
        const KDL::Frame T_BG = T_BF * T_FG;

        // Publish measured-state flange and TCP poses with identical timestamps.
        lwr_controllers::msg::PoseRPYStamped flange_pose, tcp_pose;
        flange_pose.header.stamp = received_time;
        flange_pose.header.frame_id = "lwr_base_link";
        tcp_pose.header = flange_pose.header;
        fillPose(T_BF, flange_pose);
        fillPose(T_BG, tcp_pose);
        ee_pub_->publish(flange_pose);
        tt_pub_->publish(tcp_pose);

        if (!velocity_valid)
        {
            RCLCPP_WARN_THROTTLE(n_->get_logger(), *n_->get_clock(), 1000,
                                 "Joint velocities unavailable; publishing poses only.");
            return;
        }

        // Shift the linear velocity reference point from flange to TCP.
        // KDL Vector multiplication is the cross product of two vectors.
        // Both angular velocities are identical when expressed in base axes.
        const KDL::Vector lever = T_BF.M * tool_offset_;
        const KDL::Twist tcp_twist(flange_twist.vel + flange_twist.rot * lever,
                                   flange_twist.rot);
        geometry_msgs::msg::TwistStamped flange_vel, tcp_vel;
        flange_vel.header = flange_pose.header;
        tcp_vel.header = flange_pose.header;
        fillTwist(flange_twist, flange_vel);
        fillTwist(tcp_twist, tcp_vel);
        // Publish unfiltered kinematic velocities for synchronized data collection.
        ee_vel_pub_->publish(flange_vel);
        tt_vel_pub_->publish(tcp_vel);
    }

private:
    static void fillPose(const KDL::Frame& frame,
                         lwr_controllers::msg::PoseRPYStamped& msg)
    {
        msg.pose.position.x = frame.p.x();
        msg.pose.position.y = frame.p.y();
        msg.pose.position.z = frame.p.z();
        frame.M.GetRPY(msg.pose.orientation.roll, msg.pose.orientation.pitch,
                       msg.pose.orientation.yaw);
    }

    static void fillTwist(const KDL::Twist& twist, geometry_msgs::msg::TwistStamped& msg)
    {
        msg.twist.linear.x = twist.vel.x();
        msg.twist.linear.y = twist.vel.y();
        msg.twist.linear.z = twist.vel.z();
        msg.twist.angular.x = twist.rot.x();
        msg.twist.angular.y = twist.rot.y();
        msg.twist.angular.z = twist.rot.z();
    }

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
    rclcpp::Publisher<lwr_controllers::msg::PoseRPYStamped>::SharedPtr tt_pub_, ee_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr tt_vel_pub_, ee_vel_pub_;
    ForwardKinematics fk_;
    rclcpp::Node::SharedPtr n_;
    KDL::Vector tool_offset_;
    KDL::Rotation tool_rotation_ = KDL::Rotation::Identity();
};

#endif  // CARTESIAN_POSITION_NODE
