#ifndef OMEGA7_OMEGADEVICE_HPP_
#define OMEGA7_OMEGADEVICE_HPP_

#include "rclcpp/rclcpp.hpp"
#include <tf2_kdl/tf2_kdl.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <dhdc.h>
#include <drdc.h>
#include <sensor_msgs/msg/joy.hpp>

class OmegaDevice 
{
public:
    // Constructor
    OmegaDevice(const rclcpp::Node::SharedPtr node, const std::string name_space);

private:
    
    // Callback for the Wrench Subscriber
    void WrenchCallback(const std::shared_ptr<const geometry_msgs::msg::WrenchStamped> msg);

    // Calibrate device
    int CalibrateDevice();

    // Fetch all the measurements from the device
    void ReadMeasurementsFromDevice();

    // Publish Measurements to topic
    void PublishPoseTwistButtonPedal();

    // Exert wrenches if any
    void HandleWrench();

private:

    // the id of the device. Starts from 0 and increments by 1 for each device connected
    static int id;

    // sigma can simulate a button with the gripper. THat is when yoy close
    // the gripper it resists a bit at the end and and springs back when you
    // release it.
    bool enable_gripper_button = 0;

    // the orientation matric in the locked state
    double locked_orient[3]={0., 0., 0.};

    geometry_msgs::msg::PoseStamped pose_msg;
    geometry_msgs::msg::TwistStamped twist_msg;
    geometry_msgs::msg::WrenchStamped wrench;
    bool new_wrench_msg;
    std_msgs::msg::Float32 gripper_angle;

    // the gripper button and pedal state and their previous state
    int buttons_state[2];
    int buttons_previous_state[2];

    sensor_msgs::msg::Joy buttons_msg; // two elements, 0 is gripper button, 1
    // is pedal
    int pedal_previous_state;

    // Node shared pointer
    rclcpp::Node::SharedPtr node_;

    // publishers and subscribers
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_twist;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_gripper;
    rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr pub_buttons;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_wrench;

    // Common timer object
    rclcpp::TimerBase::SharedPtr timer_;
    

};
#endif