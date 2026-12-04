#include "../include/omega/omega_device.hpp"
#include <sensor_msgs/msg/joy.hpp>
#include <chrono>

#define MAX_FORCE 15.0
#define MAX_TORQUE 0.3
int OmegaDevice::id = -1;

using namespace std::chrono_literals;

//-----------------------------------------------------------------------------
// Constructor
//-----------------------------------------------------------------------------
OmegaDevice::OmegaDevice(const rclcpp::Node::SharedPtr node, const std::string ns) : new_wrench_msg(false), node_(node)
{
    id++;

    // Parameter declaration
    this->node_->declare_parameter<bool>("enable_gripper_button", true);
    this->node_->declare_parameter<std::string>("wrench_topic", "/omega/force_feedback");
    this->node_->declare_parameter<double>("communication_frequency", 1000.0);

    // Set up Publishers and Subscribers
    this->pub_pose = this->node_->create_publisher<geometry_msgs::msg::PoseStamped>(ns + "/pose", 1);
    this->pub_twist = this->node_->create_publisher<geometry_msgs::msg::TwistStamped>(ns + "/twist", 1);
    this->pub_buttons = this->node_->create_publisher<sensor_msgs::msg::Joy>(ns + "/buttons", 1);
    this->pub_gripper = this->node_->create_publisher<std_msgs::msg::Float32>(ns + "/gripper_angle", 1);

    std::string wrench_topic("/omega/force_feedback");
    double comm_freq(500.0);

    this->sub_wrench = this->node_->create_subscription<geometry_msgs::msg::WrenchStamped>(wrench_topic, 1, std::bind(&OmegaDevice::WrenchCallback, this, std::placeholders::_1));

    // Parameters
    this->enable_gripper_button = this->node_->get_parameter("enable_gripper_button").as_bool();
    wrench_topic = this->node_->get_parameter("wrench_topic").as_string();
    comm_freq = this->node_->get_parameter("communication_frequency").as_double();

    RCLCPP_INFO(this->node_->get_logger(), "Setting communication frequency to %f Hz", comm_freq);

    // calibrate the devices
    if (this->CalibrateDevice() == -1)
        rclcpp::shutdown();

    this->buttons_msg.buttons.push_back(0);
    this->buttons_msg.buttons.push_back(0);

    // Set Node communication frequency (TODO parametrize)
    std::chrono::milliseconds period = std::chrono::milliseconds((int)(1000.0 / comm_freq));
    this->timer_ = this->node_->create_wall_timer(period, std::bind(&OmegaDevice::ReadMeasurementsFromDevice, this));

}

//-----------------------------------------------------------------------------
// WrenchCallback
void OmegaDevice::WrenchCallback(const std::shared_ptr<const geometry_msgs::msg::WrenchStamped> msg) {

    this->wrench.wrench = msg->wrench;
    this->new_wrench_msg = true;
}

//-----------------------------------------------------------------------------
// CalibrateDevice
int OmegaDevice::CalibrateDevice() {

    RCLCPP_INFO(this->node_->get_logger(), "Calibrating device %i ...", id);
    
    //open device
    if (drdOpenID((char)id) < 0) {
        RCLCPP_ERROR(this->node_->get_logger(), "No device %i found. dhd says: %s", id, dhdErrorGetLastStr());
        dhdSleep(2.0);
        drdClose((char)id);
        return -1;
    }

    // Calibrate the device if not already calibrated
    if (drdIsInitialized((char)id)){
        RCLCPP_INFO(this->node_->get_logger(), "Device %i already calibrated", id);
    }
    else if (drdAutoInit((char)id) < 0) {
        RCLCPP_ERROR(this->node_->get_logger(), "Initialization of device %i failed. dhd says: (%s)", id, dhdErrorGetLastStr());
        dhdSleep(2.0);
    }

    // stop regulation (and leave force enabled)
    drdStop(true, (char)id);

    // enable force
    dhdEnableForce(DHD_ON, (char)id);

    dhdSleep(0.2);

    // Enable the gripper button
    if (this->enable_gripper_button) {
        dhdEmulateButton(DHD_ON, (char)id);
    }
    RCLCPP_INFO(this->node_->get_logger(), "Device %i ready.", id);
    return 0;
}

void OmegaDevice::ReadMeasurementsFromDevice() {
    //-------------------------------
    // Pose
    double p[3];
    double orient_m[3][3];
    //Reading the data from the device
    dhdGetPositionAndOrientationFrame(&p[0], &p[1], &p[2], orient_m, (char)id);

    // Convert to pose message
    KDL::Rotation rot;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) { rot(r, c) = orient_m[r][c]; }
    }

    KDL::Frame frame(rot, KDL::Vector(p[0], p[1], p[2]));
    this->pose_msg.pose = tf2::toMsg(frame);
    // Stamp the message
    this->pose_msg.header.stamp = this->node_->get_clock()->now();

    //-------------------------------
    // Twist
    double v[6];

    dhdGetLinearVelocity(&v[0], &v[1], &v[2], (char)id);
    dhdGetAngularVelocityRad(&v[3], &v[4], &v[5], (char)id);
    //convert to twist message
    this->twist_msg.twist.linear.x = v[0];
    this->twist_msg.twist.linear.y = v[1];
    this->twist_msg.twist.linear.z = v[2];
    this->twist_msg.twist.angular.x = v[3];
    this->twist_msg.twist.angular.y = v[4];
    this->twist_msg.twist.angular.z = v[5];
    // stamp the message
    this->twist_msg.header.stamp = this->node_->get_clock()->now();

    //-------------------------------
    // Gripper
    double temp;
    dhdGetGripperAngleRad(&temp);
    this->gripper_angle.data = (float)temp;

    //-------------------------------
    // Buttons
    //saving the previous state of gripper and button pedal
    for (int i = 0; i < 2; ++i) {
        this->buttons_previous_state[i] = this->buttons_state[i];
        this->buttons_state[i] = dhdGetButton(i, (char)id); 
    }

    // Publish the measurements to the topics
    this->PublishPoseTwistButtonPedal();
    this->HandleWrench();
}

void OmegaDevice::PublishPoseTwistButtonPedal() {
    
    this->pub_pose->publish(this->pose_msg);
    this->pub_twist->publish(this->twist_msg);

    // Publish gripper angle
    this->pub_gripper->publish(this->gripper_angle);

    // Publish buttons when there is a change
    if ((this->buttons_state[0] != this->buttons_previous_state[0]) ||
    (this->buttons_state[1] != this->buttons_previous_state[1])) {
        
        // Populate the message
        this->buttons_msg.buttons[0] = this->buttons_state[0];
        this->buttons_msg.buttons[1] = this->buttons_state[1];
        // Publish it
        this->pub_buttons->publish(this->buttons_msg);
    }
}

void OmegaDevice::HandleWrench() {

    if (this->buttons_state[0] == 1) {
        Eigen::Vector3d force(this->wrench.wrench.force.x, 
                              this->wrench.wrench.force.y, 
                              this->wrench.wrench.force.z);

        Eigen::Vector3d torque(this->wrench.wrench.torque.x, 
                               this->wrench.wrench.torque.y, 
                               this->wrench.wrench.torque.z);

        // Limit the force and torque
        for (int i = 0; i < 3; ++i) {
            force[i] = std::clamp(force[i], -MAX_FORCE, MAX_FORCE);
            torque[i] = std::clamp(torque[i], -MAX_TORQUE, MAX_TORQUE);
        }
                                        
        if (dhdSetForceAndTorqueAndGripperForce(force[0], force[1], force[2],
                                                torque[0], torque[1], torque[2],
                                                0.0, (char)id) < DHD_NO_ERROR) {
        printf("error: cannot set force (%s)\n", dhdErrorGetLastStr());
        }
    } else {
        if (dhdSetForceAndTorqueAndGripperForce(.0, .0, .0, .0, .0, .0, .0, 
                                                (char)id) < DHD_NO_ERROR)
            printf("error:cannot set force (%s)\n", dhdErrorGetLastStr());
    }

}