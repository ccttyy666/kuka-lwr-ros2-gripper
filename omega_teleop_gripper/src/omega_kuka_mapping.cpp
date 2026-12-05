/*
 * omega_kuka_mapping.cpp
 *
 * Master-slave teleoperation mapping between Omega7 and KUKA LWR4+.
 *
 * Inputs:
 *   /omega0/pose                              (PoseStamped)
 *   /omega0/buttons                           (Joy)
 *   /omega0/gripper_angle                     (Float32)
 *   /cartesian_position/pose/end_effector      (PoseRPYStamped)
 *   /teleop/clutch                            (Bool)
 *
 * Functions:
 *   - 6-DoF relative pose mapping
 *   - Position and orientation scaling
 *   - USB pedal clutch
 *   - Reference pose initialization
 *   - Communication watchdog
 *
 *   - Cartesian workspace and tracking error protection
 *   - Translation and rotation increment limiting
 *
 * Outputs:
 *   /teleop/target_tcp_pose (PoseStamped): absolute desired TCP pose in lwr_base_link, while enabled
 *   /teleop/enabled     (Bool): continuous enable heartbeat
 *
 * V1.0: Fast tracking-error warnings; planner limits reference motion.
 * V0.9: Independent keyboard TCP position and orientation locks.
 * Position is unlocked at startup; press P to toggle translation control.
 * Rotation is locked at startup; press R to toggle orientation control.
 * Both locks persist across clutch release; references are re-anchored
 * to the measured TCP on each new clutch engagement.
 * No commands are sent directly to the robot controller.
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <lwr_controllers/msg/pose_rpy_stamped.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <memory>
#include <chrono>
#include <functional>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <string>
#include <vector>

class OmegaKukaMapping : public rclcpp::Node
{
public:
    OmegaKukaMapping() : Node("omega_kuka_mapping")
    {
        const auto deployment=this->declare_parameter<std::string>("deployment_mode","simulation");
        if(deployment!="simulation"&&deployment!="hardware") throw std::invalid_argument("Invalid deployment_mode");
        if(deployment=="hardware"&&this->get_parameter("use_sim_time").as_bool()) throw std::invalid_argument("Hardware mapping requires system time");
        // Mapping parameters
        position_scale_ = this->declare_parameter<double>("position_scale", 1.0);
        orientation_scale_ = this->declare_parameter<double>("orientation_scale", 0.7);
        pose_timeout_ = this->declare_parameter<double>("pose_timeout", 0.2);
        pedal_timeout_ = this->declare_parameter<double>("pedal_timeout", 0.1);

        target_frame_ = this->declare_parameter<std::string>("target_frame", "lwr_base_link");

        // CAD-derived flange-to-TCP transform (metres, row-major SO(3)).
        // Both mapping and planner receive the same calibration YAML.
        const auto offset = this->declare_parameter<std::vector<double>>(
            "tcp_translation", deployment=="hardware"?std::vector<double>{}:std::vector<double>{0.0,-0.4115,0.098});
        const auto rot = this->declare_parameter<std::vector<double>>(
            "tcp_rotation_matrix", deployment=="hardware"?std::vector<double>{}:std::vector<double>{0.,-1.,0.,0.,0.,-1.,1.,0.,0.});
        if (offset.size() != 3 || rot.size() != 9)
            throw std::invalid_argument("Invalid TCP parameter dimensions.");
        for (int i = 0; i < 3; ++i) {
            T_FG_.translation()(i) = offset[i];
            for (int j = 0; j < 3; ++j)
                T_FG_.linear()(i,j) = rot[3*i+j];
        }
        if (!T_FG_.matrix().allFinite() ||
            !(T_FG_.linear().transpose()*T_FG_.linear()).isApprox(Eigen::Matrix3d::Identity(), 1e-8) ||
            std::abs(T_FG_.linear().determinant()-1.0) > 1e-8)
            throw std::invalid_argument("Invalid flange-to-TCP transform.");

        // Safety parameters (mapping workspace and tracking error now at TCP)
        max_position_step_ = this->declare_parameter<double>("max_position_step", 0.1);
        max_orientation_step_ = this->declare_parameter<double>("max_orientation_step", 0.1);
        max_position_error_ = this->declare_parameter<double>("max_position_error", 0.2);
        max_orientation_error_ = this->declare_parameter<double>("max_orientation_error", 1.0);
        workspace_radius_ = this->declare_parameter<double>("workspace_radius", 1.5);

        // Free mode bypasses only the Cartesian mapping limits. It still
        // requires valid pose feedback, a live pedal and a new clutch edge.
        // The simulation clock is a configuration guard, not hardware isolation.
        free_mode_ = this->declare_parameter<bool>("free_mode", false);
        if (free_mode_ && !this->get_parameter("use_sim_time").as_bool())
            throw std::invalid_argument("Free mode requires use_sim_time=true (Gazebo only).");
        validateParameters();
        RCLCPP_INFO(this->get_logger(), "Mapping profile: %s", free_mode_ ? "FREE (Gazebo only)" : "FAST");

        // Subscribers
        omega_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("/omega0/pose", 1, std::bind(&OmegaKukaMapping::omegaPoseCallback, this, std::placeholders::_1));
        kuka_pose_sub_ = this->create_subscription<lwr_controllers::msg::PoseRPYStamped>("/cartesian_position/pose/end_effector", 1, std::bind(&OmegaKukaMapping::kukaPoseCallback, this, std::placeholders::_1));
        omega_buttons_sub_ = this->create_subscription<sensor_msgs::msg::Joy>("/omega0/buttons", 10, std::bind(&OmegaKukaMapping::omegaButtonsCallback, this, std::placeholders::_1));
        omega_gripper_sub_ = this->create_subscription<std_msgs::msg::Float32>("/omega0/gripper_angle", 1, std::bind(&OmegaKukaMapping::omegaGripperCallback, this, std::placeholders::_1));
        pedal_sub_ = this->create_subscription<std_msgs::msg::Bool>("/teleop/clutch", 1, std::bind(&OmegaKukaMapping::pedalCallback, this, std::placeholders::_1));

        // Publishers (volatile, keep last sample)
        target_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/teleop/target_tcp_pose", 1);
        teleop_enabled_pub_ = this->create_publisher<std_msgs::msg::Bool>("/teleop/enabled", 1);

        // Mapping and enable heartbeat: 50 Hz
        mapping_timer_ = this->create_wall_timer(std::chrono::milliseconds(20), [this]() {
            readKeyboard();
            mappingCallback();
            publishTeleopState();
        });

        initializeKeyboard();
        RCLCPP_INFO(this->get_logger(), "Rotation LOCKED. Press R to toggle rotation control.");
        RCLCPP_INFO(this->get_logger(), "TCP position UNLOCKED. Press P to toggle position control.");

        RCLCPP_INFO(this->get_logger(), "Omega KUKA mapping node started.");
        RCLCPP_INFO(this->get_logger(), "Position scale: %.2f | Orientation scale: %.2f", position_scale_, orientation_scale_);
        RCLCPP_INFO(this->get_logger(), "Waiting for master, slave and pedal data...");
        RCLCPP_INFO(this->get_logger(), "Teleoperation is initially DISABLED.");
    }

    ~OmegaKukaMapping() override
    {
        restoreKeyboard();
    }

private:
    // ==================================================
    // 1. ROS2 subscribers and timer
    // ==================================================

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr omega_pose_sub_;
    rclcpp::Subscription<lwr_controllers::msg::PoseRPYStamped>::SharedPtr kuka_pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr omega_buttons_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr omega_gripper_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pedal_sub_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr teleop_enabled_pub_;
    rclcpp::TimerBase::SharedPtr mapping_timer_;

    // Independent TCP position/orientation locks and non-blocking keyboard input
    std::string target_frame_ = "lwr_base_link";
    bool rotation_locked_ = true;
    bool position_locked_ = false;  // Translation is enabled by default.
    bool free_mode_ = false;  // Startup-only simulation profile; never a hardware safety setting.
    Eigen::Matrix3d locked_rotation_ = Eigen::Matrix3d::Identity();
    // Locked absolute TCP position, expressed in lwr_base_link [m].
    Eigen::Vector3d locked_position_ = Eigen::Vector3d::Zero();
    bool keyboard_ready_ = false;
    struct termios original_terminal_{};
    bool r_seen_ = false;
    std::chrono::steady_clock::time_point last_r_time_;
    bool p_seen_ = false;
    std::chrono::steady_clock::time_point last_p_time_;
    // A terminal reports characters, not key release events.
    const std::chrono::milliseconds r_quiet_period_{750};
    const std::chrono::milliseconds p_quiet_period_{750};

    // ==================================================
    // 2. Current master and slave poses
    // ==================================================

    Eigen::Vector3d omega_position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d omega_rotation_ = Eigen::Matrix3d::Identity();

    // All kuka_* pose variables below represent the TCP, not the flange.
    Eigen::Isometry3d T_FG_ = Eigen::Isometry3d::Identity();
    Eigen::Vector3d kuka_position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d kuka_rotation_ = Eigen::Matrix3d::Identity();

    // ==================================================
    // 3. Reference master and slave poses
    // ==================================================

    Eigen::Vector3d omega_initial_position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d omega_initial_rotation_ = Eigen::Matrix3d::Identity();

    Eigen::Vector3d kuka_initial_position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d kuka_initial_rotation_ = Eigen::Matrix3d::Identity();

    // ==================================================
    // 4. Mapping parameters and results
    // ==================================================

    Eigen::Matrix3d mapping_rotation_ = Eigen::Matrix3d::Identity();

    double position_scale_ = 1.0;
    double orientation_scale_ = 0.7;

    Eigen::Vector3d omega_delta_position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d omega_delta_rotation_ = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d kuka_delta_rotation_ = Eigen::Matrix3d::Identity();

    Eigen::Vector3d kuka_target_position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d kuka_target_rotation_ = Eigen::Matrix3d::Identity();

    // ==================================================
    // 5. Omega button and gripper states
    // ==================================================

    bool omega_button_0_ = false;
    bool omega_button_1_ = false;
    double omega_gripper_angle_ = 0.0;

    // ==================================================
    // 6. Initialization and clutch flags
    // ==================================================

    bool omega_pose_received_ = false;
    bool kuka_pose_received_ = false;
    bool omega_buttons_received_ = false;
    bool omega_gripper_received_ = false;

    bool reference_initialized_ = false;

    bool pedal_pressed_ = false;
    bool pedal_received_ = false;
    bool pedal_release_seen_ = false;
    bool teleop_enabled_ = false;

    // ==================================================
    // 7. Communication watchdog
    // ==================================================

    std::chrono::steady_clock::time_point omega_pose_time_;
    std::chrono::steady_clock::time_point kuka_pose_time_;
    std::chrono::steady_clock::time_point pedal_time_;

    double pose_timeout_ = 0.2;
    double pedal_timeout_ = 0.1;

    // Cartesian safety limits
    Eigen::Vector3d workspace_min_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d workspace_max_ = Eigen::Vector3d::Zero();

    double max_position_step_ = 0.1;       // m
    double max_orientation_step_ = 0.1;     // rad

    double max_position_error_ = 0.2;       // m
    double max_orientation_error_ = 1.0;     // rad

    double workspace_radius_ = 1.5;         // m

    bool workspace_initialized_ = false;

    // Cartesian tracking errors
    Eigen::Vector3d position_error_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d orientation_error_ = Eigen::Matrix3d::Identity();

    double position_error_norm_ = 0.0;
    double orientation_error_angle_ = 0.0;

    // Limited Cartesian command
    Eigen::Vector3d command_position_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d command_rotation_ = Eigen::Matrix3d::Identity();

    // ==================================================
    // 8. Parameter validation
    // ==================================================

    void validateParameters()
    {
        if (target_frame_.empty())
            throw std::invalid_argument("Empty target_frame.");

        if (!std::isfinite(position_scale_) || position_scale_ < 0.0)
            throw std::invalid_argument("Invalid position_scale.");

        if (!std::isfinite(orientation_scale_) || orientation_scale_ < 0.0)
            throw std::invalid_argument("Invalid orientation_scale.");

        if (!std::isfinite(pose_timeout_) || pose_timeout_ <= 0.0)
            throw std::invalid_argument("Invalid pose_timeout.");

        if (!std::isfinite(pedal_timeout_) || pedal_timeout_ <= 0.0)
            throw std::invalid_argument("Invalid pedal_timeout.");

        if (!std::isfinite(max_position_step_) || max_position_step_ <= 0.0 ||
            !std::isfinite(max_orientation_step_) || max_orientation_step_ <= 0.0 ||
            !std::isfinite(max_position_error_) || max_position_error_ <= 0.0 ||
            !std::isfinite(max_orientation_error_) || max_orientation_error_ <= 0.0 ||
            !std::isfinite(workspace_radius_) || workspace_radius_ <= 0.0)
        {
            throw std::invalid_argument("Invalid safety parameters.");
        }

    }

    // Initialize a fixed Cartesian workspace
    void initializeWorkspace()
    {
        if (workspace_initialized_)
            return;

        workspace_min_ = kuka_position_ - Eigen::Vector3d::Constant(workspace_radius_);
        workspace_max_ = kuka_position_ + Eigen::Vector3d::Constant(workspace_radius_);

        workspace_initialized_ = true;

        RCLCPP_INFO(this->get_logger(), "Cartesian workspace initialized.");
        RCLCPP_INFO(this->get_logger(), "Workspace min: [%.4f, %.4f, %.4f]", workspace_min_.x(), workspace_min_.y(), workspace_min_.z());
        RCLCPP_INFO(this->get_logger(), "Workspace max: [%.4f, %.4f, %.4f]", workspace_max_.x(), workspace_max_.y(), workspace_max_.z());
    }

    // ==================================================
    // 9. Rotation conversion functions
    // ==================================================

    // RPY to rotation matrix (ZYX convention)
    Eigen::Matrix3d rpyToRotation(double roll, double pitch, double yaw)
    {
        return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    }

    // Rotation matrix to RPY (for logging)
    Eigen::Vector3d rotationToRPY(const Eigen::Matrix3d &rotation)
    {
        double roll = std::atan2(rotation(2, 1), rotation(2, 2));
        double pitch = std::atan2(-rotation(2, 0), std::hypot(rotation(2, 1), rotation(2, 2)));
        double yaw = std::atan2(rotation(1, 0), rotation(0, 0));

        return Eigen::Vector3d(roll, pitch, yaw);
    }

    // ==================================================
    // 10. Omega pose callback
    // ==================================================

    void omegaPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        const auto &p = msg->pose.position;
        const auto &q = msg->pose.orientation;

        Eigen::Vector3d position(p.x, p.y, p.z);
        Eigen::Quaterniond quaternion(q.w, q.x, q.y, q.z);

        if (!position.allFinite() || !quaternion.coeffs().allFinite() || !std::isfinite(quaternion.norm()) || quaternion.norm() < 1e-8)
        {
            omega_pose_received_ = false;
            disableTeleop("Invalid Omega pose.");
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Invalid Omega pose.");
            return;
        }

        omega_position_ = position;
        omega_rotation_ = quaternion.normalized().toRotationMatrix();
        omega_pose_time_ = std::chrono::steady_clock::now();

        if (!omega_pose_received_)
        {
            omega_pose_received_ = true;
            RCLCPP_INFO(this->get_logger(), "Valid Omega pose received.");
        }
    }

    // ==================================================
    // 11. KUKA pose callback
    // ==================================================

    void kukaPoseCallback(const lwr_controllers::msg::PoseRPYStamped::SharedPtr msg)
    {
        if (!msg->header.frame_id.empty() && msg->header.frame_id != target_frame_)
        {
            kuka_pose_received_ = false;
            disableTeleop("KUKA feedback frame mismatch.");
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "KUKA feedback frame '%s' differs from target_frame '%s'.", msg->header.frame_id.c_str(), target_frame_.c_str());
            return;
        }
        const auto &p = msg->pose.position;
        const auto &rpy = msg->pose.orientation;

        Eigen::Vector3d position(p.x, p.y, p.z);

        if (!position.allFinite() || !std::isfinite(rpy.roll) || !std::isfinite(rpy.pitch) || !std::isfinite(rpy.yaw))
        {
            kuka_pose_received_ = false;
            disableTeleop("Invalid KUKA pose.");
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Invalid KUKA pose.");
            return;
        }

        // Feedback remains the flange pose. Convert exactly once before
        // capturing clutch references, mapping, and checking TCP errors.
        const Eigen::Matrix3d R_BF = rpyToRotation(rpy.roll, rpy.pitch, rpy.yaw);
        kuka_position_ = position + R_BF * T_FG_.translation();
        kuka_rotation_ = R_BF * T_FG_.linear();
        kuka_pose_time_ = std::chrono::steady_clock::now();

        if (!kuka_pose_received_)
        {
            kuka_pose_received_ = true;
            RCLCPP_INFO(this->get_logger(), "Valid KUKA pose received.");
        }
    }

    // ==================================================
    // 12. Omega buttons callback
    // ==================================================

    void omegaButtonsCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        if (msg->buttons.size() < 2)
        {
            omega_buttons_received_ = false;
            return;
        }

        omega_button_0_ = (msg->buttons[0] == 1);
        omega_button_1_ = (msg->buttons[1] == 1);

        if (!omega_buttons_received_)
        {
            omega_buttons_received_ = true;
            RCLCPP_INFO(this->get_logger(), "Omega buttons received.");
        }
    }

    // ==================================================
    // 13. Omega gripper callback
    // ==================================================

    void omegaGripperCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        if (!std::isfinite(msg->data))
        {
            omega_gripper_received_ = false;
            return;
        }

        omega_gripper_angle_ = msg->data;

        if (!omega_gripper_received_)
        {
            omega_gripper_received_ = true;
            RCLCPP_INFO(this->get_logger(), "First Omega gripper angle received: %.4f rad", omega_gripper_angle_);
        }
    }

    // ==================================================
    // 14. Communication freshness checks
    // ==================================================

    bool posesReady() const
    {
        if (!omega_pose_received_ || !kuka_pose_received_)
            return false;

        const auto now = std::chrono::steady_clock::now();

        double omega_age = std::chrono::duration<double>(now - omega_pose_time_).count();
        double kuka_age = std::chrono::duration<double>(now - kuka_pose_time_).count();

        return omega_age < pose_timeout_ && kuka_age < pose_timeout_;
    }

    bool pedalReady() const
    {
        if (!pedal_received_)
            return false;

        double pedal_age = std::chrono::duration<double>(std::chrono::steady_clock::now() - pedal_time_).count();

        return pedal_age < pedal_timeout_;
    }

    // ==================================================
    // 15. Reference pose initialization
    // ==================================================

    bool initializeReference()
    {
        if (!posesReady())
            return false;

        initializeWorkspace();
        omega_initial_position_ = omega_position_;
        omega_initial_rotation_ = omega_rotation_;

        kuka_initial_position_ = kuka_position_;
        kuka_initial_rotation_ = kuka_rotation_;

        omega_delta_position_.setZero();
        omega_delta_rotation_.setIdentity();
        kuka_delta_rotation_.setIdentity();

        kuka_target_position_ = kuka_position_;
        kuka_target_rotation_ = kuka_rotation_;
        // Re-anchor to the measured pose on each clutch engagement.
        // Keep the lock mode, but do not resume an old motion target.
        locked_rotation_ = kuka_rotation_;
        locked_position_ = kuka_position_;

        if (!checkWorkspace())
            return false;

        command_position_.setZero();
        command_rotation_.setIdentity();

        reference_initialized_ = true;

        RCLCPP_INFO(this->get_logger(), "Master-slave reference poses initialized.");
        RCLCPP_INFO(this->get_logger(), "Omega reference: [%.4f, %.4f, %.4f]", omega_initial_position_.x(), omega_initial_position_.y(), omega_initial_position_.z());
        RCLCPP_INFO(this->get_logger(), "KUKA reference: [%.4f, %.4f, %.4f]", kuka_initial_position_.x(), kuka_initial_position_.y(), kuka_initial_position_.z());

        return true;
    }

    // ==================================================
    // 16. Disable teleoperation
    // ==================================================

    void disableTeleop(const char *reason)
    {
        const bool was_enabled = teleop_enabled_;
        if (teleop_enabled_)
            RCLCPP_WARN(this->get_logger(), "Teleoperation DISABLED: %s", reason);

        teleop_enabled_ = false;
        reference_initialized_ = false;
        pedal_release_seen_ = false;
        command_position_.setZero();
        command_rotation_.setIdentity();
        if (was_enabled)
            publishTeleopState();
    }

    // ==================================================
    // 17. USB pedal clutch callback
    // ==================================================

    void pedalCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        bool previous_pressed = pedal_pressed_;
        bool previous_valid = pedalReady();

        if (!previous_valid)
            disableTeleop("Pedal communication interrupted.");

        pedal_pressed_ = msg->data;
        pedal_time_ = std::chrono::steady_clock::now();

        if (!pedal_received_)
        {
            pedal_received_ = true;
            RCLCPP_INFO(this->get_logger(), "USB pedal data received.");
        }

        // Released pedal: disable and allow a new activation
        if (!pedal_pressed_)
        {
            const bool was_enabled = teleop_enabled_;
            if (teleop_enabled_)
                RCLCPP_INFO(this->get_logger(), "Clutch RELEASED. Teleoperation disabled.");

            teleop_enabled_ = false;
            reference_initialized_ = false;
            pedal_release_seen_ = true;
            command_position_.setZero();
            command_rotation_.setIdentity();
            if (was_enabled)
                publishTeleopState();
            return;
        }

        // Rising edge: capture new reference poses
        if (previous_valid && !previous_pressed && pedal_release_seen_)
        {
            pedal_release_seen_ = false;

            if (!initializeReference())
            {
                disableTeleop("Reference initialization failed (pose unavailable or outside workspace).");
                RCLCPP_WARN(this->get_logger(), "Cannot enable teleoperation. Release and press the pedal again.");
                return;
            }

            teleop_enabled_ = true;
            RCLCPP_INFO(this->get_logger(), "Clutch PRESSED. Teleoperation enabled.");
        }
    }

    // ==================================================
    // 18. Position mapping
    // ==================================================

    void calculatePositionMapping()
    {
        // Freeze the desired TCP point in base axes, not the flange.
        // Ignore master translation while allowing independent rotation.
        if (position_locked_)
        {
            omega_delta_position_.setZero();
            kuka_target_position_ = locked_position_;
            return;
        }

        omega_delta_position_ = omega_position_ - omega_initial_position_;

        kuka_target_position_ = kuka_initial_position_ + position_scale_ * mapping_rotation_ * omega_delta_position_;
    }

    // ==================================================
    // 19. Orientation mapping
    // ==================================================

    void calculateOrientationMapping()
    {
        if (rotation_locked_)
        {
            omega_delta_rotation_.setIdentity();
            kuka_delta_rotation_.setIdentity();
            kuka_target_rotation_ = locked_rotation_;
            return;
        }

        omega_delta_rotation_ = omega_rotation_ * omega_initial_rotation_.transpose();

        Eigen::AngleAxisd delta_angle_axis(omega_delta_rotation_);

        Eigen::Matrix3d scaled_rotation = Eigen::AngleAxisd(orientation_scale_ * delta_angle_axis.angle(), delta_angle_axis.axis()).toRotationMatrix();

        kuka_delta_rotation_ = mapping_rotation_ * scaled_rotation * mapping_rotation_.transpose();

        kuka_target_rotation_ = kuka_delta_rotation_ * kuka_initial_rotation_;
    }

    // ==================================================
    // 20. Periodic mapping callback
    // ==================================================

    // Periodic master-slave mapping
    void mappingCallback()
    {
        if (!teleop_enabled_)
            return;

        // Communication and clutch protection
        if (!pedalReady())
        {
            disableTeleop("Pedal timeout.");
            return;
        }

        if (!posesReady())
        {
            disableTeleop("Master or slave pose timeout.");
            return;
        }

        if (!pedal_pressed_ || !reference_initialized_)
        {
            disableTeleop("Clutch or reference invalid.");
            return;
        }

        // Calculate desired Cartesian pose
        calculatePositionMapping();
        calculateOrientationMapping();

        if (!kuka_target_position_.allFinite() || !kuka_target_rotation_.allFinite())
        {
            disableTeleop("Invalid mapping result.");
            return;
        }

        // Workspace protection
        if (!checkWorkspace())
        {
            disableTeleop("Actual or target position outside Cartesian workspace.");
            return;
        }

        // Tracking error protection
        calculateTrackingError();

        // Preserve the absolute TCP target (including position lock). A large
        // finite operator displacement is not itself a hardware fault; the
        // planner limits its reference against measured flange feedback.
        if (!std::isfinite(position_error_norm_) ||
            !std::isfinite(orientation_error_angle_))
        {
            disableTeleop("Non-finite Cartesian tracking error.");
            return;
        }
        if (!checkTrackingError())
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "FAST: large TCP target error; planner will limit reference motion.");
        }

        // Calculate limited motion command
        calculateLimitedCommand();

        // Publish the absolute desired pose, not the limited increment.
        publishTargetPose();

        // Debug information
        Eigen::Vector3d target_rpy = rotationToRPY(kuka_target_rotation_);
        Eigen::Vector3d command_rpy = rotationToRPY(command_rotation_);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Target XYZ: [%.4f, %.4f, %.4f] | RPY: [%.4f, %.4f, %.4f]",
            kuka_target_position_.x(), kuka_target_position_.y(), kuka_target_position_.z(),
            target_rpy.x(), target_rpy.y(), target_rpy.z());

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Tracking error: %.4f m | %.4f rad", position_error_norm_, orientation_error_angle_);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Command XYZ: [%.4f, %.4f, %.4f] | RPY: [%.4f, %.4f, %.4f]",
            command_position_.x(), command_position_.y(), command_position_.z(),
            command_rpy.x(), command_rpy.y(), command_rpy.z());
    }

    // Publish the desired absolute pose (same controlled point as feedback).
    void publishTargetPose()
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = target_frame_;
        msg.pose.position.x = kuka_target_position_.x();
        msg.pose.position.y = kuka_target_position_.y();
        msg.pose.position.z = kuka_target_position_.z();

        Eigen::Quaterniond q(kuka_target_rotation_);
        q.normalize();
        msg.pose.orientation.x = q.x();
        msg.pose.orientation.y = q.y();
        msg.pose.orientation.z = q.z();
        msg.pose.orientation.w = q.w();
        target_pose_pub_->publish(msg);
    }

    // Publish enable heartbeat even when mapping is disabled.
    void publishTeleopState()
    {
        std_msgs::msg::Bool msg;
        msg.data = teleop_enabled_;
        teleop_enabled_pub_->publish(msg);
    }

    // Configure stdin for immediate, non-blocking character input.
    // Keep ISIG enabled so Ctrl+C still works.
    void initializeKeyboard()
    {
        if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &original_terminal_) != 0)
        {
            RCLCPP_WARN(this->get_logger(), "No interactive terminal. R/P keys unavailable; startup lock modes retained.");
            return;
        }

        struct termios settings = original_terminal_;
        settings.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
        settings.c_cc[VMIN] = 0;
        settings.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &settings) != 0)
        {
            RCLCPP_WARN(this->get_logger(), "Cannot configure keyboard; startup lock modes retained.");
            return;
        }
        keyboard_ready_ = true;
    }

    void restoreKeyboard()
    {
        if (keyboard_ready_)
        {
            tcsetattr(STDIN_FILENO, TCSANOW, &original_terminal_);
            keyboard_ready_ = false;
        }
    }

    // Consume a bounded number of characters each timer tick.
    // Suppress typical autorepeat bursts by requiring a quiet interval.
    void readKeyboard()
    {
        if (!keyboard_ready_)
            return;

        char keys[64];
        const ssize_t count = read(STDIN_FILENO, keys, sizeof(keys));
        if (count < 0)
        {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
                return;
            restoreKeyboard();
            rotation_locked_ = true;
            position_locked_ = true;
            disableTeleop("Keyboard input failed.");
            return;
        }

        for (ssize_t i = 0; i < count; ++i)
        {
            const auto now = std::chrono::steady_clock::now();
            // Debounce each key independently so P and R can be used together.
            if (keys[i] == 'r' || keys[i] == 'R')
            {
                const bool new_press = !r_seen_ || now - last_r_time_ >= r_quiet_period_;
                last_r_time_ = now;
                r_seen_ = true;
                if (new_press)
                    toggleRotationLock();
            }
            else if (keys[i] == 'p' || keys[i] == 'P')
            {
                const bool new_press = !p_seen_ || now - last_p_time_ >= p_quiet_period_;
                last_p_time_ = now;
                p_seen_ = true;
                if (new_press)
                    togglePositionLock();
            }
        }
    }

    // Toggle the orientation mode without modifying translation references.
    void toggleRotationLock()
    {
        if (teleop_enabled_ && (!posesReady() || !pedalReady() || !pedal_pressed_ || !reference_initialized_))
            disableTeleop("Invalid state during rotation mode switch.");

        if (rotation_locked_)
        {
            if (teleop_enabled_)
            {
                // Ignore all master rotation accumulated while locked.
                // Use the last desired orientation to avoid a command jump.
                omega_initial_rotation_ = omega_rotation_;
                kuka_initial_rotation_ = locked_rotation_;
                omega_delta_rotation_.setIdentity();
                kuka_delta_rotation_.setIdentity();
            }
            rotation_locked_ = false;
            RCLCPP_INFO(this->get_logger(), "Rotation UNLOCKED.");
        }
        else
        {
            if (teleop_enabled_)
                locked_rotation_ = kuka_target_rotation_;
            rotation_locked_ = true;
            RCLCPP_INFO(this->get_logger(), "Rotation LOCKED.");
        }
        // While disabled, only change mode. The next clutch activation
        // captures fresh references and does not issue a motion command here.
    }

    // Toggle translation independently of orientation. When active, freeze
    // the last desired TCP position rather than jumping to measured feedback.
    // On unlock, rebase only the translation channel to discard master motion
    // accumulated while locked. The first unlocked target is continuous.
    void togglePositionLock()
    {
        if (teleop_enabled_ && (!posesReady() || !pedalReady() || !pedal_pressed_ || !reference_initialized_))
            disableTeleop("Invalid state during position mode switch.");

        if (position_locked_)
        {
            if (teleop_enabled_)
            {
                omega_initial_position_ = omega_position_;
                kuka_initial_position_ = locked_position_;
                omega_delta_position_.setZero();
            }
            position_locked_ = false;
            RCLCPP_INFO(this->get_logger(), "TCP position UNLOCKED.");
        }
        else
        {
            if (teleop_enabled_)
            {
                locked_position_ = kuka_target_position_;
                RCLCPP_INFO(this->get_logger(),
                    "TCP position LOCKED at [%.6f, %.6f, %.6f] m in %s.",
                    locked_position_.x(), locked_position_.y(), locked_position_.z(),
                    target_frame_.c_str());
            }
            else
            {
                RCLCPP_INFO(this->get_logger(),
                    "TCP position LOCKED. Reference will be captured at next clutch engagement.");
            }
            position_locked_ = true;
        }
        // While disabled, only change the mode. No motion is published here.
        // initializeReference() captures the actual TCP on the next clutch.
    }

    // Check actual and target Cartesian positions
    bool checkWorkspace() const
    {
        if (!workspace_initialized_ || !kuka_target_position_.allFinite() || !kuka_position_.allFinite())
            return false;

        // Always reject non-finite inputs, but do not enforce a local
        // Cartesian box in Free mode. The planner still checks robot feedback.
        if (free_mode_)
            return true;

        const bool actual_inside =
            (kuka_position_.array() >= workspace_min_.array()).all() &&
            (kuka_position_.array() <= workspace_max_.array()).all();

        const bool target_inside =
            (kuka_target_position_.array() >= workspace_min_.array()).all() &&
            (kuka_target_position_.array() <= workspace_max_.array()).all();

        return actual_inside && target_inside;
    }

    // Calculate Cartesian tracking errors
    void calculateTrackingError()
    {
        position_error_ = kuka_target_position_ - kuka_position_;
        orientation_error_ = kuka_target_rotation_ * kuka_rotation_.transpose();

        position_error_norm_ = position_error_.norm();
        orientation_error_angle_ = Eigen::AngleAxisd(orientation_error_).angle();
    }

    // Check Cartesian tracking error limits
    bool checkTrackingError() const
    {
        return std::isfinite(position_error_norm_) &&
            std::isfinite(orientation_error_angle_) &&
            (free_mode_ || (position_error_norm_ <= max_position_error_ &&
                            orientation_error_angle_ <= max_orientation_error_));
    }

    // Limit Cartesian motion increments
    void calculateLimitedCommand()
    {
        // In Free mode these values are diagnostic only. Publish the absolute
        // target exactly as in Fast mode; do not clip the displayed error.
        // Finite error magnitudes have already been checked by the caller.
        if (free_mode_)
        {
            command_position_ = position_error_;
            command_rotation_ = orientation_error_;
            return;
        }

        // Translation limit
        command_position_ = position_error_;

        if (position_error_norm_ > max_position_step_)
            command_position_ *= max_position_step_ / position_error_norm_;

        // Rotation limit
        Eigen::AngleAxisd angle_axis(orientation_error_);
        double limited_angle = std::min(angle_axis.angle(), max_orientation_step_);

        command_rotation_ = Eigen::AngleAxisd(limited_angle, angle_axis.axis()).toRotationMatrix();
    }

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OmegaKukaMapping>();
    try
    {
        rclcpp::spin(node);
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(node->get_logger(), "Mapping node failed: %s", e.what());
        node.reset();
        if (rclcpp::ok())
            rclcpp::shutdown();
        return 1;
    }
    node.reset();
    if (rclcpp::ok())
        rclcpp::shutdown();
    return 0;
}
