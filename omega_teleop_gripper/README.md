# Omega.7–KUKA LWR4+ Teleoperation

**ROS 2 package:** `omega_teleop_gripper`  
**Author:** Tingyu Chen  
**Affiliation:** NearLab, Politecnico di Milano  
**Date:** December 4, 2026

## 1. Overview

`omega_teleop_gripper` is a ROS 2 package for Cartesian master–slave teleoperation of a KUKA LWR4+ robot using a Force Dimension Omega.7 haptic device. It separates master–slave pose mapping from continuous trajectory generation and kinematic safety monitoring. A USB foot pedal acts as a hold-to-enable clutch, and a keyboard command switches between translation-only and full six-degree-of-freedom operation.

The package is intended for general robotic teleoperation research and development. The current configuration targets Gazebo testing; hardware operation has not been validated by this documentation. The package does not implement a bilateral force-feedback controller or medical gripper actuation.

## 2. Features

- Relative Cartesian position and orientation mapping with independent scaling.
- Foot-pedal clutch with reference-pose recapture on activation.
- Default orientation lock; interactive switching between 3-DoF and 6-DoF modes without intentionally discontinuous orientation targets.
- 50 Hz master–slave mapping and nominal 100 Hz online Cartesian reference generation.
- TCP-space velocity and acceleration constraints, braking-distance heuristic and controlled reference deceleration.
- Configurable flange-to-tool transformation.
- URDF-based KDL forward kinematics and Jacobian computation, adaptive damped least squares (DLS), joint limits and local motion prediction.
- Receive-time communication watchdogs, fault latching and release/re-press recovery.
- Preview mode enabled by default; separate diagnostic pose and status topics.

## 3. System architecture

```mermaid
flowchart TD
    O[Force Dimension Omega.7] --> D[Omega ROS 2 driver]
    D -->|Master pose, buttons, gripper angle| M[omega_kuka_mapping]
    P[USB foot pedal] --> R[pedal_reader.py]
    R -->|/teleop/clutch| M
    R -->|/teleop/clutch| T[teleop_planner]
    K[Keyboard R] --> M
    M -->|/teleop/target_pose| T
    M -->|/teleop/enabled| T
    T -->|PoseRPY - command mode only| I[one_task_inverse_kinematics]
    I --> J[Joint trajectory controller]
    J --> S[KUKA LWR4+ / Gazebo]
    S -->|Flange pose| M
    S -->|Flange pose and joint states| T
    T --> V[Reference pose and status diagnostics]
```

The existing Omega driver, robot model, Cartesian feedback publisher, inverse kinematics controller and joint trajectory controller are external dependencies. This package does not replace the robot's low-level controller.

| Node / executable | Responsibility |
| --- | --- |
| `pedal_reader.py` | Read USB pedal input and publish the clutch state. |
| `omega_kuka_mapping` | Map Omega.7 motion to an absolute desired flange pose; manage clutch, orientation locking and upstream safety checks. |
| `teleop_planner` | Generate a continuous reference in TCP space, convert it to flange commands and perform kinematic checks. |

## 4. Package layout

```text
omega_teleop_gripper/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   ├── robot_description.yaml
│   └── teleop_planner.yaml
├── scripts/
│   └── pedal_reader.py
└── src/
    ├── omega_kuka_mapping.cpp
    └── teleop_planner.cpp
```

`robot_description.yaml` must contain the URDF of the robot actually used for feedback and control. It is an environment-specific input, not a generic replacement robot model.

## 5. Requirements

### Hardware and simulation

- Force Dimension Omega.7 and a compatible Force Dimension SDK/ROS 2 driver.
- USB foot pedal supported by the Linux input subsystem.
- KUKA LWR4+ robot model and compatible ROS 2 control stack; Gazebo for simulation tests.
- A calibrated tool transform when using a gripper or another offset tool.

### Software

Development environment: Ubuntu 22.04, ROS 2 Humble, C++17 and Python 3.

| Dependency | Purpose |
| --- | --- |
| `ament_cmake`, `ament_index_cpp` | Build and installed configuration discovery |
| `rclcpp`, `rclpy` | C++ and Python ROS 2 interfaces |
| `geometry_msgs`, `sensor_msgs`, `std_msgs` | Standard message types |
| `lwr_controllers` | Custom `PoseRPY` and `PoseRPYStamped` messages |
| Eigen3 | Linear algebra and SO(3) operations |
| `kdl_parser`, `orocos_kdl_vendor`, Orocos KDL, `urdf` | Robot model and kinematics |
| Python `evdev` | Linux pedal input |

The Omega SDK and its driver must be installed and configured separately. The teleoperation package consumes ROS messages rather than linking directly to the proprietary SDK.

## 6. Installation and build

Place the package and its external ROS packages under the workspace `src/` directory. The examples below use `~/tissue_retraction_ws`.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-evdev libeigen3-dev \
    ros-humble-ament-index-cpp ros-humble-kdl-parser \
    ros-humble-orocos-kdl-vendor ros-humble-urdf

cd ~/tissue_retraction_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to omega_teleop_gripper --symlink-install
source install/setup.bash
```

Build the external `omega` driver and the required KUKA simulation/controller packages as well if they are not already installed. Check that the local `package.xml` declares the required dependencies. Proprietary SDK setup and custom KUKA packages may require separate installation steps.

```bash
ros2 pkg executables omega_teleop_gripper
```

Expected executables: `omega_kuka_mapping`, `teleop_planner` and `pedal_reader.py`.

### Robot description

The planner automatically loads both files from the installed package share directory:

```text
config/robot_description.yaml
config/teleop_planner.yaml
```

Use the existing KUKA URDF parameter file with the node key `teleop_planner` (or a suitable `/**` wildcard). For example, the following is a **schematic** YAML structure; replace the placeholder with the complete matching URDF:

```yaml
teleop_planner:
  ros__parameters:
    robot_description: |
      <!-- Complete robot URDF goes here -->
```

The default KDL chain runs from `lwr_base_link` to `lwr_7_link` and must have seven revolute joints with valid position and velocity limits. Missing configuration files or an invalid robot model prevent planner startup. Rebuild after installing or changing configuration files, and verify the paths printed at startup.

### Foot pedal

Identify the Linux input device, for example:

```bash
ls -l /dev/input/by-id/
```

Configure the pedal reader for the correct device and key code. The development setup used a USB keyboard-style pedal reporting `KEY_K`. Device identifiers and key mappings vary by pedal. Ensure the current user has authorized read access to the selected input device (prefer a narrowly scoped udev rule rather than world-writable permissions or running the entire ROS stack as root).

## 7. Running the package

Use separate terminals, source the workspace in each, and start with the pedal released.

### Step 1 — Start Gazebo and the KUKA control stack

Launch the compatible KUKA LWR4+ simulation, Cartesian feedback publisher, `one_task_inverse_kinematics` and joint trajectory controller using the launch files provided by the installed robot stack. Initialize a non-singular robot configuration within the safe joint range before enabling teleoperation. The exact launch command depends on that external stack.

### Step 2 — Start the Omega driver

```bash
ros2 run omega master
```

### Step 3 — Start the pedal reader

```bash
ros2 run omega_teleop_gripper pedal_reader.py
```

Confirm that `/teleop/clutch` reports `false` when released and `true` while pressed.

### Step 4 — Start master–slave mapping

```bash
ros2 run omega_teleop_gripper omega_kuka_mapping
```

Keep this terminal focused for keyboard input. Orientation is locked at startup. The `r` or `R` key toggles orientation control without requiring Enter. Allow at least 750 ms of quiet time between presses; terminal character input cannot reliably detect key release.

### Step 5 — Start the planner in preview mode

```bash
ros2 run omega_teleop_gripper teleop_planner
```

Preview mode does not create the downstream robot-command publisher. It still runs planning and kinematic checks against live feedback. Since the robot does not follow the preview reference, large excursions can trigger tracking-error checks.

Inspect the reference and status topics before enabling command output:

```bash
ros2 topic echo /teleop/planner_pose
ros2 topic echo /teleop/planner_tcp_pose
ros2 topic echo /teleop/planner_active
ros2 topic echo /teleop/planner_fault
```

### Step 6 — Enable command output in Gazebo only

After verifying preview operation, stop the preview planner. Ensure no physical robot is connected to the command path and no other motion-command source (including `smooth_traj`) is running. Then start:

```bash
ros2 run omega_teleop_gripper teleop_planner \
    --ros-args -p publish_robot_commands:=true
```

```bash
ros2 param get /teleop_planner publish_robot_commands
ros2 topic info /lwr/one_task_inverse_kinematics/command -v
```

Verify the intended controller subscription and a single intended command publisher before pressing the pedal. The publication flag is not an automatic simulation/hardware detector.

### Operator controls

| Input | Behavior |
| --- | --- |
| Press and hold pedal | Request teleoperation after valid release/enable handshake and safety checks. |
| Release pedal | Stop tracking the moving goal, decelerate the reference, then hold. |
| Translate Omega.7 | Change desired Cartesian position. |
| Rotate Omega.7 with orientation unlocked | Change desired orientation. |
| Press `R` | Toggle orientation lock, whether the pedal is pressed or released. |
| Release and press again | Recapture mapping references; resume after a cleared fault when conditions permit. |
| `Ctrl+C` | Terminate the process; not a robot emergency stop. |

Re-locking during active teleoperation preserves the current desired orientation, not necessarily the measured orientation. Residual orientation error can still be tracked. Unlocking during active teleoperation resets rotational references without resetting the translation reference. The mode persists across pedal releases; a new activation captures the actual robot pose again.

## 8. ROS 2 interfaces

Message types below use the ROS 2 `package/msg/Type` notation.

### Mapping subscriptions

| Topic | Message type |
| --- | --- |
| `/omega0/pose` | `geometry_msgs/msg/PoseStamped` |
| `/omega0/buttons` | `sensor_msgs/msg/Joy` |
| `/omega0/gripper_angle` | `std_msgs/msg/Float32` |
| `/cartesian_position/pose/end_effector` | `lwr_controllers/msg/PoseRPYStamped` |
| `/teleop/clutch` | `std_msgs/msg/Bool` |

The buttons and gripper angle are received but are not used to actuate the slave gripper in this version.

### Mapping publications

| Topic | Message type | Behavior |
| --- | --- | --- |
| `/teleop/target_pose` | `geometry_msgs/msg/PoseStamped` | Absolute desired flange pose, nominal 50 Hz while enabled and valid |
| `/teleop/enabled` | `std_msgs/msg/Bool` | Nominal 50 Hz heartbeat, including disabled state |

### Planner subscriptions

| Topic | Message type |
| --- | --- |
| `/teleop/target_pose` | `geometry_msgs/msg/PoseStamped` |
| `/teleop/enabled` | `std_msgs/msg/Bool` |
| `/teleop/clutch` | `std_msgs/msg/Bool` |
| `/cartesian_position/pose/end_effector` | `lwr_controllers/msg/PoseRPYStamped` |
| `/lwr/joint_states` | `sensor_msgs/msg/JointState` |

Joint states must include valid positions and velocities for all seven joints; joint names are mapped into KDL chain order.

### Planner publications

| Topic | Message type | Meaning |
| --- | --- | --- |
| `/teleop/planner_pose` | `geometry_msgs/msg/PoseStamped` | Planned flange reference |
| `/teleop/planner_tcp_pose` | `geometry_msgs/msg/PoseStamped` | Planned tool reference |
| `/teleop/planner_active` | `std_msgs/msg/Bool` | Planner is in `ACTIVE` state |
| `/teleop/planner_fault` | `std_msgs/msg/Bool` | Planner is in `FAULT` state |
| `/lwr/one_task_inverse_kinematics/command` | `lwr_controllers/msg/PoseRPY` | Absolute flange command; publisher exists only in command mode |

The nominal planner timer frequency is 100 Hz. Pose publication depends on the state and safety checks. `planner_active=false` does not mean the physical robot is stationary: braking and hold commands can still be issued.

## 9. Configuration (Gazebo Fast profile)

Parameters are read at node startup. Do not assume that changing a parameter on a running node updates the cached control variables. Restart nodes after making changes.

### Mapping defaults

Defined in `src/omega_kuka_mapping.cpp`; startup overrides can be supplied using ROS arguments.

| Parameter | Default | Unit / meaning |
| --- | ---: | --- |
| `position_scale` | 1.0 | Translation scale |
| `orientation_scale` | 0.7 | Rotation scale |
| `pose_timeout` | 0.2 | s |
| `pedal_timeout` | 0.1 | s |
| `max_position_step` | 0.1 | m |
| `max_orientation_step` | 0.1 | rad |
| `max_position_error` | 0.2 | m |
| `max_orientation_error` | 1.0 | rad |
| `workspace_radius` | 1.5 | m; Cartesian cube half-width |
| `target_frame` | `lwr_base_link` | Base frame |

The increment limits apply to the calculated diagnostic command, not to the absolute target pose sent to the planner. The nominal mapping frequency is 50 Hz. The master-to-slave axis mapping matrix currently defaults to identity in the source; verify axis direction and alignment for each physical setup.

### Planner defaults

Defined in `config/teleop_planner.yaml` and matching C++ fallback defaults.

| Parameter | Default | Unit / meaning |
| --- | ---: | --- |
| `planning_frequency` | 100.0 | Hz |
| `position_gain` | 8.0 | 1/s |
| `orientation_gain` | 8.0 | 1/s |
| `max_linear_velocity` | 0.2 | m/s |
| `max_angular_velocity` | 0.5 | rad/s |
| `max_linear_acceleration` | 0.3 | m/s² |
| `max_angular_acceleration` | 2.0 | rad/s² |
| `position_tolerance` | 0.005 | m; reference deadband |
| `orientation_tolerance` | 0.02 | rad; reference deadband |
| `communication_timeout` | 0.2 | s |
| `workspace_radius` | 1.5 | m; flange workspace cube half-width |
| `max_position_error` | 0.2 | m; flange pose error limit |
| `max_orientation_error` | 1.0 | rad; flange orientation error limit |
| `fk_position_tolerance` | 0.01 | m |
| `fk_orientation_tolerance` | 0.05 | rad |
| `joint_limit_margin` | 0.174532925 | rad (10°) |
| `max_joint_velocity` | 1.0 | rad/s; additionally capped by URDF |
| `prediction_horizon` | 0.2 | s |
| `sigma_warning` | 0.1 | Jacobian warning threshold |
| `sigma_critical` | 0.01 | Jacobian fault threshold |
| `lambda_min` | 0.01 | Minimum DLS damping |
| `lambda_max` | 0.3 | Maximum DLS damping |
| `root_name` | `lwr_base_link` | KDL root |
| `tip_name` | `lwr_7_link` | KDL tip |
| `publish_robot_commands` | `false` | Preview by default |

The remaining tool parameters are:

```yaml
tcp_translation: [-0.009121515, 0.397611158, -0.243006116]
tcp_rotation_matrix: [0.0, -1.0, 0.0, 0.0, 0.0, -1.0, 1.0, 0.0, 0.0]
```

The translation is expressed in flange coordinates (metres), and the rotation matrix is flattened in row-major order. These are setup-specific values inherited from the earlier trajectory implementation; recalibrate for a different tool.

### Startup overrides

```bash
ros2 run omega_teleop_gripper omega_kuka_mapping \
    --ros-args -p position_scale:=0.5

ros2 run omega_teleop_gripper teleop_planner \
    --ros-args -p max_linear_velocity:=0.05 -p max_angular_velocity:=0.1
```

```bash
ros2 param dump /omega_kuka_mapping
ros2 param dump /teleop_planner
```

## 10. Implementation notes

The mapping node captures master and slave reference poses on clutch activation. Translation is mapped using scaled relative displacement, and orientation is mapped using the relative rotation and angle-axis scaling rather than independent Euler-angle increments. Orientation locking freezes the desired rotation.

The mapper's target is a **flange pose**, not a TCP pose. The planner converts both measured and desired flange poses into tool coordinates using `T_BG = T_BF * T_FG`, generates a continuous TCP reference, and converts back using `T_BF = T_BG * inverse(T_FG)`. The tool offset therefore is not applied twice. Because the mapper targets the flange, this does not establish pure rotation about the tool tip at the master–slave mapping level.

The planner computes proportional desired linear and angular velocities from reference-to-goal errors. It limits velocity norms, uses a braking-distance speed cap, limits changes in velocity per cycle, and integrates with trapezoidal velocity integration. Rotation integration uses the SO(3) exponential; RPY conversion occurs at the legacy command interface. The limits apply to the TCP reference, not directly to measured motion or flange linear velocity.

KDL supplies flange forward kinematics and the geometric Jacobian. SVD provides the minimum singular value and an adaptive DLS pseudoinverse. Candidate commands are checked using local estimates of joint displacement and velocity, together with measured and predicted joint limits. DLS is a prediction mechanism here, not the actual downstream IK controller.

### Planner state machine

| State | Behavior |
| --- | --- |
| `IDLE` | Wait for valid inputs and a new activation handshake. |
| `ACTIVE` | Track the current target while checks pass. |
| `STOPPING` | Ignore the previous goal and ramp reference velocities toward zero. |
| `HOLD` | Maintain the stopped reference and wait for a valid new activation. |
| `FAULT` | Latch the fault and attempt measured-pose hold when feedback is valid. |

Fault recovery requires safe feedback, released clutch, low upstream enable and nearly stationary measured joints (maximum absolute joint velocity no greater than 0.03 rad/s). A new press and fresh target are required before reactivation. Independent ROS topics use a receive-time handshake, not atomic session synchronization.

## 11. Safety and limitations

**The Gazebo Fast profile is not a validated hardware safety configuration.** It uses a broad 1.5 m workspace half-width and allows substantial pose error. At the configured maximum reference speed of 0.2 m/s and deceleration of 0.3 m/s², the ideal linear reference braking distance is approximately 66.7 mm, excluding feedback and communication delays. Physical stopping distance can be different.

The implemented checks include finite input validation, communication freshness, Cartesian workspace and pose error limits, FK consistency, URDF-derived soft joint limits, measured joint speed checks, singularity thresholds, DLS-based local predictions and detection of multiple downstream command publishers in command mode.

These checks do **not** constitute collision avoidance, a certified safety controller, a verified emergency stop or a proof of closed-loop stability. The workspace constrains flange coordinates, not the entire arm and tool volume. DLS prediction does not reproduce the downstream controller's exact joint motion or null-space policy. Reference velocity and acceleration limits do not guarantee physical velocity and acceleration limits. The planner does not implement jerk bounds or guarantee zero overshoot for a moving three-dimensional goal.

Feedback loss or process termination may prevent a reliable hold command. Use an independent validated stop path and hardware emergency stop. Before any real-robot operation, verify robot model, tool calibration, axis mapping, force/contact constraints, controller behavior, collision clearance and stopping performance under appropriate laboratory procedures. Establish a separate hardware-specific parameter profile.

## 12. Troubleshooting

| Symptom | Checks |
| --- | --- |
| Gazebo does not move | Check `publish_robot_commands`, planner active/fault flags, command topic messages and controller subscription. |
| Missing parameter file | Verify installed `config/` paths, YAML node key and full robot description. |
| Planner will not activate | Release pedal, wait for a low enable state, verify fresh pose/joint feedback and press again after the robot is stationary. |
| FK mismatch | Check URDF, joint names/order, base frame, chain tip and feedback convention. |
| Critical singularity or predicted joint violation | Initialize a suitable non-singular configuration and inspect the fault log; do not disable safeguards to force movement. |
| R key has no effect | Focus the interactive mapping terminal, check the installed executable version and allow the quiet interval. |
| Pedal state does not update | Verify Linux input device, key code, read permissions and reader process. |
| Tracking error trips | Check scaling, reference speed, actual robot response and frame consistency. Preview mode does not move the robot. |
| Conflicting commands | Stop other trajectory publishers before enabling planner output. |

Useful diagnostic commands:

```bash
ros2 topic hz /omega0/pose
ros2 topic hz /teleop/enabled
ros2 topic hz /teleop/planner_pose
ros2 topic echo /teleop/clutch --once
ros2 topic echo /teleop/planner_fault --once
ros2 topic info /lwr/one_task_inverse_kinematics/command -v
ros2 control list_controllers
```

## 13. Development status

The mapping, orientation lock and online planner are implemented. The current parameter profile is intended for ongoing Gazebo integration and tuning. This README does not certify end-to-end testing or hardware readiness. Future extensions may include gripper actuation, force feedback, collision monitoring and demonstration recording.

## 14. Author

**Tingyu Chen**  
NearLab, Politecnico di Milano
