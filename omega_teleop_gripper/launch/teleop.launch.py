"""Launch the Omega.7–KUKA teleoperation stack (ROS 2 Humble).

Start Gazebo/the robot controller and run pose_init separately before using
this launch file. Fast command publication is enabled by default for isolated Gazebo.
"""

import os
import shutil
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE = 'omega_teleop_gripper'


def launch_setup(context):
    """Validate the environment and construct the selected processes."""
    share = get_package_share_directory(PACKAGE)

    # Fast preserves the existing C++ defaults and planner YAML. Free is an
    # opt-in direct tracking overlay for isolated Gazebo trajectory inspection.
    # The planner retains measured URDF bounds, watchdogs and valid-data checks.
    profile = LaunchConfiguration('profile').perform(context)
    simulation = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    if profile == 'free' and not simulation:
        raise RuntimeError('Free profile requires use_sim_time:=true (Gazebo only).')
    commands_enabled = LaunchConfiguration('publish_robot_commands').perform(context) == 'true'
    confirmed = LaunchConfiguration('confirm_gazebo_only').perform(context) == 'true'
    hardware_file = LaunchConfiguration('hardware_profile_file').perform(context)
    if not simulation and not hardware_file:
        hardware_file = os.path.expanduser('~/.config/lwr_tcp/generated/teleop_planner_real.yaml')
    if not simulation:
        if not hardware_file or not os.path.isfile(hardware_file):
            raise RuntimeError('Hardware requires a generated teleop hardware profile file.')
        if LaunchConfiguration('controller_backend').perform(context) != 'tcp':
            raise RuntimeError('Hardware profile supports only the TCP backend.')
        with open(hardware_file) as f:
            params=yaml.safe_load(f)['teleop_planner']['ros__parameters']
        if params.get('deployment_mode')!='hardware' or params.get('use_sim_time') is not False:
            raise RuntimeError('Invalid hardware profile.')
        if commands_enabled and params.get('hardware_motion_enabled') is not True:
            raise RuntimeError('Hardware motion disabled by deployment configuration.')
    elif hardware_file:
        raise RuntimeError('Do not load a hardware profile in Gazebo.')
    if profile == 'free' and commands_enabled and not confirmed:
        raise RuntimeError('Free motion requires confirm_gazebo_only:=true. Isolate Gazebo from hardware first.')
    # ROS time is only a configuration guard: it cannot establish that the
    # downstream controller is connected to simulation rather than hardware.
    shared_tcp_config = os.path.join(share, 'config', 'teleop_planner.yaml')
    if not os.path.isfile(shared_tcp_config):
        raise RuntimeError(f'Required shared TCP configuration unavailable: {shared_tcp_config}')
    profile_files = [hardware_file] if not simulation else []
    if profile == 'free':
        path = os.path.join(share, 'config', 'teleop_free.yaml')
        if not os.path.isfile(path) or not os.access(path, os.R_OK):
            raise RuntimeError(f'Required Free Motion overlay unavailable: {path}')
        profile_files.append(path)

    # The planner already loads these two installed files in its C++ main().
    # Check them here for a clear launch-time error, but do not pass them again.
    if LaunchConfiguration('start_planner').perform(context) == 'true':
        for filename in ('robot_description.yaml', 'teleop_planner.yaml'):
            path = os.path.join(share, 'config', filename)
            if not os.path.isfile(path) or not os.access(path, os.R_OK):
                raise RuntimeError(f'Required planner configuration unavailable: {path}')

    # Mapping uses POSIX termios on stdin. emulate_tty alone does not forward
    # keyboard input from ros2 launch. xterm gives the process its own real PTY.
    # Do not use a detached terminal server or a shell that remains open after
    # the mapping executable exits: launch should supervise the xterm process.
    if LaunchConfiguration('start_mapping').perform(context) == 'true':
        if shutil.which('xterm') is None:
            raise RuntimeError('Install xterm: sudo apt install xterm')
        if not os.environ.get('DISPLAY'):
            raise RuntimeError('Mapping requires an accessible X11 display for xterm.')

    # Use explicit bool conversions, not string-valued ROS parameters.
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    publish_commands = ParameterValue(
        LaunchConfiguration('publish_robot_commands'), value_type=bool)

    # Hardware input nodes use their own wall/system time. Keep the driver's
    # original node name and topic namespace; do not rename or remap it.
    omega = Node(
        package='omega', executable='master', output='screen',
        condition=IfCondition(LaunchConfiguration('start_omega')),
    )
    pedal = Node(
        package=PACKAGE, executable='pedal_reader.py', output='screen',
        condition=IfCondition(LaunchConfiguration('start_pedal')),
    )

    # xterm -e must be followed by the executable and its arguments. ROS 2
    # launch appends them automatically. Focus this window to press R.
    mapping = Node(
        package=PACKAGE, executable='omega_kuka_mapping',
        name='omega_kuka_mapping', output='screen',
        prefix=['xterm -T "Omega KUKA Mapping - P: Position / R: Rotation Lock" -e'],
        parameters=([shared_tcp_config] if simulation else []) + profile_files + [{'use_sim_time': sim_time, 'free_mode': profile == 'free'}],
        condition=IfCondition(LaunchConfiguration('start_mapping')),
    )

    # Planner main() prepends robot_description.yaml and teleop_planner.yaml
    # before the launch-supplied ROS arguments. The optional profile overlay
    # is therefore intended to override the base defaults. Explicit clock and
    # publication settings are supplied last; a profile never enables motion.
    # Both nodes receive the same overlay, scoped by their exact node names.
    planner = Node(
        package=PACKAGE, executable='teleop_planner', name='teleop_planner',
        arguments=['--hardware-profile'] if not simulation else [],
        output='screen',
        parameters=profile_files + [{'use_sim_time': sim_time,
                     'publish_robot_commands': publish_commands,
                     'controller_backend': LaunchConfiguration('controller_backend'),
                     'free_mode': profile == 'free', 'confirm_gazebo_only': confirmed}],
        condition=IfCondition(LaunchConfiguration('start_planner')),
    )

    # Register exit handlers before starting the nodes so early startup
    # failures are detected. No automatic respawn: a fresh operator-controlled
    # startup is required. This is process supervision, NOT a robot E-stop.
    nodes = [('Omega master', omega), ('Pedal reader', pedal),
             ('Mapping terminal', mapping), ('Teleop planner', planner)]
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason=f'{label} exited'))],
    )) for label, node in nodes]

    # Closing the xterm normally terminates its child process. The exit
    # handler then requests shutdown of the other launched processes.
    # Actual stopping still depends on the downstream robot controller.
    # No fixed startup delays: existing feedback watchdogs and the clutch
    # handshake determine readiness. Release the pedal before enabling motion.
    return ([LogInfo(msg=f'Teleoperation profile: {profile}; command publication: ' +
                     LaunchConfiguration('publish_robot_commands').perform(context)),
             LogInfo(msg='Start with pedal released. Focus the Mapping xterm for P/R.')]
            + handlers + [node for _, node in nodes])


def generate_launch_description():
    """Expose independent node switches and a default Fast motion and optional preview mode."""
    # Gazebo is started separately. Real hardware uses use_sim_time:=false;
    # the fast simulation configuration has not been validated on hardware.
    defaults = [
        ('use_sim_time', 'true', 'Use Gazebo ROS time for mapping and planner stamps.'),
        ('publish_robot_commands', 'true', 'Enable downstream commands; simulation tests only.'),
        ('confirm_gazebo_only', 'false', 'Confirm simulator is isolated from hardware before Free command output.'),
        ('start_omega', 'true', 'Start the existing Omega hardware driver.'),
        ('start_pedal', 'true', 'Start the USB foot pedal reader.'),
        ('start_mapping', 'true', 'Start mapping in a dedicated xterm window.'),
        ('start_planner', 'true', 'Start the online Cartesian planner.'),
    ]
    arguments = [DeclareLaunchArgument(name, default_value=value,
                 choices=['true', 'false'], description=description)
                 for name, value, description in defaults]
    arguments.append(DeclareLaunchArgument(
        'profile', default_value='fast', choices=['fast', 'free'],
        description='Fast online planning or Free direct tracking (simulation only).'))
    arguments.append(DeclareLaunchArgument('hardware_profile_file', default_value='', description='Generated hardware teleop YAML; simulation leaves this empty.'))
    arguments.append(DeclareLaunchArgument(
        'controller_backend', default_value='tcp', choices=['tcp', 'flange'],
        description='Match the active ros2_control controller.'))
    # Resolve launch configurations only after argument declarations have
    # been evaluated. This also permits conditional environment checks.
    return LaunchDescription(arguments + [OpaqueFunction(function=launch_setup)])
