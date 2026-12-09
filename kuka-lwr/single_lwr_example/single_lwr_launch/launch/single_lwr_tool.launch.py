"""ROS 2 launch for KUKA LWR4+ with simulation and hardware profiles."""

from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ============================================================
    # 1. Package directories
    # ============================================================

    robot = Path(get_package_share_directory('single_lwr_robot'))
    package = Path(get_package_share_directory('single_lwr_launch'))
    moveit = Path(get_package_share_directory('single_lwr_moveit'))
    tool = Path(get_package_share_directory('lwr_robot_tool'))
    lwr_hw = Path(get_package_share_directory('lwr_hw'))
    ros_gz_sim = Path(get_package_share_directory('ros_gz_sim'))

    cartesian_position = Path(
        get_package_share_directory('cartesian_position_node')
    )

    # ============================================================
    # 2. Hardware interface configuration
    # ============================================================

    hw_interface = yaml.safe_load(
        (robot / 'config/hw_interface.yaml').read_text()
    )['lwr']

    use_lwr_sim = LaunchConfiguration('use_lwr_sim')
    lwr_powered = LaunchConfiguration('lwr_powered')

    # ============================================================
    # 3. Simulation and hardware controller configurations
    # ============================================================

    simulation_controllers = str(
        robot / 'config/controllers.yaml'
    )

    hardware_controllers = str(
        robot / 'config/controllers_real.yaml'
    )

    controllers = LaunchConfiguration('controllers_file')

    # ============================================================
    # 4. Robot model and hardware selection
    # ============================================================

    # Preserve the original hardware robot description.

    robot_xacro = [
        str(robot / 'robot') + '/',
        LaunchConfiguration('robot_name'),
        '.urdf.xacro'
    ]

    hardware_type = PythonExpression([
        "'gazebo' if '",
        use_lwr_sim,
        "'.lower() in ('true', '1') else ",
        "('real' if '",
        lwr_powered,
        "'.lower() in ('true', '1') else 'none')"
    ])

    xacro_args = (
        ' use_stiffness_joints:=false'
        ' hw_root:={}'
        ' hw_tip:={}'
    ).format(
        hw_interface['root'],
        hw_interface['tip']
    )

    # ============================================================
    # 5. Robot description with gripper
    # ============================================================

    robot_description_command = Command([
        FindExecutable(name='xacro'),
        ' ',
        str(tool / 'urdf/lwr_with_tool.urdf'),

        ' ros2_control_hardware_type:=',
        hardware_type,

        ' ros2_control_params_file:=',
        controllers,

        ' fri_port:=',
        LaunchConfiguration('port'),

        ' fri_ip:=',
        LaunchConfiguration('ip'),

        ' fri_init_file:=',
        LaunchConfiguration('file'),

        xacro_args
    ])

    robot_description = ParameterValue(
        robot_description_command,
        value_type=str
    )

    return LaunchDescription([

        # ========================================================
        # 6. Launch arguments
        # ========================================================

        DeclareLaunchArgument(
            'robot_name',
            default_value='single_lwr_robot'
        ),

        DeclareLaunchArgument(
            'use_lwr_sim',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'lwr_powered',
            default_value='false'
        ),

        # Select the controller YAML automatically.
        # Simulation: controllers.yaml
        # Hardware: controllers_real.yaml

        DeclareLaunchArgument(
            'controllers_file',
            default_value=PythonExpression([
                "'", simulation_controllers,
                "' if '",
                use_lwr_sim,
                "'.lower() in ('true', '1') else '",
                hardware_controllers,
                "'"
            ]),
            description='Simulation or hardware controller YAML.'
        ),

        # Select the corresponding TCP calibration.

        DeclareLaunchArgument(
            'tooltip',
            default_value=PythonExpression([
                "'gripper_sim_tooltip' if '",
                use_lwr_sim,
                "'.lower() in ('true', '1') else ",
                "'gripper_real_tooltip'"
            ]),
            description='Simulation or real gripper TCP calibration.'
        ),

        # ========================================================
        # 7. FRI configuration
        # ========================================================

        DeclareLaunchArgument(
            'port',
            default_value='49938'
        ),

        DeclareLaunchArgument(
            'ip',
            default_value='192.168.10.2'
        ),

        DeclareLaunchArgument(
            'file',
            default_value=str(
                robot / 'config/980241-FRI-Driver.init'
            )
        ),

        DeclareLaunchArgument(
            't1_limits',
            default_value='false'
        ),

        # Preserve the original default controller.
        # TCP IK must be selected explicitly.

        DeclareLaunchArgument(
            'controllers',
            default_value='one_task_inverse_kinematics'
        ),

        DeclareLaunchArgument(
            'stopped_controllers',
            default_value='gravity_compensation_controller'
        ),

        DeclareLaunchArgument(
            'load_moveit',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'use_rviz',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'gui',
            default_value='true'
        ),

        # Preserve the existing laboratory update rate.

        DeclareLaunchArgument(
            'update_rate',
            default_value='100'
        ),

        # ========================================================
        # 8. ROS clock configuration
        # ========================================================

        SetParameter(
            name='use_sim_time',
            value=True,
            condition=IfCondition(use_lwr_sim)
        ),

        SetParameter(
            name='use_sim_time',
            value=False,
            condition=UnlessCondition(use_lwr_sim)
        ),

        # ========================================================
        # 9. Joint and robot state publishers
        # ========================================================

        Node(
            name='joint_state_publisher',
            package='joint_state_publisher',
            executable='joint_state_publisher',

            parameters=[{
                'robot_description': robot_description,
                'source_list': ['/lwr/joint_states']
            }]
        ),

        # Real robot state publisher.

        Node(
            name='robot_state_publisher',
            package='robot_state_publisher',
            executable='robot_state_publisher',

            parameters=[{
                'robot_description': robot_description
            }],

            condition=UnlessCondition(use_lwr_sim)
        ),

        # Gazebo robot state publisher.

        Node(
            name='robot_state_publisher',
            namespace='lwr',
            package='robot_state_publisher',
            executable='robot_state_publisher',

            parameters=[{
                'robot_description': robot_description
            }],

            remappings=[
                ('joint_states', '/joint_states'),
                ('robot_description', '/robot_description')
            ],

            condition=IfCondition(use_lwr_sim)
        ),

        # ========================================================
        # 10. RViz
        # ========================================================

        Node(
            name='lwr_rviz',
            package='rviz2',
            executable='rviz2',
            respawn=False,
            output='screen',

            arguments=[
                '-d',
                str(package / 'launch/rviz_config.rviz')
            ],

            condition=IfCondition(
                LaunchConfiguration('use_rviz')
            )
        ),

        # ========================================================
        # 11. Gazebo simulation
        # ========================================================

        GroupAction(
            condition=IfCondition(use_lwr_sim),

            actions=[

                # Spawn the robot.

                Node(
                    name='spawn_urdf',
                    package='ros_gz_sim',
                    executable='create',
                    respawn=False,
                    output='screen',

                    parameters=[{
                        'robot_description': robot_description
                    }],

                    arguments=[
                        '-world', 'default',
                        '-param', 'robot_description',
                        '-name', LaunchConfiguration('robot_name')
                    ]
                ),

                # Start the Gazebo world.

                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(
                            ros_gz_sim /
                            'launch/gz_sim.launch.py'
                        )
                    ),

                    launch_arguments={
                        'gz_args':
                            '-r -v 3 ' +
                            str(
                                robot /
                                'worlds/simple_environment.world'
                            )
                    }.items()
                ),

                # Bridge simulation time.

                Node(
                    name='lwr_clock_bridge',
                    package='ros_gz_bridge',
                    executable='parameter_bridge',
                    output='screen',

                    parameters=[{
                        'config_file': str(
                            robot / 'config/clock_bridge.yaml'
                        )
                    }]
                ),
            ]
        ),

        # ========================================================
        # 12. Cartesian flange and TCP feedback
        # ========================================================
        #
        # Available in both simulation and hardware.
        #
        # end_effector: flange pose
        # tooltip: calibrated TCP pose
        # ========================================================

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(
                    cartesian_position /
                    'launch/cartesian_position.launch.py'
                )
            ),

            launch_arguments={
                'robot_description': robot_description_command,
                'root': hw_interface['root'],
                'tip': hw_interface['tip'],
                'tooltip': LaunchConfiguration('tooltip')
            }.items()
        ),

        # ========================================================
        # 13. MoveIt
        # ========================================================

        GroupAction(
            condition=IfCondition(
                LaunchConfiguration('load_moveit')
            ),

            actions=[

                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(
                            moveit /
                            'launch/move_group.launch.py'
                        )
                    ),

                    launch_arguments={
                        'allow_trajectory_execution': 'true',
                        'fake_execution': 'false',
                        'info': 'true',
                        'debug': 'false'
                    }.items()
                ),

                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(
                            moveit /
                            'launch/moveit_rviz.launch.py'
                        )
                    ),

                    launch_arguments={
                        'config': 'true',
                        'debug': 'false'
                    }.items()
                ),
            ]
        ),

        # ========================================================
        # 14. Real robot FRI hardware interface
        # ========================================================
        #
        # Hardware must not be started in Gazebo mode.
        # ========================================================

        GroupAction(
            condition=UnlessCondition(use_lwr_sim),

            actions=[

                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(
                            lwr_hw /
                            'launch/lwr_hw.launch.py'
                        )
                    ),

                    condition=IfCondition(lwr_powered),

                    launch_arguments={
                        'port':
                            LaunchConfiguration('port'),

                        'ip':
                            LaunchConfiguration('ip'),

                        'file_with_path':
                            LaunchConfiguration('file'),

                        'name':
                            'lwr',

                        'description_file':
                            robot_xacro,

                        'xacro_args':
                            xacro_args,

                        'controllers_file':
                            controllers,

                        'update_rate':
                            LaunchConfiguration('update_rate')

                    }.items()
                ),
            ]
        ),

        # ========================================================
        # 15. Controller spawner
        # ========================================================

        Node(
            namespace='lwr',
            name='controller_spawner',
            package='controller_manager',
            executable='spawner',

            respawn=False,
            output='screen',
            shell=True,

            arguments=[
                'joint_state_controller',
                'arm_state_controller',
                LaunchConfiguration('controllers'),
                '--controller-manager-timeout',
                '30'
            ]
        ),

        # ========================================================
        # 16. Inactive controllers
        # ========================================================

        Node(
            namespace='lwr',
            name='controller_stopper',
            package='controller_manager',
            executable='spawner',

            shell=True,
            output='screen',

            arguments=[
                '--stopped',
                LaunchConfiguration('stopped_controllers'),
                '--controller-manager-timeout',
                '30'
            ]
        ),
    ])
