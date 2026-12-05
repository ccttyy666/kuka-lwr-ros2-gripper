"""Publish flange and calibrated TCP states from KUKA LWR joint states."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # Default calibration for the CAD gripper in Gazebo only.
        # Override explicitly with a validated calibration for real hardware.
        DeclareLaunchArgument('tooltip', default_value='gripper_sim_tooltip',
                              description='Entry in tool_configuration.yaml'),

        # Keep the kinematic chain ending at the flange (lwr_7_link).
        # The Cartesian Position Node applies the TCP transform separately.
        DeclareLaunchArgument('robot_description'),
        DeclareLaunchArgument('root'),
        DeclareLaunchArgument('tip'),

        Node(
            name='cartesian_position_node',
            package='cartesian_position_node',
            executable='cartesian_position_node',
            arguments=['/lwr/joint_states'],
            respawn=False,
            parameters=[{
                'robot_description': ParameterValue(
                    LaunchConfiguration('robot_description'), value_type=str),
                'lwr': {
                    'root': LaunchConfiguration('root'),
                    'tip': LaunchConfiguration('tip'),
                },
                'tooltip': LaunchConfiguration('tooltip'),
            }],
        ),
    ])
