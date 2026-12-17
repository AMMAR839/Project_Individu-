"""Start only the manual CAN bridge; keyboard needs its own terminal."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Keep motor commands disabled unless explicitly enabled at startup."""
    return LaunchDescription([
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        Node(
            package='canbus_cmd_vel',
            executable='canbus_cmd_vel',
            name='canbus_cmd_vel',
            output='screen',
            parameters=[{
                'enable_motion': ParameterValue(
                    LaunchConfiguration('enable_motion'), value_type=bool),
                'can_interface': LaunchConfiguration('can_interface'),
            }],
        ),
    ])
