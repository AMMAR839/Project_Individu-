"""Run the existing MID360 driver only, without mapping or CAN."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = str(Path(get_package_share_directory('lidarslam')) / 'param/MID360_mapping_config.json')
    return LaunchDescription([
        DeclareLaunchArgument('lidar_config', default_value=config),
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', output='screen', parameters=[{
                 'xfer_format': 0, 'multi_topic': 0, 'data_src': 0,
                 'publish_freq': 10.0, 'output_data_type': 0,
                 'frame_id': 'livox_frame',
                 'user_config_path': LaunchConfiguration('lidar_config'),
                 'cmdline_input_bd_code': 'livox0000000001'}]),
    ])
