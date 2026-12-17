"""MID360 mapping plus optional manual CAN; no autonomous command publishers."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_mapping(context):
    """Select an explicit driver format, mapping profile and optional manual bridge."""
    def value(name):
        return LaunchConfiguration(name).perform(context)

    slam_share = get_package_share_directory('lidarslam')
    can_share = get_package_share_directory('canbus_cmd_vel')
    profile = value('keyboard_profile')
    if profile not in ('slow', 'observed_fast'):
        raise ValueError('keyboard_profile must be slow or observed_fast')
    config = value('lidar_config')
    if not os.path.isfile(config):
        raise ValueError('LiDAR config not found: ' + config)
    can_parameters = []
    if profile == 'observed_fast':
        can_parameters.append(os.path.join(can_share, 'config', 'keyboard_observed_fast.yaml'))
    can_parameters.append({'enable_motion': value('enable_motion').lower() == 'true',
                           'can_interface': value('can_interface')})
    slam_arguments = {name: value(name) for name in (
        'rviz', 'publish_lidar_tf', 'lidar_x', 'lidar_y', 'lidar_z',
        'lidar_roll', 'lidar_pitch', 'lidar_yaw')}
    if value('output_dir'):
        slam_arguments['output_dir'] = value('output_dir')
    return [
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', output='screen', parameters=[{
                 'xfer_format': 0, 'multi_topic': 0, 'data_src': 0,
                 'publish_freq': 10.0, 'output_data_type': 0,
                 'frame_id': 'livox_frame', 'user_config_path': config,
                 'cmdline_input_bd_code': 'livox0000000001'}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'lidarslam.launch.py')),
            launch_arguments=slam_arguments.items()),
        Node(package='canbus_cmd_vel', executable='canbus_cmd_vel',
             name='canbus_cmd_vel', condition=IfCondition(LaunchConfiguration('with_can')),
             parameters=can_parameters, output='screen'),
    ]


def generate_launch_description():
    """Start mapping by default without opening CAN or requesting motion."""
    slam_share = get_package_share_directory('lidarslam')
    defaults = {
        'lidar_config': os.path.join(slam_share, 'param', 'MID360_mapping_config.json'),
        'output_dir': '', 'rviz': 'false', 'with_can': 'false',
        'enable_motion': 'false', 'can_interface': 'can0', 'keyboard_profile': 'slow',
        'publish_lidar_tf': 'true', 'lidar_x': '0', 'lidar_y': '0', 'lidar_z': '0',
        'lidar_roll': '0', 'lidar_pitch': '0', 'lidar_yaw': '0',
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        OpaqueFunction(function=start_mapping),
    ])
