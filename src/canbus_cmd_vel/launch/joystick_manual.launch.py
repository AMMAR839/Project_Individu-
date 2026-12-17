"""Start joystick preview by default; CAN/movement each require an explicit flag."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


RESPONSIVE_START = {
    'startup_slew_codes_per_second': 3072.0,
    'forward_start': 0x0B00,  # 55 kg smooth-floor motion observed at B.
    'reverse_start': 0x0500,  # 55 kg smooth-floor motion observed at B.
    'left_start': 0x0B80,     # First clear left rotation in the extended 55 kg test.
}


def start_nodes(context):
    with_can = LaunchConfiguration('with_can').perform(context).lower() == 'true'
    enable_motion = LaunchConfiguration('enable_motion').perform(context).lower() == 'true'
    if enable_motion and not with_can:
        raise RuntimeError('enable_motion requires with_can:=true')
    if with_can:
        from canbus_cmd_vel.can_setup import prepare_can
        prepare_can(LaunchConfiguration('can_interface').perform(context))
    config = LaunchConfiguration('config_file').perform(context)
    cmd = '/cmd_vel_joystick' if with_can else '/joystick_preview/cmd_vel'
    enable = '/joystick_manual/enabled' if with_can else '/joystick_preview/enabled'
    joy = Node(package='joy', executable='joy_node', name='joy_node', output='screen',
               parameters=[config, {'device_id': int(LaunchConfiguration('device_id').perform(context))}])
    adapter = Node(package='canbus_cmd_vel', executable='joystick_manual',
                   name='joystick_manual', output='screen', parameters=[config, {
                       'cmd_vel_topic': cmd, 'enable_topic': enable}])
    workers = [joy, adapter]
    if with_can:
        start_profile = (RESPONSIVE_START if
                         LaunchConfiguration('responsive_start').perform(context).lower() == 'true'
                         else {})
        workers.append(Node(package='canbus_cmd_vel', executable='canbus_cmd_vel',
                            name='canbus_cmd_vel', output='screen', parameters=[config, {
                                'can_interface': LaunchConfiguration('can_interface'),
                                'enable_motion': enable_motion, **start_profile}]))
    # If any part exits, tear down the whole pipeline rather than leave stale input.
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=worker, on_exit=[EmitEvent(event=Shutdown(reason='Joystick pipeline exited'))]))
        for worker in workers]
    return handlers + workers


def generate_launch_description():
    config = str(Path(get_package_share_directory('canbus_cmd_vel')) /
                 'config' / 'joystick_shanwan.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('with_can', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('device_id', default_value='0'),
        DeclareLaunchArgument('config_file', default_value=config),
        DeclareLaunchArgument('responsive_start', default_value='false', choices=['false', 'true'],
                              description='Use the responsive start profile for manual stick driving'),
        OpaqueFunction(function=start_nodes),
    ])
