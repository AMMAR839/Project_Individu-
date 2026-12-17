"""Manual/auto selection preview; the autonomous calibrated backend is separate."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_nodes(context):
    def flag(name):
        value = LaunchConfiguration(name).perform(context).lower()
        if value not in ('true', 'false'):
            raise ValueError(name + ' must be true or false')
        return value == 'true'
    with_can, motion, auto = (flag(n) for n in ('with_can', 'enable_motion', 'allow_autonomy'))
    if motion and not with_can:
        raise ValueError('enable_motion requires with_can:=true')
    path = LaunchConfiguration('config_file').perform(context)
    params = yaml.safe_load(Path(path).read_text())
    joystick = dict(params['joystick_manual']['ros__parameters'])
    joystick.update(auto_button=int(LaunchConfiguration('auto_button').perform(context)),
                    manual_button=int(LaunchConfiguration('manual_button').perform(context)),
                    allow_autonomy=auto,
                    cmd_vel_topic='/cmd_vel_selected' if with_can else '/joystick_modes_preview/cmd_vel',
                    enable_topic='/control/selected_enabled' if with_can else '/joystick_modes_preview/enabled')
    joystick['cancel_navigation'] = with_can
    if not with_can:
        # Preview requests must never start or cancel a real navigation task.
        joystick.update(mode_topic='/joystick_modes_preview/mode',
                        reason_topic='/joystick_modes_preview/mode_reason',
                        request_topic='/joystick_modes_preview/autonomy_requested',
                        auto_demand_topic='/joystick_modes_preview/normalized_demand',
                        auto_ready_topic='/joystick_modes_preview/ready')
    bridge = dict(params['canbus_cmd_vel']['ros__parameters'])
    bridge.update(cmd_vel_topic='/cmd_vel_selected', require_joystick_enable=True,
                  joystick_enable_topic='/control/selected_enabled', enable_motion=motion,
                  can_interface=LaunchConfiguration('can_interface').perform(context))
    if not (joystick['full_scale'] == bridge['input_full_scale'] == bridge['turn_full_scale']):
        raise ValueError('Selector and CAN bridge must use the same normalized demand scale')
    if with_can:
        from canbus_cmd_vel.can_setup import prepare_can
        prepare_can(bridge['can_interface'])
    workers = [Node(package='joy', executable='joy_node', name='joy_node', output='screen',
                    parameters=[params['joy_node']['ros__parameters'], {
                        'device_id': int(LaunchConfiguration('device_id').perform(context))}]),
               Node(package='canbus_cmd_vel', executable='joystick_modes',
                    name='joystick_modes', output='screen', parameters=[joystick])]
    if with_can:
        workers.append(Node(package='canbus_cmd_vel', executable='canbus_cmd_vel',
                            name='canbus_cmd_vel', output='screen', parameters=[bridge]))
    handlers = [RegisterEventHandler(OnProcessExit(target_action=w, on_exit=[
        EmitEvent(event=Shutdown(reason='Control selector pipeline exited'))])) for w in workers]
    return handlers + workers


def generate_launch_description():
    path = str(Path(get_package_share_directory('canbus_cmd_vel')) / 'config/joystick_shanwan.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('with_can', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('allow_autonomy', default_value='false'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('device_id', default_value='0'),
        DeclareLaunchArgument('auto_button', default_value='3'),
        DeclareLaunchArgument('manual_button', default_value='2'),
        DeclareLaunchArgument('config_file', default_value=path),
        OpaqueFunction(function=start_nodes),
    ])
