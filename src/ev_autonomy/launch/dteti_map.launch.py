"""Load the DTETI reference map and optional joystick and localization previews."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessIO, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
from ev_autonomy.map_assets import ndt_map_file


def start(context):
    folder = Path(LaunchConfiguration('map_directory').perform(context)).expanduser().resolve()
    for name in ('map.yaml','map.pgm','map.pcd','reference_trajectory.txt','location.yaml'):
        if not (folder/name).is_file():
            raise RuntimeError('DTETI asset missing: '+str(folder/name))
    with_localization = LaunchConfiguration('with_localization').perform(context).lower() == 'true'
    validated_pose = LaunchConfiguration('validated_pose').perform(context).lower() == 'true'
    use_odom = LaunchConfiguration('use_odom').perform(context).lower() == 'true'
    odom_topic = LaunchConfiguration('odom_topic').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    actions = []
    if with_localization:
        profile = yaml.safe_load((folder / 'location.yaml').read_text())
        config = Path(get_package_share_directory('lidar_localization_ros2')) / 'param/localization.yaml'
        ndt_map = ndt_map_file(folder / 'map.pcd') if validated_pose else folder / 'map.pcd'
        remaps = [('cloud', LaunchConfiguration('cloud_topic'))]
        if use_odom:
            remaps.append(('odom', odom_topic))
        prior = {}
        extrinsic = LaunchConfiguration('glim_lidar_to_imu').perform(context)
        if extrinsic:
            if not (validated_pose and use_odom):
                raise ValueError('GLIM memerlukan odometri dan validasi pose LiDAR')
            prior['glim_lidar_to_imu'] = list(map(float, json.loads(extrinsic)))
            remaps.append(('validated_pose', '/navigation/validated_lidar_pose'))
        elif use_odom and odom_topic == '/navigation_glim/odom':
            raise ValueError('Kalibrasi GLIM diperlukan untuk prediksi NDT')
        actions.append(LogInfo(msg=f'Peta NDT: {ndt_map}'))
        # Keep scan matching within the pose freshness budget during Nav2.
        # This matcher runs beside GLIM during AUTO. Bound its work so NDT
        # corrections arrive while their LiDAR timestamps are still fresh.
        nav2_scan_filter = {'voxel_leaf_size': .35, 'scan_max_range': 35.,
                            'max_input_cloud_age_s': .30,
                            'publish_path': False} if validated_pose else {}
        actions.append(LifecycleNode(
            package='lidar_localization_ros2', executable='lidar_localization_node',
            namespace='dteti_localization', name='lidar_localization', output='screen',
            parameters=[str(config), {
                'map_path': str(ndt_map), 'use_pcd_map': True,
                'global_frame_id': profile['saved_map_frame'],
                'base_frame_id': 'dteti_live_lidar',
                'set_initial_pose': False, 'use_odom': use_odom, 'use_imu': False,
                'enable_debug': False, 'require_scan_match': True, 'use_sim_time': use_sim_time,
                **nav2_scan_filter, **prior,
            }], remappings=remaps))
        # This stock lifecycle node does not provide the Nav2 bond protocol.
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='dteti_localization_lifecycle', output='screen',
            parameters=[{'autostart': True, 'bond_timeout': 0.0,
                         'node_names': ['/dteti_localization/lidar_localization'],
                         'use_sim_time': use_sim_time}]))
    actions.extend([
        Node(package='nav2_map_server', executable='map_server', name='dteti_map_server',
             parameters=[{'yaml_filename':str(folder/'map.yaml'), 'frame_id':'map',
                          'topic_name':'map', 'use_sim_time':use_sim_time}], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='dteti_map_lifecycle', parameters=[{'autostart':True,
                 'node_names':['dteti_map_server'], 'use_sim_time':use_sim_time}], output='screen'),
    ])
    map_view = Node(package='ev_autonomy', executable='dteti_map_view', name='dteti_map_view',
             parameters=[{'map_directory':str(folder), 'with_localization':with_localization,
                          'campus_catalog': ParameterValue(
                              LaunchConfiguration('campus_catalog'), value_type=str),
                          'campus_goals': ParameterValue(
                              LaunchConfiguration('campus_goals'), value_type=str),
                          'select_goals': ParameterValue(
                              LaunchConfiguration('select_goals'), value_type=bool),
                          'validated_pose': validated_pose,
                          'with_gps_pose': ParameterValue(
                              LaunchConfiguration('with_gps_pose'), value_type=bool),
                          'gps_alignment': ParameterValue(
                              LaunchConfiguration('gps_alignment'), value_type=str),
                          'use_sim_time':use_sim_time}], output='screen')
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        config = str(Path(get_package_share_directory('ev_autonomy'))/'config/dteti.rviz')
        if LaunchConfiguration('rviz_indoor').perform(context) == 'true':
            config_dir = TemporaryDirectory(prefix='rviz-sglc-')
            settings = yaml.safe_load(Path(config).read_text())
            manager = settings['Visualization Manager']
            manager['Views']['Current'].update({
                'Target Frame': 'base_link', 'X': 0, 'Y': 0, 'Scale': 42})
            manager['Tools'].append({'Class': 'rviz_default_plugins/PublishPoint',
                                     'Topic': '/navigation/sglc_indoor_pick', 'Single click': True})
            manager['Displays'].append({
                'Class': 'rviz_default_plugins/Path', 'Name': 'Tujuan yang dapat dipilih di lorong',
                'Enabled': True, 'Topic': {'Value': '/navigation/sglc_indoor_path',
                                          'Durability Policy': 'Transient Local'},
                'Color': '75; 230; 160', 'Line Style': 'Lines', 'Line Width': .06,
            })
            config = str(Path(config_dir.name) / 'sglc.rviz')
            Path(config).write_text(yaml.safe_dump(settings, sort_keys=False))
            actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
                OpaqueFunction(function=lambda _: config_dir.cleanup())])))
        display = {
            'QT_QPA_PLATFORM': 'xcb',
            'QT_X11_NO_MITSHM': '1',
            'QT_ENABLE_HIGHDPI_SCALING': '0',
        } if os.environ.get('DISPLAY') else {}
        if display and Path('/etc/nv_tegra_release').is_file():
            # NVIDIA GLX returned a valid context on the Jetson but the RViz
            # viewport stayed black. Mesa rendered the same map and grid.
            display.update({
                '__GLX_VENDOR_LIBRARY_NAME': 'mesa',
                'LIBGL_ALWAYS_SOFTWARE': '1',
                'LP_NUM_THREADS': '2',
            })
        rviz_node = Node(package='rviz2', executable='rviz2', arguments=['-d',config],
                         parameters=[{'use_sim_time':use_sim_time}], additional_env=display,
                         output='screen')
        # The 2D map can arrive before its reference TF. Open RViz only after
        # MapView has published the static transforms and the reference path.
        ready_marker = b'DTETI reference map loaded.'
        tail = b''
        opened = False

        def open_rviz(event):
            nonlocal tail, opened
            if opened:
                return None
            chunk = tail + event.text
            if ready_marker in chunk:
                opened = True
                return [rviz_node]
            tail = chunk[-(len(ready_marker) - 1):]
            return None

        actions.append(RegisterEventHandler(OnProcessIO(
            target_action=map_view, on_stdout=open_rviz, on_stderr=open_rviz)))
    actions.append(map_view)
    if LaunchConfiguration('with_joystick').perform(context).lower() == 'true':
        launch = Path(get_package_share_directory('canbus_cmd_vel'))/'launch/joystick_modes.launch.py'
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
            launch_arguments={'with_can':'false','enable_motion':'false',
                              'allow_autonomy':'false'}.items()))
    return actions


def generate_launch_description():
    assets = str(Path(get_package_share_directory('ev_autonomy'))/'maps/dteti')
    return LaunchDescription([
        DeclareLaunchArgument('map_directory', default_value=assets),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_indoor', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('with_joystick', default_value='false'),
        DeclareLaunchArgument('with_localization', default_value='false'),
        DeclareLaunchArgument('use_odom', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('glim_lidar_to_imu', default_value=''),
        DeclareLaunchArgument('with_gps_pose', default_value='false'),
        DeclareLaunchArgument('cloud_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('validated_pose', default_value='false'),
        DeclareLaunchArgument('select_goals', default_value='true'),
        DeclareLaunchArgument('gps_alignment', default_value=''),
        DeclareLaunchArgument('campus_catalog', default_value=''),
        DeclareLaunchArgument('campus_goals', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start),
    ])
