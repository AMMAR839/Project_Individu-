"""Start Jetson Nav2 with RViz goal preview and opt-in measured drive settings."""

from pathlib import Path
import math
import json
import os
import sys
from hashlib import sha256

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from ev_autonomy.collision_config import collision_monitor_files, collision_monitor_parameters
from ev_autonomy.map_assets import is_lingkar_teknik_manual_v2
from ev_autonomy.navigation_goal import checked_drive_curves
from ev_autonomy.reverse_recovery import RECOVERY_VELOCITY, monitor_parameters
from ev_autonomy.recorded_route import (
    SGLC_ASCENT_ROUTES, SGLC_CORRECTED_ROUTES, sglc_route_file,
    dwb_motion_limits, load_route_parameters, loop_parameters, sglc_controller_overlays,
    sglc_corridor_parameters, sglc_drive_parameters,
)


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('ev_autonomy'))
    destination = Path(arg('map_directory')).expanduser().resolve()
    profile = yaml.safe_load((destination / 'location.yaml').read_text())
    navigation = str(share / 'config/navigation.yaml')
    controller_mode = arg('controller')
    controller_params = [navigation]
    controller_file = share / 'config' / f'{controller_mode}.yaml'
    if controller_mode == 'mppi':
        nav = yaml.safe_load(Path(navigation).read_text())
        server = nav['controller_server']['ros__parameters']
        follow = server['FollowPath']
        inflation = nav['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
        controller_params.extend([str(controller_file), {
            'FollowPath.model_dt': 1.0 / server['controller_frequency'],
            'FollowPath.vx_max': float(follow['desired_linear_vel']),
            'FollowPath.wz_max': float(follow['rotate_to_heading_angular_vel']),
            'FollowPath.transform_tolerance': float(follow['transform_tolerance']),
            'FollowPath.ObstaclesCritic.cost_scaling_factor': float(inflation['cost_scaling_factor']),
            'FollowPath.ObstaclesCritic.inflation_radius': float(inflation['inflation_radius']),
        }])
    drive_config = arg('drive_calibration')
    auto_reverse = arg('auto_reverse') == 'true'
    if auto_reverse and not drive_config:
        raise ValueError('AUTO reverse memerlukan --gerak dan kalibrasi reverse')
    if auto_reverse and controller_mode != 'dwb':
        raise ValueError('AUTO reverse fisik memakai controller DWB agar batas maju dan mundur terpisah')
    narrow_passages = arg('narrow_passages') == 'true'
    narrow_preview = arg('narrow_preview') == 'true'
    if narrow_preview and (drive_config or narrow_passages or arg('approach_preview') == 'true'
                           or arg('reverse_preview') == 'true' or arg('sglc_preview') == 'true'
                           or arg('sglc_test_route') or arg('recorded_route_file')
                           or arg('lingkar_teknik_loop') == 'true'
                           or arg('with_map') != 'true' or controller_mode not in ('rpp', 'dwb')):
        raise ValueError('Pratinjau celah memerlukan peta, RPP atau DWB, dan sesi tanpa CAN')
    approach_preview = arg('approach_preview') == 'true'
    if approach_preview and drive_config:
        raise ValueError('Pratinjau APPROACH tidak mengaktifkan CAN')
    planner_params = [navigation]
    sglc_preview = arg('sglc_preview') == 'true'
    sglc_auto_lorong = arg('sglc_auto_lorong') == 'true'
    sglc_confirm_indoor = arg('sglc_confirm_indoor') == 'true'
    sglc_test_route = arg('sglc_test_route')
    sglc_goal = arg('sglc_goal') == 'true'
    if sglc_auto_lorong and not sglc_goal:
        raise ValueError('AUTO penuh SGLC memerlukan sglc_goal')
    if sglc_confirm_indoor and (not sglc_auto_lorong or arg('rviz') != 'true'):
        raise ValueError('Pemilihan tujuan dalam memerlukan AUTO lorong dan RViz')
    sglc_drive = bool(sglc_test_route and drive_config)
    sglc_route = 'ke-sglc' if sglc_goal else sglc_test_route
    recorded_route = arg('recorded_route_file')
    loop = arg('lingkar_teknik_loop').lower() == 'true'
    # The current default map is the corrected 9 December grid. Keep this
    # detection based on the map contents so every launcher mode uses its
    # matching coordinates, including free RViz goals and AUTO reverse.
    sglc_corrected = (sglc_route in SGLC_CORRECTED_ROUTES or
                      is_lingkar_teknik_manual_v2(destination, profile, sglc_corrected=True))
    sglc_config = share / 'config/sglc_preview.yaml'
    sglc_routes = sglc_route_file(share / 'config', sglc_route)
    if narrow_passages and (controller_mode not in ('rpp', 'dwb') or sglc_preview or sglc_test_route
                            or arg('with_map') != 'true' or arg('reverse_preview') == 'true'
                            or approach_preview):
        raise ValueError('Profil celah memakai peta dan RPP atau DWB untuk rute tujuan atau waypoint biasa')
    speed_profile = ('dalam' if narrow_passages or narrow_preview
                     else sglc_route if sglc_drive or sglc_goal else '')
    controller_overlays = sglc_controller_overlays(sglc_config.parent, speed_profile) if speed_profile else ()
    free_goals = not (speed_profile or loop or recorded_route)
    unified = sglc_goal and auto_reverse
    reverse_recovery = bool(drive_config and auto_reverse and (free_goals or unified))
    collision_files = collision_monitor_files(
        sglc_config.parent, approach=bool(drive_config) or narrow_passages or narrow_preview,
        sglc=bool(controller_overlays), preview=approach_preview,
        reverse=auto_reverse and not unified, free_goals=free_goals, narrow_preview=narrow_preview,
    )
    collision_params = collision_monitor_parameters(collision_files)
    # In a mapped narrow passage the side walls are already in the static
    # grid.  Do not mark them a second time from the live cloud, otherwise
    # local inflation closes the corridor before DWB can follow it.  The
    # Collision Monitor remains active for a new object in the centre.
    if narrow_passages:
        narrow_config = share / 'config/narrow_passage.yaml'
        controller_params.append(str(narrow_config))
        collision_files.append(narrow_config)
        collision_params = collision_monitor_parameters(collision_files)
    open_reverse_config = sglc_config.parent / 'auto_reverse_open.yaml'
    if open_reverse_config in collision_files:
        planner_params.append(str(open_reverse_config))
    ramp_inflation_config = sglc_config.parent / 'sglc_naik_inflation.yaml'
    campus_config = sglc_config.parent / 'unified_navigation.yaml'
    narrow_inflation_config = sglc_config.parent / 'narrow_passage_inflation.yaml'
    if narrow_preview:
        planner_params.append(str(narrow_inflation_config))
        controller_params.append(str(narrow_inflation_config))
    elif unified:
        # Shared campus costmaps must guide turns before the footprint reaches
        # a wall. The standalone ramp test has a separate inflation profile.
        planner_params.append(str(campus_config))
    elif sglc_drive and sglc_test_route == 'naik':
        planner_params.append(str(ramp_inflation_config))
        controller_params.append(str(ramp_inflation_config))
    if sglc_test_route and not (sglc_preview or sglc_drive):
        raise ValueError('Pilih mode SGLC dengan pratinjau atau kalibrasi gerak')
    if arg('reverse_preview') == 'true' or sglc_preview:
        if drive_config:
            raise ValueError('Pratinjau mundur tidak mengaktifkan CAN')
        if controller_mode == 'dwb':
            raise ValueError('Pratinjau mundur memakai RPP atau MPPI')
        planner_params.append({'GridBased.motion_model_for_search': 'REEDS_SHEPP'})
        if controller_mode == 'mppi':
            controller_params.append({'FollowPath.vx_min': -0.15,
                                      'FollowPath.PreferForwardCritic.enabled': False,
                                      'FollowPath.PathAngleCritic.forward_preference': False,
                                      'FollowPath.VelocityDeadbandCritic.enabled': False})
        else:
            controller_params.append({'FollowPath.allow_reversing': True,
                                      'FollowPath.use_rotate_to_heading': False})
            if not sglc_preview:
                controller_params.append({'FollowPath.desired_linear_vel': 0.15,
                                          'FollowPath.min_approach_linear_velocity': 0.08,
                                          'FollowPath.regulated_linear_scaling_min_speed': 0.10})
    if auto_reverse and not unified:
        planner_params.append({'GridBased.motion_model_for_search': 'REEDS_SHEPP'})
    if unified:
        planner = yaml.safe_load(Path(navigation).read_text())['planner_server']['ros__parameters']
        planner_params.append({
            'planner_plugins': ['GridBased', 'SglcApproach'],
            **{f'SglcApproach.{name}': value for name, value in planner['GridBased'].items()},
            'GridBased.motion_model_for_search': 'REEDS_SHEPP',
        })
    localization = arg('localization') or 'lidar'
    if localization not in ('gps', 'lidar'):
        raise ValueError('localization must be gps or lidar')
    gps_primary = localization == 'gps'
    glim_profile = arg('glim_odom_profile')
    if glim_profile and gps_primary:
        raise ValueError('Profil GLIM dengan koreksi NDT memerlukan lokalisasi LiDAR')
    if glim_profile:
        folder = Path(glim_profile)
        sensor = json.loads((folder / 'config_sensors.json').read_text())['sensors']
        lidar_to_imu = list(map(float, sensor['T_lidar_imu']))
        if len(lidar_to_imu) != 7 or not all(map(math.isfinite, lidar_to_imu)):
            raise ValueError('Kalibrasi GLIM T_lidar_imu tidak valid')
    if drive_config and not gps_primary and not glim_profile:
        raise ValueError('AUTO LiDAR memerlukan profil odometri GLIM')
    if gps_primary and not arg('gps_alignment'):
        raise ValueError('GPS localization requires an alignment for the selected map')
    recorder = arg('autonomy_recorder')
    floor_reference = arg('recorded_floor_map')
    loop_reverse = arg('lingkar_teknik_reverse').lower() == 'true'
    if loop:
        sglc_corrected = is_lingkar_teknik_manual_v2(destination, profile, sglc_corrected=True)
    if sglc_goal and (not drive_config or controller_mode != 'dwb' or gps_primary
                      or loop or recorded_route or sglc_test_route or sglc_preview
                      or narrow_passages or arg('reverse_preview') == 'true'):
        raise ValueError('Mode tujuan SGLC memerlukan sesi 2D Goal Pose dengan DWB dan LiDAR–GLIM')
    if sglc_drive and (loop or recorded_route or gps_primary or controller_mode == 'mppi'):
        raise ValueError('AUTO SGLC memakai rute sendiri, odometri GLIM dan RPP atau DWB')
    if sglc_drive and sglc_test_route in SGLC_ASCENT_ROUTES and controller_mode != 'dwb':
        raise ValueError('AUTO naik SGLC memakai profil DWB')
    if loop and (recorded_route or arg('with_map').lower() != 'true'):
        raise ValueError('Putaran Teknik memerlukan sesi peta Manual V2 sendiri')
    if recorder and (not drive_config or not Path(recorder).is_file()):
        raise ValueError('Perekam otonom memerlukan skrip perekam dan sesi dengan kendali gerak')
    if floor_reference and not recorded_route:
        raise ValueError('A floor verification map requires an audited short route')
    if sglc_preview:
        if loop or recorded_route or arg('with_map') != 'true':
            raise ValueError('Pratinjau SGLC menggunakan tujuan RViz pada peta Manual V2')
        if not is_lingkar_teknik_manual_v2(destination, profile, sglc_corrected=sglc_corrected):
            raise ValueError('Pratinjau SGLC memerlukan Manual V2 Lingkar Teknik')
        planner_params.append(str(sglc_config))
        if controller_mode == 'mppi':
            preview_follow = yaml.safe_load(sglc_config.read_text())[
                'controller_server']['ros__parameters']['FollowPath']
            controller_params.append({'FollowPath.vx_max': preview_follow['desired_linear_vel']})
        else:
            controller_params.append(str(sglc_config))
    if drive_config and (arg('with_map').lower() != 'true'
                         or not is_lingkar_teknik_manual_v2(destination, profile, sglc_corrected=sglc_corrected)):
        raise ValueError('Physical navigation requires the verified Manual V2 static map')
    mount = profile.get('lidar_mount') or {}
    xyz = mount.get('translation_m', {})
    rpy = yaml.safe_load(arg('preview_mount_rpy_deg'))
    gate = {'drive': bool(drive_config), 'gps_primary': gps_primary,
            'require_lidar_tracking': bool(drive_config and not gps_primary),
            'reverse_recovery': reverse_recovery, 'unified_goals': unified}
    loop_file = destination / 'rute_keliling_nav2/rute_keliling_nav2.json'
    if loop:
        gate.update(loop_parameters(destination, reverse=loop_reverse))
    elif loop_file.is_file() and not drive_config and not recorded_route:
        preview_loop = json.loads(loop_file.read_text())
        if (preview_loop.get('closed_loop') is True and preview_loop.get('map_sha256') ==
                sha256((destination / 'map.pgm').read_bytes()).hexdigest()):
            gate['preview_entries'] = [float(v) for wp in preview_loop['waypoints']
                                       for v in (*wp['xy_m'], math.radians(wp['yaw_deg']))]
    if recorded_route:
        gate.update(load_route_parameters(recorded_route, int(arg('recorded_route_id')),
                                          destination, navigation, floor_reference))
    if sglc_drive or sglc_goal:
        sglc_parameters = sglc_drive_parameters(sglc_routes, sglc_route, destination, navigation)
        if sglc_goal:
            gate.update(sglc_corridor_parameters(share / 'config', destination, navigation,
                                                 sglc_parameters))
            gate.update({'sglc_goal': True, 'sglc_auto_lorong': sglc_auto_lorong,
                         'sglc_confirm_indoor': sglc_confirm_indoor})
        # ROS 2 parameters cannot carry a nested float array.  Preserve the
        # audited candidate paths as JSON so navigation_goal can choose the
        # nearest valid lower landing without inventing a path through the map.
        candidates = sglc_parameters.pop('recorded_route_candidates', None)
        gate.update(sglc_parameters)
        if candidates:
            gate['recorded_route_candidates_json'] = json.dumps(candidates, separators=(',', ':'))
    if controller_overlays:
        controller_params.extend(map(str, controller_overlays))
    if narrow_passages:
        planner_params.append(str(sglc_config))
    if drive_config or controller_mode == 'dwb':
        controller = yaml.safe_load(Path(navigation).read_text())['controller_server']
        follow = dict(controller['ros__parameters']['FollowPath'])
        for overlay in controller_overlays:
            follow.update(yaml.safe_load(overlay.read_text())['controller_server']['ros__parameters']['FollowPath'])
        forward_limit = follow['desired_linear_vel']
        turn_limit = follow['rotate_to_heading_angular_vel']
        if controller_mode == 'dwb':
            dwb = yaml.safe_load(controller_file.read_text())['controller_server']['ros__parameters']['FollowPath']
            # A corrected SGLC ascent has a measured route-specific drive
            # envelope. Apply its DWB limits before computing the final limit;
            # otherwise dwb.yaml's flat-floor 0.410471 m/s cap maps AUTO to
            # roughly B=0x0B80 and the chair cannot reproduce the manual ramp
            # demand. Collision Monitor and footprint critics remain active.
            for overlay in controller_overlays:
                dwb.update(yaml.safe_load(overlay.read_text())[
                    'controller_server']['ros__parameters']['FollowPath'])
            forward_limit, turn_limit = dwb_motion_limits(follow, dwb)
            controller_params.extend([str(controller_file), {
                'FollowPath.max_vel_x': forward_limit,
                'FollowPath.max_speed_xy': forward_limit,
                'FollowPath.max_vel_theta': turn_limit,
            }])
            if auto_reverse and not unified:
                # Apply after dwb.yaml, which otherwise restores min_vel_x=0.
                controller_params.append({'FollowPath.min_vel_x': -0.14})
            if open_reverse_config in collision_files:
                controller_params.append(str(open_reverse_config))
            if unified:
                # Keep the audited ramp controller forward-only and let
                # NavigateToPose use the existing campus tuning.
                normal_dwb = yaml.safe_load(controller_file.read_text())[
                    'controller_server']['ros__parameters']['FollowPath']
                open_dwb = yaml.safe_load(open_reverse_config.read_text())[
                    'controller_server']['ros__parameters']['FollowPath']
                controller_params.append({
                    **{f'SglcRamp.{name}': value for name, value in {**follow, **dwb}.items()},
                    'SglcRamp.max_vel_x': forward_limit,
                    'SglcRamp.max_speed_xy': forward_limit,
                    'SglcRamp.max_vel_theta': turn_limit,
                    **{f'FollowPath.{name}': value for name, value in {**normal_dwb, **open_dwb}.items()},
                })
                controller_params.append(str(campus_config))
            if sglc_goal:
                indoor_follow = dict(follow)
                indoor_config = sglc_config.parent / 'sglc_dalam.yaml'
                indoor_follow.update(yaml.safe_load(indoor_config.read_text())[
                    'controller_server']['ros__parameters']['FollowPath'])
                indoor_speed, indoor_turn = dwb_motion_limits(indoor_follow, dwb)
                controller_params.append({
                    'controller_plugins': ['FollowPath', 'SglcIndoor'] + (['SglcRamp'] if unified else []),
                    **{f'SglcIndoor.{name}': value for name, value in {**indoor_follow, **dwb}.items()},
                    'SglcIndoor.max_vel_x': indoor_speed,
                    'SglcIndoor.max_speed_xy': indoor_speed,
                    'SglcIndoor.max_vel_theta': indoor_turn,
                })
            if recorder and (sglc_drive or sglc_goal):
                # Log the rejecting critics when DWB finds no legal trajectory.
                controller_params.append({'FollowPath.debug_trajectory_details': True})
                if sglc_goal:
                    controller_params.append({'SglcIndoor.debug_trajectory_details': True})
                if unified:
                    controller_params.append({'SglcRamp.debug_trajectory_details': True})
    base = Path(get_package_share_directory('canbus_cmd_vel'))
    bridge_yaml = base / 'config/joystick_shanwan.yaml'
    if drive_config:
        gate['static_map_directory'] = str(destination)
        measured = yaml.safe_load(Path(drive_config).expanduser().read_text())
        xyz = measured['mount_translation_m']
        rpy = measured['mount_rpy_deg']
        if measured['bridge_config_sha256'] != sha256(bridge_yaml.read_bytes()).hexdigest():
            raise ValueError('Drive calibration must match the installed bridge profile')
        curves = checked_drive_curves(measured, allow_reverse=auto_reverse)
        for name, curve in curves.items():
            gate[name + '_calibration'] = list(map(float, curve.ravel()))
        gate['forward_limit_mps'] = float(forward_limit)
        gate['turn_limit_rad_s'] = float(turn_limit)
        gate['allow_auto_reverse'] = auto_reverse
        if auto_reverse:
            gate['reverse_limit_mps'] = min(.14, float(curves['reverse'][-1, 0]))
    if not isinstance(rpy, list) or len(rpy) != 3 or not all(
            type(v) in (float, int) and math.isfinite(v) for v in rpy):
        raise ValueError('Expected three finite roll, pitch and yaw angles in degrees')

    actions = []
    if drive_config:
        # This launch validates CAN before creating its nodes. Run it first so
        # a CAN setup failure cannot leave LiDAR, RViz or Nav2 processes behind.
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(base / 'launch/joystick_modes.launch.py')),
            launch_arguments={'with_can': 'true', 'enable_motion': 'true',
                              'allow_autonomy': 'true'}.items()))
    if arg('with_lidar').lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(base/'launch/imu_mid360.launch.py'))))
    if arg('gps_port') and (gps_primary or unified):
        actions.append(Node(package='gps_m100_reader', executable='gps_reader', output='screen',
                            parameters=[{'port': arg('gps_port'), 'baud': 115200,
                                         'heading_only': not gps_primary}]))
    if arg('with_map').lower() == 'true':
        # The selected map lives under <workspace>/maps/<revision>.
        workspace = destination.parents[1]
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/dteti_map.launch.py')),
            launch_arguments={'map_directory': str(destination),
                              'with_localization': 'false' if gps_primary else 'true',
                              'with_gps_pose': 'true' if gps_primary else 'false',
                              'use_odom': 'true' if (not gps_primary and glim_profile) else 'false',
                              'odom_topic': '/navigation_glim/odom',
                              'glim_lidar_to_imu': json.dumps(lidar_to_imu) if glim_profile else '',
                              'validated_pose': 'true', 'select_goals': 'false',
                              'gps_alignment': arg('gps_alignment'), 'rviz': arg('rviz'),
                              'campus_catalog': (str(workspace / 'web/navigasi/data/campus-destinations.json')
                                                 if unified else ''),
                              'campus_goals': (str(workspace / 'config/tujuan-departemen-teknik.json')
                                               if unified else ''),
                              'rviz_indoor': str(sglc_confirm_indoor).lower()}.items()))
    if sglc_confirm_indoor:
        actions.append(Node(package='ev_autonomy', executable='sglc_goal_dialog', output='screen'))
    pose_params = {'mount_translation': [float(xyz[axis]) for axis in ('x', 'y', 'z')],
                   'mount_rpy_deg': list(map(float, rpy))}
    if gps_primary:
        pose_params.update(map_directory=str(destination), gps_alignment=arg('gps_alignment'),
                           gps_antenna_offset_xy=arg('gps_antenna_offset_xy'))
    else:
        pose_params.update(terrain_directory=str(destination), match_frame=profile['saved_map_frame'],
                           recover_short_pose_gap=bool(drive_config), require_seed=True,
                           recovery_gps_alignment=(arg('gps_alignment')
                                                   if drive_config and arg('gps_port') else ''))
        if unified:
            state = Path(os.environ.get('XDG_STATE_HOME', Path.home() / '.local/state'))
            pose_params['parked_pose_file'] = str(state / 'ev-autonomy' / 'parked-pose.json')
    if glim_profile:
        pose_params.update(glim_odometry=True, lidar_to_imu=lidar_to_imu)
        actions.append(Node(package='glim_ros', executable='glim_rosnode', name='navigation_glim',
                            parameters=[{'config_path': str(folder),
                                         'dump_path': str(folder.parent / 'dump'),
                                         'max_input_cloud_age_s': 0.25}],
                            remappings=[('/tf', '/navigation/glim_raw_tf'),
                                        ('/tf_static', '/navigation/glim_raw_tf_static')],
                            additional_env={
                                'OMP_NUM_THREADS': '8',
                                'LD_LIBRARY_PATH': '/usr/local/lib:' + os.environ.get('LD_LIBRARY_PATH', ''),
                            }, output='screen'))
    actions.append(Node(
        package='ev_autonomy', executable='gps_navigation' if gps_primary else 'navigation_pose',
        parameters=[pose_params], output='screen'))
    nav_config = yaml.safe_load(Path(navigation).read_text())
    obstacle_layers = [nav_config[name][name]['ros__parameters']['obstacle_layer']
                       for name in ('global_costmap', 'local_costmap')]
    marking = obstacle_layers[1]['livox_marking']
    clearing_sources = [layer['livox_clearing'] for layer in obstacle_layers]
    actions.extend([
        Node(package='ev_autonomy', executable='navigation_cloud', output='screen',
             parameters=[{'marking_min_height': marking['min_obstacle_height'],
                          'marking_max_height': marking['max_obstacle_height'],
                          'marking_range': marking['obstacle_max_range'],
                          'filter_sglc_ramp_surface': (
                              ((sglc_drive and sglc_test_route == 'naik') or unified) and
                              gate.get('recorded_grid_sha256') in {
                                  'd9f505ae097f44bbeb671c1750cdaf7b0aea71a7fefd72f1ade82d0ca4ef28c2',
                                  'f47868caac6d4c7f20097cecbefa771fa343c4e5edaa7c5bdd0edb107967ed09',
                              }),
                          'sglc_ramp_map': str(destination),
                          'clearing_height_prefilter': True,
                          'clearing_min_height': min(c['min_obstacle_height'] for c in clearing_sources),
                          'clearing_max_height': max(c['max_obstacle_height'] for c in clearing_sources),
                          'input_range': 6.0}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=planner_params, output='screen'),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             parameters=controller_params, remappings=[('cmd_vel', '/navigation/controller_velocity')],
             output='screen'),
    ])
    navigation_nodes = ['planner_server', 'controller_server', 'collision_monitor']
    if reverse_recovery:
        collision_params, rear_monitor = monitor_parameters(collision_params)
        navigation_nodes.append('reverse_collision_monitor')
        actions.extend([
            Node(package='nav2_collision_monitor', executable='collision_monitor',
                 name='reverse_collision_monitor', parameters=[rear_monitor], output='screen'),
            ExecuteProcess(cmd=[sys.executable, '-m', 'ev_autonomy.reverse_recovery'],
                           name='reverse_recovery_guard', output='screen'),
        ])
    # The unified SGLC mode uses FollowPath for the audited ascent and then
    # NavigateToPose for the optional RViz goal after P3.
    bt_enabled = not recorded_route and (not sglc_drive or sglc_test_route == 'ke-sglc')
    tree_name = 'navigation_auto_reverse.xml' if reverse_recovery else 'navigation.xml'
    outdoor_recovery = bool(drive_config and free_goals and not sglc_goal and not sglc_drive
                            and not sglc_test_route and not gps_primary and not auto_reverse
                            and forward_limit >= .301 and float(curves['forward'][0, 0]) <= .301)
    if outdoor_recovery:
        tree_name = 'navigation_outdoor_recovery.xml'
    goal_tree = share / 'config' / tree_name
    if bt_enabled:
        recovery_config = share / 'config/recovery.yaml'
        actions.append(Node(
            package='nav2_behaviors', executable='behavior_server', name='behavior_server',
            parameters=[str(recovery_config)] + (
                [{'behavior_plugins': ['spin', 'wait', 'drive_on_heading'],
                  'drive_on_heading.plugin': 'nav2_behaviors/DriveOnHeading'}]
                if outdoor_recovery else []),
            remappings=[('cmd_vel', RECOVERY_VELOCITY if reverse_recovery
                         else '/navigation/controller_velocity')], output='screen'))
        actions.append(Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[navigation, {
                 **({'plugin_lib_names': [
                     *nav_config['bt_navigator']['ros__parameters']['plugin_lib_names'],
                     'nav2_drive_on_heading_bt_node']} if outdoor_recovery else {}),
                 'default_nav_to_pose_bt_xml': str(goal_tree),
                 'default_nav_through_poses_bt_xml':
                     str(share / 'config' / ('navigation_loop.xml' if loop else
                                            'navigation_through_disabled.xml'))}],
             remappings=[('goal_pose', '/navigation/internal_goal_pose')], output='screen'))
        navigation_nodes.insert(2, 'behavior_server')
        navigation_nodes.insert(3, 'bt_navigator')
    actions.extend([
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', parameters=[collision_params], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='navigation_lifecycle', output='screen',
             parameters=[{'autostart': True, 'node_names': navigation_nodes}]),
        Node(package='ev_autonomy', executable='navigation_goal', parameters=[gate], output='screen'),
    ])
    if sglc_test_route and not sglc_drive:
        actions.append(Node(
            package='ev_autonomy', executable='sglc_test_path', output='screen',
            parameters=[{'route': sglc_test_route, 'map_directory': str(destination)}]))
    if recorder:
        inputs = [navigation, *collision_files, str(bridge_yaml), drive_config, destination / 'location.yaml',
                  destination / 'map.yaml', destination / 'map.pgm', destination / 'reference_trajectory.txt']
        if glim_profile:
            inputs.extend(folder / name for name in (
                'config.json', 'config_ros.json', 'config_sensors.json', 'config_preprocess.json'))
            odometry = json.loads((folder / 'config.json').read_text())['global']['config_odometry']
            inputs.append(folder / odometry)
        if controller_mode != 'rpp':
            inputs.append(controller_file)
        if loop:
            inputs.extend([loop_file, share / 'config/navigation_loop.xml'])
        if recorded_route:
            inputs.append(recorded_route)
        elif not sglc_drive or sglc_test_route == 'ke-sglc':
            inputs.append(goal_tree)
        if bt_enabled:
            inputs.append(share / 'config/recovery.yaml')
        if sglc_drive or sglc_goal:
            inputs.append(sglc_routes)
        if sglc_goal:
            inputs.extend([indoor_config, share / 'config/sglc_p3_ke_pintu.json'])
        inputs.extend(controller_overlays[1:])
        if narrow_preview:
            inputs.append(narrow_inflation_config)
        elif (sglc_drive and sglc_test_route == 'naik') or unified:
            inputs.append(ramp_inflation_config)
        if floor_reference:
            floor = Path(floor_reference)
            inputs.extend([floor / 'map.yaml', floor / 'map.pgm'])
        if arg('gps_alignment'):
            inputs.append(arg('gps_alignment'))
        context_json = json.dumps(dict(controller=controller_mode, map_directory=str(destination), pose_parameters=pose_params,
                                       sglc_route=sglc_route or None, sglc_goal=sglc_goal,
                                       sglc_auto_lorong=sglc_auto_lorong,
                                       sglc_confirm_indoor=sglc_confirm_indoor,
                                       narrow_passages=narrow_passages,
                                       loop=loop, loop_reverse=loop_reverse,
                                       auto_reverse=auto_reverse,
                                       recorded_route_id=arg('recorded_route_id') if recorded_route else None))
        recorder_args = ['--trial', 'otonom', '--localization', localization, '--launch-context', context_json]
        storage_preset = arg('autonomy_recorder_storage_preset')
        if storage_preset:
            recorder_args.extend(['--storage-preset', storage_preset])
        actions.append(ExecuteProcess(
            cmd=[sys.executable, recorder, *recorder_args, '--launch-files', *map(str, inputs)],
            name='rekam_otonom',
            output='screen', sigterm_timeout='35'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_directory'),
        DeclareLaunchArgument('reverse_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('auto_reverse', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('approach_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('glim_odom_profile', default_value=''),
        DeclareLaunchArgument('sglc_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('narrow_passages', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('narrow_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sglc_goal', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sglc_auto_lorong', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sglc_confirm_indoor', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sglc_test_route', default_value='',
                              choices=['', 'putar', 'tangga', 'dalam', *SGLC_ASCENT_ROUTES]),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi', 'dwb']),
        DeclareLaunchArgument('with_map', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('with_lidar', default_value='false'),
        DeclareLaunchArgument('gps_port', default_value=''),
        DeclareLaunchArgument('preview_mount_rpy_deg', default_value='[0., 12.5, 0.]'),
        DeclareLaunchArgument('gps_alignment', default_value=''),
        DeclareLaunchArgument('localization', default_value=''),
        DeclareLaunchArgument('gps_antenna_offset_xy', default_value='[]'),
        DeclareLaunchArgument('drive_calibration', default_value=''),
        DeclareLaunchArgument('recorded_route_file', default_value=''),
        DeclareLaunchArgument('recorded_route_id', default_value='1'),
        DeclareLaunchArgument('recorded_floor_map', default_value=''),
        DeclareLaunchArgument('lingkar_teknik_loop', default_value='false'),
        DeclareLaunchArgument('lingkar_teknik_reverse', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('autonomy_recorder', default_value=''),
        DeclareLaunchArgument('autonomy_recorder_storage_preset', default_value='', choices=['', 'zstd_fast']),
        OpaqueFunction(function=start),
    ])
