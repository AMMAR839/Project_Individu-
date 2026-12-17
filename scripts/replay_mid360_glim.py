"""Prepare or run an isolated CPU LiDAR-IMU experiment on a closed MID360 bag."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import time

from mapping_recording import bag_lock


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def prepare(folder, template, global_mode='pose_graph', live=False, odometry_only=False,
            use_gpu=False):
    """Keep installed/live configs untouched and generate a separate experiment."""
    folder.mkdir(parents=True, exist_ok=False)
    config = folder / 'config'
    shutil.copytree(template, config)
    write_json(config / 'config.json', {'global': {
        'config_path': '', 'config_ros': 'config_ros.json',
        'config_viewer': 'config_viewer.json', 'config_sensors': 'config_sensors.json',
        'config_preprocess': 'config_preprocess.json',
        'config_odometry': ('config_odometry_gpu.json' if use_gpu
                            else 'config_odometry_cpu.json'),
        'config_sub_mapping': 'config_sub_mapping_cpu.json',
        'config_global_mapping': ('config_global_mapping_pose_graph.json'
                                  if global_mode == 'pose_graph'
                                  else 'config_global_mapping_cpu.json')}})
    # The live odometry profile must prefer the newest scan when processing
    # falls behind. A deep point-cloud queue makes GLIM work through stale
    # scans and increases the timestamp age seen by navigation_pose.
    point_queue_depth = 2 if odometry_only and live else 5 if odometry_only else 100
    imu_queue_depth = 200 if odometry_only else 2000
    write_json(config / 'config_ros.json', {'glim_ros': {
        'enable_local_mapping': not odometry_only, 'enable_global_mapping': not odometry_only,
        'keep_raw_points': False, 'imu_time_offset': 0.0, 'points_time_offset': 0.0,
        'acc_scale': 9.80665, 'imu_frame_id': 'mid360_imu',
        'lidar_frame_id': 'livox_frame', 'base_frame_id': '',
        'odom_frame_id': 'odom', 'map_frame_id': 'map', 'publish_imu2lidar': False,
        'extension_modules': ['librviz_viewer.so'] if live or odometry_only else [],
        'imu_topic': '/livox/imu',
        'points_topic': '/livox/lidar', 'image_topic': '/unused_image',
        'imu_qos': {'profile': 'sensor_data', 'depth': imu_queue_depth},
        'points_qos': {'profile': 'sensor_data', 'depth': point_queue_depth},
        'playback_speed': 2.0}})
    write_json(config / 'config_sensors.json', {'sensors': {
        'imu_acc_noise': .05, 'imu_gyro_noise': .02,
        'imu_int_noise': .001, 'imu_bias_noise': 1e-5,
        'global_shutter_lidar': False,
        # Nominal MID360 T_imu_lidar from FAST_LIO, inverted for GLIM T_lidar_imu.
        # This is internal sensor geometry, not the 12.5-degree mounting-to-chair TF.
        'T_lidar_imu': [.011, .02329, -.04412, 0, 0, 0, 1],
        'intensity_field': 'intensity', 'ring_field': '',
        'autoconf_perpoint_times': False, 'autoconf_prefer_frame_time': True,
        'perpoint_relative_time': False, 'perpoint_time_scale': 1e-9}})
    write_json(config / 'config_preprocess.json', {'preprocess': {
        # Keep live GLIM within its timestamp budget by bounding each scan's
        # preprocessing work. Offline mapping keeps the original heavier
        # profile because it is not driving AUTO in real time.
        'distance_near_thresh': .5, 'distance_far_thresh': (35. if odometry_only else 60.),
        'use_random_grid_downsampling': True,
        'downsample_resolution': (.25 if odometry_only else .2),
        'random_downsample_target': (3000 if odometry_only else 5000),
        'random_downsample_rate': .1,
        'enable_outlier_removal': False, 'enable_cropbox_filter': False,
        'outlier_removal_k': 10, 'outlier_std_mul_factor': 2.,
        'crop_bbox_frame': 'lidar', 'crop_bbox_min': [-1., -1., -1.],
        'crop_bbox_max': [1., 1., 1.],
        'k_correspondences': 10, 'num_threads': (8 if odometry_only else 2)}})
    if odometry_only and use_gpu:
        # The Jetson Orin used by the live stack has eight CPU cores. Keep the
        # GPU matcher and its preprocessing workers fully fed.
        odometry_path = config / 'config_odometry_gpu.json'
        odometry_text = odometry_path.read_text()
        odometry_path.write_text(re.sub(
            r'("num_threads"\s*:\s*)\d+', r'\g<1>8', odometry_text, count=1))
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, nargs='?')
    parser.add_argument('--odometry-profile', type=Path,
                        help='Only generate a GLIM profile with both mapping backends disabled')
    parser.add_argument('--gpu', action='store_true',
                        help='Use the CUDA GLIM odometry plugin when it is installed')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--seconds', type=float, default=0,
                        help='0 processes the complete bag; otherwise limit the experiment')
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--global-mode', choices=('pose_graph', 'imu'), default='pose_graph',
                        help='Both modes keep LiDAR-IMU odometry; selects the global backend')
    parser.add_argument('--gtsam-lib-dir', type=Path,
                        help='Use the matching GTSAM libraries for this process only')
    args = parser.parse_args()
    if args.odometry_profile is not None:
        if args.bag is not None or args.run:
            parser.error('--odometry-profile generates settings without playing a bag')
        from ament_index_python.packages import get_package_share_directory
        template = Path(get_package_share_directory('glim')) / 'config'
        prepare(args.odometry_profile, template, live=True, odometry_only=True, use_gpu=args.gpu)
        return 0
    if args.bag is None:
        parser.error('a bag path or --odometry-profile is required')
    if args.seconds < 0:
        parser.error('--seconds cannot be negative')
    bag = args.bag.expanduser().resolve()
    status = Path(str(bag) + '.recording.json')
    if not (bag / 'metadata.yaml').is_file():
        parser.error('Bag metadata is missing')
    if not status.is_file() or json.loads(status.read_text()).get('state') != 'completed':
        parser.error('A completed recording status is required')
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    template = Path(get_package_share_directory('glim')) / 'config'
    binary = Path(get_package_prefix('glim_ros')) / 'lib/glim_ros/glim_rosbag'
    if not binary.is_file():
        parser.error('Installed GLIM offline executable is missing')
    folder = (args.output or Path.home() / 'ros2_ws/maps' /
              ('glim_mid360_offline_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f')))
    folder = folder.expanduser().resolve()
    config = prepare(folder, template, args.global_mode, use_gpu=args.gpu)
    command = [str(binary), str(bag), '--ros-args',
               '-p', 'config_path:=' + str(config), '-p', 'auto_quit:=true',
               '-p', 'dump_path:=' + str(folder / 'dump')]
    if args.seconds:
        command.extend(['-p', 'playback_duration:=' + str(float(args.seconds))])
    environment = os.environ.copy()
    environment.update(ROS_DOMAIN_ID='193', ROS_LOCALHOST_ONLY='1', OMP_NUM_THREADS='8')
    if args.gtsam_lib_dir:
        library_dir = args.gtsam_lib_dir.expanduser().resolve()
        if not (library_dir / 'libgtsam.so').is_file():
            parser.error('Selected directory has no libgtsam.so')
        environment['LD_LIBRARY_PATH'] = (str(library_dir) + ':'
                                          + environment.get('LD_LIBRARY_PATH', ''))
    report = {'bag': str(bag), 'folder': str(folder), 'command': command,
              'started_at': datetime.now(timezone.utc).isoformat(),
              'ros_domain_id': 193, 'ros_localhost_only': 1,
              'can_started': False, 'sensor_started': False, 'seconds': args.seconds,
              'state': 'prepared', 'geometry_validated': False,
              'gtsam_lib_dir': str(args.gtsam_lib_dir) if args.gtsam_lib_dir else None,
              'global_mode': args.global_mode,
              'limits': ['Nominal internal MID360 extrinsic; not a measured calibration.',
                         'No forced flat-ground constraint; real slopes must remain possible.',
                         'Results must be compared before replacing the live mapping pipeline.'],
              'sources': ['https://github.com/koide3/glim/blob/master/config/config_ros.json',
                          'https://github.com/koide3/glim/blob/master/config/config_sensors.json',
                          'https://github.com/hku-mars/FAST_LIO/blob/main/config/mid360.yaml']}
    write_json(folder / 'run_status.json', report)
    print('EXPERIMENT: ' + str(folder), flush=True)
    if not args.run:
        print('Prepared only; --run is required to execute.', flush=True)
        return 0
    with bag_lock(bag):
        report['state'] = 'running'
        write_json(folder / 'run_status.json', report)
        started = time.monotonic()
        with (folder / 'replay.log').open('w') as logfile:
            result = subprocess.run(command, cwd=folder, env=environment,
                                    stdout=logfile, stderr=subprocess.STDOUT)
        report.update(state='completed' if result.returncode == 0 else 'failed',
                      exit_code=result.returncode, elapsed_seconds=time.monotonic() - started)
        write_json(folder / 'run_status.json', report)
    print(json.dumps(report, indent=2), flush=True)
    return 0 if result.returncode == 0 else 2


if __name__ == '__main__':
    raise SystemExit(main())
