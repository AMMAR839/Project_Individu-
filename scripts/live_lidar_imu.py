"""Supervise sensor-only GLIM mapping, recording, and verified final saving."""

import argparse
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from export_glim_dump import export_dump
from mapping_processes import find_mapping_processes
from mapping_recording import process_identity, write_status
from replay_mid360_glim import prepare

ROOT = Path(__file__).resolve().parent.parent
POINTER = Path('/tmp', 'ev_ws_glim_live_' + str(os.getuid()) + '.json')


def load_lidar_mount(path):
    mount = json.loads(path.read_text())
    if (not isinstance(mount, dict) or
            (mount.get('reference_frame'), mount.get('sensor_frame')) != ('base_footprint', 'livox_frame')):
        raise ValueError('Unexpected LiDAR mounting frames')
    position = mount['translation_m']
    xyz = [position[axis] for axis in ('x', 'y', 'z')]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in xyz) or xyz[2] <= 0:
        raise ValueError('LiDAR mounting position must be finite with positive height')
    return mount, xyz[2]


def estimate_start_floor(poses, lidar_height_m):
    """Estimate ground height only where the LiDAR was stationary at start."""
    import numpy as np
    first = poses[poses[:, 0] <= poses[0, 0] + 2.]
    if (len(first) < 10 or np.any(np.diff(first[:, 0]) <= 0) or
            np.max(np.linalg.norm(first[:, 1:3] - first[0, 1:3], axis=1)) > .10 or
            np.ptp(first[:, 3]) > .05):
        return None
    return float(np.median(first[:, 3]) - lidar_height_m)


def active_session():
    """Do not trust a stale pointer or a recycled PID when requesting a save."""
    try:
        item = json.loads(POINTER.read_text())
        if process_identity(item['pid']) != item['process_start']:
            return None
        args = Path('/proc', str(item['pid']), 'cmdline').read_bytes().split(b'\0')
        if not any(Path(a.decode()).resolve() == Path(__file__).resolve()
                   for a in args[1:] if a):
            return None
        return item
    except (OSError, ValueError, KeyError):
        return None


def request_save(timeout=240):
    """Finish the sole live LIO session; native GLIM dumps are written on shutdown."""
    item = active_session()
    if item is None:
        raise RuntimeError('No active LiDAR-IMU session was found.')
    print('Finishing recording and GLIM; waiting for map verification...', flush=True)
    os.kill(item['pid'], signal.SIGUSR1)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = json.loads(Path(item['status_path']).read_text())
        if status['state'] == 'saved':
            print('MAP SAVED AND VERIFIED: ' + status['folder'], flush=True)
            if status.get('gps_requested'):
                gps = status.get('gps_quality', {})
                print('GPS '+('ANNOTATIONS SAVED' if gps.get('passed') else 'INCOMPLETE')+
                      '; check '+str(Path(status['folder'])/'gps/gps_quality.json'), flush=True)
            return 0
        if status['state'] == 'failed':
            raise RuntimeError('Session failed: ' + '; '.join(status.get('errors', [])))
        if process_identity(item['pid']) != item['process_start']:
            raise RuntimeError('Supervisor exited before verifying the map: ' + item['status_path'])
        time.sleep(.3)
    raise RuntimeError('Save is still running; inspect: ' + item['status_path'])


def stop_process(process, timeout=30):
    """Send one interrupt and let the process finish its own file writes."""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        return process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        raise RuntimeError('Process did not stop cleanly: ' + str(process.args[0]))


def run(args):
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    with Path('/tmp', 'ev_ws_mapping_' + str(os.getuid()) + '.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Mapping already running; finish that session first.')
        existing = find_mapping_processes()
        if existing:
            raise RuntimeError('Existing mapping processes: ' + json.dumps(existing))
        return run_locked(args, lock, get_package_prefix, get_package_share_directory)


def run_locked(args, lock, prefix, share):
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder = (args.output or ROOT / 'maps' / ('lidar_imu_' + stamp)).expanduser().resolve()
    bag_root = (args.bag_dir or ROOT / 'bags').expanduser().resolve()
    if args.bag_dir is not None and not bag_root.is_dir():
        raise ValueError(f'Folder penyimpanan rosbag tidak ditemukan: {bag_root}')
    bag = None if args.tanpa_rosbag else bag_root / ('lidar_imu_' + stamp)
    gps_enabled = args.gps or args.gps_external
    config = prepare(folder, Path(share('glim')) / 'config', live=True)
    environment = os.environ.copy()
    environment['LD_LIBRARY_PATH'] = '/usr/local/lib:' + environment.get('LD_LIBRARY_PATH', '')
    environment['OMP_NUM_THREADS'] = '2'
    # RViz gets the same domain as every other child; only its display differs.
    if args.rviz:
        environment.setdefault('DISPLAY', ':0')
        auth = Path('/run/user', str(os.getuid()), 'gdm/Xauthority')
        if auth.is_file():
            environment.setdefault('XAUTHORITY', str(auth))
    report = {'folder': str(folder), 'bag': str(bag) if bag else None,
              'backend': 'glim_lidar_imu_cpu',
              'pid': os.getpid(), 'process_start': process_identity(os.getpid()),
              'state': 'starting', 'started_at': datetime.now(timezone.utc).isoformat(),
              'ros_domain_id': environment.get('ROS_DOMAIN_ID', '0'),
              'ros_localhost_only': environment.get('ROS_LOCALHOST_ONLY', '1'),
              'source': str(args.replay_bag) if args.replay_bag else 'MID360 sensor',
              'can_started': False, 'motion_published': False,
              'geometry_validated': False, 'children': {}, 'errors': [], 'warnings': [],
              'gps_requested': gps_enabled, 'gnss_fused_into_slam': False,
              'map_georeferenced': False}
    lidar_height = None
    if not args.replay_bag:
        try:
            mount, lidar_height = load_lidar_mount(ROOT / 'config/chair_lidar_mount.json')
            report['lidar_mount'] = mount
        except (OSError, KeyError, TypeError, ValueError) as error:
            report['warnings'].append('LiDAR mounting measurement unavailable: ' + str(error))
    status_path = folder / 'session_status.json'
    write_status(status_path, report)
    stopping = False
    processes, logs = {}, []

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, stop)
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGUSR1)}
    write_status(POINTER, {'pid': report['pid'], 'process_start': report['process_start'],
                           'status_path': str(status_path)})

    def start(name, command):
        handle = (folder / (name + '.log')).open('w')
        logs.append(handle)
        process = subprocess.Popen(command, cwd=folder, env=environment,
                                   stdin=subprocess.DEVNULL, stdout=handle,
                                   stderr=subprocess.STDOUT, start_new_session=True,
                                   pass_fds=(lock.fileno(),))
        processes[name] = process
        report['children'][name] = {'pid': process.pid, 'command': command}
        write_status(status_path, report)
        return process

    print('SESSION: ' + str(folder), flush=True)
    ready_message = 'ODOMETRY READY' if bag is None else 'MAPPING READY'
    print(f'Sensor mapping only. Keep stationary until {ready_message}, then 5-10 more seconds.',
          flush=True)
    started = time.monotonic()
    ready = False
    next_gps_notice = 0.
    try:
        if gps_enabled:
            start('gps_annotations', [sys.executable, str(ROOT/'scripts/mapping_gps.py'),
                                      '--output', str(folder/'gps')])
            if not args.gps_external:
                try:
                    gps_driver = Path(prefix('gps_m100_reader'))/'lib/gps_m100_reader/gps_reader'
                    start('gps_driver', [str(gps_driver), '--ros-args',
                        '-p', 'port:='+args.gps_port, '-p', 'baud:='+str(args.gps_baud),
                        '-p', 'trust_legacy_fix:='+str(args.gps_trust_legacy_fix).lower()])
                except (OSError, LookupError) as error:
                    report['warnings'].append('GPS driver unavailable: '+str(error))
                    print(report['warnings'][-1]+'; LIO mapping continues.', flush=True)
            print('GPS annotations enabled; GPS does not change LIO geometry or map north.', flush=True)
        # Publish the inverse of T_lidar_imu as IMU -> LiDAR; avoid the plugin's
        # different translation convention. Mounting pitch is estimated via gravity.
        start('sensor_tf', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                            '--x', '-0.011', '--y', '-0.02329', '--z', '0.04412',
                            '--frame-id', 'mid360_imu', '--child-frame-id', 'livox_frame'])
        glim = Path(prefix('glim_ros')) / 'lib/glim_ros/glim_rosnode'
        start('glim', [str(glim), '--ros-args', '-p', 'config_path:=' + str(config),
                       '-p', 'dump_path:=' + str(folder / 'dump'),
                       '-p', 'use_sim_time:=' + ('true' if args.replay_bag else 'false')])
        if args.replay_bag:
            start('source', ['ros2', 'bag', 'play', str(args.replay_bag), '--clock',
                             '--rate', '1.0', '--topics', '/livox/lidar', '/livox/imu'])
        else:
            driver = Path(prefix('livox_ros_driver2')) / 'lib/livox_ros_driver2/livox_ros_driver2_node'
            driver_config = Path(share('lidarslam')) / 'param/MID360_mapping_config.json'
            start('source', [str(driver), '--ros-args', '-p', 'xfer_format:=0',
                             '-p', 'multi_topic:=0', '-p', 'data_src:=0',
                             '-p', 'publish_freq:=10.0', '-p', 'output_data_type:=0',
                             '-p', 'frame_id:=livox_frame',
                             '-p', 'user_config_path:=' + str(driver_config),
                             '-p', 'cmdline_input_bd_code:=livox0000000001'])
        if bag is not None:
            start('recorder', ['bash', str(ROOT / 'record_bag.sh'), '--mapping-lio',
                               '--output', str(bag), *(['--gps'] if gps_enabled else [])])
        if args.rviz:
            start('rviz', ['rviz2', '-d', str(ROOT / 'config/mapping_lidar_imu.rviz')])
        required_processes = ('source', 'glim') if bag is None else ('source', 'glim', 'recorder')
        bag_status_path = Path(str(bag) + '.recording.json') if bag is not None else None
        while not stopping:
            for name in required_processes:
                if processes[name].poll() is not None:
                    raise RuntimeError(name + ' exited; see ' + str(folder / (name + '.log')))
            if gps_enabled and time.monotonic() >= next_gps_notice:
                next_gps_notice = time.monotonic()+10.
                for name in ('gps_driver', 'gps_annotations'):
                    if name in processes and processes[name].poll() is not None:
                        warning = name+' exited; see '+str(folder/(name+'.log'))
                        if warning not in report['warnings']:
                            report['warnings'].append(warning)
                            print('GPS WARNING: '+warning+'; LIO mapping continues.', flush=True)
                gps_status_file = folder/'gps/gps_status.json'
                gps_status = json.loads(gps_status_file.read_text()) if gps_status_file.is_file() else {}
                age = (time.monotonic_ns()-gps_status.get('last_valid_monotonic_ns', 0))*1e-9
                fresh_gps = gps_status.get('fresh_valid_fix', False) and age <= 2.
                report['gps_live'] = {'fresh_valid_fix': fresh_gps,
                                     'valid_fixes': gps_status.get('valid_fixes', 0)}
                print('GPS '+('FIX RECEIVED' if fresh_gps else 'WAITING/NO FIX')+
                      '; valid samples='+str(report['gps_live']['valid_fixes']), flush=True)
                write_status(status_path, report)
            recorder_ready = bag_status_path is None
            if bag_status_path is not None and bag_status_path.is_file():
                bag_status = json.loads(bag_status_path.read_text())
                if bag_status['state'] in ('failed', 'stalled'):
                    raise RuntimeError('Recorder state is ' + bag_status['state'])
                recorder_ready = bag_status['state'] == 'recording'
            if not ready and recorder_ready:
                glim_log = (folder / 'glim.log').read_text()
                if 'failed to load' in glim_log.lower():
                    raise RuntimeError('GLIM module failed to load; inspect glim.log')
                if 'initial IMU state estimation result' in glim_log:
                    ready = True
                    report['state'] = 'mapping'
                    write_status(status_path, report)
                    if bag is None:
                        print('ODOMETRY READY; start the separate trial recorder.', flush=True)
                    else:
                        print('MAPPING READY; sensor, LiDAR-IMU and recording are active.', flush=True)
                    print('Finish with: bash save_mapping.sh  (or Ctrl+C here)', flush=True)
            if not ready and time.monotonic() - started > 60:
                raise RuntimeError('LiDAR/IMU/recording initialization timed out; inspect logs.')
            if args.stop_after and time.monotonic() - started >= args.stop_after:
                stopping = True
            time.sleep(.2)
    except Exception as error:
        report['errors'].append(str(error))
    finally:
        report['state'] = 'saving'
        write_status(status_path, report)
        # Close the bag while the sensor still provides data, then drain GLIM.
        for name in ('recorder', 'gps_driver', 'gps_annotations', 'source', 'glim', 'sensor_tf', 'rviz'):
            if name not in processes:
                continue
            try:
                code = stop_process(processes[name], timeout=180 if name == 'glim' else 30)
                report['children'][name]['exit_code'] = code
                if name == 'glim' and code != 0:
                    report['errors'].append('GLIM exited with code ' + str(code))
            except RuntimeError as error:
                report['warnings' if name.startswith('gps_') else 'errors'].append(str(error))
        for handle in logs:
            handle.close()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    if gps_enabled:
        gps_result = folder/'gps/gps_quality.json'
        report['gps_quality'] = json.loads(gps_result.read_text()) if gps_result.is_file() else {
            'passed': False, 'errors': ['GPS annotation process did not finish; inspect gps_annotations.log']}
        if not report['gps_quality']['passed']:
            report['warnings'].append('GPS annotations incomplete; LiDAR-IMU map is checked separately.')
    try:
        if report['children'].get('glim', {}).get('exit_code') != 0:
            raise RuntimeError('GLIM did not finish cleanly; native files retained for diagnosis.')
        report['map'] = export_dump(folder / 'dump', folder / 'map.pcd')
        import numpy as np
        path = np.loadtxt(folder / 'dump/traj_lidar.txt', ndmin=2)
        if not len(path) or path.shape[1] != 8 or not np.isfinite(path).all():
            raise RuntimeError('Saved trajectory is empty or invalid')
        report['trajectory_poses'] = len(path)
        report['trajectory_z_span_m'] = float(np.ptp(path[:, 3]))
        if lidar_height is not None:
            report['map_start_floor_z_estimate_m'] = estimate_start_floor(path, lidar_height)
            if report['map_start_floor_z_estimate_m'] is None:
                report['warnings'].append('No stable starting pose for a floor-height estimate.')
        if bag is not None:
            with (folder / 'bag_check.log').open('w') as output:
                checked = subprocess.run([sys.executable, str(ROOT / 'scripts/check_mapping_bag.py'),
                                          str(bag), '--require-lio'], env=environment, stdout=output,
                                         stderr=subprocess.STDOUT)
            if checked.returncode:
                raise RuntimeError('Bag quality check failed; see ' + str(folder / 'bag_check.log'))
            report['bag_quality'] = json.loads(Path(str(bag) + '.quality.json').read_text())
        if not ready:
            raise RuntimeError('Stopped before initialization was verified')
    except (OSError, RuntimeError, ValueError) as error:
        report['errors'].append(str(error))
    report['state'] = 'failed' if report['errors'] else 'saved'
    report['ended_at'] = datetime.now(timezone.utc).isoformat()
    write_status(status_path, report)
    if report['state'] == 'saved':
        write_status(folder / 'save_verified.json', report)
        Path('/tmp/ev_ws_manual_mapping_live.path').write_text(str(folder) + '\n')
        print('MAP SAVED AND VERIFIED: ' + str(folder), flush=True)
        if gps_enabled:
            print('GPS '+('ANNOTATIONS SAVED' if report['gps_quality']['passed'] else 'INCOMPLETE')+
                  ': '+str(folder/'gps/gps_quality.json'), flush=True)
        return 0
    print('MAPPING FAILED; files retained: ' + str(folder), flush=True)
    print('\n'.join(report['errors']), flush=True)
    return 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    start = sub.add_parser('start')
    start.add_argument('--output', type=Path)
    start.add_argument('--rviz', action='store_true')
    start.add_argument('--bag-dir', type=Path, help='Existing directory for raw sensor bags')
    start.add_argument('--tanpa-rosbag', action='store_true',
                       help='Start LiDAR–IMU/GLIM without an internal recorder for speed trials')
    start.add_argument('--replay-bag', type=Path, help='Test the live node on a closed bag; no driver')
    start.add_argument('--stop-after', type=float, default=0, help='Automatic test stop; 0 is manual')
    gps_mode = start.add_mutually_exclusive_group()
    gps_mode.add_argument('--gps', action='store_true', help='Start ESP32 GPS and record geographic annotations')
    gps_mode.add_argument('--gps-external', action='store_true', help='Record an existing /gps/fix publisher')
    start.add_argument('--gps-port', help='Explicit verified GPS port; prefer /dev/serial/by-id')
    start.add_argument('--gps-baud', type=int, default=115200)
    start.add_argument('--gps-trust-legacy-fix', action='store_true',
                       help='Explicitly trust old ESP32 firmware fix/freshness handling after verification')
    sub.add_parser('save')
    sub.add_parser('status')
    args = parser.parse_args()
    try:
        if args.action == 'start':
            if args.bag_dir is not None and args.tanpa_rosbag:
                parser.error('--bag-dir requires recording')
            if args.stop_after < 0:
                parser.error('--stop-after must be nonnegative')
            if args.gps_baud <= 0:
                parser.error('GPS baud must be positive')
            if args.gps and not args.gps_port:
                parser.error('--gps requires an explicitly verified --gps-port; no automatic serial probing')
            if args.gps_trust_legacy_fix and not args.gps:
                parser.error('--gps-trust-legacy-fix requires --gps')
            if args.replay_bag and (args.gps or args.gps_external):
                parser.error('Live GPS annotations cannot be mixed with replay time')
            if args.replay_bag:
                args.replay_bag = args.replay_bag.expanduser().resolve()
                from mapping_recording import bag_lock
                with bag_lock(args.replay_bag):
                    return run(args)
            return run(args)
        if args.action == 'save':
            return request_save()
        item = active_session()
        print(json.dumps(json.loads(Path(item['status_path']).read_text()) if item
                         else {'state': 'not_running'}, indent=2))
        return 0
    except (OSError, RuntimeError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
