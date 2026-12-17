#!/usr/bin/env python3
"""Record LiDAR/IMU, odometry, control topics and passive CAN; never drive."""

import argparse
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from zoneinfo import ZoneInfo

from mapping_recording import bag_lock, process_identity, write_status
from trial_logging import (
    AUTONOMY_BAG_CORE, AUTONOMY_CORE, AUTONOMY_STATUS, AUTONOMY_TOPICS,
    DWB_DIAGNOSTIC_TOPICS, GPS_TOPICS, POSE_TOPICS, SENSOR_CORE, TOPICS, TYPES, TrialCSV,
    completeness, count_passive_can, metadata_counts,
    passive_frame,
)

ROOT = Path(__file__).resolve().parents[1]


def can_state(interface):
    try:
        result = subprocess.run(['ip', '-json', '-details', '-statistics', 'link', 'show', interface],
                                check=True, capture_output=True, text=True, timeout=1)
        return json.loads(result.stdout)[0]
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        return {'error': str(error)}


def snapshot_config(folder, autonomous):
    hashes = {}
    sources = ['src/canbus_cmd_vel/config/joystick_shanwan.yaml',
               'src/canbus_cmd_vel/canbus_cmd_vel/manual_control.py',
               'src/canbus_cmd_vel/canbus_cmd_vel/joystick_control.py',
               'src/canbus_cmd_vel/canbus_cmd_vel/s_curve.py']
    if autonomous:
        sources.extend([
            'config/drive_calibration.yaml',
            'src/ev_autonomy/config/navigation.yaml',
            'src/ev_autonomy/config/navigation_loop.xml',
            'src/ev_autonomy/launch/dteti_map.launch.py',
            'src/ev_autonomy/launch/dteti_navigation.launch.py',
            'src/ev_autonomy/ev_autonomy/gps_navigation.py',
            'src/ev_autonomy/ev_autonomy/navigation_pose.py',
            'src/ev_autonomy/ev_autonomy/navigation_cloud.py',
            'src/ev_autonomy/ev_autonomy/navigation_goal.py',
        ])
    for name in sources:
        path = ROOT / name
        if path.is_file():
            target = folder / 'config' / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
            hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    return hashes


def run(args):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rosidl_runtime_py.utilities import get_message

    autonomous = args.trial == 'otonom'
    core_topics = AUTONOMY_CORE if autonomous else SENSOR_CORE
    pose_topics = POSE_TOPICS[args.localization] if autonomous else ()
    required_subscriptions = (*AUTONOMY_BAG_CORE, *pose_topics) if autonomous else core_topics
    prefix = 'uji_otonom_' if autonomous else 'uji_lengkap_'
    folder = (args.output or ROOT / 'bags' / (prefix +
        datetime.now(ZoneInfo('Asia/Jakarta')).strftime('%Y%m%d_%H%M%S_%f'))).resolve()
    folder.parent.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(folder.parent).free < args.min_free_gb * 1024**3:
        raise RuntimeError('Ruang disk rendah sebelum merekam; bag belum dibuat.')
    folder.mkdir(exist_ok=False)
    bag = folder / 'bag'
    status_path = folder / 'status.json'
    topics = (*AUTONOMY_TOPICS, *pose_topics) if autonomous else TOPICS
    launch_context = args.launch_context or {}
    controller = launch_context.get('controller')
    pose_parameters = launch_context.get('pose_parameters', {})
    if autonomous and controller == 'dwb':
        topics = (*topics, *DWB_DIAGNOSTIC_TOPICS)
    if autonomous and pose_parameters.get('glim_odometry'):
        topics = (*topics, '/navigation_glim/odom')
    capture_gps = autonomous or args.gps
    if capture_gps:
        topics = tuple(dict.fromkeys((*topics, *GPS_TOPICS)))
    # No controller or sensor is started by this program.
    report = {'folder': str(folder), 'bag': str(bag), 'trial': args.trial,
              'localization': args.localization if autonomous else None,
              'state': 'starting', 'motion_published': False, 'can_transmitted': False,
              'passive_recorder': True,
              'supervisor_pid': os.getpid(), 'supervisor_start': process_identity(os.getpid()),
              'selected_topics': topics,
              'ros_environment': {key: os.environ.get(key, '(ROS default)') for key in (
                  'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION')},
              'config_sha256': snapshot_config(folder, autonomous), 'errors': [], 'quality_warnings': []}
    if args.launch_files:
        # Preserve the paths selected by the launch, including installed YAMLs when
        # the workspace source differs. Group map.yaml and its image together.
        groups = {}
        manifest = []
        for src in args.launch_files:
            src = src.expanduser().absolute()
            group = groups.setdefault(src.parent, len(groups))
            target = folder / 'launch_inputs' / str(group) / src.name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, target)
            manifest.append(dict(source=str(src), copy=str(target.relative_to(folder)),
                                 sha256=hashlib.sha256(target.read_bytes()).hexdigest()))
        report.update(launch_context=args.launch_context, launch_files=manifest)
    write_status(status_path, report)
    stopping = False
    def stop(signum, frame):
        nonlocal stopping
        stopping = True
        report['received_signal'] = signal.Signals(signum).name
    previous = {sig: signal.signal(sig, stop) for sig in (
        signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('record_sensor_trial')
    csv_data = TrialCSV(folder, gps=capture_gps, autonomous=autonomous)
    process = bus = None
    can_module = None
    can_disabled = args.without_can
    can_counts = {'frames': 0, 'commands': 0, 'replies': 0, 'error_frames': 0,
                  'healthy_replies': 0, 'unhealthy_replies': 0, 'non_neutral_commands': 0,
                  'healthy_non_neutral_replies': 0}
    subscriptions, inventory = {}, {}
    recorder_subscribed = set()
    log_offset = 0
    pending_log = ''
    started = time.monotonic()
    ready = False
    command = ['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(bag),
               '--max-cache-size', '16777216', '--max-bag-size', '1073741824',
               '--qos-profile-overrides-path', str(ROOT / 'config/mapping_record_qos.yaml')]
    if args.storage_preset:
        command.extend(['--storage-preset-profile', args.storage_preset])
    command.extend(topics)
    try:
        with bag_lock(bag) as lock, (folder / 'recorder.log').open('w') as log, \
                (folder / 'can_frames.jsonl').open('w') as can_log, \
                (folder / 'host_health.jsonl').open('w') as health:
            process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True, pass_fds=(lock.fileno(),))
            report.update(recorder_pid=process.pid, recorder_start=process_identity(process.pid),
                          recorder_command=command)
            print('SESSION: ' + str(folder), flush=True)
            if autonomous:
                print('Perekam otonom menunggu LiDAR, pose Nav2, dan readback DAC dari CAN.', flush=True)
            else:
                print('Merekam LiDAR–IMU, odometri dan kendali; CAN hanya didengar.\n'
                      'Jalankan kendali di terminal lain setelah RECORDING READY.', flush=True)
            next_check = 0.
            while not stopping:
                rclpy.spin_once(node, timeout_sec=.01)
                now = time.monotonic()
                if bus is not None:
                    try:
                        for _ in range(100):
                            frame = bus.recv(timeout=0)
                            if frame is None:
                                break
                            row = passive_frame(frame, node.get_clock().now().nanoseconds,
                                                time.monotonic_ns(), time.time_ns())
                            can_log.write(json.dumps(row) + '\n')
                            count_passive_can(can_counts, row)
                    except Exception as error:
                        report['quality_warnings'].append('CAN listener: ' + str(error))
                        bus.shutdown()
                        bus = None
                if process.poll() is not None:
                    raise RuntimeError('rosbag berhenti sebelum diminta; periksa recorder.log')
                if args.duration and now - started >= args.duration:
                    break
                if now < next_check:
                    continue
                next_check = now + 1.
                graph = node.get_topic_names_and_types()
                for topic, kinds in graph:
                    if topic not in topics:
                        continue
                    if len(kinds) != 1:
                        report['quality_warnings'].append('Multiple ROS types: ' + topic)
                        continue
                    kind = kinds[0]
                    pubs = node.get_publishers_info_by_topic(topic)
                    inventory[topic] = {'type': kind, 'publishers': [
                        {'name': p.node_name, 'namespace': p.node_namespace} for p in pubs]}
                    large = kind == 'sensor_msgs/msg/PointCloud2'
                    # In AUTO, keep large clouds in MCAP only. A second PointCloud2
                    # subscription would repeat deserialization in the CSV process.
                    observe = kind in TYPES and (not large or (not autonomous and topic == '/livox/lidar'))
                    if kind == 'geometry_msgs/msg/PointStamped':
                        observe = autonomous and topic == '/lookahead_point'
                    if observe and topic not in subscriptions:
                        durability = (DurabilityPolicy.TRANSIENT_LOCAL if topic in AUTONOMY_STATUS
                                      else DurabilityPolicy.VOLATILE)
                        qos = QoSProfile(depth=4000 if kind == 'sensor_msgs/msg/Imu' else 2 if large else 100,
                                         reliability=ReliabilityPolicy.BEST_EFFORT, durability=durability)
                        try:
                            subscriptions[topic] = node.create_subscription(get_message(kind), topic,
                                lambda msg, t=topic, k=kind: csv_data.receive(t, k, msg,
                                    node.get_clock().now().nanoseconds, time.monotonic_ns()), qos)
                        except Exception as error:
                            report['quality_warnings'].append(topic + ': ' + str(error))
                interface = can_state(args.interface)
                if not can_disabled and bus is None and 'UP' in interface.get('flags', []):
                    try:
                        if can_module is None:
                            import can as can_module
                        bus = can_module.Bus(channel=args.interface, interface='socketcan',
                                             receive_own_messages=False, ignore_rx_error_frames=False)
                    except ImportError as error:
                        report['errors'].append('Passive CAN unavailable: ' + str(error))
                        can_disabled = True
                    except Exception as error:
                        report['quality_warnings'].append('CAN open: ' + str(error))
                usage = shutil.disk_usage(folder)
                health.write(json.dumps({'unix_ns': time.time_ns(), 'monotonic_ns': time.monotonic_ns(),
                    'free_disk_bytes': usage.free, 'load_average': os.getloadavg(),
                    'can_interface': interface}) + '\n')
                write_status(folder / 'topics.json', inventory)
                seen = {t: {'type': inventory.get(t, {}).get('type', ''), 'count': s['count']}
                        for t, s in csv_data.stats.items()}
                core_missing = [t for t in core_topics if seen.get(t, {}).get('count', 0) < 2]
                fresh_core = all(
                    now - csv_data.stats.get(t, {}).get('last_receipt_monotonic_ns', 0) / 1e9 < 1.
                    and -.05 <= csv_data.stats.get(t, {}).get('last_sensor_age_seconds', 999.) <= .5
                    and csv_data.stats.get(t, {}).get('last_stamp_ns', 0) > 0
                    and csv_data.stats.get(t, {}).get('last_values_finite', True)
                    for t in core_topics)
                bag_bytes = sum(p.stat().st_size for p in bag.glob('*.mcap'))
                # MCAP may keep small recordings in cache until finalization.
                # File growth is therefore not a valid startup-readiness test.
                with (folder / 'recorder.log').open() as recorder_log:
                    recorder_log.seek(log_offset)
                    pending_log += recorder_log.read()
                    log_offset = recorder_log.tell()
                lines = pending_log.split('\n')
                pending_log = lines.pop()
                recorder_subscribed.update(topic for topic in topics
                    if any("Subscribed to topic '" + topic + "'" in line for line in lines))
                recorder_missing = [topic for topic in required_subscriptions
                                    if topic not in recorder_subscribed]
                can_ready = (not autonomous or (can_counts['commands'] >= 2
                                               and can_counts['healthy_replies'] >= 2))
                if ready and not fresh_core:
                    report['quality_warnings'].append('Sensor core stale/missing after RECORDING READY')
                report.update(state='recording', heartbeat_unix=time.time(), bytes=bag_bytes,
                              observed_topics=csv_data.stats, can_counts=can_counts,
                              core_missing=core_missing, core_fresh=fresh_core,
                              recorder_missing_core_topics=recorder_missing,
                              recorder_subscribed_topics=sorted(recorder_subscribed))
                if autonomous:
                    report['session_evidence'] = csv_data.session_evidence(can_counts)
                write_status(status_path, report)
                csv_data.flush()
                can_log.flush()
                health.flush()
                if not ready and not core_missing and fresh_core and not recorder_missing and can_ready:
                    ready = True
                    report['ready_was_reached'] = True
                    print('RECORDING READY — LiDAR, pose dan CAN siap direkam.' if autonomous else
                          'RECORDING READY — mulai uji dari terminal kendali; rekaman tidak menggerakkan kursi.',
                          flush=True)
                if not autonomous:
                    print('IMU=%d odom=%d joy=%d CAN=%d/%d; %s' % (
                        seen.get('/livox/imu', {}).get('count', 0),
                        seen.get('/glim_ros/odom', {}).get('count', 0),
                        seen.get('/joy', {}).get('count', 0), can_counts['commands'], can_counts['replies'],
                        'sensor segar' if fresh_core else 'menunggu/periksa sensor'), flush=True)
                if usage.free < args.min_free_gb * 1024**3:
                    raise RuntimeError('Ruang disk rendah; perekaman dihentikan. Hentikan kendali di terminal lain.')
                if not ready and args.wait_seconds is not None and now - started > args.wait_seconds:
                    missing_core = sorted(set(core_missing + recorder_missing))
                    raise RuntimeError('Sensor belum lengkap/segar: ' + ', '.join(missing_core) +
                                       '; periksa topics.json, recorder.log dan driver')
            report['stop_requested'] = True
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                raise RuntimeError('Recorder belum menutup setelah 30 detik; jangan matikan Jetson')
    except Exception as error:
        report['errors'].append(str(error))
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                report['errors'].append('Recorder masih berjalan; bag belum aman dibuka')
        if bus is not None:
            bus.shutdown()
        csv_data.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    counts = {}
    finalized = (bag / 'metadata.yaml').is_file() and process is not None and process.poll() is not None
    if finalized:
        try:
            counts = metadata_counts(bag)
        except Exception as error:
            report['errors'].append('Metadata: ' + str(error))
    else:
        report['errors'].append('MCAP belum difinalisasi; pertahankan semua file')
    exit_code = process.poll() if process else None
    if exit_code not in (0, 130, -signal.SIGINT):
        report['errors'].append('Recorder exit code: ' + str(exit_code))
    if not ready:
        report['errors'].append('Sensor belum mencapai RECORDING READY')
    missing = completeness(counts, args.trial, can_counts, args.localization, controller=controller,
                           sglc_phase_expected=launch_context.get('sglc_route') == 'ke-sglc')
    if autonomous and not csv_data.stats.get('/control/mode', {}).get('auto_samples'):
        missing.append('Mode AUTO tidak terekam')
    for topic, stats in csv_data.stats.items():
        if stats['nonincreasing_stamps'] or stats['invalid_values']:
            report['quality_warnings'].append('Timestamp/nilai tidak valid: ' + topic)
        if inventory.get(topic, {}).get('type') == 'sensor_msgs/msg/Imu' and stats['max_gap_seconds'] > .05:
            report['quality_warnings'].append('Gap IMU >50 ms: ' + topic)
    if can_counts['error_frames']:
        report['quality_warnings'].append('CAN error frames observed')
    if can_counts['unhealthy_replies']:
        report['quality_warnings'].append('CAN feedback includes fault/unsupported firmware')
    report.update(state='completed' if finalized and not report['errors'] else 'failed',
                  finalized=finalized, recorder_exit_code=process.poll() if process else None,
                  passed=finalized and not report['errors'] and not missing,
                  missing_analysis_inputs=missing, recorded_topics=counts,
                  observed_topics=csv_data.stats, can_counts=can_counts,
                  visible_but_unrecorded=[t for t in inventory if counts.get(t, {}).get('count', 0) == 0],
                  duration_seconds=time.monotonic() - started,
                  quality_warnings=sorted(set(report['quality_warnings'])),
                  heartbeat_unix=time.time(),
                  notes=['Passed checks data availability, not absence of jerk or mechanical safety.',
                         'CSV observations and bag subscriptions are independent; recorded counts come from MCAP metadata.',
                         'config/ contains workspace sources. launch_inputs/ contains files selected by the launcher when supplied. Parameter changes are recorded on /parameter_events in AUTO.',
                         'IMU units and gravity are preserved. MID360 upstream acceleration may be in g; verify before computing jerk.',
                         'Odometry speed is estimated sensor translation, not calibrated wheel RPM; GLIM angular twist may be unset.',
                         'Host receipt, sensor and CAN kernel clocks are stored; hardware synchronization is not established.',
                         'CAN readback is DAC-register feedback, not measured voltage, current or wheel motion.',
                         'Stopping this recorder does not stop the independent motor controller.'])
    if autonomous:
        report['session_evidence'] = csv_data.session_evidence(can_counts)
        report['notes'].extend([
            'Top-level motion_published and can_transmitted describe the passive recorder itself.',
            'session_evidence counts nonzero selected velocity (including manual), AUTO demand, and non-neutral CAN independently. Null means no usable input for that check.',
            'Joystick stale samples can repeat. Each observed transition into that reason starts an interval.',
            'Odometry detection uses XY/yaw changes in continuous 0.25–1.0 s windows. It indicates estimated motion only and does not identify which command caused it.',
        ])
    write_status(status_path, report)
    write_status(folder / 'result.json', report)
    print(('RECORDING SAVED: ' if report['passed'] else 'RECORDING INCOMPLETE: ') + str(folder), flush=True)
    for error in report['errors'] + missing:
        print('PERIKSA: ' + error, flush=True)
    return 0 if report['passed'] else 2


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trial', choices=('joystick', 'hex', 'hex-joystick', 'sensors', 'otonom'), default='joystick')
    parser.add_argument('--gps', action='store_true', help='Record GPS topics if published')
    parser.add_argument('--localization', choices=('lidar', 'gps'), default='lidar',
                        help='Pose source for an autonomous recording')
    parser.add_argument('--launch-context', type=json.loads, help=argparse.SUPPRESS)
    parser.add_argument('--launch-files', type=Path, nargs='+', help=argparse.SUPPRESS)
    parser.add_argument('--storage-preset', choices=('zstd_fast',), help='Lossless compression of MCAP chunks')
    parser.add_argument('--interface', default='can0')
    parser.add_argument('--without-can', action='store_true', help='Sensor-only/diagnostic recording; never simulates CAN data')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--duration', type=float, default=0., help='0: until Ctrl+C; recording duration only')
    parser.add_argument('--wait-seconds', type=float, help='Default 45 seconds, or wait for initial pose in otonom mode')
    parser.add_argument('--min-free-gb', type=float, default=2.)
    args = parser.parse_args(argv)
    for name in ('duration', 'wait_seconds', 'min_free_gb'):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value < 0 or name != 'duration' and value == 0):
            parser.error(name + ' must be finite and positive (duration may be zero)')
    if args.wait_seconds is None and args.trial != 'otonom':
        args.wait_seconds = 45.
    try:
        return run(args)
    except (OSError, ValueError, RuntimeError) as error:
        print('RECORDER ERROR: ' + str(error), flush=True)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
