"""Record GNSS annotations beside LIO. Never publish TF, a pose or motion."""
import argparse
from bisect import bisect_left
from collections import Counter
import csv
import json
import math
from pathlib import Path
import signal
import time

from mapping_recording import write_status

GPS_FIELDS = ('receipt_ros_ns', 'receipt_monotonic_ns', 'stamp_ns', 'frame_id',
              'latitude', 'longitude', 'altitude', 'status', 'service',
              'covariance_type', 'covariance_json', 'accepted', 'reason')
ODOM_FIELDS = ('stamp_ns', 'frame_id', 'child_frame_id', 'x', 'y', 'z')
PAIR_FIELDS = (*GPS_FIELDS, 'lio_stamp_ns', 'stamp_delta_seconds',
               'lio_frame_id', 'lio_child_frame_id', 'lio_x', 'lio_y', 'lio_z')


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def fix_reason(msg, receipt_ns, max_age_seconds=2.):
    """Usable for geographic annotation, not proof of localization accuracy."""
    stamp = stamp_ns(msg)
    if not (msg.status.status in (0, 1, 2)):
        return 'no_fix'
    if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude) and
            -90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180):
        return 'invalid_coordinates'
    if not msg.header.frame_id:
        return 'missing_antenna_frame'
    if stamp <= 0 or not (-.2 <= (receipt_ns-stamp)*1e-9 <= max_age_seconds):
        return 'invalid_or_stale_timestamp'
    covariance = list(msg.position_covariance)
    if msg.position_covariance_type not in (0, 1, 2, 3):
        return 'invalid_covariance_type'
    if msg.position_covariance_type and (len(covariance) != 9 or
            not all(math.isfinite(x) for x in covariance) or
            any(covariance[i] < 0 for i in (0, 4, 8))):
        return 'invalid_covariance'
    # NaN altitude is explicitly allowed by NavSatFix. It is never used for Z.
    return ''


def export_pairs(folder, max_delta_seconds=.3):
    """Join by measurement stamp; never bridge large gaps or extrapolate.

    The XYZ pose is the recorded LiDAR/IMU pose, not antenna lever-arm corrected.
    A timestamp match does not calibrate clock/serial latency or map north.
    """
    folder = Path(folder)
    with (folder/'gps.csv').open() as f:
        fixes = list(csv.DictReader(f))
    with (folder/'lio_for_gps.csv').open() as f:
        odom = list(csv.DictReader(f))
    stamps = [int(row['stamp_ns']) for row in odom]
    features, matched, unknown_covariance = [], 0, 0
    good = [row for row in fixes if row['accepted'] == 'True']
    with (folder/'gps_local_pairs.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=PAIR_FIELDS)
        writer.writeheader()
        for row in good:
            stamp = int(row['stamp_ns'])
            index = bisect_left(stamps, stamp)
            indices = [i for i in (index-1, index) if 0 <= i < len(odom)]
            candidate = min(indices, key=lambda i: abs(stamps[i]-stamp)) if indices else None
            pair = dict(row)
            properties = {'stamp_ns': str(stamp), 'frame_id': row['frame_id'],
                          'covariance_type': int(row['covariance_type']),
                          'lio_matched': False}
            if candidate is not None and abs(stamps[candidate]-stamp)*1e-9 <= max_delta_seconds:
                pose = odom[candidate]
                pair.update(lio_stamp_ns=pose['stamp_ns'],
                            stamp_delta_seconds=(stamps[candidate]-stamp)*1e-9,
                            lio_frame_id=pose['frame_id'], lio_child_frame_id=pose['child_frame_id'],
                            lio_x=pose['x'], lio_y=pose['y'], lio_z=pose['z'])
                properties.update(lio_matched=True, lio_frame_id=pose['frame_id'],
                                  lio_xyz=[float(pose[k]) for k in ('x', 'y', 'z')],
                                  stamp_delta_seconds=pair['stamp_delta_seconds'])
                matched += 1
            writer.writerow(pair)
            unknown_covariance += int(row['covariance_type'] == '0')
            features.append({'type': 'Feature', 'geometry': {'type': 'Point',
                'coordinates': [float(row['longitude']), float(row['latitude'])]},
                'properties': properties})
    (folder/'gps_track.geojson').write_text(json.dumps(
        {'type': 'FeatureCollection', 'features': features}, indent=2, allow_nan=False)+'\n')
    gaps = [(int(b['stamp_ns'])-int(a['stamp_ns']))*1e-9 for a,b in zip(good, good[1:])]
    reasons = Counter(row['reason'] for row in fixes if row['accepted'] != 'True')
    errors = []
    if len(good) < 2:
        errors.append('Fewer than two valid fresh GPS fixes; geographic track incomplete')
    if matched < 2:
        errors.append('Fewer than two GPS/LIO timestamp pairs')
    result = {'gps_messages': len(fixes), 'valid_fixes': len(good), 'matched_lio_fixes': matched,
              'rejected_reasons': dict(reasons), 'unknown_covariance_fixes': unknown_covariance,
              'max_valid_fix_gap_seconds': max(gaps) if gaps else None,
              'max_pair_delta_seconds': max_delta_seconds, 'errors': errors,
              'passed': not errors, 'gnss_fused_into_slam': False,
              'map_georeferenced': False, 'motion_published': False,
              'limits': ['Antenna lever arm is not compensated.',
                         'Matching timestamps does not verify clock synchronization or receiver latency.',
                         'Unknown covariance is not zero position error.',
                         'No heading/datum alignment, GNSS optimization factor, or map-to-GPS TF is inferred.',
                         'GNSS altitude is not used to flatten or correct the LIO map.']}
    write_status(folder/'gps_quality.json', result)
    return result


class GPSCapture:
    def __init__(self, folder, max_age_seconds=2.):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=False)
        self.handles, self.writers = [], {}
        for name, fields in [('gps', GPS_FIELDS), ('lio_for_gps', ODOM_FIELDS)]:
            handle = (self.folder/(name+'.csv')).open('w', newline='')
            self.handles.append(handle)
            self.writers[name] = csv.DictWriter(handle, fieldnames=fields)
            self.writers[name].writeheader()
        self.max_age_seconds = max_age_seconds
        self.gps_count = self.valid_count = self.odom_count = 0
        self.last_gps_stamp = self.last_odom_stamp = 0
        self.last_valid_monotonic_ns = 0
        self.latest_fix_valid = False
        self.last_reason = 'waiting_for_gps'
        self.odom_frame = None

    def gps(self, msg, ros_ns, monotonic_ns, multiple_publishers=False):
        reason = fix_reason(msg, ros_ns, self.max_age_seconds)
        if multiple_publishers:
            reason = 'multiple_gps_publishers'
        stamp = stamp_ns(msg)
        if not reason and stamp <= self.last_gps_stamp:
            reason = 'duplicate_or_reordered_timestamp'
        self.gps_count += 1
        self.latest_fix_valid = not reason
        self.last_reason = reason
        if not reason:
            self.valid_count += 1
            self.last_gps_stamp = stamp
            self.last_valid_monotonic_ns = monotonic_ns
        self.writers['gps'].writerow(dict(zip(GPS_FIELDS, (
            ros_ns, monotonic_ns, stamp, msg.header.frame_id, msg.latitude, msg.longitude,
            msg.altitude, msg.status.status, msg.status.service, msg.position_covariance_type,
            json.dumps(list(msg.position_covariance)), not reason, reason))))

    def odom(self, msg, ros_ns):
        stamp = stamp_ns(msg)
        position = msg.pose.pose.position
        frame = (msg.header.frame_id, msg.child_frame_id)
        if (not all(math.isfinite(x) for x in (position.x, position.y, position.z)) or
                not all(frame) or stamp <= self.last_odom_stamp or
                not (-.2 <= (ros_ns-stamp)*1e-9 <= .5) or
                self.odom_frame is not None and frame != self.odom_frame):
            return
        self.odom_frame = frame
        self.last_odom_stamp = stamp
        self.odom_count += 1
        self.writers['lio_for_gps'].writerow(dict(zip(ODOM_FIELDS, (
            stamp, *frame, position.x, position.y, position.z))))

    def status(self, monotonic_ns):
        fresh = (self.latest_fix_valid and self.valid_count > 0 and
                 (monotonic_ns-self.last_valid_monotonic_ns)*1e-9 <= self.max_age_seconds)
        return {'state': 'recording', 'gps_messages': self.gps_count,
                'valid_fixes': self.valid_count, 'lio_poses': self.odom_count,
                'fresh_valid_fix': fresh, 'last_valid_monotonic_ns': self.last_valid_monotonic_ns,
                'last_reason': self.last_reason or ('' if fresh else 'gps_stale'),
                'gnss_fused_into_slam': False, 'map_georeferenced': False}

    def flush(self):
        for handle in self.handles:
            handle.flush()

    def close(self):
        for handle in self.handles:
            handle.close()


def run(args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import NavSatFix
    from nav_msgs.msg import Odometry

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mapping_gps_annotations')
    capture = GPSCapture(args.output, args.max_age_seconds)
    stop = False
    def on_signal(signum, frame):
        nonlocal stop
        stop = True
    previous = {s: signal.signal(s, on_signal) for s in (
        signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(NavSatFix, '/gps/fix', lambda msg: capture.gps(
        msg, node.get_clock().now().nanoseconds, time.monotonic_ns(),
        node.count_publishers('/gps/fix') > 1), qos)
    node.create_subscription(Odometry, '/glim_ros/odom', lambda msg: capture.odom(
        msg, node.get_clock().now().nanoseconds), qos)
    next_status = 0.
    errors = []
    try:
        while not stop:
            rclpy.spin_once(node, timeout_sec=.05)
            if time.monotonic() >= next_status:
                capture.flush()
                write_status(args.output/'gps_status.json', capture.status(time.monotonic_ns()))
                next_status = time.monotonic()+1.
    except Exception as error:
        errors.append(str(error))
    finally:
        capture.close()
        node.destroy_node()
        rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    result = export_pairs(args.output, args.max_pair_delta)
    if errors:
        result['errors'].extend(errors)
        result['passed'] = False
        write_status(args.output/'gps_quality.json', result)
    write_status(args.output/'gps_status.json', {'state': 'completed' if not errors else 'failed',
                                               **result})
    print('GPS ANNOTATIONS ' + ('SAVED' if result['passed'] else 'INCOMPLETE') + ': ' +
          str(args.output), flush=True)
    return 2 if errors else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--max-age-seconds', type=float, default=2.)
    parser.add_argument('--max-pair-delta', type=float, default=.3)
    args = parser.parse_args()
    if not all(math.isfinite(x) and x > 0 for x in (args.max_age_seconds, args.max_pair_delta)):
        parser.error('Timing limits must be positive and finite')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
