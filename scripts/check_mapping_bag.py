"""Check rates and IMU gaps in a recorded MID360 bag without publishing data."""

import argparse
import json
from pathlib import Path

from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import Imu
import yaml

from mapping_recording import bag_lock


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--min-imu-hz', type=float, default=150.0)
    parser.add_argument('--max-imu-gap', type=float, default=0.05)
    parser.add_argument('--require-lio', action='store_true',
                        help='Also require recorded GLIM pose/odom and dynamic TF')
    args = parser.parse_args()
    bag = args.bag.resolve()
    try:
        with bag_lock(bag):
            return check_closed_bag(args, bag)
    except RuntimeError as error:
        print(str(error), flush=True)
        return 2


def check_closed_bag(args, bag):
    """Open the stored data only after excluding an active supervised recorder."""
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    storage = rosbag2_py.StorageOptions(uri=str(bag), storage_id=metadata['storage_identifier'])
    reader.open(storage, rosbag2_py.ConverterOptions('', ''))
    topics = {name: [] for name in ('/livox/lidar', '/livox/imu', '/tf_static')}
    if args.require_lio:
        topics.update({name: [] for name in ('/tf', '/glim_ros/pose', '/glim_ros/odom')})
    imu_stamps = []
    while reader.has_next():
        name, data, received = reader.read_next()
        if name in topics:
            topics[name].append(received * 1e-9)
        if name == '/livox/imu':
            imu = deserialize_message(data, Imu)
            imu_stamps.append(imu.header.stamp.sec + imu.header.stamp.nanosec * 1e-9)
    result = {'bag': str(bag), 'motion_published': False, 'topics': {},
              'calibration_verified': False}
    errors = []
    status_path = Path(str(bag) + '.recording.json')
    if status_path.is_file():
        status = json.loads(status_path.read_text())
        result['recorder_state'] = status['state']
        if status['state'] != 'completed':
            errors.append('Recorder did not complete cleanly: ' + status['state'])
    for name, stamps in topics.items():
        span = stamps[-1] - stamps[0] if len(stamps) > 1 else 0.0
        rate = (len(stamps) - 1) / span if span > 0 else None
        result['topics'][name] = {'count': len(stamps), 'receipt_hz': rate,
                                  'receipt_span_seconds': span}
        if not stamps:
            errors.append('Missing recorded topic: ' + name)
    gaps = [b - a for a, b in zip(imu_stamps, imu_stamps[1:])]
    sensor_span = imu_stamps[-1] - imu_stamps[0] if len(imu_stamps) > 1 else 0.0
    imu_rate = len(gaps) / sensor_span if sensor_span > 0 else 0.0
    result['imu_sensor_hz'] = imu_rate
    result['imu_max_gap_seconds'] = max(gaps) if gaps else None
    result['imu_gaps_over_limit'] = sum(gap > args.max_imu_gap for gap in gaps)
    if imu_rate < args.min_imu_hz:
        errors.append('Recorded IMU sensor rate is below %.1f Hz' % args.min_imu_hz)
    if not gaps or any(gap <= 0 or gap > args.max_imu_gap for gap in gaps):
        errors.append('IMU timestamps are invalid or contain excessive gaps')
    lidar_rate = result['topics']['/livox/lidar']['receipt_hz'] or 0.0
    if lidar_rate < 8.0:
        errors.append('Recorded LiDAR rate is below 8 Hz for the 10 Hz profile')
    result['errors'] = errors
    result['passed'] = not errors
    output = args.output or Path(str(bag) + '.quality.json')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
