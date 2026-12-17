"""Validate scan matches and publish planar navigation pose and odometry."""

import hashlib
import math
import os
import time
from pathlib import Path
from collections import deque

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .gps_alignment import GpsAlignment, GpsSearchWindow
from .map_assets import file_sha256
from .navigation_cloud import point_records
from .parked_pose import comparable, read_parked, save_parked, scan_signature


CONTROL_TOPICS = ('/control/selected_enabled', '/autonomy/requested')
GLIM_ODOMETRY_TOPIC = '/navigation_glim/odom'
SCAN_STAMP_TOLERANCE_NS = 1_000_000  # Match the same scan despite GLIM's floating-point round trip.
LOCAL_ODOM_MAX_AGE_S = .35
LOCAL_ODOM_MAX_STEP_S = .45
NDT_MAX_AGE_S = .45
NDT_TRACKING_MAX_GAP_S = .70
NDT_ODOM_MAX_BRACKET_S = .22  # At 10 Hz, at most one skipped GLIM scan.
LIDAR_UPDATE_WAIT_S = 1.30
LIDAR_RECOVERY_SAMPLE_GAP_S = .25
LIDAR_WAIT_STATUS = 'WAITING_FOR_LIDAR_UPDATE'


def stamp_nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def exact_scan_stamp(stamp, scan_stamps):
    target = stamp_nanoseconds(stamp)
    nearest = min(scan_stamps, key=lambda candidate: abs(stamp_nanoseconds(candidate) - target),
                  default=stamp)
    return nearest if abs(stamp_nanoseconds(nearest) - target) <= SCAN_STAMP_TOLERANCE_NS else stamp


def transform(stamp, parent, child, xyz, quat):
    result = TransformStamped()
    result.header.stamp, result.header.frame_id, result.child_frame_id = stamp, parent, child
    t, q = result.transform.translation, result.transform.rotation
    t.x, t.y, t.z = map(float, xyz)
    q.x, q.y, q.z, q.w = map(float, quat)
    return result


def angle_delta(value, reference):
    delta = value - reference
    return math.atan2(math.sin(delta), math.cos(delta))


def pose_values(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    xyz, quat = np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(xyz).all() or not .99 <= np.linalg.norm(quat) <= 1.01:
        return None
    return xyz, Rotation.from_quat(quat)


def odom_alignment(global_pose, local_pose):
    x, y, yaw = global_pose
    local_x, local_y, local_yaw = local_pose
    heading = angle_delta(yaw, local_yaw)
    c, s = math.cos(heading), math.sin(heading)
    return x - c * local_x + s * local_y, y - s * local_x - c * local_y, heading


def odom_disagreement(global_pose, local_pose, alignment):
    x, y, yaw = global_pose
    lx, ly, lyaw = local_pose
    ox, oy, heading = alignment
    c, s = math.cos(heading), math.sin(heading)
    return (math.hypot(x - (ox + c * lx - s * ly), y - (oy + s * lx + c * ly)),
            abs(angle_delta(yaw, heading + lyaw)))


def local_pose_at_stamp(samples, timestamp):
    exact_time, exact_pose = min(samples, key=lambda entry: abs(entry[0] - timestamp),
                                 default=(math.inf, None))
    if abs(exact_time - timestamp) <= .001:
        return exact_pose
    previous = None
    for sample_time, pose in samples:
        if sample_time > timestamp:
            if previous is None:
                return None
            before, (x, y, yaw) = previous
            dt = sample_time - before
            if dt > NDT_ODOM_MAX_BRACKET_S:
                return None
            part = (timestamp - before) / dt
            return (x + part * (pose[0] - x), y + part * (pose[1] - y),
                    yaw + part * angle_delta(pose[2], yaw))
        previous = sample_time, pose
    return None


class NavigationPose(Node):
    def __init__(self):
        super().__init__('navigation_pose')
        self.trace_pose = os.environ.get('EV_TRACE_POSE') == '1'
        self.match_frame = self.declare_parameter('match_frame', 'dteti_saved_map').value
        self.translation = np.asarray(self.declare_parameter(
            'mount_translation', [-.20, 0., 1.53]).value, dtype=float)
        rpy = self.declare_parameter('mount_rpy_deg', [0., 0., 0.]).value
        if self.translation.shape != (3,) or not np.isfinite(self.translation).all():
            raise ValueError('Invalid translation from base_link to LiDAR')
        self.mount = Rotation.from_euler('xyz', rpy, degrees=True)
        self.glim_odometry = self.declare_parameter('glim_odometry', False).value
        self.local_samples = deque(maxlen=24)
        self.scan_stamps = deque(maxlen=12)
        self.map_correction = None
        self.lidar_wait_since = None
        self.gap_candidate_stamp = None
        self.pending_matches = deque(maxlen=5)
        if self.glim_odometry:
            extrinsic = np.asarray(self.declare_parameter(
                'lidar_to_imu', [.011, .02329, -.04412, 0., 0., 0., 1.]).value)
            if (extrinsic.shape != (7,) or not np.isfinite(extrinsic).all()
                    or not .99 <= np.linalg.norm(extrinsic[3:]) <= 1.01):
                raise ValueError('Invalid GLIM LiDAR-to-IMU extrinsic')
            self.imu_translation = self.translation + self.mount.apply(extrinsic[:3])
            self.imu_mount = self.mount * Rotation.from_quat(extrinsic[3:])
            # Keep the newest GLIM odometry sample when callbacks fall behind.
            # Processing a queue of old samples makes every downstream TF
            # timestamp older before it reaches Nav2.
            self.create_subscription(Odometry, GLIM_ODOMETRY_TOPIC,
                                     self.receive_local_odom, qos_profile_sensor_data)
            self.create_subscription(Header, '/navigation/lidar_stamp', self.receive_lidar_stamp,
                                     qos_profile_sensor_data)
        self.preview_reacquire = self.declare_parameter('preview_reacquire', False).value
        self.require_seed = self.declare_parameter('require_seed', False).value
        self.seed = None
        self.seed_local_pose = None
        self.origin = None
        self.previous = None
        self.last_match = None
        self.recovery = None
        self.anchor_samples = deque(maxlen=4)
        self.anchor_after = 0.
        self.velocity = np.zeros(3)
        self.tf = TransformBroadcaster(self)
        self.fixed = StaticTransformBroadcaster(self)
        self.fixed.sendTransform(transform(self.get_clock().now().to_msg(), 'base_link',
                                           'livox_frame', self.translation, self.mount.as_quat()))
        self.odom = self.create_publisher(Odometry, '/navigation/odom', 5)
        self.validated = self.create_publisher(PoseWithCovarianceStamped,
                                               '/navigation/validated_lidar_pose', 5)
        self.create_subscription(PoseWithCovarianceStamped, '/dteti_localization/pcl_pose',
                                 self.pose, 1 if self.require_seed else 5)
        if self.require_seed:
            self.create_subscription(PoseWithCovarianceStamped,
                                     '/dteti_localization/initialpose', self.reset, 5)
        else:
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reset, 5)
        self.status = self.create_publisher(
            String, '/navigation/localization_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.terrain = None
        folder = self.declare_parameter('terrain_directory', '').value
        self.gps_window = None
        self.control = {}
        recover_short_gap = self.declare_parameter('recover_short_pose_gap', False).value
        self.pause_on_lidar_gap = self.require_seed and self.glim_odometry and recover_short_gap
        alignment_path = self.declare_parameter('recovery_gps_alignment', '').value
        if self.require_seed and alignment_path:
            alignment = GpsAlignment.load(alignment_path, Path(folder) / 'reference_trajectory.txt')
            if not 0. < alignment.p95_residual_m <= 6.:
                raise ValueError('GPS alignment is too uncertain for localization recovery')
            self.gps_window = GpsSearchWindow(alignment)
            self.create_subscription(NavSatFix, '/gps/fix', self.receive_gps, qos_profile_sensor_data)
        self.can_recover = self.require_seed and (recover_short_gap or self.gps_window is not None)
        if self.can_recover:
            for topic in CONTROL_TOPICS:
                self.create_subscription(Bool, topic, lambda msg, t=topic: self.receive_control(t, msg), 1)
        self.park_pending = False
        parked = self.declare_parameter('parked_pose_file', '').value
        if parked and folder and self.require_seed and self.glim_odometry and self.can_recover:
            self.park_file = Path(parked).expanduser()
            map_key = file_sha256(Path(folder) / 'checksums.json')
            self.park_key = hashlib.sha256(
                repr((map_key, self.translation.tolist(), list(rpy))).encode()).hexdigest()
            self.park_saved = read_parked(self.park_file, self.park_key)
            self.park_still_since = None
            self.park_frame = None
            self.park_votes = 0
            self.park_last_scan = -math.inf
            self.park_last_write = -math.inf
            self.park_saved_pose = None
            self.park_pub = self.create_publisher(
                PoseWithCovarianceStamped, '/dteti_localization/initialpose', 1)
            self.create_subscription(PointCloud2, '/livox/lidar', self.park_scan, qos_profile_sensor_data)
        if folder and (Path(folder) / 'terrain_labels.npz').is_file():
            try:
                with np.load(Path(folder) / 'terrain_labels.npz') as data:
                    checksum = hashlib.sha256((Path(folder) / 'map.pgm').read_bytes()).hexdigest()
                    labels, origin, res = data['labels'], data['origin'], float(data['resolution'])
                    if (str(data['map_hash']) != checksum or labels.ndim != 2
                            or labels.size == 0 or not np.isin(labels, [0, 1, 2]).all()
                            or origin.shape != (2,) or not np.isfinite(origin).all()
                            or not math.isfinite(res) or res <= 0):
                        raise ValueError('Invalid terrain layer or map checksum')
                    self.terrain = labels, origin, res
            except (OSError, ValueError, KeyError) as error:
                self.get_logger().warning(f'Terrain labels unavailable: {error}')
        self.surface = self.create_publisher(String, '/navigation/jenis_permukaan', 1)
        self.state = None
        self.set_status('WAITING_FOR_SEED' if self.require_seed else 'MATCHING')
        self.create_timer(.05, self.check_tracking)

    def set_status(self, state):
        if self.state != state:
            if state != 'TRACKING':
                self.surface.publish(String(data='belum_diketahui'))
            self.state = state
            self.status.publish(String(data=state))
            hints = {
                'WAITING_FOR_SEED': ('Menunggu scan cocok dengan lokasi parkir terakhir.'
                                     if getattr(self, 'park_saved', None) is not None else
                                     'Untuk posisi baru, gunakan 2D Pose Estimate di RViz.'),
                'MATCHING': 'Tahan kursi diam sebentar agar beberapa scan dapat dicocokkan.',
                'NO_MATCH': 'Belum ada kecocokan stabil. Periksa scan LiDAR dan posisi awal.',
                'SEED_MISMATCH': 'Scan terlalu jauh dari perkiraan. Cocokkan posisi dan arah dengan patokan fisik.',
                LIDAR_WAIT_STATUS: 'Menunggu pose LiDAR–GLIM segar. AUTO menahan gerak pada netral.',
                'LOST': ('Tunggu pemulihan pose LiDAR saat kendali netral, '
                         'atau ulangi 2D Pose Estimate.' if self.can_recover else
                         'Periksa aliran LiDAR lalu ulangi 2D Pose Estimate.'),
                'TRACKING': 'Posisi diterima. Lihat status Nav2 start untuk kesiapan rute.',
            }
            self.get_logger().info(f'Localization: {state}. {hints.get(state, "")}')

    def check_tracking(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.previous is None:
            if self.require_seed and self.state == 'MATCHING' and now - self.anchor_after > 5.:
                self.set_status('NO_MATCH')
            return
        self.check_pose_freshness(now)

    def check_pose_freshness(self, now):
        if self.lidar_wait_since is not None:
            if now - self.lidar_wait_since >= LIDAR_UPDATE_WAIT_S:
                self.lose_tracking('jeda LiDAR–GLIM tidak pulih')
            return
        ndt_age = now - self.previous[0]
        odom_age = now - self.local_samples[-1][0] if self.local_samples else math.inf
        if ndt_age > NDT_TRACKING_MAX_GAP_S or (
                self.glim_odometry and odom_age > LOCAL_ODOM_MAX_AGE_S):
            reason = f'NDT {ndt_age:.3f} s, GLIM {odom_age:.3f} s'
            if self.pause_on_lidar_gap and self.map_correction is not None:
                self.lidar_wait_since = now
                self.get_logger().info(f'Jeda lokalisasi singkat ({reason}).')
                self.set_status(LIDAR_WAIT_STATUS)
            else:
                self.lose_tracking(reason)

    def lose_tracking(self, reason):
        self.get_logger().warning(f'Validasi lokalisasi berakhir: {reason}.')
        self.map_correction = None
        self.lidar_wait_since = None
        self.gap_candidate_stamp = None
        self.pending_matches.clear()
        self.set_status('LOST')
        if self.require_seed:
            if self.can_recover and self.last_match is not None:
                self.recovery = self.previous[0], self.last_match, self.origin
            self.seed = None
            self.origin = self.previous = None
            self.last_match = None
            self.anchor_samples.clear()
            self.velocity.fill(0.)

    def reset(self, msg):
        if self.require_seed:
            values = pose_values(msg)
            if msg.header.frame_id != self.match_frame or values is None:
                return
            self.seed = values
            self.seed_local_pose = None
        if hasattr(self, 'park_file') and msg.header.stamp != getattr(self, 'park_seed_stamp', None):
            self.park_pending = False
        self.origin = self.previous = None
        self.map_correction = None
        self.lidar_wait_since = None
        self.gap_candidate_stamp = None
        self.pending_matches.clear()
        self.last_match = self.recovery = None
        self.velocity.fill(0.)
        self.anchor_samples.clear()
        # Allow the localization node to consume the seed before using its
        # output, including scan updates that were already in flight.
        self.anchor_after = self.get_clock().now().nanoseconds * 1e-9 + .30
        self.set_status('MATCHING')

    def settle_anchor(self, timestamp, x, y, yaw):
        if timestamp < self.anchor_after:
            return False
        if self.anchor_samples and timestamp <= self.anchor_samples[-1][0]:
            return False
        self.anchor_samples.append((timestamp, x, y, yaw))
        if len(self.anchor_samples) < self.anchor_samples.maxlen:
            return False
        if timestamp - self.anchor_samples[0][0] > 1.25:
            return False
        return all(math.hypot(x - prev_x, y - prev_y) <= .27
                   and abs(angle_delta(yaw, prev_yaw)) <= .12
                   for _, prev_x, prev_y, prev_yaw in self.anchor_samples)

    def receive_gps(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.gps_window.receive(msg, now, self.count_publishers('/gps/fix') == 1)

    def receive_control(self, topic, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.control[topic] = msg.data, now
        if msg.data and self.recovery is not None:
            self.anchor_samples.clear()

    def park_scan(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if (now - self.park_last_scan < .40 or not -.05 <= now - stamp <= .35
                or msg.header.frame_id != 'livox_frame' or self.count_publishers('/livox/lidar') != 1):
            return
        if now - self.park_last_scan > 1.25:
            self.park_still_since = None
            self.park_votes = 0
        self.park_last_scan = now
        stationary = len(self.local_samples) >= 3 and now - self.local_samples[-1][0] <= .35
        if stationary:
            first, last = self.local_samples[0][1], self.local_samples[-1][1]
            stationary = math.hypot(last[0] - first[0], last[1] - first[1]) < .10
            stationary &= abs(angle_delta(last[2], first[2])) < .06
        for topic in CONTROL_TOPICS:
            enabled, received = self.control.get(topic, (True, now))
            stationary &= (not enabled and 0. <= now - received <= .25
                           and self.count_publishers(topic) == 1)
        if not stationary:
            self.park_still_since = None
            self.park_votes = 0
            return
        if self.park_still_since is None:
            self.park_still_since = now
            return
        if now - self.park_still_since < 2.:
            return
        searching = (self.state == 'WAITING_FOR_SEED' and self.park_saved is not None
                     and self.park_pub.get_subscription_count() >= 2)
        saving = self.state == 'TRACKING' and now - self.park_last_write >= 3.
        if not (searching or saving):
            return
        try:
            cloud = scan_signature(point_records(msg))
        except (ValueError, TypeError):
            return
        if searching:
            pose, saved = self.park_saved
            self.park_votes = self.park_votes + 1 if comparable(saved, cloud) else 0
            if self.park_votes < 3:
                return
            hint = PoseWithCovarianceStamped()
            hint.header.frame_id = self.match_frame
            hint.header.stamp = self.get_clock().now().to_msg()
            p, q = hint.pose.pose.position, hint.pose.pose.orientation
            p.x, p.y, p.z, q.x, q.y, q.z, q.w = map(float, pose)
            self.park_seed_stamp = hint.header.stamp
            self.park_pending = True
            self.reset(hint)
            self.park_pub.publish(hint)
            self.get_logger().info('Scan cocok dengan lokasi parkir. Menunggu validasi NDT dan GLIM.')
        else:
            self.park_frame = stamp, cloud

    def save_park_match(self, stamp, xyz, rotation):
        frame = self.park_frame
        if frame is None or abs(frame[0] - stamp) > .035:
            return
        self.park_frame = None
        _, cloud = frame
        if not comparable(cloud, cloud):
            return
        if self.park_saved_pose is not None:
            previous_xyz, previous_rotation = self.park_saved_pose
            if (np.linalg.norm(xyz - previous_xyz) < .12
                    and (previous_rotation.inv() * rotation).magnitude() < .06):
                return
        self.park_last_write = stamp
        try:
            save_parked(self.park_file, self.park_key, [*xyz, *rotation.as_quat()], cloud)
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f'Gagal menyimpan posisi parkir: {exc}', throttle_duration_sec=30.)
        else:
            self.park_saved_pose = xyz, rotation

    def recovery_source(self, now, xyz, lidar_rotation):
        if self.recovery is None:
            return None
        last_stamp, (last_xyz, last_rotation), _ = self.recovery
        gap = now - last_stamp
        if not 0. <= gap <= 10.:
            return None
        for topic in CONTROL_TOPICS:
            enabled, stamp = self.control.get(topic, (True, now))
            if enabled or not 0. <= now - stamp <= .25 or self.count_publishers(topic) != 1:
                return None
        delta = xyz - last_xyz
        xy_shift = math.hypot(*delta[:2])
        rotation_shift = (last_rotation.inv() * lidar_rotation).magnitude()
        if xy_shift > .60 or abs(delta[2]) > .25 or rotation_shift > .26:
            return None
        gps_publishers = self.count_publishers('/gps/fix') if self.gps_window is not None else 0
        if gps_publishers > 1:
            return None
        estimate = self.gps_window.estimate(now) if gps_publishers == 1 else None
        if estimate is None:
            # Allow only a short interruption near the last validated scan match.
            if gap <= 1.6 and xy_shift <= .18 and abs(delta[2]) <= .12 and rotation_shift <= .10:
                return 'scan konsisten dekat pose terakhir'
            return None
        center, scatter = estimate
        limit = self.gps_window.alignment.p95_residual_m + scatter
        if scatter <= 3. and math.hypot(*(xyz[:2] - center)) <= limit:
            return 'diperiksa dengan GPS'
        return None

    def receive_lidar_stamp(self, msg):
        if msg.frame_id == 'livox_frame':
            self.scan_stamps.append(msg.stamp)

    def receive_local_odom(self, msg):
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'mid360_imu'
                or self.count_publishers(GLIM_ODOMETRY_TOPIC) != 1):
            return
        # TF interpolates at the original LiDAR stamp. A rounded stamp even a
        # few nanoseconds earlier can require waiting for the following scan.
        stamp = exact_scan_stamp(msg.header.stamp, self.scan_stamps)
        timestamp = stamp.sec + stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        values = pose_values(msg)
        if values is None or not -.05 <= now - timestamp <= LOCAL_ODOM_MAX_AGE_S:
            return
        xyz, imu_rotation = values
        rotation = imu_rotation * self.imu_mount.inv()
        x, y, _ = xyz - rotation.apply(self.imu_translation)
        heading = rotation.apply([1., 0., 0.])
        yaw = math.atan2(heading[1], heading[0])
        speed = (0., 0., 0.)
        if self.local_samples:
            previous_time, (previous_x, previous_y, previous_yaw) = self.local_samples[-1]
            dt = timestamp - previous_time
            if dt <= 0.:
                return
            dx, dy = x - previous_x, y - previous_y
            turn = angle_delta(yaw, previous_yaw)
            max_gap = (LOCAL_ODOM_MAX_AGE_S + LIDAR_UPDATE_WAIT_S
                       if self.lidar_wait_since is not None else LOCAL_ODOM_MAX_STEP_S)
            if dt > max_gap or math.hypot(dx, dy) > .14 + 1.2 * dt or abs(turn) > .16 + dt:
                self.local_samples.clear()
                self.pending_matches.clear()
                self.anchor_samples.clear()
                if self.previous is not None:
                    self.lose_tracking(f'odometri GLIM tidak kontinu (selang {dt:.3f} s)')
            elif dt <= LOCAL_ODOM_MAX_STEP_S:
                c, s = math.cos(yaw), math.sin(yaw)
                speed = ((dx * c + dy * s) / dt, (-dx * s + dy * c) / dt, turn / dt)
        self.local_samples.append((timestamp, (x, y, yaw)))
        if (self.require_seed and self.seed is not None and self.origin is None
                and timestamp >= self.anchor_after - .30):
            # The initial map estimate describes a stationary chair. After a
            # turn the same estimate can match a different wall in the hall.
            if self.seed_local_pose is None:
                self.seed_local_pose = x, y, yaw
            sx, sy, heading0 = self.seed_local_pose
            if math.hypot(x - sx, y - sy) > .12 or abs(angle_delta(yaw, heading0)) > .10:
                self.seed = self.seed_local_pose = None
                self.anchor_samples.clear()
                self.pending_matches.clear()
                self.get_logger().warning('Kursi bergerak sebelum posisi terkunci. '
                                          'Hentikan kursi lalu tandai ulang titik dan arah.')
                self.set_status('SEED_MISMATCH')
        # Check the newest valid sample. The independent watchdog still runs
        # when odometry stops, and a discontinuity above invalidates the anchor.
        if self.previous is not None:
            self.check_pose_freshness(now)
        while self.pending_matches:
            pending = self.pending_matches[0]
            if stamp_nanoseconds(pending.header.stamp) > stamp_nanoseconds(stamp) + SCAN_STAMP_TOLERANCE_NS:
                break
            self.pending_matches.popleft()
            self.pose(pending, retry=True)
        correction = self.map_correction if self.lidar_wait_since is None else None
        self.publish_odometry(stamp, (x, y, 0.), yaw, speed, correction)

    def publish_odometry(self, stamp, position, yaw, speed, alignment):
        orientation = Rotation.from_euler('z', yaw).as_quat()
        transforms = [transform(stamp, 'odom', 'base_link', position, orientation)]
        if alignment is not None:
            ox, oy, oyaw = alignment
            transforms.append(transform(stamp, 'map', 'odom', (ox, oy, 0.),
                                        Rotation.from_euler('z', oyaw).as_quat()))
        self.tf.sendTransform(transforms)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_link'
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        p.x, p.y, p.z = map(float, position)
        q.x, q.y, q.z, q.w = map(float, orientation)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = map(float, speed)
        self.odom.publish(odom)

    def pose(self, msg, *, retry=False):
        stamp = msg.header.stamp
        timestamp = stamp.sec + stamp.nanosec * 1e-9
        now_ns = self.get_clock().now().nanoseconds
        now = now_ns * 1e-9
        if self.trace_pose:
            scan_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            self.get_logger().info(f'POSE_TRACE stage=validator_receive scan_ns={scan_ns} ros_ns={now_ns}')
        age = now - timestamp
        if msg.header.frame_id != self.match_frame:
            return
        if self.require_seed and self.seed is not None and self.origin is None:
            # Results from scans already in flight can still arrive after an
            # RViz pose reset. They belong to the previous match window.
            if timestamp < self.anchor_after:
                return
        if not -.05 <= age <= NDT_MAX_AGE_S:
            self.get_logger().warning(f'Pose LiDAR ditolak karena umur timestamp {age:.3f} s',
                                      throttle_duration_sec=2.)
            return
        values = pose_values(msg)
        if values is None:
            return
        xyz, lidar_rotation = values
        recovering = self.require_seed and self.seed is None
        if recovering:
            recovery_source = self.recovery_source(now, xyz, lidar_rotation)
            if recovery_source is None:
                self.anchor_samples.clear()
                return
        elif self.require_seed and self.origin is None:
            seed_xyz, seed_rotation = self.seed
            delta = xyz - seed_xyz
            xy_error = math.hypot(*delta[:2])
            rotation_error = (seed_rotation.inv() * lidar_rotation).magnitude()
            from_park = getattr(self, 'park_pending', False)
            if (xy_error > (.45 if from_park else 1.5) or abs(delta[2]) > (.20 if from_park else .55)
                    or rotation_error > math.radians(12. if from_park else 30.)):
                self.anchor_samples.clear()
                self.get_logger().warning(
                    f'Pose awal LiDAR berbeda dari perkiraan: XY {xy_error:.2f} m, '
                    f'Z {delta[2]:+.2f} m, orientasi {math.degrees(rotation_error):.1f} derajat',
                    throttle_duration_sec=2.)
                self.set_status('SEED_MISMATCH')
                return
        rotation = lidar_rotation * self.mount.inv()
        x, y, _ = xyz - rotation.apply(self.translation)
        heading = rotation.apply([1., 0., 0.])
        yaw = math.atan2(heading[1], heading[0])
        if self.glim_odometry:
            # Match the same scan, or interpolate between neighboring GLIM poses.
            # A missing bracket never authorizes extrapolation.
            local_pose = local_pose_at_stamp(self.local_samples, timestamp)
            if local_pose is None:
                if (not retry and (not self.local_samples or self.local_samples[-1][0] < timestamp)
                        and (not self.pending_matches or stamp_nanoseconds(stamp) >
                             stamp_nanoseconds(self.pending_matches[-1].header.stamp))):
                    self.pending_matches.append(msg)
                return
            if now - self.local_samples[-1][0] > LOCAL_ODOM_MAX_AGE_S:
                return
        if self.previous is not None:
            t0, x0, y0, yaw0 = self.previous
            dt = timestamp - t0
            if dt <= 0.:
                return
            if self.require_seed:
                self.check_pose_freshness(now)
                if self.previous is None:
                    return
                if self.glim_odometry and self.map_correction is not None:
                    xy_error, yaw_error = odom_disagreement((x, y, yaw), local_pose, self.map_correction)
                    if xy_error > .18 or yaw_error > .10:
                        self.gap_candidate_stamp = None
                        self.get_logger().warning(
                            f'Koreksi NDT ditolak ({self.state}), selisih GLIM {xy_error:.3f} m, '
                            f'{math.degrees(yaw_error):.1f} derajat',
                            throttle_duration_sec=.5)
                        return
                if self.lidar_wait_since is not None:
                    # Keep AUTO neutral until consecutive corrections agree
                    # with fresh GLIM and the last validated map alignment.
                    if (len(self.local_samples) < 2 or
                            self.local_samples[-1][0] - self.local_samples[-2][0] >
                            LIDAR_RECOVERY_SAMPLE_GAP_S):
                        return
                    previous_candidate = self.gap_candidate_stamp
                    if previous_candidate is not None and timestamp <= previous_candidate:
                        return
                    self.gap_candidate_stamp = timestamp
                    if (previous_candidate is None or
                            timestamp - previous_candidate > LIDAR_RECOVERY_SAMPLE_GAP_S):
                        return
            dx, dy, turn = x - x0, y - y0, angle_delta(yaw, yaw0)
            if self.lidar_wait_since is None and (
                    math.hypot(dx, dy) > .14 + 1.2 * min(dt, .45)
                    or abs(turn) > .16 + min(dt, .45)):
                if self.preview_reacquire and dt > .7:
                    self.origin = self.previous = None
                    self.velocity.fill(0.)
                    self.anchor_samples.clear()
                    self.get_logger().warning('Preview pose lost; waiting for stable scan matches')
                    return
                self.get_logger().warning('Scan pose rejected due to position/heading jump',
                                          throttle_duration_sec=2.)
                return
            if dt <= .5:
                speed = np.array([(dx * math.cos(yaw) + dy * math.sin(yaw)) / dt,
                                  (-dx * math.sin(yaw) + dy * math.cos(yaw)) / dt,
                                  turn / dt])
                self.velocity += .3 * (speed - self.velocity)
            else:
                self.velocity.fill(0.)
        if self.origin is None:
            if not self.settle_anchor(timestamp, x, y, yaw):
                return
            if recovering:
                self.origin = self.recovery[2]
                self.seed, self.recovery = values, None
                self.get_logger().info(
                    f'Pose LiDAR pulih ({recovery_source}). Tunggu Nav2 siap, lalu tekan Y lagi.')
            else:
                self.origin = x, y, yaw
                self.get_logger().info('Navigation anchor set from stable scan matches')
        self.previous = timestamp, x, y, yaw
        self.last_match = values
        if self.glim_odometry:
            self.map_correction = odom_alignment((x, y, yaw), local_pose)
            if self.lidar_wait_since is not None:
                self.lidar_wait_since = None
                self.gap_candidate_stamp = None
                self.get_logger().info('Pose LiDAR–GLIM pulih dan konsisten setelah jeda.')
        else:
            ox, oy, oyaw = self.origin
            dx, dy = x - ox, y - oy
            delta = (dx * math.cos(oyaw) + dy * math.sin(oyaw),
                     -dx * math.sin(oyaw) + dy * math.cos(oyaw), 0.)
            self.publish_odometry(stamp, delta, angle_delta(yaw, oyaw), self.velocity, self.origin)
        self.validated.publish(msg)
        self.set_status('TRACKING')
        if hasattr(self, 'park_file'):
            self.park_pending = False
            self.save_park_match(timestamp, xyz, lidar_rotation)
        label = 'belum_diketahui'
        if self.terrain is not None:
            labels, origin, res = self.terrain
            col, row = math.floor((x-origin[0])/res), math.floor((y-origin[1])/res)
            if 0 <= row < labels.shape[0] and 0 <= col < labels.shape[1]:
                label = ('belum_diketahui', 'indikasi_datar', 'variasi_tinggi')[labels[row, col]]
        self.surface.publish(String(data=label))


def main():
    rclpy.init()
    node = NavigationPose()
    try:
        # A malformed DDS sample can make Humble's Python take_subscription
        # conversion raise before a callback is entered.  Let localization
        # survive that one sample and wait for the next valid LiDAR/GLIM
        # message; without this guard the node exits and Nav2 loses map->base.
        while rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=.20)
            except RuntimeError as error:
                if 'Unable to convert call argument' not in str(error):
                    raise
                node.get_logger().warning(
                    'Pesan ROS tidak dapat dikonversi; dilewati, menunggu sampel berikutnya.',
                    throttle_duration_sec=2.0)
                time.sleep(.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
