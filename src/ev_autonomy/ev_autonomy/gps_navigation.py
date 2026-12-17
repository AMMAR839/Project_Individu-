"""Anchor continuous, earth-aligned local odometry to Manual V2 with GPS."""

from collections import deque
import math
from pathlib import Path

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import yaml

from .gps_alignment import GpsAlignment
from .navigation_pose import pose_values, transform


LOCAL_ODOM = '/navigation/local_odometry_enu'
GPS_POSE = '/navigation/validated_gps_pose'
LOCALIZATION_STATUS = '/navigation/localization_status'
# Match the route's 30 cm tolerance for accepting a planned start pose.
MAX_XY_ERROR_M = .30
MAX_FIX_AGE_S = 1.5
MAX_ODOM_AGE_S = .25
MAX_SAMPLE_SKEW_S = .10


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def horizontal_error(covariance):
    """95% ellipse major radius for an approximately Gaussian measurement."""
    if not np.isfinite(covariance).all() or not np.allclose(covariance, covariance.T):
        return math.inf
    errors = np.linalg.eigvalsh(covariance)
    return 2.45 * math.sqrt(errors[-1]) if errors[0] > 0. else math.inf


class GpsNavigation(Node):
    def __init__(self):
        super().__init__('navigation_pose')
        folder = Path(self.declare_parameter('map_directory', '').value)
        alignment_path = self.declare_parameter('gps_alignment', '').value
        self.alignment = GpsAlignment.load(alignment_path, folder / 'reference_trajectory.txt')
        profile = yaml.safe_load((folder / 'location.yaml').read_text())
        self.map_shift = np.asarray(profile['map_from_saved_map_translation'][:2])
        matrix = np.asarray(self.alignment.rotation).T
        if (matrix.shape != (2, 2) or not np.allclose(matrix @ matrix.T, np.eye(2))
                or not np.isclose(np.linalg.det(matrix), 1.)):
            raise ValueError('GPS alignment must use a planar rotation')
        self.enu_to_map = Rotation.from_rotvec([0., 0., math.atan2(matrix[1, 0], matrix[0, 0])])
        self.antenna = np.asarray(yaml.safe_load(self.declare_parameter(
            'gps_antenna_offset_xy', '[]').value), dtype=float)
        if self.antenna.shape not in ((0,), (2,)) or not np.isfinite(self.antenna).all():
            raise ValueError('Expected GPS antenna x/y offset from base_link in metres')
        self.history = deque(maxlen=150)
        self.samples = deque(maxlen=3)
        self.pending = None
        self.offset = self.last_fix = self.last_odom = self.state = None
        self.gps_state = 'WAITING_FOR_GPS_FIX'
        self.tf = TransformBroadcaster(self)
        self.fixed = StaticTransformBroadcaster(self)
        mount = self.declare_parameter('mount_translation', [-.20, 0., 1.53]).value
        rpy = self.declare_parameter('mount_rpy_deg', [0., 0., 0.]).value
        self.fixed.sendTransform(transform(
            self.get_clock().now().to_msg(), 'base_link', 'livox_frame', mount,
            Rotation.from_euler('xyz', rpy, degrees=True).as_quat()))
        self.status = self.create_publisher(
            String, LOCALIZATION_STATUS, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom = self.create_publisher(Odometry, '/navigation/odom', 5)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, GPS_POSE, 5)
        self.create_subscription(NavSatFix, '/gps/fix', self.receive_fix, qos_profile_sensor_data)
        self.create_subscription(Odometry, LOCAL_ODOM, self.receive_odom, qos_profile_sensor_data)
        self.create_timer(.1, self.check_health)
        self.check_health()

    def set_status(self, status):
        if status != self.state:
            self.state = status
            self.status.publish(String(data=status))
            self.get_logger().info(f'GPS localization {status}')

    def discard_fix(self, status):
        self.pending = self.last_fix = None
        self.samples.clear()
        self.gps_state = status
        self.set_status(status)

    def check_health(self):
        now = self.get_clock().now().nanoseconds / 1e9
        error = self.alignment.p95_residual_m
        if not 0. < error < MAX_XY_ERROR_M:
            status = 'GPS_MAP_ACCURACY'
        elif len(self.antenna) != 2:
            status = 'GPS_ANTENNA_OFFSET_REQUIRED'
        elif self.count_publishers('/gps/fix') != 1:
            status = 'WAITING_FOR_GPS_SOURCE'
        elif self.count_publishers(LOCAL_ODOM) != 1 or self.last_odom is None:
            status = 'WAITING_FOR_ENU_ODOMETRY'
        elif not 0. <= now - self.last_odom <= MAX_ODOM_AGE_S:
            status = 'ENU_ODOMETRY_STALE'
        elif self.last_fix is None:
            self.set_status(self.gps_state)
            return False
        elif not 0. <= now - self.last_fix <= MAX_FIX_AGE_S:
            status = 'GPS_FIX_STALE'
        else:
            self.set_status('GPS_TRACKING')
            return True
        if self.last_fix is not None:
            self.discard_fix(status)
        self.set_status(status)
        return False

    def receive_fix(self, msg):
        if not 0. < self.alignment.p95_residual_m < MAX_XY_ERROR_M or len(self.antenna) != 2:
            return
        if self.count_publishers('/gps/fix') != 1:
            self.discard_fix('WAITING_FOR_GPS_SOURCE')
            return
        now = self.get_clock().now().nanoseconds / 1e9
        stamp = stamp_seconds(msg.header.stamp)
        if (msg.header.frame_id != 'gps_antenna' or msg.status.status < 0
                or not 0. <= now - stamp <= MAX_FIX_AGE_S
                or not abs(msg.longitude) <= 180. or not abs(msg.latitude) <= 90.):
            self.discard_fix('WAITING_FOR_GPS_FIX')
            return
        covariance = np.asarray(msg.position_covariance).reshape(3, 3)[:2, :2]
        if (msg.position_covariance_type not in (2, 3)
                or self.alignment.p95_residual_m + horizontal_error(covariance) > MAX_XY_ERROR_M):
            self.discard_fix('GPS_FIX_ACCURACY')
            return
        xy = self.alignment.project([msg.longitude, msg.latitude])
        if not np.isfinite(xy).all() or not self.alignment.in_area(xy):
            self.discard_fix('GPS_OUTSIDE_MAP')
            return
        self.pending = stamp, xy + self.map_shift
        self.match_fix()

    def match_fix(self):
        if self.pending is None or not self.history or self.history[-1][0] < self.pending[0]:
            return
        stamp, point = self.pending
        self.pending = None
        time, position, yaw = min(self.history, key=lambda sample: abs(sample[0] - stamp))
        if abs(time - stamp) > MAX_SAMPLE_SKEW_S:
            self.discard_fix('GPS_ODOMETRY_TIMESTAMP_MISMATCH')
            return
        if self.samples and stamp <= self.samples[-1][0]:
            return
        if self.samples and stamp - self.samples[-1][0] > MAX_FIX_AGE_S:
            self.samples.clear()
        antenna = Rotation.from_rotvec([0., 0., yaw]).apply([*self.antenna, 0.])
        offset = point - self.enu_to_map.apply(position + antenna)[:2]
        if self.offset is not None and np.linalg.norm(offset - self.offset) > MAX_XY_ERROR_M:
            # Keep the accepted anchor so repeated shifted fixes cannot move the map.
            self.discard_fix('GPS_POSITION_JUMP')
            return
        self.samples.append((stamp, offset))
        candidate = np.median([value for _, value in self.samples], axis=0)
        if (len(self.samples) < self.samples.maxlen
                or any(np.linalg.norm(value - candidate) > MAX_XY_ERROR_M / 2.
                       for _, value in self.samples)):
            return
        self.offset = candidate if self.offset is None else self.offset + .2 * (candidate - self.offset)
        self.last_fix = stamp
        self.gps_state = 'WAITING_FOR_GPS_FIX'

    def receive_odom(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        stamp = stamp_seconds(msg.header.stamp)
        values = pose_values(msg)
        twist = msg.twist.twist
        if (self.count_publishers(LOCAL_ODOM) != 1 or msg.header.frame_id != 'local_enu'
                or msg.child_frame_id != 'base_link' or not 0. <= now - stamp <= MAX_ODOM_AGE_S
                or values is None or not np.isfinite([twist.linear.x, twist.linear.y, twist.angular.z]).all()
                or not 0. < msg.pose.covariance[35] <= .10**2):
            self.last_odom = None
            self.history.clear()
            self.discard_fix('ENU_ODOMETRY_INVALID')
            return
        if self.last_odom is not None and stamp <= self.last_odom:
            return
        position, rotation = values
        position[2] = 0.
        heading = rotation.apply([1., 0., 0.])
        yaw = math.atan2(heading[1], heading[0])
        if self.history:
            previous_stamp, previous_position, previous_yaw = self.history[-1]
            elapsed = stamp - previous_stamp
            if (np.linalg.norm(position - previous_position) > .08 + 2. * elapsed
                    or abs(math.remainder(yaw - previous_yaw, 2. * math.pi)) > .10 + elapsed):
                self.history.clear()
                self.last_odom = None
                self.discard_fix('ENU_ODOMETRY_JUMP')
                return
        local_rotation = Rotation.from_rotvec([0., 0., yaw])
        self.last_odom = stamp
        self.history.append((stamp, position, yaw))
        self.match_fix()
        if not self.check_health():
            return
        header_stamp = msg.header.stamp
        self.tf.sendTransform([
            transform(header_stamp, 'map', 'odom', [*self.offset, 0.], self.enu_to_map.as_quat()),
            transform(header_stamp, 'odom', 'base_link', position, local_rotation.as_quat()),
        ])
        msg.header.frame_id = 'odom'
        msg.pose.pose.position.z = 0.
        _, _, z, w = local_rotation.as_quat()
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = float(z), float(w)
        msg.pose.pose.orientation.x = msg.pose.pose.orientation.y = 0.
        self.odom.publish(msg)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp, pose.header.frame_id = header_stamp, 'map'
        x, y = self.enu_to_map.apply(position)[:2] + self.offset
        q = (self.enu_to_map * local_rotation).as_quat()
        pose.pose.pose.position.x, pose.pose.pose.position.y = float(x), float(y)
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = float(q[2]), float(q[3])
        pose.pose.covariance[0] = pose.pose.covariance[7] = (MAX_XY_ERROR_M / 2.45)**2
        pose.pose.covariance[35] = msg.pose.covariance[35]
        self.pose.publish(pose)


def main():
    rclpy.init()
    node = GpsNavigation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
