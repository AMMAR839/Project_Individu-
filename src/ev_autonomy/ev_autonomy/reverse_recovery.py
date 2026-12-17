"""Route straight Nav2 recovery commands through a rear collision monitor."""

import math
from time import monotonic

from geometry_msgs.msg import Twist
from nav2_msgs.msg import Costmap
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from .navigation_cloud import point_records
from .recorded_route import footprint_is_free


CONTROLLER_VELOCITY = '/navigation/controller_velocity'
RECOVERY_VELOCITY = '/navigation/recovery_velocity'
CHECKED_VELOCITY = '/navigation/collision_checked'
FRONT_CHECKED = '/navigation/front_checked'
REVERSE_REQUEST = '/navigation/reverse_recovery_request'
REVERSE_CHECKED = '/navigation/reverse_recovery_checked'
SCAN_TOPIC = '/navigation/lidar_returns'
BACKUP_SPEED = .08
BACKUP_DISTANCE = .45
BACKUP_CLEARANCE = .10
REAR_BOUNDS = [-1.50, -.48, 1.175, .48]


def monitor_parameters(normal):
    """Keep the normal monitor and add independent coverage for backing up."""
    front = {**normal, 'cmd_vel_out_topic': FRONT_CHECKED}
    x0, y0, x1, y1 = REAR_BOUNDS
    rear = {**normal, 'cmd_vel_in_topic': REVERSE_REQUEST,
            'cmd_vel_out_topic': REVERSE_CHECKED}
    rear['polygons'] = ['WheelchairStop', 'WheelchairApproach']
    rear['WheelchairStop'] = {
        **normal['WheelchairStop'], 'polygon_pub_topic': '/navigation/reverse_stop_zone',
        'points': [x1, y1, x1, y0, x0, y0, x0, y1], 'max_points': 0,
    }
    rear['WheelchairApproach'] = {
        **normal['WheelchairApproach'], 'polygon_pub_topic': '/navigation/reverse_approach_footprint',
    }
    return front, rear


def pure_backup(command):
    # BackUp's speed field is float32 while Twist uses float64.
    return (-BACKUP_SPEED - 1.e-6 <= command.linear.x < 0. and all(value == 0. for value in (
        command.linear.y, command.linear.z, command.angular.x,
        command.angular.y, command.angular.z)))


def rear_observed(points, origin):
    """Require rear-facing rays spanning the width of the projected rear sweep."""
    rear_edge = -.26 - BACKUP_DISTANCE - BACKUP_CLEARANCE
    if origin[0] <= rear_edge:
        return False
    beyond = points[np.isfinite(points).all(axis=1) & (points[:, 0] < rear_edge)]
    ratio = (rear_edge - origin[0]) / (beyond[:, 0] - origin[0])
    crossings = origin[1:] + ratio[:, None] * (beyond[:, 1:] - origin[1:])
    band = crossings[(crossings[:, 1] >= .12) & (crossings[:, 1] <= .50), 0]
    counts, _ = np.histogram(band, bins=np.linspace(-.33, .33, 7))
    return bool(np.all(counts > 0))


class ReverseRecovery(Node):
    def __init__(self):
        super().__init__('reverse_recovery_guard')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.scan = self.costmap = self.backup = None
        self.last_recovery_command = None
        self.front_command = self.create_publisher(Twist, CONTROLLER_VELOCITY, 1)
        self.rear_command = self.create_publisher(Twist, REVERSE_REQUEST, 1)
        self.output = self.create_publisher(Twist, CHECKED_VELOCITY, 1)
        self.create_subscription(PointCloud2, SCAN_TOPIC, self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(Costmap, '/local_costmap/costmap_raw', self.receive_costmap,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, RECOVERY_VELOCITY, self.receive_recovery, 1)
        self.create_subscription(Twist, FRONT_CHECKED, self.checked_front, 1)
        self.create_subscription(Twist, REVERSE_CHECKED, self.checked_rear, 1)
        self.create_timer(.05, self.watchdog)

    def fresh(self, stamp, limit):
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9
        return -.05 <= age <= limit and (stamp.sec != 0 or stamp.nanosec != 0)

    def receive_scan(self, msg):
        self.scan = msg

    def receive_costmap(self, msg):
        self.costmap = msg

    def recovery_source_matches(self):
        # Humble creates a cmd_vel publisher per behavior plugin.
        publishers = self.get_publishers_info_by_topic(RECOVERY_VELOCITY)
        return bool(publishers) and all(info.node_name == 'behavior_server' and
                                        info.node_namespace == '/' for info in publishers)

    def rear_clear(self):
        scan, grid = self.scan, self.costmap
        if (scan is None or grid is None or not self.fresh(scan.header.stamp, .35)
                or not self.fresh(grid.header.stamp, .65) or grid.header.frame_id != 'odom'
                or self.count_publishers(SCAN_TOPIC) != 1
                or self.count_publishers('/local_costmap/costmap_raw') != 1):
            self.get_logger().debug('Reverse needs one fresh scan and local costmap.',
                                    throttle_duration_sec=2.)
            return False
        try:
            pose = self.tf.lookup_transform('odom', 'base_link', Time())
            if not self.fresh(pose.header.stamp, .35):
                self.get_logger().debug('Reverse needs a fresh odom-to-base transform.',
                                        throttle_duration_sec=2.)
                return False
            pose_r = pose.transform.rotation
            yaw = Rotation.from_quat([pose_r.x, pose_r.y, pose_r.z, pose_r.w]).as_euler('xyz')[2]
            position = pose.transform.translation
            m = grid.metadata
            if not (math.isfinite(m.resolution) and m.resolution > 0.
                    and abs(m.origin.orientation.w) > .99999):
                return False
            # A straight reverse sweep is the chair rectangle extended at the rear.
            swept = np.array([[-.26 - BACKUP_DISTANCE - BACKUP_CLEARANCE, -.33], [.875, .33]])
            cells = np.asarray(grid.data, dtype=np.uint8).reshape(m.size_y, m.size_x)
            obstacle = cells >= 253
            origin = np.array([m.origin.position.x, m.origin.position.y])
            xy = np.array([position.x, position.y])
            if not np.isfinite([*origin, *xy]).all() or not footprint_is_free(
                    obstacle, origin, m.resolution, xy, yaw, swept):
                self.get_logger().debug('Reverse sweep touches occupied or unknown costmap cells.',
                                        throttle_duration_sec=2.)
                return False
            trans = self.tf.lookup_transform('base_link', scan.header.frame_id,
                                             Time.from_msg(scan.header.stamp)).transform
            raw = point_records(scan)
            points = np.column_stack([raw[axis].ravel() for axis in ('x', 'y', 'z')])
            r, t = trans.rotation, trans.translation
            sensor = np.array([t.x, t.y, t.z])
            points = Rotation.from_quat([r.x, r.y, r.z, r.w]).apply(points) + sensor
            observed = rear_observed(points, sensor)
            if not observed:
                self.get_logger().debug('Rear scan does not cover the reverse sweep width.',
                                        throttle_duration_sec=2.)
            return observed
        except (TransformException, ValueError, OverflowError) as error:
            self.get_logger().debug(f'Reverse sensor geometry unavailable: {error}',
                                    throttle_duration_sec=2.)
            return False

    def receive_recovery(self, command):
        if not pure_backup(command):
            self.backup = None
            self.last_recovery_command = None
            self.front_command.publish(command if command.linear.x >= 0. else Twist())
            return
        # Any nonzero command on the reverse channel comes through this guard.
        self.backup = monotonic()
        self.last_recovery_command = command
        monitors = self.count_publishers(REVERSE_CHECKED)
        if not self.recovery_source_matches() or monitors != 1:
            self.output.publish(Twist())
            self.get_logger().info('Kanal recovery atau monitor mundur belum terverifikasi.',
                                    throttle_duration_sec=2.)
            return
        if not self.rear_clear():
            self.output.publish(Twist())
            self.get_logger().info('Pemulihan mundur menunggu ruang belakang terverifikasi.',
                                    throttle_duration_sec=2.)
            return
        self.rear_command.publish(command)

    def checked_front(self, command):
        if self.backup is None and self.count_publishers(FRONT_CHECKED) == 1:
            self.output.publish(command)

    def checked_rear(self, command):
        if self.backup is None or monotonic() - self.backup >= .18:
            return
        if (pure_backup(command) and self.last_recovery_command is not None
                and command.linear.x >= self.last_recovery_command.linear.x
                and self.recovery_source_matches()
                and self.count_publishers(REVERSE_CHECKED) == 1 and self.rear_clear()):
            self.output.publish(command)
        else:
            self.output.publish(Twist())

    def watchdog(self):
        if self.backup is not None and monotonic() - self.backup >= .18:
            self.backup = None
            self.last_recovery_command = None
            self.output.publish(Twist())


def main():
    rclpy.init()
    node = ReverseRecovery()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
