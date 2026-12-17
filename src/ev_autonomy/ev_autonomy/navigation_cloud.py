"""Publish direct MID360 returns and confirmed markings for navigation."""

from collections import deque
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .recorded_route import recorded_occupancy


MARKING_NEIGHBOR_RADIUS_M = .15
MARKING_MIN_NEIGHBORS = 3  # Includes the return being checked.
MARKING_MATCH_RADIUS_M = .12
MARKING_TF_WAIT_S = .35
MARKING_MAX_SCAN_AGE_S = .40
CLEARING_HEIGHT_MARGIN_M = .01
XYZ_FIELDS = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate('xyz')]


# Survey of the straight section from the 20:28 SGLC trial in Manual V2.
# Coordinates and heights are in map. Outside the measured strip retain all returns.
SGLC_RAMP_ORIGIN = np.array([43.30, -46.90])
SGLC_RAMP_AXIS = np.array([-.94764379, .31932937])
SGLC_RAMP_SIDE = np.array([-.31932937, -.94764379])


def sglc_ramp_surface(points, occupancy=None, geometry=None):
    delta = points[:, :2] - SGLC_RAMP_ORIGIN
    along = delta @ SGLC_RAMP_AXIS
    across = delta @ SGLC_RAMP_SIDE
    expected_height = .089587525 * along - .188314781
    residual = points[:, 2] - expected_height
    half_width = .56 if occupancy is not None else .28
    inside = (along >= 3.33) & (along <= 6.07) & (np.abs(across) < half_width)
    if occupancy is not None:
        indices = np.flatnonzero(inside)
        col, row = np.floor((points[indices, :2] - geometry[3:]) / geometry[2]).astype(int).T
        valid = (col >= 0) & (col < occupancy.shape[1]) & (row >= 0) & (row < occupancy.shape[0])
        inside[indices] = False
        inside[indices[valid]] = occupancy[row[valid], col[valid]] == 0
    # The planar localization frame can put the same ramp lower in Z.
    # The 20:49 trial measured a 13–14 cm shift. Only fit in that band
    # with a small tolerance and require multiple longitudinal slices.
    samples = inside & (residual >= -.16) & (residual <= -.11)
    bins = np.floor(along[samples] / .15).astype(int)
    heights = residual[samples]
    supported = []
    for index in np.unique(bins):
        values = heights[bins == index]
        if len(values) >= 4:
            low = np.percentile(values, 20)
            floor = values[np.abs(values - low) <= .012]
            if len(floor) >= 4:
                supported.append((index, np.median(floor)))
    offset = 0.
    if len(supported) >= 3:
        locations, levels = np.asarray(supported).T
        if np.ptp(locations) >= 2 and np.ptp(levels) <= .025:
            offset = float(np.median(levels))
    return inside & (np.abs(residual - offset) <= .025)


def point_records(message):
    fields = {field.name: field for field in message.fields}
    xyz = [fields.get(axis) for axis in ('x', 'y', 'z')]
    step = message.point_step
    if any(field is None or field.datatype != PointField.FLOAT32 or field.count != 1
           or field.offset + 4 > step for field in xyz):
        raise ValueError('Expected x, y, z as float32 fields')
    shape = (message.height, message.width)
    strides = (message.row_step, step)
    if message.row_step < message.width * step or len(message.data) < message.height * message.row_step:
        raise ValueError('Invalid point cloud dimensions')
    fmt = '>f4' if message.is_bigendian else '<f4'
    layout = np.dtype(dict(names=['x', 'y', 'z'], formats=[fmt] * 3,
                           offsets=[field.offset for field in xyz], itemsize=step))
    return np.ndarray(shape, dtype=layout, buffer=message.data, strides=strides)


def select_returns(message, mask):
    step = message.point_step
    width = int(mask.sum())
    raw = np.ndarray((message.height, message.width), dtype=f'V{step}',
                     buffer=message.data, strides=(message.row_step, step))
    return PointCloud2(
        header=message.header, height=1, width=width, fields=message.fields,
        is_bigendian=message.is_bigendian, point_step=step, row_step=width * step,
        data=raw[mask.reshape(raw.shape)].tobytes(), is_dense=True,
    )


def valid_return_mask(points):
    x, y, z = (points[axis] for axis in 'xyz')
    return np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & ((x != 0.) | (y != 0.) | (z != 0.))


def within_range(points, limit):
    x, y, z = (points[axis] for axis in 'xyz')
    return x * x + y * y + z * z <= limit * limit


def clearing_cloud(header, points, valid):
    # Nav2 uses the original beam endpoints. Only XYZ is needed for ray tracing.
    width = int(np.count_nonzero(valid))
    xyz = np.empty((width, 3), dtype='<f4')
    for i, axis in enumerate('xyz'):
        xyz[:, i] = points[axis][valid]
    return PointCloud2(header=header, height=1, width=width, fields=XYZ_FIELDS,
                       is_bigendian=False, point_step=12, row_step=12 * width,
                       data=xyz.tobytes(), is_dense=True)


def clearing_height_mask(points, valid, mount, minimum, maximum):
    q, t = mount.rotation, mount.translation
    zx, zy, zz = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()[2]
    x, y, z = (points[axis].astype(np.float64) for axis in 'xyz')
    height = zx * x + zy * y + zz * z + t.z
    return valid & (height >= minimum - CLEARING_HEIGHT_MARGIN_M) & (height <= maximum + CLEARING_HEIGHT_MARGIN_M)


def clustered_returns(points):
    """Select returns supported by distinct nearby positions on the costmap plane."""
    xy, inverse = np.unique(points[:, :2], axis=0, return_inverse=True)
    if len(xy) < MARKING_MIN_NEIGHBORS:
        return np.zeros(len(points), dtype=bool)
    distances, _ = cKDTree(xy).query(
        xy, k=[MARKING_MIN_NEIGHBORS], distance_upper_bound=MARKING_NEIGHBOR_RADIUS_M)
    return np.isfinite(distances[:, 0])[inverse.ravel()]


def confirmed_returns(points, previous):
    """Require spatial support in the overlapping portions of both scans."""
    distances, _ = cKDTree(points).query(previous, distance_upper_bound=MARKING_MATCH_RADIUS_M)
    overlap = previous[np.isfinite(distances)]
    support = overlap[clustered_returns(overlap)]
    distances, _ = cKDTree(support).query(points, distance_upper_bound=MARKING_MATCH_RADIUS_M)
    matched = np.flatnonzero(np.isfinite(distances))
    return matched[clustered_returns(points[matched])]


class NavigationCloud(Node):
    def __init__(self):
        super().__init__('navigation_cloud')
        self.output = self.create_publisher(
            PointCloud2, '/navigation/lidar_returns', qos_profile_sensor_data)
        self.clearing = self.create_publisher(
            PointCloud2, '/navigation/lidar_clearing', qos_profile_sensor_data)
        self.marking = self.create_publisher(
            PointCloud2, '/navigation/confirmed_obstacles', qos_profile_sensor_data)
        self.scan_stamp = self.create_publisher(Header, '/navigation/lidar_stamp', qos_profile_sensor_data)
        self.minimum_height = self.declare_parameter('marking_min_height', .14).value
        # Returns above 1.5 m are overhead structure or foliage for this
        # wheelchair setup and must not enter the live obstacle stream.
        self.maximum_height = self.declare_parameter('marking_max_height', 1.5).value
        self.filter_sglc_ramp_surface = self.declare_parameter('filter_sglc_ramp_surface', False).value
        ramp_map = self.declare_parameter('sglc_ramp_map', '').value
        self.ramp_grid = self.ramp_geometry = None
        if self.filter_sglc_ramp_surface and ramp_map:
            self.ramp_grid, self.ramp_geometry, _ = recorded_occupancy(ramp_map)
        self.ramp_scans = deque(maxlen=4)
        self.marking_range = self.declare_parameter('marking_range', 4.0).value
        self.clearing_height_prefilter = self.declare_parameter('clearing_height_prefilter', False).value
        self.clearing_minimum = self.declare_parameter('clearing_min_height', .14).value
        self.clearing_maximum = self.declare_parameter('clearing_max_height', 1.5).value
        if not (np.isfinite(self.clearing_minimum) and np.isfinite(self.clearing_maximum)
                and self.clearing_minimum <= self.clearing_maximum):
            raise ValueError('Invalid clearing height bounds')
        # STOP and marking use nearby returns. Clearing also needs distant
        # endpoints, because those beams can clear nearby cells along the ray.
        self.input_range = self.declare_parameter('input_range', 6.0).value
        if not np.isfinite(self.input_range) or self.input_range <= 0.:
            raise ValueError('input_range must be a positive finite distance')
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pending = deque(maxlen=4)
        self.previous = None
        self.create_timer(.025, self.publish_confirmed)
        # Collision checks need the newest scan when callbacks fall behind.
        self.create_subscription(
            PointCloud2, '/livox/lidar', self.receive,
            QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability))

    def receive(self, message):
        try:
            if message.header.frame_id != 'livox_frame':
                raise ValueError('Expected the MID360 point cloud in livox_frame')
            points = point_records(message)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)
            return
        valid = valid_return_mask(points)
        if not valid.any():
            self.get_logger().warning('MID360 cloud has no valid returns', throttle_duration_sec=2.)
            return
        self.scan_stamp.publish(message.header)
        nearby = valid & within_range(points, self.input_range)
        if nearby.any():
            filtered = select_returns(message, nearby)
            self.output.publish(filtered)
            self.pending.append(filtered)
        if self.clearing.get_subscription_count():
            selected = self.select_clearing_returns(message.header.frame_id, points, valid)
            self.clearing.publish(clearing_cloud(message.header, points, selected))

    def select_clearing_returns(self, frame, points, valid):
        if not self.clearing_height_prefilter:
            return valid
        try:
            mount = self.tf.lookup_transform('base_link', frame, Time())
            # With a rigid mount and planar navigation TF, both costmap
            # frames have exactly the same height axis and origin height.
            if mount.header.stamp.sec or mount.header.stamp.nanosec:
                return valid
            for target, source in (('odom', 'base_link'), ('map', 'odom')):
                tf = self.tf.lookup_transform(target, source, Time()).transform
                if tf.translation.z != 0. or tf.rotation.x != 0. or tf.rotation.y != 0.:
                    return valid
            selected = clearing_height_mask(points, valid, mount.transform,
                                            self.clearing_minimum, self.clearing_maximum)
        except (TransformException, ValueError):
            return valid
        return selected if selected.any() else valid

    def publish_confirmed(self):
        if not self.pending:
            return
        cloud = self.pending[0]
        timestamp = Time.from_msg(cloud.header.stamp)
        age = (self.get_clock().now() - timestamp).nanoseconds * 1e-9
        if not -.05 <= age < MARKING_MAX_SCAN_AGE_S:
            self.pending.popleft()
            return
        try:
            transform = self.tf.lookup_transform('odom', cloud.header.frame_id, timestamp)
        except TransformException:
            # Localization publishes odom slightly after the scan. Never hold
            # up the direct collision-monitor stream while waiting for TF.
            if age >= MARKING_TF_WAIT_S:
                self.pending.popleft()
                self.previous = None
                self.get_logger().warning(
                    'Dropping costmap marking scan without timestamped odom TF',
                    throttle_duration_sec=2.)
            return
        map_from_odom = None
        if self.filter_sglc_ramp_surface:
            try:
                map_from_odom = self.tf.lookup_transform('map', 'odom', timestamp).transform
            except TransformException:
                if age < MARKING_TF_WAIT_S:
                    return
        self.pending.popleft()
        records = point_records(cloud)
        xyz = np.column_stack([records[axis].ravel() for axis in 'xyz'])
        q, t = transform.transform.rotation, transform.transform.translation
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        # Reject by height using only the Z row of the rotation. Compute the
        # full 3D positions only for returns that can mark the costmap.
        zx, zy, zz = rotation.as_matrix()[2]
        x, y, z = xyz.astype(np.float64, copy=False).T
        height = zx * x + zy * y + zz * z + t.z
        candidates = np.flatnonzero(
            (height >= self.minimum_height) & (height <= self.maximum_height)
            & (np.einsum('ij,ij->i', xyz, xyz) <= self.marking_range**2))
        hits = rotation.apply(xyz[candidates]) + [t.x, t.y, t.z]
        clustered = clustered_returns(hits)
        hits, candidates = hits[clustered], candidates[clustered]
        previous = self.previous
        self.previous = timestamp, hits
        if (previous is None or not len(hits) or not len(previous[1])
                or not 0. < (timestamp - previous[0]).nanoseconds * 1e-9 <= .25):
            return
        # Confirm in odom coordinates so driving and turning do not shift a
        # stationary object between the two scans. Keep original sensor data.
        selected = np.zeros(cloud.width, dtype=bool)
        confirmed = confirmed_returns(hits, previous[1])
        indices = candidates[confirmed]
        if map_from_odom is not None and len(indices):
            try:
                q, t = map_from_odom.rotation, map_from_odom.translation
                in_map = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(hits)
                in_map += [t.x, t.y, t.z]
                while self.ramp_scans and not (
                        0. < (timestamp - self.ramp_scans[0][0]).nanoseconds * 1e-9 <= .35):
                    self.ramp_scans.popleft()
                self.ramp_scans.append((timestamp, in_map))
                recent = np.concatenate([points for _, points in self.ramp_scans])
                surface = sglc_ramp_surface(recent, self.ramp_grid, self.ramp_geometry)[-len(hits):][confirmed]
                if surface.any():
                    self.get_logger().info(
                        f'SGLC: {surface.sum()} pantulan permukaan dipisahkan dari penandaan Nav2.',
                        throttle_duration_sec=2.)
                    indices = indices[~surface]
            except ValueError:
                pass  # Preserve markings if the map rotation is invalid.
        selected[indices] = True
        if selected.any():
            self.marking.publish(select_returns(cloud, selected))


def main():
    rclpy.init()
    node = NavigationCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
