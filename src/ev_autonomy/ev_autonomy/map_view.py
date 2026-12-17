"""Publish DTETI reference assets and selected goal; never publishes motor commands."""
from concurrent.futures import Future
import math
import json
from pathlib import Path
from threading import Thread

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Path as PosePath
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .map_assets import file_sha256, read_pcd, read_occupancy
from .gps_alignment import GpsAlignment, GpsTrack
from .campus_destinations import load_catalog


class MapView(Node):
    def __init__(self):
        super().__init__('dteti_map_view')
        default = str(Path(get_package_share_directory('ev_autonomy'))/'maps/dteti')
        folder = Path(self.declare_parameter('map_directory', default).value)
        for name, digest in json.loads((folder/'checksums.json').read_text()).items():
            if file_sha256(folder / name) != digest:
                raise ValueError('DTETI asset checksum mismatch: '+name)
        profile = yaml.safe_load((folder/'location.yaml').read_text())
        saved_frame = profile['saved_map_frame']
        # Use the checksum-verified image paired with the displayed PCD. Goal
        # selection need not race a separate node's transient-local map delivery.
        self.grid, self.grid_info = read_occupancy(folder)
        trajectory = np.loadtxt(folder/'reference_trajectory.txt', ndmin=2)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cloud_pub = self.create_publisher(PointCloud2, '/dteti/map_points', qos)
        self.path_pub = self.create_publisher(PosePath, '/dteti/reference_trajectory', qos)
        catalog = self.declare_parameter('campus_catalog', '').value
        if catalog:
            goals = self.declare_parameter('campus_goals', '').value
            try:
                buildings = load_catalog(catalog, folder / self.grid_info['image'],
                                         self.grid, self.grid_info, goals)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.get_logger().warning(f'Label tujuan kampus tidak dimuat: {exc}')
            else:
                self.campus_pub = self.create_publisher(MarkerArray, '/navigation/campus_destinations', qos)
                self.campus_pub.publish(campus_markers(buildings))
        if self.declare_parameter('select_goals', True).value:
            self.goal_pub = self.create_publisher(PoseStamped, '/dteti/selected_goal', qos)
            self.create_subscription(PoseStamped, '/goal_pose', self.select_goal, 1)
        self.cloud_file = folder / 'map.pcd'
        self.cloud_max_points = int(profile.get('preview_cloud_max_points', 0))
        if self.cloud_max_points < 0:
            raise ValueError('preview_cloud_max_points must be nonnegative')
        self.cloud_load = None
        self.path = PosePath()
        self.path.header.frame_id = saved_frame
        for row in trajectory:
            pose = PoseStamped(); pose.header.frame_id = saved_frame
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, row[1:4])
            q = pose.pose.orientation
            q.x, q.y, q.z, q.w = map(float, row[4:8])
            self.path.poses.append(pose)
        # Register a meaningful historical reference frame for RViz, not a
        # fictitious map->odom/base_link transform or a live robot position.
        self.static_tf = StaticTransformBroadcaster(self)
        reference = TransformStamped()
        reference.header.frame_id = saved_frame
        reference.header.stamp = self.get_clock().now().to_msg()
        reference.child_frame_id = 'dteti_recording_start'
        t = reference.transform.translation
        t.x,t.y,t.z = map(float, trajectory[0,1:4])
        reference.transform.rotation = self.path.poses[0].pose.orientation
        floor_frame = TransformStamped()
        floor_frame.header.frame_id = 'map'
        floor_frame.header.stamp = reference.header.stamp
        floor_frame.child_frame_id = saved_frame
        t = floor_frame.transform.translation
        t.x,t.y,t.z = map(float, profile['map_from_saved_map_translation'])
        floor_frame.transform.rotation.w = 1.
        self.static_tf.sendTransform([floor_frame, reference])
        self.map_translation = profile['map_from_saved_map_translation']
        with_lidar_pose = self.declare_parameter('with_localization', False).value
        with_gps_pose = self.declare_parameter('with_gps_pose', False).value
        if with_lidar_pose:
            guarded = self.declare_parameter('validated_pose', False).value
            self.seed_pub = self.create_publisher(
                PoseWithCovarianceStamped, '/dteti_localization/initialpose', 1)
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.seed_localization, 1)
            self.operator_seed = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
            self.create_service(Trigger, '/navigation/seed_recording_start', self.seed_recording_start)
        if with_lidar_pose or with_gps_pose:
            self.position_pub = self.create_publisher(Marker, '/dteti_localization/current_pose', 1)
            if with_gps_pose:
                pose_topic = '/navigation/validated_gps_pose'
            else:
                pose_topic = ('/navigation/validated_lidar_pose' if guarded
                              else '/dteti_localization/pcl_pose')
            self.create_subscription(
                PoseWithCovarianceStamped, pose_topic, self.show_current_pose, 5)
            self.start_pub = self.create_publisher(PoseStamped, '/navigation/recording_start', qos)
            self.start_pub.publish(self.path.poses[0])
            alignment_path = self.declare_parameter('gps_alignment', '').value
            if alignment_path:
                alignment = GpsAlignment.load(alignment_path, folder/'reference_trajectory.txt')
                self.gps_pub = self.create_publisher(Marker, '/navigation/gps_hint', 5)
                self.gps_track = GpsTrack(alignment)
                self.gps_xy = self.create_publisher(PointStamped, '/navigation/gps_position_xy', 5)
                self.create_subscription(
                    NavSatFix, '/gps/fix', self.show_gps_hint, qos_profile_sensor_data)
        # The map and reference route are immutable, and the publishers are
        # transient-local for RViz sessions started after the map.
        self.path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path)
        self.cloud_timer = self.create_timer(.5, self.publish_reference_cloud)
        self.get_logger().info('DTETI reference map loaded. Goal selection only; no CAN or navigation execution.')

    def publish_reference_cloud(self):
        # RViz normally shows the 2D map. Parse the large optional PCD only
        # when requested, without blocking initial pose handling.
        if self.cloud_load is None:
            if not self.cloud_pub.get_subscription_count():
                return
            future = self.cloud_load = Future()

            def load():
                try:
                    xyz = read_pcd(self.cloud_file)
                    if self.cloud_max_points:
                        step = max(1, (len(xyz) + self.cloud_max_points - 1) // self.cloud_max_points)
                        xyz = xyz[::step]
                    xyz = xyz.astype('<f4', copy=False)
                    future.set_result((len(xyz), xyz.tobytes()))
                except Exception as error:
                    future.set_exception(error)

            Thread(target=load, name='reference_cloud_loader', daemon=True).start()
            return
        if not self.cloud_load.done():
            return
        self.cloud_timer.cancel()
        try:
            count, payload = self.cloud_load.result()
        except Exception as error:
            self.get_logger().error(f'Could not load the optional 3D reference map: {error}')
            return
        finally:
            self.cloud_load = None
        cloud = PointCloud2(height=1, width=count, is_bigendian=False,
            is_dense=True, point_step=12, row_step=12*count, data=payload,
            fields=[PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1)
                    for i,n in enumerate(('x','y','z'))])
        cloud.header.frame_id = self.path.header.frame_id
        cloud.header.stamp = self.get_clock().now().to_msg()
        self.cloud_pub.publish(cloud)

    @staticmethod
    def is_map_pose(header, pose):
        p, q = pose.position, pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        norm = math.hypot(q.x, q.y, q.z, q.w)
        return header.frame_id == 'map' and all(map(math.isfinite, values)) and .99 <= norm <= 1.01

    @staticmethod
    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))

    def seed_recording_start(self, _, response):
        if not self.seed_pub.get_subscription_count():
            response.message = 'Localizer has not subscribed yet'
            return response
        reference = self.path.poses[0].pose
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        # Use the same seed path as RViz, including invalidation of the old goal.
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x = reference.position.x + self.map_translation[0]
        p.y = reference.position.y + self.map_translation[1]
        yaw = self.yaw(reference.orientation)
        q.z, q.w = math.sin(yaw/2), math.cos(yaw/2)
        self.operator_seed.publish(msg)
        response.success = True
        response.message = 'Recording-start estimate sent; wait for TRACKING and check the physical landmark'
        return response

    def seed_localization(self, msg):
        pose = msg.pose.pose
        if not self.is_map_pose(msg.header, pose):
            self.get_logger().warning('Initial pose rejected: select a finite pose in the map frame.')
            return

        # RViz supplies ground-plane XY and yaw. Use the nearby recorded sensor
        # pose as a starting estimate for its height, roll and pitch.
        pose.position.x -= self.map_translation[0]
        pose.position.y -= self.map_translation[1]
        reference = min(
            (item.pose for item in self.path.poses),
            key=lambda p: math.hypot(p.position.x - pose.position.x, p.position.y - pose.position.y))
        pose.position.z = reference.position.z
        q = reference.orientation
        half_turn = (self.yaw(pose.orientation) - self.yaw(q)) / 2
        cosine, sine = math.cos(half_turn), math.sin(half_turn)
        pose.orientation.x = cosine * q.x - sine * q.y
        pose.orientation.y = cosine * q.y + sine * q.x
        pose.orientation.z = cosine * q.z + sine * q.w
        pose.orientation.w = cosine * q.w - sine * q.z
        msg.header.frame_id = self.path.header.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        self.seed_pub.publish(msg)
        self.get_logger().info('Initial LiDAR pose sent. Waiting for a scan match.')

    def show_current_pose(self, msg):
        marker = Marker()
        marker.header = msg.header
        marker.ns = 'dteti_live_lidar'
        marker.type = Marker.ARROW
        marker.pose = msg.pose.pose
        marker.scale.x, marker.scale.y, marker.scale.z = 0.55, 0.14, 0.14
        marker.color.g, marker.color.b, marker.color.a = 0.75, 1.0, 1.0
        marker.lifetime.sec = 1
        self.position_pub.publish(marker)

    def show_gps_hint(self, msg):
        now = self.get_clock().now()
        seconds = now.nanoseconds * 1e-9
        single = self.count_publishers('/gps/fix') == 1
        xy = self.gps_track.update(msg, seconds, single)
        if xy is None:
            return
        position = PointStamped()
        position.header.frame_id = 'map'
        position.header.stamp = msg.header.stamp
        position.point.x, position.point.y = map(float, xy + self.map_translation[:2])
        self.gps_xy.publish(position)

        marker = Marker()
        marker.header = position.header
        marker.ns = 'gps_position'
        marker.type = Marker.SPHERE
        marker.pose.position.x = position.point.x
        marker.pose.position.y = position.point.y
        marker.pose.position.z = .15
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = marker.scale.z = .30
        marker.color.r, marker.color.g, marker.color.a = 1., .65, .9
        marker.lifetime.sec = 2
        self.gps_pub.publish(marker)

    def select_goal(self, msg):
        p = msg.pose.position
        if not self.is_map_pose(msg.header, msg.pose):
            self.get_logger().warning('Goal rejected: use map frame and a finite unit orientation.')
            return
        info = self.grid_info
        x = math.floor((p.x-info['origin'][0])/info['resolution'])
        y = math.floor((p.y-info['origin'][1])/info['resolution'])
        if (not 0 <= x < self.grid.shape[1] or not 0 <= y < self.grid.shape[0] or
                self.grid[y,x] != 254):
            self.get_logger().warning('Goal rejected: choose an observed free cell, not unknown/occupied space.')
            return
        self.goal_pub.publish(msg)
        self.get_logger().info('DTETI goal selected x=%.2f y=%.2f' % (p.x,p.y))


def campus_markers(buildings):
    markers = MarkerArray()
    for index, building in enumerate(buildings.values()):
        def marker(kind, namespace, color):
            m = Marker(id=index, ns=namespace, type=kind, action=Marker.ADD)
            m.header.frame_id = 'map'
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b, m.color.a = color
            markers.markers.append(m)
            return m

        outline = building.get('outline')
        if outline:
            line = marker(Marker.LINE_STRIP, 'Batas gedung OSM', (.11, .47, .77, .85))
            line.scale.x = .50
            line.points = [Point(x=x, y=y, z=.10) for x, y in outline]
        if building['label_xy']:
            name = marker(Marker.TEXT_VIEW_FACING, 'Nama departemen', (.04, .23, .41, 1.))
            name.pose.position.x, name.pose.position.y = building['label_xy']
            name.pose.position.z = .30
            name.scale.z = 3.
            name.text = building['label'].split(' (')[0]
        if 'goal' in building:
            x, y, heading = building['goal']
            arrow = marker(Marker.ARROW, 'Pintu dan arah berhenti', (.04, .62, .37, 1.))
            arrow.pose.position = Point(x=x, y=y, z=.20)
            arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 2., .65, .50
            door = marker(Marker.TEXT_VIEW_FACING, 'Titik berhenti', (.04, .37, .25, 1.))
            door.pose.position = Point(x=x + 1., y=y - 2., z=.35)
            door.scale.z = 1.8
            door.text = f'Pintu {building["label"].split(" (")[0]}'
    return markers


def main(args=None):
    rclpy.init(args=args)
    node = MapView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
