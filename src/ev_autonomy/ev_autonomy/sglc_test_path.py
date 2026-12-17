"""Publish the audited SGLC test route as an RViz path."""

from hashlib import sha256
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .recorded_route import sglc_route_file


def main():
    rclpy.init()
    node = Node('sglc_test_path')
    try:
        route = node.declare_parameter('route', '').value
        folder = Path(node.declare_parameter('map_directory', '').value)
        config = sglc_route_file(Path(get_package_share_directory('ev_autonomy')) / 'config', route)
        document = json.loads(config.read_text())
        for asset, checksum in (('map.pgm', 'map_pgm_sha256'), ('map.yaml', 'map_yaml_sha256')):
            if sha256((folder / asset).read_bytes()).hexdigest() != document[checksum]:
                raise ValueError(f'Rute uji SGLC berasal dari peta Manual V2 yang berbeda ({asset})')
        selected_key = 'naik-dteti' if route == 'ke-sglc' else route
        selected = document['routes'][selected_key]
        path = RosPath()
        path.header.frame_id = document['frame_id']
        path.header.stamp = node.get_clock().now().to_msg()
        for x, y, yaw in selected['poses']:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(pose)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = node.create_publisher(RosPath, '/navigation/sglc_test_path', qos)
        publisher.publish(path)
        node.get_logger().info(f"{selected['label']}, {selected['distance_m']:.2f} m, {len(path.poses)} pose")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
