"""Publish fresh joystick demands and a separate enable heartbeat; no CAN access."""
import time
import signal
import math

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor

from .joystick_control import JoystickConfig, JoystickDemand


class JoystickManual(Node):
    def __init__(self):
        super().__init__('joystick_manual')
        descriptor = ParameterDescriptor(read_only=True)
        values = {name: self.declare_parameter(name, value, descriptor).value
                  for name, value in vars(JoystickConfig()).items()}
        self.demand = JoystickDemand(JoystickConfig(**values))
        self.joy_topic = self.declare_parameter('joy_topic', '/joy', descriptor).value
        cmd_topic = self.declare_parameter('cmd_vel_topic', '/joystick_preview/cmd_vel', descriptor).value
        enable_topic = self.declare_parameter('enable_topic', '/joystick_preview/enabled', descriptor).value
        publish_hz = self.declare_parameter('publish_hz', 20.0, descriptor).value
        if not math.isfinite(publish_hz) or not 10 <= publish_hz <= 50:
            self.destroy_node()
            raise ValueError('publish_hz must be 10..50 Hz')
        self.publisher = self.create_publisher(Twist, cmd_topic, 1)
        self.enable_publisher = self.create_publisher(Bool, enable_topic, 1)
        self.subscription = self.create_subscription(
            Joy, self.joy_topic, self.receive_joy, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0 / publish_hz, self.publish_demand)
        self.last_report = None
        self.get_logger().info('Joystick -> %s; enable -> %s. No CAN in this node.' %
                               (cmd_topic, enable_topic))

    def receive_joy(self, msg):
        now = time.monotonic()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if not -.05 <= age <= self.demand.config.freshness:
            self.demand.invalidate('Timestamp joystick usang/tidak sesuai')
        elif self.count_publishers(self.joy_topic) != 1:
            self.demand.invalidate('Perlu tepat satu pengirim /joy')
        else:
            self.demand.update(msg.axes, msg.buttons, now)
        self.publish_demand()

    def publish_demand(self):
        linear, angular, enabled = self.demand.read(time.monotonic())
        self.publish(linear, angular, enabled)
        state = (enabled, self.demand.reason)
        if state != self.last_report:
            self.last_report = state
            self.get_logger().info('enabled=%s: %s' % state)

    def publish(self, linear, angular, enabled):
        self.enable_publisher.publish(Bool(data=enabled))
        msg = Twist()
        msg.linear.x, msg.angular.z = linear, angular
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False
    def stop(signum, frame):
        nonlocal stopping
        stopping = True
    previous = {sig: signal.signal(sig, stop)
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        node = JoystickManual()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish(0., 0., False)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
