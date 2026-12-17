"""Joystick source selection with an independent enable heartbeat; never opens CAN."""
import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from .joystick_control import JoystickConfig
from .mode_control import ModeConfig, ModeControl


class JoystickModes(Node):
    def __init__(self):
        super().__init__('joystick_modes')
        descriptor = ParameterDescriptor(read_only=True)
        def param(name, value):
            return self.declare_parameter(name, value, descriptor).value
        joy = JoystickConfig(**{k: param(k, v) for k, v in vars(JoystickConfig()).items()})
        mode = ModeConfig(**{k: param(k, v) for k, v in vars(ModeConfig()).items()})
        self.control = ModeControl(joy, mode)
        self.joy_topic = param('joy_topic', '/joy')
        self.auto_topic = param('auto_demand_topic', '/autonomy/normalized_demand')
        self.ready_topic = param('auto_ready_topic', '/autonomy/ready')
        self.cmd_topic = param('cmd_vel_topic', '/joystick_modes_preview/cmd_vel')
        self.enable_topic = param('enable_topic', '/joystick_modes_preview/enabled')
        self.cancel_enabled = param('cancel_navigation', False)
        if not isinstance(self.cancel_enabled, bool):
            raise ValueError('cancel_navigation must be boolean')
        hz = param('publish_hz', 50.)
        if not math.isfinite(hz) or not 10 <= hz <= 50:
            raise ValueError('publish_hz must be 10..50')
        if (self.auto_topic in ('/cmd_vel', '/cmd_vel_nav', self.cmd_topic) or
                len({self.cmd_topic, self.auto_topic, self.ready_topic,
                     self.enable_topic, self.joy_topic}) != 5):
            raise ValueError('Keep raw Nav2 velocity, normalized inputs and outputs separate')
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 1)
        self.enable_pub = self.create_publisher(Bool, self.enable_topic, 1)
        self.mode_pub = self.create_publisher(String, param('mode_topic', '/control/mode'), 1)
        self.request_pub = self.create_publisher(Bool, param('request_topic', '/autonomy/requested'), 1)
        self.reason_pub = self.create_publisher(String, param('reason_topic', '/control/mode_reason'), 1)
        self.create_subscription(Joy, self.joy_topic, self.receive_joy, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, self.auto_topic, self.receive_auto, 1)
        self.create_subscription(Bool, self.ready_topic, self.receive_ready, 1)
        self.cancel_clients = [self.create_client(CancelGoal, name + '/_action/cancel_goal')
                               for name in ('/navigate_to_pose', '/navigate_through_poses')
                               if self.cancel_enabled]
        self.cancel_futures = []
        self.cancel_generation = 0
        self.last_auto_stamp = None
        self.auto_epoch_stamp = None
        self.last_report = None
        self.create_timer(1. / hz, self.publish_selection)
        self.get_logger().info('Y=otonom tanpa LB; X/analog=manual; B=STOP. No CAN in selector.')

    def recent(self, stamp, timeout):
        seconds = stamp.sec + stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - seconds
        return seconds > 0 and -.05 <= age <= timeout

    def receive_joy(self, msg):
        if (not self.recent(msg.header.stamp, self.control.manual.config.freshness) or
                self.count_publishers(self.joy_topic) != 1):
            self.control.invalidate_joy('Timestamp/pengirim joystick tidak valid')
        else:
            was_requested = self.control.auto_requested
            self.control.update_joy(msg.axes, msg.buttons, time.monotonic())
            if self.control.auto_requested and not was_requested:
                self.auto_epoch_stamp = (msg.header.stamp.sec * 1_000_000_000 +
                                         msg.header.stamp.nanosec)
        self.publish_selection()

    def receive_auto(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        t = msg.twist
        unsupported = (t.linear.y, t.linear.z, t.angular.x, t.angular.y)
        if (not self.recent(msg.header.stamp, self.control.config.auto_timeout) or
                msg.header.frame_id != 'base_link' or
                self.count_publishers(self.auto_topic) != 1 or
                (self.control.auto_requested and self.auto_epoch_stamp is not None and
                 stamp <= self.auto_epoch_stamp) or
                (self.last_auto_stamp is not None and stamp <= self.last_auto_stamp) or
                any(not math.isfinite(v) or abs(v) > 1e-9 for v in unsupported)):
            self.control.invalidate_auto('Input otonom invalid/usang/lebih dari satu pengirim')
        else:
            self.last_auto_stamp = stamp
            self.control.update_auto(t.linear.x, t.angular.z, time.monotonic())
        self.publish_selection()

    def receive_ready(self, msg):
        if self.count_publishers(self.ready_topic) != 1:
            self.control.invalidate_auto('Perlu tepat satu pengirim kesehatan otonom')
        else:
            self.control.update_ready(msg.data, time.monotonic())
        self.publish_selection()

    def cancel_navigation(self):
        # Cancellation is asynchronous; command suppression never waits for Nav2.
        self.cancel_futures = [f for f in self.cancel_futures if not f.done()]
        for client in self.cancel_clients:
            if client.service_is_ready():
                self.cancel_futures.append(client.call_async(CancelGoal.Request()))
        self.get_logger().info('Izin otonom dicabut; pembatalan Nav2 aktif=%s.' % self.cancel_enabled)

    def publish_selection(self):
        selected = self.control.read(time.monotonic())
        self.enable_pub.publish(Bool(data=selected.enabled))
        msg = Twist()
        msg.linear.x, msg.angular.z = selected.linear, selected.angular
        self.cmd_pub.publish(msg)
        self.mode_pub.publish(String(data=selected.mode))
        self.request_pub.publish(Bool(data=self.control.auto_requested))
        self.reason_pub.publish(String(data=selected.reason))
        if self.control.cancel_generation != self.cancel_generation:
            self.cancel_generation = self.control.cancel_generation
            self.cancel_navigation()
        state = (selected.mode, selected.reason)
        if state != self.last_report:
            self.last_report = state
            self.get_logger().info('%s: %s' % state)

    def stop(self):
        self.control.invalidate_joy('Sesi ditutup; berhenti')
        self.publish_selection()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False
    def stop(signum, frame):
        nonlocal stopping
        stopping = True
    previous = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        node = JoystickModes()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.02)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
