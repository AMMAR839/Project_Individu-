"""Manual ROS-to-CAN bridge with bounded output and firmware-v1 feedback."""

import json
import math
import signal
import subprocess
import time

import can
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.signals import SignalHandlerOptions

from .manual_control import COMMAND_ID, Config, describe_can_error, encode, ManualControl, NEUTRAL, STATUS_ID


class CanBusCmdVel(Node):
    """Use observed endpoints for manual commands, with optional combined axes."""

    def __init__(self):
        super().__init__('canbus_cmd_vel')
        descriptor = ParameterDescriptor(read_only=True)
        parameters = {'can_interface': 'can0', 'cmd_vel_topic': '/cmd_vel_manual',
                      'can_publish_hz': 10.0,
                      'require_joystick_enable': False,
                      'joystick_enable_topic': '/joystick_manual/enabled',
                      'joystick_enable_timeout': 0.2,
                      **vars(Config())}
        values = {name: self.declare_parameter(name, value, descriptor).value
                  for name, value in parameters.items()}
        self.interface = values.pop('can_interface')
        self.can_publish_hz = values.pop('can_publish_hz')
        if not math.isfinite(self.can_publish_hz) or not 10 <= self.can_publish_hz <= 50:
            self.destroy_node()
            raise ValueError('can_publish_hz must be 10..50 Hz')
        topic = values.pop('cmd_vel_topic')
        self.require_joystick_enable = values.pop('require_joystick_enable')
        enable_topic = values.pop('joystick_enable_topic')
        self.joystick_enable_timeout = values.pop('joystick_enable_timeout')
        if not 0.1 <= self.joystick_enable_timeout <= 0.3:
            self.destroy_node()
            raise ValueError('joystick_enable_timeout must be 0.1..0.3 seconds')
        if values['soft_stop_seconds'] and not self.require_joystick_enable:
            self.destroy_node()
            raise ValueError('Comfort stop requires the independent joystick enable watchdog')
        if values['automatic_direction_change'] and not self.require_joystick_enable:
            self.destroy_node()
            raise ValueError('Automatic direction change requires the joystick enable watchdog')
        self.joystick_enabled, self.last_joystick_enable = False, float('-inf')
        self.control = ManualControl(Config(**values), time.monotonic())
        self.can_bus = None
        self.last_state_check = 0.0
        self.reported_fault = None
        self.previous_output = None
        self.interface_counters_zero = False
        self.can_error_counters = {'tx': 0, 'rx': 0}
        self.reported_counters = None
        try:
            self.interface_counters_zero = bool(self.check_interface())
            self.can_bus = can.Bus(channel=self.interface, interface='socketcan',
                                   receive_own_messages=False)
            self.sub = self.create_subscription(
                Twist, topic, self.cmd_vel_cb, QoSProfile(depth=1))
            if self.require_joystick_enable:
                self.enable_sub = self.create_subscription(
                    Bool, enable_topic, self.joystick_enable_cb, QoSProfile(depth=1))
            self.timer = self.create_timer(1.0 / self.can_publish_hz, self.timer_callback)
        except Exception:
            if self.can_bus is not None:
                self.can_bus.shutdown()
            self.destroy_node()
            raise
        self.get_logger().warning(
            'Manual only; enable_motion=%s; enable_steering=%s; topic=%s. '
            'CAN=%g Hz; diagonal=%s. '
            'Input is NOT calibrated m/s or rad/s. Send zero before movement.' %
            (self.control.config.enable_motion, self.control.config.enable_steering, topic,
             self.can_publish_hz, self.control.config.allow_diagonal))

    def check_interface(self):
        """Read interface state without sudo or reconfiguring the CAN device."""
        state = json.loads(subprocess.check_output(
            ['ip', '-json', '-details', 'link', 'show', self.interface],
            text=True, timeout=0.2))[0]
        info = state['linkinfo']['info_data']
        bitrate = info.get('bittiming', {}).get('bitrate', info.get('bittiming_bitrate'))
        if 'UP' not in state['flags'] or bitrate != 250000:
            raise RuntimeError('CAN must already be UP at 250000 bit/s')
        if info.get('state') != 'ERROR-ACTIVE':
            raise RuntimeError('CAN state is %s, expected ERROR-ACTIVE; counters=%s' %
                               (info.get('state'), info.get('berr_counter', {})))
        counters = info.get('berr_counter', {})
        tx, rx = counters.get('tx', 0), counters.get('rx', 0)
        if any(not isinstance(v, int) or v < 0 for v in (tx, rx)):
            raise RuntimeError('Invalid CAN error counters: %s' % counters)
        if max(tx, rx) >= 96:
            raise RuntimeError('CAN counters at warning level: TX=%s RX=%s' % (tx, rx))
        self.can_error_counters = {'tx': tx, 'rx': rx}
        # Small residual counters may clear after successful NEUTRAL traffic.
        # This return value gates movement; opening the socket is not permission to move.
        return tx == 0 and rx == 0

    def cmd_vel_cb(self, msg):
        """Store fresh axes; combined input requires explicit profile support."""
        if self.require_joystick_enable and not self.joystick_gate_ready(time.monotonic()):
            self.control.stop_immediately(time.monotonic())
            return
        if not self.interface_counters_zero:
            self.control.command(0., (), time.monotonic())
            self.control.armed = False
            return
        self.control.command(msg.linear.x, (
            msg.linear.y, msg.linear.z, msg.angular.x,
            msg.angular.y), time.monotonic(), angular=msg.angular.z)

    def joystick_enable_cb(self, msg):
        """Independent heartbeat: release/missing heartbeat overrides soft stopping."""
        self.joystick_enabled = bool(msg.data)
        self.last_joystick_enable = time.monotonic()
        if not self.joystick_enabled:
            self.control.stop_immediately(self.last_joystick_enable)

    def joystick_gate_ready(self, now):
        return (self.joystick_enabled and
                0 <= now - self.last_joystick_enable <= self.joystick_enable_timeout)

    def receive_status(self):
        """Drain bounded RX batches and detect competing writers."""
        for _ in range(100):
            frame = self.can_bus.recv(timeout=0)
            if frame is None:
                return
            if frame.is_error_frame:
                self.control.fail(describe_can_error(frame.arbitration_id, bytes(frame.data)))
            elif frame.arbitration_id == COMMAND_ID:
                self.control.fail('Another CAN command sender is active')
            elif frame.arbitration_id == STATUS_ID:
                if not frame.is_extended_id or frame.is_remote_frame or frame.dlc != 8:
                    self.control.fail('Invalid status frame')
                else:
                    self.control.feedback(bytes(frame.data), time.monotonic())
        self.control.fail('CAN RX batch limit reached')

    def send(self, payload):
        """Send one frame and retain its timestamp for reply validation."""
        self.can_bus.send(can.Message(
            arbitration_id=COMMAND_ID, is_extended_id=True, data=payload),
            timeout=0.02)
        self.control.sent(payload, time.monotonic())
        if payload != self.previous_output:
            self.previous_output = payload
            self.get_logger().debug('CAN request A=0x%04X B=0x%04X' % (
                int.from_bytes(payload[:2], 'little'),
                int.from_bytes(payload[2:4], 'little')))

    def timer_callback(self):
        """Transmit at the configured rate; faults latch neutral until restart."""
        try:
            now = time.monotonic()
            if self.require_joystick_enable:
                if self.count_publishers(self.enable_sub.topic_name) > 1:
                    self.control.fail('More than one joystick enable publisher')
                if not self.joystick_gate_ready(now):
                    self.control.stop_immediately(now)
            if now - self.last_state_check >= 1.0:
                self.interface_counters_zero = bool(self.check_interface())
                self.last_state_check = now
                counts = (self.can_error_counters['tx'], self.can_error_counters['rx'])
                if counts != self.reported_counters:
                    self.reported_counters = counts
                    if self.interface_counters_zero:
                        self.get_logger().info('CAN counters zero; fresh neutral feedback still required.')
                    else:
                        self.get_logger().warning(
                            'NEUTRAL ONLY: waiting for counters to clear; TX=%s RX=%s. '
                            'Movement input is discarded.' % counts)
                if self.count_publishers(self.sub.topic_name) > 1:
                    self.control.fail('More than one manual ROS publisher')
            self.receive_status()
            if not self.interface_counters_zero:
                self.control.command(0., (), time.monotonic())
                self.control.armed = False
                self.control.neutral_ack = False
                self.control.neutral_since = time.monotonic()
            self.send(self.control.tick(time.monotonic()))
        except Exception as error:
            self.control.fail(str(error))
            try:
                self.send(encode())
            except Exception:
                pass  # Loss of CAN cannot guarantee physical neutral.
        if self.control.fault != self.reported_fault:
            self.reported_fault = self.control.fault
            self.get_logger().error(
                'NEUTRAL LATCHED: %s. Use physical STOP if needed; '
                'fix cause and restart node.' % self.control.fault)

    def close_can(self):
        """Attempt neutral for two seconds; never report an unobserved stop."""
        if self.can_bus is None:
            return False
        start = time.monotonic()
        self.control.stop_immediately(start)
        self.control.neutral_ack = False
        self.control.neutral_since = start
        confirmed = False
        while time.monotonic() - start < 2.0:
            try:
                self.send(encode())
                time.sleep(0.1)
                self.receive_status()
                confirmed |= (self.control.neutral_ack and
                              self.control.last_match is not None and
                              self.control.last_match >= start)
            except Exception:
                break
        self.can_bus.shutdown()
        self.can_bus = None
        self.get_logger().warning(
            'Final neutral readback=%s; physical wheel stop must be observed.' % confirmed)
        return confirmed

    def reconnect_neutral(self):
        """Explicit operator recovery only; never carry a movement into a new bus."""
        if (self.control.input or self.control.angular or
                self.control.output_a != NEUTRAL or self.control.output_b != NEUTRAL):
            raise RuntimeError('Request neutral before reconnecting CAN')
        self.close_can()
        counters_zero = bool(self.check_interface())
        bus = can.Bus(channel=self.interface, interface='socketcan', receive_own_messages=False)
        now = time.monotonic()
        self.control = ManualControl(self.control.config, now)
        self.can_bus = bus
        self.control.command(0., (), now)
        self.last_state_check = now
        self.previous_output = self.reported_fault = None
        self.interface_counters_zero = counters_zero
        self.reported_counters = None
        self.joystick_enabled, self.last_joystick_enable = False, float('-inf')


def main(args=None):
    """Run the bridge; cleanup also attempts neutral on interruption."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, stop)
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        node = CanBusCmdVel()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close_can()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
