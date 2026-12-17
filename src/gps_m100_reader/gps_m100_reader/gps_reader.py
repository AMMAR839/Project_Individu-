"""Nonblocking ESP32/M100 reader; no CAN, motor control or localization fusion."""
import math
import time

import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float32, String

from .gps_protocol import parse_line


class ESP32GPSNode(Node):
    def __init__(self):
        super().__init__('esp32_gps_node')
        defaults = {'port': '/dev/ttyUSB0', 'baud': 115200, 'frame_id': 'gps_antenna',
                    'trust_legacy_fix': False, 'altitude_is_ellipsoid': False,
                    'serial_timeout_seconds': 3.0, 'heading_only': False}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.frame = self.get_parameter('frame_id').value
        self.trust_legacy = self.get_parameter('trust_legacy_fix').value
        self.ellipsoid_altitude = self.get_parameter('altitude_is_ellipsoid').value
        self.stale_seconds = self.get_parameter('serial_timeout_seconds').value
        self.heading_only = self.get_parameter('heading_only').value
        if (not self.port or not self.frame or self.baud <= 0 or
                not math.isfinite(self.stale_seconds) or self.stale_seconds <= 0):
            raise ValueError('Invalid GPS serial parameters')
        self.gps_pub = self.create_publisher(NavSatFix, '/gps/fix', 10)
        self.heading_pub = self.create_publisher(Float32, '/gps/heading', 10)
        self.compass_pub = self.create_publisher(Float32, '/compass/heading_raw_deg', 1)
        self.raw_pub = self.create_publisher(String, '/gps/raw', 10)
        self.serial = None
        self.buffer = b''
        self.last_packet = 0.
        self.next_open = self.last_warning = self.last_no_fix = 0.
        self.timer = self.create_timer(.05, self.read_serial)
        self.get_logger().info('GPS port=%s baud=%d; legacy trust=%s; timestamps use host receipt time' %
                               (self.port, self.baud, self.trust_legacy))

    def warn(self, text):
        now = time.monotonic()
        if now - self.last_warning >= 5:
            self.get_logger().warning(text)
            self.last_warning = now

    def no_fix(self):
        now = time.monotonic()
        if now - self.last_no_fix < 1:
            return
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.status.status = NavSatStatus.STATUS_NO_FIX
        msg.latitude = msg.longitude = msg.altitude = math.nan
        self.gps_pub.publish(msg)
        self.last_no_fix = now

    def read_serial(self):
        now = time.monotonic()
        if self.serial is None and now >= self.next_open:
            try:
                self.serial = serial.Serial(self.port, self.baud, timeout=0, exclusive=True)
                self.get_logger().info('Opened GPS serial: ' + self.port)
            except (OSError, serial.SerialException) as error:
                self.next_open = now + 2
                self.warn('GPS serial unavailable: ' + str(error))
        try:
            if self.serial is not None:
                self.buffer += self.serial.read(min(max(self.serial.in_waiting, 1), 8192))
                if len(self.buffer) > 65536:
                    self.buffer = b''
                    self.warn('GPS serial buffer overflow; inspect baud/protocol')
                for _ in range(64):
                    if b'\n' not in self.buffer:
                        break
                    raw, self.buffer = self.buffer.split(b'\n', 1)
                    line = raw.decode('utf-8', errors='replace').strip()
                    if not line:
                        continue
                    self.raw_pub.publish(String(data=line[:2048]))
                    packet = parse_line(line, trust_legacy_fix=self.trust_legacy)
                    if packet is None:
                        self.warn('GPS line does not match ESP32 Lat/Lon protocol; inspect /gps/raw')
                        continue
                    self.last_packet = time.monotonic()
                    if 0. <= packet.heading_deg <= 360.:
                        self.compass_pub.publish(Float32(data=packet.heading_deg % 360.))
                    if self.heading_only:
                        continue
                    msg = NavSatFix()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = self.frame
                    msg.latitude, msg.longitude = packet.latitude, packet.longitude
                    # The old ESP32 protocol does not identify altitude datum.
                    msg.altitude = packet.altitude_raw if self.ellipsoid_altitude else math.nan
                    msg.status.status = (NavSatStatus.STATUS_FIX if packet.valid_fix
                                         else NavSatStatus.STATUS_NO_FIX)
                    msg.status.service = NavSatStatus.SERVICE_GPS
                    msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
                    self.gps_pub.publish(msg)
                    if packet.valid_fix and math.isfinite(packet.heading_deg):
                        self.heading_pub.publish(Float32(data=packet.heading_deg))
                    if not packet.valid_fix:
                        self.warn('GPS position not accepted: ' + packet.reason)
        except (OSError, serial.SerialException) as error:
            self.warn('GPS serial disconnected: ' + str(error))
            self.serial.close()
            self.serial = None
            self.buffer = b''
            self.last_packet = 0.
            self.next_open = now + 2
        if not self.heading_only and time.monotonic() - self.last_packet > self.stale_seconds:
            self.no_fix()

    def destroy_node(self):
        if self.serial is not None:
            self.serial.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ESP32GPSNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

