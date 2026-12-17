"""Keyboard publisher with expiry of physical key events."""

import os
import select
import sys
import termios
import time
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from .manual_control import KeyDemand


def main(args=None):
    """Publish zero after 250 ms without direction key events; no CAN access."""
    if not sys.stdin.isatty():
        raise RuntimeError('Keyboard requires an interactive terminal')
    rclpy.init(args=args)
    node = Node('keyboard_manual')
    publisher = node.create_publisher(Twist, '/cmd_vel_manual', 1)
    demand = KeyDemand()
    fd = sys.stdin.fileno()
    previous = termios.tcgetattr(fd)
    last_publish = 0.0
    print('i: maju; ,: mundur; j: kiri; l: kanan.\n'
          'k / spasi / n: netral; Ctrl+C: selesai.\n'
          'Ganti arah melalui k. Lepas tombol: netral setelah 250 ms.\n'
          'Awal auto-repeat OS dapat menyebabkan jeda.',
          flush=True)

    def publish(axes):
        msg = Twist()
        msg.linear.x, msg.angular.z = axes
        publisher.publish(msg)

    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            ready, _, _ = select.select([fd], [], [], 0.02)
            now = time.monotonic()
            if ready:
                key = os.read(fd, 1)
                if not key or key == b'\x03':
                    break
                demand.press(key.decode('ascii', errors='ignore'), now)
                publish(demand.axes(now))
                last_publish = now
            if now - last_publish >= 0.1:
                publish(demand.axes(now))
                last_publish = now
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, previous)
        if rclpy.ok():
            publish((0.0, 0.0))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
