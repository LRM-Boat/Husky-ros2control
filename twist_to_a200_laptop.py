#!/usr/bin/env python3
"""Laptop-side ROS 2 Twist -> Husky A200 open-loop percent command bridge.

For ROS 2 Jazzy, robot-side a200_safe_controller must be active.
This is NOT a speed controller: gains are heuristics and require calibration.
"""

import time
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class TwistToA200(Node):
    def __init__(self):
        super().__init__('twist_to_a200_laptop')

        self.declare_parameter('linear_gain', 100.0)    # percent / (m/s)
        self.declare_parameter('angular_gain', 50.0)   # percent / (rad/s)
        self.declare_parameter('max_percent', 60.0)
        self.declare_parameter('ramp_seconds', 0.5)
        self.declare_parameter('cmd_timeout', 0.6)

        self.linear_gain = float(self.get_parameter('linear_gain').value)
        self.angular_gain = float(self.get_parameter('angular_gain').value)
        self.max_percent = float(self.get_parameter('max_percent').value)
        self.ramp_seconds = float(self.get_parameter('ramp_seconds').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        if not (0 < self.max_percent <= 100):
            raise ValueError('max_percent must be in (0, 100]')
        if not (0 < self.ramp_seconds <= 20):
            raise ValueError('ramp_seconds must be in (0, 20]')
        if not (0 < self.cmd_timeout <= 10):
            raise ValueError('cmd_timeout must be in (0, 10]')
        if not all(math.isfinite(x) for x in [self.linear_gain, self.angular_gain,
                                                self.max_percent, self.ramp_seconds,
                                                self.cmd_timeout]):
            raise ValueError('Parameters must be finite')

        self.publisher = self.create_publisher(
            Float64MultiArray, '/a200_safe_controller/commands', 10)
        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.on_twist, 10)

        self.last_twist = None
        self.v = 0.0
        self.w = 0.0
        self.timer = self.create_timer(0.2, self.publish_command)  # 5 Hz
        self.get_logger().info(
            f'Bridge running. max_percent={self.max_percent:.1f}, '
            f'cmd_timeout={self.cmd_timeout:.1f}s. '
            'This is open-loop output control, not velocity feedback.')

    def on_twist(self, message: Twist) -> None:
        v, w = float(message.linear.x), float(message.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            self.get_logger().warning('Non-finite Twist ignored')
            return
        self.v = v
        self.w = w
        self.last_twist = time.monotonic()

    def clamp(self, value: float) -> float:
        return max(-self.max_percent, min(self.max_percent, value))

    def send(self, left: float, right: float) -> None:
        msg = Float64MultiArray()
        msg.data = [float(left), float(right), self.ramp_seconds]
        self.publisher.publish(msg)

    def publish_command(self) -> None:
        stale = self.last_twist is None or (time.monotonic() - self.last_twist > self.cmd_timeout)
        if stale:
            self.send(0.0, 0.0)
            return
        left = self.clamp(self.linear_gain * self.v - self.angular_gain * self.w)
        right = self.clamp(self.linear_gain * self.v + self.angular_gain * self.w)
        self.send(left, right)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TwistToA200()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                for _ in range(3):
                    node.send(0.0, 0.0)
                    time.sleep(0.05)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
