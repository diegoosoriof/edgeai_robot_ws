#!/usr/bin/env python3
import time
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from robp_interfaces.msg import DutyCycles


class VelocityAdapter(Node):
    def __init__(self):
        super().__init__('velocity_adapter')

        # Initial reference parameters, NOT calibrated
        self.wheel_radius = 0.04921
        self.wheel_separation = 0.31

        # Limits after the x10 command gain in command_cb. Measured on Dopey
        # (2026-12-15): duty 0.10 -> 0.09 m/s; the wheels stall below about
        # 0.04 duty straight and 0.055 turning, and right turns are weaker.
        # Nav2's hardware profile in part1.launch.py commands in these units / 10.
        self.max_linear = 0.15
        self.max_angular = 1.0
        self.max_duty = 0.15

        # Estimated wheel linear speed per unit duty.
        # Placeholder requiring experimental calibration.
        self.speed_per_duty = 1.0

        self.timeout = 0.3
        self.last_cmd = None
        self.v = 0.0
        self.w = 0.0

        self.pub = self.create_publisher(
            DutyCycles, '/phidgets/motor/duty_cycles', 10
        )
        self.sub = self.create_subscription(
            Twist, '/cmd_vel', self.command_cb, 10
        )
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info('Velocity adapter ready II')

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    def command_cb(self, msg):
        v = float(msg.linear.x) * 10
        w = float(msg.angular.z) * 10

        if not (math.isfinite(v) and math.isfinite(w)):
            self.v = 0.0
            self.w = 0.0
            self.last_cmd = None
            self.get_logger().warning('Invalid cmd_vel')
            return

        self.v = self.clamp(v, self.max_linear)
        self.w = self.clamp(w, self.max_angular)
        self.last_cmd = time.monotonic()

    def control_loop(self):
        if (self.last_cmd is None or
                time.monotonic() - self.last_cmd > self.timeout):
            left = 0.0
            right = 0.0
        else:
            vl = self.v - self.w * self.wheel_separation / 2.0
            vr = self.v + self.w * self.wheel_separation / 2.0

            left = self.clamp(
                vl / self.speed_per_duty, self.max_duty
            )
            right = self.clamp(
                vr / self.speed_per_duty, self.max_duty
            )

        msg = DutyCycles()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.duty_cycle_left = left
        msg.duty_cycle_right = right
        self.pub.publish(msg)

    def stop(self):
        msg = DutyCycles()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.duty_cycle_left = 0.0
        msg.duty_cycle_right = 0.0
        for _ in range(3):
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = VelocityAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
