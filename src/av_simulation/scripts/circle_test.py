#!/usr/bin/env python3
"""Phase 2 validation gate 1: constant-steer circle test.

Commands constant steer and speed, waits for steady state, records the ground-truth
rear-axle trajectory for one lap, fits a circle (algebraic least squares) and
compares the radius with the kinematic prediction R = L / tan(steer).

Run with:
  ros2 run av_simulation circle_test.py --ros-args -p use_sim_time:=true \
      --params-file $(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml \
      -p steer:=0.3 -p speed:=3.0
"""

import math
import sys

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def fit_circle(x, y):
    """Kasa fit: x^2 + y^2 = 2 a x + 2 b y + c  ->  centre (a, b), R = sqrt(c + a^2 + b^2)."""
    A = np.column_stack([2.0 * x, 2.0 * y, np.ones_like(x)])
    rhs = x ** 2 + y ** 2
    (a, b, c), *_ = np.linalg.lstsq(A, rhs, rcond=None)
    return a, b, math.sqrt(c + a * a + b * b)


class CircleTest(Node):

    def __init__(self):
        super().__init__('circle_test')
        self.steer = self.declare_parameter('steer', 0.3).value
        self.speed = self.declare_parameter('speed', 3.0).value
        self.settle = self.declare_parameter('settle_time', 8.0).value
        self.laps = self.declare_parameter('laps', 1.0).value
        self.tolerance = self.declare_parameter('tolerance', 0.05).value
        self.wheelbase = self.declare_parameter('vehicle.wheelbase', 2.7).value

        self.r_pred = self.wheelbase / math.tan(abs(self.steer))
        self.record_time = self.laps * 2.0 * math.pi * self.r_pred / abs(self.speed)

        self.pub = self.create_publisher(AckermannDriveStamped, '/control/ackermann_cmd', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 50)
        self.create_timer(0.02, self.on_timer)

        self.t_start = None
        self.xs, self.ys = [], []
        self.done = False
        self.passed = False
        self.get_logger().info(
            f'steer={self.steer:.3f} rad, v={self.speed:.2f} m/s, predicted R={self.r_pred:.3f} m, '
            f'lat. accel={self.speed ** 2 / self.r_pred:.2f} m/s^2, '
            f'recording {self.record_time:.1f} s after {self.settle:.1f} s settle')

    def command(self, steer, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.pub.publish(msg)

    def on_timer(self):
        if self.done:
            self.command(self.steer, 0.0)
            return
        self.command(self.steer, self.speed)

    def on_odom(self, msg):
        if self.done:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.t_start is None:
            self.t_start = t
            return
        elapsed = t - self.t_start
        if elapsed < self.settle:
            return
        self.xs.append(msg.pose.pose.position.x)
        self.ys.append(msg.pose.pose.position.y)
        if elapsed >= self.settle + self.record_time:
            self.finish()

    def finish(self):
        self.done = True
        x, y = np.asarray(self.xs), np.asarray(self.ys)
        if x.size < 20:
            self.get_logger().error(f'only {x.size} samples recorded; is /ground_truth/odom bridged?')
            return
        cx, cy, r_fit = fit_circle(x, y)
        resid = np.hypot(x - cx, y - cy) - r_fit
        err = (r_fit - self.r_pred) / self.r_pred
        self.passed = abs(err) <= self.tolerance
        self.get_logger().info(
            f'samples={x.size}  R_fit={r_fit:.3f} m  R_pred={self.r_pred:.3f} m  '
            f'error={100 * err:+.2f} %  fit residual RMS={np.sqrt(np.mean(resid ** 2)):.4f} m')
        self.get_logger().info('GATE 1 PASS' if self.passed else 'GATE 1 FAIL')


def main():
    rclpy.init()
    node = CircleTest()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(20):  # keep sending the stop command briefly
            node.command(node.steer, 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        passed = node.passed
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
