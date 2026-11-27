#!/usr/bin/env python3
"""Phase 2 validation gate 3: wheel/IMU odometry drift + localization-noise check.

Drives a fixed open-loop course (straights and both turn directions), then reports:
  * odometry drift: relative pose of /vehicle/odom vs /ground_truth/odom since the start,
    final and maximum position error, as a percentage of distance travelled;
  * localization: RMS of /localization/odom - ground truth per axis, against the
    configured true sigma = sqrt(sigma_white^2 + sigma_bias^2).

Run with the simulation up:
  ros2 run av_simulation state_estimation_test.py --ros-args -p use_sim_time:=true
If you change sigma_xy_white / sigma_xy_bias in state_estimation.yaml, pass the same
values here with -p so the comparison uses them.
"""

import math
import sys

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

# (duration [s], steer [rad], speed [m/s])
COURSE = [
    (4.0, 0.0, 4.0),
    (10.0, 0.15, 4.0),
    (6.0, 0.0, 4.0),
    (10.0, -0.15, 4.0),
    (8.0, 0.30, 3.0),
    (6.0, 0.0, 4.0),
    (4.0, 0.0, 0.0),
]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_of(msg):
    p = msg.pose.pose
    return np.array([p.position.x, p.position.y, yaw_of(p.orientation)])


def relative(p0, p):
    """inverse(p0) (+) p  for planar poses (x, y, yaw)."""
    c, s = math.cos(p0[2]), math.sin(p0[2])
    dx, dy = p[0] - p0[0], p[1] - p0[1]
    dyaw = math.atan2(math.sin(p[2] - p0[2]), math.cos(p[2] - p0[2]))
    return np.array([c * dx + s * dy, -s * dx + c * dy, dyaw])


class StateEstimationTest(Node):

    def __init__(self):
        super().__init__('state_estimation_test')
        self.tol_pct = self.declare_parameter('drift_tolerance_pct', 2.0).value
        # Must match localization_noise in state_estimation.yaml (defaults do).
        sw = self.declare_parameter('sigma_xy_white', 0.05).value
        sb = self.declare_parameter('sigma_xy_bias', 0.10).value
        self.sigma_true = math.hypot(sw, sb)

        self.pub = self.create_publisher(AckermannDriveStamped, '/control/ackermann_cmd', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, 50)
        self.create_subscription(Odometry, '/vehicle/odom', self.on_odom, 50)
        self.create_subscription(Odometry, '/localization/odom', self.on_loc, 50)
        self.create_timer(0.02, self.on_timer)

        self.gt = None
        self.gt0 = None
        self.odom0 = None
        self.t0 = None
        self.drift = []        # (distance, err_xy, err_yaw)
        self.loc_err = []      # (ex, ey)
        self.dist = 0.0
        self.prev_gt = None
        self.done = False
        self.passed = False

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def segment(self):
        if self.t0 is None:
            return None
        t = self.now_s() - self.t0
        for dur, steer, speed in COURSE:
            if t < dur:
                return steer, speed
            t -= dur
        return None

    def on_timer(self):
        if self.done:
            return
        if self.t0 is None:
            if self.gt is None or self.odom0 is None:
                return  # wait for both streams
            self.t0 = self.now_s()
        seg = self.segment()
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        if seg is None:
            msg.drive.speed = 0.0
            self.pub.publish(msg)
            self.finish()
            return
        msg.drive.steering_angle, msg.drive.speed = float(seg[0]), float(seg[1])
        self.pub.publish(msg)

    def on_gt(self, msg):
        self.gt = pose_of(msg)
        if self.t0 is not None and not self.done:
            if self.gt0 is None:
                self.gt0 = self.gt.copy()
            if self.prev_gt is not None:
                self.dist += math.hypot(*(self.gt[:2] - self.prev_gt[:2]))
            self.prev_gt = self.gt.copy()

    def on_odom(self, msg):
        p = pose_of(msg)
        if self.t0 is None:
            self.odom0 = p
            return
        if self.done or self.gt0 is None or self.gt is None:
            return
        rel_odom = relative(self.odom0, p)
        rel_gt = relative(self.gt0, self.gt)
        e = rel_odom - rel_gt
        e_yaw = math.atan2(math.sin(e[2]), math.cos(e[2]))
        self.drift.append((self.dist, math.hypot(e[0], e[1]), e_yaw))

    def on_loc(self, msg):
        if self.t0 is None or self.done or self.gt is None:
            return
        p = pose_of(msg)
        self.loc_err.append((p[0] - self.gt[0], p[1] - self.gt[1]))

    def finish(self):
        self.done = True
        log = self.get_logger()
        if len(self.drift) < 50:
            log.error('too few odometry samples: check /vehicle/odom and /ground_truth/odom')
            return
        d = np.asarray(self.drift)
        dist = max(d[-1, 0], 1e-6)
        final_err, max_err = d[-1, 1], d[:, 1].max()
        final_pct = 100.0 * final_err / dist
        log.info(f'distance travelled {dist:.1f} m')
        log.info(f'odometry: final error {final_err:.3f} m ({final_pct:.2f} % of distance), '
                 f'max {max_err:.3f} m, final yaw error {math.degrees(d[-1, 2]):+.2f} deg')
        self.passed = final_pct <= self.tol_pct
        log.info(f'GATE 3 {"PASS" if self.passed else "FAIL"} '
                 f'(tolerance {self.tol_pct:.1f} % of distance)')

        if self.loc_err:
            le = np.asarray(self.loc_err)
            rms = np.sqrt(np.mean(le ** 2, axis=0))
            log.info(f'localization: RMS error x={rms[0]:.3f} m, y={rms[1]:.3f} m '
                     f'vs configured true sigma {self.sigma_true:.3f} m '
                     f'(bias is correlated, so one run gives a rough estimate only)')


def main():
    rclpy.init()
    node = StateEstimationTest()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        passed = node.passed
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
