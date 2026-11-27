#!/usr/bin/env python3
"""Phase 2 validation gate 2: steering step response.

Commands steering steps 0 -> +A -> -A -> 0 while rolling slowly, records both front
steering-joint angles from /joint_states, converts the LEFT joint angle back to the
bicycle-equivalent angle (inverse Ackermann) and checks:
  * rate limit : max bicycle-equivalent steering rate <= max_steer_rate (+ tolerance)
  * timing     : each step takes about |dA| / max_steer_rate (the limit is actually reached,
                 not just respected because the actuator is sluggish)
  * accuracy   : steady-state error at the end of each step
  * geometry   : right joint matches the Ackermann prediction from the left joint

Run with the simulation up:
  ros2 run av_simulation steering_step_test.py --ros-args -p use_sim_time:=true \
      --params-file $(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml
"""

import math
import sys

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState


def left_to_bicycle(dl, L, W):
    """Invert tan(dl) = L t / (L - (W/2) t) for t = tan(d)."""
    tl = math.tan(dl)
    return math.atan(L * tl / (L + 0.5 * W * tl))


def bicycle_to_right(d, L, W):
    t = math.tan(d)
    return math.atan(L * t / (L + 0.5 * W * t))


class SteeringStepTest(Node):

    def __init__(self):
        super().__init__('steering_step_test')
        self.L = self.declare_parameter('vehicle.wheelbase', 2.7).value
        self.W = self.declare_parameter('vehicle.track_width', 1.6).value
        self.rate_max = self.declare_parameter('vehicle.max_steer_rate', 0.6).value
        self.amp = self.declare_parameter('amplitude', 0.4).value
        self.hold = self.declare_parameter('hold_time', 3.0).value
        self.speed = self.declare_parameter('speed', 1.0).value
        self.rate_tol = self.declare_parameter('rate_tolerance', 0.10).value     # fraction
        self.time_tol = self.declare_parameter('timing_tolerance', 0.20).value   # fraction
        self.ss_tol = self.declare_parameter('steady_state_tolerance', 0.01).value  # rad
        self.geo_tol = self.declare_parameter('geometry_tolerance', 0.01).value  # rad

        self.targets = [0.0, self.amp, -self.amp, 0.0]
        self.pub = self.create_publisher(AckermannDriveStamped, '/control/ackermann_cmd', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 100)
        self.create_timer(0.02, self.on_timer)

        self.t0 = None
        self.samples = []   # (t, bicycle-equivalent from left, right measured, right predicted)
        self.done = False
        self.passed = False

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def target_at(self, t):
        k = int(t // self.hold)
        return self.targets[k] if k < len(self.targets) else None

    def on_timer(self):
        if self.done:
            return
        if self.t0 is None:
            if self.now_s() <= 0.0:
                return  # waiting for /clock
            self.t0 = self.now_s()
        target = self.target_at(self.now_s() - self.t0)
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        if target is None:
            self.pub.publish(msg)  # stop
            self.finish()
            return
        msg.drive.steering_angle = float(target)
        msg.drive.speed = float(self.speed)
        self.pub.publish(msg)

    def on_js(self, msg):
        if self.t0 is None or self.done:
            return
        try:
            il = msg.name.index('steer_fl_joint')
            ir = msg.name.index('steer_fr_joint')
        except ValueError:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec - self.t0
        d = left_to_bicycle(msg.position[il], self.L, self.W)
        self.samples.append((t, d, msg.position[ir], bicycle_to_right(d, self.L, self.W)))

    def finish(self):
        self.done = True
        log = self.get_logger()
        if len(self.samples) < 100:
            log.error('too few /joint_states samples; is the bridge running?')
            return
        s = np.asarray(self.samples)
        t, d = s[:, 0], s[:, 1]

        # Rate over 50 ms windows (raw 1 ms differences amplify joint jitter).
        win = self.declare_parameter('rate_window', 0.05).value
        rates = []
        j = 0
        for i in range(len(t)):
            while j < len(t) and t[j] - t[i] < win:
                j += 1
            if j < len(t):
                rates.append(abs(d[j] - d[i]) / (t[j] - t[i]))
        max_rate = max(rates)

        ok = True
        log.info(f'max bicycle-equivalent steering rate {max_rate:.3f} rad/s '
                 f'(limit {self.rate_max:.3f})')
        ok &= max_rate <= self.rate_max * (1.0 + self.rate_tol)

        for k in range(1, len(self.targets)):
            start, goal = self.targets[k - 1], self.targets[k]
            t_start = k * self.hold
            seg = (t >= t_start) & (t < t_start + self.hold)
            ts, ds = t[seg], d[seg]
            if ts.size < 10:
                log.error(f'step {k}: no samples')
                ok = False
                continue
            span = goal - start
            # 10 % -> 90 % transition time, compared with the rate-limited ideal (0.8 |span| / rate)
            f = (ds - start) / span
            try:
                t10 = ts[np.argmax(f >= 0.1)]
                t90 = ts[np.argmax(f >= 0.9)]
                rise = t90 - t10
            except ValueError:
                rise = float('nan')
            ideal = 0.8 * abs(span) / self.rate_max
            ss_err = abs(np.mean(ds[ts > t_start + self.hold - 0.5]) - goal)
            step_ok = (abs(rise - ideal) <= self.time_tol * ideal) and ss_err <= self.ss_tol
            ok &= step_ok
            log.info(f'step {k}: {start:+.2f} -> {goal:+.2f} rad | 10-90 % time {rise:.3f} s '
                     f'(ideal {ideal:.3f}) | steady-state error {ss_err * 1000:.1f} mrad '
                     f'| {"ok" if step_ok else "FAIL"}')

        geo_err = np.max(np.abs(s[:, 2] - s[:, 3]))
        log.info(f'Ackermann geometry: max |right measured - right predicted| = '
                 f'{geo_err * 1000:.1f} mrad')
        ok &= geo_err <= self.geo_tol

        self.passed = bool(ok)
        log.info('GATE 2 PASS' if self.passed else 'GATE 2 FAIL')


def main():
    rclpy.init()
    node = SteeringStepTest()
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
