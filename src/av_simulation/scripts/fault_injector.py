#!/usr/bin/env python3
"""Phase 9 M4: fault injector and fault-run recorder (test harness; uses ground truth for the metrics).

With sim.launch.py fault:=<F1..F7> the injector sits in three data paths:

    planner   /local_planning/trajectory    -> [injector] -> /fault/trajectory -> validator -> controller
    localiz.  /localization/odom_raw        -> [injector] -> /localization/odom   (planner, validator, controller)
    percept.  /perception/predicted_objects_raw -> [injector] -> /perception/predicted_objects

Everything is passed through unchanged until `fault_after` seconds (sim time) after the first plan;
from then on, until the end of the run:

  F1 frozen_planner        planner output no longer forwarded
  F2 localization_dropout  localization no longer forwarded (all consumers keep their last pose)
  F3 localization_jump     localization offset 1.5 m to the left of the vehicle's heading at fault time
  F4 perception_dropout    perception no longer forwarded
  F5 corrupted_plan        in every plan one sample 1 s ahead displaced 2 m sideways
  F6 limits_plan           every plan's speed profile replaced by +2 m/s^2 up to 18 m/s (positions consistent)
  F7 ignores_obstacle      every plan's speed kept >= the highest initial plan speed since the fault
                           (positions consistent): a planner that no longer slows down for anything
                           (accelerating plans pass unchanged)

Recorded (stats_file, YAML, rewritten on every event and at the end):
  fault time, veto time and check (from /safety/status), detection latency, true speed at the veto,
  time and distance from veto to standstill (ground truth), peak true deceleration (0.2 s window).
Collisions and clearances come from road_run_monitor, as in Phases 4-8.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from av_interfaces.msg import PredictedObjects, Trajectory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

FAULTS = {
    'F1': 'frozen_planner', 'F2': 'localization_dropout', 'F3': 'localization_jump',
    'F4': 'perception_dropout', 'F5': 'corrupted_plan', 'F6': 'limits_plan', 'F7': 'ignores_obstacle',
}


def regenerate(points, speed_of_t):
    """New speeds v(t) along the plan's own path (straight beyond its end); positions consistent."""
    xs = [p.x for p in points]
    ys = [p.y for p in points]
    cum = [0.0]
    for i in range(1, len(points)):
        cum.append(cum[-1] + math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]))
    end_yaw = points[-1].yaw
    if len(points) >= 2 and cum[-1] > 1e-6:
        k = len(points) - 1
        while k > 0 and math.hypot(xs[k] - xs[k - 1], ys[k] - ys[k - 1]) < 1e-6:
            k -= 1
        if k > 0:
            end_yaw = math.atan2(ys[k] - ys[k - 1], xs[k] - xs[k - 1])

    def at(s):
        if s >= cum[-1]:
            over = s - cum[-1]
            return xs[-1] + over * math.cos(end_yaw), ys[-1] + over * math.sin(end_yaw), end_yaw, 0.0
        i = max(0, min(len(cum) - 2, next(j for j in range(1, len(cum)) if cum[j] >= s) - 1))
        seg = cum[i + 1] - cum[i]
        u = (s - cum[i]) / seg if seg > 0 else 0.0
        return (xs[i] + u * (xs[i + 1] - xs[i]), ys[i] + u * (ys[i + 1] - ys[i]),
                points[i].yaw, points[i + 1].curvature)

    s = 0.0
    prev_v = None
    prev_t = None
    for p in points:
        v = speed_of_t(p.t)
        if prev_v is not None:
            s += 0.5 * (v + prev_v) * (p.t - prev_t)
            p.a = (v - prev_v) / (p.t - prev_t) if p.t > prev_t else 0.0
        p.x, p.y, p.yaw, p.curvature = at(s)
        p.v = v
        p.s = s
        prev_v, prev_t = v, p.t
    if len(points) > 1:
        points[0].a = points[1].a
    return points


class FaultInjector(Node):

    def __init__(self):
        super().__init__('fault_injector')
        self.fault = self.declare_parameter('fault', 'none').value
        self.fault_after = self.declare_parameter('fault_after', 15.0).value
        self.stats_file = self.declare_parameter('stats_file', '').value
        if self.fault not in FAULTS and self.fault != 'none':
            raise ValueError(f'unknown fault {self.fault} (F1..F7 or none)')
        self.t_first_plan = None
        self.t_fault = None
        self.jump = None
        self.t_veto = None
        self.veto = ''
        self.v_veto = None
        self.gt = None              # (t, x, y, v)
        self.gt_hist = []           # (t, v) for the deceleration window
        self.dist_after_veto = 0.0
        self.t_stop = None
        self.peak_decel = 0.0
        self.plans_in = 0
        self.plans_changed = 0

        self.traj_pub = self.create_publisher(Trajectory, '/fault/trajectory', 10)
        self.odom_pub = self.create_publisher(Odometry, '/localization/odom', 20)
        self.pred_pub = self.create_publisher(PredictedObjects, '/perception/predicted_objects', 10)
        self.create_subscription(Trajectory, '/local_planning/trajectory', self.on_traj, 10)
        self.create_subscription(Odometry, '/localization/odom_raw', self.on_odom, 20)
        self.create_subscription(PredictedObjects, '/perception/predicted_objects_raw', self.on_pred, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, 50)
        self.create_subscription(String, '/safety/status', self.on_status, 10)
        self.create_timer(2.0, self.write_stats)
        self.get_logger().info(f'fault injector: {self.fault} ({FAULTS.get(self.fault, "pass-through")}) '
                               f'{self.fault_after:.1f} s after the first plan')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def active(self):
        if self.fault == 'none' or self.t_first_plan is None:
            return False
        if self.t_fault is None and self.now_s() >= self.t_first_plan + self.fault_after:
            self.t_fault = self.now_s()
            self.get_logger().warn(f'FAULT {self.fault} ({FAULTS[self.fault]}) injected at t={self.t_fault:.2f} s')
            self.write_stats()
        return self.t_fault is not None

    # --- data paths ---------------------------------------------------------------------------
    def on_traj(self, msg):
        self.plans_in += 1
        if self.t_first_plan is None:
            self.t_first_plan = self.now_s()
        if self.active():
            if self.fault == 'F1':
                return
            if self.fault == 'F5' and len(msg.points) > 12:
                p = msg.points[10]   # 1 s ahead
                p.x += -math.sin(p.yaw) * 2.0
                p.y += math.cos(p.yaw) * 2.0
                self.plans_changed += 1
            elif self.fault == 'F6' and len(msg.points) > 1:
                v0 = msg.points[0].v
                regenerate(msg.points, lambda t: min(18.0, v0 + 2.0 * t))
                self.plans_changed += 1
            elif self.fault == 'F7' and len(msg.points) > 1:
                # never slower than the plan's initial speed: accelerating plans pass unchanged, braking
                # is removed (M4 first version held the initial speed outright: at the start of a run
                # that froze the car at walking pace and the lead car was never approached)
                # M4b: per-plan initial speed was not enough either: the planner starts each plan from its
                # OWN previous (braking) plan, so the initial speed fell plan by plan and the car slowed
                # anyway. Now: never slower than the highest initial speed since the fault (a planner that
                # no longer slows down for anything).
                ts = [p.t for p in msg.points]
                vs = [p.v for p in msg.points]
                self.v_hold = max(getattr(self, 'v_hold', 0.0), vs[0])
                v_hold = self.v_hold

                def v_of(t):
                    i = min(range(len(ts)), key=lambda j: abs(ts[j] - t))
                    return max(v_hold, vs[i])
                changed = any(v < v_hold - 1e-3 for v in vs)
                regenerate(msg.points, v_of)
                self.plans_changed += int(changed)
        self.traj_pub.publish(msg)

    def on_odom(self, msg):
        if self.active():
            if self.fault == 'F2':
                return
            if self.fault == 'F3':
                if self.jump is None:
                    q = msg.pose.pose.orientation
                    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                    self.jump = (-math.sin(yaw) * 1.5, math.cos(yaw) * 1.5)
                msg.pose.pose.position.x += self.jump[0]
                msg.pose.pose.position.y += self.jump[1]
        self.odom_pub.publish(msg)

    def on_pred(self, msg):
        if self.active() and self.fault == 'F4':
            return
        self.pred_pub.publish(msg)

    # --- recording ----------------------------------------------------------------------------
    def on_status(self, msg):
        if self.t_veto is None and msg.data.startswith('VETO'):
            self.t_veto = self.now_s()
            self.veto = msg.data
            self.v_veto = self.gt[3] if self.gt else float('nan')
            self.get_logger().warn(f'veto seen at t={self.t_veto:.2f} s, true speed {self.v_veto:.2f} m/s: {msg.data}')
            self.write_stats()

    def on_gt(self, msg):
        t = self.now_s()
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self.t_veto is not None and self.t_stop is None:
            if self.gt is not None:
                self.dist_after_veto += math.hypot(x - self.gt[1], y - self.gt[2])
            self.gt_hist.append((t, v))
            while self.gt_hist and t - self.gt_hist[0][0] > 0.2:
                self.gt_hist.pop(0)
            if len(self.gt_hist) >= 2 and t - self.gt_hist[0][0] > 0.15:
                self.peak_decel = max(self.peak_decel, (self.gt_hist[0][1] - v) / (t - self.gt_hist[0][0]))
            if v < 0.05:
                self.t_stop = t
                self.get_logger().warn(f'standstill at t={t:.2f} s, {self.dist_after_veto:.2f} m after the veto')
                self.write_stats()
        self.gt = (t, x, y, v)

    def write_stats(self):
        if not self.stats_file:
            return
        nan = float('nan')

        def f(x):
            return nan if x is None else x
        lat = (self.t_veto - self.t_fault) if (self.t_veto is not None and self.t_fault is not None) else nan
        stop_t = (self.t_stop - self.t_veto) if (self.t_stop is not None and self.t_veto is not None) else nan
        veto_reason = self.veto.replace('"', "'")
        with open(self.stats_file, 'w') as fh:
            fh.write(f'fault: {self.fault}\n'
                     f'fault_name: {FAULTS.get(self.fault, "none")}\n'
                     f'fault_injected: {int(self.t_fault is not None)}\n'
                     f't_fault: {f(self.t_fault)}\n'
                     f'vetoed: {int(self.t_veto is not None)}\n'
                     f't_veto: {f(self.t_veto)}\n'
                     f'veto_before_fault: {int(self.t_veto is not None and (self.t_fault is None or self.t_veto < self.t_fault))}\n'
                     f'detection_latency: {lat}\n'
                     f'v_at_veto: {f(self.v_veto)}\n'
                     f'stopped: {int(self.t_stop is not None)}\n'
                     f'time_to_stop: {stop_t}\n'
                     f'distance_to_stop: {self.dist_after_veto if self.t_veto is not None else nan}\n'
                     f'peak_decel: {self.peak_decel}\n'
                     f'plans_in: {self.plans_in}\n'
                     f'plans_changed: {self.plans_changed}\n'
                     f'veto: "{veto_reason}"\n')


def main():
    rclpy.init()
    node = FaultInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.write_stats()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
