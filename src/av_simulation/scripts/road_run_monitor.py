#!/usr/bin/env python3
"""Phase 4 M4 validation: records a closed-loop drive on a road scenario in Gazebo.

Independent of the planner and the controller, using GROUND TRUTH:
  * tracking: signed lateral distance of the true rear axle from the latest planned trajectory
  * safety: exact body-rectangle clearance to every obstacle (separating-axis test), collisions
  * outcome: distance driven, final speed, planner fallbacks (trajectories with source fallback_brake)
With extended:=true (Phase 8) it also measures, against the plan active at each moment: timing (lag:
along-plan position minus the plan's position at that time; > 0 = ahead of the plan), worst ahead-of-plan,
and a cross-track error robust to stopped plans (repeated points dropped; offset across the plan's own
heading), appended as extra CSV columns with a controller label. The original columns are unchanged.
Stops by itself when the car nears the end of the road, has been stopped for 5 s after moving,
or after max_time; prints a summary and optionally appends one CSV row.

  ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true \
      -p road_file:=<road scenario yaml> -p csv:=docs/results/phase4_m4_gazebo.csv \
      --params-file $(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml
"""

import math
import os
import sys

import numpy as np
import rclpy
import yaml
from av_interfaces.msg import PredictedObjects, Trajectory
from nav_msgs.msg import Odometry
from rclpy.node import Node


def obb(cx, cy, yaw, hl, hw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([cx, cy]), np.array([c, s]), np.array([-s, c]), hl, hw


def sat_separation(a, b):
    ca, ax, ay, ahl, ahw = a
    cb, bx, by, bhl, bhw = b
    d = cb - ca
    best = -math.inf
    for u in (ax, ay, bx, by):
        ra = ahl * abs(u @ ax) + ahw * abs(u @ ay)
        rb = bhl * abs(u @ bx) + bhw * abs(u @ by)
        best = max(best, abs(u @ d) - (ra + rb))
    return best


class Monitor(Node):

    def __init__(self):
        super().__init__('road_run_monitor')
        road_file = self.declare_parameter('road_file', '').value
        self.csv = self.declare_parameter('csv', '').value
        self.max_time = self.declare_parameter('max_time', 90.0).value
        # how long the car may stand still before the run ends (default 5 s, as in every logged run;
        # the CARLA hard_brake clip uses more so the video shows the car waiting and then passing)
        self.stop_timeout = float(self.declare_parameter('stop_timeout', 5.0).value)
        self.length = self.declare_parameter('vehicle.length', 4.62).value
        self.width = self.declare_parameter('vehicle.width', 1.82).value
        self.rear = self.declare_parameter('vehicle.rear_overhang', 0.90).value
        self.extended = self.declare_parameter('extended', False).value
        self.label = self.declare_parameter('label', '').value
        self.lag, self.cte2 = [], []
        # Phase 8 M4c: the same errors measured with the LOCALIZATION ESTIMATE the controller sees
        # (/localization/odom) instead of ground truth, and the localization error itself.
        self.estimate_errors = self.declare_parameter('estimate_errors', False).value
        self.est = None
        self.lag_est, self.cte_est, self.loc_along, self.loc_across = [], [], [], []
        # M4d: separate the localization NOISE (estimate vs truth at the SAME stamp) from STALENESS
        # (truth time minus the latest estimate's stamp, i.e. the pose age a subscriber sees)
        self.gt_hist = {}                      # stamp_ns -> (x, y, yaw), recent ground truth
        self.est_hist = {}                     # stamp_ns -> (x, y), recent estimates
        self.noise_along, self.noise_across, self.est_age = [], [], []
        self.est_stamp = None
        if not road_file:
            self.get_logger().error('parameter road_file is required')
            sys.exit(2)
        with open(road_file) as f:
            self.road = yaml.safe_load(f)['/**']['ros__parameters']['road']
        self.wp = np.column_stack([self.road['x'], self.road['y']])
        seg = np.diff(self.wp, axis=0)
        self.s_wp = np.concatenate([[0.0], np.cumsum(np.hypot(seg[:, 0], seg[:, 1]))])
        ob = self.road.get('obstacles', {})
        self.obstacles = [obb(x, y, yaw, 0.5 * l, 0.5 * w) for x, y, yaw, l, w in zip(
            ob.get('x', []), ob.get('y', []), ob.get('yaw', []), ob.get('length', []), ob.get('width', []))]
        self.traj = None
        self.fallbacks = 0
        self.cte, self.speeds = [], []
        self.min_clear, self.collisions = math.inf, 0
        self.t0 = None
        self.s0 = None
        self.last = None
        self.moved = False
        self.stopped_since = None
        self.done = False
        self.create_subscription(Trajectory, '/local_planning/trajectory', self.on_traj, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, 50)
        if self.estimate_errors:
            self.create_subscription(Odometry, '/localization/odom', self.on_est, 50)
        self.traffic = []          # latest traffic truth: list of obb tuples
        self.traffic_lead = []     # (x, y, yaw, length, speed) per vehicle
        self.min_gap, self.min_ttc = math.inf, math.inf
        self.has_traffic = bool(self.road.get('traffic'))
        self.n_traj, self.n_refined, self.n_emergency = 0, 0, 0
        self.cmd_a, self.gt_v = [], []   # (t, a) per plan; (t, v) ground truth
        if self.has_traffic:
            self.create_subscription(PredictedObjects, '/traffic/ground_truth', self.on_traffic, 10)
        self.get_logger().info(f"monitoring road '{self.road['name']}' ({len(self.obstacles)} obstacles)")

    def on_traffic(self, msg):
        self.traffic = []
        self.traffic_lead = []
        for o in msg.objects:
            st = o.states[0]
            self.traffic.append(obb(st.x, st.y, st.yaw, 0.5 * o.length, 0.5 * o.width))
            self.traffic_lead.append((st.x, st.y, st.yaw, o.length, math.hypot(st.vx, st.vy)))

    def on_traj(self, msg):
        self.traj = msg
        if msg.source == 'fallback_brake':
            self.fallbacks += 1
        self.n_traj += 1
        self.n_refined += msg.source == 'frenet_refined'
        self.n_emergency += msg.source == 'frenet_emergency'
        if len(msg.points) > 1 and msg.source != 'fallback_brake':
            st = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            self.cmd_a.append((st, msg.points[1].a))   # commanded acceleration of each plan

    def s_of(self, x, y):
        i = int(np.argmin(np.hypot(self.wp[:, 0] - x, self.wp[:, 1] - y)))
        return float(self.s_wp[i])

    def on_gt(self, msg):
        if self.done:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        p = msg.pose.pose
        x, y = p.position.x, p.position.y
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        v = msg.twist.twist.linear.x
        if self.t0 is None:
            self.t0, self.s0 = t, self.s_of(x, y)
        # exact clearance (body rectangle centred rear_axle + (L/2 - rear) along heading)
        off = 0.5 * self.length - self.rear
        car = obb(x + off * math.cos(yaw), y + off * math.sin(yaw), yaw, 0.5 * self.length, 0.5 * self.width)
        for o in self.obstacles + self.traffic:
            sep = sat_separation(car, o)
            self.min_clear = min(self.min_clear, sep)
            if sep <= 0.0:
                self.collisions += 1
        # bumper gap and time-to-collision to the vehicle ahead in the same lane (straight roads)
        front = x + (self.length - self.rear) * math.cos(yaw)
        for (ox, oy, oyaw, olen, ov) in self.traffic_lead:
            if abs(oy - y) < 0.5 * float(self.road['lane_width']) and ox > x:
                gap = ox - 0.5 * olen - front
                self.min_gap = min(self.min_gap, gap)
                if v > ov + 0.1:
                    self.min_ttc = min(self.min_ttc, gap / (v - ov))
        # signed lateral distance to the latest planned trajectory polyline (left positive)
        if self.traj is not None and len(self.traj.points) >= 2:
            pts = np.array([[pt.x, pt.y] for pt in self.traj.points])
            a, b = pts[:-1], pts[1:]
            ab = b - a
            l2 = np.maximum((ab ** 2).sum(1), 1e-12)
            u = np.clip(((np.array([x, y]) - a) * ab).sum(1) / l2, 0.0, 1.0)
            proj = a + ab * u[:, None]
            dist = np.hypot(proj[:, 0] - x, proj[:, 1] - y)
            k = int(np.argmin(dist))
            sign = math.copysign(1.0, ab[k, 0] * (y - a[k, 1]) - ab[k, 1] * (x - a[k, 0]))
            self.cte.append(sign * float(dist[k]))
        if self.extended and self.traj is not None and len(self.traj.points) >= 2:
            self.track_errors(t, x, y)
            if self.estimate_errors:
                ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                self.gt_hist[ns] = (x, y, yaw)
                if len(self.gt_hist) > 400:
                    for k in sorted(self.gt_hist)[:100]:
                        del self.gt_hist[k]
                self.match(ns)
                if self.est_stamp is not None:
                    self.est_age.append(t - self.est_stamp)
            if self.estimate_errors and self.est is not None:
                ex, ey = self.est
                self.track_errors(t, ex, ey, self.lag_est, self.cte_est)
                self.loc_along.append(math.cos(yaw) * (ex - x) + math.sin(yaw) * (ey - y))
                self.loc_across.append(-math.sin(yaw) * (ex - x) + math.cos(yaw) * (ey - y))
        self.speeds.append(v)
        self.gt_v.append((t, v))
        s = self.s_of(x, y)
        self.last = (t - self.t0, s - self.s0, v)
        self.moved = self.moved or v > 1.0
        self.stopped_since = (self.stopped_since or t) if (self.moved and abs(v) < 0.05) else None
        reason = None
        if s > self.s_wp[-1] - 80.0:
            reason = 'reached end of road'
        elif self.stopped_since is not None and t - self.stopped_since > self.stop_timeout:
            reason = f'stopped for {self.stop_timeout:g} s'
        elif t - self.t0 > self.max_time:
            reason = 'time limit'
        if reason:
            self.finish(reason)

    def on_est(self, msg):
        p = msg.pose.pose
        self.est = (p.position.x, p.position.y)
        ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.est_stamp = ns * 1e-9
        self.est_hist[ns] = (p.position.x, p.position.y)
        if len(self.est_hist) > 400:
            for k in sorted(self.est_hist)[:100]:
                del self.est_hist[k]
        self.match(ns)

    def match(self, ns):
        """Time-aligned localization error at stamp ns, once both truth and estimate have arrived (either
        order; each stamp counted once)."""
        g, e = self.gt_hist.get(ns), self.est_hist.get(ns)
        if g is None or e is None:
            return
        gx, gy, gyaw = g
        ex, ey = e[0] - gx, e[1] - gy
        self.noise_along.append(math.cos(gyaw) * ex + math.sin(gyaw) * ey)
        self.noise_across.append(-math.sin(gyaw) * ex + math.cos(gyaw) * ey)
        del self.est_hist[ns]

    def track_errors(self, t, x, y, lag_list=None, cte_list=None):
        """Phase 8: lag and robust cross-track error against the active plan (rear axle = base_link)."""
        lag_list = self.lag if lag_list is None else lag_list
        cte_list = self.cte2 if cte_list is None else cte_list
        tr = self.traj
        st = tr.header.stamp.sec + 1e-9 * tr.header.stamp.nanosec
        pts = np.array([[p.t, p.x, p.y, p.yaw] for p in tr.points])
        tau = t - st
        # plan position at this time (held at the ends)
        xr = np.interp(tau, pts[:, 0], pts[:, 1])
        yr = np.interp(tau, pts[:, 0], pts[:, 2])
        k = int(np.clip(np.searchsorted(pts[:, 0], tau), 1, len(pts) - 1))
        w = np.clip((tau - pts[k - 1, 0]) / max(pts[k, 0] - pts[k - 1, 0], 1e-9), 0.0, 1.0)
        dyaw = math.atan2(math.sin(pts[k, 3] - pts[k - 1, 3]), math.cos(pts[k, 3] - pts[k - 1, 3]))
        yr_ = pts[k - 1, 3] + w * dyaw
        lag_list.append(math.cos(yr_) * (x - xr) + math.sin(yr_) * (y - yr))
        # cross-track: drop repeated points, closest point, offset across the plan's heading there
        keep = [0]
        for i in range(1, len(pts)):
            if math.hypot(pts[i, 1] - pts[keep[-1], 1], pts[i, 2] - pts[keep[-1], 2]) > 1e-3:
                keep.append(i)
        q = pts[keep]
        if len(q) == 1:
            hy = q[0, 3]
            cte_list.append(-math.sin(hy) * (x - q[0, 1]) + math.cos(hy) * (y - q[0, 2]))
            return
        a, b = q[:-1, 1:3], q[1:, 1:3]
        ab = b - a
        l2 = np.maximum((ab ** 2).sum(1), 1e-12)
        u = np.clip(((np.array([x, y]) - a) * ab).sum(1) / l2, 0.0, 1.0)
        proj = a + ab * u[:, None]
        j = int(np.argmin(np.hypot(proj[:, 0] - x, proj[:, 1] - y)))
        dh = math.atan2(math.sin(q[j + 1, 3] - q[j, 3]), math.cos(q[j + 1, 3] - q[j, 3]))
        hy = q[j, 3] + u[j] * dh
        cte_list.append(-math.sin(hy) * (x - proj[j, 0]) + math.cos(hy) * (y - proj[j, 1]))

    def comfort(self):
        """Executed jerk: commanded (consecutive plans' acceleration at their next sample, as in the
        library benchmark) and truth (Gazebo speed averaged in 0.1 s bins, differentiated twice)."""
        out = {}
        ca = self.cmd_a
        j = [(ca[i][1] - ca[i - 1][1]) / (ca[i][0] - ca[i - 1][0]) for i in range(1, len(ca))
             if 0.05 < ca[i][0] - ca[i - 1][0] < 0.25]
        out['cmd_jerk_max'] = max(map(abs, j)) if j else math.nan
        out['cmd_jerk_rms'] = math.sqrt(sum(x * x for x in j) / len(j)) if j else math.nan
        if len(self.gt_v) > 30:
            t = np.array([p[0] for p in self.gt_v])
            v = np.array([p[1] for p in self.gt_v])
            edges = np.arange(t[0], t[-1], 0.1)
            idx = np.digitize(t, edges)
            vb = np.array([v[idx == k].mean() for k in range(1, len(edges)) if np.any(idx == k)])
            jt = np.diff(vb, 2) / 0.01
            out['truth_jerk_max'] = float(np.abs(jt).max()) if len(jt) else math.nan
            out['truth_jerk_rms'] = float(np.sqrt(np.mean(jt ** 2))) if len(jt) else math.nan
        else:
            out['truth_jerk_max'] = out['truth_jerk_rms'] = math.nan
        out['refined_frac'] = self.n_refined / self.n_traj if self.n_traj else 0.0
        return out

    def finish(self, reason):
        self.done = True
        cm = self.comfort()
        cte = np.abs(np.array(self.cte)) if self.cte else np.array([np.nan])
        rms = float(np.sqrt(np.mean(np.array(self.cte) ** 2))) if self.cte else math.nan
        dur, dist, v_end = self.last if self.last else (0.0, 0.0, 0.0)
        clr = self.min_clear if (self.obstacles or self.has_traffic) else math.nan
        log = self.get_logger()
        log.info(f"RUN '{self.road['name']}' finished: {reason}")
        log.info(f'  duration {dur:.1f} s, distance {dist:.1f} m, final speed {v_end:.2f} m/s, '
                 f'max speed {max(self.speeds):.2f} m/s')
        log.info(f'  cross-track error (truth vs plan): RMS {rms:.3f} m, max {np.nanmax(cte):.3f} m, '
                 f'p95 {np.nanpercentile(cte, 95):.3f} m')
        log.info(f'  min exact clearance {clr:.2f} m, collision samples {self.collisions}, '
                 f'planner fallbacks {self.fallbacks}, planned emergency stops {self.n_emergency}')
        if self.has_traffic:
            log.info(f'  traffic: min gap to in-lane lead {self.min_gap:.2f} m, min TTC {self.min_ttc:.2f} s')
        if self.extended:
            lag = np.array(self.lag) if self.lag else np.array([np.nan])
            c2 = np.array(self.cte2) if self.cte2 else np.array([np.nan])
            ext = (float(np.sqrt(np.nanmean(c2 ** 2))), float(np.nanmax(np.abs(c2))),
                   float(np.sqrt(np.nanmean(lag ** 2))), float(max(0.0, np.nanmax(lag))))
            log.info(f'  tracking ({self.label}): cross-track RMS {ext[0]:.4f} m, max {ext[1]:.4f} m; '
                     f'lag RMS {ext[2]:.4f} m, max ahead of plan {ext[3]:.4f} m')
            if self.estimate_errors and self.lag_est:
                r = lambda a: float(np.sqrt(np.mean(np.array(a) ** 2)))   # noqa: E731
                est = (r(self.cte_est), r(self.lag_est), r(self.loc_across), r(self.loc_along))
                log.info(f'  vs ESTIMATE ({self.label}): cross-track RMS {est[0]:.4f} m, lag RMS {est[1]:.4f} m; '
                         f'localization error RMS across {est[2]:.4f} m, along {est[3]:.4f} m')
                if self.noise_along:
                    age = np.array(self.est_age) * 1000.0
                    log.info(f'  localization decomposed: time-aligned noise RMS along {r(self.noise_along):.4f} m, '
                             f'across {r(self.noise_across):.4f} m ({len(self.noise_along)} matched stamps); '
                             f'estimate age at truth samples median {np.median(age):.1f} ms, max {age.max():.1f} ms')
        log.info(f"  comfort: commanded jerk max {cm['cmd_jerk_max']:.2f} rms {cm['cmd_jerk_rms']:.3f}, "
                 f"truth jerk max {cm['truth_jerk_max']:.2f} rms {cm['truth_jerk_rms']:.3f} m/s^3, "
                 f"refined plans {100 * cm['refined_frac']:.1f} %")
        if self.csv:
            new = not os.path.exists(self.csv)
            with open(self.csv, 'a') as f:
                if new:
                    f.write('road,reason,duration_s,distance_m,final_speed,max_speed,cte_rms,cte_max,'
                            'cte_p95,min_clearance,collision_samples,fallbacks,min_gap,min_ttc,cmd_jerk_max,'
                            'cmd_jerk_rms,truth_jerk_max,truth_jerk_rms,refined_frac,emergency_cycles'
                            + (',controller,track_cte_rms,track_cte_max,lag_rms,ahead_max' if self.extended else '')
                            + '\n')
                f.write(f"{self.road['name']},{reason},{dur:.2f},{dist:.2f},{v_end:.3f},"
                        f'{max(self.speeds):.3f},{rms:.4f},{np.nanmax(cte):.4f},'
                        f'{np.nanpercentile(cte, 95):.4f},{clr:.3f},{self.collisions},{self.fallbacks},'
                        f'{self.min_gap:.3f},{self.min_ttc:.3f},{cm["cmd_jerk_max"]:.3f},'
                        f'{cm["cmd_jerk_rms"]:.4f},{cm["truth_jerk_max"]:.3f},{cm["truth_jerk_rms"]:.4f},'
                        f'{cm["refined_frac"]:.3f},{self.n_emergency}'
                        + (f',{self.label},{ext[0]:.4f},{ext[1]:.4f},{ext[2]:.4f},{ext[3]:.4f}'
                           if self.extended else '') + '\n')
            log.info(f'  appended to {self.csv}')


def main():
    rclpy.init()
    node = Monitor()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if node.speeds:
            node.finish('interrupted')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
