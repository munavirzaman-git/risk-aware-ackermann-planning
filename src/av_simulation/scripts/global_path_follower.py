#!/usr/bin/env python3
"""Drives the car along a Hybrid A* path (Phase 3) in Gazebo, forward and reverse.

Phase 3 planned and displayed Hybrid A* paths but nothing drove them; this node closes that loop for
the parking / U-turn / narrow-passage scenarios (Phase 10, README media):
  1. once localization is available, sends the scenario goal to the global planner (/goal_pose);
  2. splits the returned path (/planning/global_path) into segments of one driving direction;
  3. follows each segment with a curvature feed-forward + lateral/heading feedback law on the rear
     axle (valid in reverse too), pre-steering while standing at each gear change, and slowing to a
     stop at the segment end and at the goal;
  4. logs "goal reached" with the final position and heading error, and the smallest TRUE clearance
     between the car and any obstacle over the whole drive (from /ground_truth/odom; a test-harness
     measurement, not used for control).
Speeds are low (2.0 m/s forward, 1.2 m/s reverse), as for manoeuvring.

  sub /localization/odom, /planning/global_path (transient local)
  pub /goal_pose, /control/ackermann_cmd
"""

import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from av_interfaces.msg import GlobalPath
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


def rect(cx, cy, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * dx - s * dy, cy + s * dx + c * dy)
            for dx, dy in ((length / 2, width / 2), (-length / 2, width / 2),
                           (-length / 2, -width / 2), (length / 2, -width / 2))]


def _seg_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / max(ax * ax + ay * ay, 1e-12)))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def _overlap(A, B):
    for poly in (A, B):
        for i in range(4):
            ex, ey = poly[(i + 1) % 4][0] - poly[i][0], poly[(i + 1) % 4][1] - poly[i][1]
            nx, ny = -ey, ex
            pa = [nx * x + ny * y for x, y in A]
            pb = [nx * x + ny * y for x, y in B]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def clearance(A, B):
    """Distance between two convex quadrilaterals (0 if they touch or overlap)."""
    if _overlap(A, B):
        return 0.0
    return min(min(_seg_dist(p, Q[i], Q[(i + 1) % 4]) for p in P for i in range(4))
               for P, Q in ((A, B), (B, A)))


def split_segments(points):
    """[(x, y, yaw, s, direction, curvature)] -> segments, each a list of points of one direction."""
    segs = []
    for p in points:
        if not segs or segs[-1][0][4] != p[4]:
            segs.append([])
        segs[-1].append(p)
    # share the cusp point: each segment starts where the previous one ended
    for i in range(1, len(segs)):
        if segs[i - 1][-1][:2] != segs[i][0][:2]:
            segs[i].insert(0, segs[i - 1][-1][:4] + (segs[i][0][4], segs[i][0][5]))
    return [s for s in segs if len(s) >= 2]


class SegmentTracker:
    """Pure pursuit along one segment; pure Python so it can be tested without ROS."""

    def __init__(self, seg, wheelbase, max_steer, v_fwd=1.5, v_rev=1.0, decel=0.6, steer_rate=0.6,
                 dt=0.05, steer0=0.0):
        self.seg = seg
        self.dir = seg[0][4]
        self.L = wheelbase
        self.max_steer = max_steer
        self.v_cruise = v_fwd if self.dir > 0 else v_rev
        self.decel = decel
        self.w = 0.9          # [1/m] convergence rate per metre travelled
        self.zeta = 0.9
        self.preview = 0.4    # [m] curvature preview: covers the steering-rate lag
        # The vehicle steers at most steer_rate (vehicle interface); Hybrid A* paths switch between
        # full-lock arcs. Slow down so the wheels can turn in time over the next metre (drivers do
        # the same when parking); steer_est models the actual angle (the command is slewed).
        self.steer_rate = steer_rate
        self.dt = dt
        self.steer_est = steer0
        self.cum = [0.0]
        for a, b in zip(seg, seg[1:]):
            self.cum.append(self.cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.idx = 0

    def length(self):
        return self.cum[-1]

    def start_steer(self):
        """Steering angle for the segment's first metre (applied while standing, before moving off)."""
        k = [p[5] for p, c in zip(self.seg, self.cum) if c <= 1.0]
        kappa = sum(k) / len(k) if k else self.seg[0][5]
        return max(-self.max_steer, min(self.max_steer, math.atan(self.L * kappa)))

    def _point_at(self, s):
        """Point at arc length s; beyond the end, straight along the last direction of travel."""
        if s >= self.cum[-1]:
            a, b = self.seg[-2], self.seg[-1]
            h = math.atan2(b[1] - a[1], b[0] - a[0])
            over = s - self.cum[-1]
            return b[0] + over * math.cos(h), b[1] + over * math.sin(h)
        i = max(0, min(len(self.cum) - 2, next(k for k in range(1, len(self.cum)) if self.cum[k] >= s) - 1))
        seg_len = self.cum[i + 1] - self.cum[i]
        u = (s - self.cum[i]) / seg_len if seg_len > 0 else 0.0
        a, b = self.seg[i], self.seg[i + 1]
        return a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])

    def command(self, x, y, yaw):
        """-> (steer, signed speed, remaining distance).

        Path-following law on the rear axle, valid forward and in reverse: in terms of distance
        travelled |s|, the lateral error e_y and heading error e_psi obey e_y'' = kappa - kappa_ref, so
            kappa = kappa_ref(s + preview) - 2 zeta w sign(v) e_psi - w^2 e_y
        gives critically damped convergence over ~1/w metres. (Plain pure pursuit cut the short,
        tight U-turn segments by up to 1.4 m in a kinematic test with the Gazebo steering rate.)
        """
        best, best_d = self.idx, float('inf')
        for k in range(self.idx, min(len(self.seg), self.idx + 60)):   # progress is monotonic
            d = math.hypot(self.seg[k][0] - x, self.seg[k][1] - y)
            if d < best_d:
                best, best_d = k, d
        self.idx = best
        p = self.seg[best]
        rem = self.cum[-1] - self.cum[best]
        e_y = -math.sin(p[2]) * (x - p[0]) + math.cos(p[2]) * (y - p[1])
        e_psi = math.atan2(math.sin(yaw - p[2]), math.cos(yaw - p[2]))
        kappa_ref = self._kappa_at(self.cum[best] + self.preview)
        kappa = kappa_ref - 2.0 * self.zeta * self.w * self.dir * e_psi - self.w * self.w * e_y
        steer = max(-self.max_steer, min(self.max_steer, math.atan(self.L * kappa)))
        v = min(self.v_cruise, math.sqrt(2.0 * self.decel * max(rem, 0.0)))
        for ds in (0.25, 0.5, 0.75, 1.0):   # steering needed ahead vs. time to get there
            d_need = abs(math.atan(self.L * self._kappa_at(self.cum[best] + ds)) - self.steer_est)
            if d_need > 0.05:
                v = min(v, self.steer_rate * ds / d_need)
        v = max(v, 0.15) if rem > 0.12 else v
        self.steer_est += max(-self.steer_rate * self.dt, min(self.steer_rate * self.dt, steer - self.steer_est))
        if rem <= 0.12:
            v = 0.0
        return steer, self.dir * v, rem

    def _kappa_at(self, s):
        if s >= self.cum[-1]:
            return self.seg[-1][5]
        k = next(i for i in range(1, len(self.cum)) if self.cum[i] >= s)
        return self.seg[k][5]


class GlobalPathFollower(Node):

    def __init__(self):
        super().__init__('global_path_follower')
        self.goal = self.declare_parameter('scenario.goal', [0.0, 0.0, 0.0]).value
        self.L = self.declare_parameter('vehicle.wheelbase', 2.865).value
        self.max_steer = self.declare_parameter('vehicle.max_steer', 0.55).value
        self.start_delay = self.declare_parameter('start_delay', 3.0).value
        self.veh_len = self.declare_parameter('vehicle.length', 4.62).value
        self.veh_wid = self.declare_parameter('vehicle.width', 1.82).value
        self.rear_ovh = self.declare_parameter('vehicle.rear_overhang', 0.90).value
        ob = {k: self.declare_parameter(f'scenario.obstacles.{k}', [0.0]).value
              for k in ('x', 'y', 'yaw', 'length', 'width')}
        self.obstacles = [rect(*v) for v in zip(ob['x'], ob['y'], ob['yaw'], ob['length'], ob['width'])]
        self.min_clearance = float('inf')
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 20)
        self.cmd_pub = self.create_publisher(AckermannDriveStamped, '/control/ackermann_cmd', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GlobalPath, '/planning/global_path', self.on_path, latched)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, 20)
        self.odom = None
        self.t_first_odom = None
        self.goal_sent = False
        self.segments = []
        self.tracker = None
        self.presteer = False
        self.k = 0
        self.wait_until = None
        self.done = False
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'global path follower: goal {self.goal}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.odom = msg
        if self.t_first_odom is None:
            self.t_first_odom = self.now()

    def on_truth(self, msg):
        if self.done or not self.obstacles:
            return
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        off = 0.5 * self.veh_len - self.rear_ovh   # rear axle -> body centre
        car = rect(p.position.x + off * math.cos(yaw), p.position.y + off * math.sin(yaw), yaw,
                   self.veh_len, self.veh_wid)
        self.min_clearance = min(self.min_clearance, min(clearance(car, o) for o in self.obstacles))

    def on_path(self, msg):
        pts = [(p.x, p.y, p.yaw, p.s, int(p.direction), p.curvature) for p in msg.points]
        self.segments = split_segments(pts)
        self.k = 0
        self.tracker = SegmentTracker(self.segments[0], self.L, self.max_steer) if self.segments else None
        self.presteer = self.tracker is not None   # turn the wheels to the first segment before moving
        self.get_logger().info(f'path: {msg.length:.1f} m, {len(self.segments)} segments, '
                               f'{msg.gear_switches} gear changes')

    def pose(self):
        p = self.odom.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return p.position.x, p.position.y, yaw

    def publish(self, steer, speed):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drive.steering_angle = float(steer)
        m.drive.speed = float(speed)
        self.cmd_pub.publish(m)

    def tick(self):
        if self.odom is None:
            return
        if not self.goal_sent:
            if self.now() - self.t_first_odom >= self.start_delay:
                g = PoseStamped()
                g.header.frame_id = 'map'
                g.header.stamp = self.get_clock().now().to_msg()
                g.pose.position.x, g.pose.position.y = float(self.goal[0]), float(self.goal[1])
                g.pose.orientation.z = math.sin(0.5 * self.goal[2])
                g.pose.orientation.w = math.cos(0.5 * self.goal[2])
                self.goal_pub.publish(g)
                self.goal_sent = True
                self.get_logger().info('goal sent to the global planner')
            self.publish(0.0, 0.0)
            return
        if self.tracker is None or self.done:
            self.publish(0.0, 0.0)
            return
        x, y, yaw = self.pose()
        v_now = math.hypot(self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y)   # any frame
        if self.presteer:
            target = self.tracker.start_steer()
            self.tracker.steer_est += max(-0.6 * 0.05, min(0.6 * 0.05, target - self.tracker.steer_est))
            self.publish(target, 0.0)
            self.presteer = abs(self.tracker.steer_est - target) > 0.02
            return
        if self.wait_until is not None:          # standing still at a gear change: pre-steer
            nxt = self.segments[self.k + 1]
            target = SegmentTracker(nxt, self.L, self.max_steer).start_steer()
            est = self.tracker.steer_est
            self.tracker.steer_est += max(-0.6 * 0.05, min(0.6 * 0.05, target - est))
            self.publish(target, 0.0)
            if self.now() >= self.wait_until and abs(self.tracker.steer_est - target) < 0.02:
                self.wait_until = None
                self.k += 1
                self.tracker = SegmentTracker(nxt, self.L, self.max_steer, steer0=self.tracker.steer_est)
                self.get_logger().info(f'segment {self.k + 1}/{len(self.segments)} '
                                       f'({"forward" if self.tracker.dir > 0 else "reverse"})')
            return
        steer, v, rem = self.tracker.command(x, y, yaw)
        if v == 0.0 and abs(v_now) < 0.05:
            if self.k + 1 < len(self.segments):
                self.wait_until = self.now() + 0.8
            else:
                ex = math.hypot(x - self.goal[0], y - self.goal[1])
                eyaw = math.atan2(math.sin(yaw - self.goal[2]), math.cos(yaw - self.goal[2]))
                self.get_logger().info(f'PATH FOLLOWER: goal reached, position error {ex:.2f} m, '
                                       f'heading error {math.degrees(eyaw):.1f} deg, '
                                       f'min true clearance to obstacles {self.min_clearance:.2f} m')
                self.done = True
        self.publish(steer, v)


def main():
    rclpy.init()
    node = GlobalPathFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:   # a timer firing while the launch shuts the context down; not during a run
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
