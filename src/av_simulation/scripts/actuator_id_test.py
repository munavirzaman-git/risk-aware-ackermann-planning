#!/usr/bin/env python3
"""Phase 8 M4a: identify the Gazebo vehicle's actuator dynamics as seen by a tracking controller.

The controllers command (steering angle, speed) on /control/ackermann_cmd. The vehicle interface's
CommandShaper rate-limits the steering (max_steer_rate) and slews the speed setpoint (max_accel /
max_decel); these limits are KNOWN and reproduced here exactly. What is NOT known, and what M3/M3b
showed decides how well each controller works, is what happens after that:

  speed:    v(t) = first-order lag tau_v of setpoint(t - d_v)
  steering: delta(t) = first-order lag tau_s of rate_limited(cmd(t - d_s))

The test drives a scripted sequence at the controllers' rate (20 Hz) in the empty world: speed steps
0 -> 3 -> 8 -> 3 m/s, then at 5 m/s steering steps 0 -> +A -> -A -> 0, then stops. Measured: speed
from /ground_truth/odom; steering twice, from the steering joint (/joint_states, inverse Ackermann:
the actuator itself) and from the yaw rate, atan(L r / v) (what moves the vehicle, tyres included).
(d, tau) are fitted by least squares on a grid. Also reported: steady-state yaw-rate gain
r / (v tan(delta_joint) / L) (1 = kinematic; < 1 = understeer the kinematic model does not have).

Braking capability (added after the first run, which showed deceleration capped at 4.8 m/s^2 against a
commanded 6): the slope of the measured speed during each deceleration, and the rear-wheel slip
(rolling speed omega R vs vehicle speed). A traction (friction) limit shows as large slip; a limit in
the commanded wheel speeds would show as no slip.

Run with the simulation up (no scenario needed):
  ros2 run av_simulation actuator_id_test.py --ros-args -p use_sim_time:=true \\
      --params-file $(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml \\
      -p out_prefix:=docs/results/phase8_m4_actuator_id
Self-test of the fitting (no ROS):  actuator_id_test.py --selftest
"""

import math
import sys

import numpy as np

DT = 0.01   # resampling grid [s]


# ---------------------------------------------------------------------------------------------
# models and fitting (no ROS)

def slew(t, cmd, up, down, x0=0.0):
    """CommandShaper speed setpoint: slew towards cmd (zero-order hold) at +up / -down."""
    out = np.empty_like(cmd)
    x = x0
    for i in range(len(t)):
        if i > 0:
            h = t[i] - t[i - 1]
            x += np.clip(cmd[i - 1] - x, -down * h, up * h)
        out[i] = x
    return out


def rate_limit(t, cmd, rate, x0=0.0):
    return slew(t, cmd, rate, rate, x0)


def shift(t, x, d):
    """x(t - d) by linear interpolation (held at the start)."""
    return np.interp(t - d, t, x, left=x[0])


def lag_bank(t, u, taus):
    """First-order lags of u for many time constants at once: rows = time, cols = tau (0 = none)."""
    taus = np.asarray(taus)
    y = np.empty((len(t), len(taus)))
    y[0] = u[0]
    for i in range(1, len(t)):
        h = t[i] - t[i - 1]
        a = np.where(taus > 0, h / np.maximum(taus, 1e-9), 1.0)
        a = np.minimum(a, 1.0)
        y[i] = y[i - 1] + a * (u[i] - y[i - 1])
    return y


def fit_delay_lag(t, driver, measured, mask, delays, taus):
    """Grid least squares: measured ~ lag_tau(driver(t - d)). Returns d, tau, rms, rms_table."""
    best = (None, None, np.inf)
    table = np.full((len(delays), len(taus)), np.nan)
    for i, d in enumerate(delays):
        y = lag_bank(t, shift(t, driver, d), taus)
        rms = np.sqrt(np.mean((y[mask] - measured[mask, None]) ** 2, axis=0))
        table[i] = rms
        j = int(np.argmin(rms))
        if rms[j] < best[2]:
            best = (d, taus[j], rms[j])
    return best[0], best[1], best[2], table


def sensitivity(table, delays, taus, factor=1.1):
    """Range of d and tau whose RMS is within factor x the best (how sharply they are identified)."""
    ok = table <= factor * np.nanmin(table)
    di, ti = np.nonzero(ok)
    return (delays[di].min(), delays[di].max()), (taus[ti].min(), taus[ti].max())


DELAYS = np.round(np.arange(0.0, 0.3001, 0.005), 3)
TAUS = np.round(np.arange(0.0, 1.0001, 0.005), 3)


def fit_speed(t, cmd, v, up, down):
    sp = slew(t, cmd, up, down, x0=v[0])
    mask = np.ones_like(t, dtype=bool)
    d, tau, rms, tab = fit_delay_lag(t, sp, v, mask, DELAYS, TAUS)
    return d, tau, rms, sensitivity(tab, DELAYS, TAUS)


def fit_steer(t, cmd, delta, rate, mask):
    rl = rate_limit(t, cmd, rate, x0=delta[0])
    d, tau, rms, tab = fit_delay_lag(t, rl, delta, mask, DELAYS, TAUS)
    return d, tau, rms, sensitivity(tab, DELAYS, TAUS)


def selftest():
    """Recover known (d, tau) from synthetic data with sensor noise."""
    rng = np.random.default_rng(1)
    t = np.arange(0.0, 30.0, DT)
    cmd_v = np.where(t < 2, 0, np.where(t < 8, 3, np.where(t < 14, 8, np.where(t < 20, 3, 0)))).astype(float)
    cmd_v = shift(t, cmd_v, 0.0)
    cmd_s = np.where(t < 5, 0, np.where(t < 8, 0.15, np.where(t < 11, -0.15, 0))).astype(float)
    ok = True
    for d_true, tau_true in [(0.0, 0.0), (0.05, 0.2), (0.12, 0.35)]:
        sp = slew(t, cmd_v, 2.5, 6.0)
        v = lag_bank(t, shift(t, sp, d_true), [tau_true])[:, 0] + rng.normal(0, 0.01, t.size)
        d, tau, rms, (dr, tr) = fit_speed(t, cmd_v, v, 2.5, 6.0)
        good = abs(d - d_true) <= 0.011 and abs(tau - tau_true) <= 0.021
        ok &= good
        print(f'speed  true d {d_true:.3f} tau {tau_true:.3f} -> fit d {d:.3f} tau {tau:.3f} '
              f'rms {rms:.4f} (d {dr[0]:.3f}-{dr[1]:.3f}, tau {tr[0]:.3f}-{tr[1]:.3f}) {"ok" if good else "FAIL"}')
        rl = rate_limit(t, cmd_s, 0.6)
        s = lag_bank(t, shift(t, rl, d_true), [tau_true])[:, 0] + rng.normal(0, 0.002, t.size)
        mask = t > 4.0
        d, tau, rms, (dr, tr) = fit_steer(t, cmd_s, s, 0.6, mask)
        good = abs(d - d_true) <= 0.011 and abs(tau - tau_true) <= 0.021
        ok &= good
        print(f'steer  true d {d_true:.3f} tau {tau_true:.3f} -> fit d {d:.3f} tau {tau:.3f} '
              f'rms {rms:.5f} (d {dr[0]:.3f}-{dr[1]:.3f}, tau {tr[0]:.3f}-{tr[1]:.3f}) {"ok" if good else "FAIL"}')
    print('SELFTEST', 'PASSED' if ok else 'FAILED')
    return 0 if ok else 1


# ---------------------------------------------------------------------------------------------
# ROS test

def left_to_bicycle(dl, L, W):
    tl = math.tan(dl)
    return math.atan(L * tl / (L + 0.5 * W * tl))


def run_ros():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    class ActuatorId(Node):

        def __init__(self):
            super().__init__('actuator_id_test')
            self.L = self.declare_parameter('vehicle.wheelbase', 2.865).value
            self.W = self.declare_parameter('vehicle.track_width', 1.54).value
            self.rate_max = self.declare_parameter('vehicle.max_steer_rate', 0.6).value
            self.R = self.declare_parameter('vehicle.wheel_radius', 0.305).value
            self.up = self.declare_parameter('vehicle.max_accel', 2.5).value
            self.down = self.declare_parameter('vehicle.max_decel', 6.0).value
            self.amp = self.declare_parameter('steer_amplitude', 0.15).value
            self.out = self.declare_parameter('out_prefix', 'actuator_id').value
            self.cmd_hz = self.declare_parameter('command_rate_hz', 20.0).value
            # (duration, speed, steer)
            self.seq = [(2.0, 0.0, 0.0), (6.0, 3.0, 0.0), (6.0, 8.0, 0.0), (6.0, 3.0, 0.0),
                        (4.0, 5.0, 0.0), (3.0, 5.0, self.amp), (3.0, 5.0, -self.amp),
                        (3.0, 5.0, 0.0), (4.0, 0.0, 0.0)]
            self.pub = self.create_publisher(AckermannDriveStamped, '/control/ackermann_cmd', 10)
            self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 100)
            self.create_subscription(JointState, '/joint_states', self.on_js, 100)
            self.create_timer(1.0 / self.cmd_hz, self.on_timer)
            self.t0 = None
            self.cmds, self.odom, self.js = [], [], []
            self.done = False

        def now_s(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def target(self, t):
            acc = 0.0
            for dur, v, s in self.seq:
                acc += dur
                if t < acc:
                    return v, s
            return None

        def on_timer(self):
            if self.done:
                return
            if self.t0 is None:
                if self.now_s() <= 0.0:
                    return
                self.t0 = self.now_s()
            t = self.now_s() - self.t0
            tgt = self.target(t)
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            if tgt is None:
                self.pub.publish(msg)
                self.done = True
                return
            msg.drive.speed, msg.drive.steering_angle = float(tgt[0]), float(tgt[1])
            self.pub.publish(msg)
            self.cmds.append((t, tgt[0], tgt[1]))

        def stamp(self, m):
            return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec - self.t0

        def on_odom(self, m):
            if self.t0 is None or self.done:
                return
            tw = m.twist.twist
            self.odom.append((self.stamp(m), math.hypot(tw.linear.x, tw.linear.y), tw.angular.z))

        def on_js(self, m):
            if self.t0 is None or self.done:
                return
            try:
                il = m.name.index('steer_fl_joint')
                wl = m.name.index('wheel_rl_joint')
                wr = m.name.index('wheel_rr_joint')
            except ValueError:
                return
            w = 0.5 * (m.velocity[wl] + m.velocity[wr]) if len(m.velocity) > max(wl, wr) else float('nan')
            self.js.append((self.stamp(m), left_to_bicycle(m.position[il], self.L, self.W), w))

    rclpy.init()
    node = ActuatorId()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    log = node.get_logger()
    if len(node.odom) < 200 or len(node.js) < 200 or len(node.cmds) < 100:
        log.error(f'too few samples (odom {len(node.odom)}, joints {len(node.js)}, cmds {len(node.cmds)})')
        return 1
    c, o, j = np.asarray(node.cmds), np.asarray(node.odom), np.asarray(node.js)
    t = np.arange(max(c[0, 0], o[0, 0], j[0, 0]), min(c[-1, 0], o[-1, 0], j[-1, 0]), DT)
    # commands are piecewise constant between publications (zero-order hold)
    idx = np.clip(np.searchsorted(c[:, 0], t, side='right') - 1, 0, len(c) - 1)
    cmd_v, cmd_s = c[idx, 1], c[idx, 2]
    v = np.interp(t, o[:, 0], o[:, 1])
    r = np.interp(t, o[:, 0], o[:, 2])
    dj = np.interp(t, j[:, 0], j[:, 1])
    wheel_v = np.interp(t, j[:, 0], j[:, 2]) * node.R   # rear wheels' rolling speed
    L = node.L
    np.savetxt(node.out + '.csv', np.column_stack([t, cmd_v, cmd_s, v, r, dj, wheel_v]), delimiter=',',
               header='t,cmd_speed,cmd_steer,speed,yaw_rate,steer_joint,rear_wheel_speed', comments='',
               fmt='%.6f')

    lines = []
    d, tau, rms, (dr, tr) = fit_speed(t, cmd_v, v, node.up, node.down)
    lines.append(f'speed:           delay {d:.3f} s, lag tau {tau:.3f} s, rms {rms:.4f} m/s '
                 f'(within 10 %: delay {dr[0]:.3f}-{dr[1]:.3f}, tau {tr[0]:.3f}-{tr[1]:.3f})')
    res = {'speed_delay': d, 'speed_tau': tau}
    t_steer0 = sum(s[0] for s in node.seq[:4]) + 1.0   # steering segment, after the 5 m/s settle
    mask = (t > t_steer0) & (t < t_steer0 + 12.0) & (v > 3.0)
    d, tau, rms, (dr, tr) = fit_steer(t, cmd_s, dj, node.rate_max, mask)
    lines.append(f'steering joint:  delay {d:.3f} s, lag tau {tau:.3f} s, rms {rms:.5f} rad '
                 f'(within 10 %: delay {dr[0]:.3f}-{dr[1]:.3f}, tau {tr[0]:.3f}-{tr[1]:.3f})')
    res.update(steer_joint_delay=d, steer_joint_tau=tau)
    de = np.arctan(L * r / np.maximum(v, 0.5))
    d, tau, rms, (dr, tr) = fit_steer(t, cmd_s, de, node.rate_max, mask)
    lines.append(f'steering yaw:    delay {d:.3f} s, lag tau {tau:.3f} s, rms {rms:.5f} rad '
                 f'(within 10 %: delay {dr[0]:.3f}-{dr[1]:.3f}, tau {tr[0]:.3f}-{tr[1]:.3f})')
    res.update(steer_yaw_delay=d, steer_yaw_tau=tau)
    # steady-state yaw gain: last second of each steering hold
    gains = []
    acc = sum(s[0] for s in node.seq[:5])
    for dur in (node.seq[5][0], node.seq[6][0]):
        acc += dur
        m = (t > acc - 1.0) & (t < acc - 0.05)
        kin = v[m] * np.tan(dj[m]) / L
        gains.append(float(np.mean(r[m]) / np.mean(kin)))
    lines.append(f'steady-state yaw-rate gain (measured / kinematic): {gains[0]:.3f} (+A), {gains[1]:.3f} (-A)')
    # braking: measured deceleration and rear-wheel slip in each speed decrease
    sp = slew(t, cmd_v, node.up, node.down, x0=v[0])
    dv = np.gradient(v, t)
    braking = (np.gradient(sp, t) < -0.5) & (v > 0.5)
    seg_starts = np.flatnonzero(braking & ~np.r_[False, braking[:-1]])
    for k in seg_starts:
        e = k
        while e + 1 < len(t) and braking[e + 1]:
            e += 1
        m = np.arange(k + 5, max(k + 6, e - 5))   # interior of the braking phase
        slip = (wheel_v[m] - v[m]) / np.maximum(v[m], 0.5)
        lines.append(f'braking from {v[k]:.1f} m/s at t {t[k]:.1f} s: measured decel {-np.mean(dv[m]):.2f} m/s^2 '
                     f'(commanded {node.down:.1f}); rear-wheel slip mean {np.nanmean(slip):+.3f} '
                     f'(wheel speed {np.nanmean(wheel_v[m]):.2f} vs vehicle {np.mean(v[m]):.2f} m/s)')
        res[f'decel_from_{v[k]:.0f}'] = float(-np.mean(dv[m]))
    for ln in lines:
        log.info(ln)
    with open(node.out + '.yaml', 'w') as f:
        f.write('# Phase 8 M4a: identified actuator dynamics (actuator_id_test.py)\n')
        for k, val in res.items():
            f.write(f'{k}: {val:.3f}\n')
        f.write(f'yaw_gain: {np.mean(gains):.3f}\n')
    log.info(f'wrote {node.out}.csv and {node.out}.yaml')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    sys.exit(run_ros())
