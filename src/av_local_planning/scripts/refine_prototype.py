#!/usr/bin/env python3
"""Phase 6 M1: trajectory-refinement prototype (CasADi + IPOPT) on dumped planning cycles.

For each dumped cycle, the chosen Frenet candidate is refined by a nonlinear program:
  states  X_k = [x, y, yaw, v, delta]  (k = 0..N),  inputs U_k = [a, delta_dot]  (k = 0..N-1)
  dynamics: kinematic bicycle, RK4, dt = 0.1 s (same model as av_core)      X_0 fixed
  cost:   w_track |p - p_ref|^2 + w_v (v - v_ref)^2 + w_jerk ((a_k - a_{k-1})/dt)^2
        + w_sr delta_dot^2 + w_sa ((delta_dot_k - delta_dot_{k-1})/dt)^2 + w_lat (v^2 tan(delta)/L)^2
  hard:   |delta| <= delta_max, |delta_dot| <= rate_max, a in [-b, a_max], 0 <= v <= v_max,
          |v^2 tan(delta)/L| <= a_y_lim, trust region around the candidate: |lat dev| <= 0.5 m,
          |lon dev| <= 1.0 m
The result is then RE-CHECKED independently (vehicle limits, road edges, exact clearance to static
and predicted moving obstacles no worse than the candidate's or above the margin, terminal speed);
only accepted refinements count. Prototype re-check: simplified mirror of the planner's checks.

  ~/venvs/av_opt/bin/python refine_prototype.py cases.jsonl [--csv out.csv] [--max N]
"""

import argparse
import json
import math
import time

import casadi as ca
import numpy as np

# vehicle and limits (must match av_core/config/vehicle_params.yaml and FrenetPlannerConfig)
L, LENGTH, WIDTH, REAR = 2.865, 4.62, 1.82, 0.90
DELTA_MAX, RATE_MAX = 0.55, 0.6
A_MAX, B_MAX, V_MAX, AY_LIM = 2.5, 6.0, 15.0, 4.0
DT, N = 0.1, 60
TR_LAT, TR_LON = 0.5, 1.0
W = dict(track=1.0, v=0.5, jerk=0.05, sr=2.0, sa=0.2, lat=0.02)
STATIC_MARGIN, DYN_MARGIN = 0.3, 0.5


def build_solver():
    x = ca.SX.sym('x', 5)
    u = ca.SX.sym('u', 2)
    f = ca.Function('f', [x, u], [ca.vertcat(x[3] * ca.cos(x[2]), x[3] * ca.sin(x[2]),
                                             x[3] * ca.tan(x[4]) / L, u[0], u[1])])
    def rk4(xk, uk):
        k1 = f(xk, uk)
        k2 = f(xk + DT / 2 * k1, uk)
        k3 = f(xk + DT / 2 * k2, uk)
        k4 = f(xk + DT * k3, uk)
        return xk + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    X = ca.SX.sym('X', 5, N + 1)
    U = ca.SX.sym('U', 2, N)
    P = ca.SX.sym('P', 5 + 5 * (N + 1) + 1)    # x0, refs (x, y, v, cos, sin), a_prev
    x0 = P[0:5]
    R = ca.reshape(P[5:5 + 5 * (N + 1)], 5, N + 1)
    a_prev = P[-1]
    g, lbg, ubg = [X[:, 0] - x0], [0] * 5, [0] * 5
    J = 0
    for k in range(N):
        g.append(X[:, k + 1] - rk4(X[:, k], U[:, k]))
        lbg += [0] * 5
        ubg += [0] * 5
        a_last = a_prev if k == 0 else U[0, k - 1]
        J += W['jerk'] * ((U[0, k] - a_last) / DT) ** 2 + W['sr'] * U[1, k] ** 2
        if k > 0:
            J += W['sa'] * ((U[1, k] - U[1, k - 1]) / DT) ** 2
    for k in range(1, N + 1):
        dx, dy = X[0, k] - R[0, k], X[1, k] - R[1, k]
        c, s = R[3, k], R[4, k]
        lat, lon = -s * dx + c * dy, c * dx + s * dy
        ay = X[3, k] ** 2 * ca.tan(X[4, k]) / L
        J += W['track'] * (dx ** 2 + dy ** 2) + W['v'] * (X[3, k] - R[2, k]) ** 2 + W['lat'] * ay ** 2
        g += [lat, lon, ay]
        lbg += [-TR_LAT, -TR_LON, -AY_LIM]
        ubg += [TR_LAT, TR_LON, AY_LIM]
    w = ca.vertcat(ca.reshape(X, -1, 1), ca.reshape(U, -1, 1))
    lbx = [-ca.inf, -ca.inf, -ca.inf, 0.0, -DELTA_MAX] * (N + 1) + [-B_MAX, -RATE_MAX] * N
    ubx = [ca.inf, ca.inf, ca.inf, V_MAX, DELTA_MAX] * (N + 1) + [A_MAX, RATE_MAX] * N
    nlp = {'x': w, 'f': J, 'g': ca.vertcat(*g), 'p': P}
    opts = {'print_time': 0, 'ipopt.print_level': 0, 'ipopt.max_iter': 200, 'ipopt.tol': 1e-6,
            'ipopt.max_cpu_time': 0.5, 'ipopt.sb': 'yes'}
    return ca.nlpsol('refine', 'ipopt', nlp, opts), lbx, ubx, lbg, ubg


def obb_corners(x, y, yaw, hl, hw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def sat(a, b):
    """Separating-axis separation of two oriented boxes (cx, cy, yaw, hl, hw); <= 0 means overlap."""
    best = -math.inf
    axes = [(math.cos(a[2]), math.sin(a[2])), (-math.sin(a[2]), math.cos(a[2])),
            (math.cos(b[2]), math.sin(b[2])), (-math.sin(b[2]), math.cos(b[2]))]
    d = (b[0] - a[0], b[1] - a[1])
    for ux, uy in axes:
        def r(o):
            return (o[3] * abs(ux * math.cos(o[2]) + uy * math.sin(o[2])) +
                    o[4] * abs(-ux * math.sin(o[2]) + uy * math.cos(o[2])))
        best = max(best, abs(ux * d[0] + uy * d[1]) - r(a) - r(b))
    return best


def body(x, y, yaw):
    off = 0.5 * LENGTH - REAR
    return (x + off * math.cos(yaw), y + off * math.sin(yaw), yaw, 0.5 * LENGTH, 0.5 * WIDTH)


def clearance(xs, ys, yaws, case):
    st = math.inf
    for o in case['static']:
        ob = (o['x'], o['y'], o['yaw'], o['hl'], o['hw'])
        for x, y, yaw in zip(xs, ys, yaws):
            st = min(st, sat(body(x, y, yaw), ob))
    dy_ = math.inf
    for o in case['dynamic']:
        n = len(o['x'])
        for k, (x, y, yaw) in enumerate(zip(xs, ys, yaws)):
            j = min(k, n - 1)
            dy_ = min(dy_, sat(body(x, y, yaw), (o['x'][j], o['y'][j], o['yaw'][j], 0.5 * o['length'], 0.5 * o['width'])))
    return st, dy_


def road_ok(xs, ys, yaws, road):
    wx, wy = np.asarray(road['x']), np.asarray(road['y'])
    lw, lanes = road['lane_width'], road['lanes']
    lo, hi = -0.5 * lw, (lanes - 0.5) * lw
    seg = np.column_stack([np.diff(wx), np.diff(wy)])
    for x, y, yaw in zip(xs, ys, yaws):
        for cx, cy in obb_corners(*body(x, y, yaw)):
            dxy = np.column_stack([cx - wx[:-1], cy - wy[:-1]])
            l2 = (seg ** 2).sum(1)
            u = np.clip((dxy * seg).sum(1) / l2, 0, 1)
            proj = dxy - seg * u[:, None]
            i = int(np.argmin((proj ** 2).sum(1)))
            d = (seg[i, 0] * dxy[i, 1] - seg[i, 1] * dxy[i, 0]) / math.sqrt(l2[i])
            if d < lo - 1e-6 or d > hi + 1e-6:
                return False
    return True


def metrics(a, sr, v, delta):
    jerk = np.diff(a) / DT
    sa = np.diff(sr) / DT
    ay = v ** 2 * np.tan(delta) / L
    return dict(jerk_max=np.abs(jerk).max(), jerk_rms=math.sqrt((jerk ** 2).mean()),
                sr_rms=math.sqrt((sr ** 2).mean()), sa_max=np.abs(sa).max(), ay_max=np.abs(ay).max())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cases')
    ap.add_argument('--csv', default='')
    ap.add_argument('--max', type=int, default=0)
    args = ap.parse_args()
    solver, lbx, ubx, lbg, ubg = build_solver()
    roads, rows = {}, []
    n = 0
    for line in open(args.cases):
        d = json.loads(line)
        if d['type'] == 'road':
            roads[d['run']] = d
            continue
        if args.max and n >= args.max:
            break
        n += 1
        c = d['candidate']
        cx, cy, cyaw = np.array(c['x']), np.array(c['y']), np.array(c['yaw'])
        cv, ca_, ck = np.array(c['v']), np.array(c['a']), np.array(c['kappa'])
        cdel = np.arctan(L * ck)
        csr = np.diff(cdel) / DT
        x0 = [cx[0], cy[0], cyaw[0], cv[0], cdel[0]]
        ref = np.vstack([cx, cy, cv, np.cos(cyaw), np.sin(cyaw)])
        p = np.concatenate([x0, ref.T.ravel(), [ca_[0]]])
        # warm start from the candidate
        Xg = np.vstack([cx, cy, cyaw, cv, cdel])
        Ug = np.vstack([ca_[:N], np.clip(csr, -RATE_MAX, RATE_MAX)])
        w0 = np.concatenate([Xg.T.ravel(), Ug.T.ravel()])
        t0 = time.perf_counter()
        sol = solver(x0=w0, p=p, lbx=lbx, ubx=ubx, lbg=lbg, ubg=ubg)
        solve_ms = 1e3 * (time.perf_counter() - t0)
        status = solver.stats()['return_status']
        w = sol['x'].full().ravel()
        X = w[:5 * (N + 1)].reshape(N + 1, 5).T
        U = w[5 * (N + 1):].reshape(N, 2).T
        # independent re-check
        reasons = []
        if status not in ('Solve_Succeeded', 'Solved_To_Acceptable_Level'):
            reasons.append('solver:' + status)
        if np.abs(X[4]).max() > DELTA_MAX + 1e-4 or np.abs(U[1]).max() > RATE_MAX * 1.02 + 1e-4:
            reasons.append('steering')
        if U[0].max() > A_MAX + 1e-4 or U[0].min() < -B_MAX - 1e-4 or X[3].min() < -1e-4:
            reasons.append('accel/speed')
        if np.abs(X[3] ** 2 * np.tan(X[4]) / L).max() > AY_LIM + 1e-3:
            reasons.append('lateral accel')
        # judged relative to the candidate: the planner's own (grid-based) edge check accepted the
        # candidate, so only a refinement that breaks an edge the candidate respects is rejected
        if not road_ok(X[0], X[1], X[2], roads[d['run']]) and road_ok(cx, cy, cyaw, roads[d['run']]):
            reasons.append('road edge')
        st_c, dy_c = clearance(cx, cy, cyaw, d)
        st_r, dy_r = clearance(X[0], X[1], X[2], d)
        if st_r < min(st_c, STATIC_MARGIN) - 1e-6 or dy_r < min(dy_c, DYN_MARGIN) - 1e-6:
            reasons.append('clearance')
        if X[3, -1] > cv[-1] + 0.1:
            reasons.append('terminal speed')
        mc = metrics(ca_[:N], csr, cv, cdel)
        mr = metrics(U[0], U[1], X[3], X[4])
        dev = np.hypot(X[0] - cx, X[1] - cy)
        rows.append(dict(run=d['run'], t=d['t'], family=d['run'].rsplit('_', 1)[0], status=status,
                         accepted=not reasons, reason=';'.join(reasons), solve_ms=solve_ms,
                         dev_mean=dev.mean(), dev_max=dev.max(),
                         **{k + '_cand': v for k, v in mc.items()}, **{k + '_ref': v for k, v in mr.items()}))
    fams = sorted({r['family'] for r in rows})
    # "active" cycles: the candidate does something (manoeuvre, braking, curve entry); in plain
    # cruising the candidate is already perfectly smooth and medians would hide every effect
    for r in rows:
        r['active'] = r['jerk_max_cand'] > 0.5 or r['sr_rms_cand'] > 0.01 or r['ay_max_cand'] > 1.0
    print(f"\n{'family':18s} {'cases':>5s} {'active':>6s} {'accept':>7s} {'t_med':>6s} {'t_p95':>6s}  "
          f"{'jerk_max':>13s} {'jerk_rms':>13s} {'steer_rate':>13s} {'ay_max':>11s} {'dev':>5s}")
    for fam in fams + ['ALL']:
        rs = [r for r in rows if fam == 'ALL' or r['family'] == fam]
        act = [r for r in rs if r['active'] and r['accepted']]
        t = np.array([r['solve_ms'] for r in rs])
        acc = sum(r['accepted'] for r in rs)
        def mean(k):
            return np.mean([r[k] for r in act]) if act else math.nan
        print(f"{fam:18s} {len(rs):5d} {sum(r['active'] for r in rs):6d} {100 * acc / len(rs):6.1f}% "
              f"{np.median(t):6.1f} {np.percentile(t, 95):6.1f}  "
              f"{mean('jerk_max_cand'):6.2f}>{mean('jerk_max_ref'):<6.2f} {mean('jerk_rms_cand'):6.2f}>{mean('jerk_rms_ref'):<6.2f} "
              f"{mean('sr_rms_cand'):6.3f}>{mean('sr_rms_ref'):<6.3f} {mean('ay_max_cand'):5.2f}>{mean('ay_max_ref'):<5.2f} "
              f"{mean('dev_mean'):5.2f}")
    rej = {}
    for r in rows:
        for x in filter(None, r['reason'].split(';')):
            rej[x] = rej.get(x, 0) + 1
    print('rejections:', rej if rej else 'none')
    print('metric columns: candidate>refined, MEAN over accepted ACTIVE cycles (manoeuvre/braking/curve);')
    print('jerk [m/s^3], steer_rate RMS [rad/s], ay_max [m/s^2], dev = mean deviation from candidate [m];')
    print('t = solve time [ms] over all cases; accept = passed the independent re-check')
    if args.csv:
        keys = list(rows[0].keys())
        with open(args.csv, 'w') as f:
            f.write(','.join(keys) + '\n')
            for r in rows:
                f.write(','.join(str(r[k]) for k in keys) + '\n')
        print('CSV written to', args.csv)


if __name__ == '__main__':
    main()
