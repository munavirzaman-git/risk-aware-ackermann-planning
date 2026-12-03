#!/usr/bin/env python3
"""Phase 8: paired comparison of tracking controllers (output of tracking_benchmark).

Per scenario and metric: median of each controller, and paired two-sided Wilcoxon signed-rank tests
(same reference = same planner run) for MPC vs Pure Pursuit, MPC vs Stanley and Stanley vs Pure
Pursuit, Holm-corrected over the whole family of tests. Also reports MPC solve time, fallbacks, and
the replay validity check (would_reset must be 0 for the plan replay to be exact).

    analyze_tracking.py tracking_benchmark.csv [--out summary.csv] [--exact-only]

--exact-only drops every reference on which ANY controller would have triggered a planner reset
(the replay is exact only without resets), for all three controllers, so the pairs stay paired.

The Wilcoxon and Holm implementations are the ones used in Phase 7 (av_local_planning/scripts/
analyze_risk_experiment.py), validated against scipy there.
"""
import argparse
import csv
import math
from collections import defaultdict

import numpy as np


def wilcoxon(d):
    d = np.asarray([x for x in d if abs(x) > 1e-9])
    n = len(d)
    if n < 6:
        return math.nan, math.nan
    a = np.abs(d)
    order = np.argsort(a)
    ranks = np.empty(n)
    i = 0
    tie_term = 0.0
    while i < n:
        j = i
        while j + 1 < n and abs(a[order[j + 1]] - a[order[i]]) < 1e-12:
            j += 1
        r = 0.5 * (i + j) + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = r
        t = j - i + 1
        tie_term += t ** 3 - t
        i = j + 1
    wp = ranks[d > 0].sum()
    wm = ranks[d < 0].sum()
    mean = n * (n + 1) / 4.0
    var = n * (n + 1) * (2 * n + 1) / 24.0 - tie_term / 48.0
    z = (wp - mean - 0.5 * np.sign(wp - mean)) / math.sqrt(var) if var > 0 else 0.0
    p = math.erfc(abs(z) / math.sqrt(2.0))
    return p, (wp - wm) / (wp + wm)


def holm(pvals):
    idx = [i for i, p in enumerate(pvals) if not math.isnan(p)]
    idx.sort(key=lambda i: pvals[i])
    out = [math.nan] * len(pvals)
    m, running = len(idx), 0.0
    for rank, i in enumerate(idx):
        running = max(running, min(1.0, (m - rank) * pvals[i]))
        out[i] = running
    return out


METRICS = [
    ('cte_rms', 'cross-track RMS [m]'),
    ('cte_max', 'cross-track max [m]'),
    ('lag_rms', 'lag RMS [m]'),
    ('ahead_max', 'max ahead of plan [m]'),
    ('heading_rms', 'heading RMS [rad]'),
    ('steer_rate_rms', 'steering rate RMS [rad/s]'),
    ('jerk_rms', 'jerk RMS [m/s^3]'),
]
PAIRS = [('mpc', 'pure_pursuit'), ('mpc', 'stanley'), ('stanley', 'pure_pursuit')]
SHORT = {'pure_pursuit': 'PP', 'stanley': 'ST', 'mpc': 'MPC'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--out', default='')
    ap.add_argument('--exact-only', action='store_true')
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.csv)))
    # references on which some controller would have triggered a planner reset
    flagged = defaultdict(list)
    for r in rows:
        if int(r['would_reset']) > 0:
            flagged[(r['scenario'], int(r['seed']))].append(
                f"{SHORT[r['controller']]} x{r['would_reset']} (dev {float(r['max_start_deviation']):.2f} m)")
    if flagged:
        print(f"references with would-be planner resets ({len(flagged)}): replay not exact after the reset")
        for (sc, seed), what in sorted(flagged.items()):
            print(f"  {sc} seed {seed}: {', '.join(what)}")
    if args.exact_only:
        rows = [r for r in rows if (r['scenario'], int(r['seed'])) not in flagged]
        print(f"--exact-only: {len(flagged)} references dropped (all controllers), {len(rows)} runs left")
    data = defaultdict(dict)          # (scenario, seed) -> controller -> row
    order = []
    for r in rows:
        key = (r['scenario'], int(r['seed']))
        data[key][r['controller']] = r
        if r['scenario'] not in order:
            order.append(r['scenario'])

    # validity and real-time summary
    resets = sum(int(r['would_reset']) for r in rows)
    fails = sum(int(r['failures']) for r in rows)
    dev = max(float(r['max_start_deviation']) for r in rows)
    mpc = [r for r in rows if r['controller'] == 'mpc']
    fb = sum(int(r['fallbacks']) for r in mpc)
    p95 = [float(r['solve_ms_p95']) for r in mpc]
    mx = [float(r['solve_ms_max']) for r in mpc]
    med = [float(r['solve_ms_median']) for r in mpc]
    r0 = rows[0]
    print(f"{len(rows)} runs, {len(data)} references; plant steer_tau {r0['plant_steer_tau']} delay "
          f"{r0['plant_delay']} speed_tau {r0['plant_speed_tau']} (model {r0['model_speed_tau']})")
    print(f"replay validity: would_reset = {resets} (must be 0), max deviation from a new plan's start "
          f"{dev:.3f} m (reset at 0.5 m); controller failures {fails}")
    status = defaultdict(int)
    for r in mpc:
        for item in r.get('fallback_status', '').split():
            k, n = item.rsplit(':', 1)
            status[k] += int(n)
    print(f"MPC: fallbacks {fb} {dict(status) if status else ''}; solve time per run: median of medians "
          f"{np.median(med):.2f} ms, worst p95 {max(p95):.2f} ms, worst max {max(mx):.2f} ms (budget 40 ms)")

    tests = []   # (scenario, metric, a, b, n, p, effect)
    for sc in order:
        keys = sorted(k for k in data if k[0] == sc and len(data[k]) == 3)
        for m, _ in METRICS:
            for a, b in PAIRS:
                d = [float(data[k][a][m]) - float(data[k][b][m]) for k in keys]
                p, eff = wilcoxon(d)
                tests.append([sc, m, a, b, len(keys), p, eff])
    adj = holm([t[5] for t in tests])
    for t, pa in zip(tests, adj):
        t.append(pa)

    summary = []
    for sc in order:
        keys = sorted(k for k in data if k[0] == sc and len(data[k]) == 3)
        print(f"\n== {sc} (n = {len(keys)})")
        print(f"{'metric':28s} {'PP':>8s} {'ST':>8s} {'MPC':>8s}   "
              + '  '.join(f"{SHORT[a]}-{SHORT[b]:<3s} p_holm" for a, b in PAIRS))
        for m, label in METRICS:
            meds = {c: float(np.median([float(data[k][c][m]) for k in keys])) for c in SHORT}
            cells = []
            for a, b in PAIRS:
                t = next(t for t in tests if t[0] == sc and t[1] == m and t[2] == a and t[3] == b)
                if math.isnan(t[7]):
                    cells.append(f"{'=':>6s} {'-':>6s}")   # all pairs identical (or < 6 differing)
                else:
                    sign = '<' if t[6] < 0 else '>'
                    cells.append(f"{sign:>6s} {t[7]:6.4f}")
                summary.append(dict(scenario=sc, metric=m, a=a, b=b, n=t[4], median_a=meds[a],
                                    median_b=meds[b], effect=t[6], p=t[5], p_holm=t[7]))
            print(f"{label:28s} {meds['pure_pursuit']:8.4f} {meds['stanley']:8.4f} {meds['mpc']:8.4f}   "
                  + '  '.join(cells))
    print("\n'<' : first controller lower (better for every metric here); '=' : identical in all pairs.")
    print(f"{len(tests)} tests, Holm-corrected together.")
    if args.out:
        with open(args.out, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
            w.writeheader()
            w.writerows(summary)
        print(f"wrote {args.out}")


if __name__ == '__main__':
    main()
