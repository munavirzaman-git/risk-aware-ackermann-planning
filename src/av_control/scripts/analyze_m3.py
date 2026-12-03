#!/usr/bin/env python3
"""Phase 8 M3: robustness of PP / Stanley / MPC to model mismatch, and baseline gain sensitivity.

Reads every <condition>.csv written by run_phase8_m3.sh.

Metrics (per run, then medians over runs):
  cross-track max   on the scenarios where the vehicle turns (curve_speed, blocked_lane, slow_lead_free)
  steering rate RMS on the same scenarios
  lag RMS, jerk RMS on all scenarios
  max ahead of plan on all scenarios: median AND worst case (being ahead = towards a hazard)
Paired two-sided Wilcoxon (same plan sequence) MPC vs Stanley and MPC vs Pure Pursuit per condition
and metric; baseline gain variants vs the MPC in the same plant. Holm over ALL tests of the sweep.

Replay validity: references on which any controller would have triggered a planner reset are listed
per condition; with --exact-only they are dropped (from all controllers of that comparison).

    analyze_m3.py DIR [--exact-only] [--out summary.csv]
"""
import argparse
import csv
import glob
import math
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_tracking import holm, wilcoxon  # noqa: E402  (same implementation as M2 / Phase 7)

TURNING = {'curve_speed', 'blocked_lane', 'slow_lead_free'}
MISMATCH = ['nominal', 'lag015_told', 'lag030_told', 'lag050_told', 'lag015_untold', 'lag030_untold',
            'lag050_untold', 'steer010', 'steer020', 'delay005', 'delay010', 'delay015', 'combined']
METRICS = [  # key, label, subset
    ('cte_max', 'cross-track max [m] (turning)', TURNING),
    ('steer_rate_rms', 'steering rate RMS [rad/s] (turning)', TURNING),
    ('lag_rms', 'lag RMS [m] (all)', None),
    ('ahead_max', 'max ahead of plan [m] (all)', None),
    ('jerk_rms', 'jerk RMS [m/s^3] (all)', None),
]
SHORT = {'pure_pursuit': 'PP', 'stanley': 'ST', 'mpc': 'MPC'}


def load(d):
    data = defaultdict(dict)   # condition -> (scenario, seed, controller) -> row
    for f in sorted(glob.glob(os.path.join(d, '*.csv'))):
        if os.path.basename(f).startswith('summary'):
            continue
        for r in csv.DictReader(open(f)):
            data[r['condition']][(r['scenario'], int(r['seed']), r['controller'])] = r
    return data


def flagged(rows):
    return {(k[0], k[1]) for k, r in rows.items() if int(r['would_reset']) > 0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--exact-only', action='store_true')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    data = load(a.dir)
    if 'nominal' not in data:
        sys.exit('no nominal condition found in ' + a.dir)

    # ---- validity ---------------------------------------------------------------------------
    print('== validity per condition (references with would-be planner resets, by controller; MPC)')
    for c in MISMATCH + sorted(k for k in data if k not in MISMATCH):
        if c not in data:
            print(f'  {c:20s} MISSING')
            continue
        rows = data[c]
        by = defaultdict(int)
        for k, r in rows.items():
            if int(r['would_reset']) > 0:
                by[SHORT[k[2]]] += 1
        mpc = [r for k, r in rows.items() if k[2] == 'mpc']
        extra = ''
        if mpc:
            fb = sum(int(r['fallbacks']) for r in mpc)
            p95 = max(float(r['solve_ms_p95']) for r in mpc)
            extra = f'MPC fallbacks {fb}, worst solve p95 {p95:.1f} ms (parallel run: wall time inflated)'
        refs = len({(k[0], k[1]) for k in rows})
        resets = ', '.join(f'{k} {n}' for k, n in sorted(by.items())) if by else 'none'
        print(f'  {c:20s} refs {refs:3d}  resets {resets:28s} {extra}')

    tests = []   # [label, condition, metric, a, b, n, p, effect]

    def paired(cond_a, ctrl_a, cond_b, ctrl_b, key, subset):
        ra, rb = data[cond_a], data[cond_b]
        drop = (flagged(ra) | flagged(rb)) if a.exact_only else set()
        keys = sorted({(k[0], k[1]) for k in ra if k[2] == ctrl_a and (k[0], k[1], ctrl_b) in rb})
        keys = [k for k in keys if k not in drop and (subset is None or k[0] in subset)]
        da = [float(ra[(k[0], k[1], ctrl_a)][key]) for k in keys]
        db = [float(rb[(k[0], k[1], ctrl_b)][key]) for k in keys]
        return keys, da, db

    def median_of(cond, ctrl, key, subset):
        rows = data[cond]
        drop = flagged(rows) if a.exact_only else set()
        v = [float(r[key]) for k, r in rows.items()
             if k[2] == ctrl and (k[0], k[1]) not in drop and (subset is None or k[0] in subset)]
        return (float(np.median(v)), float(np.max(v))) if v else (math.nan, math.nan)

    # ---- mismatch sweep ---------------------------------------------------------------------
    blocks = []
    for key, label, subset in METRICS:
        lines = []
        for c in MISMATCH:
            if c not in data:
                continue
            med = {ctl: median_of(c, ctl, key, subset) for ctl in SHORT}
            cells = []
            for other in ('stanley', 'pure_pursuit'):
                keys, dm, do = paired(c, 'mpc', c, other, key, subset)
                p, eff = wilcoxon([x - y for x, y in zip(dm, do)])
                tests.append([f'{c}: MPC-{SHORT[other]} {key}', c, key, 'mpc', other, len(keys), p, eff])
                cells.append(len(tests) - 1)
            lines.append((c, med, cells))
        blocks.append((key, label, lines))

    # ---- baseline gain sensitivity ------------------------------------------------------------
    gains = []
    for c in sorted(data):
        if not (c.startswith('pp_') or c.startswith('st_')):
            continue
        plant = 'combined' if c.endswith('_combined') else 'nominal'
        ctrl = 'pure_pursuit' if c.startswith('pp_') else 'stanley'
        rowcells = []
        for key, _, subset in METRICS:
            keys, dg, dm = paired(c, ctrl, plant, 'mpc', key, subset)
            p, eff = wilcoxon([x - y for x, y in zip(dg, dm)])
            tests.append([f'{c}: {SHORT[ctrl]}-MPC {key}', c, key, ctrl, 'mpc', len(keys), p, eff])
            rowcells.append((median_of(c, ctrl, key, subset), median_of(plant, 'mpc', key, subset),
                             len(tests) - 1))
        gains.append((c, plant, ctrl, rowcells))

    adj = holm([t[6] for t in tests])
    for t, pa in zip(tests, adj):
        t.append(pa)

    def cell(i):
        t = tests[i]
        if math.isnan(t[8]):
            return f"{'=':>2s} {'-':>7s}"
        return f"{'<' if t[7] < 0 else '>':>2s} {t[8]:7.4f}"

    for key, label, lines in blocks:
        worst = key == 'ahead_max'
        print(f'\n== {label}' + ('   (median | worst)' if worst else '   (median)'))
        hdr = f"{'condition':16s}" + ''.join(f'{n:>17s}' if worst else f'{n:>9s}' for n in ('PP', 'ST', 'MPC'))
        print(hdr + '   MPC-ST p_holm   MPC-PP p_holm')
        for c, med, cells in lines:
            vals = ''.join((f'{med[ctl][0]:8.4f}|{med[ctl][1]:8.4f}' if worst else f'{med[ctl][0]:9.4f}')
                           for ctl in SHORT)
            print(f'{c:16s}{vals}   {cell(cells[0])}   {cell(cells[1])}')

    print('\n== baseline gains vs MPC in the same plant (median gain variant | median MPC; sign: variant vs MPC)')
    print(f"{'condition':20s}" + ''.join(f'{k:>26s}' for k, _, _ in METRICS))
    for c, plant, ctrl, rowcells in gains:
        txt = ''.join(f'{g[0]:7.4f}|{m[0]:7.4f} {cell(i)}' for g, m, i in rowcells)
        print(f'{c:20s}{txt}')
    print("\n'<' first lower (better for every metric here), '>' higher, '=' identical; "
          f'{len(tests)} tests Holm-corrected together' + (' ; --exact-only' if a.exact_only else ''))

    if a.out:
        with open(a.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['test', 'condition', 'metric', 'a', 'b', 'n', 'p', 'effect', 'p_holm'])
            w.writerows(tests)
        print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
