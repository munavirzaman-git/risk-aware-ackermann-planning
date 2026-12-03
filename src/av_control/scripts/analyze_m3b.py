#!/usr/bin/env python3
"""Phase 8 M3b: MPC v2 (absolute speed setpoint; delay compensation where told) vs the M3 record.

    analyze_m3b.py M3_DIR M3B_DIR [--exact-only] [--out summary.csv]

1. Consistency: where an M3b condition is the same plant and knowledge as an M3 condition (everything
   except the "told" delay rows), Pure Pursuit and Stanley must reproduce M3 bit for bit; only the MPC
   changed. Any difference is reported.
2. References with would-be planner resets per controller (PP / ST / MPC v2 / MPC v1).
3. Per metric: medians PP / ST / MPC v2 / MPC v1 and paired Wilcoxon v2-ST, v2-PP, v2-v1, Holm over all
   tests. In "told" delay rows EVERY controller is delay-compensated; MPC v1 has no counterpart there.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_m3 import load, flagged, METRICS  # noqa: E402
from analyze_tracking import holm, wilcoxon  # noqa: E402

ORDER = ['v2_nominal', 'v2_lag015_told', 'v2_lag030_told', 'v2_lag050_told', 'v2_lag015_untold',
         'v2_lag030_untold', 'v2_lag050_untold', 'v2_steer010', 'v2_steer020', 'v2_delay005_untold',
         'v2_delay010_untold', 'v2_delay015_untold', 'v2_delay005_told', 'v2_delay010_told',
         'v2_delay015_told', 'v2_combined_untold', 'v2_combined_told']
CHECK = ['cte_rms', 'cte_max', 'lag_rms', 'ahead_max', 'jerk_rms', 'steer_rate_rms', 'would_reset']


def m3_name(c):
    if '_told' in c and 'delay' in c or c == 'v2_combined_told':
        return None
    n = c[3:]
    n = n.replace('_untold', '') if (n.startswith('delay') or n.startswith('combined')) else n
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('m3_dir')
    ap.add_argument('m3b_dir')
    ap.add_argument('--exact-only', action='store_true')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    v1, v2 = load(a.m3_dir), load(a.m3b_dir)
    conds = [c for c in ORDER if c in v2]
    missing = [c for c in ORDER if c not in v2]
    if missing:
        print('MISSING conditions:', ', '.join(missing))

    # 1) consistency
    diff = total = 0
    for c in conds:
        m = m3_name(c)
        if m is None or m not in v1:
            continue
        for k, r in v2[c].items():
            if k[2] == 'mpc':
                continue
            o = v1[m].get(k)
            if o is None:
                diff += 1
                continue
            for f in CHECK:
                total += 1
                diff += r[f] != o[f]
    print(f'== consistency: PP/Stanley in M3b vs the same M3 conditions: {diff} of {total} fields differ '
          '(must be 0)')

    # 2) resets
    nref = len({(k[0], k[1]) for k in v2[conds[0]]}) if conds else 0
    print(f'\n== references with would-be planner resets (of {nref}): PP / ST / MPC v2 / MPC v1')
    for c in conds:
        cnt = {}
        for ctl in ('pure_pursuit', 'stanley', 'mpc'):
            cnt[ctl] = sum(1 for k, r in v2[c].items() if k[2] == ctl and int(r['would_reset']) > 0)
        m = m3_name(c)
        v1c = (sum(1 for k, r in v1[m].items() if k[2] == 'mpc' and int(r['would_reset']) > 0)
               if m and m in v1 else '-')
        mpc = [r for k, r in v2[c].items() if k[2] == 'mpc']
        fb = sum(int(r['fallbacks']) for r in mpc)
        print(f'  {c:20s} {cnt["pure_pursuit"]:4d} {cnt["stanley"]:4d} {cnt["mpc"]:4d} {str(v1c):>4s}'
              f'   MPC v2 fallbacks {fb}')

    # 3) metrics
    tests = []

    def rows_for(c, ctl, key, subset, drop):
        src = v1[m3_name(c)] if ctl == 'mpc_v1' else v2[c]
        name = 'mpc' if ctl == 'mpc_v1' else ctl
        return {(k[0], k[1]): float(r[key]) for k, r in src.items()
                if k[2] == name and (subset is None or k[0] in subset) and (k[0], k[1]) not in drop}

    blocks = []
    for key, label, subset in METRICS:
        lines = []
        for c in conds:
            m = m3_name(c)
            has_v1 = m is not None and m in v1
            drop = set()
            if a.exact_only:
                drop = flagged(v2[c]) | (flagged(v1[m]) if has_v1 else set())
            ctls = ['pure_pursuit', 'stanley', 'mpc'] + (['mpc_v1'] if has_v1 else [])
            vals = {ctl: rows_for(c, ctl, key, subset, drop) for ctl in ctls}
            med = {ctl: ((float(np.median(list(v.values()))), float(np.max(list(v.values()))))
                         if v else (math.nan, math.nan)) for ctl, v in vals.items()}
            cells = []
            for other in ('stanley', 'pure_pursuit', 'mpc_v1'):
                if other not in vals:
                    cells.append(None)
                    continue
                keys = sorted(set(vals['mpc']) & set(vals[other]))
                p, eff = wilcoxon([vals['mpc'][k] - vals[other][k] for k in keys])
                tests.append([c, key, 'mpc_v2', other, len(keys), p, eff])
                cells.append(len(tests) - 1)
            lines.append((c, med, cells))
        blocks.append((key, label, lines))
    adj = holm([t[5] for t in tests])
    for t, pa in zip(tests, adj):
        t.append(pa)

    def cell(i):
        if i is None:
            return f"{'':>2s} {'':>7s}"
        t = tests[i]
        if math.isnan(t[7]):
            return f"{'=':>2s} {'-':>7s}"
        return f"{'<' if t[6] < 0 else '>':>2s} {t[7]:7.4f}"

    for key, label, lines in blocks:
        worst = key == 'ahead_max'
        print(f'\n== {label}' + ('   (median | worst)' if worst else '   (median)'))
        w = 17 if worst else 9
        print(f"{'condition':20s}" + ''.join(f'{n:>{w}s}' for n in ('PP', 'ST', 'MPC v2', 'MPC v1'))
              + '    v2-ST p_holm    v2-PP p_holm    v2-v1 p_holm')
        for c, med, cells in lines:
            txt = ''
            for ctl in ('pure_pursuit', 'stanley', 'mpc', 'mpc_v1'):
                if ctl not in med:
                    txt += f"{'-':>{w}s}"
                elif worst:
                    txt += f'{med[ctl][0]:8.4f}|{med[ctl][1]:8.4f}'
                else:
                    txt += f'{med[ctl][0]:9.4f}'
            print(f'{c:20s}{txt}   ' + '    '.join(cell(i) for i in cells))
    print(f"\n'<' MPC v2 lower (better for every metric here), '>' higher, '=' identical; {len(tests)} tests "
          'Holm-corrected together' + (' ; --exact-only' if a.exact_only else ''))
    if a.out:
        with open(a.out, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['condition', 'metric', 'a', 'b', 'n', 'p', 'effect', 'p_holm'])
            wr.writerows(tests)
        print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
