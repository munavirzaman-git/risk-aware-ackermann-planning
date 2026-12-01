#!/usr/bin/env python3
"""Phase 7 M3b: statistics of the risk-policy experiment (risk_experiment CSV).

Per condition (scenario x perception noise x friction), all policies are paired by seed.
  Safety:   runs with a collision (95 % upper bound when none: 1 - 0.05^(1/n), exact), 5th-percentile
            of min TTC and of min gap (the bad tail matters, not the mean), mean RSS-violation share,
            planned emergency stops, planner failures.
  Progress: paired differences hybrid - nominal and hybrid - worst-case: median difference, mean
            relative to the comparison, Wilcoxon signed-rank test (normal approximation with tie
            correction, zero differences dropped), rank-biserial effect size; Holm correction over
            all progress tests.

  python3 analyze_risk_experiment.py results.csv [--md summary.md]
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--md', default='')
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.csv)))
    groups = defaultdict(lambda: defaultdict(dict))
    for r in rows:
        groups[(r['scenario'], float(r['noise']), float(r['mu']))][r['policy']][int(r['seed'])] = r
    pols = ['nominal', 'worstcase', 'risk_hyb']
    lines, tests = [], []
    for key in sorted(groups):
        g = groups[key]
        seeds = sorted(set.intersection(*[set(g[p]) for p in pols if p in g]))
        if not seeds:
            continue
        val = {p: {f: np.array([float(g[p][s][f]) for s in seeds]) for f in
                   ('collisions', 'failures', 'emergency', 'min_ttc', 'min_gap', 'rss_violation_frac', 'distance')}
               for p in pols}
        n = len(seeds)
        row = {'key': key, 'n': n}
        for p in pols:
            v = val[p]
            ttc = np.where(np.isfinite(v['min_ttc']), v['min_ttc'], 1e3)
            gap = np.where(np.isfinite(v['min_gap']), v['min_gap'], 1e3)
            row[p] = dict(coll=int((v['collisions'] > 0).sum()), fail=int(v['failures'].sum()),
                          emer=int(v['emergency'].sum()), ttc5=float(np.percentile(ttc, 5)),
                          gap5=float(np.percentile(gap, 5)), rss=100 * float(v['rss_violation_frac'].mean()),
                          dist=float(v['distance'].mean()))
        for other in ('nominal', 'worstcase'):
            d = val['risk_hyb']['distance'] - val[other]['distance']
            p, rb = wilcoxon(d)
            row['d_' + other] = (float(np.median(d)), 100 * float(d.mean() / max(1e-9, val[other]['distance'].mean())), p, rb)
            tests.append((len(lines), other, p))
        lines.append(row)
    ph = holm([t[2] for t in tests])
    for (li, other, _), pa in zip(tests, ph):
        lines[li]['h_' + other] = pa
    out = []
    out.append('| scenario | noise | mu | n | collisions nom/wc/hyb | TTC p5 [s] nom/wc/hyb | gap p5 [m] nom/wc/hyb '
               '| RSS viol. % nom/wc/hyb | emer nom/wc/hyb | progress [m] nom/wc/hyb | hyb-nom: median, mean %, p_Holm '
               '| hyb-wc: median, mean %, p_Holm |')
    out.append('|' + '---|' * 12)
    tot = {p: [0, 0] for p in pols}
    for r in lines:
        s, nz, mu = r['key']
        for p in pols:
            tot[p][0] += r[p]['coll']
            tot[p][1] += r['n']
        f = lambda k: '/'.join(('%d' if k in ('coll', 'emer') else '%.1f' if k in ('rss', 'dist') else '%.2f') % r[p][k] for p in pols)
        dn, dw = r['d_nominal'], r['d_worstcase']
        out.append(f"| {s} | {nz:.2f} | {mu:.1f} | {r['n']} | {f('coll')} | {f('ttc5')} | {f('gap5')} | {f('rss')} | "
                   f"{f('emer')} | {f('dist')} | {dn[0]:+.1f} m, {dn[1]:+.1f} %, {r['h_nominal']:.2g} | "
                   f"{dw[0]:+.1f} m, {dw[1]:+.1f} %, {r['h_worstcase']:.2g} |")
    out.append('')
    for p in pols:
        k, n = tot[p]
        ub = 1 - 0.05 ** (1.0 / n) if k == 0 else math.nan
        out.append(f"{p}: runs with a collision {k} / {n}" + (f" (95 % upper bound on the rate: {100 * ub:.2f} %)" if k == 0 else ''))
    text = '\n'.join(out)
    print(text)
    if args.md:
        with open(args.md, 'w') as fh:
            fh.write(text + '\n')
        print('\nMarkdown written to', args.md)


if __name__ == '__main__':
    main()
