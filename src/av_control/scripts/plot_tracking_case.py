#!/usr/bin/env python3
"""Phase 8: figure for one benchmark case, from tracking_benchmark --dump scenario:seed:PREFIX.

Top: cross-track error over time. Bottom: lag error over time (> 0: ahead of the plan).
(A path plot is not shown: at true scale, errors of tenths of a metre are invisible.)

    plot_tracking_case.py PREFIX [--out figure.png] [--title "..."]
"""
import argparse
import csv

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

CTRL = [('pure_pursuit', 'Pure Pursuit', '#c0392b'), ('stanley', 'Stanley', '#2471a3'),
        ('mpc', 'MPC', '#1e8449')]


def load(path):
    rows = list(csv.DictReader(open(path)))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('prefix')
    ap.add_argument('--out', default='')
    ap.add_argument('--title', default='')
    a = ap.parse_args()
    d = {c: load(f'{a.prefix}_{c}.csv') for c, _, _ in CTRL}
    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax = [None] + list(ax)
    ax[1].set_title(a.title or a.prefix)
    for c, name, col in CTRL:
        ax[1].plot(d[c]['t'], d[c]['cross_track'], color=col, lw=1.2, label=name)
        ax[2].plot(d[c]['t'], d[c]['lag_error'], color=col, lw=1.2, label=name)
    ax[1].set_ylabel('cross-track error [m]')
    ax[2].set_ylabel('lag error [m]\n(> 0: ahead of plan)')
    ax[2].set_xlabel('time [s]')
    for x in ax[1:]:
        x.axhline(0.0, color='0.6', lw=0.8)
        x.grid(alpha=0.3)
        x.legend(fontsize=8)
    fig.tight_layout()
    out = a.out or f'{a.prefix}.png'
    fig.savefig(out, dpi=150)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
