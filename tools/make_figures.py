#!/usr/bin/env python3
"""Phase 10 M1: README figures and key-results tables, from the logged results ONLY.

Reads the CSVs committed under docs/results/ (every one produced by a logged cclab run, see
docs/validation_log.md) and writes:
  docs/figures/phase7_risk_tradeoff.png   safety tail vs progress, 3 margin policies (2,160 library drives)
  docs/figures/phase8_tracking.png        cross-track error: replay benchmark vs Gazebo, 3 controllers
  docs/figures/phase9_faults.png          fault campaign: detection latency, planned vs actual stop
  docs/figures/phase9_headroom.png        validator headroom on 52,800 clean plans (0 false vetoes)
  docs/results/key_results.md             the numbers behind the README overview
No number is typed in by hand; percentiles use numpy's default (linear), as the original analyses.

  python3 tools/make_figures.py            (from the workspace root; needs numpy + matplotlib)
"""

import csv
import math
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

RES = 'docs/results'
FIG = 'docs/figures'

# Validated categorical slots 1-3 (dataviz reference palette; all-pairs CVD-safe), text and grid inks.
C1, C2, C3 = '#257de0', '#f47230', '#00b894'
TEXT, TEXT2, GRID, NEUTRAL = '#191919', '#666666', '#e7e7e7', '#9c9c9c'

plt.rcParams.update({
    'font.size': 10, 'axes.edgecolor': TEXT2, 'axes.labelcolor': TEXT, 'xtick.color': TEXT2,
    'ytick.color': TEXT2, 'axes.titlesize': 11, 'axes.titleweight': 'bold', 'axes.titlecolor': TEXT,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
    'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False,
    'figure.facecolor': 'white', 'axes.facecolor': 'white', 'savefig.dpi': 160,
})


def read(name):
    with open(os.path.join(RES, name)) as f:
        return list(csv.DictReader(f))


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return math.nan


def save(fig, name):
    os.makedirs(FIG, exist_ok=True)
    path = os.path.join(FIG, name)
    fig.savefig(path, bbox_inches='tight')
    plt.close(fig)
    print('wrote', path)


# ---- Phase 7: risk-aware margins --------------------------------------------------------------
POL = [('nominal', 'Nominal', C1, 'o'), ('worstcase', 'Worst-case', C2, 's'),
       ('risk_hyb', 'Hybrid risk-aware', C3, 'D')]
SCEN7 = [('slow_lead_free', 'Slow lead, free lane'), ('slow_lead_blocked', 'Slow lead, blocked lane'),
         ('cut_in', 'Cut-in'), ('hard_brake', 'Hard-braking lead')]


def phase7(md):
    rows = read('phase7_m3b_experiment.csv')
    g = defaultdict(list)
    for r in rows:
        g[(r['scenario'], r['noise'], r['mu'], r['policy'])].append(r)
    conds = sorted({(r['scenario'], r['noise'], r['mu']) for r in rows})
    stats = {}
    for c in conds:
        nom = np.mean([num(r['distance']) for r in g[c + ('nominal',)]])
        for p, *_ in POL:
            rs = g[c + (p,)]
            stats[c + (p,)] = dict(
                ttc5=np.percentile([num(r['min_ttc']) for r in rs], 5),
                prog=100.0 * (np.mean([num(r['distance']) for r in rs]) / nom - 1.0),
                coll=sum(int(r['collisions']) > 0 for r in rs), n=len(rs))
    fig, axes = plt.subplots(1, 4, figsize=(13, 3.6))
    for ax, (sc, title) in zip(axes, SCEN7):
        for p, label, col, mk in POL:
            pts = [stats[c + (p,)] for c in conds if c[0] == sc]
            ax.scatter([s['prog'] for s in pts], [s['ttc5'] for s in pts], s=42, color=col, marker=mk,
                       edgecolors='white', linewidths=1.5, label=label, zorder=3)
        ax.axvline(0, color=NEUTRAL, lw=0.8, zorder=1)
        ax.set_title(title, loc='left')
        ax.set_xlabel('progress vs nominal [%]')
    axes[0].set_ylabel('min time-to-collision, 5th pct [s]')
    axes[0].legend(loc='upper left', bbox_to_anchor=(0, -0.22), ncol=3, fontsize=9)
    fig.suptitle('Phase 7: risk-aware margins sit between nominal and worst-case '
                 '(each point: 30 seeds at one noise / friction level; y axes differ per panel)', x=0.01, ha='left',
                 fontsize=11, color=TEXT, y=1.04)
    save(fig, 'phase7_risk_tradeoff.png')

    md.append('## Phase 7: margin policies (library experiment, 2,160 drives)\n')
    md.append('| policy | runs with a collision | min TTC p5, median over 24 conditions [s] | '
              'progress vs nominal, median over 24 conditions [%] |')
    md.append('|---|---|---|---|')
    for p, label, *_ in POL:
        ss = [stats[c + (p,)] for c in conds]
        md.append(f"| {label} | {sum(s['coll'] for s in ss)} / {sum(s['n'] for s in ss)} | "
                  f"{np.median([s['ttc5'] for s in ss]):.2f} | {np.median([s['prog'] for s in ss]):+.1f} |")
    md.append('')


# ---- Phase 8: tracking ------------------------------------------------------------------------
CTRL = [('pure_pursuit', 'Pure Pursuit', C1), ('stanley', 'Stanley', C2), ('mpc', 'MPC', C3)]


def grouped_bars(ax, groups, values, unit_scale=1.0):
    w = 0.26
    x = np.arange(len(groups))
    for k, (_, label, col) in enumerate(CTRL):
        v = np.array([values[g][k] for g in range(len(groups))]) * unit_scale
        ax.bar(x + (k - 1) * w, v, width=w - 0.03, color=col, label=label, zorder=3)
    ax.set_xticks(x)
    ax.set_xticklabels(groups)


def phase8(md):
    rows = read('phase8_m2_tracking.csv')
    scen = [('curve_speed', 'curve'), ('blocked_lane', 'blocked\nlane'), ('slow_lead_free', 'slow lead\nfree')]
    bench = []
    for sc, _ in scen:
        bench.append([np.median([num(r['cte_rms']) for r in rows
                                 if r['scenario'] == sc and r['controller'] == c]) for c, *_ in CTRL])
    gz = read('phase8_m4e_gazebo.csv')
    roads = [('curve_speed_3', 'curve'), ('blocked_lane_3', 'blocked\nlane'), ('slow_lead_free_1', 'slow lead\nfree'),
             ('cut_in_2', 'cut-in'), ('hard_brake_1', 'hard\nbrake')]
    gaz = [[num(next(r for r in gz if r['road'] == rd and r['controller'] == c)['track_cte_rms'])
            for c, *_ in CTRL] for rd, _ in roads]
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 3.8), gridspec_kw={'width_ratios': [3, 5]})
    grouped_bars(a, [s[1] for s in scen], bench, 1000.0)
    a.set_yscale('log')
    a.set_ylabel('cross-track RMS [mm], log scale')
    a.set_title('Replay benchmark: true state, ideal actuator\n(median of 30 seeds; MPC v1, as logged)', loc='left')
    grouped_bars(b, [r[1] for r in roads], gaz, 1000.0)
    b.set_ylabel('cross-track RMS [mm]')
    b.set_title('Gazebo: noisy localization (~0.1 m), one run each', loc='left')
    b.legend(loc='upper right', ncol=3, fontsize=9)
    fig.suptitle('Phase 8: millimetre differences between controllers vanish under realistic localization',
                 x=0.01, ha='left', fontsize=11, color=TEXT, y=1.05)
    save(fig, 'phase8_tracking.png')

    md.append('## Phase 8: tracking (cross-track RMS [m])\n')
    md.append('| scenario | replay PP / Stanley / MPC | Gazebo PP / Stanley / MPC |')
    md.append('|---|---|---|')
    for (sc, _), bv in zip(scen, bench):
        rd = {'curve_speed': 0, 'blocked_lane': 1, 'slow_lead_free': 2}[sc]
        md.append(f"| {sc} | {' / '.join(f'{v:.4f}' for v in bv)} | {' / '.join(f'{v:.3f}' for v in gaz[rd])} |")
    for i in (3, 4):
        md.append(f"| {roads[i][0]} | (traffic, straight road) | {' / '.join(f'{v:.3f}' for v in gaz[i])} |")
    md.append('')


# ---- Phase 9: validator -----------------------------------------------------------------------
FAULT_LABEL = {
    'F1': 'F1 frozen planner', 'F2': 'F2 localization dropout', 'F3': 'F3 localization jump 1.5 m',
    'F4': 'F4 perception dropout', 'F5': 'F5 corrupted plan point', 'F6': 'F6 plan beyond limits',
}


def stop_cell(r):
    if r['stopped'] == '1':
        return f"{num(r['distance_to_stop']):.1f} ({num(r['planned_stop_length']):.1f})"
    return f"did not stop: drove {num(r['distance_to_stop']):.0f} m after the veto ({num(r['planned_stop_length']):.1f})"


def phase9(md):
    rows = read('phase9_m4_faults.csv')
    # F1-F6 as designed; F2 shown with the controller watchdog (the as-built F2 run never stopped: table)
    sel = []
    for r in rows:
        if r['fault'] == 'F7':
            continue   # first F7 version was an invalid test (log); F7 v3 is in the table below
        if r['fault'] == 'F2' and r['options'] == 'none':
            continue
        sel.append(r)
    sel.sort(key=lambda r: r['fault'])
    labels = [FAULT_LABEL[r['fault']] + (' (+ watchdog)' if r['fault'] == 'F2' else '') for r in sel]
    lat = [num(r['detection_latency']) for r in sel]
    act = [num(r['distance_to_stop']) for r in sel]
    plan = [num(r['planned_stop_length']) for r in sel]
    checks = [r['veto_check'] for r in sel]
    y = np.arange(len(sel))[::-1]
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 3.6), sharey=True)
    a.barh(y, [1000 * v for v in lat], height=0.55, color=C1, zorder=3)
    for yi, v, ch in zip(y, lat, checks):
        a.text(1000 * v + 15, yi, f'{1000 * v:.0f} ms  ({ch})', va='center', fontsize=9, color=TEXT)
    a.set_yticks(y)
    a.set_yticklabels(labels)
    a.set_xlabel('fault to veto [ms]')
    a.set_xlim(0, 1000 * max(lat) * 1.6)
    a.set_title('Detection latency (check that fired)', loc='left')
    for yi, p, q in zip(y, plan, act):
        b.plot([p, q], [yi, yi], color=NEUTRAL, lw=2, zorder=2)
    b.scatter(plan, y, s=60, color=NEUTRAL, edgecolors='white', linewidths=1.5, label='planned safe stop', zorder=3)
    b.scatter(act, y, s=60, color=C2, edgecolors='white', linewidths=1.5, label='actual (ground truth)', zorder=4)
    for yi, q, r in zip(y, act, sel):
        b.text(q + 0.4, yi, f"from {num(r['v_at_veto']):.1f} m/s, peak {num(r['peak_decel']):.1f} m/s²",
               va='center', fontsize=9, color=TEXT)
    b.set_xlabel('distance from veto to standstill [m]')
    b.set_xlim(min(plan) - 1, max(act) + 11)
    b.set_title('Safe stop at 6 m/s²: planned vs actual', loc='left')
    b.legend(loc='upper center', bbox_to_anchor=(0.5, -0.2), ncol=2, fontsize=9)
    fig.suptitle('Phase 9: Gazebo fault campaign, no collisions (F2 with the new controller watchdog; '
                 'without it the car never stopped)',
                 x=0.01, ha='left', fontsize=11, color=TEXT, y=1.05)
    save(fig, 'phase9_faults.png')

    plans = read('phase9_m2_plans.csv')
    coll = np.array([num(r['coll_headroom']) for r in plans])
    road = np.array([num(r['road_headroom']) for r in plans])
    coll, road = coll[~np.isnan(coll)], road[~np.isnan(road)]
    vetoes = sum(r['ok'] != '1' for r in plans)
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 3.4))
    for ax, data, thr, title, col in (
            (a, coll, 0.10, 'Collision check: largest margin that still passes', C1),
            (b, road, 0.0, 'Road check: largest margin that still passes', C3)):
        ax.hist(np.clip(data, None, 3.0), bins=60, color=col, zorder=3)
        ax.axvline(thr, color=TEXT, lw=1.2, ls='--', zorder=4)
        ax.text(thr, ax.get_ylim()[1] * 0.92, f'  veto below {thr:.2f} m', fontsize=9, color=TEXT, va='top')
        ax.set_yscale('log')
        ax.set_title(title, loc='left')
        ax.set_xlabel('headroom [m] (values above 3 m shown at 3 m)')
        ax.set_ylabel('plans, log scale')
        ax.text(0.62, 0.92, f'n = {len(data):,}\nmin {data.min():.3f} m', transform=ax.transAxes,
                ha='left', va='top', fontsize=9, color=TEXT)
    fig.suptitle(f'Phase 9: validator on {len(plans):,} clean recorded plans: {vetoes} false vetoes',
                 x=0.01, ha='left', fontsize=11, color=TEXT, y=1.04)
    save(fig, 'phase9_headroom.png')

    md.append('## Phase 9: validator\n')
    md.append(f'Offline replay: {vetoes} false vetoes in {len(plans):,} plans; minimum collision headroom '
              f'{coll.min():.3f} m (veto below 0.10 m), minimum road headroom {road.min():.3f} m (veto below 0).\n')
    faults = read('phase9_m2_faults.csv')
    by = defaultdict(lambda: [0, 0])
    for r in faults:
        by[r['fault']][0] += 1
        by[r['fault']][1] += int(r['detected'])
    md.append('| corruption (offline) | applied | detected |')
    md.append('|---|---|---|')
    for k, (n, d) in by.items():
        md.append(f'| {k} | {n} | {100.0 * d / n:.1f} % |')
    md.append('')
    f7 = read('phase9_m4c_faults.csv')[0]
    md.append('| Gazebo fault | check | latency [s] | v at veto [m/s] | stop actual (planned) [m] | peak decel [m/s²] | stopped |')
    md.append('|---|---|---|---|---|---|---|')
    # the first F7 version in phase9_m4 was an invalid test (validation log); F7 v3 from phase9_m4c
    for r in sorted((r for r in rows if r['fault'] != 'F7'), key=lambda r: (r['fault'], r['options'])) + [f7]:
        name = r['fault'] + ' ' + r['fault_name'] + ('' if r['options'] == 'none' else ' + ' + r['options'])
        if r['fault'] == 'F7':
            name += ' (v3)'
        md.append(f"| {name} | {r['veto_check']} | {num(r['detection_latency']):.2f} | {num(r['v_at_veto']):.2f} | "
                  f"{stop_cell(r)} | {num(r['peak_decel']):.2f} | "
                  f"{'yes' if r['stopped'] == '1' else '**no**'} |")
    md.append('')


def main():
    if not os.path.isdir(RES):
        sys.exit(f'run from the workspace root ({RES} not found)')
    md = ['# Key results (generated by tools/make_figures.py from docs/results; do not edit by hand)\n']
    phase7(md)
    phase8(md)
    phase9(md)
    with open(os.path.join(RES, 'key_results.md'), 'w') as f:
        f.write('\n'.join(md))
    print('wrote', os.path.join(RES, 'key_results.md'))


if __name__ == '__main__':
    main()
