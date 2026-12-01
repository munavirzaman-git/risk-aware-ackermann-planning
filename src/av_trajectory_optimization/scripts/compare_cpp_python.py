#!/usr/bin/env python3
"""Phase 6 M2: C++ vs Python refinement on the same planning cycles.

Inputs: the cycles dumped by `dump_cases` (JSON lines) and the C++ results from `refine_compare`
(same --seeds/--every). Every cycle is solved again with the Python prototype's NLP
(refine_prototype.build_solver) and compared with the C++ solution:
  status agreement, max |state difference|, relative objective difference, solve times.

  ~/venvs/av_opt/bin/python compare_cpp_python.py cases.jsonl cpp.csv [--csv out.csv]
"""

import argparse
import csv
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                                'av_local_planning', 'scripts'))
import refine_prototype as rp  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cases')
    ap.add_argument('cpp_csv')
    ap.add_argument('--csv', default='')
    args = ap.parse_args()
    csv.field_size_limit(10 ** 8)
    cpp = {}
    with open(args.cpp_csv) as f:
        for row in csv.DictReader(f):
            cpp[(row['run'], round(float(row['t']), 3))] = row
    solver, lbx, ubx, lbg, ubg = rp.build_solver()
    N = rp.N
    rows = []
    for line in open(args.cases):
        d = json.loads(line)
        if d['type'] != 'case':
            continue
        key = (d['run'], round(d['t'], 3))
        if key not in cpp:
            continue
        c = d['candidate']
        cx, cy, cyaw = np.array(c['x']), np.array(c['y']), np.array(c['yaw'])
        cv, ca_, ck = np.array(c['v']), np.array(c['a']), np.array(c['kappa'])
        cdel = np.arctan(rp.L * ck)
        x0 = [cx[0], cy[0], cyaw[0], cv[0], cdel[0]]
        ref = np.vstack([cx, cy, cv, np.cos(cyaw), np.sin(cyaw)])
        p = np.concatenate([x0, ref.T.ravel(), [ca_[0]]])
        Xg = np.vstack([cx, cy, cyaw, cv, cdel])
        Ug = np.vstack([ca_[:N], np.clip(np.diff(cdel) / rp.DT, -rp.RATE_MAX, rp.RATE_MAX)])
        w0 = np.concatenate([Xg.T.ravel(), Ug.T.ravel()])
        t0 = time.perf_counter()
        sol = solver(x0=w0, p=p, lbx=lbx, ubx=ubx, lbg=lbg, ubg=ubg)
        py_ms = 1e3 * (time.perf_counter() - t0)
        py_status = solver.stats()['return_status']
        w = sol['x'].full().ravel()
        X = w[:5 * (N + 1)].reshape(N + 1, 5).T
        U = w[5 * (N + 1):].reshape(N, 2).T
        r = cpp[key]
        arr = {k: np.array([float(v) for v in r[k].split(';')]) for k in ('x', 'y', 'v', 'delta', 'a', 'delta_dot')}
        diff = max(np.abs(arr['x'] - X[0]).max(), np.abs(arr['y'] - X[1]).max(), np.abs(arr['v'] - X[3]).max(),
                   np.abs(arr['delta'] - X[4]).max(), np.abs(arr['a'] - U[0]).max(),
                   np.abs(arr['delta_dot'] - U[1]).max())
        f_py, f_cpp = float(sol['f']), float(r['objective'])
        rows.append(dict(run=d['run'], t=d['t'], status_py=py_status, status_cpp=r['status'],
                         max_state_diff=diff, obj_abs_diff=abs(f_py - f_cpp), obj=f_py,
                         obj_rel_diff=abs(f_py - f_cpp) / max(1e-9, abs(f_py)),
                         ms_py=py_ms, ms_cpp=float(r['solve_ms'])))
    if not rows:
        print('no matching cases: run dump_cases and refine_compare with the same --seeds/--every')
        return
    agree = sum(r['status_py'] == r['status_cpp'] for r in rows)
    both_ok = [r for r in rows if r['status_py'] == r['status_cpp'] == 'Solve_Succeeded']
    d = np.array([r['max_state_diff'] for r in both_ok]) if both_ok else np.array([np.nan])
    o = np.array([r['obj_rel_diff'] for r in both_ok]) if both_ok else np.array([np.nan])
    oa = np.array([r['obj_abs_diff'] for r in both_ok]) if both_ok else np.array([np.nan])
    big = [r for r in both_ok if r['obj_rel_diff'] > 1e-3]
    tp = np.array([r['ms_py'] for r in rows])
    tc = np.array([r['ms_cpp'] for r in rows])
    print(f'cases compared             {len(rows)}')
    print(f'status agreement           {agree}/{len(rows)}  (both Solve_Succeeded: {len(both_ok)})')
    print(f'max |state/input diff|     median {np.median(d):.2e}   p99 {np.percentile(d, 99):.2e}   max {d.max():.2e}')
    print(f'objective relative diff    median {np.median(o):.2e}   p99 {np.percentile(o, 99):.2e}   max {o.max():.2e}')
    print(f'objective absolute diff    median {np.median(oa):.2e}   p99 {np.percentile(oa, 99):.2e}   max {oa.max():.2e}')
    if big:
        print(f'  relative diff > 1e-3 in {len(big)} cases; their objective values: max '
              f"{max(r['obj'] for r in big):.2e} (near-zero objectives inflate the ratio)")
    print(f'solve time [ms]  Python    median {np.median(tp):.1f}   p95 {np.percentile(tp, 95):.1f}')
    print(f'solve time [ms]  C++       median {np.median(tc):.1f}   p95 {np.percentile(tc, 95):.1f}')
    mism = [r for r in rows if r['status_py'] != r['status_cpp']]
    for r in mism[:5]:
        print(f"  status mismatch {r['run']} t={r['t']:.1f}: python {r['status_py']}, C++ {r['status_cpp']}")
    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print('CSV written to', args.csv)


if __name__ == '__main__':
    main()
