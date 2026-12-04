#!/usr/bin/env python3
"""Phase 10 M3: compare a re-run result CSV with the committed one, field by field.

  python3 tools/compare_results.py COMMITTED.csv RERUN.csv [--ignore REGEX] [--rtol 1e-9]

Rows are matched after sorting both files by their identifying columns (source, scenario, policy, noise,
mu, seed, controller, t, fault, options, if present), so a multi-threaded benchmark may write rows in any
order. Columns whose
name matches --ignore are wall-clock measurements, not results, and are skipped (default: solver and
planning times, e.g. solve_ms_median, plan_time_p95_ms). Numbers are equal if |a - b| <= atol (1e-12) or
|a - b| <= rtol * max(|a|, |b|) (both NaN counts as equal); everything else must match as text.
Exit status 0 if identical (outside the ignored columns), 1 otherwise.
"""

import argparse
import csv
import math
import re
import sys


def as_float(x):
    try:
        return float(x)
    except ValueError:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('committed')
    ap.add_argument('rerun')
    ap.add_argument('--ignore', default=r'(^|_)ms(_|$)|_ms_|time_p95|solve_ms|callback_ms')
    ap.add_argument('--rtol', type=float, default=1e-9)
    ap.add_argument('--atol', type=float, default=1e-12)
    a = ap.parse_args()
    with open(a.committed) as f:
        ra = list(csv.reader(f))
    with open(a.rerun) as f:
        rb = list(csv.reader(f))
    if not ra or not rb:
        sys.exit('empty file')
    ha, hb = ra[0], rb[0]
    missing = [c for c in ha if c not in hb]
    if missing:
        print(f'DIFFERENT: the rerun lacks committed columns {missing}')
        return 1
    extra = [c for c in hb if c not in ha]
    if extra:
        # the tool gained columns after the committed run (e.g. Phase 8 M3 added the condition columns):
        # compare the committed columns only
        idx = [hb.index(c) for c in ha]
        rb = [[r[i] if i < len(r) else '' for i in idx] for r in rb]
        hb = ha
    keys = [ha.index(c) for c in ('source', 'scenario', 'policy', 'noise', 'mu', 'seed', 'controller', 't',
                                   'fault', 'options') if c in ha]

    def sort_key(row):
        out = []
        for i in keys:
            f = as_float(row[i]) if i < len(row) else None
            out.append((0, f, '') if f is not None else (1, 0.0, row[i] if i < len(row) else ''))
        return out
    ra = [ha] + sorted(ra[1:], key=sort_key)
    rb = [hb] + sorted(rb[1:], key=sort_key)
    ign = re.compile(a.ignore)
    skip = {i for i, c in enumerate(ha) if ign.search(c)}
    n_rows = (len(ra) - 1, len(rb) - 1)
    diff_fields = 0
    first = []
    max_rel = 0.0
    for k, (x, y) in enumerate(zip(ra[1:], rb[1:]), start=2):
        for i, (u, v) in enumerate(zip(x, y)):
            if i in skip or u == v:
                continue
            fu, fv = as_float(u), as_float(v)
            if fu is not None and fv is not None:
                if math.isnan(fu) and math.isnan(fv):
                    continue
                if abs(fu - fv) <= a.atol:   # both ~0: floating-point noise (e.g. 2.7e-16 vs 2.8e-16)
                    continue
                rel = abs(fu - fv) / max(abs(fu), abs(fv), 1e-12)
                if rel <= a.rtol:
                    continue
                max_rel = max(max_rel, rel)
            diff_fields += 1
            if len(first) < 5:
                first.append(f'    sorted row {k - 1}, {ha[i]}: committed {u!r}, rerun {v!r}')
    checked = sum(1 for i in range(len(ha)) if i not in skip) * min(n_rows)
    ok = diff_fields == 0 and n_rows[0] == n_rows[1]
    print(f"{'IDENTICAL' if ok else 'DIFFERENT'}: {a.rerun} vs {a.committed}: rows {n_rows[0]} / {n_rows[1]}, "
          f"{checked} fields compared, {diff_fields} differ"
          + (f' (max relative difference {max_rel:.3g})' if max_rel else '')
          + (f"; ignored timing columns: {', '.join(ha[i] for i in sorted(skip))}" if skip else '')
          + (f"; columns added since the committed run (not compared): {', '.join(extra)}" if extra else ''))
    for line in first:
        print(line)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
