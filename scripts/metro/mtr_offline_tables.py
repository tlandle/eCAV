#!/usr/bin/env python3
"""Compact tables from the per-row output of mtr_offline_eval.py.

Input: a prefix such as evaluation_outputs/mtr_offline/off_test_gt (reads
<prefix>_fde.csv and <prefix>_dest.csv). Output next to --out:
  <out>_dest_by_lead.csv  per tile size, class (all, turn, no turn, slow) and
                          lead bin: for every policy the share of crossings
                          where it names a tile, names the entered tile, names
                          only a wrong tile, and the crossing-time error where
                          it is right (p10, median, p90). Class "slow" holds the
                          crossings by road users below 2 m/s at the decision
                          time (kinematic policies only: the wrapper gives such
                          tracks a static prediction).
  <out>_no_crossing.csv   road users with no crossing within 5 s: share where a
                          policy expects a crossing within 1 s.
  <out>_speed_bins.csv    per speed bin and input condition: forecast length
                          (consumed and farthest returned mode over speed x 5 s),
                          true displacement over speed x 5 s, FDE at 5 s of the
                          consumed mode and of constant velocity.

Usage: mtr_offline_tables.py --out OUT_PREFIX [--cond deployed] IN_PREFIX
"""
import argparse, csv
import numpy as np

EDGES = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)
SPEED_BINS = ((2, 3), (3, 4), (4, 5), (5, 6), (6, 7), (7, 8), (8, 10), (10, 99))


def pct(v, q):
    return round(float(np.percentile(v, q)), 3) if len(v) else ''


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('prefix'); ap.add_argument('--out', required=True)
    ap.add_argument('--cond', default='deployed')
    a = ap.parse_args()
    dst = list(csv.DictReader(open(a.prefix + '_dest.csv')))
    fde = list(csv.DictReader(open(a.prefix + '_fde.csv')))
    c = a.cond
    pol = [('prox', 'prox', 'prox_t'), ('cv', 'cv', 'cv_t'), ('cvs', 'cvs', 'cvs_t'), ('ca', 'ca', 'ca_t'),
           ('mtr_consumed', c + '_used', c + '_used_t'), ('mtr_highest_scored', c + '_top', c + '_top_t'),
           ('mtr_summed', c + '_sum', c + '_sum_t'), ('mtr_theta', c + '_theta', None)]
    out = []
    for S in sorted({r['tile_m'] for r in dst}, key=float):
        for cls in ('all', 'turn', 'no turn', 'slow'):
            lo = 0.0
            for hi in EDGES:
                rs = [r for r in dst if r['tile_m'] == S and r['true_lead'] != '' and lo < float(r['true_lead']) <= hi and
                      ((cls == 'slow' and r['moving'] == '0') or
                       (cls != 'slow' and r['moving'] == '1' and (cls == 'all' or (cls == 'turn' and r['turn'] == '1') or
                                                                    (cls == 'no turn' and r['turn'] == '0'))))]
                for name, k, t in pol:
                    h = [r for r in rs if r.get(k + '_named', '') != '']
                    if not h:
                        continue
                    te = np.array([float(r[t]) - float(r['true_lead']) for r in h if t and r[k + '_right'] == '1' and r.get(t, '') != ''])
                    out.append(dict(tile_m=float(S), cls=cls, lead_lo=lo, lead_hi=hi, n=len(h), policy=name, condition=c,
                                    named_pct=round(100 * np.mean([int(r[k + '_named']) for r in h]), 1),
                                    right_pct=round(100 * np.mean([int(r[k + '_right']) for r in h]), 1),
                                    wrong_only_pct=round(100 * np.mean([int(r[k + '_named']) and not int(r[k + '_right']) for r in h]), 1),
                                    t_err_p10_s=pct(te, 10), t_err_p50_s=pct(te, 50), t_err_p90_s=pct(te, 90)))
                lo = hi
    with open(a.out + '_dest_by_lead.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)
    nc = []
    for S in sorted({r['tile_m'] for r in dst}, key=float):
        rs = [r for r in dst if r['tile_m'] == S and r['moving'] == '1' and r['true_lead'] == '']
        row = dict(tile_m=float(S), n=len(rs), condition=c)
        for name, t in (('prox', 'prox_t'), ('cv', 'cv_t'), ('cvs', 'cvs_t'), ('ca', 'ca_t')):
            row[name + '_pct'] = round(100 * np.mean([r[t] != '' and float(r[t]) <= 1.0 for r in rs]), 1) if rs else ''
        hv = [r for r in rs if r.get(c + '_p_cross_1s', '') != '']
        row['n_with_model'] = len(hv)
        row['mtr_consumed_pct'] = round(100 * np.mean([r[c + '_used_t'] != '' and float(r[c + '_used_t']) <= 1.0 for r in hv]), 1) if hv else ''
        row['mtr_theta_pct'] = round(100 * np.mean([float(r[c + '_p_cross_1s']) >= 0.5 for r in hv]), 1) if hv else ''
        tot = [r for r in dst if r['tile_m'] == S and r['true_lead'] != '' and float(r['true_lead']) <= 3.0]
        row['crossings_within_3s'] = len(tot); row['of_which_below_2mps'] = sum(r['moving'] == '0' for r in tot)
        nc.append(row)
    with open(a.out + '_no_crossing.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(nc[0].keys())); w.writeheader(); w.writerows(nc)
    by = {}
    for r in fde:
        by.setdefault((r['zone'], r['t0'], r['id']), {})[r['cond']] = r
    sb = []
    for cond in sorted({r['cond'] for r in fde} - {'cv', 'cvs'}):
        for lo, hi in SPEED_BINS:
            rs = [d for d in by.values() if cond in d and 'cv' in d and lo <= float(d[cond]['speed']) < hi and
                  d[cond].get('fde5_used', '') != '' and d[cond].get('disp5_used', '') != '']
            if not rs:
                continue
            v = np.array([float(d[cond]['speed']) for d in rs])
            f = lambda k, cc=cond: np.array([float(d[cc][k]) for d in rs])
            sb.append(dict(condition=cond, speed_lo=lo, speed_hi=hi, n=len(rs),
                           consumed_over_v5=round(float(np.median(f('disp5_used') / (v * 5))), 3),
                           farthest_over_v5=round(float(np.median(f('disp5_far') / (v * 5))), 3),
                           true_over_v5=round(float(np.median(f('gt_disp5') / (v * 5))), 3),
                           farthest_m_p50=pct(f('disp5_far'), 50), farthest_m_max=round(float(f('disp5_far').max()), 2),
                           fde5_consumed_p50=pct(f('fde5_used'), 50), fde5_cv_p50=pct(f('fde5_used', 'cv'), 50),
                           fde5_cvs_p50=pct(np.array([float(d['cvs']['fde5_used']) for d in rs if 'cvs' in d]), 50)))
    with open(a.out + '_speed_bins.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(sb[0].keys())); w.writeheader(); w.writerows(sb)
    print('wrote', a.out + '_dest_by_lead.csv', len(out), a.out + '_no_crossing.csv', len(nc), a.out + '_speed_bins.csv', len(sb))


if __name__ == '__main__':
    main()
