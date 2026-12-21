#!/usr/bin/env python3
"""Destination rows of the junction runs split by whether the actor was among the predictor inputs.

Joins the lead rows of junction_dest_land.py (<prefix>_leads.csv) with the lead rows of
junction_source_track.py (<out>_leads.csv, column has_input) on site, arm, seed and lead.
Usage: junction_split_by_input.py DEST_LEADS.csv SOURCE_TRACK_LEADS.csv LABEL [leads, comma separated]
"""
import csv, collections, sys
def load(fn): return list(csv.DictReader(open(fn)))
dest, src, label = sys.argv[1], sys.argv[2], sys.argv[3]
leads = [float(x) for x in (sys.argv[4].split(',') if len(sys.argv) > 4 else '0.5,1.0,1.5,2.0'.split(','))]
hi = {}
for r in load(src):
    hi[(r['site'], r['arm'], r['seed'], '%.2f' % float(r['lead_s']))] = int(r['has_input'])
g = collections.defaultdict(lambda: collections.defaultdict(list))
miss = 0
for r in load(dest):
    k = (r['site'], r['arm'], r['seed'], '%.2f' % float(r['lead_s']))
    if k not in hi: miss += 1; continue
    r['_hi'] = hi[k]
    g[(r['site'], r['taken'])][float(r['lead_s'])].append(r)
print(label)
print('per lead: rows | actor among inputs: n, theta correct, theta wrong, mean p(exit taken) | actor not among inputs: n, theta correct, theta wrong, mean p')
def cell(rs):
    n = len(rs)
    if not n: return '0 - - -'
    s = lambda c: sum(int(r[c] or 0) for r in rs)
    p = sum(float(r['p_taken'] or 0) for r in rs) / n
    return '%d %d %d %.2f' % (n, s('mtr_theta_correct'), s('mtr_theta_wrong'), p)
for k in sorted(g):
    for L in leads:
        rs = g[k].get(L, [])
        a = [r for r in rs if r['_hi'] == 1]; b = [r for r in rs if r['_hi'] == 0]
        print('  %-3s %-10s %.2f s: %2d | %-14s | %-14s' % (k[0], k[1].replace('locale_', ''), L, len(rs), cell(a), cell(b)))
print('dest rows without a source row:', miss)
