#!/usr/bin/env python3
"""From [READYROW]: ticks from the crossing to the destination's first track of the actor and to the
recipient CAV's first use of the destination's forecast, by readiness class.
Usage: junction_first_use_by_class.py LABEL DIR... ; optional --csv OUT (appends)"""
import re, sys, os, glob, collections, statistics as st, csv
args = sys.argv[1:]
out = None
if '--csv' in args:
    i = args.index('--csv'); out = args[i + 1]; del args[i:i + 2]
label, dirs = args[0], args[1:]
ANSI = re.compile(r'\x1b\[[0-9;]*m')
rows = []
for d in dirs:
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None
        for line in open(p, errors='replace'):
            if '[READYROW]' in line:
                rr = ANSI.sub('', line)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        cr, fd, fu, pt = int(g('crossing_tick')), int(g('first_dst_track_tick')), int(g('first_use_tick')), int(g('prepare_tick'))
        ready, wrong = g('ready'), g('wrong_destination')
        cls = 'ready' if ready == 'YES' else ('wrong_exit' if wrong == 'YES' else 'at_crossing')
        rows.append(dict(block=label, dir=os.path.basename(d.rstrip('/')), site=m.group(1), arm=m.group(2), seed=int(m.group(3)),
                         taken=g('taken'), cls=cls, prepare_tick=pt, crossing_tick=cr, first_dst_track_tick=fd, first_use_tick=fu,
                         dst_minus_crossing=(fd - cr) if fd >= 0 else '', use_minus_crossing=(fu - cr) if fu >= 0 else ''))
def summ(v):
    v = sorted(v)
    if not v: return 'n=0'
    return 'n=%d min %d p50 %s p90 %s max %d' % (len(v), v[0], st.median(v), v[min(len(v) - 1, int(0.9 * len(v)))], v[-1])
print(label, len(rows), 'runs')
for cls in ('ready', 'at_crossing', 'wrong_exit'):
    s = [r for r in rows if r['cls'] == cls]
    print('  %-11s runs %3d | no first use %d | first dst track - crossing: %s | first use - crossing: %s' % (
        cls, len(s), sum(1 for r in s if r['use_minus_crossing'] == ''),
        summ([r['dst_minus_crossing'] for r in s if r['dst_minus_crossing'] != '']),
        summ([r['use_minus_crossing'] for r in s if r['use_minus_crossing'] != ''])))
by = collections.defaultdict(list)
for r in rows:
    if r['use_minus_crossing'] != '':
        by[(r['site'], r['cls'])].append(r['use_minus_crossing'])
for k in sorted(by):
    print('    %s %-11s first use - crossing: %s' % (k[0], k[1], summ(by[k])))
if out and rows:
    new = not os.path.exists(out)
    with open(out, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if new: w.writeheader()
        w.writerows(rows)
