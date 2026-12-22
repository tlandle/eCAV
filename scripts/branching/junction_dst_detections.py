#!/usr/bin/env python3
"""Detections of each roadside sensor after the actor's crossing, per run.
The edge logs one row per detection: tick=T det[i] rsu-local=(a, b) world=(x, z) score=S, with
a = x - rsu_x and b = z - rsu_y, so (x - a, z - b) is the position of the sensor that made it.
Per run: rows of the taken destination's sensor and of the approach sensor after the crossing tick,
passes with a row, highest score, and the coast rows of the run after the actor's last import.
Usage: junction_dst_detections.py --sites SITES.json --label L --out OUT.csv DIR..."""
import argparse, csv, glob, json, os, re, statistics as st, collections
ap = argparse.ArgumentParser()
ap.add_argument('--sites', required=True); ap.add_argument('--label', required=True); ap.add_argument('--out', required=True)
ap.add_argument('dirs', nargs='+')
a = ap.parse_args()
sites = json.load(open(a.sites))
DET = re.compile(r'tick=(\d+) det\[\d+\] rsu-local=\(([-\d.]+), ([-\d.]+)\) world=\(([-\d.]+), ([-\d.]+)\) score=([\d.]+)')
rows = []
for d in a.dirs:
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        site = m.group(1)
        rsu = {l['id']: tuple(l['rsu'][:2]) for l in sites[site]['locales'] if 'rsu' in l}
        dets = []; taken = None; cross = None; actor = None; last_imp = -1; coast = []
        for i, line in enumerate(open(p, errors='replace')):
            if ' det[' in line:
                mm = DET.search(line)
                if mm:
                    t = int(mm.group(1)); lx, lb, wx, wz = (float(mm.group(k)) for k in (2, 3, 4, 5))
                    dets.append((t, wx - lx, wz - lb, wx, float(mm.group(6))))
            elif '[OBSTACLE_HANDOFF]' in line:
                last_imp = i; coast = []
            elif '[COASTROW]' in line:
                coast.append(i)
            elif '[READYROW]' in line:
                mm = re.search(r'npc=(\d+) taken=(\S+).*crossing_tick=(-?\d+)', line)
                if mm: actor, taken, cross = int(mm.group(1)), mm.group(2), int(mm.group(3))
        if taken is None or cross is None or cross < 0:
            continue
        def of(lid):
            if lid not in rsu: return []
            rx, ry = rsu[lid]
            return [x for x in dets if x[0] > cross and abs(x[1] - rx) < 1.0 and abs(x[2] - ry) < 1.0]
        dd, sa = of(taken), of('locale_approach')
        rows.append(dict(block=a.label, dir=os.path.basename(d.rstrip('/')), site=site, arm=m.group(2), seed=int(m.group(3)), taken=taken,
                         crossing_tick=cross, dst_det_rows_after_crossing=len(dd), dst_passes_with_det=len({x[0] for x in dd}),
                         dst_max_score=max((x[4] for x in dd), default=''),
                         approach_det_rows_after_crossing=len(sa), approach_passes_with_det=len({x[0] for x in sa}),
                         approach_max_score=max((x[4] for x in sa), default=''),
                         coast_rows_after_last_import=len(coast)))
with open(a.out, 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print(a.label, len(rows), 'runs ->', a.out)
print('site exit: runs | runs with no destination detection after the crossing | destination passes with a detection (median) | destination max score (median) | approach passes with a detection (median) | coast rows after the last import (median)')
by = collections.defaultdict(list)
for r in rows:
    by[(r['site'], r['taken'])].append(r)
for k in sorted(by):
    v = by[k]
    sc = [r['dst_max_score'] for r in v if r['dst_max_score'] != '']
    print('  %s %-17s: %2d | %2d | %s | %s | %s | %s' % (k[0], k[1], len(v), sum(1 for r in v if r['dst_det_rows_after_crossing'] == 0),
          st.median(r['dst_passes_with_det'] for r in v), ('%.2f' % st.median(sc)) if sc else 'none',
          st.median(r['approach_passes_with_det'] for r in v), st.median(r['coast_rows_after_last_import'] for r in v)))
