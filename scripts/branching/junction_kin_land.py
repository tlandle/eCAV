#!/usr/bin/env python3
"""Perceived kinematics of the scripted actor by time before the crossing.

Reads junction run logs of the variant that starts the kinematic rules from the
approach edge's track (KIN_SOURCE=track) and lands the [KINROW] rows: whether
the edge had a track with a velocity for the actor, and the error of the
perceived position, speed and heading against the simulator state logged in the
same row. One row per run and lead; the row used is the last [KINROW] at or
before the lead tick (rows are logged every 5 ticks).
"""
import argparse
import csv
import glob
import math
import os
import re

ANSI = re.compile(r'\x1b\[[0-9;]*m')
READY = re.compile(r'\[READYROW\] (.*)')
SEED = re.compile(r'\[SEEDROW\] .*site=(\w+) taken=(\S+)')
KINSRC = re.compile(r'\[KINSRC\] source=(\w+)')
KIN = re.compile(r'\[KINROW\] tick=(\d+) npc=(\d+) ok=(\d)(.*)')
KV = re.compile(r'(\w+)=(-?[0-9.]+)')
LEADS = (0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0)
DT = 0.05


def land(path):
    name = os.path.basename(path)[:-4]
    site = taken = src = None
    ready, rows = {}, []
    with open(path, errors='replace') as fh:
        for line in fh:
            if 'ROW]' not in line and 'KINSRC' not in line:
                continue
            line = ANSI.sub('', line)
            m = SEED.search(line)
            if m:
                site, taken = m.group(1), m.group(2)
                continue
            m = KINSRC.search(line)
            if m:
                src = m.group(1)
                continue
            m = KIN.search(line)
            if m:
                kv = {k: float(v) for k, v in KV.findall(m.group(4))}
                rows.append((int(m.group(1)), int(m.group(3)), kv))
                continue
            m = READY.search(line)
            if m:
                ready = dict(kv.split('=', 1) for kv in m.group(1).split() if '=' in kv)
    if not ready or site is None:
        return []
    cross = int(ready.get('crossing_tick', -1))
    parts = name.split('_')
    out = []
    for L in LEADS:
        t = cross - int(round(L / DT))
        c = [r for r in rows if r[0] <= t]
        if cross < 0 or not c or t - c[-1][0] > 5:
            continue
        tick, ok, kv = c[-1]
        row = {'run': name, 'site': site, 'arm': parts[2] if len(parts) > 3 else '',
               'seed': parts[-1].lstrip('s'), 'taken': taken, 'kin_source': src or '',
               'lead_s': L, 'tick': tick, 'ok': ok, 'pos_err_m': '', 'speed_mps': '',
               'gt_speed_mps': '', 'speed_err_mps': '', 'heading_err_deg': ''}
        if ok:
            v = math.hypot(kv.get('vx', 0.0), kv.get('vy', 0.0))
            g = math.hypot(kv.get('gt_vx', 0.0), kv.get('gt_vy', 0.0))
            row.update({'pos_err_m': round(kv.get('err_m', float('nan')), 2),
                        'speed_mps': round(v, 2), 'gt_speed_mps': round(g, 2),
                        'speed_err_mps': round(v - g, 2)})
            if v > 0.2 and g > 0.2:
                d = math.degrees(math.atan2(kv['vy'], kv['vx']) - math.atan2(kv['gt_vy'], kv['gt_vx']))
                row['heading_err_deg'] = round((d + 180.0) % 360.0 - 180.0, 1)
        out.append(row)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    out = []
    for d in a.dirs:
        for p in sorted(glob.glob(os.path.join(d, 'br_*.log'))):
            out.extend(land(p))
    if not out:
        raise SystemExit('no runs with a READYROW and [KINROW] rows')
    with open(a.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    print('%d lead rows of %d runs -> %s' % (len(out), len({r['run'] for r in out}), a.out))

    def med(v):
        v = sorted(x for x in v if x != '')
        return v[len(v) // 2] if v else float('nan')
    print('site exit lead_s: rows | track with velocity | median position error (m) | '
          'median speed error (m/s) | median abs heading error (deg)')
    key = {}
    for r in out:
        if r['lead_s'] in (0.5, 1.0, 1.5, 2.0):
            key.setdefault((r['site'], r['taken'], r['lead_s']), []).append(r)
    for (site, taken, L), rs in sorted(key.items()):
        print('  %s %-18s %.2f: %d | %d | %.2f | %+.2f | %.1f' % (
            site, taken, L, len(rs), sum(r['ok'] for r in rs),
            med([r['pos_err_m'] for r in rs]), med([r['speed_err_mps'] for r in rs]),
            med([abs(r['heading_err_deg']) for r in rs if r['heading_err_deg'] != ''])))


if __name__ == '__main__':
    main()
