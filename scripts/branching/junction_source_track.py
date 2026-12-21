#!/usr/bin/env python3
"""Source-edge track state of the scripted actor at the handoff trigger.

Reads junction run logs and reports, per run, whether the approach edge's
tracker was still receiving detections of the actor when the trigger tick was
reached. Inputs are the tracker debug rows (tid, ticks since update, position),
the actor's logged true position (NPCROW) and the READYROW ticks.

A track with tsu <= LIVE_TSU within LIVE_M of the true position counts as a
live observation. The report gives the last live tick, the gap from that tick
to the trigger, and the nearest approach-edge track at the trigger.

Second output (<out stem>_leads.csv): the destination a constant-velocity
projection gives when it starts from the track history the predictor received
([MTR CADENCE DBG] and [MTR IN] rows of the approach edge), by time before the
crossing. Same rule as the runner's projection from true kinematics: first
candidate locale the 6 s projection enters, else the one nearest its end point.
"""
import argparse
import csv
import glob
import json
import math
import os
import re

ANSI = re.compile(r'\x1b\[[0-9;]*m')
RSU = re.compile(r'RSU CARLA pos: x=(-?[0-9.]+), y=(-?[0-9.]+)')
TRK_HDR = re.compile(r'\[TRACKER DBG\] tick=(\d+) dets_in=(\d+)')
TRK = re.compile(r'\[TRACKER DBG\] tid=(\d+) cid=(-?\d+) act=(\w+) tsu=(\d+) pos=\((-?[0-9.]+),(-?[0-9.]+)')
NPC = re.compile(r'\[NPCROW\] tick=(\d+) npc=(\d+) x=(-?[0-9.]+) y=(-?[0-9.]+) v=(-?[0-9.]+)')
READY = re.compile(r'\[READYROW\] (.*)')
SEED = re.compile(r'\[SEEDROW\] .*site=(\w+) taken=(\S+)')
CAD = re.compile(r'\[MTR CADENCE DBG\] src_tick=(\d+) fastest_tid=(\d+) kf_speed=([0-9.]+)m/s')
MTRIN = re.compile(r'\[MTR IN\] tid=(\d+) yaw=\S+ world_past=\[(.*?)\] center_past')
PT = re.compile(r'\((-?[0-9.]+),(-?[0-9.]+)\)')
LIVE_TSU, LIVE_M = 1, 4.0
LEADS = (0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0)
DT = 0.05


def track_cv_branch(pts, speed, polys):
    """Destination of a constant-velocity projection from the track history."""
    from shapely.geometry import Point
    if len(pts) < 2 or speed <= 0.2:
        return None
    a = pts[-3] if len(pts) >= 3 else pts[0]
    dx, dy = pts[-1][0] - a[0], pts[-1][1] - a[1]
    n = math.hypot(dx, dy)
    if n < 1e-3:
        return None
    vx, vy = speed * dx / n, speed * dy / n
    p = None
    for i in range(int(6.0 / DT) + 1):
        p = Point(pts[-1][0] + vx * i * DT, pts[-1][1] + vy * i * DT)
        for lid, poly in polys.items():
            if poly.contains(p):
                return lid
    return min(polys, key=lambda lid: polys[lid].distance(p))


def approach_rsu(sites, site):
    for loc in sites[site]['locales']:
        if loc['id'] == 'locale_approach':
            return loc['rsu']
    raise KeyError(site)


TRUTH_HOLD = 5   # NPCROW is written every 5 ticks and stops when the run hands the actor off


def truth_at(npc, tick):
    """Linear interpolation of the logged true position. Up to TRUTH_HOLD ticks
    after the last row the last step is extrapolated; later ticks have no true
    position (None), because the runner stops the rows at the handoff."""
    if not npc:
        return None
    if tick <= npc[0][0]:
        return npc[0][1:3]
    for (t0, x0, y0), (t1, x1, y1) in zip(npc, npc[1:]):
        if t0 <= tick <= t1:
            f = (tick - t0) / float(t1 - t0) if t1 > t0 else 0.0
            return (x0 + f * (x1 - x0), y0 + f * (y1 - y0))
    if tick - npc[-1][0] > TRUTH_HOLD:
        return None
    if len(npc) >= 2 and npc[-1][0] > npc[-2][0]:
        (t0, x0, y0), (t1, x1, y1) = npc[-2], npc[-1]
        f = (tick - t1) / float(t1 - t0)
        return (x1 + f * (x1 - x0), y1 + f * (y1 - y0))
    return npc[-1][1:3]


def land(path, sites):
    name = os.path.basename(path)[:-4]
    site = taken = None
    ready = {}
    npc, rows, mtr = [], [], []
    on_approach, tick, rsu_xy = False, -1, None
    cad = None
    cad_live = False
    with open(path, errors='replace') as fh:
        for line in fh:
            line = ANSI.sub('', line)
            m = SEED.search(line)
            if m:
                site, taken = m.group(1), m.group(2)
                rsu_xy = approach_rsu(sites, site)
                continue
            m = RSU.search(line)
            if m and rsu_xy is not None:
                # GNSS noise on the logged RSU pose is well under 2 m
                on_approach = math.hypot(float(m.group(1)) - rsu_xy[0],
                                         float(m.group(2)) - rsu_xy[1]) < 2.0
                continue
            m = TRK_HDR.search(line)
            if m:
                tick = int(m.group(1))
                continue
            m = TRK.search(line)
            if m:
                if on_approach:
                    rows.append((tick, int(m.group(1)), int(m.group(4)),
                                 float(m.group(5)), float(m.group(6))))
                continue
            m = CAD.search(line)
            if m:
                # one row per edge pass; rows of the same pass share the source tick
                if on_approach:
                    t_c = int(m.group(1))
                    if cad is None or t_c != cad[0]:
                        cad = (t_c, (t_c - cad[0]) * DT if cad is not None else 2 * DT)
                else:
                    cad_live = False
                cad_live = on_approach
                continue
            m = MTRIN.search(line)
            if m:
                if cad is not None and cad_live:
                    pts = [(float(x), float(y)) for x, y in PT.findall(m.group(2))]
                    if len(pts) >= 2:
                        spd = math.hypot(pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]) / max(cad[1], DT)
                        mtr.append((cad[0], spd, pts))
                continue
            m = NPC.search(line)
            if m:
                npc.append((int(m.group(1)), float(m.group(3)), float(m.group(4))))
                continue
            m = READY.search(line)
            if m:
                ready = dict(kv.split('=', 1) for kv in m.group(1).split() if '=' in kv)
    if not ready or not npc or site is None:
        return None, []
    trig = int(ready.get('trigger_tick', -1))
    cross = int(ready.get('crossing_tick', -1))
    last_live = -1
    at_trig = None
    for (t, tid, tsu, x, y) in rows:
        g = truth_at(npc, t)
        if g is None:
            continue
        d = math.hypot(x - g[0], y - g[1])
        if tsu <= LIVE_TSU and d <= LIVE_M and t <= cross:
            last_live = max(last_live, t)
        # tracker rows are logged on the edge pass cadence; take the pass at or
        # just before the trigger tick
        if trig >= 0 and trig - 4 <= t <= trig:
            if at_trig is None or t > at_trig[0] or (t == at_trig[0] and d < at_trig[1]):
                at_trig = (t, d, tsu, tid)
    g_live = truth_at(npc, last_live) if last_live >= 0 else (float('nan'),) * 2
    rsu_d = math.hypot(g_live[0] - rsu_xy[0], g_live[1] - rsu_xy[1]) if last_live >= 0 else float('nan')
    parts = name.split('_')
    from shapely.geometry import Polygon
    polys = {loc['id']: Polygon(loc['polygon']) for loc in sites[site]['locales']
             if loc['id'].startswith('locale_branch_')}
    leads = []
    for L in LEADS:
        t = cross - int(round(L / DT))
        c = [x for x in mtr if x[0] <= t]
        if cross < 0 or not c or t - c[-1][0] > int(round(0.5 / DT)):
            continue
        # the predictor input of that pass that lies nearest the actor (the edge predicts
        # every mature track; within 6 m or the actor had no predictor input in that pass)
        last = [x for x in c if x[0] == c[-1][0]]
        g = truth_at(npc, c[-1][0])
        if g is None:
            continue
        mt, speed, pts = min(last, key=lambda x: math.hypot(x[2][-1][0] - g[0], x[2][-1][1] - g[1]))
        err = math.hypot(pts[-1][0] - g[0], pts[-1][1] - g[1])
        dst = track_cv_branch(pts, speed, polys) if err <= 6.0 else None
        leads.append({'run': name, 'site': site, 'arm': parts[2] if len(parts) > 3 else '',
                      'seed': parts[-1].lstrip('s'), 'taken': taken, 'lead_s': L, 'tick': mt,
                      'has_input': int(err <= 6.0), 'track_err_m': round(err, 2),
                      'track_speed_mps': round(speed, 2), 'track_cv_branch': dst,
                      'track_cv_correct': int(dst == taken)})
    return {
        'run': name, 'site': site, 'arm': parts[2] if len(parts) > 3 else '',
        'seed': parts[-1].lstrip('s'), 'taken': taken,
        'trigger_tick': trig, 'crossing_tick': cross, 'last_live_tick': last_live,
        'live_gap_to_trigger_s': round((trig - last_live) * 0.05, 2) if trig >= 0 and last_live >= 0 else float('nan'),
        'live_gap_to_crossing_s': round((cross - last_live) * 0.05, 2) if cross >= 0 and last_live >= 0 else float('nan'),
        'range_at_last_live_m': round(rsu_d, 1),
        'track_err_at_trigger_m': round(at_trig[1], 2) if at_trig else float('nan'),
        'track_tsu_at_trigger': at_trig[2] if at_trig else -1,
        'ready': ready.get('ready', ''), 'prepared': ready.get('prepared', ''),
    }, leads


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--out', required=True)
    ap.add_argument('--sites', default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                    'branching_sites.json'))
    a = ap.parse_args()
    sites = json.load(open(a.sites))
    out, leads = [], []
    for d in a.dirs:
        for p in sorted(glob.glob(os.path.join(d, 'br_*.log'))):
            r, ll = land(p, sites)
            if r:
                out.append(r)
                leads.extend(ll)
    if not out:
        raise SystemExit('no runs with a READYROW')
    with open(a.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    print(f'{len(out)} runs -> {a.out}')
    print('site exit: runs | coasting at trigger (tsu > %d) | median gap last live obs -> trigger (s) | '
          'median range at last live obs (m) | median track error at trigger (m)' % LIVE_TSU)
    key = {}
    for r in out:
        key.setdefault((r['site'], r['taken']), []).append(r)

    def med(v):
        v = sorted(x for x in v if x == x)
        return v[len(v) // 2] if v else float('nan')
    for (site, taken), rs in sorted(key.items()):
        print('  %s %-18s: %d | %d | %.2f | %.1f | %.2f' % (
            site, taken, len(rs), sum(1 for r in rs if r['track_tsu_at_trigger'] > LIVE_TSU),
            med([r['live_gap_to_trigger_s'] for r in rs]),
            med([r['range_at_last_live_m'] for r in rs]),
            med([r['track_err_at_trigger_m'] for r in rs])))
    if leads:
        lp = a.out[:-4] + '_leads.csv' if a.out.endswith('.csv') else a.out + '_leads.csv'
        with open(lp, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(leads[0].keys()))
            w.writeheader()
            w.writerows(leads)
        # one sample per (site, seed, lead): the source side is the same under every arm
        seen = {}
        for l in leads:
            seen.setdefault((l['site'], l['seed'], l['lead_s']), l)
        agg = {}
        for (site, _, L), l in seen.items():
            agg.setdefault((site, L), []).append(l)
        print(f'{len(leads)} lead rows -> {lp}')
        print('site lead_s: (site, seed) samples | predictor input within 6 m of the actor | '
              'constant velocity from that input = exit taken | median input error (m)')
        for (site, L), ll in sorted(agg.items()):
            print('  %s %4.2f: %d | %d | %d | %.2f' % (site, L, len(ll), sum(x['has_input'] for x in ll),
                                                   sum(x['track_cv_correct'] for x in ll),
                                                   med([x['track_err_m'] for x in ll])))


if __name__ == '__main__':
    main()
