#!/usr/bin/env python3
"""Counterfactuals on the logged modes of the scripted actor (junction runs).

[MODESROW] rows of the approach edge hold the six 5 s endpoints of the actor's
modes with the certainty weights the trigger sums. In passes where the actor is
the predictor's debug track, [MTR RAW] gives the tracker speed and [MTR IN] the
centre heading and position, so the model scores can be recovered from the
weights. Per pass (0.25 to 2.0 s before the crossing, before the handoff) the
probability of the exit taken and of the best other exit is recomputed
  logged      as logged,
  true_speed  with the simulator speed in the speed term of the certainty,
  no_speed    without the speed term (model scores),
  rot         with the endpoints rotated about the track position to the actor's
              true direction of motion (output frame only),
  rot_shift   rotated and moved to the true position.
Printed per group: passes, then for each variant mean p(exit taken), share of
passes with the exit taken at theta 0.5, share with another exit at theta.
Groups: all, tracker speed over true speed, heading error, position error, exit.
Usage: junction_modes_counterfactual.py SITES.json LABEL DIR [DIR ...]
"""
import sys, re, math, json, glob, os, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import junction_source_track as J
from shapely.geometry import Polygon, Point
SIG, VMIN, HZ = 3.0, 2.0, 5.0
MI = re.compile(r'\[MTR IN\] tid=(\d+) yaw=(-?[0-9.]+) world_past=\[(.*?)\] center_past')
RAW = re.compile(r'\[MTR RAW\] tid=(\d+) kf_speed=([0-9.]+)m/s')
MR = re.compile(r'\[MODESROW\] locale=locale_approach tick=(\d+) tid=(\d+) cid=(-?\d+) h=([0-9.]+) (.*)')
MODE = re.compile(r'm\d+=\((-?[0-9.]+|nan),(-?[0-9.]+|nan),([0-9.]+)\)')
NPCR = re.compile(r'\[NPCROW\] tick=(\d+) npc=(\d+) x=(-?[0-9.]+) y=(-?[0-9.]+) v=(-?[0-9.]+)')
def land(path, sites):
    site = taken = None; rsu_xy = None; on = False; cad = None; live = False
    npc = []; nid = None; ready = {}; lraw = {}; lin = {}; recs = {}
    for line in open(path, errors='replace'):
        if 'MTR' not in line and 'ROW]' not in line and 'RSU CARLA' not in line: continue
        line = J.ANSI.sub('', line)
        m = J.SEED.search(line)
        if m: site, taken = m.group(1), m.group(2); rsu_xy = J.approach_rsu(sites, site); continue
        m = J.RSU.search(line)
        if m and rsu_xy is not None:
            on = math.hypot(float(m.group(1)) - rsu_xy[0], float(m.group(2)) - rsu_xy[1]) < 2.0; continue
        m = J.CAD.search(line)
        if m:
            if on: cad = int(m.group(1))
            live = on; continue
        m = RAW.search(line)
        if m and live and cad is not None: lraw[int(m.group(1))] = (cad, float(m.group(2))); continue
        m = MI.search(line)
        if m and live and cad is not None:
            p = J.PT.findall(m.group(3))
            if p: lin[int(m.group(1))] = (cad, float(m.group(2)), (float(p[-1][0]), float(p[-1][1])))
            continue
        m = MR.search(line)
        if m:
            if float(m.group(4)) != HZ or nid is None or int(m.group(3)) != nid: continue
            tid = int(m.group(2))
            if tid not in lraw or tid not in lin or lraw[tid][0] != lin[tid][0]: continue
            key = (lraw[tid][0], tid)
            if key in recs: continue
            modes = [(float(a), float(b), float(c)) for a, b, c in MODE.findall(m.group(5)) if a != 'nan']
            if len(modes) >= 2: recs[key] = (int(m.group(1)), lraw[tid][1], lin[tid][1], lin[tid][2], modes)
            continue
        m = NPCR.search(line)
        if m: nid = int(m.group(2)); npc.append((int(m.group(1)), float(m.group(3)), float(m.group(4)), float(m.group(5)))); continue
        m = J.READY.search(line)
        if m: ready = dict(kv.split('=', 1) for kv in m.group(1).split() if '=' in kv)
    cross = int(ready.get('crossing_tick', -1))
    if cross < 0 or not npc or site is None: return []
    polys = {l['id']: Polygon(l['polygon']) for l in sites[site]['locales'] if l['id'].startswith('locale_branch_')}
    xy = [(a, b, c) for a, b, c, _ in npc]
    out = []
    for (c0, tid), (t, kf, yaw, pos, modes) in sorted(recs.items()):
        lead = (cross - t) * 0.05
        if not (0.25 <= lead <= 2.0): continue
        g = J.truth_at(xy, c0)
        if g is None: continue          # no true position logged (run had handed off)
        gx, gy = g
        if math.hypot(pos[0] - gx, pos[1] - gy) > 6.0: continue
        vt = min(npc, key=lambda r: abs(r[0] - c0))[3]
        if vt < 1.0: continue
        vm = [((ex - pos[0]) * math.cos(yaw) + (ey - pos[1]) * math.sin(yaw)) / HZ for ex, ey, _ in modes]
        w = [x[2] for x in modes]
        if kf > VMIN:
            s = [wi / max(math.exp(-((v - kf) ** 2) / (2 * SIG ** 2)), 1e-300) for wi, v in zip(w, vm)]
        else:
            s = list(w)
        if sum(s) <= 0 or any(x != x or x == float('inf') for x in s): continue
        s = [x / sum(s) for x in s]
        wt = [si * math.exp(-((v - vt) ** 2) / (2 * SIG ** 2)) for si, v in zip(s, vm)] if vt > VMIN else list(s)
        wt = [x / sum(wt) for x in wt] if sum(wt) > 0 else list(s)
        dst = []
        for ex, ey, _ in modes:
            p = Point(ex, ey)
            dst.append(next((lid for lid, poly in polys.items() if poly.contains(p)), None))
        def agg(ws):
            pc = collections.defaultdict(float)
            for d, x in zip(dst, ws):
                if d is not None: pc[d] += x
            return pc.get(taken, 0.0), max([v for k, v in pc.items() if k != taken] or [0.0])
        g0 = J.truth_at(xy, c0 - 6); g1 = J.truth_at(xy, c0 + 2)
        if g0 is None or g1 is None: continue
        hd = math.atan2(g1[1] - g0[1], g1[0] - g0[0])
        ye = abs(math.degrees((yaw - hd + math.pi) % (2 * math.pi) - math.pi))
        pe = math.hypot(pos[0] - gx, pos[1] - gy)
        dl = hd - yaw
        def agg_rot(ws, shift):
            pc = collections.defaultdict(float)
            ox, oy = (gx, gy) if shift else pos
            for (ex, ey, _), x in zip(modes, ws):
                rx = ox + (ex - pos[0]) * math.cos(dl) - (ey - pos[1]) * math.sin(dl)
                ry = oy + (ex - pos[0]) * math.sin(dl) + (ey - pos[1]) * math.cos(dl)
                d = next((lid for lid, poly in polys.items() if poly.contains(Point(rx, ry))), None)
                if d is not None: pc[d] += x
            return pc.get(taken, 0.0), max([v for k, v in pc.items() if k != taken] or [0.0])
        out.append({'rot': agg_rot(w, False), 'rot_shift': agg_rot(w, True), 'yaw_err': ye, 'pos_err': pe, 'run': os.path.basename(path)[:-4], 'site': site, 'taken': taken, 'tick': t, 'lead_s': round(lead, 2),
                    'kf_ratio': round(kf / vt, 2), 'vmax_mode': round(max(vm), 2), 'v_true': vt,
                    'logged': agg(w), 'true_speed': agg(wt), 'no_speed': agg(s)})
    return out
sites = json.load(open(sys.argv[1])); label = sys.argv[2]
rows = []
for d in sys.argv[3:]:
    for p in sorted(glob.glob(os.path.join(d, 'br_*.log'))): rows += land(p, sites)
print(label, '| %d passes of %d runs (actor is the debug track, leads 0.25 to 2.0 s)' % (len(rows), len({r['run'] for r in rows})))
def line(tag, rs):
    n = len(rs)
    if not n: print('  %-28s 0' % tag); return
    cells = []
    for k in ('logged', 'true_speed', 'no_speed', 'rot', 'rot_shift'):
        cells.append('%.2f %.2f %.2f' % (sum(r[k][0] for r in rs) / n, sum(r[k][0] >= 0.5 for r in rs) / n, sum(r[k][1] >= 0.5 for r in rs) / n))
    print('  %-28s %4d | %s' % (tag, n, ' | '.join(cells)))
print('  group: passes | logged | true_speed | no_speed | rot | rot_shift   (each: mean p(exit taken), share exit taken at theta, share another exit at theta)')
line('all', rows)
for lo, hi in ((0, 0.8), (0.8, 1.2), (1.2, 1.5), (1.5, 2.0), (2.0, 99)):
    line('speed ratio %.1f to %.1f' % (lo, hi), [r for r in rows if lo <= r['kf_ratio'] < hi])
for lo, hi in ((0, 5), (5, 10), (10, 20), (20, 45), (45, 181)):
    line('heading error %d to %d deg' % (lo, hi), [r for r in rows if lo <= r['yaw_err'] < hi])
for lo, hi in ((0, 1), (1, 2), (2, 4), (4, 6.01)):
    line('position error %d to %d m' % (lo, hi), [r for r in rows if lo <= r['pos_err'] < hi])
ye = sorted(r['yaw_err'] for r in rows); pe = sorted(r['pos_err'] for r in rows)
q = lambda a, p: a[min(len(a) - 1, int(p * len(a)))]
if ye: print('  heading error deg p50 %.1f p90 %.1f | position error m p50 %.2f p90 %.2f' % (q(ye, .5), q(ye, .9), q(pe, .5), q(pe, .9)))
ex = collections.defaultdict(list)
for r in rows: ex[(r['site'], r['taken'].replace('locale_', ''))].append(r)
for k in sorted(ex): line('%s %s' % k, ex[k])
