#!/usr/bin/env python3
"""Forecast displacement against the actor's speed, per junction run.

For the approach edge's forecasts of the scripted actor ([MODESROW] rows with the
actor's carla id) this reports displacement / (true speed x horizon) at the 3 s
and 5 s endpoints, for the highest-scored mode and for the farthest mode, over
the straight part of the approach (ticks at least STRAIGHT_S before the
crossing, actor speed at least --vmin, default 5 m/s). A ratio of 1 means the forecast covers
the distance the actor covers at its current speed. Also the spacing of the
history the predictor received ([MTR IN] world_past): metres per sample over
metres per second, in seconds.

Usage: junction_forecast_speed.py --out OUT.csv [--vmin 5.0] DIR [DIR ...]
"""
import argparse, csv, glob, math, os, re

ANSI = re.compile(r'\x1b\[[0-9;]*m')
NPC = re.compile(r'\[NPCROW\] tick=(\d+) npc=(\d+) x=(-?[0-9.]+) y=(-?[0-9.]+) v=([0-9.]+)')
CAD = re.compile(r'\[MTR CADENCE DBG\] src_tick=(\d+)')
MTRIN = re.compile(r'\[MTR IN\] tid=(\d+) yaw=\S+ world_past=\[(.*?)\] center_past')
PT = re.compile(r'\((-?[0-9.]+),(-?[0-9.]+)\)')
MODES = re.compile(r'\[MODESROW\] locale=locale_approach tick=(\d+) tid=(\d+) cid=(-?\d+) h=([0-9.]+) (.*)')
MODE = re.compile(r'm\d+=\((-?[0-9.]+),(-?[0-9.]+),([0-9.]+)\)')
READY = re.compile(r'\[READYROW\] (.*)')
STRAIGHT_S = 2.5


def med(v):
    v = sorted(x for x in v if x == x)
    return v[len(v) // 2] if v else float('nan')


def land(path, vmin=5.0):
    npc, hist, rows, ready, nid = {}, {}, [], {}, None
    for line in open(path, errors='replace'):
        line = ANSI.sub('', line)
        m = NPC.search(line)
        if m:
            nid = int(m.group(2)); npc[int(m.group(1))] = float(m.group(5)); continue
        m = MTRIN.search(line)
        if m:
            hist[int(m.group(1))] = [(float(a), float(b)) for a, b in PT.findall(m.group(2))]; continue
        m = MODES.search(line)
        if m:
            modes = [(float(a), float(b), float(c)) for a, b, c in MODE.findall(m.group(5))]
            rows.append((int(m.group(1)), int(m.group(2)), int(m.group(3)), float(m.group(4)), modes, hist.get(int(m.group(2)))))
            continue
        m = READY.search(line)
        if m:
            ready = dict(kv.split('=', 1) for kv in m.group(1).split() if '=' in kv)
    if not ready or not npc:
        return None
    cross = int(ready.get('crossing_tick', -1))
    r_top = {3.0: [], 5.0: []}; r_far = {3.0: [], 5.0: []}; spacing = []
    for t, tid, cid, h, modes, pts in rows:
        if cid != nid or not pts or len(pts) < 3 or not modes or h not in r_top:
            continue
        if cross >= 0 and t > cross - int(STRAIGHT_S / 0.05):
            continue
        v = npc[min(npc, key=lambda k: abs(k - t))]
        if v < vmin:
            continue
        x0, y0 = pts[-1]
        d = [math.hypot(mx - x0, my - y0) for mx, my, _ in modes]
        top = max(range(len(modes)), key=lambda i: modes[i][2])
        r_top[h].append(d[top] / (v * h)); r_far[h].append(max(d) / (v * h))
        steps = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1)]
        spacing.append(med(steps) / v)
    name = os.path.basename(path)[:-4]; parts = name.split('_')
    return {'run': name, 'site': parts[1], 'arm': parts[2], 'seed': parts[-1].lstrip('s'), 'rows': len(r_top[5.0]),
            'history_step_s': round(med(spacing), 3),
            'top_mode_ratio_3s': round(med(r_top[3.0]), 3), 'top_mode_ratio_5s': round(med(r_top[5.0]), 3),
            'farthest_mode_ratio_3s': round(med(r_far[3.0]), 3), 'farthest_mode_ratio_5s': round(med(r_far[5.0]), 3)}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('dirs', nargs='+'); ap.add_argument('--out', required=True)
    ap.add_argument('--vmin', type=float, default=5.0)
    a = ap.parse_args(); out = []
    for d in a.dirs:
        for p in sorted(glob.glob(os.path.join(d, 'br_*.log'))):
            r = land(p, a.vmin)
            if r:
                r['dir'] = os.path.basename(d.rstrip('/')); out.append(r)
    if not out:
        raise SystemExit('no runs')
    with open(a.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)
    print(f'{len(out)} runs -> {a.out}')
    print('dir site: runs | history step (s) | top mode 3 s | top mode 5 s | farthest mode 3 s | farthest mode 5 s  (medians over runs of displacement / (speed x horizon))')
    key = {}
    for r in out:
        key.setdefault((r['dir'], r['site']), []).append(r)
    for (d, site), rs in sorted(key.items()):
        print('  %s %s: %d | %.3f | %.2f | %.2f | %.2f | %.2f' % (d, site, len(rs), med([r['history_step_s'] for r in rs]),
              med([r['top_mode_ratio_3s'] for r in rs]), med([r['top_mode_ratio_5s'] for r in rs]),
              med([r['farthest_mode_ratio_3s'] for r in rs]), med([r['farthest_mode_ratio_5s'] for r in rs])))


if __name__ == '__main__':
    main()
