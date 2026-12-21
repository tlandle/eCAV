#!/usr/bin/env python3
"""Road-topology destination policy on the recorded Multi-V2X zones (no model, CPU).

Adds one policy to the destination-by-lead rows of mtr_offline_eval.py. The
samples are selected by that script's own functions (same zones, decision
times, road users, tiles and true crossings), so the rows join one to one.

Policy. The road user's position at the decision time is moved from the RSU
frame to the town's map frame (pose of rsu_poses.json), matched to a driving
lane of the town's OpenDRIVE map, and the lane graph is followed along every
successor for speed x 5 s (the reach of the constant-velocity projection, same
speed). The policy names every tile that is the first other tile entered along
one of those paths. Lane changes are not followed. The path keeps the road
user's lateral offset from the lane centre.

Lane match: the nearest driving lane whose direction is within 90 degrees of
the motion heading (the nearest lane, else a neighbour up to four lanes away).
Inside a junction every connecting lane that passes within LAT_M of the position
with a direction within HEAD_DEG of the heading is a start lane as well, since
connecting lanes overlap there. A road user more than MATCH_M from every such
lane gets no path and the policy names nothing.

Output <out>_topo.csv, one row per road user, decision time, tile size and
origin: lane match, the tiles named, whether the entered tile is among them,
the crossing time along the lane, and the constant-velocity columns recomputed
for a check against the rows of mtr_offline_eval.py (--check). Columns union_*
give the combined policy that names the lane-graph tiles and the tile of the
constant-velocity projection.
Output <out>_topo_by_lead.csv: per tile size, class and lead bin the share of
crossings where the policy names a tile, names the entered tile, names only
wrong tiles, the mean number of tiles named and the crossing-time error, for
the topology policy and for the combined policy.

Usage (from the repository root, CARLA Python API on PYTHONPATH):
  python scripts/metro/topology_offline_eval.py --split test --past gt \
      --check evaluation_outputs/mtr_offline/off_test_gt_dest.csv --out OUT_PREFIX
"""
import argparse, csv, json, math, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mtr_offline_eval as E   # sample selection, tiles and kinematics of the model evaluation

STEP = 1.0        # m between lane points
HORIZON = E.FUT * E.DT
MATCH_M = 3.5     # farthest lane centre accepted as the road user's lane
LAT_M = 1.75      # junction: connecting lanes within this distance are start lanes
HEAD_DEG = 45.0   # junction: and within this heading difference
MAX_NODES = 4000


def adiff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


class TownMap:
    def __init__(self, town, xodr_dir):
        import carla
        self.carla = carla
        self.map = carla.Map(town, open(os.path.join(xodr_dir, town + '.xodr')).read())
        self.junction = {}

    def junction_lanes(self, wp):
        """Sampled connecting lanes of the junction holding wp: list of (x, y, yaw, waypoint)."""
        j = wp.get_junction()
        if j.id not in self.junction:
            pts = []
            for a, _b in j.get_waypoints(self.carla.LaneType.Driving):
                w, n = a, 0
                while w is not None and w.is_junction and w.road_id == a.road_id and w.lane_id == a.lane_id and n < 400:
                    t = w.transform
                    pts.append((t.location.x, t.location.y, t.rotation.yaw, w))
                    nx = w.next(STEP)
                    w = nx[0] if nx else None
                    n += 1
            self.junction[j.id] = pts
        return self.junction[j.id]

    def start_lanes(self, x, y, head_deg):
        """Start waypoints for a road user at (x, y) moving along head_deg (map frame)."""
        c = self.carla
        w0 = self.map.get_waypoint(c.Location(x=x, y=y, z=0.0), project_to_road=True, lane_type=c.LaneType.Driving)
        if w0 is None:
            return [], False
        cands = [w0]
        for step in (lambda w: w.get_left_lane(), lambda w: w.get_right_lane()):
            w = w0
            for _ in range(4):
                w = step(w)
                if w is None:
                    break
                if w.lane_type == c.LaneType.Driving:
                    cands.append(w)
        ok = [w for w in cands if adiff(w.transform.rotation.yaw, head_deg) <= 90.0 and
              math.hypot(w.transform.location.x - x, w.transform.location.y - y) <= MATCH_M]
        starts = []
        if ok:
            starts.append(min(ok, key=lambda w: math.hypot(w.transform.location.x - x, w.transform.location.y - y)))
        if w0.is_junction or (starts and starts[0].is_junction):
            best = {}
            for (px, py, yaw, w) in self.junction_lanes(w0 if w0.is_junction else starts[0]):
                d = math.hypot(px - x, py - y)
                if d <= LAT_M and adiff(yaw, head_deg) <= HEAD_DEG:
                    k = (w.road_id, w.lane_id)
                    if k not in best or d < best[k][0]:
                        best[k] = (d, w)
            have = {(w.road_id, w.lane_id) for w in starts}
            starts += [w for k, (d, w) in sorted(best.items()) if k not in have]
        return starts, bool(w0.is_junction)

    def tree(self, starts, x, y, reach):
        """Lane points reachable from the start lanes within reach metres.
        Returns a list of nodes (parent index, x, y, distance), breadth first;
        each start lane contributes a root at the road user's own position.
        Paths that merge onto one lane are kept apart (each path carries its own
        crossing state), bounded by MAX_NODES."""
        nodes, frontier = [], []
        for w in starts:
            t = w.transform
            off = (x - t.location.x, y - t.location.y)
            nodes.append((-1, x, y, 0.0))
            frontier.append((w, len(nodes) - 1, 0.0, t.rotation.yaw, off))
        while frontier and len(nodes) < MAX_NODES:
            nxt = []
            for w, pi, d, yaw0, off in frontier:
                if d + STEP > reach:
                    continue
                for n in w.next(STEP):
                    t = n.transform
                    r = math.radians(t.rotation.yaw - yaw0)
                    ox = off[0] * math.cos(r) - off[1] * math.sin(r)
                    oy = off[0] * math.sin(r) + off[1] * math.cos(r)
                    nodes.append((pi, t.location.x + ox, t.location.y + oy, d + STEP))
                    nxt.append((n, len(nodes) - 1, d + STEP, yaw0, off))
            frontier = nxt
        return nodes


def crossings(nodes_local, S, off, cur):
    """First entry into a tile other than cur along every path of the tree.
    nodes_local: list of (parent, x, y, distance) in the RSU frame.
    Returns {tile: smallest distance at which a path enters it first}."""
    out, crossed = {}, [False] * len(nodes_local)
    for i, (pi, x, y, d) in enumerate(nodes_local):
        if pi < 0:
            t = E.tile((x, y), S, off)
            if t != cur:
                crossed[i] = True
                out[t] = 0.0
            continue
        if crossed[pi]:
            crossed[i] = True
            continue
        if E.tile((x, y), S, off) == cur:
            continue
        crossed[i] = True
        _, px, py, pd = nodes_local[pi]
        for s in range(1, E.SUB + 1):
            f = s / E.SUB
            tq = E.tile((px + (x - px) * f, py + (y - py) * f), S, off)
            if tq != cur:
                dq = pd + (d - pd) * f
                if tq not in out or dq < out[tq]:
                    out[tq] = dq
                break
    return out


def main():
    here = os.path.dirname(os.path.abspath(__file__)); root = os.path.dirname(os.path.dirname(here))
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.join(root, 'models', 'multiv2x_mtr_wf_translaug'))
    ap.add_argument('--xodr', default='/home/atlas/carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive')
    ap.add_argument('--split', default='test'); ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--past', default='gt', choices=('gt', 'trk'))
    ap.add_argument('--vkf', default='step', choices=('step', '1s'))
    ap.add_argument('--tiles', default='30,50'); ap.add_argument('--max_zones', type=int, default=0)
    ap.add_argument('--check', default='', help='<prefix>_dest.csv of mtr_offline_eval.py: compare row keys and the cv columns')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    tiles = [float(x) for x in a.tiles.split(',')]
    poses = json.load(open(os.path.join(a.data, 'rsu_poses.json')))
    names = sorted(os.listdir(os.path.join(a.data, 'multiv2x_gt_traj', a.split)))
    if a.max_zones:
        names = names[:a.max_zones]
    maps, rows = {}, []
    for name in names:
        gt, trk, T = E.load_zone(a.data, a.split, name)
        src = gt if a.past == 'gt' else trk
        zone = name.replace('-traj.pickle', '')
        scen, rsu = zone.rsplit('-', 1); town = scen.split('__')[0]
        px, py, _pz, _roll, yaw, _pitch = poses[scen][rsu]
        cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        if town not in maps:
            maps[town] = TownMap(town, a.xodr)
        tm = maps[town]
        to_map = lambda p: (px + p[0] * cy - p[1] * sy, py + p[0] * sy + p[1] * cy)
        to_rsu = lambda q: ((q[0] - px) * cy + (q[1] - py) * sy, -(q[0] - px) * sy + (q[1] - py) * cy)
        for t0 in range(E.PAST, T - E.FUT, a.stride):
            for tid, arr in src.items():
                if tid not in gt or arr[t0, 7] <= 0 or gt[tid][t0, 7] <= 0:
                    continue
                if sum(arr[fi, 7] > 0 for fi in range(t0, t0 - E.PAST - 1, -1)) < E.MIN_VALID:
                    continue
                v, sp_step, acc, vs = E.kinematics(arr, t0)
                vk = vs if a.vkf == '1s' else v
                moving = float(np.hypot(*vk)) >= E.MIN_SPEED
                p0 = arr[t0, :2].copy()
                hv = v if sp_step > 0.3 else vs
                head = math.degrees(math.atan2(hv[1], hv[0])) if float(np.hypot(*hv)) > 0.3 else math.degrees(float(arr[t0, 6]))
                wx, wy = to_map(p0)
                starts, in_junction = tm.start_lanes(wx, wy, head + yaw)
                lane_err = min((math.hypot(w.transform.location.x - wx, w.transform.location.y - wy) for w in starts), default=float('nan'))
                nodes = tm.tree(starts, wx, wy, sp_step * HORIZON) if starts else []
                nl = [(pi,) + to_rsu((x, y)) + (d,) for pi, x, y, d in nodes]
                g = gt[tid]
                gpath = g[t0:t0 + E.FUT + 1, :2]; gvalid = g[t0:t0 + E.FUT + 1, 7] > 0
                cvp = E.cv_path(p0, v)
                for S in tiles:
                    for off in (0.0, S / 2.0):
                        cur = E.tile(g[t0, :2], S, off)
                        nv = int(np.argmin(gvalid)) if not gvalid.all() else len(gvalid)
                        true = E.first_crossing(gpath[:nv], S, off, cur) if nv >= 2 else None
                        if true is None and nv != E.FUT + 1:
                            continue
                        cr = crossings(nl, S, off, cur)
                        fc = E.first_crossing(cvp, S, off, cur)
                        row = dict(split=a.split, past=a.past, zone=zone, t0=t0, id=tid, speed_step=round(sp_step, 3),
                                   tile_m=S, origin=off, moving=int(moving), true_lead=(round(true[0], 3) if true else ''),
                                   turn='', lane_ok=int(bool(starts)), lane_err_m=('' if not starts else round(lane_err, 2)),
                                   in_junction=int(in_junction), n_start=len(starts), topo_n=len(cr),
                                   topo_tmin=(round(min(cr.values()) / sp_step, 3) if cr and sp_step > 0.1 else ''),
                                   topo_named='', topo_right='', topo_t='', cv_named='', cv_right='',
                                   topo_tiles='|'.join('%d:%d' % t for t in sorted(cr)),
                                   cv_tile=('%d:%d' % fc[1]) if fc else '',
                                   union_n=len(set(cr) | ({fc[1]} if fc else set())), union_right='')
                        if true:
                            hc = E.heading_change(g, t0, t0 + int(round(true[0] / E.DT)))
                            row['turn'] = '' if hc is None else int(hc >= 20.0)
                            row['topo_named'] = int(bool(cr)); row['topo_right'] = int(true[1] in cr)
                            if true[1] in cr and sp_step > 0.1:
                                row['topo_t'] = round(cr[true[1]] / sp_step, 3)
                            row['cv_named'] = int(bool(fc)); row['cv_right'] = int(bool(fc) and fc[1] == true[1])
                            row['union_right'] = int(row['topo_right'] or row['cv_right'])
                        rows.append(row)
        print(zone, 'rows', len(rows), flush=True)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out + '_topo.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)

    if a.check:
        ref = {(r['zone'], r['t0'], r['id'], float(r['tile_m']), float(r['origin'])): r for r in csv.DictReader(open(a.check))}
        mine = {(r['zone'], str(r['t0']), str(r['id']), r['tile_m'], r['origin']): r for r in rows}
        both = set(ref) & set(mine)
        dcv = sum(str(mine[k]['cv_right']) != ref[k].get('cv_right', '') for k in both)
        dld = sum(str(mine[k]['true_lead']) != ref[k]['true_lead'] and
                  (mine[k]['true_lead'] == '' or ref[k]['true_lead'] == '' or abs(float(mine[k]['true_lead']) - float(ref[k]['true_lead'])) > 1e-6)
                  for k in both)
        print('check against %s: rows here %d, there %d, common %d, cv_right differs %d, true_lead differs %d' % (
            a.check, len(mine), len(ref), len(both), dcv, dld))

    out, pct = [], lambda v, q: (round(float(np.percentile(v, q)), 3) if len(v) else '')
    for S in tiles:
        for cls in ('all', 'turn', 'no turn', 'slow'):
            lo = 0.0
            for hi in E.LEAD_EDGES:
                rs = [r for r in rows if r['tile_m'] == S and r['true_lead'] != '' and lo < r['true_lead'] <= hi and
                      ((cls == 'slow' and r['moving'] == 0) or
                       (cls != 'slow' and r['moving'] == 1 and (cls == 'all' or (cls == 'turn' and r['turn'] == 1) or
                                                                 (cls == 'no turn' and r['turn'] == 0))))]
                lo_, lo = lo, hi
                if not rs:
                    continue
                te = np.array([r['topo_t'] - r['true_lead'] for r in rs if r['topo_right'] == 1 and r['topo_t'] != ''])
                out.append(dict(tile_m=S, cls=cls, lead_lo=lo_, lead_hi=hi, n=len(rs),
                                lane_matched_pct=round(100 * np.mean([r['lane_ok'] for r in rs]), 1),
                                topo_named_pct=round(100 * np.mean([r['topo_named'] for r in rs]), 1),
                                topo_right_pct=round(100 * np.mean([r['topo_right'] for r in rs]), 1),
                                topo_wrong_only_pct=round(100 * np.mean([r['topo_named'] and not r['topo_right'] for r in rs]), 1),
                                topo_tiles_mean=round(float(np.mean([r['topo_n'] for r in rs])), 2),
                                topo_two_or_more_pct=round(100 * np.mean([r['topo_n'] >= 2 for r in rs]), 1),
                                topo_t_err_p10_s=pct(te, 10), topo_t_err_p50_s=pct(te, 50), topo_t_err_p90_s=pct(te, 90),
                                cv_right_pct=round(100 * np.mean([r['cv_right'] for r in rs]), 1),
                                cv_wrong_only_pct=round(100 * np.mean([r['cv_named'] and not r['cv_right'] for r in rs]), 1),
                                union_right_pct=round(100 * np.mean([r['union_right'] for r in rs]), 1),
                                union_wrong_only_pct=round(100 * np.mean([r['union_n'] > 0 and not r['union_right'] for r in rs]), 1),
                                union_tiles_mean=round(float(np.mean([r['union_n'] for r in rs])), 2)))
    with open(a.out + '_topo_by_lead.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)
    for S in tiles:
        nc = [r for r in rows if r['tile_m'] == S and r['moving'] == 1 and r['true_lead'] == '']
        if nc:
            print('tiles %.0f m, no crossing within 5 s: n %d, topology expects a crossing within 1 s %.1f%%, lane matched %.1f%%' % (
                S, len(nc), 100 * np.mean([r['topo_tmin'] != '' and r['topo_tmin'] <= 1.0 for r in nc]),
                100 * np.mean([r['lane_ok'] for r in nc])))
        print('tiles %.0f m, class all: lead bin | n | lane matched %% | topology right / wrong only %% | tiles named mean, two or more %% | '
              'cv right / wrong only %% | topology plus cv right / wrong only %%, tiles named mean' % S)
        for r in out:
            if r['tile_m'] == S and r['cls'] == 'all':
                print('  %.1f to %.1f | %d | %.1f | %.1f / %.1f | %.2f, %.1f | %.1f / %.1f | %.1f / %.1f, %.2f' % (
                    r['lead_lo'], r['lead_hi'], r['n'], r['lane_matched_pct'], r['topo_right_pct'], r['topo_wrong_only_pct'],
                    r['topo_tiles_mean'], r['topo_two_or_more_pct'], r['cv_right_pct'], r['cv_wrong_only_pct'],
                    r['union_right_pct'], r['union_wrong_only_pct'], r['union_tiles_mean']))
    print('wrote', a.out + '_topo.csv', len(rows), a.out + '_topo_by_lead.csv', len(out))


if __name__ == '__main__':
    main()
