#!/usr/bin/env python3
"""Offline evaluation of the deployed edge predictor on the recorded Multi-V2X zones.

The predictor is the campaign wrapper (overlay file given by --predictor_py,
checkpoint and config from the mtr_predictor block of --edge_yaml). Its _run_mtr
and _run_mtr_padded build the model input exactly as at the edge; this script
only supplies track histories from the dataset and reads the raw model output
(six modes, 25 steps of 0.2 s, scores) through a wrapper around the model call.

Data: <data>/multiv2x_gt_traj/<split>/<scenario>-<rsu>-traj.pickle (ground truth)
and <data>/multiv2x_pred_traj_mamba/<split>/... (tracker output), one file per
RSU zone, 5 Hz, states [x, y, z, l, w, h, yaw, valid] in the RSU-local frame.
The checkpoint was trained on the train zones with tracker pasts and ground-truth
futures, so results on the train split are in-sample.

Decision time t0: every --stride frames with 10 past and 25 future frames in the
file. A road user is predicted when its past source (--past gt or trk) is valid
at t0, has at least MIN_VALID valid frames in the 11-frame window and moves at
or above 2 m/s (the wrapper gives slower tracks a static prediction).

Input conditions (one model result per road user and condition):
  iso       the road user alone plus the wrapper's padding dummy (the deployed
            rule for the fastest track, AGENTSET_ISOLATE=cap ISOLATE_CAP=1)
  batch     all moving road users of the zone in one call
  rest      all moving road users except the fastest in one call (the deployed
            rule for the others; a single remaining track is not padded)
  side:<S>  only the moving road users in the same square tile of side S metres
            (the neighbours a partitioned edge would hold)
  cold:<S>  the same-tile road users with their full history plus the moving
            road users of the other tiles with their last 2 valid frames only
            (neighbours across the boundary known without their history)
  hist:<k>  alone plus dummy, history cut to the last k valid frames
"deployed" in the tables is iso for the fastest road user of the frame and rest
for the others.

--vkf sets the velocity handed to the wrapper as the tracker's estimate (it
selects the consumed mode and the 2 m/s rule): over the last step (default) or
over the last 1 s. The dataset holds boxes only, so the live Kalman velocity is
not available offline.

--q64 also reads all 64 decoder queries of the iso and batch calls before the
model keeps six of them in score order (distance threshold 2.5 m). Rows
iso64v/batch64v consume the query whose speed is closest to the track speed,
rows iso64w/batch64w the query with the largest certainty w.

Per result: FDE at 3 s and 5 s of the consumed mode (wrapper rule: the mode whose
5 s progress along the heading is closest to the track speed), of the
highest-scored mode and of the best of six, and of a constant-velocity
projection.

Destination by lead (conditions iso, batch, deployed). The local frame is cut
into square tiles (--tiles, two origins each). For every road user with a true
tile crossing within 3 s after t0, each policy names the tile it expects next:
  cv        constant velocity (velocity over the last 0.2 s of the past source)
  cvs       constant velocity with the velocity taken over the last 1 s
  ca        constant longitudinal acceleration (speed change over the last 1 s)
  prox      the tile across the nearest edge of the current tile (crossing time =
            distance to that edge over the current speed)
  mtr_used  the consumed mode: first other tile its path enters
  mtr_top   the highest-scored mode
  mtr_sum   wrapper certainty summed per first-entered tile, largest tile
  mtr_theta every tile whose summed certainty is at or above 0.5
Reported per lead bin: named, entered tile among the named, wrong only, and the
error of the estimated crossing time where the destination is right. For road
users with no true crossing within 5 s: how often a policy expects a crossing
within 1 s (a trigger that would fire without a crossing). Classes in the
summary: turn (heading change of 20 degrees or more from 2 s before to 2 s after
the crossing), accelerating and decelerating (1 m/s^2 or more over the last 1 s).

Run from the campaign worktree (relative paths of the yaml), GPU required:
  cd idfix_wt && python ../scripts/metro/mtr_offline_eval.py --out <prefix>
--dry skips the model (cv and ca only) and runs on a CPU.
"""
import argparse, csv, importlib.util, logging, math, os, pickle, sys, time
from collections import defaultdict, deque
import numpy as np

DT = 0.2
DEST_CONDS = ('iso', 'batch', 'deployed', 'iso64v', 'iso64w', 'batch64v', 'batch64w')
PAST, FUT = 10, 25
MIN_VALID = 5
MIN_SPEED = 2.0
LEAD_EDGES = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)
SUB = 8   # sub-steps per 0.2 s segment when locating a tile crossing


def tile(p, S, off):
    return (int(math.floor((p[0] - off) / S)), int(math.floor((p[1] - off) / S)))


def first_crossing(pts, S, off, cur=None):
    """pts: (K+1, 2), point k at k * DT. Returns (time_s, tile) of the first
    entry into a tile other than cur (default: the tile of pts[0]), or None."""
    if cur is None:
        cur = tile(pts[0], S, off)
    if tile(pts[0], S, off) != cur:
        return 0.0, tile(pts[0], S, off)
    for k in range(1, len(pts)):
        if tile(pts[k], S, off) == cur:
            continue
        a, b = pts[k - 1], pts[k]
        for s in range(1, SUB + 1):
            q = a + (b - a) * (s / SUB)
            tq = tile(q, S, off)
            if tq != cur:
                return ((k - 1) + s / SUB) * DT, tq
    return None


def prox_tile(p, S, off):
    """Nearest edge of the tile holding p: (distance_m, tile across that edge)."""
    i, j = tile(p, S, off)
    d = [(p[0] - (off + i * S), (i - 1, j)), (off + (i + 1) * S - p[0], (i + 1, j)),
         (p[1] - (off + j * S), (i, j - 1)), (off + (j + 1) * S - p[1], (i, j + 1))]
    return min(d, key=lambda x: x[0])


def cv_path(p0, v):
    return np.array([p0 + v * (k * DT) for k in range(FUT + 1)])


def ca_path(p0, v, a_lon):
    sp = float(np.hypot(*v))
    if sp < 1e-3:
        return np.repeat(p0[None, :], FUT + 1, axis=0)
    u = v / sp
    out = [p0.copy()]
    s, d = sp, 0.0
    for k in range(1, FUT + 1):
        s_new = max(0.0, s + a_lon * DT)
        d += 0.5 * (s + s_new) * DT
        s = s_new
        out.append(p0 + u * d)
    return np.array(out)


class Capture:
    """Wraps the model so the raw batch and output of the last call can be read."""
    def __init__(self, model):
        self.model, self.last = model, None

    def __call__(self, batch):
        out = self.model(batch)
        self.last = (batch, out)
        return out

    def __getattr__(self, k):
        return getattr(self.__dict__['model'], k)


def build_predictor(a):
    from omegaconf import OmegaConf
    spec = importlib.util.spec_from_file_location('mtr_edge_predictor_offline', a.predictor_py)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    if hasattr(mod, 'logger'):
        mod.logger.setLevel(logging.WARNING)   # the wrapper logs several INFO lines per call
    cfg = OmegaConf.load(a.edge_yaml)
    mp = OmegaConf.to_container(cfg.scenario.edge_list[0].mtr_predictor, resolve=True)
    pred = mod.MTREdgePredictor(
        cmp_root=mp.get('cmp_root'), mtr_checkpoint=mp.get('checkpoint'), cfg_yaml=mp.get('cfg_yaml'),
        intention_points_file=mp.get('intention_points_file'), dataset=mp.get('dataset', 'opv2v'),
        aggregator=mp.get('aggregator'), past_frames=mp.get('past_frames', 10),
        future_frames=mp.get('future_frames', 50), time_interval=mp.get('time_interval', 0.1),
        history_subsample=mp.get('history_subsample', 1), device=mp.get('device', 'cuda'),
        num_output_steps=25, output_dt=0.05, lane_map=None,
        budget_ms=1000.0, enable_amortization=False, enable_risk_budget=False, ego_vehicles=[])
    assert abs(pred._dt - DT) < 1e-9 and pred._past_frames == PAST and pred._future_frames == FUT, \
        (pred._dt, pred._past_frames, pred._future_frames)
    q64 = None
    if a.q64:
        import torch
        q64 = {}
        for m in pred.model.modules():
            if hasattr(m, 'generate_final_prediction'):
                def wrapped(pred_list, batch_dict, _o=m.generate_final_prediction):
                    sc, tr = pred_list[-1]
                    q64['scores'] = torch.softmax(sc, dim=-1).detach().cpu().numpy()
                    q64['trajs'] = tr.detach().cpu().numpy()
                    return _o(pred_list, batch_dict)
                m.generate_final_prediction = wrapped
        assert q64 is not None
    pred.model = Capture(pred.model)
    return pred, mp, q64


def make_track(tid, frames, speed, vel):
    """frames: list of (frame_index, state row), newest first."""
    from ecav.core.sensing.perception.obstacle_vehicle import ObstacleVehicle
    from ecav.core.sensing.tracking.obstacle_trajectory import ObstacleTrajectory
    from ecav.ecav_carla import Location, Rotation, Transform
    obs = ObstacleVehicle(corners=np.zeros((8, 3)), o3d_bbx=None, track_id=int(tid), tick_id=0)
    obs.kf_speed_mps = float(speed); obs.kf_vx = float(vel[0]); obs.kf_vy = float(vel[1]); obs.carla_id = int(tid)
    ot = ObstacleTrajectory(obs, deque())
    ot.trajectory = deque(Transform(location=Location(x=float(s[0]), y=float(s[1]), z=float(s[2])),
                                    rotation=Rotation(yaw=math.degrees(float(s[6])))) for _, s in frames)
    ot.ticks = deque(int(round(fi * DT / 0.05)) for fi, _ in frames)
    return ot


def run_call(pred, tracks, padded, q64=None):
    """One wrapper call. Returns ({tid: (modes_world (6, 25, 2), scores (6,), w (6,), used, top)}, extra).
    With q64 (all decoder queries before the model keeps six by score): extra holds
    '64v' (consumed = query whose speed is closest to the track speed) and '64w'
    (consumed = query with the largest certainty w), each {tid: same tuple over all queries}."""
    import torch  # noqa: F401
    pred.model.last = None
    if q64 is not None:
        q64.clear()
    if padded:
        pred._run_mtr_padded(tracks, 0, 0)
    else:
        pred._run_mtr(tracks, 0, 0)
    if pred.model.last is None:
        return {}, {}
    batch, out = pred.model.last
    ids = list(tracks.keys())
    if padded and len(tracks) == 1:
        ids = ids + [pred._PAD_TID]
    co = np.asarray(batch['input_dict']['center_objects_world'])
    pt = out['pred_trajs'].detach().cpu().numpy(); ps = out['pred_scores'].detach().cpu().numpy()
    assert pt.shape[0] == len(ids) == co.shape[0], (pt.shape, len(ids), co.shape)
    hz = pt.shape[2] * pred._dt
    def build(pt_, ps_, by_w):
        out = {}
        for i, tid in enumerate(ids):
            if tid == pred._PAD_TID:
                continue
            cx, cy, ch = float(co[i, 0]), float(co[i, 1]), float(co[i, 6])
            c, s = math.cos(ch), math.sin(ch)
            lx, ly = pt_[i, :, :, 0], pt_[i, :, :, 1]
            world = np.stack([cx + lx * c - ly * s, cy + lx * s + ly * c], axis=-1)
            vkf = float(tracks[tid].obstacle.kf_speed_mps)
            vm = pt_[i, :, -1, 0] / hz
            if vkf > pred._RANK_VMIN:
                order = np.argsort(np.abs(vm - vkf))
                w = ps_[i] * np.exp(-((vm - vkf) ** 2) / (2.0 * pred._RANK_SIGMA ** 2))
            else:
                order = np.argsort(-ps_[i]); w = ps_[i].astype(np.float64)
            w = w / w.sum() if float(w.sum()) > 1e-12 else np.full(len(w), 1.0 / len(w))
            used = int(np.argmax(w)) if by_w else int(order[0])
            out[tid] = (world, ps_[i].astype(np.float64), w, used, int(np.argmax(ps_[i])))
        return out
    res, extra = build(pt, ps, False), {}
    if q64 is not None and 'trajs' in q64:
        assert q64['trajs'].shape[0] == len(ids), (q64['trajs'].shape, len(ids))
        extra['64v'] = build(q64['trajs'], q64['scores'], False)
        extra['64w'] = build(q64['trajs'], q64['scores'], True)
    return res, extra


def load_zone(data, split, name):
    g = pickle.load(open(os.path.join(data, 'multiv2x_gt_traj', split, name), 'rb'))
    gt = {int(k): np.asarray(v, dtype=np.float64) for k, v in g['data'].items()}
    pf = os.path.join(data, 'multiv2x_pred_traj_mamba', split, name)
    trk = {}
    if os.path.exists(pf):
        p = pickle.load(open(pf, 'rb'))
        trk = {int(k): np.asarray(v, dtype=np.float64) for k, v in p['data'].items()}
    return gt, trk, len(g['timestamps'])


def kinematics(arr, t0):
    """Velocity over the last valid step, velocity over the last 1 s (or the longest
    shorter span with a valid frame), longitudinal acceleration over the last 1 s."""
    v = np.zeros(2); a = 0.0
    k = next((j for j in range(1, 4) if arr[t0 - j, 7] > 0), None)
    if k is None:
        return v, 0.0, a, v.copy()
    v = (arr[t0, :2] - arr[t0 - k, :2]) / (k * DT)
    sp = float(np.hypot(*v))
    ks = next((j for j in range(5, 0, -1) if t0 - j >= 0 and arr[t0 - j, 7] > 0), k)
    vs = (arr[t0, :2] - arr[t0 - ks, :2]) / (ks * DT)
    if t0 - 6 >= 0 and arr[t0 - 5, 7] > 0 and arr[t0 - 6, 7] > 0:
        sp_old = float(np.hypot(*(arr[t0 - 5, :2] - arr[t0 - 6, :2]))) / DT
        a = (sp - sp_old) / 1.0
    return v, sp, a, vs


def heading_change(g, t0, kc):
    """|heading change| in degrees between 2 s before and 2 s after frame kc (motion heading)."""
    def hd(i):
        i = min(max(i, 1), len(g) - 1)
        d = g[i, :2] - g[i - 1, :2]
        return math.atan2(d[1], d[0]) if float(np.hypot(*d)) > 0.05 else None
    h0, h1 = hd(kc - 10), hd(kc + 10)
    if h0 is None or h1 is None:
        return None
    return abs(math.degrees(math.atan2(math.sin(h1 - h0), math.cos(h1 - h0))))


def main():
    here = os.path.dirname(os.path.abspath(__file__)); root = os.path.dirname(os.path.dirname(here))
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.join(root, 'models', 'multiv2x_mtr_wf_translaug'))
    ap.add_argument('--split', default='test'); ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--past', default='gt', choices=('gt', 'trk'))
    ap.add_argument('--predictor_py', default=os.path.join(root, 'scripts', 'overlays', 'mtr_edge_predictor_1s.py'))
    ap.add_argument('--edge_yaml', default=os.path.join(root, 'scripts', 'branching_jgtloc', 'openscenario_1_branch_k2.yaml'))
    ap.add_argument('--tiles', default='30,50'); ap.add_argument('--side', default='50')
    ap.add_argument('--hist', default='2,3,5'); ap.add_argument('--max_zones', type=int, default=0)
    ap.add_argument('--dry', action='store_true'); ap.add_argument('--out', required=True)
    ap.add_argument('--vkf', default='step', choices=('step', '1s'),
                    help='velocity handed to the wrapper as the tracker estimate: over the last step or over the last 1 s')
    ap.add_argument('--q64', action='store_true', help='also evaluate selection over all decoder queries (iso and batch)')
    a = ap.parse_args()
    tiles = [float(x) for x in a.tiles.split(',')]; sides = [float(x) for x in a.side.split(',') if x]
    hists = [int(x) for x in a.hist.split(',') if x]
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    pred = None
    sys.path.insert(0, os.getcwd())            # the worktree's ecav package
    logging.basicConfig(level=logging.WARNING)
    if not a.dry:
        import torch
        from PIL import Image
        pred, mp, q64 = build_predictor(a)
        print('predictor', a.predictor_py, 'checkpoint', mp.get('checkpoint'), flush=True)
    names = sorted(os.listdir(os.path.join(a.data, 'multiv2x_gt_traj', a.split)))
    if a.max_zones:
        names = names[:a.max_zones]
    fde_rows, dst_rows = [], []
    n_calls, t_start = 0, time.time()
    for zi, name in enumerate(names):
        gt, trk, T = load_zone(a.data, a.split, name)
        src = gt if a.past == 'gt' else trk
        zone = name.replace('-traj.pickle', '')
        if pred is not None:
            scen, rsu = zone.rsplit('-', 1)
            img = Image.open(os.path.join(a.data, 'lane_maps', f'{scen}_{rsu}.png'))
            if img.mode != 'RGB':
                img = img.convert('RGB')
            pred.set_lane_map(torch.from_numpy(np.array(img, dtype=np.uint8)))
            pred.reset_cache()
        for t0 in range(PAST, T - FUT, a.stride):
            cand = {}
            for tid, arr in src.items():
                if tid not in gt or arr[t0, 7] <= 0 or gt[tid][t0, 7] <= 0:
                    continue
                win = [(fi, arr[fi]) for fi in range(t0, t0 - PAST - 1, -1) if arr[fi, 7] > 0]
                if len(win) < MIN_VALID:
                    continue
                v, sp, acc, vs = kinematics(arr, t0)
                vk = vs if a.vkf == '1s' else v          # the velocity handed to the wrapper as the tracker's estimate
                cand[tid] = dict(win=win, v=v, sp=float(np.hypot(*vk)), sp_step=sp, acc=acc, vs=vs, vk=vk, p0=arr[t0, :2].copy())
            moving = {tid: c for tid, c in cand.items() if c['sp'] >= MIN_SPEED}
            if sides:       # neighbours across the boundary of the first --side tile size
                tl = {tid: tile(c['p0'], sides[0], 0.0) for tid, c in moving.items()}
                for tid, c in moving.items():
                    oth = [float(np.hypot(*(moving[o]['p0'] - c['p0']))) for o in moving if tl[o] != tl[tid]]
                    c['n_other'] = len(oth); c['d_other'] = round(min(oth), 2) if oth else ''
            res = defaultdict(dict)   # cond -> tid -> result
            if pred is not None and moving:
                tr = {tid: make_track(tid, c['win'], c['sp'], c['vk']) for tid, c in moving.items()}

                def call(cond, tracks, padded, extra_ok=False):
                    r, ex = run_call(pred, tracks, padded, q64 if extra_ok else None)
                    res[cond].update(r)
                    for suf, d in ex.items():
                        res[cond + suf].update(d)
                    return 1
                for tid in moving:
                    n_calls += call('iso', {tid: tr[tid]}, True, True)
                    for k in hists:
                        c = moving[tid]
                        if len(c['win']) > k:
                            n_calls += call(f'hist:{k}', {tid: make_track(tid, c['win'][:k], c['sp'], c['vk'])}, True)
                n_calls += call('batch', tr, len(tr) == 1, True)
                fastest = max(moving, key=lambda t: moving[t]['sp'])
                rest = {t: o for t, o in tr.items() if t != fastest}
                if rest:
                    n_calls += call('rest', rest, False)
                res['deployed'][fastest] = res['iso'].get(fastest)
                for t in rest:
                    res['deployed'][t] = res['rest'].get(t)
                res['deployed'] = {t: r for t, r in res['deployed'].items() if r is not None}
                for S in sides:
                    grp = defaultdict(dict)
                    for tid, c in moving.items():
                        grp[tile(c['p0'], S, 0.0)][tid] = tr[tid]
                    for g_ in grp.values():
                        n_calls += call(f'side:{int(S)}', g_, len(g_) == 1)
                        others = {t: make_track(t, moving[t]['win'][:2], moving[t]['sp'], moving[t]['vk'])
                                  for t in moving if t not in g_}
                        if others:
                            r, _ = run_call(pred, {**g_, **others}, False); n_calls += 1
                            res[f'cold:{int(S)}'].update({t: r[t] for t in g_ if t in r})
                        else:       # no road user in another tile: the input equals the batch input
                            res[f'cold:{int(S)}'].update({t: res['batch'][t] for t in g_ if t in res['batch']})
            for tid, c in cand.items():
                g = gt[tid]
                fut_ok = {h: g[t0 + int(round(h / DT)), 7] > 0 for h in (3.0, 5.0)}
                gpath = g[t0:t0 + FUT + 1, :2]; gvalid = g[t0:t0 + FUT + 1, 7] > 0
                cvp, cap_, cvsp = cv_path(c['p0'], c['v']), ca_path(c['p0'], c['v'], c['acc']), cv_path(c['p0'], c['vs'])
                base = dict(split=a.split, past=a.past, zone=zone, t0=t0, id=tid, speed=round(c['sp'], 3), speed_step=round(c['sp_step'], 3),
                            acc=round(c['acc'], 3), n_moving=len(moving), n_valid_hist=len(c['win']),
                            n_other_tile=c.get('n_other', ''), d_other_min=c.get('d_other', ''))
                def fde(path, h):
                    k = int(round(h / DT))
                    return float(np.hypot(*(path[k] - g[t0 + k, :2]))) if fut_ok[h] else ''
                if tid in moving:
                    gd = {h: (float(np.hypot(*(g[t0 + int(round(h / DT)), :2] - c['p0']))) if fut_ok[h] else '') for h in (3.0, 5.0)}
                    row = dict(base, cond='cv', fde3_used=fde(cvp, 3.0), fde5_used=fde(cvp, 5.0), gt_disp3=gd[3.0], gt_disp5=gd[5.0])
                    fde_rows.append(row)
                    fde_rows.append(dict(base, cond='cvs', fde3_used=fde(cvsp, 3.0), fde5_used=fde(cvsp, 5.0), gt_disp3=gd[3.0], gt_disp5=gd[5.0]))
                    for cond, rr in res.items():
                        if tid not in rr or cond == 'rest':
                            continue
                        world, sc, w, used, top = rr[tid]
                        full = np.concatenate([np.repeat(c['p0'][None, None, :], world.shape[0], axis=0), world], axis=1)  # (modes, 26, 2)
                        row = dict(base, cond=cond)
                        for h in (3.0, 5.0):
                            k = int(round(h / DT)); tag = str(int(h))
                            if fut_ok[h]:
                                d = np.hypot(*(full[:, k, :] - g[t0 + k, :2]).T)
                                row['fde%s_used' % tag] = float(d[used]); row['fde%s_top' % tag] = float(d[top])
                                row['fde%s_best' % tag] = float(d.min())
                            else:
                                row['fde%s_used' % tag] = row['fde%s_top' % tag] = row['fde%s_best' % tag] = ''
                        row['gt_disp3'], row['gt_disp5'] = gd[3.0], gd[5.0]
                        for h in (3.0, 5.0):
                            k = int(round(h / DT)); dm = np.hypot(*(full[:, k, :] - c['p0']).T)
                            row['disp%d_used' % int(h)] = float(dm[used]); row['disp%d_far' % int(h)] = float(dm.max())
                        row['p_used'] = float(w[used]); row['same_mode'] = int(used == top)
                        fde_rows.append(row)
                # destination by lead
                for S in tiles:
                    for off in (0.0, S / 2.0):
                        cur = tile(g[t0, :2], S, off)
                        nv = int(np.argmin(gvalid)) if not gvalid.all() else len(gvalid)   # valid prefix length
                        true = first_crossing(gpath[:nv], S, off, cur) if nv >= 2 else None
                        covered = nv == FUT + 1
                        if true is None and not covered:
                            continue          # future not recorded far enough to say "no crossing"
                        pol = {}
                        for nm, path in (('cv', cvp), ('ca', cap_), ('cvs', cvsp)):
                            fc = first_crossing(path, S, off, cur)
                            pol[nm] = ({fc[1]} if fc else set(), fc[0] if fc else None)
                        pd_, pt_ = prox_tile(c['p0'], S, off)
                        pol['prox'] = ({pt_}, (pd_ / c['sp']) if c['sp'] > 0.1 else None)
                        conds = [cnd for cnd in DEST_CONDS if tid in res.get(cnd, {})]
                        out = dict(base, tile_m=S, origin=off, moving=int(tid in moving),
                                   true_lead=(round(true[0], 3) if true else ''),
                                   turn='', cv_t=pol['cv'][1] if pol['cv'][1] is not None else '',
                                   ca_t=pol['ca'][1] if pol['ca'][1] is not None else '',
                                   cvs_t=pol['cvs'][1] if pol['cvs'][1] is not None else '',
                                   prox_t=round(pol['prox'][1], 3) if pol['prox'][1] is not None else '')
                        if true:
                            kc = t0 + int(round(true[0] / DT))
                            hc = heading_change(g, t0, kc)
                            out['turn'] = '' if hc is None else int(hc >= 20.0)
                            for nm in ('cv', 'ca', 'cvs', 'prox'):
                                out[nm + '_named'] = int(bool(pol[nm][0])); out[nm + '_right'] = int(true[1] in pol[nm][0])
                        for cnd in conds:
                            world, sc, w, used, top = res[cnd][tid]
                            full = np.concatenate([np.repeat(c['p0'][None, None, :], world.shape[0], axis=0), world], axis=1)
                            fcs = [first_crossing(full[m], S, off, cur) for m in range(world.shape[0])]
                            mass, tsum = defaultdict(float), defaultdict(float)
                            for m, fc in enumerate(fcs):
                                if fc:
                                    mass[fc[1]] += float(w[m]); tsum[fc[1]] += float(w[m]) * fc[0]
                            p1 = sum(float(w[m]) for m, fc in enumerate(fcs) if fc and fc[0] <= 1.0)
                            pre = cnd + '_'
                            out[pre + 'used_t'] = fcs[used][0] if fcs[used] else ''
                            out[pre + 'top_t'] = fcs[top][0] if fcs[top] else ''
                            out[pre + 'p_cross_1s'] = round(p1, 4)
                            best = max(mass, key=mass.get) if mass else None
                            out[pre + 'sum_t'] = (tsum[best] / mass[best]) if best is not None else ''
                            out[pre + 'sum_p'] = round(mass[best], 4) if best is not None else ''
                            if true:
                                th = {tl for tl, pm in mass.items() if pm >= 0.5}
                                for nm, named in (('used', {fcs[used][1]} if fcs[used] else set()),
                                                  ('top', {fcs[top][1]} if fcs[top] else set()),
                                                  ('sum', {best} if best is not None else set()), ('theta', th)):
                                    out[pre + nm + '_named'] = int(bool(named)); out[pre + nm + '_right'] = int(true[1] in named)
                                out[pre + 'p_true'] = round(mass.get(true[1], 0.0), 4)
                        dst_rows.append(out)
        el = time.time() - t_start
        print(f'[{zi + 1}/{len(names)}] {zone} T={T} fde_rows={len(fde_rows)} dst_rows={len(dst_rows)} calls={n_calls} {el:.0f}s', flush=True)

    def dump(path, rows):
        keys = []
        for r in rows:
            for k in r:
                if k not in keys:
                    keys.append(k)
        with open(path, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=keys, restval=''); w.writeheader(); w.writerows(rows)
    tag = f'{a.out}_{a.split}_{a.past}' + ('_vkf1s' if a.vkf == '1s' else '')
    dump(tag + '_fde.csv', fde_rows); dump(tag + '_dest.csv', dst_rows)
    print('wrote', tag + '_fde.csv', len(fde_rows), tag + '_dest.csv', len(dst_rows))
    summarize(fde_rows, dst_rows, tag + '_summary.txt')


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else float('nan')


def summarize(fde_rows, dst_rows, path):
    L = []
    # FDE per condition on the road users present under every condition of the comparison
    by = defaultdict(dict)
    for r in fde_rows:
        by[(r['zone'], r['t0'], r['id'])][r['cond']] = r
    conds = sorted({r['cond'] for r in fde_rows}, key=lambda c: (c not in ('cv', 'cvs'), c))
    L.append('FDE (m) of the consumed mode, road users at or above 2 m/s with ground truth at the horizon')
    L.append('condition | n | FDE 3 s median | mean | p90 | FDE 5 s median | mean | p90 | highest-scored mode FDE 5 s median | closest returned mode FDE 5 s median (of six; of all queries in the 64 rows) | same mode consumed and highest-scored')
    for c in conds:
        rs = [d[c] for d in by.values() if c in d and d[c].get('fde5_used') not in ('', None)]
        if not rs:
            continue
        f3 = np.array([r['fde3_used'] for r in rs if r['fde3_used'] != ''], dtype=float)
        f5 = np.array([r['fde5_used'] for r in rs], dtype=float)
        t5 = np.array([r['fde5_top'] for r in rs if r.get('fde5_top', '') != ''], dtype=float)
        b5 = np.array([r['fde5_best'] for r in rs if r.get('fde5_best', '') != ''], dtype=float)
        sm = [r['same_mode'] for r in rs if 'same_mode' in r]
        L.append(f'{c} | {len(rs)} | {pct(f3, 50):.2f} | {f3.mean():.2f} | {pct(f3, 90):.2f} | {pct(f5, 50):.2f} | {f5.mean():.2f} | {pct(f5, 90):.2f} | '
                 f'{pct(t5, 50):.2f} | {pct(b5, 50):.2f} | {(100.0 * np.mean(sm)) if sm else float("nan"):.1f}%')
    L.append('')
    L.append('Forecast length: displacement from the decision position divided by speed x horizon (median over road users with ground truth at 5 s)')
    L.append('condition | n | consumed mode 3 s | 5 s | farthest mode 3 s | 5 s | ground truth 3 s | 5 s')
    for c in conds:
        rs = [d[c] for d in by.values() if c in d and c not in ('cv', 'cvs') and d[c].get('gt_disp5', '') != '' and d[c].get('disp5_used', '') != '']
        if not rs:
            continue
        def rat(key, h):
            return float(np.median([float(r[key]) / (float(r['speed']) * h) for r in rs if r.get(key, '') != '']))
        L.append(f'{c} | {len(rs)} | {rat("disp3_used", 3.0):.2f} | {rat("disp5_used", 5.0):.2f} | {rat("disp3_far", 3.0):.2f} | {rat("disp5_far", 5.0):.2f} | '
                 f'{rat("gt_disp3", 3.0):.2f} | {rat("gt_disp5", 5.0):.2f}')
    L.append('')
    L.append('Paired differences in FDE 5 s of the consumed mode (same road user and decision time under both conditions)')
    L.append('pair | n | median of (first minus second) | mean | share with first larger by more than 1 m | share with second larger by more than 1 m')
    pairs = [('batch', 'iso'), ('deployed', 'iso'), ('iso64v', 'iso'), ('iso64w', 'iso'), ('batch64v', 'batch'), ('batch64w', 'batch'),
             ('iso64w', 'cv'), ('batch64w', 'cv')] + [(c, 'batch') for c in conds if c.startswith('side:') or c.startswith('cold:')] + \
            [(c, 'iso') for c in conds if c.startswith('hist:')] + [('iso', 'cv'), ('batch', 'cv'), ('deployed', 'cv'), ('cvs', 'cv'), ('iso', 'cvs'), ('batch', 'cvs'), ('deployed', 'cvs')]
    for x, y in pairs:
        d = np.array([float(v[x]['fde5_used']) - float(v[y]['fde5_used']) for v in by.values()
                      if x in v and y in v and v[x].get('fde5_used', '') != '' and v[y].get('fde5_used', '') != ''])
        if len(d):
            L.append(f'{x} minus {y} | {len(d)} | {np.median(d):+.2f} | {d.mean():+.2f} | {100 * np.mean(d > 1):.1f}% | {100 * np.mean(d < -1):.1f}%')
    L.append('')
    L.append('The same differences for road users with a moving road user of another tile within 20 m (first --side tile size)')
    L.append('pair | n | median of (first minus second) | mean | share with first larger by more than 1 m | share with second larger by more than 1 m')
    near = [v for v in by.values() if v.get('cv') and v['cv'].get('d_other_min', '') != '' and float(v['cv']['d_other_min']) <= 20.0]
    for x, y in [('iso', 'batch')] + [(c, 'batch') for c in conds if c.startswith('side:') or c.startswith('cold:')]:
        d = np.array([float(v[x]['fde5_used']) - float(v[y]['fde5_used']) for v in near
                      if x in v and y in v and v[x].get('fde5_used', '') != '' and v[y].get('fde5_used', '') != ''])
        if len(d):
            L.append(f'{x} minus {y} | {len(d)} | {np.median(d):+.2f} | {d.mean():+.2f} | {100 * np.mean(d > 1):.1f}% | {100 * np.mean(d < -1):.1f}%')
    L.append('')
    for S in sorted({r['tile_m'] for r in dst_rows}):
        rows = [r for r in dst_rows if r['tile_m'] == S and r['moving']]
        L.append(f'Destination by lead, tiles of {S:.0f} m (two origins pooled), road users at or above 2 m/s with a true crossing within 3 s')
        L.append('lead bin (s) | class | n | policy: named % / entered tile among named % / wrong only % / median crossing-time error (s) [p10, p90]')
        for cls in ('all', 'turn', 'no turn', 'accelerating', 'decelerating'):
            lo = 0.0
            for hi in LEAD_EDGES:
                rs = [r for r in rows if r['true_lead'] != '' and lo < float(r['true_lead']) <= hi and
                      (cls == 'all' or (cls == 'turn' and r['turn'] == 1) or (cls == 'no turn' and r['turn'] == 0) or
                       (cls == 'accelerating' and float(r['acc']) >= 1.0) or (cls == 'decelerating' and float(r['acc']) <= -1.0))]
                lo_, lo = lo, hi
                if not rs:
                    continue
                parts = []
                pols = [('prox', 'prox', 'prox_t'), ('cv', 'cv', 'cv_t'), ('cvs', 'cvs', 'cvs_t'), ('ca', 'ca', 'ca_t')]
                for cnd in DEST_CONDS:
                    pols += [(f'{cnd}:used', f'{cnd}_used', f'{cnd}_used_t'), (f'{cnd}:top', f'{cnd}_top', f'{cnd}_top_t'),
                             (f'{cnd}:sum', f'{cnd}_sum', f'{cnd}_sum_t'), (f'{cnd}:theta', f'{cnd}_theta', None)]
                for label, key, tkey in pols:
                    have = [r for r in rs if r.get(key + '_named', '') != '']
                    if not have:
                        continue
                    named = np.mean([r[key + '_named'] for r in have]); right = np.mean([r[key + '_right'] for r in have])
                    wrong = np.mean([int(r[key + '_named'] and not r[key + '_right']) for r in have])
                    s = f'{label} n={len(have)} {100 * named:.1f}/{100 * right:.1f}/{100 * wrong:.1f}'
                    if tkey:
                        te = np.array([float(r[tkey]) - float(r['true_lead']) for r in have if r[key + '_right'] and r.get(tkey, '') != ''])
                        if len(te):
                            s += f'/{np.median(te):+.2f} [{pct(te, 10):+.2f}, {pct(te, 90):+.2f}]'
                    parts.append(s)
                L.append(f'({lo_:.1f}, {hi:.1f}] | {cls} | {len(rs)} | ' + ' ; '.join(parts))
        nc = [r for r in rows if r['true_lead'] == '']
        if nc:
            s = [f'prox {100 * np.mean([r["prox_t"] != "" and float(r["prox_t"]) <= 1.0 for r in nc]):.1f}%',
                 f'cv {100 * np.mean([r["cv_t"] != "" and float(r["cv_t"]) <= 1.0 for r in nc]):.1f}%',
                 f'cvs {100 * np.mean([r["cvs_t"] != "" and float(r["cvs_t"]) <= 1.0 for r in nc]):.1f}%',
                 f'ca {100 * np.mean([r["ca_t"] != "" and float(r["ca_t"]) <= 1.0 for r in nc]):.1f}%']
            for cnd in DEST_CONDS:
                hv = [r for r in nc if r.get(cnd + '_p_cross_1s', '') != '']
                if hv:
                    s.append(f'{cnd}:used {100 * np.mean([r[cnd + "_used_t"] != "" and float(r[cnd + "_used_t"]) <= 1.0 for r in hv]):.1f}%')
                    s.append(f'{cnd}:certainty of a crossing within 1 s at or above 0.5 {100 * np.mean([float(r[cnd + "_p_cross_1s"]) >= 0.5 for r in hv]):.1f}%')
            L.append(f'No true crossing within 5 s (n={len(nc)}): share where the policy expects a crossing within 1 s: ' + ' ; '.join(s))
        slow = [r for r in dst_rows if r['tile_m'] == S and not r['moving'] and r['true_lead'] != '']
        L.append(f'True crossings within 3 s by road users below 2 m/s at the decision time (static prediction, no model call): {len(slow)}')
        L.append('')
    open(path, 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
