#!/usr/bin/env python3
"""Per run: where the predictor's certainty goes, and what the trigger and the vehicle read from it.

The campaign predictor (scripts/overlays/mtr_edge_predictor_1s.py) returns six modes per moving track.
It orders them by |v_m - v_kf| (mode speed against the tracker's speed) and scores them with the
reweighted certainty w_m = s_m exp(-(v_m - v_kf)^2 / 2 sigma^2), normalised. [MODESROW] prints the modes
in that order with that certainty. Three readers use them:

  wrapper     pred.predicted_trajectory = the first mode in the order (the +3.00s row of the evaluation block)
  vehicle     behaviour agent: the prediction_mode_top_k (2) modes with the highest certainty
  trigger     runner, [CONFROW]: p[exit] = sum of the certainty of the modes whose endpoint lies in that exit

The order and the certainty need not agree. A mode that stays near the track's position (stationary
mode) can be last in the order and still hold the highest certainty. This lander measures, for forecasts
of the actor (matched within GATE_M by ground truth, as in junction_dst_forecast.py):

  topstat   rows whose highest-certainty mode is stationary (3 s endpoint within STAT_M of the track)
  pairdiff  rows where the two highest-certainty modes are not the first two of the order
  mstat     certainty summed over the stationary modes
  fde3s     FDE at 3 s, best of the two highest-certainty modes (the vehicle's pair)
  fde3o     FDE at 3 s, best of the first two of the order (the wrapper's pair)
  fde3b     FDE at 3 s, best of the six

on the source edge in windows before the crossing and on the edge of the exit taken after it, and from
[CONFROW] the trigger's view at fixed leads before the crossing: p[taken], the largest p of another
exit, and the certainty assigned to no exit (1 - sum). lead_theta_s is the lead at the first tick with
p[taken] >= theta, sustained_theta_s the lead from which p[taken] stays >= theta until the crossing.
The rows before the crossing do not depend on the arm.

Usage: junction_mode_mass.py --label L --out OUT.csv [--frames-root DIR] [--gate 6.0] [--stat 3.0] [--theta 0.5] RUNDIR...
"""
import collections, csv, glob, math, os, re, statistics, sys

args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out'); froot = opt('--frames-root')
GATE = float(opt('--gate', '6.0')); STAT = float(opt('--stat', '3.0')); THETA = float(opt('--theta', '0.5'))
ANSI = re.compile(r'\x1b\[[0-9;]*m')
SRCWIN = ((-100, -60), (-60, -40), (-40, -20), (-20, 0))
DSTWIN = ((0, 20), (20, 40), (40, 60), (60, 100))
LEADS = (3.0, 2.0, 1.5, 1.0, 0.5, 0.25)
EV = re.compile(r'\[EVAL\] tick=(\d+) .*Track (-?\d+) -> \S+ \(CARLA ID (\d+)\)')
MR = re.compile(r'\[MODESROW\] locale=(\S+) tick=(\d+) tid=(-?\d+) cid=(\d+) h=([\d.]+) (.*)')
MODE = re.compile(r'm\d=\(([-\d.na]+),([-\d.na]+),([-\d.]+)\)')
XY = re.compile(r'x=\s*(-?[\d.]+), y=\s*(-?[\d.]+)')
CONF = re.compile(r'\[CONFROW\] tick=(\d+) npc=(\d+) src=(\S+) taken=(\S+) n_modes=(\d+)(.*)')
PB = re.compile(r'p\[(\S+?)\]=([\d.]+)')
rows = []
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; stamp = None; blocks = []; cur = None; blk = None; conf = {}
        for line in open(p, errors='replace'):
            if 'TRAJECTORY EVALUATION]' in line:
                blk = dict(locale=None, ents=[]); blocks.append(blk); cur = None
            elif '[EVAL] tick=' in line:
                mm = EV.search(line)
                if mm and blk is not None:
                    cur = dict(tick=int(mm.group(1)), tid=int(mm.group(2)), cid=int(mm.group(3)), err=None, pos=None, modes=None)
                    blk['ents'].append(cur)
            elif cur is not None and cur['pos'] is None and 'Predicted:' in line:
                mm = XY.search(line)
                if mm: cur['pos'] = (float(mm.group(1)), float(mm.group(2)))
            elif cur is not None and 'Position Error:' in line:
                mm = re.search(r'Position Error:\s*([\d.]+)m', line)
                if mm: cur['err'] = float(mm.group(1))
            elif '[MODESROW]' in line:
                mm = MR.search(ANSI.sub('', line))
                if mm and cur is not None and int(mm.group(2)) == cur['tick'] and int(mm.group(3)) == cur['tid']:
                    blk['locale'] = mm.group(1)
                    if float(mm.group(5)) == 3.0:
                        cur['modes'] = [(float(a), float(b), float(c)) for a, b, c in MODE.findall(mm.group(6))
                                        if 'nan' not in a and 'nan' not in b]
            elif '[CONFROW]' in line:
                mm = CONF.search(ANSI.sub('', line))
                if mm:
                    conf[int(mm.group(1))] = (int(mm.group(5)), {k: float(v) for k, v in PB.findall(mm.group(6))})
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
            elif 'MigrationMetricsLogger: wrote' in line:
                mm = re.search(r'-> \S*?(migration_[\d_]+)', line)
                if mm: stamp = mm.group(1)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        actor, taken, cr = int(g('npc')), g('taken'), int(g('crossing_tick'))
        fr = glob.glob(os.path.join(froot or os.path.dirname(d), stamp or '_none_', 'migration_frames_*.csv'))
        gt = {}
        if fr:
            for r in csv.DictReader(open(fr[0])):
                if r['carla_id'] == str(actor) and r.get('gt_x') not in (None, ''):
                    x, y = float(r['gt_x']), float(r['gt_y'])
                    if x != 0.0 or y != 0.0: gt[int(r['tick'])] = (x, y)

        def stats(e):
            """Per forecast with distinct modes: (topstat, pairdiff, mstat, fde3s, fde3o, fde3b); None if uniform."""
            ms = e['modes']
            if not ms or len(set((a, b) for a, b, _ in ms)) == 1:
                return None
            o = e['pos'] or gt.get(e['tick'])
            if o is None:
                return None
            trav = [math.hypot(a - o[0], b - o[1]) for a, b, _ in ms]
            bysc = sorted(range(len(ms)), key=lambda i: -ms[i][2])
            q = gt.get(e['tick'] + 60)
            fd = [math.hypot(a - q[0], b - q[1]) for a, b, _ in ms] if q else None
            return (int(trav[bysc[0]] < STAT), int(set(bysc[:2]) != {0, 1}),
                    sum(ms[i][2] for i in range(len(ms)) if trav[i] < STAT),
                    min(fd[i] for i in bysc[:2]) if fd else None,
                    min(fd[:2]) if fd else None, min(fd) if fd else None)

        src = collections.defaultdict(list); dst = collections.defaultdict(list)
        for b in blocks:
            tgt = src if (b['locale'] and 'approach' in b['locale']) else dst if b['locale'] == taken else None
            if tgt is None:
                continue
            for e in b['ents']:
                if e['cid'] == actor and e['err'] is not None and e['err'] <= GATE:
                    s = stats(e)
                    if s: tgt[e['tick'] - cr].append(s)
        row = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken,
                   ready=g('ready'), wrong_destination=g('wrong_destination'), lead_s=g('lead_s'), crossing_tick=cr, has_truth=int(bool(gt)))
        for pre, pool, wins in (('src', src, SRCWIN), ('dst', dst, DSTWIN)):
            for lo, hi in wins:
                ss = [s for t in pool if lo <= t < hi for s in pool[t]]
                w = '%s_%d_%d' % (pre, lo, hi)
                row['n_' + w] = len(ss)
                row['topstat_' + w] = sum(s[0] for s in ss)
                row['pairdiff_' + w] = sum(s[1] for s in ss)
                row['mstat_' + w] = round(statistics.median(s[2] for s in ss), 3) if ss else ''
                for k, name in ((3, 'fde3s_'), (4, 'fde3o_'), (5, 'fde3b_')):
                    v = [s[k] for s in ss if s[k] is not None]
                    row[name + w] = round(statistics.median(v), 2) if v else ''
        pre = {t: v for t, v in conf.items() if t < cr and v[0] > 0 and taken in v[1]}
        for L in LEADS:
            t = cr - int(round(L / 0.05)); k = ('%g' % L)
            # the forecast in force at that tick: the last row with modes at or before it, at most 0.5 s old
            c = next((pre[u] for u in range(t, t - 11, -1) if u in pre), None)
            row['p_taken_' + k] = round(c[1][taken], 3) if c else ''
            row['p_other_' + k] = round(max([v for b2, v in c[1].items() if b2 != taken] or [0.0]), 3) if c else ''
            row['p_none_' + k] = round(max(0.0, 1.0 - sum(c[1].values())), 3) if c else ''
        hit = sorted(t for t, v in pre.items() if v[1][taken] >= THETA)
        row['conf_ticks'] = len(pre)
        row['conf_ticks_theta'] = len(hit)
        row['max_p_taken'] = round(max((v[1][taken] for v in pre.values()), default=0.0), 3) if pre else ''
        row['lead_theta_s'] = round((cr - hit[0]) * 0.05, 2) if hit else ''
        sus = ''
        for t in sorted(pre, reverse=True):
            if pre[t][1][taken] >= THETA: sus = round((cr - t) * 0.05, 2)
            else: break
        row['sustained_theta_s'] = sus
        rows.append(row)
if not rows:
    sys.exit('no runs')
if out:
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print(label, len(rows), 'runs ->', out or '(no file)', '| gate %.1f m, stationary below %.1f m at 3 s, theta %.2f' % (GATE, STAT, THETA))


def med(v, f='%.2f'):
    v = [x for x in v if x != '']
    return (f % statistics.median(v)) if v else '-'


def frac(a, b):
    return '%d of %d' % (a, b)


groups = collections.OrderedDict()
for r in sorted(rows, key=lambda r: (r['site'], r['taken'])):
    groups.setdefault((r['site'], r['taken']), []).append(r)
print('  source edge before the crossing, by site and exit taken (all arms pooled), per window: forecasts with modes / highest certainty on a stationary mode / '
      'pair by certainty differs from the first two / median stationary certainty / median FDE 3 s by certainty, by order, best of six')
for (s, tk), v in list(groups.items()) + [(('all', ''), rows)]:
    cols = []
    for lo, hi in SRCWIN:
        w = 'src_%d_%d' % (lo, hi)
        n = sum(r['n_' + w] for r in v)
        cols.append('[%d,%d) %d / %d / %d / %s / %s, %s, %s' % (lo, hi, n, sum(r['topstat_' + w] for r in v), sum(r['pairdiff_' + w] for r in v),
                                                              med([r['mstat_' + w] for r in v]), med([r['fde3s_' + w] for r in v]),
                                                              med([r['fde3o_' + w] for r in v]), med([r['fde3b_' + w] for r in v])))
    print('  %-3s %-18s %3d runs | %s' % (s, tk, len(v), ' | '.join(cols)))
print('  trigger view by lead before the crossing (median over runs): p[taken] / largest p of another exit / certainty in no exit; then runs with p[taken] >= theta at that lead')
for (s, tk), v in list(groups.items()) + [(('all', ''), rows)]:
    cols = []
    for L in LEADS:
        k = '%g' % L
        pv = [r['p_taken_' + k] for r in v if r['p_taken_' + k] != '']
        cols.append('%ss %s / %s / %s ; %s' % (k, med(pv), med([r['p_other_' + k] for r in v]), med([r['p_none_' + k] for r in v]),
                                             frac(sum(1 for x in pv if x >= THETA), len(pv))))
    print('  %-3s %-18s %3d runs | %s | first lead at theta (median) %s s in %s runs, sustained %s s in %s' % (
        s, tk, len(v), ' | '.join(cols), med([r['lead_theta_s'] for r in v]),
        frac(sum(1 for r in v if r['lead_theta_s'] != ''), len(v)), med([r['sustained_theta_s'] for r in v]),
        frac(sum(1 for r in v if r['sustained_theta_s'] != ''), len(v))))
order = ['oracle', 'khonsu', 'top1', 'cv', 'edgewarp', 'prox5', 'prox10', 'prox20', 'prox40', 'proxall10', 'proxall20', 'replicate',
         'retain', 'obsretain', 'observe', 'cold']
arms = [a for a in order if any(r['arm'] == a for r in rows)] + sorted(set(r['arm'] for r in rows) - set(order))
print('  edge of the exit taken after the crossing, by arm, per window: same columns')
for a in arms:
    v = [r for r in rows if r['arm'] == a]
    cols = []
    for lo, hi in DSTWIN:
        w = 'dst_%d_%d' % (lo, hi)
        cols.append('[%d,%d) %d / %d / %d / %s / %s, %s, %s' % (lo, hi, sum(r['n_' + w] for r in v), sum(r['topstat_' + w] for r in v), sum(r['pairdiff_' + w] for r in v),
                                                              med([r['mstat_' + w] for r in v]), med([r['fde3s_' + w] for r in v]),
                                                              med([r['fde3o_' + w] for r in v]), med([r['fde3b_' + w] for r in v])))
    print('  %-10s %3d runs | %s' % (a, len(v), ' | '.join(cols)))
