#!/usr/bin/env python3
"""Per run: the forecasts the destination edge computes for the actor around the crossing, by ground truth.

The readiness rows of the runner ([READYROW] first_dst_track_tick, first_use_tick) find the actor's track
by the id the export and the import set on it. Under real perception a detection of the destination
replaces that id (wrapper, _associate_carla_ids), so those rows lose the track where the destination
observes the actor itself. This lander uses the evaluation rows of the edge manager instead, which match
every forecast to the nearest simulator vehicle:

  [TRAJECTORY EVALUATION] Tick T ...                       one block per edge and evaluation tick
  [EVAL] tick=T ... Track N -> <type> (CARLA ID M)          forecast of track N, nearest vehicle M
    Predicted:  x=, y=      Actual:  x=, y=      Position Error: E m
  [MODESROW] locale=L tick=T tid=N cid=M h=3.0|5.0 m0=(x,y,score) ... m5=(...)   six modes, if the forecast has modes
    +3.00s: (x, y)   +5.00s: (x, y)                         the forecast's own trajectory at 3 s and 5 s

The nearest-vehicle match has no distance limit, so a forecast counts as the actor's only when its
track is within GATE_M (default 6 m, the limit of the track table) of the actor. A block's locale comes
from its [MODESROW] rows; blocks without one are not attributed.

The evaluation row also gives the heading error of the forecast's track against the actor. A track
with more than 90 degrees is counted as flipped.

FDE at 3 s of a forecast: smallest distance between the endpoints of its two highest-scoring modes
and the actor's true position 60 ticks later (track table, gt_x, gt_y). A forecast whose six modes
are one endpoint with equal scores is the predictor's fallback (flagged uniform).

Per run (taken exit only), ticks relative to the crossing:
  first_fc            first evaluation tick with a forecast of the actor, any kind
  first_mm            first with distinct modes
  per window [-20,0) [0,20) [20,40) [40,60) [60,100):
     ticks with a forecast, median of the best FDE at 3 s per tick, ticks with two or more tracks of the
     actor, ticks where the imported track id is forecast farther than GATE_M from the actor, forecasts
     of the actor and how many of them come from a flipped track, median best FDE at 3 s over the
     tracks that are not flipped
  fde3_first_after    best FDE at 3 s at the first evaluation tick at or after the crossing with a forecast
  source edge, windows [-60,-40) [-40,-20) [-20,0): ticks with a forecast of the actor, median best FDE at
     3 s, flipped forecasts of all (the reference: the edge that has followed the actor through its locale)

Usage: junction_dst_forecast.py --label L --out OUT.csv [--frames-root DIR] [--gate 6.0] RUNDIR...
"""
import collections, csv, glob, math, os, re, statistics, sys

args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out'); froot = opt('--frames-root'); GATE = float(opt('--gate', '6.0'))
ANSI = re.compile(r'\x1b\[[0-9;]*m')
WIN = ((-20, 0), (0, 20), (20, 40), (40, 60), (60, 100))
SRCWIN = ((-60, -40), (-40, -20), (-20, 0))
EV = re.compile(r'\[EVAL\] tick=(\d+) .*Track (-?\d+) -> \S+ \(CARLA ID (\d+)\)')
MR = re.compile(r'\[MODESROW\] locale=(\S+) tick=(\d+) tid=(-?\d+) cid=(\d+) h=([\d.]+) (.*)')
MODE = re.compile(r'm\d=\(([-\d.na]+),([-\d.na]+),([-\d.]+)\)')
XY = re.compile(r'x=\s*(-?[\d.]+), y=\s*(-?[\d.]+)')
FUT = re.compile(r'\+(3\.00|5\.00)s: \((-?[\d.]+), (-?[\d.]+)\)')
rows = []
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; stamp = None; imp = None; blocks = []; cur = None; blk = None
        for line in open(p, errors='replace'):
            if 'TRAJECTORY EVALUATION]' in line:
                blk = dict(locale=None, ents=[]); blocks.append(blk); cur = None
            elif '[EVAL] tick=' in line:
                mm = EV.search(line)
                if mm and blk is not None:
                    cur = dict(tick=int(mm.group(1)), tid=int(mm.group(2)), cid=int(mm.group(3)), err=None, herr=None, modes={}, fut={})
                    blk['ents'].append(cur)
            elif cur is not None and 'Position Error:' in line:
                mm = re.search(r'Position Error:\s*([\d.]+)m', line)
                if mm: cur['err'] = float(mm.group(1))
            elif cur is not None and 'Heading Error:' in line:
                mm = re.search(r'Heading Error:\s*([-+]?[\d.]+)', line)
                if mm: cur['herr'] = abs(float(mm.group(1)))
            elif '[MODESROW]' in line:
                mm = MR.search(ANSI.sub('', line))
                if mm and cur is not None and int(mm.group(2)) == cur['tick'] and int(mm.group(3)) == cur['tid']:
                    blk['locale'] = mm.group(1)
                    ms = []
                    for a, b, c in MODE.findall(mm.group(6)):
                        if 'nan' in a or 'nan' in b: continue
                        ms.append((float(a), float(b), float(c)))
                    cur['modes'][float(mm.group(5))] = ms
            elif cur is not None and ('+3.00s:' in line or '+5.00s:' in line):
                mm = FUT.search(line)
                if mm: cur['fut'][float(mm.group(1))] = (float(mm.group(2)), float(mm.group(3)))
            elif '[RECORDROW]' in line:
                mm = re.search(r'\[RECORDROW\] tick=(-?\d+) cid=(\d+) sent=(\d) tid=(-?\d+)', line)
                if mm: imp = (int(mm.group(2)), int(mm.group(4))) if imp is None or True else imp
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
            elif 'MigrationMetricsLogger: wrote' in line:
                mm = re.search(r'-> \S*?(migration_[\d_]+)', line)
                if mm: stamp = mm.group(1)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        actor, taken, cr = int(g('npc')), g('taken'), int(g('crossing_tick'))
        imp_tid = imp[1] if imp and imp[0] == actor else None
        fr = glob.glob(os.path.join(froot or os.path.dirname(d), stamp or '_none_', 'migration_frames_*.csv'))
        gt = {}
        if fr:
            for r in csv.DictReader(open(fr[0])):
                if r['carla_id'] == str(actor) and r.get('gt_x') not in (None, ''):
                    x, y = float(r['gt_x']), float(r['gt_y'])
                    if x != 0.0 or y != 0.0: gt[int(r['tick'])] = (x, y)

        def fde(e, h):
            q = gt.get(e['tick'] + int(round(h / 0.05)))
            if q is None: return None
            ms = e['modes'].get(h)
            if ms:
                top = sorted(ms, key=lambda t: -t[2])[:2]
                return min(math.hypot(a - q[0], b - q[1]) for a, b, _ in top)
            f = e['fut'].get(h)
            return math.hypot(f[0] - q[0], f[1] - q[1]) if f else None

        def uniform(e):
            ms = e['modes'].get(3.0) or e['modes'].get(5.0)
            return (not ms) or len(set((a, b) for a, b, _ in ms)) == 1

        per = collections.defaultdict(list); far = collections.Counter(); nblk = 0; src = collections.defaultdict(list)
        for b in blocks:
            if b['locale'] and 'approach' in b['locale']:
                for e in b['ents']:
                    if e['cid'] == actor and e['err'] is not None and e['err'] <= GATE:
                        src[e['tick']].append(e)
            if b['locale'] != taken:
                continue
            nblk += 1
            for e in b['ents']:
                if e['cid'] != actor or e['err'] is None:
                    continue
                if e['err'] <= GATE:
                    per[e['tick']].append(e)
                elif imp_tid is not None and e['tid'] == imp_tid:
                    far[e['tick']] += 1
        ticks = sorted(per)
        row = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken,
                   ready=g('ready'), wrong_destination=g('wrong_destination'), lead_s=g('lead_s'), crossing_tick=cr, imported_tid=imp_tid if imp_tid is not None else '',
                   blocks_taken=nblk, has_truth=int(bool(gt)),
                   first_fc=(ticks[0] - cr) if ticks else '', first_mm='', fde3_first_after='', fde5_first_after='')
        mmt = [t for t in ticks if any(not uniform(e) for e in per[t])]
        if mmt: row['first_mm'] = mmt[0] - cr
        aft = [t for t in ticks if t >= cr]
        if aft:
            for h, key in ((3.0, 'fde3_first_after'), (5.0, 'fde5_first_after')):
                v = [x for x in (fde(e, h) for e in per[aft[0]]) if x is not None]
                if v: row[key] = round(min(v), 2)
        for lo, hi in WIN:
            tt = [t for t in ticks if lo <= t - cr < hi]
            best = [min(v) for v in ([x for x in (fde(e, 3.0) for e in per[t]) if x is not None] for t in tt) if v]
            w = '%d_%d' % (lo, hi)
            row['n_' + w] = len(tt)
            row['fde3_' + w] = round(statistics.median(best), 2) if best else ''
            row['mm_' + w] = sum(1 for t in tt if any(not uniform(e) for e in per[t]))
            row['dup_' + w] = sum(1 for t in tt if len(set(e['tid'] for e in per[t])) >= 2)
            ee = [e for t in tt for e in per[t] if e['herr'] is not None]
            row['ent_' + w] = len(ee)
            row['flip_' + w] = sum(1 for e in ee if e['herr'] > 90.0)
            nf = [min(v) for v in ([x for x in (fde(e, 3.0) for e in per[t] if e['herr'] is not None and e['herr'] <= 90.0) if x is not None] for t in tt) if v]
            row['fde3nf_' + w] = round(statistics.median(nf), 2) if nf else ''
            row['impfar_' + w] = sum(1 for t in far if lo <= t - cr < hi)
        for lo, hi in SRCWIN:
            tt = [t for t in sorted(src) if lo <= t - cr < hi]
            best = [min(v) for v in ([x for x in (fde(e, 3.0) for e in src[t]) if x is not None] for t in tt) if v]
            w = '%d_%d' % (lo, hi)
            row['src_n_' + w] = len(tt)
            row['src_fde3_' + w] = round(statistics.median(best), 2) if best else ''
            ee = [e for t in tt for e in src[t] if e['herr'] is not None]
            row['src_flip_' + w] = sum(1 for e in ee if e['herr'] > 90.0)
            row['src_ent_' + w] = len(ee)
        rows.append(row)
if not rows:
    sys.exit('no runs')
if out:
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print(label, len(rows), 'runs', '->', out or '(no file)', '| gate %.1f m | runs without the track table: %d | runs without a block of the taken exit: %d' % (
    GATE, sum(1 for r in rows if not r['has_truth']), sum(1 for r in rows if not r['blocks_taken'])))


def med(v, f='%.1f'):
    v = [x for x in v if x != '']
    return (f % statistics.median(v)) if v else '-'


order = ['oracle', 'khonsu', 'top1', 'cv', 'edgewarp', 'prox5', 'prox10', 'prox20', 'prox40', 'proxall10', 'proxall20', 'replicate',
         'retain', 'obsretain', 'observe', 'cold']
arms = [a for a in order if any(r['arm'] == a for r in rows)] + sorted(set(r['arm'] for r in rows) - set(order))
print('  ticks relative to the crossing; per window: runs with a forecast / median ticks with a forecast (of 10, 10, 10, 10, 20 evaluation ticks) / median FDE at 3 s (m) / runs with two tracks of the actor / runs with the imported id far from the actor / flipped forecasts of all / median FDE at 3 s without flipped tracks')
print('  %-10s %4s | first forecast, first with modes (median) | FDE 3 s at the first forecast after the crossing (median) | %s' % (
    'arm', 'runs', ' | '.join('[%d,%d)' % w for w in WIN)))
for a in arms:
    v = [r for r in rows if r['arm'] == a]
    cols = []
    for lo, hi in WIN:
        w = '%d_%d' % (lo, hi)
        cols.append('%d / %s / %s / %d / %d / %d of %d / %s' % (sum(1 for r in v if r['n_' + w] > 0), med([r['n_' + w] for r in v], '%.0f'), med([r['fde3_' + w] for r in v], '%.2f'),
                                                 sum(1 for r in v if r['dup_' + w] > 0), sum(1 for r in v if r['impfar_' + w] > 0),
                                                 sum(r['flip_' + w] for r in v), sum(r['ent_' + w] for r in v), med([r['fde3nf_' + w] for r in v], '%.2f')))
    print('  %-10s %4d | %6s %6s (n=%d, %d) | %6s (n=%d) | %s' % (
        a, len(v), med([r['first_fc'] for r in v], '%.0f'), med([r['first_mm'] for r in v], '%.0f'),
        sum(1 for r in v if r['first_fc'] != ''), sum(1 for r in v if r['first_mm'] != ''),
        med([r['fde3_first_after'] for r in v], '%.2f'), sum(1 for r in v if r['fde3_first_after'] != ''), ' | '.join(cols)))
print('  source edge before the crossing, per window %s: runs with a forecast / median FDE at 3 s (m) / flipped forecasts of all' % ' '.join('[%d,%d)' % w for w in SRCWIN))
for a in arms:
    v = [r for r in rows if r['arm'] == a]
    print('  %-10s %4d | %s' % (a, len(v), ' | '.join('%d / %s / %d of %d' % (
        sum(1 for r in v if r['src_n_%d_%d' % w] > 0), med([r['src_fde3_%d_%d' % w] for r in v], '%.2f'),
        sum(r['src_flip_%d_%d' % w] for r in v), sum(r['src_ent_%d_%d' % w] for r in v)) for w in SRCWIN)))
