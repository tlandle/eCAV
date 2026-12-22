#!/usr/bin/env python3
"""Per run: which exit each destination rule names, by lead before the crossing. Offline replay of logged rows.

The trigger names an exit from the source edge's forecast of the actor. This lander replays several
rules over rows every run logs before the crossing, so the rules are compared on the same forecasts.

Rules from [MODESROW] h=5.0 of the source edge (evaluation ticks; actor's track within GATE_M by ground
truth; exit polygons from the sites file, same point-in-polygon test as the runner). These rows continue
to the crossing in every arm:
  mtr<T>     configured rule: p[exit] = certainty summed over the modes whose 5 s endpoint lies in the
             exit; names the exit with the largest p if p >= T (T = 0.3 ... 0.7; the campaign uses 0.5)
  top        the exit that contains the endpoint of the highest-certainty mode
  first      the exit that contains the endpoint of the first mode of the predictor's order
             (smallest |v_m - v_kf|, the wrapper's consumed trajectory)
  ns<T>      as mtr<T>, with the stationary modes (5 s endpoint within STAT_M of the track) left out
             and the certainty renormalised over the rest
Rules from the simulator's state (track table gt_x, gt_y; every tick, every arm):
  cvgt       constant velocity over the last 0.5 s, projected 6 s: the first exit the projection enters,
             else the exit nearest its end (the runner's cv rule on exact state; always names an exit)
  cvgt_enter the same, and no exit when the projection enters none
Rules from the runner's own rows ([CONFROW], one row per simulation tick). The runner stops these rows
at the run's handoff, so they reach the crossing only in the arms that hand off at the crossing; the
summary gives them for those arms (observe, obsretain) beside the replayed rules on the same runs:
  conf0.5    the trigger's own p at 0.5
  topmode    the runner's top_mode_branch
  cv         the runner's cv_branch (constant velocity from the source track, KIN_SOURCE)

Per run and rule, over the last WINDOW_S seconds before the crossing:
  at_<L>          taken | wrong | none at lead L (the last row at or before that tick, at most 0.5 s old;
                  empty when there is no row)
  first_taken_s   lead at the first row that names the exit taken
  sustained_s     lead from which every row names the exit taken until the crossing
  wrong_rows      rows that name another exit, wrong_before = one of them precedes first_taken
  rows            rows of the rule in the window; last_row_s = lead of the last one

Usage: junction_policy_table.py --sites SITES.json --label L --out OUT.csv [--frames-root DIR]
           [--gate 6.0] [--stat 5.0] [--window 5.0] RUNDIR...
"""
import collections, csv, glob, json, math, os, re, statistics, sys

args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out'); froot = opt('--frames-root'); sites = json.load(open(opt('--sites')))
GATE = float(opt('--gate', '6.0')); STAT = float(opt('--stat', '5.0')); WINDOW = float(opt('--window', '5.0'))
ANSI = re.compile(r'\x1b\[[0-9;]*m')
LEADS = (3.0, 2.5, 2.0, 1.5, 1.25, 1.0, 0.75, 0.5, 0.25)
THETAS = (0.3, 0.4, 0.5, 0.6, 0.7)
EV = re.compile(r'\[EVAL\] tick=(\d+) .*Track (-?\d+) -> \S+ \(CARLA ID (\d+)\)')
MR = re.compile(r'\[MODESROW\] locale=(\S+) tick=(\d+) tid=(-?\d+) cid=(\d+) h=([\d.]+) (.*)')
MODE = re.compile(r'm\d=\(([-\d.na]+),([-\d.na]+),([-\d.]+)\)')
XY = re.compile(r'x=\s*(-?[\d.]+), y=\s*(-?[\d.]+)')
CONF = re.compile(r'\[CONFROW\] tick=(\d+) npc=(\d+) src=(\S+) taken=(\S+) n_modes=(\d+)(.*)')
PB = re.compile(r'p\[(\S+?)\]=([\d.]+)')


def inside(poly, x, y):
    c = False; n = len(poly); j = n - 1
    for i in range(n):
        xi, yi = poly[i]; xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi):
            c = not c
        j = i
    return c


def seg_d(x, y, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
    return math.hypot(x - (ax + t * dx), y - (ay + t * dy))


def sdist(poly, x, y):
    d = min(seg_d(x, y, poly[i][0], poly[i][1], poly[(i + 1) % len(poly)][0], poly[(i + 1) % len(poly)][1]) for i in range(len(poly)))
    return -d if inside(poly, x, y) else d


def cv_exit(polys, x, y, vx, vy, nearest):
    for k in range(121):
        px, py = x + vx * 0.05 * k, y + vy * 0.05 * k
        for c, P in polys.items():
            if inside(P, px, py):
                return c
    if not nearest:
        return None
    fx, fy = x + vx * 6.0, y + vy * 6.0
    return min(polys, key=lambda c: sdist(polys[c], fx, fy))


def summarize(seq, cr, taken):
    """seq: {tick: named exit or None}. -> dict of the per-rule columns."""
    w0 = cr - int(round(WINDOW / 0.05))
    tt = sorted(t for t in seq if w0 <= t < cr)
    r = {}
    for L in LEADS:
        t = cr - int(round(L / 0.05))
        u = next((u for u in range(t, t - 11, -1) if u in seq), None)
        r['at_%g' % L] = '' if u is None else ('none' if seq[u] is None else 'taken' if seq[u] == taken else 'wrong')
    ft = next((t for t in tt if seq[t] == taken), None)
    r['first_taken_s'] = round((cr - ft) * 0.05, 2) if ft is not None else ''
    sus = ''
    for t in reversed(tt):
        if seq[t] == taken: sus = round((cr - t) * 0.05, 2)
        else: break
    r['sustained_s'] = sus
    wr = [t for t in tt if seq[t] is not None and seq[t] != taken]
    r['wrong_rows'] = len(wr)
    r['wrong_before'] = int(bool(wr) and (ft is None or wr[0] < ft))
    r['rows'] = len(tt)
    r['last_row_s'] = round((cr - tt[-1]) * 0.05, 2) if tt else ''
    return r


rows = []; agree = [0, 0]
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
                    if float(mm.group(5)) == 5.0:
                        cur['modes'] = [(float(a), float(b), float(c)) for a, b, c in MODE.findall(mm.group(6))
                                        if 'nan' not in a and 'nan' not in b]
            elif '[CONFROW]' in line:
                s = ANSI.sub('', line); mm = CONF.search(s)
                if mm:
                    tm = re.search(r'top_mode_branch=(\S+)', s); cv = re.search(r'cv_branch=(\S+)', s)
                    conf[int(mm.group(1))] = (int(mm.group(5)), {k: float(v) for k, v in PB.findall(mm.group(6))},
                                              tm.group(1) if tm else None, cv.group(1) if cv else None)
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
            elif 'MigrationMetricsLogger: wrote' in line:
                mm = re.search(r'-> \S*?(migration_[\d_]+)', line)
                if mm: stamp = mm.group(1)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        actor, taken, cr = int(g('npc')), g('taken'), int(g('crossing_tick'))
        polys = {L['id']: L['polygon'] for L in sites[m.group(1)]['locales'] if L['id'] != 'locale_approach'}
        base = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken, crossing_tick=cr)
        fr = glob.glob(os.path.join(froot or os.path.dirname(d), stamp or '_none_', 'migration_frames_*.csv'))
        gt = {}
        if fr:
            for r in csv.DictReader(open(fr[0])):
                if r['carla_id'] == str(actor) and r.get('gt_x') not in (None, ''):
                    x, y = float(r['gt_x']), float(r['gt_y'])
                    if x != 0.0 or y != 0.0: gt[int(r['tick'])] = (x, y)
        seqs = collections.OrderedDict()
        mtr = {T: {} for T in THETAS}; ns = {T: {} for T in THETAS}; first = {}; top = {}; ptk = {}
        for b in blocks:
            if not (b['locale'] and 'approach' in b['locale']):
                continue
            for e in b['ents']:
                ms = e['modes']
                if e['cid'] != actor or e['err'] is None or e['err'] > GATE or not ms or e['pos'] is None:
                    continue
                if len(set((a, c) for a, c, _ in ms)) == 1:
                    continue
                ex = [next((k for k, P in polys.items() if inside(P, a, c)), None) for a, c, _ in ms]
                pc = collections.defaultdict(float)
                for k, (_, _, w) in zip(ex, ms):
                    if k: pc[k] += w
                a0 = max(pc, key=pc.get) if pc else None
                ptk[e['tick']] = pc.get(taken, 0.0)
                mov = [i for i, (a, c, _) in enumerate(ms) if math.hypot(a - e['pos'][0], c - e['pos'][1]) >= STAT]
                tot = sum(ms[i][2] for i in mov)
                pn = collections.defaultdict(float)
                for i in mov:
                    if ex[i] and tot > 1e-9: pn[ex[i]] += ms[i][2] / tot
                an = max(pn, key=pn.get) if pn else None
                for T in THETAS:
                    mtr[T][e['tick']] = a0 if a0 and pc[a0] >= T else None
                    ns[T][e['tick']] = an if an and pn[an] >= T else None
                first[e['tick']] = ex[0]
                top[e['tick']] = ex[max(range(len(ms)), key=lambda i: ms[i][2])]
        for T in THETAS:
            seqs['mtr%g' % T] = mtr[T]
        seqs['top'] = top
        seqs['first'] = first
        for T in THETAS:
            seqs['ns%g' % T] = ns[T]
        cva, cve = {}, {}
        for t in range(cr - int(round(WINDOW / 0.05)), cr):
            if t in gt and (t - 10) in gt:
                vx, vy = (gt[t][0] - gt[t - 10][0]) / 0.5, (gt[t][1] - gt[t - 10][1]) / 0.5
                if math.hypot(vx, vy) > 0.2:
                    cva[t] = cv_exit(polys, gt[t][0], gt[t][1], vx, vy, True)
                    cve[t] = cv_exit(polys, gt[t][0], gt[t][1], vx, vy, False)
        seqs['cvgt'] = cva
        seqs['cvgt_enter'] = cve
        s5 = {}
        for t, (nm, pb, tm, cv) in conf.items():
            if nm > 0 and pb:
                a = max(pb, key=pb.get); s5[t] = a if pb[a] >= 0.5 else None
        seqs['conf0.5'] = s5
        seqs['topmode'] = {t: (None if tm in (None, 'None') else tm) for t, (nm, pb, tm, cv) in conf.items() if nm > 0}
        seqs['cv'] = {t: (None if cv in (None, 'None') else cv) for t, (nm, pb, tm, cv) in conf.items()}
        for t, v in ptk.items():
            if t in conf and conf[t][0] > 0 and taken in conf[t][1]:
                agree[1] += 1; agree[0] += int(abs(conf[t][1][taken] - v) <= 0.011)
        for rule, s in seqs.items():
            row = dict(base); row['rule'] = rule; row.update(summarize(s, cr, taken)); rows.append(row)
if not rows:
    sys.exit('no runs')
if out:
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
nrun = len(set((r['dir'], r['arm'], r['seed']) for r in rows))
print(label, nrun, 'runs ->', out or '(no file)', '| gate %.1f m, stationary below %.1f m at 5 s, window %.1f s' % (GATE, STAT, WINDOW))
print('  replay against [CONFROW]: p[taken] equal within 0.011 at %d of %d common ticks' % tuple(agree))


def med(v, f='%.2f'):
    v = [x for x in v if x != '']
    return (f % statistics.median(v)) if v else '-'


rules = list(collections.OrderedDict.fromkeys(r['rule'] for r in rows))
CONFRULES = ('conf0.5', 'topmode', 'cv')
TOCROSS = ('observe', 'obsretain')


def table(title, sel, which):
    print('  ' + title)
    for rule in which:
        v = [r for r in rows if r['rule'] == rule and sel(r)]
        if not v:
            continue
        cols = []
        for L in LEADS:
            k = 'at_%g' % L
            c = collections.Counter(r[k] for r in v if r[k] != '')
            cols.append('%gs %d/%d/%d' % (L, c['taken'], c['wrong'], c['none']))
        print('    %-10s %3d | %s | first %d, %s | sustained %d, %s | wrong %d, before %d' % (
            rule, len(v), ' '.join(cols), sum(1 for r in v if r['first_taken_s'] != ''), med([r['first_taken_s'] for r in v]),
            sum(1 for r in v if r['sustained_s'] != ''), med([r['sustained_s'] for r in v]),
            sum(1 for r in v if r['wrong_rows'] > 0), sum(r['wrong_before'] for r in v)))


print('  columns: per lead, runs naming the exit taken / a wrong exit / none; first naming of the exit taken (runs, median lead s); '
      'sustained until the crossing (runs, median lead s); runs with a wrong exit named, of them before the exit taken')
free = [r for r in rules if r not in CONFRULES]
for scope in ['all'] + sorted(set(r['site'] for r in rows)):
    table('%s, every run, rules replayed from the modes and from the simulator state' % scope,
          lambda r, scope=scope: scope == 'all' or r['site'] == scope, free)
for scope in ['all'] + sorted(set(r['site'] for r in rows)):
    table('%s, arms logged to the crossing (%s), all rules' % (scope, ', '.join(TOCROSS)),
          lambda r, scope=scope: r['arm'] in TOCROSS and (scope == 'all' or r['site'] == scope), rules)
