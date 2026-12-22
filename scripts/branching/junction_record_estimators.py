#!/usr/bin/env python3
"""Per transfer of the actor's record: candidate velocity and acceleration estimators over the record's
frames, scored against the actor's true track.

The destination coasts an imported track on the record's last frame, a velocity and, when one is
applied, an acceleration. The export takes the velocity from the last three frames, and the import fits
a quadratic to the along-chord positions for the acceleration. Under real perception both follow
detection noise. This lander recomputes them offline from the frames the source held at the transfer
and compares them with estimators over a longer window.

Sources:
  run log   [RECORDROW] tick= cid= sent= tid= tsu= n= pts=x,y,tick;... (runner variants with the record
            log, branching_jrsu_rec and later), [READYROW], "MigrationMetricsLogger: wrote ... ->
            .../migration_<stamp>"
  frames    migration_<stamp>/migration_frames_<mode>.csv (gt_x, gt_y of the actor at every tick)

Estimators (anchor, velocity, acceleration), all on the frames with a valid, strictly increasing tick:
  d3       last frame; (p[-1] - p[-3]) / dt, the export's rule; none
  d3+a     as d3 with the import's acceleration: quadratic fit of the positions projected on the chord
           from the first to the last frame, a = 2 c2, applied along the velocity when |a| > 1.0 m/s^2,
           the projection stops where a negative a brings the speed to zero (the coast's rule)
  end      last frame; (p[-1] - p[0]) / dt; none
  ls5      last frame; least-squares line per axis over the last 5 frames; none
  ls       last frame; least-squares line per axis over all frames; none
  ls*      as ls, anchor = the line's position at the last frame's tick
  quad     last frame; least-squares quadratic per axis over all frames (4 or more), velocity at the
           last frame's tick; none
  quad+a   as quad with the fitted acceleration vector
  quad*+a  as quad+a, anchor = the fit's position at the last frame's tick

Per record: velocity error against the actor's velocity over the 0.5 s centred on the last frame's tick,
and the distance between the projection and the actor 0.5, 1 and 2 s after that tick.

Usage: junction_record_estimators.py --label L --out OUT.csv [--frames-root DIR] RUNDIR...
--frames-root: directory that holds the migration_<stamp> directories (default: parent of each RUNDIR)."""
import bisect, collections, csv, glob, math, os, re, sys

import numpy as np

TICK_S = 0.05
HORIZ = (0.5, 1.0, 2.0)
NAMES = ('d3', 'd3+a', 'end', 'ls5', 'ls', 'ls*', 'quad', 'quad+a', 'quad*+a')
ANSI = re.compile(r'\x1b\[[0-9;]*m')
REC = re.compile(r'\[RECORDROW\] tick=(-?\d+) cid=(\d+) sent=(\d) tid=(-?\d+) tsu=(-?\d+) n=(\d+) pts=(\S*)')
args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out'); froot = opt('--frames-root')


def estimators(t, x, y):
    """t in seconds from the first frame, x, y: arrays of the record's frames. -> {name: (anchor, v, proj)}
    where proj(h) is the projected position h seconds after the last frame."""
    res = {}
    p_last = np.array([x[-1], y[-1]]); te = t[-1]

    def cv(anchor, v):
        return lambda h: anchor + v * h

    if len(t) >= 3:
        v3 = np.array([x[-1] - x[-3], y[-1] - y[-3]]) / (t[-1] - t[-3])
        res['d3'] = (p_last, v3, cv(p_last, v3))
        dx, dy = x[-1] - x[0], y[-1] - y[0]; nrm = math.hypot(dx, dy)
        a = 0.0
        if nrm > 1e-6:
            s = (x - x[0]) * dx / nrm + (y - y[0]) * dy / nrm
            a = 2.0 * np.polyfit(t, s, 2)[0]
        sp = float(np.hypot(*v3))
        if abs(a) > 1.0 and sp > 1e-6:
            u = v3 / sp

            def proj_a(h, a=a, u=u, sp=sp):
                hh = min(h, sp / -a) if a < 0 else h
                return p_last + u * (sp * hh + 0.5 * a * hh * hh)
            res['d3+a'] = (p_last, v3, proj_a)
        else:
            res['d3+a'] = res['d3']
    if len(t) >= 2:
        ve = np.array([x[-1] - x[0], y[-1] - y[0]]) / (t[-1] - t[0])
        res['end'] = (p_last, ve, cv(p_last, ve))
        for name, k in (('ls5', 5), ('ls', len(t))):
            tt, xx, yy = t[-k:], x[-k:], y[-k:]
            if len(tt) < 2: continue
            cx, cy = np.polyfit(tt, xx, 1), np.polyfit(tt, yy, 1)
            v = np.array([cx[0], cy[0]])
            res[name] = (p_last, v, cv(p_last, v))
            if name == 'ls':
                fit = np.array([np.polyval(cx, te), np.polyval(cy, te)])
                res['ls*'] = (fit, v, cv(fit, v))
    if len(t) >= 4:
        cx, cy = np.polyfit(t, x, 2), np.polyfit(t, y, 2)
        v = np.array([2 * cx[0] * te + cx[1], 2 * cy[0] * te + cy[1]]); acc = np.array([2 * cx[0], 2 * cy[0]])
        fit = np.array([np.polyval(cx, te), np.polyval(cy, te)])
        res['quad'] = (p_last, v, cv(p_last, v))
        res['quad+a'] = (p_last, v, lambda h, v=v, acc=acc: p_last + v * h + 0.5 * acc * h * h)
        res['quad*+a'] = (fit, v, lambda h, v=v, acc=acc, fit=fit: fit + v * h + 0.5 * acc * h * h)
    return res


rows = []
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; stamp = None; recs = []; failed = 0
        for line in open(p, errors='replace'):
            if '[RECORDROW]' in line:
                mm = REC.search(line)
                if mm: recs.append(mm.groups())
                elif 'failed' in line: failed += 1
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
            elif 'MigrationMetricsLogger: wrote' in line:
                mm = re.search(r'-> \S*?(migration_[\d_]+)', line)
                if mm: stamp = mm.group(1)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        actor, cr, taken = int(g('npc')), int(g('crossing_tick')), g('taken')
        fr = glob.glob(os.path.join(froot or os.path.dirname(d), stamp or '_none_', 'migration_frames_*.csv'))
        gt = {}
        if fr:
            for r in csv.DictReader(open(fr[0])):
                if r['carla_id'] == str(actor) and r.get('gt_x') not in (None, ''):
                    gt[int(r['tick'])] = (float(r['gt_x']), float(r['gt_y']))
        mine = [r for r in recs if int(r[1]) == actor]
        for idx, (tk, cid, sent, tid, tsu, n, pts) in enumerate(mine):
            fpts = []
            for q in pts.split(';') if pts else []:
                a, b, c = q.split(',')
                if int(c) >= 0 and (not fpts or int(c) > fpts[-1][2]):
                    fpts.append((float(a), float(b), int(c)))
            row = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken,
                       crossing_tick=cr, transfer_tick=int(tk), last_of_run=int(idx == len(mine) - 1), sent=int(sent), tid=int(tid),
                       tsu=int(tsu), n=int(n), n_valid=len(fpts), span_ticks=(fpts[-1][2] - fpts[0][2]) if fpts else '',
                       last_frame_tick=fpts[-1][2] if fpts else '', anchor_err_m='', true_vx='', true_vy='', failed_rows=failed)
            for nm in NAMES:
                row[nm + '_verr'] = ''
                for h in HORIZ: row['%s_p%g' % (nm, h)] = ''
            if len(fpts) >= 2:
                te_tick = fpts[-1][2]
                t = np.array([(c - fpts[0][2]) * TICK_S for _, _, c in fpts]); x = np.array([a for a, _, _ in fpts]); y = np.array([b for _, b, _ in fpts])
                g0, ga, gb = gt.get(te_tick), gt.get(te_tick - 5), gt.get(te_tick + 5)
                if g0: row['anchor_err_m'] = round(math.hypot(x[-1] - g0[0], y[-1] - g0[1]), 2)
                tv = None
                if ga and gb:
                    tv = ((gb[0] - ga[0]) / 0.5, (gb[1] - ga[1]) / 0.5)
                    row.update(true_vx=round(tv[0], 2), true_vy=round(tv[1], 2))
                for nm, (anchor, v, proj) in estimators(t, x, y).items():
                    if tv: row[nm + '_verr'] = round(math.hypot(v[0] - tv[0], v[1] - tv[1]), 2)
                    for h in HORIZ:
                        gh = gt.get(te_tick + int(round(h / TICK_S)))
                        if gh:
                            q = proj(h); row['%s_p%g' % (nm, h)] = round(math.hypot(q[0] - gh[0], q[1] - gh[1]), 2)
            rows.append(row)
if not rows:
    sys.exit('no [RECORDROW] rows of the actor')
if out:
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
runs = len(set((r['dir'], r['site'], r['arm'], r['seed']) for r in rows))
print(label, len(rows), 'records of the actor in', runs, 'runs', '->', out or '(no file)',
      '| rows without a source track', sum(1 for r in rows if r['tid'] < 0), '| "[RECORDROW] failed"', sum(r['failed_rows'] for r in rows if r['last_of_run']))


def q(v, f):
    v = sorted(v)
    return '%6.2f' % v[min(len(v) - 1, int(f * len(v)))] if v else '     -'


def table(name, s):
    print('\n%s: %d records, frames per record %s, span in ticks %s' % (
        name, len(s), dict(sorted(collections.Counter(r['n_valid'] for r in s).items())),
        q([r['span_ticks'] for r in s if r['span_ticks'] != ''], 0.5).strip()))
    print('  anchor (last frame) against the actor: p50 %s p90 %s m' % (q([r['anchor_err_m'] for r in s if r['anchor_err_m'] != ''], 0.5),
                                                                        q([r['anchor_err_m'] for r in s if r['anchor_err_m'] != ''], 0.9)))
    print('  %-8s %4s | velocity error m/s p50 p90 | projection error m at 0.5 s p50 p90 | at 1 s p50 p90 | at 2 s p50 p90 | within 3 m at 1 s | within 3 m at 2 s' % ('', 'n'))
    for nm in NAMES:
        ve = [r[nm + '_verr'] for r in s if r[nm + '_verr'] != '']
        if not ve: continue
        cols = []
        for h in HORIZ:
            e = [r['%s_p%g' % (nm, h)] for r in s if r['%s_p%g' % (nm, h)] != '']
            cols.append((e, q(e, 0.5), q(e, 0.9)))
        w = lambda e: ('%3d of %3d' % (sum(1 for v in e if v <= 3.0), len(e))) if e else '-'
        print('  %-8s %4d | %s %s | %s %s | %s %s | %s %s | %s | %s' % (
            nm, len(ve), q(ve, 0.5), q(ve, 0.9), cols[0][1], cols[0][2], cols[1][1], cols[1][2], cols[2][1], cols[2][2],
            w(cols[1][0]), w(cols[2][0])))


ok = [r for r in rows if r['n_valid'] >= 3]
table('last record of each run', [r for r in ok if r['last_of_run']])
table('all records', ok)
for site in sorted(set(r['site'] for r in ok)):
    table('last record of each run, ' + site, [r for r in ok if r['last_of_run'] and r['site'] == site])
