#!/usr/bin/env python3
"""Per run: what the handoff rule spends on copies of the actor's record, against readiness.

Each arm of a junction block is a rule that decides when the source sends the actor's record and to
which exits. A copy that is sent before the actor crosses costs the receiving edge a track that it
coasts and forecasts without having observed it, and a copy at an exit the actor does not take stays
there until the tracker drops it. This lander measures that per run, so arms can be compared on cost
and outcome together.

Sources (run log of a variant with the track rows, branching_jrsu_*_ref):
  "Registered locale <name> (edge_host=<id>)"   locale name of every edge
  [OBSTACLE_HANDOFF] carla_id= <src>-><dst> tick= bytes=   every transfer of a record
  [TRKROW] tick= npc= locale:pool:track_id:passes ...      tracks that carry the actor's id, per edge
  [READYROW], [RUNROW]                                    outcome, exits prepared, transfers, bytes

Per run:
  exits_sent            exits that received the record before the crossing tick
  sent_taken_pre        1 if the exit the actor takes is among them
  held_taken_pre_s      seconds from the first transfer to the taken exit until the crossing (0 if the
                        first transfer is at the crossing): the time that exit holds the copy ahead
  copy_other_s          seconds a copy is in the active pool of an exit the actor does not take, from
                        the track rows (a row lists a track only while it carries the actor's id; at an
                        exit the actor never enters no detection replaces that id)
  lost_other_s          seconds such a copy is in the lost pool afterwards
  copy_s                held_taken_pre_s + copy_other_s
  transfers_actor, bytes_actor   transfers of the actor's record and their bytes

Usage: junction_copy_cost.py --label L --out OUT.csv RUNDIR...
"""
import collections, csv, glob, os, re, statistics, sys

args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out')
TICK_S = 0.05
ANSI = re.compile(r'\x1b\[[0-9;]*m')
rows = []
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; run = None; name = {}; xfer = []; trk = []; failed = 0
        for line in open(p, errors='replace'):
            if 'Registered locale' in line:
                mm = re.search(r'Registered locale (\S+) \(edge_host=(\w+)\)', line)
                if mm: name[mm.group(2)] = mm.group(1)
            elif '[OBSTACLE_HANDOFF]' in line:
                mm = re.search(r'carla_id=(\d+) (\w+)->(\w+) tick=(\d+) bytes=(\d+)', line)
                if mm: xfer.append((int(mm.group(1)), mm.group(2), mm.group(3), int(mm.group(4)), int(mm.group(5))))
            elif '[TRKROW]' in line:
                if 'failed' in line:
                    failed += 1; continue
                mm = re.search(r'\[TRKROW\] tick=(\d+) npc=(\d+) (.*)', ANSI.sub('', line))
                if mm:
                    trk.append((int(mm.group(1)), int(mm.group(2)), [e.split(':') for e in mm.group(3).split() if e.count(':') == 3]))
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
            elif '[RUNROW]' in line:
                run = ANSI.sub('', line)
        if rr is None or run is None:
            continue
        g = lambda k, s=rr: (re.search(r'\b%s=(\S+)' % k, s) or [None, None])[1]
        actor, taken, cr = int(g('npc')), g('taken'), int(g('crossing_tick'))
        mine = [(name.get(dst, dst), t, b) for c, src, dst, t, b in xfer if c == actor]
        pre = collections.OrderedDict()
        for loc, t, b in mine:
            if t < cr and loc not in pre:
                pre[loc] = t
        t_other = l_other = t_taken_pre = 0
        for t, n, ent in trk:
            if n != actor:
                continue
            for loc, pool, tid, ps in ent:
                if 'approach' in loc:
                    continue
                if loc != taken:
                    if pool == 'T': t_other += 1
                    else: l_other += 1
                elif pool == 'T' and t <= cr:
                    t_taken_pre += 1
        held = (cr - pre[taken]) * TICK_S if taken in pre else 0.0
        row = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken, k=g('k'),
                   ready=g('ready'), wrong_destination=g('wrong_destination'), lead_s=g('lead_s'), n_prepared=g('n_prepared'),
                   prepare_tick=g('prepare_tick'), crossing_tick=cr, exits_sent=len(pre), sent_taken_pre=int(taken in pre),
                   held_taken_pre_s=round(held, 2), rows_taken_pre_s=round(t_taken_pre * TICK_S, 2),
                   copy_other_s=round(t_other * TICK_S, 2), lost_other_s=round(l_other * TICK_S, 2),
                   copy_s=round(held + t_other * TICK_S, 2), transfers_actor=len(mine), bytes_actor=sum(b for _, _, b in mine),
                   transfers=g('transfers', run), bytes=g('bytes', run), contact_ticks=g('contact_ticks', run), trk_failed=failed)
        rows.append(row)
if not rows:
    sys.exit('no runs')
if out:
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print(label, len(rows), 'runs', '->', out or '(no file)', '| runs with "[TRKROW] failed":', sum(1 for r in rows if r['trk_failed']))


def med(v):
    return ('%.2f' % statistics.median(v)) if v else '-'


def mean(v):
    return ('%.2f' % (sum(v) / len(v))) if v else '-'


yes = lambda v: str(v).strip().lower() == 'yes'
order = ['oracle', 'khonsu', 'top1', 'cv', 'edgewarp', 'prox5', 'prox10', 'prox20', 'prox40', 'proxall10', 'proxall20', 'replicate',
         'retain', 'obsretain', 'observe', 'cold']
arms = [a for a in order if any(r['arm'] == a for r in rows)] + sorted(set(r['arm'] for r in rows) - set(order))
print('  %-10s %4s | ready | wrong exit | contact | exits sent before the crossing: mean | copy held ahead at the taken exit s: median mean | '
      'copy at other exits s: median mean | copy_s: median mean | record bytes: mean' % ('arm', 'runs'))
for a in arms:
    v = [r for r in rows if r['arm'] == a]
    print('  %-10s %4d | %5d | %10d | %7d | %36s | %48s | %33s | %19s | %s' % (
        a, len(v), sum(yes(r['ready']) for r in v), sum(yes(r['wrong_destination']) for r in v),
        sum(1 for r in v if int(r['contact_ticks'] or 0) > 0), mean([r['exits_sent'] for r in v]),
        med([r['held_taken_pre_s'] for r in v]) + ' ' + mean([r['held_taken_pre_s'] for r in v]),
        med([r['copy_other_s'] for r in v]) + ' ' + mean([r['copy_other_s'] for r in v]),
        med([r['copy_s'] for r in v]) + ' ' + mean([r['copy_s'] for r in v]), mean([r['bytes_actor'] for r in v])))
