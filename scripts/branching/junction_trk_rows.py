#!/usr/bin/env python3
"""Per run: the destination's copy of the actor's track from the [TRKROW] rows of the runner.

[TRKROW] tick=T npc=N locale:pool:track_id:passes ... (variants with the row, branching_jrsu_*_ref) lists
every track that carries the actor's id, per edge and tracker pool (T active, L lost), with the tracker
passes since the track's last own observation. For the exit the actor takes this gives directly:
the tick the copy appears, how long it coasts, and whether a detection of the destination updates it
(passes return to 0) or the tracker removes it. A row is written before the transfer of its tick, so
the copy of the last transfer is read from the next tick on.

Per run: crossing tick, first tick with a copy at the destination, track id, outcome (confirmed: passes
return to 0 after having risen; removed: the id leaves the destination's rows from the lost pool;
stamp_gone: the id leaves the rows from the active pool; run_end: the log ends first; never_coasted:
passes stay at 0 from the first row, the copy is observed in every pass), tick and seconds from the last
transfer to that event, largest passes value, ticks in the lost pool.

A row lists only tracks that carry the actor's id. The export and the import set that id; the tracker
wrapper (_associate_carla_ids) overwrites it with the detection's id when a detection within 2 m
updates the track. stamp_gone therefore means either that a detection of the destination within 2 m
updated the copy, or that the tracker dropped it from the active pool directly, and the rows cannot
tell the two apart. junction_import_pickup.py decides such runs from the track table (the destination's
row of the actor falls back to the nearest active track within 6 m when no track carries the id).
Cross-check for junction_import_pickup.py, which derives the same from the track table and coast rows.

Usage: junction_trk_rows.py --label L --out OUT.csv RUNDIR...
"""
import collections, csv, glob, os, re, sys

args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out')
ANSI = re.compile(r'\x1b\[[0-9;]*m')
rows = []
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; trk = []; xfer = []; failed = 0; last_log = -1
        for line in open(p, errors='replace'):
            if '[NPCROW]' in line:
                mm = re.search(r'\[NPCROW\] tick=(\d+)', line)
                if mm: last_log = max(last_log, int(mm.group(1)))
            elif '[TRKROW]' in line:
                if 'failed' in line:
                    failed += 1; continue
                mm = re.search(r'\[TRKROW\] tick=(\d+) npc=(\d+) (.*)', ANSI.sub('', line))
                if mm:
                    ent = [e.split(':') for e in mm.group(3).split() if e.count(':') == 3]
                    trk.append((int(mm.group(1)), int(mm.group(2)), ent))
            elif '[OBSTACLE_HANDOFF]' in line:
                mm = re.search(r'carla_id=(\d+) \w+->\w+ tick=(\d+)', line)
                if mm: xfer.append((int(mm.group(1)), int(mm.group(2))))
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        taken, cr, actor = g('taken'), int(g('crossing_tick')), int(g('npc'))
        row = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken,
                   crossing_tick=cr, trk_rows=len(trk), trk_failed=failed, last_transfer_tick='', first_copy_tick='', track_id='',
                   outcome='no_rows', event_tick='', event_after_transfer_s='', max_passes='', lost_pool_ticks='')
        lt = max([t for c, t in xfer if c == actor] or [-1])
        seq = []          # (tick, pool, tid, passes) of the destination after the last transfer
        for t, n, ent in trk:
            # the row of a tick is written before that tick's transfer, so the copy of the last transfer
            # is first seen one tick later
            if n != actor or t <= lt:
                continue
            e = [x for x in ent if x[0] == taken]
            seq.append((t, e[0][1], int(e[0][2]), int(e[0][3])) if e else (t, None, None, None))
        held = [s for s in seq if s[1] is not None]
        if lt >= 0: row['last_transfer_tick'] = lt
        if held:
            tid = held[0][2]; row.update(first_copy_tick=held[0][0], track_id=tid)
            rose = False; outcome = None; ev = None; mx = 0; lost = 0; last_t = held[0][0]; last_pool = held[0][1]
            gone = lambda: 'removed' if last_pool == 'L' else 'stamp_gone'
            for t, pool, i, ps in seq:
                if pool is None or i != tid:
                    if outcome is None and t > last_t:
                        outcome = gone(); ev = last_t
                    continue
                if outcome in ('removed', 'stamp_gone'):
                    outcome = None; ev = None      # the id is back (re-activated or stamped again)
                last_t = t; last_pool = pool; mx = max(mx, ps); lost += (pool == 'L')
                if ps > 0: rose = True
                elif rose:
                    outcome = 'confirmed'; ev = t; break
            if outcome is None:
                # rows are written only while some edge holds the id: the id is gone when the log goes on
                # for more than 12 ticks after its last row ([NPCROW] gives the log's last tick)
                ev = last_t
                if max(last_log, trk[-1][0]) - last_t > 12:
                    outcome = gone()
                else:
                    outcome = 'never_coasted' if not rose else 'run_end'
            row.update(outcome=outcome, event_tick=ev, event_after_transfer_s=round((ev - lt) * 0.05, 2) if lt >= 0 else '',
                       max_passes=mx, lost_pool_ticks=lost)
        elif lt >= 0:
            at = [(t, x) for t, n, ent in trk if n == actor and lt - 1 <= t <= lt for x in ent if x[0] == taken]
            if at and max(last_log, trk[-1][0]) - lt > 12:
                row.update(first_copy_tick=at[-1][0], track_id=int(at[-1][1][2]), outcome='stamp_gone', event_tick=lt,
                           event_after_transfer_s=0.0, max_passes=int(at[-1][1][3]), lost_pool_ticks=0)
        rows.append(row)
if not rows:
    sys.exit('no runs')
if out:
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print(label, len(rows), 'runs', '->', out or '(no file)', '| runs with "[TRKROW] failed":', sum(1 for r in rows if r['trk_failed']))
oc = collections.Counter(r['outcome'] for r in rows)
print('  outcomes:', dict(oc))
c = [r for r in rows if r['outcome'] == 'confirmed']
for T in (1.0, 2.0):
    print('  confirmed within %.0f s of the last transfer: %d of %d' % (T, sum(1 for r in c if r['event_after_transfer_s'] <= T), len(rows)))
by = collections.defaultdict(list)
for r in rows: by[r['arm']].append(r)
for a in sorted(by):
    v = by[a]
    print('  %-10s runs %3d | %s' % (a, len(v), dict(collections.Counter(r['outcome'] for r in v))))
