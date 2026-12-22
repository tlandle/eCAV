#!/usr/bin/env python3
"""Per run: the destination edge's and the source edge's track of the actor against the true position
at fixed offsets after the crossing.

Sources, both written by every junction run:
  run log   [READYROW] (exit taken, crossing tick, readiness), "Registered locale X (edge_host=E)",
            "MigrationMetricsLogger: wrote N frames ... -> evaluation_outputs/migration_<stamp>"
  frames    migration_<stamp>/migration_frames_<mode>.csv: one row per tick, edge and road user with
            track_present, track_x, track_y (the tracklet's state, which is the coast projection while
            the track is not updated) and gt_x, gt_y. The track is looked up by the actor's id first
            and, without one, by position within 6 m of the true position (runner, _npc_track_on_edge).

Usage: junction_dst_track_error.py --label L --out OUT.csv [--frames-root DIR] RUNDIR...
--frames-root: directory that holds the migration_<stamp> directories (default: parent of each RUNDIR).
OUT.csv is appended to when it exists."""
import csv, glob, os, re, sys, collections, statistics as st

OFFS = (0, 5, 10, 20, 30, 40, 60, 80, 100, 120, 160)
ANSI = re.compile(r'\x1b\[[0-9;]*m')
args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out'); froot = opt('--frames-root')
rows = []
missing = 0
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; edge = {}; stamp = None
        for line in open(p, errors='replace'):
            if '[READYROW]' in line:
                rr = ANSI.sub('', line)
            elif 'Registered locale' in line:
                mm = re.search(r'Registered locale (\S+) \(edge_host=(\w+)\)', line)
                if mm: edge[mm.group(1)] = mm.group(2)
            elif 'MigrationMetricsLogger: wrote' in line:
                mm = re.search(r'-> \S*?(migration_[\d_]+)', line)
                if mm: stamp = mm.group(1)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        taken, cr, npc = g('taken'), int(g('crossing_tick')), g('npc')
        cls = 'ready' if g('ready') == 'YES' else ('wrong_exit' if g('wrong_destination') == 'YES' else 'at_crossing')
        if m.group(2) == 'cold':
            cls = 'no_record'
        row = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)),
                   taken=taken, cls=cls, crossing_tick=cr, frames='')
        fr = glob.glob(os.path.join(froot or os.path.dirname(d), stamp or '_none_', 'migration_frames_*.csv'))
        dst_e, src_e = edge.get(taken), edge.get('locale_approach')
        per = {}
        if fr and cr >= 0 and dst_e and src_e:
            row['frames'] = stamp
            for r in csv.DictReader(open(fr[0])):
                if r['carla_id'] != npc or r['edge_id'] not in (dst_e, src_e):
                    continue
                k = int(r['tick']) - cr
                if k not in OFFS:
                    continue
                who = 'dst' if r['edge_id'] == dst_e else 'src'
                if r['track_present'] == '1' and r['track_x'] != '':
                    e = ((float(r['track_x']) - float(r['gt_x'])) ** 2 + (float(r['track_y']) - float(r['gt_y'])) ** 2) ** 0.5
                    per[(who, k)] = (1, round(e, 2))
                else:
                    per[(who, k)] = (0, '')
        else:
            missing += 1
        for who in ('dst', 'src'):
            for k in OFFS:
                pr, e = per.get((who, k), ('', ''))
                row['%s_present_%d' % (who, k)] = pr
                row['%s_err_%d' % (who, k)] = e
        rows.append(row)

print(label, len(rows), 'runs,', missing, 'without a frames table')


def cell(rs, who, k):
    have = [r for r in rs if r['%s_present_%d' % (who, k)] != '']
    if not have:
        return '   -   '
    pres = [r for r in have if r['%s_present_%d' % (who, k)] == 1]
    if not pres:
        return '0/%d    ' % len(have)
    return '%d/%d %.1f' % (len(pres), len(have), st.median([r['%s_err_%d' % (who, k)] for r in pres]))


KS = (5, 10, 20, 40, 60, 80, 120)
for who, name in (('dst', 'destination'), ('src', 'source')):
    print('\n%s edge: runs with a track of the actor / runs with a row, median error (m), at ticks after the crossing' % name)
    print('  %-26s %s' % ('', ' | '.join('%9s' % ('+%d' % k) for k in KS)))
    by = collections.defaultdict(list)
    for r in rows:
        by[(r['site'], r['taken'], r['cls'])].append(r)
        by[('all', '', r['cls'])].append(r)
    for key in sorted(by):
        print('  %-26s %s' % (('%s %s %s' % (key[0], key[1].replace('locale_', ''), key[2]))[:26],
                              ' | '.join('%9s' % cell(by[key], who, k) for k in KS)))
if out and rows:
    new = not os.path.exists(out)
    with open(out, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if new: w.writeheader()
        w.writerows(rows)
    print('\n%d rows -> %s' % (len(rows), out))
