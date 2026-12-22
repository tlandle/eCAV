#!/usr/bin/env python3
"""Per run: what happens to the actor's imported track at the destination after its last import.

While an imported track has no observation of the destination's own, the tracklet coasts on the
record's velocity (and acceleration, when one is applied) and logs one [COASTROW] per tracker frame
(steps=N counts the frames since the record's last observed frame; proj is the projection). The first
observation that the destination's tracker associates with the track ends the coast (the tracklet
drops the imported velocity). A coast row carries no edge id, and copies of the record at other exits
coast under the same track id, so the coast of the destination's copy is read from the run's track
table: on the destination edge the position of the imported id equals the projection of a coast row
while the copy coasts. The first position that no coast row gives is an observation (updated). The id
leaving the destination before that is a drop (dropped; dst_other_id_after=1 when the destination then
follows the actor under another id). The table ending first is run_end.

Sources, written by every junction run:
  run log   [READYROW], "Registered locale X (edge_host=E)", [CAMIGRATED] + [OBSTACLE_HANDOFF] of the
            actor (track id, fit, tick, source and destination edge), [COASTROW] tid=, [NPCROW] (true
            position every 5 ticks; used only when the run has no track table),
            "MigrationMetricsLogger: wrote ... -> .../migration_<stamp>"
  frames    migration_<stamp>/migration_frames_<mode>.csv (tick, edge_id, track_present, track_id,
            gt_x, gt_y: the actor's true position at every tick)

Per run: last import (tick, fit, applied acceleration), table ticks on which the destination's copy
coasts and the steps value of the last matched coast row, tick at the end of the coast and time from
the last import to it, distance between the last coasting position and the actor, outcome (updated /
dropped / run_end / no_coast / no_track_id / no_table), and the largest distance between coasting
position and actor. Also the velocity the coast starts from (rec_vx, rec_vy:
first coast row after the last import) and the actor's velocity over the 0.5 s centred on that import
(true_vx, true_vy), their vector difference (vel_err_mps) and the angle between them.
The imported copy keeps the source's track id: it is taken from [CAMIGRATED] track=, and without that
row (MIGRATION_ACCEL=0) from the destination's row of the track table at the import tick.
dst_own_track_before: the destination edge held a track of the actor in the 10 ticks before the first
import (its own detections). dst_other_id_after: after the coast the destination follows the actor
under another track id, so the imported copy was displaced by the destination's own track.

Usage: junction_import_pickup.py --label L --out OUT.csv [--frames-root DIR] RUNDIR...
--frames-root: directory that holds the migration_<stamp> directories (default: parent of each RUNDIR)."""
import bisect, collections, csv, glob, math, os, re, statistics as st, sys

ANSI = re.compile(r'\x1b\[[0-9;]*m')
args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out'); froot = opt('--frames-root')
COAST = re.compile(r'\[COASTROW\] tid=(\d+) vel_mps=\(([-\d.]+),([-\d.]+)\) \|v\|=([\d.]+) spf=([\d.]+) steps=(\d+) proj=\(([-\d.]+),([-\d.]+)\)')
rows = []
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; edge = {}; stamp = None; pend = None; imps = []; coast = []; npc = []; cur = -1; last_tick = -1
        for line in open(p, errors='replace'):
            if '[NPCROW]' in line:
                mm = re.search(r'tick=(\d+) npc=(\d+) x=([-\d.]+) y=([-\d.]+)', line)
                if mm:
                    cur = int(mm.group(1)); last_tick = max(last_tick, cur)
                    npc.append((cur, int(mm.group(2)), float(mm.group(3)), float(mm.group(4))))
            elif ' det[' in line:
                mm = re.search(r'tick=(\d+) det\[', line)
                if mm: cur = max(cur, int(mm.group(1))); last_tick = max(last_tick, cur)
            elif '[CAMIGRATED]' in line:
                mm = re.search(r'track=(\d+) est_a=([-\d.]+) n_fit=(\d+) floor=[\d.]+ applied=([-\d.]+)', line)
                if mm: pend = (int(mm.group(1)), float(mm.group(2)), int(mm.group(3)), float(mm.group(4)))
            elif '[OBSTACLE_HANDOFF]' in line:
                mm = re.search(r'carla_id=(\d+) (\w+)->(\w+) tick=(\d+)', line)
                if mm:
                    # without the acceleration path (MIGRATION_ACCEL=0) there is no [CAMIGRATED] row
                    imps.append(dict(cid=int(mm.group(1)), src=mm.group(2), dst=mm.group(3), tick=int(mm.group(4)),
                                     fit=pend, n_coast_before=len(coast)))
                pend = None
            elif '[COASTROW]' in line:
                mm = COAST.search(line)
                if mm:
                    coast.append((cur, int(mm.group(1)), float(mm.group(5)), int(mm.group(6)), float(mm.group(7)), float(mm.group(8)),
                                  float(mm.group(4)), float(mm.group(2)), float(mm.group(3))))
            elif '[READYROW]' in line:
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
        taken, cr, actor = g('taken'), int(g('crossing_tick')), int(g('npc'))
        cls = 'ready' if g('ready') == 'YES' else ('wrong_exit' if g('wrong_destination') == 'YES' else 'at_crossing')
        if m.group(2) == 'cold':
            cls = 'no_record'
        row = dict(block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken, cls=cls,
                   crossing_tick=cr, imports=0, last_import_tick='', track_id='', est_a='', n_fit='', applied_a='', coast_rows='',
                   coast_last_steps='', coast_end_tick='', coast_end_after_crossing='', coast_elapsed_s='', proj_err_at_end_m='',
                   proj_err_max_m='', outcome='no_import', rec_vx='', rec_vy='', true_vx='', true_vy='', vel_err_mps='',
                   heading_err_deg='', dst_own_track_before='', dst_other_id_after='')
        dst_e = edge.get(taken)
        mine = [x for x in imps if x['cid'] == actor and x['dst'] == dst_e]
        row['imports'] = len(mine)
        if not mine or cr < 0:
            rows.append(row); continue
        li = mine[-1]
        # true position: the track table has it at every tick of the run; [NPCROW] has it every 5 ticks, and
        # in the runner variants before branching_jrsu_trk only up to the first transfer. No position is
        # returned outside the ticks a source covers.
        fr = glob.glob(os.path.join(froot or os.path.dirname(d), stamp or '_none_', 'migration_frames_*.csv'))
        frows = [r for r in csv.DictReader(open(fr[0])) if r['carla_id'] == str(actor)] if fr else []
        gt = {int(r['tick']): (float(r['gt_x']), float(r['gt_y'])) for r in frows if r.get('gt_x') not in (None, '')}
        gtt = sorted(gt)
        # the true position is zeroed once the actor is destroyed at its route end: the truth ends at the
        # first step of more than 2 m between two ticks
        for _i in range(1, len(gtt)):
            if math.hypot(gt[gtt[_i]][0] - gt[gtt[_i - 1]][0], gt[gtt[_i]][1] - gt[gtt[_i - 1]][1]) > 2.0 * (gtt[_i] - gtt[_i - 1]):
                for _t in gtt[_i:]: del gt[_t]
                gtt = gtt[:_i]
                break
        if frows and dst_e:
            # the destination tracked the actor from its own detections in the 10 ticks before the first import
            t0i = mine[0]['tick']
            row['dst_own_track_before'] = int(any(r['edge_id'] == dst_e and r['track_present'] == '1' and t0i - 10 <= int(r['tick']) < t0i
                                                  for r in frows))
        tid = li['fit'][0] if li['fit'] else None
        seq = coast[li['n_coast_before']:]
        if tid is None:
            # no [CAMIGRATED] row (MIGRATION_ACCEL=0): the imported copy keeps the source's track id, and the
            # track table shows it on the destination edge from the import tick on
            held_at = sorted((int(r['tick']), int(r['track_id'])) for r in frows
                             if r['edge_id'] == dst_e and r['track_present'] == '1' and li['tick'] <= int(r['tick']) <= li['tick'] + 2)
            if held_at:
                tid = held_at[0][1]
        row.update(last_import_tick=li['tick'], track_id='' if tid is None else tid)
        if tid is None:
            row['outcome'] = 'no_track_id'; rows.append(row); continue
        if li['fit']:
            row.update(est_a=li['fit'][1], n_fit=li['fit'][2], applied_a=li['fit'][3])
        seq_all = [c for c in coast[mine[0]['n_coast_before']:] if c[1] == tid]   # every coast row of the id since the first import
        seq = [c for c in seq if c[1] == tid]                                     # those after the last import
        ticks = [t for t, c, _, _ in npc if c == actor]
        pos = {t: (x, y) for t, c, x, y in npc if c == actor}

        def true_pos(t):
            if gtt and gtt[0] <= t <= gtt[-1]:
                i = bisect.bisect_left(gtt, t)
                if gtt[i] == t: return gt[t]
                t0, t1 = gtt[i - 1], gtt[i]
                w = (t - t0) / float(t1 - t0)
                return (gt[t0][0] + w * (gt[t1][0] - gt[t0][0]), gt[t0][1] + w * (gt[t1][1] - gt[t0][1]))
            if not ticks or t < ticks[0] or t > ticks[-1]: return None
            i = bisect.bisect_left(ticks, t)
            if ticks[i] == t: return pos[t]
            t0, t1 = ticks[i - 1], ticks[i]
            w = (t - t0) / float(t1 - t0)
            return (pos[t0][0] + w * (pos[t1][0] - pos[t0][0]), pos[t0][1] + w * (pos[t1][1] - pos[t0][1]))

        # Destination-specific coast, from the track table. A coast row carries no edge id, and the copies of the
        # record at other exits (replicate arm, a copy prepared at a wrong exit) coast under the same track id.
        # On the destination edge the table position of the imported id is: the source's position of the same
        # tick right after an import (initial), the projection of a coast row while the copy coasts, and any
        # other position once the destination's tracker has updated the track with a detection of its own.
        def near(x, y):
            for c in seq_all:
                if abs(c[4] - x) <= 0.011 and abs(c[5] - y) <= 0.011:
                    return c
            return None
        srcpos = {int(r['tick']): (float(r['track_x']), float(r['track_y'])) for r in frows
                  if r['edge_id'] == li['src'] and r['track_present'] == '1' and r['track_x'] not in ('', None)}
        dtab = sorted((int(r['tick']), r) for r in frows if r['edge_id'] == dst_e and int(r['tick']) >= li['tick'])
        if not dtab or not seq_all:
            # no table for the run, or no coast row at all (a one-frame record carries no velocity)
            row['outcome'] = 'no_table' if not dtab else 'no_coast'; rows.append(row); continue
        # The table lists, per edge, the track that carries the actor's id if the tracker's active pool holds one,
        # otherwise the nearest active track within 6 m of the actor (runner, _npc_track_on_edge). So a row of the
        # destination with another id means: the imported copy is not in the active pool and a track of the
        # destination's own is near the actor. A copy that left the pool can be re-activated by a later detection,
        # so the whole table is scanned for the first observed position of the imported id.
        phase = 'initial'; coasted = []; t_end = None; outcome = None; other = False; first_c = None
        last_held = None; after_leave = None; init_pos = None
        for t, r in dtab:
            if r['track_present'] != '1' or r.get('track_id') != str(tid):
                if last_held is not None and after_leave is None:
                    after_leave = 'other' if r['track_present'] == '1' else 'absent'
                continue
            x, y = float(r['track_x']), float(r['track_y'])
            sp_ = srcpos.get(t)
            c = near(x, y)
            if c is not None:
                phase = 'coast'; coasted.append((t, x, y, c)); last_held = t; after_leave = None
                if first_c is None: first_c = c
                continue
            if phase == 'initial':
                # state right after the import, before the tracker's first frame on the copy: the source's
                # position of the import tick, unchanged on the destination until that frame (the frame can
                # come several ticks later)
                if init_pos is None and ((sp_ is not None and abs(sp_[0] - x) <= 1e-3 and abs(sp_[1] - y) <= 1e-3)
                                         or t == li['tick']):
                    init_pos = (x, y)
                if init_pos is not None and abs(init_pos[0] - x) <= 1e-3 and abs(init_pos[1] - y) <= 1e-3:
                    last_held = t
                    continue
            t_end = t; outcome = 'updated'
            break
        if outcome is None:
            if last_held is None:
                last_held = li['tick']
            t_end = last_held
            if dtab[-1][0] - last_held < 12:
                outcome = 'run_end'       # the table ends while the copy is still held
            else:
                outcome = 'dropped'; other = (after_leave == 'other')
        # velocity of the record: the coast row matched first on the destination, otherwise (taken over in the
        # tracker's first frame) the row with the lowest step count among the first rows after the last import
        vrow = first_c if first_c is not None else (min(seq[:6], key=lambda c: c[3]) if seq else None)
        pa, pb = true_pos(li['tick'] - 5), true_pos(li['tick'] + 5)
        if pa and pb and vrow is not None:
            tvx, tvy = (pb[0] - pa[0]) / 0.5, (pb[1] - pa[1]) / 0.5
            rvx, rvy = vrow[7], vrow[8]
            dh = math.degrees(math.atan2(rvy, rvx) - math.atan2(tvy, tvx))
            row.update(rec_vx=rvx, rec_vy=rvy, true_vx=round(tvx, 2), true_vy=round(tvy, 2),
                       vel_err_mps=round(math.hypot(rvx - tvx, rvy - tvy), 2),
                       heading_err_deg=round(abs((dh + 180) % 360 - 180), 1) if math.hypot(rvx, rvy) > 0.1 and math.hypot(tvx, tvy) > 0.1 else '')
        errs = []
        for t, x, y, c in coasted:
            tp = true_pos(t)
            if tp is not None: errs.append(math.hypot(x - tp[0], y - tp[1]))
        # coast_rows: table ticks on which the destination's copy coasts (the table has one row per tick, the
        # tracker one frame per two ticks or more). coast_elapsed_s: from the last import to the first
        # observation, to the tick the id leaves the destination, or to the end of the table.
        row.update(coast_rows=len(coasted), coast_last_steps=coasted[-1][3][3] if coasted else '', coast_end_tick=t_end,
                   coast_end_after_crossing=t_end - cr, coast_elapsed_s=round((t_end - li['tick']) * 0.05, 2),
                   proj_err_at_end_m=round(errs[-1], 2) if errs else '', proj_err_max_m=round(max(errs), 2) if errs else '',
                   outcome=outcome, dst_other_id_after=int(other))
        rows.append(row)
if not rows:
    sys.exit('no runs')
if out:
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print(label, len(rows), 'runs', '->', out or '(no file)')


def med(v):
    v = [x for x in v if x != '']
    return ('%.1f' % st.median(v)) if v else '-'


def line(name, s):
    # time-bounded outcome: the coast of the last import ends with an observation of the destination's own
    # within T seconds (taken over), lasts longer than T (not taken over by T), or the run ends first.
    # not classified: an import without coast rows (a one-frame record carries no velocity), and an import whose
    # track id is unknown (no [CAMIGRATED] row and no track table)
    c = [r for r in s if r['outcome'] not in ('no_coast', 'no_track_id', 'no_table')]
    def within(T):
        took = sum(1 for r in c if r['outcome'] == 'updated' and r['coast_elapsed_s'] <= T)
        cens = sum(1 for r in c if r['outcome'] == 'run_end' and r['coast_elapsed_s'] < T)
        return took, len(c) - took - cens, cens
    a1, a2 = within(1.0), within(2.0)
    up = [r for r in s if r['outcome'] == 'updated']; late = [r for r in c if r['coast_elapsed_s'] >= 2.0]
    oc = collections.Counter(r['outcome'] for r in s)
    print('  %-32s %3d runs, %3d with a coast | taken over within 1 s: %3d, not: %3d, run ends first: %2d | within 2 s: %3d, not: %3d, run ends first: %2d | '
          'projection error at the takeover %s m (median), largest in a coast of 2 s or more %s m (median) | %s' % (
              name, len(s), len(c), a1[0], a1[1], a1[2], a2[0], a2[1], a2[2], med([r['proj_err_at_end_m'] for r in up]),
              med([r['proj_err_max_m'] for r in late]), dict(oc)))


have = [r for r in rows if r['outcome'] != 'no_import']
line('all runs with an import', have)
for name, sel in (('no acceleration applied', lambda r: r['applied_a'] in ('', 0.0)), ('positive acceleration applied', lambda r: r['applied_a'] != '' and r['applied_a'] > 0),
                  ('negative acceleration applied', lambda r: r['applied_a'] != '' and r['applied_a'] < 0)):
    s = [r for r in have if sel(r)]
    if s: line(name, s)
ve = sorted(r['vel_err_mps'] for r in have if r['vel_err_mps'] != '')
if ve:
    q = lambda f: ve[min(len(ve) - 1, int(f * len(ve)))]
    tk = [r['vel_err_mps'] for r in have if r['vel_err_mps'] != '' and r['outcome'] == 'updated' and r['coast_elapsed_s'] <= 2.0]
    nt = [r['vel_err_mps'] for r in have if r['vel_err_mps'] != '' and not (r['outcome'] == 'updated' and r['coast_elapsed_s'] <= 2.0)]
    print('  velocity of the record at the last import against the actor: n=%d, error p50 %.2f p90 %.2f max %.2f m/s, below 1 m/s in %d, '
          'heading error median %s deg | taken over within 2 s: median %s m/s (n=%d), others: median %s m/s (n=%d)' % (
              len(ve), q(0.5), q(0.9), ve[-1], sum(1 for v in ve if v < 1.0), med([r['heading_err_deg'] for r in have]),
              med(tk), len(tk), med(nt), len(nt)))
tb = [r for r in have if r['dst_own_track_before'] != '']
if tb:
    dr = [r for r in tb if r['outcome'] == 'dropped']
    print('  destination held its own track of the actor before the first import in %d of %d runs with a track table | '
          'imported id not held after the coast: %d, of these the destination follows the actor under another id in %d' % (
              sum(r['dst_own_track_before'] for r in tb), len(tb), len(dr), sum(1 for r in dr if r['dst_other_id_after'] == 1)))
by = collections.defaultdict(list)
for r in have:
    by[(r['site'], r['taken'])].append(r)
for k in sorted(by):
    line('%s %s' % k, by[k])
