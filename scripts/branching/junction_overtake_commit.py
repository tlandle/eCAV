#!/usr/bin/env python3
"""Per run at one exit: tick at which the recipient CAV commits its overtake (first [EGO-DBG] row with
do_ov=True, rows every 5 ticks), against the crossing, the first use of the destination's forecast
and the first collision. Usage: junction_overtake_commit.py COLLISIONS.csv SITE EXIT DIR... [--csv OUT --label L]"""
import csv, re, sys, os, glob, statistics as st
args = sys.argv[1:]
out = label = None
if '--csv' in args:
    i = args.index('--csv'); out = args[i + 1]; del args[i:i + 2]
if '--label' in args:
    i = args.index('--label'); label = args[i + 1]; del args[i:i + 2]
ANSI = re.compile(r'\x1b\[[0-9;]*m')
col = {(r['dir'], r['arm'], r['seed']): r for r in csv.DictReader(open(args[0]))}
site, exit_ = args[1], args[2]
rows = []
for d in args[3:]:
    for p in sorted(glob.glob(os.path.join(d, 'br_%s_*_s*.log' % site))):
        m = re.match(r'br_%s_(\w+)_s(\d+)\.log' % site, os.path.basename(p))
        if not m:
            continue
        arm, seed = m.group(1), m.group(2)
        c = col.get((os.path.basename(d.rstrip('/')), arm, seed))
        if c is None or c['taken'] != exit_:
            continue
        commit = None; y0 = None; ymax = 0.0; vmax = 0.0; crossing = first_use = first_dst = None; tick = None; first_warn = None
        for line in open(p, errors='replace'):
            if '[EGO-DBG]' in line:
                mm = re.search(r'tick=(\d+) pos=\(([-\d.]+),([-\d.]+)\) spd=([\d.]+).*do_ov=(\w+)', line)
                if not mm: continue
                t, y, v, ov = int(mm.group(1)), float(mm.group(3)), float(mm.group(4)), mm.group(5)
                if float(mm.group(2)) == 0.0 and y == 0.0:
                    continue  # row written without a pose
                if y0 is None: y0 = y
                if ov == 'True' and commit is None: commit = t
                if commit is not None:
                    ymax = max(ymax, abs(y - y0)); vmax = max(vmax, v)
            elif '[CONSUMEDEPOCH]' in line:
                mm = re.search(r'tick=(\d+)', line)
                if mm: tick = int(mm.group(1))
            elif '[TRAJ_COLL]' in line and first_warn is None and tick is not None:
                first_warn = tick
            elif '[READYROW]' in line:
                line = ANSI.sub('', line)
                mm = re.search(r'crossing_tick=(-?\d+).*first_dst_track_tick=(-?\d+) first_use_tick=(-?\d+)', line)
                if mm: crossing, first_dst, first_use = int(mm.group(1)), int(mm.group(2)), int(mm.group(3))
        fc = c['first_collision_tick']; fc = int(fc) if fc not in ('', 'nan') else None
        rows.append(dict(block=label or '', dir=os.path.basename(d.rstrip('/')), arm=arm, seed=int(seed), lead_s=c['lead_s'], crossing_tick=crossing,
                         first_dst_track_tick=first_dst, first_use_tick=first_use, overtake_commit_tick=commit, first_conflict_warning_tick=first_warn,
                         max_speed_after_commit=vmax, max_lateral_offset_m=round(ymax, 2), first_collision_tick=fc if fc is not None else ''))
rows.sort(key=lambda r: (r['seed'], r['arm']))
print('arm seed lead | crossing first_use commit (commit-crossing, commit-first_use) first_warn | vmax lat | collision')
for r in rows:
    cm, fu = r['overtake_commit_tick'], r['first_use_tick']
    print('%-9s s%-2d %5s | %s %s %s (%s, %s) %s | %.1f %.2f | %s' % (r['arm'], r['seed'], r['lead_s'], r['crossing_tick'], fu, cm,
          None if cm is None else cm - r['crossing_tick'], None if cm is None or fu is None or fu < 0 else cm - fu, r['first_conflict_warning_tick'],
          r['max_speed_after_commit'], r['max_lateral_offset_m'], r['first_collision_tick']))
s = [r['overtake_commit_tick'] - r['crossing_tick'] for r in rows if r['overtake_commit_tick'] is not None]
u = [r['overtake_commit_tick'] - r['first_use_tick'] for r in rows if r['overtake_commit_tick'] is not None and r['first_use_tick'] is not None and r['first_use_tick'] >= 0]
print('commit - crossing: n=%d min %d med %s max %d | commit - first use: n=%d min %d med %s max %d | no commit %d' % (
    len(s), min(s), st.median(s), max(s), len(u), min(u), st.median(u), max(u), sum(1 for r in rows if r['overtake_commit_tick'] is None)))
for lab, sel in (('collision', lambda r: r['first_collision_tick'] != ''), ('none', lambda r: r['first_collision_tick'] == '')):
    g = [r for r in rows if sel(r) and r['overtake_commit_tick'] is not None]
    if g: print('  %s n=%d commit-crossing med %s (min %d max %d) | lateral offset med %.2f' % (lab, len(g), st.median(r['overtake_commit_tick'] - r['crossing_tick'] for r in g),
               min(r['overtake_commit_tick'] - r['crossing_tick'] for r in g), max(r['overtake_commit_tick'] - r['crossing_tick'] for r in g), st.median(r['max_lateral_offset_m'] for r in g)))
if out and rows:
    new = not os.path.exists(out)
    with open(out, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if new: w.writeheader()
        w.writerows(rows)
