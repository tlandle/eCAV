#!/usr/bin/env python3
"""Per run at one exit: tick of the first trajectory-conflict warning of the recipient CAV, the
CAV speed in the warnings, and the collision outcome. Tick of a warning = tick of the last
[CONSUMEDEPOCH] line before it. Usage: junction_conflict_warning.py COLLISIONS.csv SITE EXIT DIR..."""
import csv, re, sys, os, glob, statistics as st
ANSI = re.compile(r'\x1b\[[0-9;]*m')
col = {(r['dir'], r['arm'], r['seed']): r for r in csv.DictReader(open(sys.argv[1]))}
site, exit_ = sys.argv[2], sys.argv[3]
rows = []
for d in sys.argv[4:]:
    for p in sorted(glob.glob(os.path.join(d, 'br_%s_*_s*.log' % site))):
        m = re.match(r'br_%s_(\w+)_s(\d+)\.log' % site, os.path.basename(p))
        if not m:
            continue
        arm, seed = m.group(1), m.group(2)
        c = col.get((os.path.basename(d.rstrip('/')), arm, seed))
        if c is None or c['taken'] != exit_:
            continue
        tick = None; warns = []; first_use = None; crossing = None
        for line in open(p, errors='replace'):
            if '[CONSUMEDEPOCH]' in line:
                mm = re.search(r'tick=(\d+)', line)
                if mm: tick = int(mm.group(1))
            elif '[TRAJ_COLL]' in line:
                line = ANSI.sub('', line)
                mm = re.search(r'ego_spd=([\d.]+) obs_spd=([\d.]+) time_sync_min=([\d.]+)m@t=([\d.]+)s collision=(\w+)', line)
                if mm and tick is not None:
                    warns.append((tick, float(mm.group(1)), float(mm.group(2)), float(mm.group(3)), mm.group(5)))
            elif '[READYROW]' in line:
                mm = re.search(r'crossing_tick=(-?\d+).*first_use_tick=(-?\d+)', line)
                if mm: crossing, first_use = int(mm.group(1)), int(mm.group(2))
        fc = c['first_collision_tick']
        fc = int(fc) if fc not in ('', 'nan') else None
        pre = [w for w in warns if fc is None or w[0] < fc]
        rows.append(dict(dir=os.path.basename(d.rstrip('/')), arm=arm, seed=int(seed), lead=c['lead_s'],
                         crossing=crossing, first_use=first_use,
                         first_warn=pre[0][0] if pre else None, n_warn=len(pre),
                         spd_first=pre[0][1] if pre else None,
                         spd_min=min(w[1] for w in pre) if pre else None,
                         first_true=next((w[0] for w in pre if w[4] == 'True'), None),
                         collision=fc))
rows.sort(key=lambda r: (r['dir'], r['seed'], r['arm']))
print('dir arm seed lead | crossing first_use first_warn (warn-crossing, warn-first_use) n_warn | ego speed first/min | first collision=True warn | first collision tick')
for r in rows:
    fw = r['first_warn']
    print('%-13s %-9s s%-2d %5s | %s %s %s (%s, %s) %3d | %s / %s | %s | %s' % (
        r['dir'], r['arm'], r['seed'], r['lead'], r['crossing'], r['first_use'], fw,
        None if fw is None else fw - r['crossing'], None if fw is None or r['first_use'] is None else fw - r['first_use'],
        r['n_warn'], r['spd_first'], r['spd_min'], r['first_true'], r['collision']))
for lab, sel in (('collision', lambda r: r['collision'] is not None), ('none', lambda r: r['collision'] is None)):
    s = [r for r in rows if sel(r) and r['first_warn'] is not None]
    if s:
        print('%s: n=%d first_warn-crossing med %s min %s max %s | min ego speed med %.1f | first_warn-first_use min %s' % (
            lab, len(s), st.median(r['first_warn'] - r['crossing'] for r in s), min(r['first_warn'] - r['crossing'] for r in s),
            max(r['first_warn'] - r['crossing'] for r in s), st.median(r['spd_min'] for r in s),
            min(r['first_warn'] - r['first_use'] for r in s if r['first_use'] is not None and r['first_use'] >= 0)))
