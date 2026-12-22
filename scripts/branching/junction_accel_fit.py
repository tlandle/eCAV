#!/usr/bin/env python3
"""Per import of the actor's record ([CAMIGRATED], paired with the [OBSTACLE_HANDOFF] of the actor that follows):
fitted acceleration, applied acceleration, tick; plus the actor's true speed change over the 2 s
before the crossing from [NPCROW]. Usage: junction_accel_fit.py LABEL OUT.csv DIR..."""
import re, sys, os, glob, csv, statistics as st
label, out, dirs = sys.argv[1], sys.argv[2], sys.argv[3:]
ANSI = re.compile(r'\x1b\[[0-9;]*m')
rows = []
for d in dirs:
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        pend = None; imps = []; npc = []; rr = None
        for line in open(p, errors='replace'):
            if '[CAMIGRATED]' in line:
                mm = re.search(r'est_a=([-\d.]+) n_fit=(\d+) floor=([\d.]+) applied=([-\d.]+)', line)
                if mm: pend = (float(mm.group(1)), int(mm.group(2)), float(mm.group(4)))
            elif '[OBSTACLE_HANDOFF]' in line and pend is not None:
                mm = re.search(r'carla_id=(\d+) .*tick=(\d+)', line)
                imps.append((int(mm.group(2)),) + pend + (int(mm.group(1)),)); pend = None
            elif '[NPCROW]' in line:
                mm = re.search(r'tick=(\d+) npc=\d+ x=[-\d.]+ y=[-\d.]+ v=([\d.]+)', line)
                if mm: npc.append((int(mm.group(1)), float(mm.group(2))))
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        cr = int(g('crossing_tick')); taken = g('taken'); actor = int(g('npc'))
        imps = [x for x in imps if x[4] == actor]  # the actor's record only
        pre = [v for t, v in npc if cr - 40 <= t <= cr]
        post = [v for t, v in npc if cr + 40 <= t <= cr + 80]
        for i, (tick, a, n, ap, _cid) in enumerate(imps):
            rows.append(dict(block=label, dir=os.path.basename(d.rstrip('/')), site=m.group(1), arm=m.group(2), seed=int(m.group(3)), taken=taken,
                             crossing_tick=cr, import_idx=i, import_tick=tick, at_crossing=int(tick == cr), est_a=a, n_fit=n, applied_a=ap,
                             actor_v_min_2s_before=min(pre) if pre else '', actor_v_max_2s_before=max(pre) if pre else '',
                             actor_v_med_2_to_4s_after=st.median(post) if post else ''))
with open(out, 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
def q(v, p):
    v = sorted(v); return v[min(len(v) - 1, int(p * len(v)))]
print(label, 'imports', len(rows), 'runs', len({(r['dir'], r['arm'], r['seed']) for r in rows}))
for name, sel in (('all imports', lambda r: True), ('import at the crossing tick', lambda r: r['at_crossing'] == 1), ('import before the crossing', lambda r: r['at_crossing'] == 0)):
    s = [r for r in rows if sel(r)]
    if not s: continue
    a = [abs(r['est_a']) for r in s]
    print('  %-28s n=%4d |est_a| p50 %.2f p90 %.2f p99 %.2f max %.2f | beyond floor %d (%.0f%%): negative %d positive %d' % (
        name, len(s), q(a, .5), q(a, .9), q(a, .99), max(a), sum(1 for r in s if r['applied_a'] != 0), 100.0 * sum(1 for r in s if r['applied_a'] != 0) / len(s),
        sum(1 for r in s if r['applied_a'] < 0), sum(1 for r in s if r['applied_a'] > 0)))
pre = [(r['actor_v_min_2s_before'], r['actor_v_max_2s_before']) for r in rows if r['actor_v_min_2s_before'] != '']
post = [r['actor_v_med_2_to_4s_after'] for r in rows if r['actor_v_med_2_to_4s_after'] != '']
if pre: print('  actor speed in the 2 s before the crossing: min %.2f max %.2f | median 2 to 4 s after: %s' % (min(x[0] for x in pre), max(x[1] for x in pre), ('%.2f' % st.median(post)) if post else 'no rows'))
