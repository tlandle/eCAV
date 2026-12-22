#!/usr/bin/env python3
"""Per run of the source-retention variant (scripts/branching_jrsu_ret, RETAIN_PERIOD_S > 0): what the
source sent after the crossing.

Source: the run log. [RETAINROW] is written at every retention check (one per RETAIN_PERIOD_S after the
update at the crossing): sent (1 when the source's nearest track of the actor was updated by a detection
within RETAIN_MAX_TSU tracker passes and its record was sent), tsu (tracker passes since that track's
last detection update, -1 without a track within 15 m), src_err_m (that track against the true
position), bytes, src_tid (its track id) and dropped (stale imports removed at the destination before
the import). [READYROW] gives the exit taken, the crossing tick and the readiness class.

Usage: junction_retain_rows.py --label L --out OUT.csv RUNDIR...
OUT.csv is appended to when it exists."""
import csv, glob, os, re, sys, collections, statistics as st

ANSI = re.compile(r'\x1b\[[0-9;]*m')
RET = re.compile(r'\[RETAINROW\] tick=(\d+) npc=\d+ sent=(\d) tsu=(-?\d+) src_err_m=(-?[\d.]+) \S+ bytes=(\d+) '
                 r'x=\S+ y=\S+ src_tid=(-?\d+) dropped=(\d+)')
args = sys.argv[1:]


def opt(name, default=None):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return default


label = opt('--label', 'block'); out = opt('--out')
rows = []
for d in args:
    d = d.rstrip('/')
    for p in sorted(glob.glob(os.path.join(d, 'br_*_s*.log'))):
        m = re.match(r'br_(k\d)_(\w+)_s(\d+)\.log', os.path.basename(p))
        if not m:
            continue
        rr = None; cfg = ''; chk = []
        for line in open(p, errors='replace'):
            if '[RETAINROW]' in line:
                mm = RET.search(line)
                if mm: chk.append(tuple(float(x) if '.' in x else int(x) for x in mm.groups()))
            elif '[READYROW]' in line:
                rr = ANSI.sub('', line)
            elif '[RETAINCFG]' in line:
                mm = re.search(r'period_s=(\S+) max_tsu=(\S+)', line)
                if mm: cfg = '%s/%s' % mm.groups()
        if rr is None:
            continue
        g = lambda k: (re.search(r'\b%s=(\S+)' % k, rr) or [None, None])[1]
        cr = int(g('crossing_tick'))
        cls = 'ready' if g('ready') == 'YES' else ('wrong_exit' if g('wrong_destination') == 'YES' else 'at_crossing')
        sent = [c for c in chk if c[1] == 1]
        held = [c for c in chk if c[2] >= 0]
        rows.append(dict(
            block=label, dir=os.path.basename(d), site=m.group(1), arm=m.group(2), seed=int(m.group(3)),
            taken=g('taken'), cls=cls, crossing_tick=cr, cfg=cfg, checks=len(chk), sent=len(sent),
            checks_with_src_track=len(held),
            first_check_minus_crossing=(chk[0][0] - cr) if chk else '',
            first_send_minus_crossing=(sent[0][0] - cr) if sent else '',
            last_send_minus_crossing=(sent[-1][0] - cr) if sent else '',
            last_src_track_minus_crossing=(held[-1][0] - cr) if held else '',
            src_err_at_send_median=round(st.median([c[3] for c in sent]), 2) if sent else '',
            src_err_at_send_max=max([c[3] for c in sent]) if sent else '',
            bytes=sum(c[4] for c in sent), src_track_ids=len({c[5] for c in held}),
            dropped=sum(c[6] for c in chk)))

print(label, len(rows), 'runs,', sum(1 for r in rows if r['checks'] == 0), 'without a retention check')


def med(v):
    v = [x for x in v if x != '']
    return ('%.0f' % st.median(v)) if v else '-'


def summary(key):
    grp = collections.defaultdict(list)
    for r in rows:
        grp[key(r)].append(r)
    for k in sorted(grp):
        rs = grp[k]
        print('  %-28s runs %3d | no send %2d | checks p50 %s | sent p50 %s | last send - crossing p50 %s '
              'min %s max %s | src err at send p50 %s m | src track ids > 1: %d | dropped %d' % (
                  k, len(rs), sum(1 for r in rs if r['sent'] == 0), med([r['checks'] for r in rs]),
                  med([r['sent'] for r in rs]), med([r['last_send_minus_crossing'] for r in rs]),
                  min([r['last_send_minus_crossing'] for r in rs if r['last_send_minus_crossing'] != ''], default='-'),
                  max([r['last_send_minus_crossing'] for r in rs if r['last_send_minus_crossing'] != ''], default='-'),
                  ('%.1f' % st.median([r['src_err_at_send_median'] for r in rs if r['src_err_at_send_median'] != '']))
                  if any(r['src_err_at_send_median'] != '' for r in rs) else '-',
                  sum(1 for r in rs if r['src_track_ids'] > 1), sum(r['dropped'] for r in rs)))


print('\nby arm')
summary(lambda r: r['arm'])
print('\nby site, exit and class (ticks of 0.05 s)')
summary(lambda r: '%s %s %s' % (r['site'], (r['taken'] or '').replace('locale_', ''), r['cls']))

if out and rows:
    new = not os.path.exists(out)
    with open(out, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if new:
            w.writeheader()
        w.writerows(rows)
    print('\n%d rows -> %s' % (len(rows), out))
