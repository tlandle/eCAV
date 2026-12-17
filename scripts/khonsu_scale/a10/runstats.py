#!/usr/bin/env python3
# Summary of one junction run log: row counts, RUNROW/READYROW, edge timing medians.
# Usage: runstats.py <log> [max_tick]   (max_tick limits the timing rows to ticks <= max_tick)
import re, sys, statistics as st
from datetime import datetime
p = sys.argv[1]; max_tick = int(sys.argv[2]) if len(sys.argv) > 2 else None
txt = open(p, errors="ignore").read().splitlines()
def cnt(s): return sum(1 for l in txt if s in l)
def med(vals): return (f"n={len(vals)} median={st.median(vals):.2f} p90={sorted(vals)[int(0.9*(len(vals)-1))]:.2f} "
                       f"min={min(vals):.2f} max={max(vals):.2f}") if vals else "n=0"
print("log", p, "lines", len(txt))
for k in ["[CONFROW]", "[MODESROW]", "[AGEROW]", "[DUALROW]", "[ISOROW]", "[HEROROW]", "[FIREROW]", "[RUNROW]", "[READYROW]", "Registered locale", "Traceback"]:
    print(f"{k:20s} {cnt(k)}")
print("vehicle_manager Collision warnings", sum(1 for l in txt if "vehicle_manager" in l and "Collision" in l))
for l in txt:
    if "[RUNROW]" in l or "[READYROW]" in l: print(l)
ts = [m.group(1) for l in txt for m in [re.match(r"(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d)", l)] if m]
if ts:
    d = (datetime.fromisoformat(ts[-1]) - datetime.fromisoformat(ts[0])).total_seconds()
    print("first timestamp", ts[0], "last timestamp", ts[-1], f"wall_s={d:.0f}")
# tick -> (line index, wall time) from the DUALROW rows
tk = []
for i, l in enumerate(txt):
    m = re.match(r"(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d),(\d{3}).*\[DUALROW\] tick=(\d+)", l)
    if m: tk.append((int(m.group(3)), i, datetime.fromisoformat(m.group(1)).timestamp() + int(m.group(2)) / 1000))
end = len(txt)
if tk:
    lo = min(tk); hi = max(t for t in tk if max_tick is None or t[0] <= max_tick)
    end = hi[1] + 1
    print(f"DUALROW ticks {lo[0]}..{hi[0]} wall_s_per_tick={(hi[2]-lo[2])/max(1,hi[0]-lo[0]):.3f}" + (f" (limited to tick <= {max_tick})" if max_tick else ""))
sub = txt[:end]
f = lambda pat: [float(m.group(1)) for l in sub for m in [re.search(pat, l)] if m]
print("MTRTIME elapsed_ms      ", med(f(r"\[MTRTIME\].*elapsed_ms=([\d.]+)")))
print("DUALROW fuse_ms         ", med(f(r"\[DUALROW\].*fuse_ms=([\d.]+)")))
print("DUALROW predict_ms      ", med(f(r"\[DUALROW\].*predict_ms=([\d.]+)")))
print("WF run_step RSU total   ", med(f(r"\[WorldFusion run_step\] RSU: .*total=([\d.]+)ms")))
print("WF run_step RSU build   ", med(f(r"\[WorldFusion run_step\] RSU: build_batch=([\d.]+)ms")))
print("WF run_step Veh total   ", med(f(r"\[WorldFusion run_step\] Vehicle: .*total=([\d.]+)ms")))
print("AGEROW realized_age_ms  ", med(f(r"\[AGEROW\].*realized_age_ms=([\d.]+)")))
print("AGEROW network_age_ms   ", med(f(r"\[AGEROW\].*network_age_ms=([\d.]+)")))
