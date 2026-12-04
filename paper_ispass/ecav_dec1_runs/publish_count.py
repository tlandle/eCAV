#!/usr/bin/env python
"""Ticks in which each edge process published an update to its vehicles ([DATA_FLOW] vehicles_updated > 0), and the
end-of-run edge metrics (admitted of offered, compute and downlink means).  python publish_count.py <run dir>"""
import ast, glob, os, re, sys
d = sys.argv[1]
logs = sorted(glob.glob(os.path.join(d, "*", "edge_*.log")), key=lambda p: int(re.search(r"edge_(\d+)\.log", p).group(1)))
logs = logs or glob.glob(os.path.join(d, "*", "edge.log"))
pub, adm, off, comp, dl, ul = [], [], [], [], [], []
for p in logs:
    ticks = {}
    cd = so = None
    for line in open(p, errors="replace"):
        m = re.search(r"\[DATA_FLOW\] tick=(\d+) .*vehicles_updated=(\d+)", line)
        if m:
            ticks[int(m.group(1))] = int(m.group(2))
        m = re.search(r"\[EDGE_METRICS\] (composed_delay|service_occupancy)=(\{.*\})", line)
        if m:
            v = ast.literal_eval(m.group(2))
            if m.group(1) == "composed_delay": cd = v
            else: so = v
    pub.append((len(ticks), sum(1 for v in ticks.values() if v > 0)))
    if so: adm.append(so["admitted"]); off.append(so["offered"])
    if cd: comp.append(cd["compute_ms_mean"]); dl.append(cd["dl_ms_mean"]); ul.append(cd["ul_ms_mean"])
n = len(logs)
print(f"{d}: {n} edge processes")
print("  ticks logged per edge:", sorted(set(t for t, _ in pub)))
print("  ticks with a publish:", ", ".join(str(k) for _, k in pub))
mp = sum(k for _, k in pub) / n
sim_s = max(t for t, _ in pub) * 0.05
print(f"  mean {mp:.1f} of {max(t for t, _ in pub)} ticks, {mp / sim_s:.2f} per simulated second ({sim_s:.0f} s simulated)")
if adm:
    print("  admitted:", ", ".join(map(str, adm)), "of", sorted(set(off)), f"mean {sum(adm)/len(adm):.1f} ({100*sum(adm)/sum(off):.1f}%)")
    print(f"  compute mean ms: {min(comp):.1f} to {max(comp):.1f} (mean {sum(comp)/len(comp):.1f}); downlink mean ms: {min(dl):.1f} to {max(dl):.1f}; uplink mean ms: {min(ul):.1f} to {max(ul):.1f}")
