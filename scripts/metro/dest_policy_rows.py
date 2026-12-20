#!/usr/bin/env python3
"""Rows and pooled tables from dest_policy_accuracy.py outputs.

Usage: dest_policy_rows.py OUT.csv JSON [JSON ...]
Writes one row per (trace, tile, lead, class, policy) and prints, for each trace
family (pn = pNEUMA slots, ext = SUMO extension) and tile, the crossing-weighted
pool over traces.
"""
import csv, json, os, sys
from collections import defaultdict

def main():
    out, files = sys.argv[1], sys.argv[2:]
    rows = []
    for f in sorted(files):
        d = json.load(open(f)); name = os.path.basename(f)[:-5]
        fam = name.split("_")[0]
        for r in d["rows"]:
            rows.append({"family": fam, "run": name, "trace": d["trace"], "tile_m": d["tile_m"], **r})
    keys = []
    for r in rows:
        for k in r:
            if k not in keys: keys.append(k)
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)
    print(f"{len(rows)} rows -> {out}")
    pool = defaultdict(lambda: defaultdict(float))
    for r in rows:
        k = (r["family"], r["tile_m"], r["class"], r["lead_s"], r["policy"]); n = r["crossings"]
        p = pool[k]; p["n"] += n
        for f in ("named_frac", "entered_named_frac", "wrong_only_frac", "mean_named"): p[f] += r[f] * n
    pols = ["cv", "ca", "ctrv", "prox:10", "prox:20", "prox:50", "topo"]
    for fam, tile in sorted({(k[0], k[1]) for k in pool}):
        for cls in ("all", "straight", "turn", "braking", "stopped"):
            print(f"\n{fam} tile {tile:g} m, class {cls}: entered locale among those named, % (mean locales named)")
            print("  lead_s crossings | " + " | ".join(f"{p:>12s}" for p in pols))
            for L in sorted({k[3] for k in pool if k[0] == fam and k[1] == tile and k[2] == cls}):
                cells = []
                for p in pols:
                    q = pool.get((fam, tile, cls, L, p))
                    cells.append(f"{100*q['entered_named_frac']/q['n']:5.1f} ({q['mean_named']/q['n']:.2f})" if q and q["n"] else "-")
                n = int(pool[(fam, tile, cls, L, "cv")]["n"])
                print(f"  {L:4.1f} {n:9d} | " + " | ".join(f"{c:>12s}" for c in cells))

if __name__ == "__main__":
    main()
