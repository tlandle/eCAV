"""Audit: world frames per harness step in every run of the given cell directories (runner_stdout.txt, [SENSOR SYNC] lines).
A run is clean when each actor's consecutive sensor-sync frames differ by 1 (one startup gap of 2 allowed)."""
import sys, glob, re, collections, os
tot = collections.Counter(); bad = []
for pat in sys.argv[1:]:
    for g in sorted(glob.glob(pat + "/**/runner_stdout.txt", recursive=True)):
        per = collections.defaultdict(list)
        for m in re.finditer(r"\[SENSOR SYNC\] id=(-?\d+) tick=\S+ frame=(\d+)", open(g, errors="replace").read()):
            per[m.group(1)].append(int(m.group(2)))
        cell = g.split("/")[2] if g.startswith("experiment_results") else g.split("/")[-9] if False else os.path.normpath(g).split(os.sep)[2]
        if not per: tot[(cell, "no sync lines")] += 1; continue
        skips = max(sum(1 for a, b in zip(v, v[1:]) if b - a != 1) for v in per.values())
        if skips <= 1: tot[(cell, "clean")] += 1
        else: tot[(cell, "multi-frame steps")] += 1; bad.append((g, skips))
cells = sorted(set(c for c, _ in tot))
n_bad = 0
for c in cells:
    k = {s: tot[(c, s)] for s in ("clean", "multi-frame steps", "no sync lines") if tot[(c, s)]}
    if set(k) != {"clean"}: print(c, k); n_bad += 1
print("cells:", len(cells), "cells not fully clean:", n_bad, "runs clean:", sum(v for (c, s), v in tot.items() if s == "clean"), "runs with multi-frame steps:", len(bad), "runs without sync lines:", sum(v for (c, s), v in tot.items() if s == "no sync lines"))
