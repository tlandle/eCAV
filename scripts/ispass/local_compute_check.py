#!/usr/bin/env python3
"""Check of the delivery rule of local computation timing (ecav/core/common/local_compute.py) against a direct
statement of the rule: a result of the frames of tick t with duration c is visible from tick t + ceil(c / dt),
and at every tick the vehicle holds the newest result that is visible.

    python scripts/ispass/local_compute_check.py
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from ecav.core.common.local_compute import LocalCompute

DT = 50.0
rng = random.Random(7)
cases = [("zero", {"delay": "zero", "occupancy": False}, lambda: rng.uniform(5, 300)),
         ("fixed 50", {"delay": "fixed", "fixed_ms": 50.0, "occupancy": False}, lambda: rng.uniform(5, 300)),
         ("fixed 120", {"delay": "fixed", "fixed_ms": 120.0, "occupancy": False}, lambda: rng.uniform(5, 300)),
         ("measured 5..40", {"delay": "measured", "occupancy": False}, lambda: rng.uniform(5, 40)),
         ("measured 20..160", {"delay": "measured", "occupancy": False}, lambda: rng.uniform(20, 160))]
bad = 0
for name, cfg, draw in cases:
    lc = LocalCompute(cfg, DT)
    ref = []          # (due, source)
    ages = []
    for t in range(2000):
        assert lc.admit(t)
        m = draw()
        c = 0.0 if cfg["delay"] == "zero" else cfg.get("fixed_ms", m) if cfg["delay"] == "fixed" else m
        due = lc.submit(t, ("objects", t), m)
        exp_due = t + int(math.ceil(c / DT - 1e-9))
        ref.append((exp_due, t))
        obj, src, new = lc.visible(t)
        exp_src = max((s for d, s in ref if d <= t), default=None)
        if due != exp_due or src != exp_src or (obj is not None and obj[1] != src):
            bad += 1
        if src is not None:
            ages.append(t - src)
    print("%-18s visible source checked at 2000 ticks, age in ticks min %d mean %.2f max %d" % (name, min(ages), sum(ages) / len(ages), max(ages)))
print("mismatches:", bad)
sys.exit(1 if bad else 0)
