#!/usr/bin/env python3
"""Identity gate for metro_replay_alt.py: every value the landed engine wrote for
the five landed arms must be reproduced exactly by the sibling engine under
--ready_model landed. Usage: alt_identity.py <landed.json> <alt.json>"""
import json, sys, math
def walk(a, b, path, bad, n):
    if isinstance(a, dict):
        if not isinstance(b, dict): bad.append((path, "type")); return n
        for k, v in a.items():
            if k not in b:
                if k in ("p95_load_frac_interior", "window_p95"): continue   # crop reporting, not carried
                bad.append((path + "/" + k, "missing")); continue
            n = walk(v, b[k], path + "/" + k, bad, n)
        return n
    if isinstance(a, list):
        if not isinstance(b, list) or len(a) != len(b): bad.append((path, "list")); return n
        for i, (x, y) in enumerate(zip(a, b)): n = walk(x, y, f"{path}[{i}]", bad, n)
        return n
    n += 1
    if isinstance(a, float) and isinstance(b, (int, float)):
        if not (a == b or (math.isfinite(a) and abs(a - b) <= 1e-12 * max(1.0, abs(a)))): bad.append((path, f"{a} != {b}"))
    elif a != b: bad.append((path, f"{a} != {b}"))
    return n
A = json.load(open(sys.argv[1])); B = json.load(open(sys.argv[2])); bad = []; n = 0
for arm in ("warm", "replall", "delta_state", "delta_ready", "reactive"):
    n = walk(A["arms"][arm], B["arms"][arm], arm, bad, n)
for k in ("L", "boundaries", "boundaries_observed", "tracks", "cycles", "lead_s", "degree_used"):
    n = walk(A[k], B[k], k, bad, n)
n = walk(A["n_owned_per_locale_cycle"], B["n_owned_per_locale_cycle"], "n_owned", bad, n)
print(f"compared {n} values; {len(bad)} differ")
for p, m in bad[:40]: print("  DIFF", p, m)
sys.exit(1 if bad else 0)
