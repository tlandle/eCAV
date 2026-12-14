#!/usr/bin/env python3
"""Cells of Table IV (left turn and straight crossing at 70 km/h) and of the table of the blind overtake and the highway
merge in Section VII-B1, from the measurements of the architecture comparison.

    python -I scripts/ispass/export_situations_table.py <directory with runs.csv, architecture_age.csv, encounter_validation.csv>

Main cells: one contributing vehicle, constant-velocity motion, no workload, fault, controller or lead option.
Success is the mean of s_op, age the mean of axis_ms over the runs of a cell. Output of Dec 13:
paper_ispass/export_situations_dec13.txt."""
import csv, sys, json, collections, statistics as st
p = sys.argv[1]
ARMS = {("oracle", "on"): "exact state", ("intermediate_fusion_static", "na"): "intermediate fusion", ("late_fusion", "on"): "prediction sharing",
        ("cip_planning", "na"): "cooperative planning", ("i2v", "off"): "I2V object sharing"}
C = collections.defaultdict(list)
for r in csv.DictReader(open(p + "/runs.csv")):
    key = (r["mgr"], r["anch"])
    if key not in ARMS or r["N"] != "1":
        continue
    kv = json.loads(r["kv"]) if r["kv"] else {}
    g = r["geom"].replace("_edge_late_fusion", "")
    if g in ("openscenario_3", "scp"):
        if r["speed"] != "70" or kv.get("workload") or kv.get("fault_type") or kv.get("controller") or kv.get("lead_s") or kv.get("motion") != "constant_velocity":
            continue
        var = 70.0
    elif g == "blind_overtake":
        var = float(kv["oncoming_mps"])
    else:
        var = float(kv["closing_speed_mps"])
    C[(g, var, ARMS[key], int(float(r["lat"])))].append(r)
for g in ("openscenario_3", "scp"):
    print("==", g)
    for a in ARMS.values():
        out = []
        for lat in (0, 200):
            rr = C[(g, 70.0, a, lat)]
            out.append("%d ms: %d/%d = %.2f, age %.3f, reps %d distinct" % (lat, sum(int(x["s_op"]) for x in rr), len(rr), sum(int(x["s_op"]) for x in rr) / len(rr),
                                                                  st.mean(float(x["axis_ms"]) for x in rr), len(set(x["rep"] for x in rr))))
        print("  %-21s %s" % (a, " | ".join(out)))
for g in ("blind_overtake", "highway_merge"):
    print("==", g)
    for var in sorted(set(v for gg, v, a, l in C if gg == g)):
        row = []
        for a in ("exact state", "prediction sharing"):
            row.append(a + ": " + " ".join("%.2f(%d/%d)" % (sum(int(x["s_op"]) for x in C[(g, var, a, lat)]) / len(C[(g, var, a, lat)]), sum(int(x["s_op"]) for x in C[(g, var, a, lat)]), len(C[(g, var, a, lat)])) for lat in (0, 200, 400)))
        print("  %5.1f m/s | %s" % (var, " | ".join(row)))
R = list(csv.DictReader(open(p + "/architecture_age.csv")))
print("architecture_age columns:", list(R[0].keys()))
print({k: sorted(set(r[k] for r in R))[:8] for k in R[0] if len(set(r[k] for r in R)) <= 8})
E = list(csv.DictReader(open(p + "/encounter_validation.csv")))
print("encounter_validation columns:", list(E[0].keys())[:14], len(E), "rows")
