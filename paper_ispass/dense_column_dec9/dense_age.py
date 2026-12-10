#!/usr/bin/env python3
"""dense_age.py <experiment_results> : first encounter of the dense column (crossing car 0 against the two lane leads),
per arm and size, from per_tick_age.csv, cross_stream.csv, contacts.csv and column_trace.csv of every run.
Window: launch tick of car 0 to its contact, removal or clearing, at most 80 ticks."""
import csv, glob, os, statistics as st, sys
ROOT = sys.argv[1]
ARMS = [("scp_dense", "ispass_dnj_gt_all", "ground truth, unrestricted"), ("scp_dense", "ispass_dnj_gt_vis", "ground truth in sensor view"),
        ("scp_dense", "ispass_dnj_onboard", "camera and LiDAR"), ("scp_dense", "ispass_dnja_onboard", "idealized sharing"),
        ("scp_denset", "ispass_dnjt_onboard", "timed sharing")]
def med(v): return st.median(v) if v else float("nan")
for n in (8, 16):
    print(f"== {n} vehicles: per arm, the two lane leads (index 0 and {n // 2}) against car 0")
    for root, stamp, name in ARMS:
        runs = sorted(glob.glob(f"{ROOT}/{root}/{stamp}_n{n}/**/run_*/evaluation_output/per_tick_age.csv", recursive=True))
        agg = dict(runs=0, hit=0, cov=[], age50=[], agemax=[], upd=[], moving=[], first_seen=[], first_moving=[], brake=[], src={})
        for f in runs:
            ev = os.path.dirname(f)
            if not os.path.exists(os.path.join(os.path.dirname(ev), "simulation_metrics.json")): continue
            cs = list(csv.DictReader(open(ev + "/cross_stream.csv")))
            la = [int(r["step"]) for r in cs if r["car"] == "0" and r["event"] == "launched"]
            if not la: continue
            t0 = la[0]
            end = min([int(r["step"]) for r in cs if r["car"] == "0" and (r["event"].startswith("contact") or r["event"] in ("cleared",)) and int(r["step"]) > t0] + [t0 + 80])
            ids = {}
            for r in csv.DictReader(open(ev + "/column_trace.csv")):
                if r["step"] != "0": break
                ids[int(r["index"])] = r["actor_id"]
            leads = {ids[0]: 0, ids[n // 2]: n // 2}
            hit = set()
            cp = ev + "/contacts.csv"
            if os.path.exists(cp):
                for r in csv.DictReader(open(cp)):
                    if int(r["other_index"]) < 0 and r["other_type"].startswith("vehicle.") and int(r["step"]) <= end + 5 and int(r["index"]) in (0, n // 2):
                        hit.add(int(r["index"]))
            rows = {k: [] for k in leads}; brake = {k: None for k in leads}
            with open(f) as fh:
                next(fh)
                for line in fh:
                    p = line.split(",", 4)
                    if p[3] not in leads: continue
                    t = int(p[0])
                    if t < t0 or t > end: continue
                    c = line.rstrip("\n").split(",")
                    if brake[p[3]] is None and c[27] not in ("", "nan") and float(c[27]) >= 0.5: brake[p[3]] = t - t0
                    if c[21] == "1": rows[p[3]].append((t, c[6], c[7], c[8], float(c[12]) if c[12] else float("nan"), float(c[19]) if c[19] else 0.0))
            agg["runs"] += 1; agg["hit"] += 1 if hit else 0
            for k in leads:
                R = rows[k]; ticks = sorted({r[0] for r in R}); w = end - t0 + 1
                agg["cov"].append(100.0 * len(ticks) / w)
                ages = [r[4] for r in R if r[4] == r[4]]
                if ages: agg["age50"].append(st.median(ages)); agg["agemax"].append(max(ages))
                agg["upd"].append(20.0 * len({r[3] for r in R}) / w)
                mv = [r for r in R if r[5] > 1.0]
                agg["moving"].append(100.0 * len({r[0] for r in mv}) / w)
                if ticks: agg["first_seen"].append(ticks[0] - t0)
                if mv: agg["first_moving"].append(min(r[0] for r in mv) - t0)
                if brake[k] is not None: agg["brake"].append(brake[k])
                for r in R: agg["src"][r[1] + "/" + r[2]] = agg["src"].get(r[1] + "/" + r[2], 0) + 1
        a = agg; nl = 2 * a["runs"]
        print(f"{name:30s} runs {a['runs']:2d} | runs with a lead hit by car 0: {a['hit']:2d} | window ticks with the car's state {med(a['cov']):5.1f}% | with a moving state {med(a['moving']):5.1f}% | "
              f"new states/s {med(a['upd']):4.1f} | age at use median {med(a['age50']):5.0f} ms, max {med(a['agemax']):5.0f} | first state {med(a['first_seen']):4.0f} ticks after launch ({len(a['first_seen'])}/{nl}), "
              f"first moving {med(a['first_moving']):4.0f} ({len(a['first_moving'])}/{nl}) | first hard brake {med(a['brake']):4.0f} ({len(a['brake'])}/{nl}) | sources {a['src']}")
