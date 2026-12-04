"""State of the first vehicle of a column at the launch of the crossing car and at its brake decision, per run.
   lead_state.py <root> <stem> <speed> <runs.csv> <out.csv> <N...>"""
import csv, glob, math, os, sys
import numpy as np
root, stem, speed, runs_csv, out = sys.argv[1:6]; ns = [int(x) for x in sys.argv[6:]]
DT = 0.05
coll = {(int(r["n"]), int(r["rep"])): r for r in csv.DictReader(open(runs_csv)) if r["arm"] == "onboard"}
rows_out = []
for n in ns:
    cell = os.path.join(root, "experiment_results", "scp_colu" + speed, f"{stem}{speed}_onboard_n{n}")
    for f in sorted(glob.glob(os.path.join(cell, "**", "run_*", "evaluation_output", "per_tick_age.csv"), recursive=True)):
        rep = int(f.split("run_")[-1].split(os.sep)[0])
        rows = list(csv.DictReader(open(f)))
        gt = {}
        for r in rows:
            if r["conflict_gt_x"]: gt.setdefault(int(r["tick"]), (float(r["conflict_gt_x"]), float(r["conflict_gt_y"])))
        launch = next((t for t in sorted(gt) if t - 1 in gt and math.hypot(gt[t][0] - gt[t - 1][0], gt[t][1] - gt[t - 1][1]) > 0.02), None)
        if launch is None: continue
        ys = {r["focal_vehicle_id"]: float(r["ego_y"]) for r in rows if int(r["tick"]) == launch}
        lead = max(ys, key=ys.get)
        ego = {}
        for r in rows:
            if r["focal_vehicle_id"] == lead:
                ego.setdefault(int(r["tick"]), (float(r["ego_x"]), float(r["ego_y"]), float(r["ego_speed_mps"])))
        rr = [r for r in rows if r["focal_vehicle_id"] == lead and int(r["tick"]) >= launch]
        b = next((int(r["tick"]) for r in rr if r["brake_event"] == "1" and r["is_conflict_actor"] == "1"), None)
        o = next((int(r["tick"]) for r in rr if r["is_conflict_actor"] == "1" and r["obs_x"]), None)
        if b is None: continue
        dmin = min(math.hypot(ego[t][0] - gt[t][0], ego[t][1] - gt[t][1]) for t in ego if t in gt and t >= launch)
        ex, ey, ev = ego[launch]; cx, cy = gt[launch]
        bx, by, bv = ego[b]; gx, gy = gt[b]
        # crossing car speed over the 10 ticks before the decision
        cs = math.hypot(gt[b][0] - gt[b - 10][0], gt[b][1] - gt[b - 10][1]) / (10 * DT) if b - 10 in gt else float("nan")
        c = coll[(n, rep)]
        rows_out.append(dict(n=n, rep=rep, launch=launch, decision_s=round((b - launch) * DT, 2), first_obs_s=round((o - launch) * DT, 2) if o is not None else "",
                             ego_y_launch=round(ey, 2), ego_v_launch=round(ev, 3), ego_y_dec=round(by, 2), ego_v_dec=round(bv, 3),
                             car_x_launch=round(cx, 2), car_y_launch=round(cy, 2), car_x_dec=round(gx, 2), car_y_dec=round(gy, 2), car_v_dec=round(cs, 2),
                             sep_dec=round(math.hypot(bx - gx, by - gy), 2), dmin=round(dmin, 2), lead=int(c["lead"]), with_crossing=int(c["with_crossing"]), followers=int(c["followers"])))
with open(out, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows_out[0])); w.writeheader(); w.writerows(rows_out)
R = rows_out
print("N block | late runs | collided | ego_y at launch | ego v at launch | ego v at decision | ego_y at decision | sep at decision | car v at decision | dmin of avoided late runs")
for n in ns:
    for lo, hi in ((1, 30), (31, 60)):
        q = [r for r in R if r["n"] == n and lo <= r["rep"] <= hi and r["decision_s"] >= 2.4]
        if not q: continue
        m = lambda k, qq=q: np.mean([r[k] for r in qq])
        av = sorted(r["dmin"] for r in q if not r["lead"])
        print(f"{n} {lo:2d}-{hi:2d} | {len(q):2d} | {sum(r['lead'] > 0 for r in q):2d} | {m('ego_y_launch'):8.2f} | {m('ego_v_launch'):.3f} | {m('ego_v_dec'):.3f} | {m('ego_y_dec'):8.2f} | {m('sep_dec'):.2f} | {m('car_v_dec'):.2f} | {av}")
