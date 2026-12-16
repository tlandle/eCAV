import json, sys
D = sys.argv[1]
NAMES = {"dnj_gt_all": "ground truth, unrestricted", "dnj_gt_vis": "ground truth in sensor view", "dnj_onboard": "camera and LiDAR",
         "dnja_onboard": "camera and LiDAR, idealized sharing", "dnjta_onboard": "camera and LiDAR, timed sharing",
         "dnjca_onboard": "timed sharing, execution time and occupancy only", "dnjr_onboard": "timed sharing, radio tables only"}
for n in (8, 16):
    cells = {}
    for f in (f"dnj_n{n}.json", f"dnjta_n{n}.json", f"dnjca_n{n}.json", f"dnjr_n{n}.json"):
        cells.update(json.load(open(f"{D}/{f}")))
    print(f"== {n} vehicles")
    print(f"{'arm':50s} runs | cars launched hit | runs with car hit | veh: car col any | runs any contact | runs col contact | through junction | hard brake ticks/run")
    for tag, runs in cells.items():
        key = tag.replace("ispass_", "").replace(f"_n{n}", "")
        R = list(runs.values())
        veh = sum(r["vehicles"] for r in R)
        cars = sum(r["cars"] for r in R); la = sum(r["launched"] for r in R); hit = sum(r["car_contacts"] for r in R)
        vc = sum(len(r["contact_with_car"]) for r in R); vcol = sum(len(r["contact_with_column"]) for r in R); va = sum(len(r["contact_any"]) for r in R)
        rc = sum(1 for r in R if r["car_contacts"] > 0); ra = sum(1 for r in R if r["contact_any"]); rcol = sum(1 for r in R if r["contact_with_column"])
        ps = sum(r["passed"] for r in R); hb = sum(r["hard_brake_ticks"] for r in R) / len(R)
        ticks = sorted({r["ticks"] for r in R})
        print(f"{NAMES.get(key, key):50s} {len(R):4d} | {cars:4d} {la:8d} {hit:3d} | {rc:17d} | {vc:8d} {vcol:3d} {va:3d} | {ra:16d} | {rcol:16d} | {ps:4d}/{veh:<4d} {100*ps/veh:3.0f}% | {hb:8.0f}  ticks {ticks}")
