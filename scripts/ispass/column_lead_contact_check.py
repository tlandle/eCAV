#!/usr/bin/env python3
"""Read-only check of the column records (Section VII-A, following vehicles, 640x480, 60 runs per length).

For every run of ispass_svx60_onboard_n{1,2,4,8} (atlas runs under sec5_run, cetus runs under sec5_run/cetus_mirror):
  recorded first-contact partner of the first vehicle (paper_ispass/column_ext60_pos.csv, column 'partner'),
  smallest centre distance between the first vehicle (column_trace.csv, index 0) and the crossing car
  (per_tick_age.csv, conflict_gt_x/y), the largest lateral displacement of the crossing car from its lane (y 127.7)
  while it is east of x -120, the length of the first vehicle's retained collision history and whether the crossing
  car (Tesla) is in it.

    python scripts/ispass/column_lead_contact_check.py <REPO>     (output of Dec 13: paper_ispass/column_lead_contact_dec13.txt)
"""
import ast, collections, csv, glob, json, math, os, sys

REPO = sys.argv[1]
ROOTS = [os.path.join(REPO, "sec5_run/experiment_results"), os.path.join(REPO, "sec5_run/cetus_mirror/experiment_results")]


def obj(x):
    if isinstance(x, str):
        try:
            return ast.literal_eval(x)
        except Exception:
            return {}
    return x or {}


def find(n, rep):
    for r in ROOTS:
        g = glob.glob(f"{r}/*/ispass_svx60_onboard_n{n}/**/run_{rep}/simulation_metrics.json", recursive=True)
        if g:
            return os.path.dirname(g[0])
    return None


P = collections.defaultdict(dict)
for p in csv.DictReader(open(os.path.join(REPO, "paper_ispass/column_ext60_pos.csv"))):
    P[(p["n"], p["rep"])][int(p["position"])] = p
rows = []
for (n, rep), v in sorted(P.items(), key=lambda k: (int(k[0][0]), int(k[0][1]))):
    rd = find(n, rep)
    if rd is None:
        print("raw run not found", n, rep)
        continue
    T = collections.defaultdict(dict)
    for row in csv.DictReader(open(os.path.join(rd, "evaluation_output", "column_trace.csv"))):
        if row["index"] in ("0", "1"):
            T[int(row["index"])][int(row["step"])] = (float(row["x"]), float(row["y"]), float(row["speed_mps"]), row["actor_id"])
    car = {}
    for r in csv.DictReader(open(os.path.join(rd, "evaluation_output", "per_tick_age.csv"))):
        if r["conflict_gt_x"]:
            car[int(r["tick"])] = (float(r["conflict_gt_x"]), float(r["conflict_gt_y"]))
    lead = T[0]
    com = sorted(t for t in lead if t in car)
    best = min(com, key=lambda t: math.hypot(lead[t][0] - car[t][0], lead[t][1] - car[t][1]))
    ms = math.hypot(lead[best][0] - car[best][0], lead[best][1] - car[best][1])
    dev = max(abs(car[t][1] - 127.7) for t in com if car[t][0] > -120)
    rear = None
    if 1 in T:
        rear = next((t for t in sorted(lead) if t in T[1] and math.hypot(lead[t][0] - T[1][t][0], lead[t][1] - T[1][t][1]) < 4.7), None)
    d = json.load(open(os.path.join(rd, "simulation_metrics.json")))
    hl, tes = 0, False
    for vv in d["vehicles"].values():
        if str(vv.get("actor_id")) == lead[best][3]:
            h = obj(obj(vv.get("safety")).get("collision_history")) or []
            hl = len(h)
            tes = any("tesla" in str(x.get("other_type_id")) for x in h)
    rows.append(dict(n=n, rep=rep, partner=v[1]["partner"] or "none", second=(2 in v and v[2]["collided"] == "1"), ms=ms, at=best,
                     lead_speed=lead[best][2], dev=dev, rear=rear, hl=hl, tes=tes))

print("recorded first-contact partner of the first vehicle | runs | min centre distance to the car | car displaced > 0.5 m | history of 30 entries | Tesla in history")
for part in ("none", "crossing", "column"):
    c = [r for r in rows if r["partner"] == part]
    print("%-9s %4d | %.2f to %.2f m | %3d (%.2f to %.2f m) | %3d | %3d" % (
        part, len(c), min(r["ms"] for r in c), max(r["ms"] for r in c), sum(r["dev"] > 0.5 for r in c),
        min(r["dev"] for r in c), max(r["dev"] for r in c), sum(r["hl"] == 30 for r in c), sum(r["tes"] for r in c)))
print("\nruns in which the second vehicle collides (13):")
for r in rows:
    if r["second"]:
        print("N=%s run %s: recorded partner of the first vehicle %-8s | closest to the car %.2f m at step %d (first vehicle at %.1f m/s) | "
              "car displaced %.1f m | second vehicle within 4.7 m of the first from step %s | history %d entries, Tesla in it: %s" % (
                  r["n"], r["rep"], r["partner"], r["ms"], r["at"], r["lead_speed"], r["dev"], r["rear"], r["hl"], r["tes"]))
for n in ("1", "2", "4", "8"):
    c = [r for r in rows if r["n"] == n]
    print("N=%s: first vehicle recorded with the crossing car %d | crossing car displaced > 0.5 m %d | of 60" % (
        n, sum(r["partner"] == "crossing" for r in c), sum(r["dev"] > 0.5 for r in c)))
