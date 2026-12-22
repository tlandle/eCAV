#!/usr/bin/env python3
"""Attribute the collision warnings of a junction run.

[RUNROW] episodes= sums the collision-sensor history of every CAV at every edge,
so it does not say which CAV collided, with what, or when relative to the
crossing. This lander dates each vehicle_manager "Collision" warning by the last
tick marker written before it, and takes the planner's last [PRED COLLISION] line
before the warning for the partner (CARLA id, position) and the CAV position.

Per run: first collision tick, crossing tick, the partner's model (from [EVAL]
track rows), whether the partner is the handed-off road user, and the locale that
contains the colliding CAV. Summary: per site and exit, the collision class by arm.

Usage: junction_collision_attrib.py --sites SITES.json --out OUT.csv DIR [DIR ...]
"""
import argparse, csv, glob, json, os, re
from collections import defaultdict

NAME = re.compile(r"br_(k\d+)_([a-z0-9]+)_s(\d+)\.log$")
TICK = re.compile(r"\[(?:AGEROW|DUALROW|EVAL|TRACKER DBG|CONFROW|NPCROW|ENTERROW)\] tick=(\d+)")
PRED = re.compile(r"\[PRED COLLISION\] carla_id=(-?\d+) track_id=(-?\d+) TTC=([\d.]+)s dist=([\d.]+)m "
                  r"obs_speed=([\d.]+) m/s obs_pos=\(([-\d.]+),([-\d.]+)\) ego_pos=\(([-\d.]+),([-\d.]+)\)")
EVALT = re.compile(r"\[EVAL\] tick=\d+ .*-> (\S+) \(CARLA ID (\d+)\)")
GHOST = re.compile(r"\[POTENTIAL GHOST\] carla_id=(-?\d+) track_id=-?\d+ dist_to_ego=([\d.]+)m "
                   r"start=\(([-\d.]+),([-\d.]+)\) ego=\(([-\d.]+),([-\d.]+)\)")
NPC = re.compile(r"\[NPCROW\] tick=(\d+) npc=(\d+) x=([-\d.]+) y=([-\d.]+)")
KV = re.compile(r"(\w+)=(\S+)")
GHOST_M = 8.0  # road user within this distance of the CAV counts as the collision partner
WINDOW = 20   # ticks between a collision warning and the planner line that names its partner
GHOST_POS_M = 4.0  # a close-obstacle line without an id is the road user's when its track is this near the road user
GHOST_AGE = 5      # and the road user's logged position is at most this many ticks old ([NPCROW] every 5 ticks)


def inside(poly, x, y):
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def locale_of(site, x, y):
    # branch polygons first: the approach polygon overlaps the branch mouths
    for l in sorted(site["locales"], key=lambda l: l["id"] == "locale_approach"):
        if inside(l["polygon"], x, y):
            return l["id"]
    return "none"


def parse(path, site):
    tick, npc, last_npc, model, pred = -1, None, None, {}, None
    cols, ready, pend, ghosts = [], {}, [], []
    for line in open(path, errors="ignore"):
        m = TICK.search(line)
        if m:
            tick = int(m.group(1))
        if "[NPCROW]" in line:
            m = NPC.search(line)
            if m:
                npc, last_npc = int(m.group(2)), (int(m.group(1)), float(m.group(3)), float(m.group(4)))
        elif "[EVAL]" in line:
            m = EVALT.search(line)
            if m:
                model[int(m.group(2))] = m.group(1)
        elif "[PRED COLLISION]" in line:
            m = PRED.search(line)
            if m:
                pred = (tick, int(m.group(1)), float(m.group(5)), float(m.group(6)), float(m.group(7)),
                        float(m.group(8)), float(m.group(9)))
                # a warning written before the planner's first conflict line takes the
                # next one, when it follows within WINDOW ticks
                for i in pend:
                    t, q = cols[i]
                    if (q is None or t - q[0] > WINDOW) and tick - t <= WINDOW:
                        cols[i] = (t, pred)
                pend = []
        elif "[POTENTIAL GHOST]" in line:
            # the planner's close-obstacle line: road user within reach of the CAV
            m = GHOST.search(line)
            # under real perception the track of the road user carries no id (carla_id -1):
            # such a line counts when its track lies at the road user's last logged position
            same = m is not None and npc is not None and (
                int(m.group(1)) == npc or (
                    int(m.group(1)) == -1 and last_npc is not None and 0 <= tick - last_npc[0] <= GHOST_AGE
                    and ((float(m.group(3)) - last_npc[1]) ** 2 + (float(m.group(4)) - last_npc[2]) ** 2) ** 0.5 <= GHOST_POS_M))
            if same:
                ghosts.append((tick, float(m.group(2)), float(m.group(5)), float(m.group(6))))
        elif "vehicle_manager" in line and line.rstrip().endswith("Collision"):
            cols.append((tick, pred))
            pend.append(len(cols) - 1)
        elif "[READYROW]" in line:
            ready = dict(KV.findall(line.split("[READYROW]", 1)[1]))
    return tick, npc, last_npc, model, cols, ready, ghosts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+"); ap.add_argument("--out", required=True)
    ap.add_argument("--sites", required=True)
    a = ap.parse_args()
    sites = json.load(open(a.sites)); rows = []
    for d in a.dirs:
        for f in sorted(glob.glob(os.path.join(d, "br_*.log"))):
            m = NAME.search(f)
            if not m:
                continue
            sid, arm, seed = m.group(1), m.group(2), int(m.group(3))
            last_tick, npc, last_npc, model, cols, rd, ghosts = parse(f, sites[sid])
            ct = rd.get("crossing_tick", "-1"); ct = int(ct) if ct.lstrip("-").isdigit() else -1
            row = {"dir": os.path.basename(d.rstrip("/")), "site": sid, "arm": arm, "seed": seed,
                   "taken": rd.get("taken"), "ready": rd.get("ready"), "lead_s": rd.get("lead_s"),
                   "crossing_tick": ct, "last_tick": last_tick, "collision_warnings": len(cols),
                   "warnings_before_crossing": sum(1 for t, _ in cols if ct >= 0 and t < ct),
                   "first_collision_tick": "", "first_minus_crossing_ticks": "", "partner_carla_id": "",
                   "partner_model": "", "partner_speed": "", "partner_is_actor": "", "cav_locale": "",
                   "cav_in_taken_branch": "", "actor_collision_tick": "", "attributed_by": "",
                   "class": "none"}
            if cols:
                t0, p = cols[0]
                row["first_collision_tick"] = t0
                row["first_minus_crossing_ticks"] = (t0 - ct) if ct >= 0 else ""
                # a warning counts for the road user when the planner's last conflict
                # before it names the road user, or an unresolved track at the road
                # user's last logged position (records imported by handoff carry no id)
                actor_t = None
                for t, q in cols:
                    if q is None or abs(t - q[0]) > WINDOW:
                        continue
                    near = last_npc is not None and abs(t - last_npc[0]) <= 40 and \
                        ((q[3] - last_npc[1]) ** 2 + (q[4] - last_npc[2]) ** 2) ** 0.5 <= 12.0
                    if q[1] == npc or (q[1] == -1 and near):
                        actor_t = t; break
                # no planner conflict line: the road user within GHOST_M of the CAV in
                # the planner's close-obstacle lines around the first warning
                gh = [g for g in ghosts if abs(g[0] - t0) <= WINDOW and g[1] <= GHOST_M]
                if actor_t is None and gh:
                    g0 = min(gh, key=lambda g: abs(g[0] - t0))
                    actor_t = t0
                    p = (g0[0], npc, float("nan"), float("nan"), float("nan"), g0[2], g0[3])
                    row["attributed_by"] = "close_obstacle_line"
                row["actor_collision_tick"] = actor_t if actor_t is not None else ""
                if p is not None and abs(t0 - p[0]) > WINDOW:
                    p = None
                if p is not None:
                    row["partner_carla_id"] = p[1]; row["partner_model"] = model.get(p[1], "")
                    row["attributed_by"] = row["attributed_by"] or "planner_conflict_line"
                    row["partner_speed"] = p[2]
                    row["partner_is_actor"] = int(actor_t == t0)
                    loc = locale_of(sites[sid], p[5], p[6]); row["cav_locale"] = loc
                    row["cav_in_taken_branch"] = int(loc == rd.get("taken"))
                if actor_t is not None and actor_t == t0:
                    row["class"] = "road_user_first"
                elif actor_t is not None:
                    row["class"] = "other_first_then_road_user"
                elif p is None:
                    row["class"] = "unattributed"
                elif ct >= 0 and t0 < ct:
                    row["class"] = "other_before_crossing"
                else:
                    row["class"] = "other_after_crossing"
            rows.append(row)
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(f"{len(rows)} runs -> {a.out}")
    g = defaultdict(lambda: defaultdict(lambda: defaultdict(int)))
    det = defaultdict(list)
    for r in rows:
        g[(r["site"], r["taken"] or "no_readyrow")][r["arm"]][r["class"]] += 1
        if r["class"] != "none":
            det[(r["site"], r["taken"] or "no_readyrow")].append((r["first_minus_crossing_ticks"], r["partner_model"] or str(r["partner_carla_id"]),
                                                 r["cav_locale"]))
    print("\nsite exit: arm class counts | first collision minus crossing (ticks), partner, CAV locale")
    for k in sorted(g):
        print(f"  {k[0]} {k[1]}")
        for arm in sorted(g[k]):
            print("     %-10s %s" % (arm, " ".join(f"{c}={n}" for c, n in sorted(g[k][arm].items()))))
        d = det[k]
        if d:
            dt = sorted(x[0] for x in d if x[0] != "")
            print("     first-minus-crossing ticks min/med/max:", dt[0] if dt else "", dt[len(dt) // 2] if dt else "", dt[-1] if dt else "",
                  "| partners:", dict((p, sum(1 for x in d if x[1] == p)) for p in set(x[1] for x in d)),
                  "| CAV locale:", dict((p, sum(1 for x in d if x[2] == p)) for p in set(x[2] for x in d)))


if __name__ == "__main__":
    main()
