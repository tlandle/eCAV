#!/usr/bin/env python3
"""Generate the scale_town06 distributed scale scenario for N ego vehicles.

Writes, for one configuration (the files are overwritten, one configuration at a time):
    ecav/scenario_testing/config_yaml/scale_town06.yaml
    ecav/scenario_testing/scenarios/scenario_scale_town06.xml
The scenario class (scenarios/scenario_scale_town06.py) and the runner
(ecav/scenario_testing/scale_town06.py) are fixed files and read N from these two.

N ego vehicles are placed at rest on the straight carriageways of Town06, one slot every
--spacing metres along each driving lane, nearest slots to --centre first, so a small N is
one platoon block under the roadside units and a large N fills the map. Each ego follows
its lane to a destination --route-len metres ahead with the planner's car following.
Slots come from the OpenDRIVE file, so no CARLA server is needed.

Layouts:
    --layout dense     slots nearest to --centre first: one block whose local density does not
                       depend on N (the worst case: every vehicle is in range of most others)
    --layout spread    N slots taken evenly over every usable slot of the map, so the local
                       density grows with N only as the map fills. RSUs are placed so that
                       every vehicle is within --rsu-radius of one (--rsus is then a cap, 0 for none).
Range gates (both layouts, both execution modes, written into the YAML):
    --sense-range M    ground-truth object list of a vehicle without sensors is limited to M metres
                       (default: the vehicle lidar range of the base YAML). 0 keeps every vehicle.
    --recipient-range M  the edge sends a vehicle the forecasts within M metres (default 150:
                       the 54 m planned path plus two vehicles closing at the speed limit over
                       the 3 s forecast, with margin). 0 sends every forecast to every vehicle.

Variants:
    --perception off   exact-state edge manager (oracle), no sensors on vehicles or RSUs,
                       clients run without --apply_ml: planning and orchestration cost only
    --perception on    camera and lidar on every vehicle and RSU, late fusion edge manager,
                       clients run with --apply_ml

    python scripts/ispass/gen_scale_town06.py -n 32 --rsus 2 --perception off
    python scripts/ispass/gen_scale_town06.py -n 8 --perception on --carla-host 10.0.0.4
"""
import argparse
import copy
import glob
import math
import os
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CFG = ROOT / "ecav/scenario_testing/config_yaml"
SCN = ROOT / "ecav/scenario_testing/scenarios"
BASE_YAML = CFG / "scale_town06_base.yaml"   # Town06 base: vehicle, RSU, edge and controller blocks
NAME = "scale_town06"
EGO_MODEL = "vehicle.lincoln.mkz_2017"


def find_xodr(arg):
    if arg:
        return arg
    cands = [os.path.expanduser("~/carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town06.xodr"),
             "/opt/carla-simulator/CarlaUE4/Content/Carla/Maps/OpenDrive/Town06.xodr"]
    cands += glob.glob(os.path.expanduser("~/carla*/CarlaUE4/Content/Carla/Maps/OpenDrive/Town06.xodr"))
    for c in cands:
        if os.path.isfile(c):
            return c
    sys.exit("Town06.xodr not found; pass --xodr")


def slots(xodr, spacing, route_len, min_seg, centre, min_route):
    """Spawn slots (x, y, z, yaw, dest_xyz) on straight non-junction driving lanes, nearest to centre first."""
    import carla
    cmap = carla.Map("Town06", open(xodr).read())
    lanes = {}
    for w in cmap.generate_waypoints(2.0):
        if w.lane_type == carla.LaneType.Driving and not w.is_junction:
            lanes.setdefault((w.road_id, w.lane_id), []).append(w)
    out = []
    for (road, lane), wps in lanes.items():
        wps.sort(key=lambda w: w.s)
        if lane > 0:              # positive lanes run against s
            wps = wps[::-1]
        a, b = wps[0].transform, wps[-1].transform
        length = abs(wps[-1].s - wps[0].s)
        dyaw = abs((b.rotation.yaw - a.rotation.yaw + 180) % 360 - 180)
        if length < min_seg or dyaw > 3.0:
            continue
        # leave 8 m at the segment start and 25 m before the junction at its end
        d = 8.0
        while d <= length - 25.0:
            w = wps[min(int(round(d / 2.0)), len(wps) - 1)]
            dest = w
            yaw0 = w.transform.rotation.yaw
            gone = 0.0
            while gone < route_len:   # straight on only: stop where no successor keeps the heading
                nxt = dest.next(5.0)
                if not nxt:
                    break
                best = min(nxt, key=lambda n: abs((n.transform.rotation.yaw - yaw0 + 180) % 360 - 180))
                if abs((best.transform.rotation.yaw - yaw0 + 180) % 360 - 180) > 2.0:
                    break
                dest = best
                gone += 5.0
            if gone < min_route:      # a lane that leaves the carriageway soon: not a slot
                d += spacing
                continue
            t = w.transform
            dl = dest.transform.location
            out.append(dict(x=t.location.x, y=t.location.y, z=t.location.z + 0.5, yaw=t.rotation.yaw,
                            dest=[round(dl.x, 2), round(dl.y, 2), round(dl.z + 0.5, 2)],
                            road=road, lane=lane, s=round(d, 1), route=gone))
            d += spacing
    # Row-major fill outward from the centre: rows (same road and s) nearest first.
    out = _drop_overlaps(out)
    out.sort(key=lambda p: (round(math.hypot(p["x"] - centre[0], p["y"] - centre[1]) / spacing), p["road"], p["s"], p["lane"]))
    return out


def _drop_overlaps(sl, along=7.0, across=2.5):
    """Remove a slot whose car would overlap an earlier slot's car: lanes of different roads
    overlap where roads join, and CARLA refuses the second spawn (seen at 256 vehicles). Two
    slots conflict when they are closer than `along` metres along the first one's heading and
    `across` metres across it. Slots are visited in (road, s, lane) order, so the result does
    not depend on N."""
    kept = []
    grid = {}
    for p in sorted(sl, key=lambda q: (q["road"], q["s"], q["lane"])):
        c, s_ = math.cos(math.radians(p["yaw"])), math.sin(math.radians(p["yaw"]))
        gx, gy = int(p["x"] // 10), int(p["y"] // 10)
        clash = False
        for q in (q for i in (-1, 0, 1) for j in (-1, 0, 1) for q in grid.get((gx + i, gy + j), [])):
            dx, dy = q["x"] - p["x"], q["y"] - p["y"]
            if abs(dx * c + dy * s_) < along and abs(-dx * s_ + dy * c) < across:
                clash = True
                break
        if not clash:
            kept.append(p)
            grid.setdefault((gx, gy), []).append(p)
    return kept


def split_groups(sl, k):
    """Split the slots into k compact groups of near-equal size: cut the longer side of the bounding box."""
    if k <= 1:
        return [sl]
    xs, ys = [p["x"] for p in sl], [p["y"] for p in sl]
    axis = "x" if max(xs) - min(xs) >= max(ys) - min(ys) else "y"
    order = sorted(sl, key=lambda p: (p[axis], p["x"], p["y"]))
    cut = round(len(sl) * (k // 2) / k)
    return split_groups(order[:cut], k // 2) + split_groups(order[cut:], k - k // 2)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", "--num-egos", type=int, required=True)
    ap.add_argument("--rsus", type=int, default=2)
    ap.add_argument("--perception", choices=["on", "off"], default="off")
    ap.add_argument("--manager-type", default=None, help="edge manager type (default: oracle without perception, late_fusion with)")
    ap.add_argument("--speed-kmh", type=int, default=40)
    ap.add_argument("--spacing", type=float, default=12.0, help="metres between slots along a lane")
    ap.add_argument("--route-len", type=float, default=250.0)
    ap.add_argument("--min-route", type=float, default=150.0, help="shortest straight route ahead of a slot, metres")
    ap.add_argument("--min-seg", type=float, default=80.0, help="shortest lane segment used, metres")
    ap.add_argument("--centre", type=float, nargs=2, default=[350.0, 145.0])
    ap.add_argument("--layout", choices=["dense", "spread"], default="dense")
    ap.add_argument("--rsu-radius", type=float, default=100.0, help="spread layout: every vehicle within this distance of an RSU")
    ap.add_argument("--sense-range", type=float, default=None, help="metres; default the base YAML's vehicle lidar range; 0 unlimited")
    ap.add_argument("--recipient-range", type=float, default=150.0, help="metres; 0 unlimited")
    ap.add_argument("--edge-size", type=int, default=None,
                    help="largest number of vehicles one edge owns. The vehicles are split into ceil(N / size) compact "
                         "groups of near-equal size (the longer side of a group's bounding box is cut until the count is "
                         "reached), one edge process per group, and every RSU joins the edge whose vehicles are nearest. "
                         "Unset: one edge and the vehicle order of earlier runs")
    ap.add_argument("--one-edge", action="store_true",
                    help="with --edge-size: keep the vehicle and RSU order of the groups and attach all of them to one "
                         "edge, for comparing one edge against several on the same vehicle indices")
    ap.add_argument("--exact-localization", action="store_true",
                    help="vehicles localize from the simulator's transform (no GNSS and no noise): for comparing two deployments")
    ap.add_argument("--carla-host", default="localhost", help="CARLA host as the clients reach it (scenario_runner.host, world.client_host)")
    ap.add_argument("--carla-port", type=int, default=2000)
    ap.add_argument("--xodr", default=None)
    ap.add_argument("--timeout", type=int, default=1800, help="scenario_runner watchdog, seconds without a tick")
    ap.add_argument("--edge-kv", nargs="*", default=[], metavar="KEY=VALUE",
                    help="keys written into every edge block, e.g. latency_distribution=fixed use_ns3_lut=true lut_dl=true "
                         "compute_delay=measured service_occupancy=on (network table, measured compute delay and service "
                         "occupancy of the edge service; without them the base file's keys apply)")
    a = ap.parse_args(argv)
    N, R = a.num_egos, a.rsus
    percep = a.perception == "on"

    xodr = find_xodr(a.xodr)
    # the last rule (8 m spacing, 40 m segments, 50 m routes) holds 1,069 vehicles on Town06; the rules before it 700
    for spacing, min_route, min_seg in ((a.spacing, a.min_route, a.min_seg), (10.0, 120.0, a.min_seg),
                                        (9.0, 100.0, a.min_seg), (8.0, 50.0, min(a.min_seg, 40.0))):
        sl = slots(xodr, spacing, a.route_len, min_seg, a.centre, min_route)
        if len(sl) >= N:
            break
    else:
        sys.exit(f"only {len(sl)} slots on Town06 at {spacing:g} m spacing; N is too large for this map")
    a.spacing = spacing
    if a.layout == "spread":
        # even stride over the slots in road order (road, s, lane), so the fleet covers the map
        order = sorted(sl, key=lambda p: (p["road"], p["s"], p["lane"]))
        sl = [order[int(i * len(order) / N)] for i in range(N)]
    else:
        sl = sl[:N]
    groups = [sl]
    if a.edge_size is not None:
        if a.edge_size < 1:
            sys.exit("--edge-size must be at least 1")
        # Global vehicle indices are contiguous per edge (sim_api.compute_edge_mappings), and client k
        # drives ego hero<k>, so the slots are ordered by group before the XML and the YAML are written.
        groups = split_groups(sl, math.ceil(N / a.edge_size))
        sl = [p for grp in groups for p in grp]
    bounds = [0]
    for grp in groups:
        bounds.append(bounds[-1] + len(grp))
    if a.one_edge:
        bounds = [0, N]
    K = len(bounds) - 1

    # ---- scenario XML: one ego entry per vehicle, role names hero, hero1, hero2, ...
    lines = ['<?xml version="1.0"?>', "<scenarios>",
             f"    <!-- Generated by scripts/ispass/gen_scale_town06.py: {N} egos, {R} RSUs, perception {a.perception}. -->",
             '    <scenario name="Scenario_ScaleTown06" type="Scenario_ScaleTown06" town="Town06">']
    for k, p in enumerate(sl):
        role = "hero" if k == 0 else f"hero{k}"
        lines.append(f'        <ego_vehicle x="{p["x"]:.2f}" y="{p["y"]:.2f}" z="{p["z"]:.2f}" yaw="{p["yaw"]:.2f}" '
                     f'model="{EGO_MODEL}" rolename="{role}" />')
    lines += ['        <weather cloudiness="10" precipitation="0" precipitation_deposits="0" wind_intensity="0" '
              'sun_azimuth_angle="0" sun_altitude_angle="75" fog_density="0" />', "    </scenario>", "</scenarios>", ""]
    (SCN / "scenario_scale_town06.xml").write_text("\n".join(lines))

    # ---- YAML from the Town06 base
    d = yaml.safe_load(BASE_YAML.read_text())
    d["description"] = (f"Scale scenario on Town06, generated by scripts/ispass/gen_scale_town06.py: {N} ego vehicles "
                        f"at {a.spacing:g} m spacing on the straight carriageways, {R} RSUs, {'one edge' if K == 1 else f'{K} edges'}, perception {a.perception}. "
                        "Every ego is its own client process in distributed mode.")
    d["scenario_name"] = NAME
    d["perception_active"] = percep
    d["ego_vehicle_max_speed"] = a.speed_kmh
    d["world"]["client_host"] = a.carla_host
    d["world"]["client_port"] = a.carla_port
    sr = d["scenario_runner"]
    sr.update(scenario="Scenario_ScaleTown06", num_actors=N,
              configFile="ecav/scenario_testing/scenarios/scenario_scale_town06.xml",
              additionalScenario="ecav/scenario_testing/scenarios/scenario_scale_town06.py",
              host=a.carla_host, port=a.carla_port, timeout=a.timeout,
              openscenarioparams=[f"ego_vehicle_max_speed={a.speed_kmh}"])
    edge = d["scenario"]["edge_list"][0]
    for key in ("per_tick_age_log", "closing_speed_mps"):
        edge.pop(key, None)
    edge["manager_type"] = a.manager_type or ("late_fusion" if percep else "oracle")
    edge["max_capacity"] = max(N, 10)
    edge["latency"] = 0.0
    for kv in a.edge_kv:
        key, _, val = kv.partition("=")
        if not key or not _:
            sys.exit(f"--edge-kv expects KEY=VALUE, got {kv!r}")
        low = val.lower()
        if low in ("true", "false"):
            val = low == "true"
        else:
            for cast in (int, float):
                try:
                    val = cast(val); break
                except ValueError:
                    pass
        edge[key] = val
    d["edge_base"]["max_capacity"] = max(N, 10)

    def set_perception(sensing):
        s = copy.deepcopy(sensing)
        s["perception"]["activate"] = percep
        s["perception"]["camera"]["visualize"] = 0
        s["perception"]["lidar"]["visualize"] = False
        return s

    vt = edge["vehicles"][0]
    v_sensing = set_perception(vt["sensing"])
    if a.exact_localization:
        v_sensing["localization"]["activate"] = False
    sense = a.sense_range if a.sense_range is not None else float(vt["sensing"]["perception"]["lidar"].get("range", 50))
    if sense > 0:
        v_sensing["perception"]["deactivate_range_m"] = sense
    if a.recipient_range > 0:
        edge["recipient_range_m"] = a.recipient_range
    v_behavior = copy.deepcopy(vt["behavior"])
    v_behavior.update(max_speed=a.speed_kmh, speed_lim_dist=3, overtake_allowed=False, start_hold_ticks=0)
    v_behavior["local_planner"].update(buffer_size=12, waypoint_update_freq=9)
    v_controller = copy.deepcopy(vt["controller"])
    v_controller["args"]["max_brake"] = 1.0
    vehicles = []
    for k, p in enumerate(sl):
        v = {key: val for key, val in vt.items() if key not in ("sensing", "behavior", "controller", "name", "destination")}
        v.update(sensing=v_sensing, behavior=v_behavior, controller=v_controller, name=f"cav{k + 1}", destination=p["dest"])
        vehicles.append(v)             # shared sub-objects are written once and referenced by YAML aliases

    rt = edge["rsus"][0]
    r_sensing = set_perception(rt["sensing"])
    if a.layout == "spread":
        # greedy cover: a vehicle farther than --rsu-radius from every RSU gets one at the roadside
        # next to it (10 m to the right of its lane); --rsus caps the count
        rsu_pos = []
        for p in sl:
            if len(rsu_pos) >= R:
                break
            if all(math.hypot(p["x"] - q[0], p["y"] - q[1]) > a.rsu_radius for q in rsu_pos):
                yaw = math.radians(p["yaw"])
                rsu_pos.append([round(p["x"] - 10.0 * math.sin(yaw), 1), round(p["y"] + 10.0 * math.cos(yaw), 1), 7.0])
        R = len(rsu_pos)
    else:
        rsu_pos = [[float(a.centre[0] - 47.5 * (R - 1) + 95.0 * j), 155.0, 7.0] for j in range(R)]
    # RSU indices are contiguous per edge as well: every RSU joins the group with the nearest vehicle
    rsu_group = [min(range(len(groups)), key=lambda k: min(math.hypot(p["x"] - q[0], p["y"] - q[1]) for p in groups[k]))
                 for q in rsu_pos]
    rsu_pos = [q for _, q in sorted(zip(rsu_group, rsu_pos), key=lambda t: t[0])]
    rsu_group.sort()
    rsus = []
    for j in range(R):
        r = {key: val for key, val in rt.items() if key not in ("sensing", "name", "spawn_position", "id")}
        r.update(sensing=r_sensing, name=f"rsu{j + 1}", id=-(j + 1), spawn_position=rsu_pos[j])
        rsus.append(r)
    # ---- edges: edge k holds vehicles bounds[k]..bounds[k+1]-1 and the RSUs of its group
    rsu_bounds = [0, R] if K == 1 else [sum(1 for k in rsu_group if k < e) for e in range(K)] + [R]
    edges = []
    for k in range(K):
        own = {"vehicles": vehicles[bounds[k]:bounds[k + 1]], "rsus": rsus[rsu_bounds[k]:rsu_bounds[k + 1]]}
        e = {key: own.get(key, val) for key, val in edge.items()}      # key order of the base block
        e["max_capacity"] = max(len(e["vehicles"]), 10)
        edges.append(e)
    d["scenario"]["edge_list"] = edges

    (CFG / f"{NAME}.yaml").write_text(
        f"# Generated by scripts/ispass/gen_scale_town06.py -n {N} --rsus {R} --perception {a.perception}; do not edit.\n"
        + yaml.dump(d, sort_keys=False, default_flow_style=None, width=120))
    xs = [p["x"] for p in sl]; ys = [p["y"] for p in sl]
    def within(r):
        return sum(sum(1 for q in sl if q is not p and math.hypot(p["x"] - q["x"], p["y"] - q["y"]) <= r) for p in sl) / max(N, 1)
    zone = [sum(1 for p in sl if math.hypot(p["x"] - q[0], p["y"] - q[1]) <= a.rsu_radius) for q in rsu_pos]
    print(f"RSUS={R}")
    print(f"EDGES={K}")
    print("EDGE_BOUNDS=" + ",".join(str(b) for b in bounds))
    print("EDGE_RSU_BOUNDS=" + ",".join(str(b) for b in rsu_bounds))
    print(f"layout {a.layout}: mean vehicles within {sense:g} m of a vehicle {within(sense if sense > 0 else 1e9):.1f}, "
          f"within {a.recipient_range:g} m {within(a.recipient_range if a.recipient_range > 0 else 1e9):.1f}; "
          f"vehicles within {a.rsu_radius:g} m of an RSU: mean {sum(zone) / max(len(zone), 1):.1f}, max {max(zone) if zone else 0}")
    print(f"scale_town06: {N} egos on {len({(p['road'], p['lane']) for p in sl})} lanes, x {min(xs):.0f}..{max(xs):.0f}, "
          f"y {min(ys):.0f}..{max(ys):.0f}; {R} RSUs; perception {a.perception}; manager {edge['manager_type']}; "
          f"shortest route {min(p['route'] for p in sl):.0f} m; CARLA {a.carla_host}:{a.carla_port}")


if __name__ == "__main__":
    main()
