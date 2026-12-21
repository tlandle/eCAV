#!/usr/bin/env python3
"""Road-topology destination policy at the junction sites.

For each site, lists the exits (branch locales) that the lane graph reaches from
the actor's lane on the approach road. A policy that prepares the locales its
lane leads to prepares exactly these. Offline: carla.Map is built from the
town's OpenDRIVE file, no simulator connection.

Usage: junction_topology_exits.py SITES.json OPENDRIVE_DIR
"""
import json
import math
import sys

import carla


def inside(poly, x, y):
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def reach_of(wp, branches, max_steps=400):
    """Branch locales entered by following every successor of wp in 1 m steps."""
    reach, frontier, steps = set(), [wp], 0
    while frontier and steps < max_steps:
        steps += 1
        nxt = []
        for w in frontier:
            for n in w.next(1.0):
                loc = n.transform.location
                hit = None
                if not n.is_junction:
                    for l in branches:
                        if inside(l['polygon'], loc.x, loc.y):
                            hit = l['id']
                if hit:
                    reach.add((hit, n.road_id, n.lane_id))
                elif len(nxt) < 64:
                    nxt.append(n)
        frontier = nxt
    return reach


def main():
    sites = json.load(open(sys.argv[1]))
    root = sys.argv[2]
    for sid, s in sites.items():
        m = carla.Map(s['town'], open(f"{root}/{s['town']}.xodr").read())
        ap = next(l for l in s['locales'] if l['id'] == 'locale_approach')
        br = [l for l in s['locales'] if l['id'].startswith('locale_branch_')]
        mx, my = ap['mouth']
        road, lane = int(ap['road']), int(ap['npc_lane'])
        print(f"{sid} {s['town']} junction {s['junction']} approach road {road} actor lane {lane}")
        for sv in (1.0, 10.0, 20.0, 30.0, 60.0):
            p = m.get_waypoint_xodr(road, lane, sv)
            if p is None:
                continue
            loc = p.transform.location
            r = reach_of(p, br)
            print(f"   {math.hypot(loc.x - mx, loc.y - my):5.1f} m from the mouth: "
                  f"{len(set(x[0] for x in r))} of {len(br)} exits reachable "
                  f"{sorted(x[0].replace('locale_', '') for x in set((y[0],) for y in r))}")


if __name__ == '__main__':
    main()
