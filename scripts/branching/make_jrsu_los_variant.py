#!/usr/bin/env python3
"""Write a variant of the junction sites in which every branch locale's roadside sensor stands
L metres beside its conflict point instead of 10 m (RSU_LAT_M of build_sites.py).

Why: with the sensor 10 m beside the lane, the first lidar frame of the k2 branch sensors (Town01)
ends 7 m east of the sensor (locale_branch_5) or 4.6 m short of the road (locale_branch_6), and in
blocks branch_2r and branch_2m these sensors log no detection in any run. The variant keeps the
side of the road and the height (3 m) and shortens the lateral distance, so the sensor stands at
the road edge.

Base: scripts/branching_jrsu_ret (junction-centre approach sensor, KIN_SOURCE and RETAIN_PERIOD_S
options of the runner, both off by default). Output: scripts/branching_jrsu_los<L> with
  - branching_sites.json: "rsu" of every branch locale moved,
  - openscenario_1_branch_<site>.yaml: world_anchor and the sensor's spawn_position of every
    branch edge moved to the same point,
  - every other file of the base directory as a copy or the same symlink.
The script asserts that the yaml files differ from the base in those values only.

Run from the repo root: python scripts/branching/make_jrsu_los_variant.py 4
"""
import json
import math
import os
import shutil
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
L = float(sys.argv[1])
BASE = os.path.join(os.path.dirname(HERE), 'branching_jrsu_ret')
OUT = os.path.join(os.path.dirname(HERE), 'branching_jrsu_los%g' % L)


def set_xy(lines, start, xy):
    """Replace the first two '- value' items after line index start."""
    for k in range(2):
        s = lines[start + 1 + k]
        if not s.lstrip().startswith('- '):
            raise SystemExit(f'unexpected line {start + 2 + k}: {s!r}')
        lines[start + 1 + k] = f"{s[:len(s) - len(s.lstrip())]}- {xy[k]}\n"


def main():
    if os.path.exists(OUT):
        raise SystemExit(f'{OUT} exists')
    os.makedirs(OUT)
    sites = json.load(open(os.path.join(BASE, 'branching_sites.json')))
    for key, site in sites.items():
        new = {}
        for loc in site['locales']:
            if not loc['id'].startswith('locale_branch_'):
                continue
            c, r = loc['conflict_point'], loc['rsu']
            d = math.hypot(r[0] - c[0], r[1] - c[1])
            new[loc['id']] = [round(c[0] + (r[0] - c[0]) / d * L, 1), round(c[1] + (r[1] - c[1]) / d * L, 1)]
            print(f"{key} {loc['id']}: sensor {r} ({d:.1f} m from the conflict point) -> {new[loc['id']]}")
            loc['rsu'] = new[loc['id']]
        src = os.path.join(BASE, f'openscenario_1_branch_{key}.yaml')
        lines = open(src).readlines()
        anchors = [i for i, s in enumerate(lines) if s.strip() == 'world_anchor:']
        a = yaml.safe_load(open(src))
        edges = a['scenario']['edge_list']
        assert len(anchors) == len(edges), f'{key}: {len(anchors)} world_anchor lines for {len(edges)} edges'
        for n, e in enumerate(edges):
            lid = e['rsus'][0]['name'][len('rsu_'):]
            if lid not in new:
                continue
            i_name = next(i for i, s in enumerate(lines) if s.strip() == f'name: rsu_{lid}')
            i_spawn = next(i for i in range(i_name, i_name + 4) if lines[i].strip() == 'spawn_position:')
            set_xy(lines, anchors[n], new[lid])
            set_xy(lines, i_spawn, new[lid])
        dst = os.path.join(OUT, f'openscenario_1_branch_{key}.yaml')
        open(dst, 'w').writelines(lines)
        b = yaml.safe_load(open(dst))
        for ea, eb in zip(edges, b['scenario']['edge_list']):
            lid = ea['rsus'][0]['name'][len('rsu_'):]
            if lid in new:
                assert eb['world_anchor'][:2] == new[lid] and eb['rsus'][0]['spawn_position'][:2] == new[lid], (key, lid)
                eb['world_anchor'][:2] = ea['world_anchor'][:2]
                eb['rsus'][0]['spawn_position'][:2] = ea['rsus'][0]['spawn_position'][:2]
        assert a == b, f'{key}: variant differs beyond the branch sensors'
    json.dump(sites, open(os.path.join(OUT, 'branching_sites.json'), 'w'), indent=1)
    for f in sorted(os.listdir(BASE)):
        p, q = os.path.join(BASE, f), os.path.join(OUT, f)
        if os.path.lexists(q) or f == '__pycache__':
            continue
        if os.path.islink(p):
            os.symlink(os.readlink(p), q)
        else:
            shutil.copy2(p, q)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
