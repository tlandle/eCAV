#!/usr/bin/env python3
"""Write a variant of the junction sites in which every roadside sensor (the approach edge's junction
sensor and every branch sensor) is spawned at height Z instead of 3.0 m.

Why: the detector computes each sensor's features in the sensor's own frame with the configured
cav_lidar_range and no height normalisation (worldfusion_perception_manager.py). The Multi-V2X
roadside point clouds it was trained on have the ground 4.3 m below the sensor; with the junction
sensors at 3.0 m the ground lies at -3.0 m and a vehicle 1.3 m higher in the sensor frame than in
training. Detector scores for the actor in the junction blocks are 0.20 to 0.45.

Base: any junction variant directory (default scripts/branching_jrsu_ret). Output:
scripts/<base>_z<Z without the dot>, for example scripts/branching_jrsu_ret_z43, with
  - openscenario_1_branch_<site>.yaml: third value of every roadside sensor's spawn_position set to Z,
  - every other file of the base directory as a copy or the same symlink (the sites JSON holds the
    sensors' x and y only).
The script asserts that the yaml files differ from the base in those values only. The lidar profile
(64 rings, 0 to -40 degrees) is unchanged, so the radius on the ground the lidar does not reach
grows from 3.6 m to Z / tan(40 degrees) (5.1 m at 4.3 m).

Run from the repo root: python scripts/branching/make_jrsu_z_variant.py 4.3 [branching_jrsu_ret]

Optional third argument ONLY: change only the sensors whose name contains it, for example
`make_jrsu_z_variant.py 4.3 branching_jrsu_los4 approach` raises the three approach sensors
(rsu_locale_approach) and leaves the branch sensors at their height. Output then
scripts/<base>_z<ONLY><Z without the dot>, here scripts/branching_jrsu_los4_zapproach43.
"""
import os
import shutil
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
Z = float(sys.argv[1])
BASE_NAME = sys.argv[2] if len(sys.argv) > 2 else 'branching_jrsu_ret'
BASE = os.path.join(os.path.dirname(HERE), BASE_NAME)
ONLY = sys.argv[3] if len(sys.argv) > 3 else ''
OUT = os.path.join(os.path.dirname(HERE), '%s_z%s%s' % (BASE_NAME, ONLY, ('%g' % Z).replace('.', '')))


def main():
    if os.path.exists(OUT):
        raise SystemExit(f'{OUT} exists')
    os.makedirs(OUT)
    for key in ('k2', 'k3', 'k4'):
        src = os.path.join(BASE, f'openscenario_1_branch_{key}.yaml')
        lines = open(src).readlines()
        a = yaml.safe_load(open(src))
        n = 0
        for i, s in enumerate(lines):
            if not s.strip().startswith('name: rsu_') or ONLY not in s:
                continue
            i_spawn = next(j for j in range(i, i + 4) if lines[j].strip() == 'spawn_position:')
            z = lines[i_spawn + 3]
            if not z.lstrip().startswith('- '):
                raise SystemExit(f'{key}: unexpected line {i_spawn + 4}: {z!r}')
            print(f"{key} {s.strip()[len('name: '):]}: height {z.strip()[2:]} -> {Z}")
            lines[i_spawn + 3] = f"{z[:len(z) - len(z.lstrip())]}- {Z}\n"
            n += 1
        dst = os.path.join(OUT, f'openscenario_1_branch_{key}.yaml')
        open(dst, 'w').writelines(lines)
        b = yaml.safe_load(open(dst))
        ea, eb = a['scenario']['edge_list'], b['scenario']['edge_list']
        assert n == sum(1 for e in ea for r in e['rsus'] if ONLY in r['name']), f'{key}: {n} sensors changed'
        for x, y in zip(ea, eb):
            for ra, rb in zip(x['rsus'], y['rsus']):
                if ONLY not in rb['name']:
                    continue
                assert rb['spawn_position'][2] == Z, (key, rb['name'])
                rb['spawn_position'][2] = ra['spawn_position'][2]
        assert a == b, f'{key}: variant differs beyond the sensor heights'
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
