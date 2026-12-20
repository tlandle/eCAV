#!/usr/bin/env python3
"""Write the junction-sensor variant of the branching sites to scripts/branching_jrsu/.

The September sites place the approach locale's RSU 30 m before the junction
mouth. With the detector as deployed the approach edge stops observing the
scripted actor at about 32 to 46 m range, which is at the mouth, so its track
coasts through the junction box and the state handed over at the trigger has
not seen the turn (scripts/branching/junction_source_track.py measures this).

The variant changes two things and nothing else:
  1. approach RSU and the approach edge's world anchor move to the junction
     centre (every mouth within 24 m at the three sites);
  2. k4 exit locale_branch_44: the route end moves from lane -4 to lane -5 of
     road 44, the lane the approach lane connects to. With the end on lane -4
     the route planner leaves the junction and returns through road 4.

Run from the repo root: python scripts/branching/make_jrsu_variant.py
The launcher reads the variant when BR points at scripts/branching_jrsu.
"""
import json
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), 'branching_jrsu')
ROUTE_END = {('k4', 'locale_branch_44'): [-127.68, 43.79, 0.5]}
LINKS = ['runner_branch.py', 'daemon_branch.py', 'sim_api_branch.py', 'scenario_1_branch.py',
         'scenario_1_branch_k2.xml', 'scenario_1_branch_k3.xml', 'scenario_1_branch_k4.xml']


def set_xy(lines, start, xy):
    """Replace the first two '- value' items after line index start."""
    done = 0
    for i in range(start + 1, start + 4):
        s = lines[i]
        ind = s[:len(s) - len(s.lstrip())]
        if not s.lstrip().startswith('- '):
            raise SystemExit(f'unexpected line {i + 1}: {s!r}')
        lines[i] = f'{ind}- {xy[done]}\n'
        done += 1
        if done == 2:
            return
    raise SystemExit('list too short')


def main():
    os.makedirs(OUT, exist_ok=True)
    sites = json.load(open(os.path.join(HERE, 'branching_sites.json')))
    for key, site in sites.items():
        c = [round(float(v), 1) for v in site['junction_center']]
        for loc in site['locales']:
            if loc['id'] == 'locale_approach':
                old = loc['rsu']
                loc['rsu'] = c
            if (key, loc['id']) in ROUTE_END:
                loc['npc_route_end'] = ROUTE_END[(key, loc['id'])]
        src = os.path.join(HERE, f'openscenario_1_branch_{key}.yaml')
        lines = open(src).readlines()
        i_anchor = next(i for i, s in enumerate(lines) if s.strip() == 'world_anchor:')
        i_name = next(i for i, s in enumerate(lines) if s.strip() == 'name: rsu_locale_approach')
        i_spawn = next(i for i in range(i_name, i_name + 4) if lines[i].strip() == 'spawn_position:')
        set_xy(lines, i_anchor, c)
        set_xy(lines, i_spawn, c)
        dst = os.path.join(OUT, f'openscenario_1_branch_{key}.yaml')
        open(dst, 'w').writelines(lines)
        # the two files must differ in the approach edge's anchor and RSU position only
        a, b = yaml.safe_load(open(src)), yaml.safe_load(open(dst))
        ea, eb = a['scenario']['edge_list'][0], b['scenario']['edge_list'][0]
        assert eb['world_anchor'][:2] == c and eb['rsus'][0]['spawn_position'][:2] == c
        eb['world_anchor'][:2] = ea['world_anchor'][:2]
        eb['rsus'][0]['spawn_position'][:2] = ea['rsus'][0]['spawn_position'][:2]
        assert a == b, f'{key}: variant differs beyond the approach RSU'
        print(f'{key}: approach RSU {old} -> {c}')
    json.dump(sites, open(os.path.join(OUT, 'branching_sites.json'), 'w'), indent=1)
    for f in LINKS:
        p = os.path.join(OUT, f)
        if os.path.lexists(p):
            os.remove(p)
        os.symlink(os.path.join('..', 'branching', f), p)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
