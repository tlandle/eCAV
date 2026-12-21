#!/usr/bin/env python3
"""Destination policies of the offline evaluation split by what the lane graph leaves open.

Joins the rows of topology_offline_eval.py (<topo prefix>_topo.csv) with the
rows of mtr_offline_eval.py (<eval prefix>_dest.csv) on zone, decision time,
road user, tile size and origin. Crossings within 3 s by road users with a
model result are split by the number of tiles the topology policy names
(two or more, one, none). Per group and lead range: share where each policy
names the entered tile / names only a wrong tile.

Usage: topology_offline_join.py [--cond deployed] EVAL_PREFIX TOPO_PREFIX
"""
import argparse, csv
import numpy as np


def key(r):
    return (r['zone'], r['t0'], r['id'], float(r['tile_m']), float(r['origin']))


def share(rs, f):
    return (100.0 * np.mean([f(r) for r in rs])) if rs else float('nan')


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('eval_prefix'); ap.add_argument('topo_prefix')
    ap.add_argument('--cond', default='deployed')
    a = ap.parse_args()
    T = {key(r): r for r in csv.DictReader(open(a.topo_prefix + '_topo.csv'))}
    D = {key(r): r for r in csv.DictReader(open(a.eval_prefix + '_dest.csv'))}
    assert set(T) == set(D), 'row keys differ'
    c = a.cond
    pols = (('cv', 'cv'), ('cvs', 'cvs'), ('ca', 'ca'), ('consumed', c + '_used'), ('summed', c + '_sum'), ('theta', c + '_theta'))
    print(a.eval_prefix, '|', a.topo_prefix, '| condition', c)
    print('cells: entered tile among the named % / only a wrong tile named %')
    for S in sorted({k[3] for k in T}):
        keys = [k for k in T if k[3] == S and T[k]['moving'] == '1' and T[k]['true_lead'] != '' and
                float(T[k]['true_lead']) <= 3.0 and D[k].get(c + '_sum_named', '') != '']
        n2 = sum(int(T[k]['topo_n']) >= 2 for k in keys)
        print('tiles %.0f m: crossings within 3 s with a model result %d, topology names two or more tiles in %d (%.1f%%), one in %d, none in %d' % (
            S, len(keys), n2, 100.0 * n2 / max(1, len(keys)),
            sum(int(T[k]['topo_n']) == 1 for k in keys), sum(int(T[k]['topo_n']) == 0 for k in keys)))
        for lo, hi in ((0.0, 1.0), (1.0, 2.0), (2.0, 3.0), (0.0, 3.0)):
            for nm, test in (('two or more', lambda n: n >= 2), ('one', lambda n: n == 1), ('none', lambda n: n == 0)):
                ks = [k for k in keys if test(int(T[k]['topo_n'])) and lo < float(T[k]['true_lead']) <= hi]
                if not ks:
                    continue
                t = [T[k] for k in ks]; d = [D[k] for k in ks]
                cells = ' | '.join('%s %.1f / %.1f' % (name, share(d, lambda r: r[p + '_right'] == '1'),
                                                       share(d, lambda r: r[p + '_named'] == '1' and r[p + '_right'] != '1'))
                                   for name, p in pols)
                print('  %.0f to %.0f s, topology names %-11s: n %d | topology %.1f | topology plus cv %.1f, %.2f tiles | %s | turn %.1f%% | in junction %.1f%%' % (
                    lo, hi, nm, len(ks), share(t, lambda r: r['topo_right'] == '1'), share(t, lambda r: r['union_right'] == '1'),
                    float(np.mean([int(r['union_n']) for r in t])), cells,
                    share(t, lambda r: r['turn'] == '1'), share(t, lambda r: r['in_junction'] == '1')))
        miss = [k for k in keys if T[k]['topo_right'] != '1']
        le = [float(T[k]['lane_err_m']) for k in miss if T[k]['lane_err_m'] != '']
        print('  topology does not name the entered tile in %d of %d: names nothing %d, wrong only %d; lane matched %d, median lane distance %.2f m; '
              'in junction %d; turn %d; cv names the entered tile in %d' % (
                  len(miss), len(keys), sum(T[k]['topo_named'] != '1' for k in miss), sum(T[k]['topo_named'] == '1' for k in miss),
                  sum(T[k]['lane_ok'] == '1' for k in miss), float(np.median(le)) if le else float('nan'),
                  sum(T[k]['in_junction'] == '1' for k in miss), sum(T[k]['turn'] == '1' for k in miss),
                  sum(D[k]['cv_right'] == '1' for k in miss)))


if __name__ == '__main__':
    main()
