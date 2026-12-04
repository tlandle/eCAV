#!/usr/bin/env python3
"""Section VII-B (ISPASS), Table IV: paired comparison of the architectures on the occluded left turn at 70 km/h.

The cells of the evaluation export share their fifty repetitions (column rep), and the same repetitions fail in
several architectures, so a pair of architectures is compared per repetition. For each pair at a configured delay
the script prints the success counts, Fisher's exact test on the two counts, the discordant repetitions, and
McNemar's exact test (two-sided binomial test on the discordant repetitions).

    python scripts/ispass/arch_paired_test.py [--data ~/Downloads/eval_run_v12/eval_run_v12] [--out paper_ispass/arch_paired_tests.txt]
"""
import argparse
import csv
import itertools
import json
import os

from scipy.stats import binomtest, fisher_exact

ARMS = {"exact state": ("oracle", "on"), "intermediate fusion": ("intermediate_fusion_static", "na"),
        "prediction sharing": ("late_fusion", "on"), "cooperative planning": ("cip_planning", "na"),
        "I2V object sharing": ("i2v", "off")}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", default=os.path.expanduser("~/Downloads/eval_run_v12/eval_run_v12"))
    ap.add_argument("--out", default="")
    ap.add_argument("--speed", default="70")
    ap.add_argument("--delays", nargs="+", default=["0", "200"])
    a = ap.parse_args(argv)
    cell = {}
    with open(os.path.join(a.data, "runs.csv")) as fh:
        for r in csv.DictReader(fh):
            if r["geom"] != "openscenario_3_edge_late_fusion" or r["speed"] != a.speed or r["N"] != "1" or r["lat"] not in a.delays:
                continue
            kv = json.loads(r["kv"]) if r["kv"] else {}
            if kv.get("workload") or kv.get("fault_type") or kv.get("controller") or kv.get("lead_s") or kv.get("motion") != "constant_velocity":
                continue  # main cells only
            for name, (mgr, anch) in ARMS.items():
                if (r["mgr"], r["anch"]) == (mgr, anch):
                    cell.setdefault((name, r["lat"]), {})[int(r["rep"])] = int(r["s_op"])
    lines = []
    for lat in a.delays:
        lines.append(f"configured delay {lat} ms")
        for name in ARMS:
            v = cell[(name, lat)]
            lines.append(f"  {name:22s} {sum(v.values()):2d} of {len(v)}  failed repetitions {sorted(x for x in v if not v[x])}")
        for x, y in itertools.combinations(ARMS, 2):
            vx, vy = cell[(x, lat)], cell[(y, lat)]
            reps = sorted(set(vx) & set(vy))
            only_x = sum(1 for k in reps if vx[k] and not vy[k])
            only_y = sum(1 for k in reps if vy[k] and not vx[k])
            both_fail = sum(1 for k in reps if not vx[k] and not vy[k])
            kx, ky = sum(vx.values()), sum(vy.values())
            p_f = fisher_exact([[kx, len(vx) - kx], [ky, len(vy) - ky]])[1]
            p_m = binomtest(min(only_x, only_y), only_x + only_y, 0.5).pvalue if only_x + only_y else 1.0
            lines.append(f"  {x} against {y}: Fisher p = {p_f:.3f}; only {x} succeeds {only_x}, only {y} succeeds {only_y}, "
                         f"both fail {both_fail}; McNemar exact p = {p_m:.3f}")
        lines.append("")
    text = "\n".join(lines)
    print(text)
    if a.out:
        with open(a.out, "w") as fh:
            fh.write(text + "\n")


if __name__ == "__main__":
    main()
