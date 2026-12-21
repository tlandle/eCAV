#!/usr/bin/env python3
"""Lander for the junction block: destination selection from the source edge's
MTR modes against the constant-velocity projection, by time before the crossing,
plus the per-run handoff outcome.

Reads per-run logs br_<site>_<arm>_s<seed>.log. From [CONFROW] (one per tick while
the road user is in the source locale, written under every arm): the MTR
probability per candidate locale, its argmax, and the constant-velocity pick.
From [READYROW], [FIREROW], [FALLBACKROW], [RUNROW]: what the arm did.

Outputs <out>_runs.csv (one row per run) and <out>_leads.csv (one row per run and
lead time), and prints per-site summaries. A lead row takes the CONFROW at
crossing_tick - lead / dt (at most 2 ticks older). The runner stops writing
CONFROW once the run has handed the road user off, so a run has no lead row at
leads shorter than its own handoff lead.
Usage: junction_dest_land.py --out PREFIX [--dt 0.05] [--theta 0.5] DIR [DIR ...]
"""
import argparse, csv, glob, os, re, sys
from collections import defaultdict

KV = re.compile(r"(\w+(?:\[[^\]]+\])?)=(\S+)")
NAME = re.compile(r"br_(k\d+)_([a-z0-9]+)_s(\d+)\.log$")
LEADS = (0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0)

def kv(line, marker):
    return dict(KV.findall(line.split(f"[{marker}]", 1)[1]))

def parse(path):
    r = {"conf": [], "ready": None, "run": None, "fire": [], "fallback": None}
    for line in open(path, errors="ignore"):
        if "[CONFROW]" in line:
            d = kv(line, "CONFROW"); p = {k[2:-1]: float(v) for k, v in d.items() if k.startswith("p[")}
            r["conf"].append((int(d["tick"]), int(d.get("n_modes", 0)), d.get("argmax"), float(d.get("p_argmax", 0.0)), d.get("top_mode_branch"), d.get("cv_branch"), p, d.get("taken")))
        elif "[READYROW]" in line: r["ready"] = kv(line, "READYROW")
        elif "[RUNROW]" in line: r["run"] = kv(line, "RUNROW")
        elif "[FIREROW]" in line: r["fire"].append(kv(line, "FIREROW"))
        elif "[FALLBACKROW]" in line: r["fallback"] = kv(line, "FALLBACKROW")
    return r

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dirs", nargs="+"); ap.add_argument("--out", required=True)
    ap.add_argument("--dt", type=float, default=0.05); ap.add_argument("--theta", type=float, default=0.5)
    a = ap.parse_args(); runs, leads = [], []
    for d in a.dirs:
        for f in sorted(glob.glob(os.path.join(d, "br_*.log"))):
            m = NAME.search(f)
            if not m: continue
            site, arm, seed = m.group(1), m.group(2), int(m.group(3)); r = parse(f); rd = r["ready"] or {}
            taken = rd.get("taken") or (r["conf"][0][7] if r["conf"] else None)
            _ct = rd.get("crossing_tick", "-1")
            ct = int(_ct) if _ct.lstrip("-").isdigit() else -1
            fire = next((x for x in r["fire"]), {})
            nm = [c for c in r["conf"] if c[1] > 0]
            row = {"dir": os.path.basename(d.rstrip("/")), "site": site, "arm": arm, "seed": seed, "taken": taken, "entered": rd.get("entered"), "prepared": rd.get("prepared"),
                   "n_prepared": rd.get("n_prepared"), "ready": rd.get("ready"), "wrong_destination": rd.get("wrong_destination"), "right_destination_too_late": rd.get("right_destination_too_late"),
                   "lead_s": rd.get("lead_s"), "t_avail_s": rd.get("t_avail_s"), "cv_pick": rd.get("cv_pick"), "prepare_tick": rd.get("prepare_tick"), "crossing_tick": ct, "first_use_tick": rd.get("first_use_tick"),
                   "fire_rule": fire.get("rule"), "fire_tick": fire.get("tick"), "fire_dst": fire.get("fire"), "fallback_reason": (r["fallback"] or {}).get("reason"),
                   "has_runrow": int(r["run"] is not None), "has_readyrow": int(r["ready"] is not None), "episodes": (r["run"] or {}).get("episodes"), "transfers": (r["run"] or {}).get("transfers"),
                   "confrows": len(r["conf"]), "confrows_with_modes": len(nm),
                   "max_p_taken": max((c[6].get(taken, 0.0) for c in nm), default=None), "max_p_other": max((max((v for k, v in c[6].items() if k != taken), default=0.0) for c in nm), default=None)}
            runs.append(row)
            if ct < 0 or not r["conf"]: continue
            for L in LEADS:
                t = ct - int(round(L / a.dt)); c = [x for x in r["conf"] if x[0] <= t]
                if not c: continue
                tick, n, am, pam, top, cv, p, _ = c[-1]
                # CONFROW is written every tick until the run hands the road user off; an older
                # row means the run had handed off before this lead (no row at that lead)
                if t - tick > 2: continue
                over = [k for k, v in p.items() if v > a.theta]
                leads.append({"site": site, "arm": arm, "seed": seed, "lead_s": L, "tick": tick, "n_modes": n, "taken": taken,
                              "mtr_argmax": am if n else None, "mtr_argmax_correct": int(n > 0 and am == taken and pam > 0), "p_taken": p.get(taken, 0.0) if n else None,
                              "mtr_theta_dst": over[0] if over else None, "mtr_theta_correct": int(bool(over) and over[0] == taken), "mtr_theta_wrong": int(bool(over) and over[0] != taken),
                              "top_mode_correct": int(n > 0 and top == taken), "cv_branch": cv, "cv_correct": int(cv == taken)})
    for name, rows in (("_runs.csv", runs), ("_leads.csv", leads)):
        if rows:
            with open(a.out + name, "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(f"{len(runs)} runs, {len(leads)} lead rows -> {a.out}_runs.csv, {a.out}_leads.csv")
    by = defaultdict(list)
    for r in runs: by[(r["site"], r["arm"])].append(r)
    print("\nsite arm: runs | RUNROW | READYROW | ready | wrong destination | right destination too late | fallback | median lead_s")
    for (site, arm), rr in sorted(by.items()):
        yes = lambda k: sum(1 for x in rr if str(x[k]).upper() == "YES")
        ls = sorted(float(x["lead_s"]) for x in rr if x["lead_s"] not in (None, ""))
        print(f"  {site} {arm:10s}: {len(rr)} | {sum(x['has_runrow'] for x in rr)} | {sum(x['has_readyrow'] for x in rr)} | {yes('ready')} | {yes('wrong_destination')} | {yes('right_destination_too_late')} | {sum(1 for x in rr if x['fallback_reason'])} | {ls[len(ls)//2] if ls else '-'}")
    # destination by lead: one sample per (site, seed), from the first arm that has it
    seen = {}; 
    for l in leads: seen.setdefault((l["site"], l["seed"], l["lead_s"]), l)
    agg = defaultdict(list)
    for (site, seed, L), l in seen.items(): agg[(site, L)].append(l)
    print("\nsite lead_s: (site, seed) samples | modes present | MTR argmax = exit taken | MTR theta rule correct | MTR theta rule wrong | constant velocity = exit taken | mean p(exit taken)")
    for (site, L), ll in sorted(agg.items()):
        n = len(ll); f = lambda k: sum(x[k] for x in ll)
        pt = [x["p_taken"] for x in ll if x["p_taken"] is not None]
        print(f"  {site} {L:4.2f}: {n} | {sum(1 for x in ll if x['n_modes'] > 0)} | {f('mtr_argmax_correct')} | {f('mtr_theta_correct')} | {f('mtr_theta_wrong')} | {f('cv_correct')} | {sum(pt)/len(pt) if pt else float('nan'):.3f}")

if __name__ == "__main__":
    main()
