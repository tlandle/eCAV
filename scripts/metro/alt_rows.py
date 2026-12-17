#!/usr/bin/env python3
"""One CSV row per (replay file, arm) of metro_replay_alt.py outputs.
Usage: alt_rows.py <out.csv> <replay.json>..."""
import csv, json, sys
COLS = ["file", "trace", "L", "tracks", "tracks_per_locale", "vehicles_per_lane_km", "n_owned_p50", "n_owned_p95", "admit_rule", "K_admit", "ready_model",
        "cost_scale", "pre_pred_ms", "xfer_ms", "lead_s", "arm", "arm_name", "p1", "p2",
        "p95_load_frac", "p99_load_frac", "mean_load_frac", "max_locale_cycle_frac",
        "within_limit_postcross_coupled", "within_limit_postcross_frac", "within_limit_postcross_coupled_w5", "within_limit_frac_coupled",
        "rate_k_frac_gt1_at_consumption", "pass_ms_p95_executed", "pass_ms_p95_owned_only",
        "crossings", "prepares", "replica_frac", "wrong_destination_frac", "expired_before_crossing", "no_replica", "revisions", "state_only_at_crossing", "retained_cycles", "granted_predictions", "denied_predictions", "grant_frac",
        "lead_cycles_p5", "lead_cycles_p50", "lead_cycles_p95", "lead_lt_ready_frac", "late_prepare_frac", "unprepared_crossing_frac",
        "imports_per_crossing", "deltas_per_crossing", "refreshes_per_crossing", "imports", "deltas", "predict_replicas",
        "prepares_p95_given_any", "prepares_max", "crossing_burst_p95", "crossing_burst_max", "never_crossed_frac", "displaced_owned_frac_mean", "engine_md5"]
rows = []
for f in sys.argv[2:]:
    j = json.load(open(f)); o = j["n_owned_per_locale_cycle"]
    base = {"file": f.split("/")[-1], "trace": j["trace"], "L": j["L"], "tracks": j["tracks"], "tracks_per_locale": j["tracks_per_locale"],
            "vehicles_per_lane_km": j["trace_stats"]["vehicles_per_lane_km"], "n_owned_p50": o["p50"], "n_owned_p95": o["p95"],
            "admit_rule": (o["admit_rule"] if o["admit_budget_ms"] > 0 else "none"), "K_admit": o["K_admit"], "ready_model": j["ready_model"],
            "cost_scale": j["cost_scale"], "pre_pred_ms": j["pre_pred_ms"], "xfer_ms": j["xfer_ms"], "lead_s": j["lead_s"], "engine_md5": j["engine_md5"]}
    for arm, r in j["arms"].items():
        row = dict(base); row.update({"arm": arm, "arm_name": r["arm_name"], "p1": (r["arm_params"] + [None, None])[0], "p2": (r["arm_params"] + [None, None])[1]})
        for c in COLS:
            if c in r: row[c] = r[c]
            elif c in r["alt"]: row[c] = r["alt"][c]
        i = r["instrumentation"]
        row.update({"prepares_p95_given_any": i["prepares_per_dest_cycle"]["p95"], "prepares_max": i["prepares_per_dest_cycle"]["max"],
                    "crossing_burst_p95": i["crossing_burst_per_locale_cycle"]["p95"], "crossing_burst_max": i["crossing_burst_per_locale_cycle"]["max"],
                    "never_crossed_frac": i["registry"]["never_crossed_frac"]})
        rows.append(row)
with open(sys.argv[1], "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=COLS, extrasaction="ignore"); w.writeheader(); [w.writerow(r) for r in rows]
print(f"{len(rows)} rows -> {sys.argv[1]}")
