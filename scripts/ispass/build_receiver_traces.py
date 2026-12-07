#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Pack recorded live ns-3 runs into the data file of the receiver-specific radio model
(ecav/core/application/edge/latency/ns3_trace_sampler.py).

    python scripts/ispass/build_receiver_traces.py --stamp rf_20261206 --seeds 0 1 2

Input: experiment_results/ispass_radio_fidelity/<stamp>_n<N>_p<payload>_s<seed>/raw/N<N>_P<payload>_s<seed>_live.npz,
the per-step completion records of radio_fidelity_bench.run_live (ul_ok, ul_ms, dl_ok, dl_ms, each [steps, senders]).
Output: one uint16 array per run and direction, the delay in 0.1 ms, 65535 where no message completed in the step.
The seeds named here are the recorded runs a simulation can play back. Seeds left out stay available as the live
reference of scripts/ispass/radio_three_way.py."""
import argparse
import glob
import os
import re

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RF = os.path.join(ROOT, "experiment_results/ispass_radio_fidelity")
OUT = os.path.join(ROOT, "ecav/core/application/edge/latency/data/ns3_receiver_traces.npz")
NONE = 65535


def pack(ok, ms):
    q = np.round(ms.astype(np.float64) * 10.0)
    assert q[ok].max(initial=0) < NONE, "delay does not fit 0.1 ms in 16 bits"
    return np.where(ok, q, NONE).astype(np.uint16)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stamp", required=True)
    ap.add_argument("--seeds", type=int, nargs="+", required=True)
    ap.add_argument("--out", default=OUT)
    a = ap.parse_args()
    arrays, cells = {}, {}
    for d in sorted(glob.glob(os.path.join(RF, a.stamp + "_n*_p*_s*"))):
        m = re.search(r"_n(\d+)_p(\d+)_s(\d+)$", d)
        n, p, s = (int(x) for x in m.groups())
        if s not in a.seeds:
            continue
        raw = os.path.join(d, "raw", f"N{n}_P{p}_s{s}_live.npz")
        if not os.path.exists(raw):            # a cell that did not run (the server exits above 32 senders)
            continue
        z = np.load(raw)
        assert z["ul_ok"].shape[1] == n and z["ul_ok"].shape[0] >= 100, (d, z["ul_ok"].shape)
        arrays[f"N{n}_P{p}_s{s}_ul"] = pack(z["ul_ok"], z["ul_ms"])
        arrays[f"N{n}_P{p}_s{s}_dl"] = pack(z["dl_ok"], z["dl_ms"])
        cells.setdefault((n, p), []).append((s, z["ul_ok"].shape[0], float(z["dl_ok"].mean())))
    assert arrays, "no recorded run found for stamp %s" % a.stamp
    np.savez_compressed(a.out, **arrays)
    for (n, p), runs in sorted(cells.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        print("senders %3d payload %5d B: seeds %s, steps %s, downlink completion per step %s"
              % (n, p, [r[0] for r in runs], sorted({r[1] for r in runs}), ["%.2f" % r[2] for r in runs]))
    print("wrote %s (%d runs, %.1f MB)" % (a.out, len(arrays) // 2, os.path.getsize(a.out) / 1e6))


if __name__ == "__main__":
    main()
