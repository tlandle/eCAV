# -*- coding: utf-8 -*-
"""Receiver-specific radio traces for an edge manager (edge option radio=traces).

The table sampler (ns3_lut_sampler.py) draws every message of a cell from one
stored distribution. Under a saturated downlink the live ns-3 model does not
serve the senders of a cell equally, and its losses come in runs, so one
distribution per cell gives every sender the average of the cell.

This sampler plays back what the live ns-3 5G-LENA process reported in recorded
runs: per simulation step and per sender slot, the uplink and the downlink
message that completed in that step and its delay. A run picks one recorded
run of the entry nearest to its sender count and payload and a start step,
both from its seed, and then reads one recorded step per simulation step. The
sender slot of the managed CAV keeps its recorded service, so a slot that the
live scheduler serves fully, partly, or not at all behaves the same here, and
consecutive losses stay consecutive.

The interface is the one of Ns3LiveSampler (uplink, downlink, metrics,
shutdown), and the outcome of a step is applied as there: a step without a
completion is a lost message.

Data: data/ns3_receiver_traces.npz, written by scripts/ispass/build_receiver_traces.py
from live runs (scripts/ispass/radio_fidelity_bench.py run_live). Per recorded
run two arrays [steps, senders] of uint16, the delay in 0.1 ms, 65535 where no
message completed in the step.
"""
import math
import os
import random
from typing import Dict, List, Optional, Tuple

import numpy as np

NONE = 65535
DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "ns3_receiver_traces.npz")

_CACHE: Dict[str, dict] = {}


def load_traces(path: Optional[str] = None) -> dict:
    """{(senders, payload): [ {seed, ul, dl} per recorded run ]} of the data file."""
    path = path or os.environ.get("ECAV_RADIO_TRACES") or DEFAULT_PATH
    if path not in _CACHE:
        z = np.load(path)
        out: Dict[Tuple[int, int], List[dict]] = {}
        for key in z.files:
            if not key.endswith("_ul"):
                continue
            stem = key[:-3]                               # N<n>_P<p>_s<seed>
            n, p, s = (int(x[1:]) for x in stem.split("_"))
            out.setdefault((n, p), []).append({"seed": s, "ul": z[stem + "_ul"], "dl": z[stem + "_dl"]})
        for runs in out.values():
            runs.sort(key=lambda r: r["seed"])
        _CACHE[path] = out
    return _CACHE[path]


def nearest_entry(entries, n_ue: int, payload: int) -> Tuple[int, int]:
    """Entry of the nearest payload (log scale), then of the nearest sender
    count, the larger one on a tie."""
    payloads = sorted({p for _, p in entries})
    p = min(payloads, key=lambda x: abs(math.log(x) - math.log(max(1, payload))))
    ns = sorted(n for n, q in entries if q == p)
    n = min(ns, key=lambda x: (abs(x - n_ue), -x))
    return n, p


class Ns3TraceSampler:
    def __init__(self, n_ue: int, dl_bytes: int, seed: int = 0, managed_index: int = 0,
                 path: Optional[str] = None, runs: Optional[List[int]] = None):
        entries = load_traces(path)
        self.entry = nearest_entry(entries.keys(), max(1, int(n_ue)), int(dl_bytes))
        recorded = [r for r in entries[self.entry] if runs is None or r["seed"] in runs]
        if not recorded:
            raise RuntimeError("no recorded run for entry %s among seeds %s" % (self.entry, runs))
        rng = random.Random(7919 + int(seed))
        run = recorded[rng.randrange(len(recorded))]
        self._ul, self._dl = run["ul"], run["dl"]
        self.run_seed = int(run["seed"])
        self.steps_recorded, self.n_ue = self._ul.shape
        self.offset = rng.randrange(self.steps_recorded)
        self.dl_bytes = int(dl_bytes)
        # Sender slot of the managed CAV (edge option live_idx), as in Ns3LiveSampler
        self.managed_index = min(max(0, int(managed_index)), self.n_ue - 1)
        self._tick0 = None
        self.rows: List[Tuple] = []      # (tick, ul_ms, ul_ok, dl_ms, dl_ok) of the managed CAV's slot
        self._last = None

    def _step(self, tick: int) -> int:
        if self._tick0 is None:
            self._tick0 = int(tick)
        t = (self.offset + int(tick) - self._tick0) % self.steps_recorded
        if self._last != tick:
            self._last = tick
            m = self.managed_index
            u, d = int(self._ul[t, m]), int(self._dl[t, m])
            self.rows.append((int(tick), u / 10.0 if u != NONE else 0.0, u != NONE,
                              d / 10.0 if d != NONE else 0.0, d != NONE))
        return t

    def uplink(self, tick, managed_xy=None, ul_bytes=None) -> Tuple[float, bool]:
        """The delay of the slowest sender whose message completed in the
        step, and whether the managed CAV's message completed."""
        t = self._step(tick)
        row = self._ul[t]
        done = row[row != NONE]
        return (float(done.max()) / 10.0 if done.size else 0.0), bool(row[self.managed_index] != NONE)

    def downlink(self, tick, managed_xy=None, ul_bytes=None, idx: Optional[int] = None) -> Tuple[float, bool]:
        t = self._step(tick)
        i = self.managed_index if idx is None else min(int(idx), self.n_ue - 1)
        d = int(self._dl[t, i])
        return (d / 10.0 if d != NONE else 0.0), d != NONE

    def metrics(self) -> dict:
        if not self.rows:
            return {"steps": 0}
        a = np.array([(r[1], r[2], r[3], r[4]) for r in self.rows], float)
        ul = a[a[:, 1] > 0, 0]; dl = a[a[:, 3] > 0, 2]
        q = lambda x, p: float(np.percentile(x, p)) if x.size else float("nan")
        return {"steps": int(len(a)), "n_ue": self.n_ue, "dl_bytes": self.dl_bytes,
                "entry": list(self.entry), "recorded_run": self.run_seed, "offset": int(self.offset),
                "ul_delivery": float(a[:, 1].mean()), "dl_delivery": float(a[:, 3].mean()),
                "ul_p50": q(ul, 50), "ul_p95": q(ul, 95), "dl_p50": q(dl, 50), "dl_p95": q(dl, 95),
                "wall_ms_per_step": 0.0, "startup_s": 0.0}

    def shutdown(self) -> None:
        pass


class ReceiverDownlink:
    """Per-receiver delivery of what an edge publishes (edge option radio=traces
    in a manager that publishes to several vehicles).

    Each publish to a receiver takes the downlink outcome of the receiver's
    sender slot at the publish step. A lost message is dropped and the receiver
    keeps what it holds. A delivered message arrives at the first step at or
    after its exact arrival time, the time the edge finished the result plus
    the downlink delay, so the path is rounded to a step once. The newest
    arrived publish wins and older ones are superseded."""

    def __init__(self, dt_ms: float):
        self.dt_ms = float(dt_ms)
        self.pending: Dict[int, List[Tuple[int, int, object]]] = {}   # slot -> [(due step, publish step, item)]
        self.stats = {"dl_sent": 0, "dl_lost": 0, "dl_delivered": 0, "dl_superseded": 0}
        self.by_slot: Dict[int, List[int]] = {}                        # slot -> [sent, delivered]
        self.delays_ms: List[float] = []

    def publish(self, tick: int, slot: int, done_ms: float, sampler, item) -> Optional[int]:
        """Send item to the receiver in slot at step tick. done_ms: simulated
        time at which the edge finished the result. Returns the arrival step,
        None when the message is lost."""
        dl_ms, ok = sampler.downlink(tick, idx=slot)
        self.stats["dl_sent"] += 1
        self.by_slot.setdefault(slot, [0, 0])[0] += 1
        if not ok:
            self.stats["dl_lost"] += 1
            return None
        due = max(int(tick), int(math.ceil((float(done_ms) + dl_ms) / self.dt_ms - 1e-9)))
        self.pending.setdefault(slot, []).append((due, int(tick), item))
        self.delays_ms.append(float(dl_ms))
        return due

    def due(self, tick: int, slot: int):
        """The newest publish that has arrived at the receiver by step tick,
        None when nothing new has arrived."""
        q = self.pending.get(slot)
        if not q:
            return None
        ready = [e for e in q if e[0] <= tick]
        if not ready:
            return None
        best = max(ready, key=lambda e: e[1])
        rest = [e for e in q if e[1] > best[1]]
        self.stats["dl_superseded"] += len(q) - len(rest) - 1
        self.pending[slot] = rest
        self.stats["dl_delivered"] += 1
        self.by_slot[slot][1] += 1
        return best[2]

    def metrics(self) -> dict:
        d = np.asarray(self.delays_ms, float)
        ratios = [v[1] / v[0] for v in self.by_slot.values() if v[0]]
        return dict(self.stats, receivers=len(self.by_slot),
                    receivers_none=int(sum(1 for v in self.by_slot.values() if v[0] and v[1] == 0)),
                    receivers_all=int(sum(1 for v in self.by_slot.values() if v[0] and v[1] == v[0])),
                    delivered_ratio_min=float(min(ratios)) if ratios else float("nan"),
                    delivered_ratio_max=float(max(ratios)) if ratios else float("nan"),
                    dl_ms_mean=float(d.mean()) if d.size else float("nan"),
                    dl_ms_p95=float(np.percentile(d, 95)) if d.size else float("nan"))
