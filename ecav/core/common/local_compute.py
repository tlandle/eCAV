# -*- coding: utf-8 -*-
"""Simulated-time delay of a vehicle's own perception (local computation timing).

Without this option a vehicle's perception completes within the tick in which it
starts: the planner of tick t uses detections of the frames of tick t. With the
vehicle option ``sensing.perception.local_compute`` the perception of a vehicle
follows the rule of the edge services (service_occupancy.py):

  admission   perception starts at a step boundary on the frames of that step,
              and only when the vehicle's perception is free in simulated time.
  occupancy   an invocation occupies it for its duration, the measured wall
              time of the detection call without the wait for the sensor frames
              (delay: measured) or a configured value (delay: fixed, fixed_ms).
  latest      frames of steps at which perception is busy are not processed.
  visibility  the detections are visible to the tracker and the planner at the
              first step at or after completion, with the tick of their frames.
              Until then the vehicle keeps the newest result it has.

Option keys: delay (measured | fixed | zero), fixed_ms, occupancy (default true;
false: every step is processed and only the delivery is delayed).
delay: zero with occupancy reproduces the behaviour without the option.
"""
import logging
import math
from typing import Any, List, Optional, Tuple

from ecav.core.application.edge.service_occupancy import ServiceOccupancy

logger = logging.getLogger(__name__)

_EPS = 1e-9


class LocalCompute:
    def __init__(self, cfg, dt_ms: float = 50.0):
        get = cfg.get if hasattr(cfg, "get") else (lambda k, d=None: d)
        self.mode = str(get("delay", "measured")).lower()
        if self.mode not in ("measured", "fixed", "zero"):
            raise ValueError("local_compute.delay must be measured, fixed or zero, not %r" % self.mode)
        self.fixed_ms = float(get("fixed_ms", 0.0) or 0.0)
        self.dt_ms = float(dt_ms)
        occ = get("occupancy", True)
        self.gate = ServiceOccupancy(str(occ).lower() not in ("false", "off", "0", "no"), self.dt_ms)
        self._pending: List[Tuple[int, int, Any]] = []      # (deliver tick, source tick, objects)
        self._visible: Optional[Tuple[int, Any]] = None     # (source tick, objects)
        self.invocations: List[Tuple[int, float, int]] = []  # (source tick, duration ms, deliver tick)
        self.delivered = 0

    def admit(self, tick: int) -> bool:
        """True when perception starts on the frames of this step."""
        if not self.gate.enabled:
            return True
        return self.gate.admit(int(tick), [(int(tick), None)]) is not None

    def duration_ms(self, measured_ms: float) -> float:
        if self.mode == "zero":
            return 0.0
        if self.mode == "fixed":
            return self.fixed_ms
        return max(0.0, float(measured_ms))

    def submit(self, tick: int, objects, measured_ms: float) -> int:
        """Detections of the frames of step tick, with the measured duration of the invocation.
        Returns the step at which they become visible."""
        c = self.duration_ms(measured_ms)
        self.gate.occupy(int(tick), c)
        due = int(tick) + int(math.ceil(c / self.dt_ms - _EPS))
        self._pending.append((due, int(tick), objects))
        self.invocations.append((int(tick), c, due))
        return due

    def visible(self, tick: int):
        """(objects, source tick, new) of the newest result visible at this step. new is True at the
        step a result becomes visible. (None, None, False) before the first result."""
        ready = [e for e in self._pending if e[0] <= int(tick)]
        new = False
        if ready:
            best = max(ready, key=lambda e: e[1])
            self._pending = [e for e in self._pending if e[1] > best[1]]
            if self._visible is None or best[1] > self._visible[0]:
                self._visible = (best[1], best[2]); new = True; self.delivered += 1
        if self._visible is None:
            return None, None, False
        return self._visible[1], self._visible[0], new

    def metrics(self) -> dict:
        c = [x[1] for x in self.invocations]
        d = [(x[2] - x[0]) for x in self.invocations]
        n = len(c)
        return {"mode": self.mode, "occupancy": self.gate.enabled, "invocations": n, "delivered": self.delivered,
                "compute_ms_mean": (sum(c) / n) if n else float("nan"), "compute_ms_max": max(c) if n else float("nan"),
                "delay_ticks_mean": (sum(d) / n) if n else float("nan"), "delay_ticks_max": max(d) if n else 0}
