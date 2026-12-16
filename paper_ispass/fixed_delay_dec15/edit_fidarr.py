import sys
root = sys.argv[1]
def patch(path, reps):
    s = open(path).read()
    for a, b in reps:
        assert s.count(a) == 1, (path, a[:70], s.count(a))
        s = s.replace(a, b)
    open(path, "w").write(s)
    print("ok", path.split("/")[-1])
M = root + "/ecav/core/application/edge/edge_manager/edge_manager_prediction_late_fusion_ab3dmot_linear_predictor.py"
patch(M, [
('''        self._dl_sampler = _get_lut_sampler() if self._lut_dl else None
''', '''        #   detector_term (or the environment variable ECAV_DETECTOR_TERM): where the detector term of
        #     compute_delay=measured is charged under service occupancy. 'occupancy' (default, every set before
        #     Dec 15): the invocation occupies the service for the detector, tracker and predictor time. 'arrival':
        #     the sources detect on their own hardware, so the frame reaches the edge after the slowest source's
        #     detector call and the uplink, and the service is occupied for its own tracker and predictor time only.
        self._det_term_at = str(cfg.get("detector_term", os.environ.get("ECAV_DETECTOR_TERM", "occupancy"))).lower()
        if self._det_term_at not in ("occupancy", "arrival"):
            raise ValueError("detector_term must be occupancy or arrival, got %r" % self._det_term_at)
        self._last_det_ms = 0.0
        self._det_term_ms: list = []
        self._occ_charge_ms: list = []
        self._dl_sampler = _get_lut_sampler() if self._lut_dl else None
'''),
('''            net_arrival = frame_idx + int(math.ceil((ul_ms + cfg_ms) / self._sim_dt_ms))
''', '''            net_arrival = frame_idx + int(math.ceil((self._det_at_arrival_ms() + ul_ms + cfg_ms) / self._sim_dt_ms))
'''),
('''        self._occupancy.occupy(tick, self._last_composed_compute_ms)
        self._jitter_buffer.push(
            f[0], tick + int(math.ceil(service_ms / self._sim_dt_ms)), f[1])
''', '''        charge_ms = self._last_composed_compute_ms
        det_ms = self._det_at_arrival_ms()
        if det_ms:
            # the detector term has delayed the arrival: the service runs its tracker and predictor only
            charge_ms = max(0.0, charge_ms - det_ms)
            service_ms = max(0.0, service_ms - det_ms)
        self._occupancy.occupy(tick, charge_ms)
        self._occ_charge_ms.append(charge_ms)
        self._jitter_buffer.push(
            f[0], tick + int(math.ceil(service_ms / self._sim_dt_ms)), f[1])

    def _det_at_arrival_ms(self):
        """Detector term of the newest frame when it is charged to the sources (detector_term=arrival under
        service occupancy), else 0."""
        if self._det_term_at == "arrival" and self._occupancy.enabled:
            return float(self._last_det_ms)
        return 0.0
'''),
('''            arrival = self.latency_model.stamp(frame_idx)
            net_arrival = arrival
            service_ms = self._composed_extra_ms(frame_idx, objects, 0.0, replay=_rep)
            arrival += int(math.ceil(service_ms / self._sim_dt_ms))
''', '''            arrival = self.latency_model.stamp(frame_idx)
            service_ms = self._composed_extra_ms(frame_idx, objects, 0.0, replay=_rep)
            net_arrival = arrival + int(math.ceil(self._det_at_arrival_ms() / self._sim_dt_ms))
            arrival += int(math.ceil(service_ms / self._sim_dt_ms))
'''),
('''            compute_ms = det_ms + self._last_edge_compute_ms
''', '''            self._det_term_ms.append(det_ms)
            self._last_det_ms = det_ms
            compute_ms = det_ms + self._last_edge_compute_ms
'''),
('''                'frames_superseded_in_transit': int(self._frames_superseded),
''', '''                'frames_superseded_in_transit': int(self._frames_superseded),
                'detector_ms_mean': float(np.mean(self._det_term_ms)) if self._det_term_ms else 0.0,
                'detector_term_at': self._det_term_at,
                'occupancy_ms_mean': float(np.mean(self._occ_charge_ms)) if self._occ_charge_ms else 0.0,
                'occupancy_ms_p95': float(np.percentile(self._occ_charge_ms, 95)) if self._occ_charge_ms else 0.0,
                'occupancy_over_50ms': float(np.mean(np.asarray(self._occ_charge_ms) > 50.0)) if self._occ_charge_ms else 0.0,
'''),
])
I = root + "/ecav/core/application/edge/edge_manager/edge_manager_infra_only_ab3dmot_linear_predictor.py"
patch(I, [
('''        extra_ms = self._composed_extra_ms(frame_idx, objects, 0.0, replay=_rep)
        arrival += int(math.ceil(extra_ms / self._sim_dt_ms))
''', '''        extra_ms = self._composed_extra_ms(frame_idx, objects, 0.0, replay=_rep)
        # detector_term=arrival: the roadside detector call delays when the objects reach the service
        net_arrival = arrival + int(math.ceil(self._det_at_arrival_ms() / self._sim_dt_ms))
        arrival += int(math.ceil(extra_ms / self._sim_dt_ms))
'''),
])
O = root + "/ecav/core/application/edge/service_occupancy.py"
patch(O, [
('''    v = cfg.get("service_occupancy", "off") if hasattr(cfg, "get") else "off"
''', '''    # the environment variable is the default when the edge config has no key (a run whose directory name has
    # no room for the option)
    env = os.environ.get("ECAV_SERVICE_OCCUPANCY", "off")
    v = cfg.get("service_occupancy", env) if hasattr(cfg, "get") else env
'''),
])
