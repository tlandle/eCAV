
#!/usr/bin/env python3
"""
test_runner.py
---------------
Sweeps edge-latency, ego-vehicle max-speed, packet loss, baselines, anchoring,
GPS noise, and GPS dropout.
Automatically restarts CARLA whenever it's not running and force-kills /
restarts the server after every 5 completed runs to avoid drift.

Example:
    python test_runner.py -t openscenario_3_edge --latencies 0 100 200 --speeds 70 --packet-loss 0 5 10 --repetitions 3

    # Baseline + anchoring sweep for MobiCom experiments:
    python test_runner.py -t openscenario_3_edge \
        --baselines late_fusion vips \
        --anchoring both \
        --latencies 0 100 200 300 \
        --speeds 70 --repetitions 3

    # GPS noise + dropout sweep:
    python test_runner.py -t openscenario_3_edge \
        --gps-noise 0 1e-6 3e-6 1e-5 \
        --gps-dropout 0 5 10 25 \
        --speeds 70 --repetitions 3
"""

import argparse, copy, hashlib, itertools, json, os, shutil, subprocess, sys, time, yaml, socket
from pathlib import Path
from scripts.proc_watchdog import stream_with_watchdog, kill_session
from datetime import datetime

# ───────────────────────── CLI ────────────────────────────────────────────
ap = argparse.ArgumentParser()
ap.add_argument("-t", "--scenario", required=True, help="YAML without .yaml (base scenario name)")
ap.add_argument("--latencies", nargs="*", type=float, default=[],
                help="edge latency values (ms)")
ap.add_argument("--speeds",    nargs="*", type=int,   default=[],
                help="ego max_speed values (km/h)")
ap.add_argument("--packet-loss", nargs="*", type=float, default=[],
                help="List of packet loss percentages to apply to both uplink and downlink (e.g., 0 5 10)")
ap.add_argument("--baselines", nargs="*", type=str, default=[],
                help="Edge manager baselines to sweep (e.g., late_fusion vips worldfusion). "
                     "Each must have a matching YAML: <scenario>_<baseline>.yaml")
ap.add_argument("--anchoring", type=str, default=None, choices=["on", "off", "both"],
                help="Anchoring protocol: on, off, or both (runs with and without)")
ap.add_argument("--gps-noise", nargs="*", type=float, default=[],
                help="GPS noise stddev values applied to both noise_lat_stddev and noise_lon_stddev "
                     "(e.g., 0 1e-6 3e-6 1e-5)")
ap.add_argument("--gps-dropout", nargs="*", type=float, default=[],
                help="GPS dropout rate percentages 0-100, i.e. probability of dropping a GNSS fix "
                     "(e.g., 0 5 10 25)")
ap.add_argument("--compute-budget", nargs="*", type=str, default=[],
                help="Edge compute budget values in ms (e.g., 50 100 200 None). "
                     "Use 'None' for unlimited budget.")
ap.add_argument("--jitter-std", nargs="*", type=float, default=[],
                help="jitter std values (ms) to sweep")
ap.add_argument("--latency-distribution", type=str, default=None,
                choices=["fixed", "normal", "lognormal", "hybrid"],
                help="latency distribution model")
ap.add_argument("--manager-types", nargs="*", type=str, default=[],
                help="Edge manager types to sweep (e.g., late_fusion oracle vips_temporal). "
                     "Overrides manager_type in YAML for each edge in edge_list.")
ap.add_argument("--nms-threshold", nargs="*", type=float, default=[],
                help="Cross-camera NMS distance threshold (m) to sweep (e.g., 2 3 5 7)")
ap.add_argument("--ego-counts", nargs="*", type=int, default=[],
                help="Ego counts to sweep (e.g., 1 2 4 8 16). "
                     "Selects matching multi-ego YAML: <scenario>_<N>ego.yaml")
ap.add_argument("--timestamp-noise", nargs="*", type=float, default=[],
                help="Timestamp noise std (ms) to sweep for clock skew modeling (e.g., 0 10 25 50)")
ap.add_argument("--self-id-radius", nargs="*", type=float, default=[],
                help="Self-ID radius (m) to sweep for spatial ego identification (e.g., 2 3 5 7 10)")
ap.add_argument("--see-v2x-trace", type=str, default=None,
                help="Path to SEE-V2X merged_latency.csv (overrides env/repo-relative)")
ap.add_argument("--see-v2x-filter", nargs="*", type=str, default=[],
                help="SEE-V2X trace filter to sweep (e.g., intersection=3 intersection=4 "
                     "regime=L regime=M regime=H). Each filter is a separate run.")
ap.add_argument("--backhaul-mu", type=float, default=None,
                help="Backhaul log-normal mu parameter (default: 2.9957)")
ap.add_argument("--backhaul-sigma", type=float, default=None,
                help="Backhaul log-normal sigma parameter (default: 0.6556)")
ap.add_argument("--disable-backhaul", action="store_true", default=False,
                help="Disable backhaul component in hybrid model (radio-only)")
ap.add_argument("--mac-type", type=str, default=None,
                choices=["null", "sbsps"],
                help="MAC model type (null=no-loss, sbsps=C-V2X PC5 Mode 4)")
ap.add_argument("--mac-M", nargs="*", type=int, default=[],
                help="MAC resource slot counts to sweep (e.g., 10 20 50)")
ap.add_argument("--mac-p-keep", nargs="*", type=float, default=[],
                help="MAC p_keep values to sweep (e.g., 0.0 0.4 0.8)")
ap.add_argument("--seed", type=int, default=None,
                help="Random seed for reproducibility")
ap.add_argument("--repetitions", type=int, default=1)
ap.add_argument("--stamp", type=str, default=None,
                help="Reuse this experiment stamp (resume): runs whose simulation_metrics.json already exists are skipped")
ap.add_argument("--carla-port", type=int, default=int(__import__("os").environ.get("CARLA_PORT", 2000)),
                help="CARLA RPC port for this campaign; one campaign per port and per host (default 2000 or $CARLA_PORT)")
ap.add_argument("--edge-kv", nargs="*", type=str, default=[],
                help="key=value pairs set on every edge block (beacon fault, ValidBeacon and gating knobs); "
                     "value parsed as int, float, true/false, or str; one value per campaign invocation")
ap.add_argument("--cross-trigger-dist", type=float, default=None,
                help="scenario_3 / SCP: the crossing car starts when the hero is this far from the trigger point "
                     "(CROSS_TRIGGER_DIST for the scenario process; smaller = later start = tighter conflict)")
ap.add_argument("--see-v2x-replay", type=str, default=None, choices=["sequential"],
                help="Replay the SEE-V2X trace in arrival order with gap-derived losses (edge.see_v2x_replay)")
ap.add_argument("--behavior-kv", nargs="*", type=str, default=[],
                help="key=value pairs set on every CAV's behavior block (hazard_response, "
                     "speed_adapt_target_kmh, ttc_graded_horizon_s); value parsed like --edge-kv")
ap.add_argument("--vehicle-state", type=str, default=None, choices=["gt_visible", "gt_all", "gt_noisy", "gt_model"],
                help="Run every vehicle without its perception stack, on simulator ground truth: gt_visible keeps the "
                     "vehicles within the LiDAR range that are in line of sight of the roof sensor position, gt_all "
                     "every vehicle in the world. gt_noisy and gt_model are gt_visible passed through a perception "
                     "error model: independent misses and white position noise (--perception-noise), or the table "
                     "fitted to a detection trace of the full pipeline (--perception-model). Recorded as "
                     "config_vehicle_state; not part of the run directory name, so use a stamp of its own.")
ap.add_argument("--vehicle-state-from", type=int, default=None, metavar="K",
                help="With --vehicle-state: apply the ground-truth state only from position K of the scenario's "
                     "vehicle list on (1 is the first vehicle of a column). Vehicles before K keep camera and LiDAR "
                     "perception. Recorded as config_vehicle_state_from.")
ap.add_argument("--vehicle-state-to", type=int, default=None, metavar="K",
                help="With --vehicle-state: apply the ground-truth state only up to position K of the scenario's "
                     "vehicle list. Vehicles after K keep camera and LiDAR perception. Recorded as "
                     "config_vehicle_state_to.")
ap.add_argument("--spawn-gap-jitter", type=float, default=None, metavar="J_M",
                help="Column scenarios: every vehicle after the first starts up to J_M metres farther behind its "
                     "predecessor than the scenario file says (uniform, seeded by the repetition), so repetitions "
                     "differ in their start gaps. Vehicles are grouped by lane (start x). Recorded as "
                     "config_spawn_gap_jitter with the gaps drawn.")
ap.add_argument("--camera-fov", type=float, default=None,
                help="Horizontal field of view in degrees of every vehicle camera (perception.camera.fov). The code "
                     "default is 70: four cameras at 0, 90, 180 and 270 degrees then leave 20 degree gaps between "
                     "neighbours. Recorded as config_camera_fov; not part of the run directory name.")
ap.add_argument("--tm-exclude", nargs="*", default=None,
                help="With --tm-traffic: substrings of vehicle blueprint ids the driving background never uses "
                     "(carla_traffic_manager.exclude_models), e.g. tesla when the scripted conflict car is a Tesla. "
                     "Recorded as config_tm_exclude.")
ap.add_argument("--lidar-dropoff", type=float, nargs=3, default=None, metavar=("GENERAL", "LIMIT", "ZERO"),
                help="Drop-off of every vehicle LiDAR: dropoff_general_rate, dropoff_intensity_limit and "
                     "dropoff_zero_intensity (CARLA's defaults are 0.45 0.8 0.4). Unset: the scenario file's values "
                     "(no drop-off). Recorded as config_lidar_dropoff; not part of the run directory name.")
ap.add_argument("--camera-resolution", type=int, nargs=2, default=None, metavar=("W", "H"),
                help="Image size in pixels of every vehicle camera (perception.camera.image_width and image_height). "
                     "Unset: the scenario file's size. Recorded as config_camera_resolution; not part of the run "
                     "directory name.")
ap.add_argument("--local-compute", default=None, metavar="MS|measured",
                help="Local computation timing of every vehicle's perception (ecav/core/common/local_compute.py): the detections "
                     "of a frame become visible to the tracker and the planner after this many milliseconds, rounded up to "
                     "the step, or after the measured processing time of each call (measured). Unset: within the tick. "
                     "Recorded as config_local_compute; not part of the run directory, so use one stamp per value.")
ap.add_argument("--detector-input-size", type=int, default=None,
                help="Input size in pixels (long side) of the YOLOv5 detector (ml_manager.yolo_input_size). Unset: "
                     "the model's default of 640. Recorded as config_detector_input_size; not part of the run "
                     "directory name.")
ap.add_argument("--gt-camera-coverage", action="store_true", default=False,
                help="With --vehicle-state gt_visible, gt_noisy or gt_model: also clip the ground-truth list to the "
                     "horizontal coverage of the vehicle's cameras. Recorded as config_gt_camera_coverage.")
ap.add_argument("--perception-noise", type=float, nargs=2, default=None, metavar=("P_MISS", "SIGMA_M"),
                help="gt_noisy: probability that a vehicle in view is dropped in a tick and the standard deviation of "
                     "the position noise in metres. Recorded as config_perception_noise.")
ap.add_argument("--perception-model", type=str, default=None,
                help="gt_model: JSON table of scripts/ispass/perception_model_fit.py. Recorded as "
                     "config_perception_model.")
ap.add_argument("--local-prediction-steps", type=int, default=None,
                help="Forecast horizon of every vehicle's own tracker and predictor in steps of 50 ms "
                     "(local_tracker.predictor.num_future_steps). The default is 10 steps, 0.5 s: the vehicle-side "
                     "stack is a short-horizon fallback beside edge forecasts of prediction_steps. A study of the "
                     "vehicle alone sets it to the edge's horizon. Recorded as config_local_prediction_steps.")
ap.add_argument("--tm-keep-out", type=float, nargs=4, default=None, metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"),
                help="With --tm-traffic: rectangle without background spawn points (the start lane of a column).")
ap.add_argument("--tm-traffic", type=int, default=None,
                help="Number of background vehicles that drive under CARLA's traffic manager, spawned on lane waypoints "
                     "within 120 m of the vehicle's route (carla_traffic_manager.range, random models). Recorded as "
                     "config_tm_traffic; not part of the run directory name.")
ap.add_argument("--rear-camera-x", type=float, default=None,
                help="Longitudinal position in metres of every vehicle's rear camera (the camera with yaw 180 in "
                     "perception.camera.positions). The scenario default of -1.5 is inside the body of the Nissan "
                     "Patrol (half length 2.3 m), where the camera sees the spare wheel. Recorded as "
                     "config_rear_camera_x; not part of the run directory name.")
ap.add_argument("--lidar-z", type=float, default=None,
                help="Height in metres of every vehicle LiDAR above the vehicle's origin (perception.lidar.mount_z). "
                     "The code default is 1.9, which is 4 cm above the roof of the Nissan Patrol. Recorded as "
                     "config_lidar_z; not part of the run directory name.")
ap.add_argument("--lidar-points-per-second", type=int, default=None,
                help="Points per second of every vehicle LiDAR (perception.lidar.points_per_second); the points of one "
                     "sweep are this value over the rotation frequency. Recorded as config_lidar_points_per_second; "
                     "not part of the run directory name.")
ap.add_argument("--lidar-noise-std", type=float, default=None,
                help="LiDAR range noise standard deviation in metres (CARLA noise_stddev) for every LiDAR of the "
                     "scenario, vehicles and RSUs. The scenario YAMLs carry 0.0; recorded as config_lidar_noise_std. "
                     "Not part of the run directory name: use a stamp of its own.")
ap.add_argument("--keep-visualize", action="store_true", default=False,
                help="Keep the YAML camera/lidar windows; by default every run is headless (visualize 0/false)")
ap.add_argument("--per-tick-age-log", action="store_true", default=False,
                help="Enable the per-tick, per-object age-at-use CSV "
                     "(edge.per_tick_age_log.enabled) for every edge in every run.")
ap.add_argument("--scenario-env", nargs="*", type=str, default=[],
                help="KEY=VALUE pairs exported to the run's scenario process (e.g. ONCOMING_SPEED=12 "
                     "TRIGGER_DIST=300 for the overtake scenario); recorded as config_scenario_env")
ap.add_argument("--no-output-timeout", type=float, default=300.0,
                help="Seconds without a line from the run before its process group is killed and the run "
                     "retried once on a fresh simulator (a simulator that dies mid-run otherwise hangs the runner)")
ap.add_argument("--run-timeout", type=float, default=1800.0,
                help="Wall-clock cap per run in seconds; same handling as --no-output-timeout")
args = ap.parse_args()

CARLA_BIN = "CarlaUE4-Linux-Shipping"      # running binary name
LAT_LIST  = args.latencies   or [None]    # keep original if empty
SPD_LIST  = args.speeds      or [None]
LOSS_LIST = args.packet_loss or [None]
BASE_LIST = args.baselines   or [None]    # None = use scenario as-is
GPS_NOISE_LIST   = args.gps_noise   or [None]
GPS_DROPOUT_LIST = args.gps_dropout or [None]
JITTER_LIST = args.jitter_std or [None]   # keep original if empty
MGR_TYPE_LIST = args.manager_types or [None]  # None = use YAML as-is
LAT_DIST = args.latency_distribution      # single value, not a sweep
NMS_THRESH_LIST = args.nms_threshold or [None]
EGO_COUNT_LIST = args.ego_counts or [None]
TS_NOISE_LIST = args.timestamp_noise or [None]
SELF_ID_RADIUS_LIST = args.self_id_radius or [None]
SEE_V2X_TRACE = args.see_v2x_trace          # single value, not a sweep
SEE_V2X_FILTER_LIST = args.see_v2x_filter or [None]
BACKHAUL_MU = args.backhaul_mu               # single value
BACKHAUL_SIGMA = args.backhaul_sigma         # single value
DISABLE_BACKHAUL = args.disable_backhaul     # single value
MAC_TYPE = args.mac_type                      # single value, not sweep
MAC_M_LIST = args.mac_M or [None]
MAC_PK_LIST = args.mac_p_keep or [None]
SEED = args.seed                              # single value

# Parse compute-budget: accept floats or literal "None"
def _parse_budget(val):
    if val is None or val.lower() == "none":
        return None
    return float(val)

BUDGET_LIST = [_parse_budget(v) for v in args.compute_budget] if args.compute_budget else [None]

# Anchoring sweep list
if args.anchoring == "both":
    ANCHOR_LIST = [True, False]
elif args.anchoring == "on":
    ANCHOR_LIST = [True]
elif args.anchoring == "off":
    ANCHOR_LIST = [False]
else:
    ANCHOR_LIST = [None]  # don't touch anchoring config

TOTAL_RUNS = (len(BASE_LIST) * len(MGR_TYPE_LIST) * len(ANCHOR_LIST) * len(LAT_LIST)
              * len(SPD_LIST) * len(LOSS_LIST) * len(GPS_NOISE_LIST) * len(GPS_DROPOUT_LIST)
              * len(BUDGET_LIST) * len(JITTER_LIST) * len(NMS_THRESH_LIST)
              * len(EGO_COUNT_LIST) * len(TS_NOISE_LIST) * len(SELF_ID_RADIUS_LIST)
              * len(SEE_V2X_FILTER_LIST) * len(MAC_M_LIST) * len(MAC_PK_LIST)
              * args.repetitions)

# ───────────────────────── paths ──────────────────────────────────────────
ROOT        = Path(__file__).resolve().parent
CFG_DIR     = ROOT / "ecav/scenario_testing/config_yaml"

def _parse_kv(items):
    out = {}
    for it in items:
        k, _, v = it.partition("=")
        if not k or not _:
            raise SystemExit(f"--edge-kv expects key=value, got {it!r}")
        vl = v.lower()
        if vl in ("true", "false"):
            out[k] = (vl == "true")
        else:
            try:
                out[k] = int(v)
            except ValueError:
                try:
                    out[k] = float(v)
                except ValueError:
                    out[k] = v
    return out
EDGE_KV = _parse_kv(args.edge_kv)
BEHAVIOR_KV = _parse_kv(args.behavior_kv)
STAMP = args.stamp if args.stamp else (datetime.now().strftime("%Y%m%d_%H%M%S"))
EXP_ROOT    = ROOT / "experiment_results" / args.scenario / STAMP
OUT_BASE    = ROOT / "ecav/scenario_testing/evaluation_outputs"
LOG_DIR     = ROOT / "logs"
LOG_DIR.mkdir(exist_ok=True)
LIVE_LOG    = LOG_DIR / f"run_{STAMP}.log"
LATEST_LOG  = LOG_DIR / "latest.log"
# Symlink logs/latest.log → current run log for easy tailing
LATEST_LOG.unlink(missing_ok=True)
LATEST_LOG.symlink_to(LIVE_LOG.name)

print(f"\n  Results under: {EXP_ROOT}", flush=True)
print(f"  Live log:      {LIVE_LOG}", flush=True)
print(f"  Tail with:     tail -f {LATEST_LOG}", flush=True)
print(f"  Total runs: {TOTAL_RUNS}\n", flush=True)

# ───────────────── CARLA watchdog helpers ────────────────────────────────
CARLA_SH   = Path.home() / "carla-0.9.15/CarlaUE4.sh"
CARLA_PORT = int(args.carla_port)
_CARLA_PROC = None   # handle of the server this runner started; kills are anchored to it
_LIVE_RUN = [None]   # the run in flight, so an interrupted sweep takes it down with it

def oncoming_speed_for(ego_kmh: int) -> float:
    """Return Lincoln target speed in m/s (WaypointFollower uses m/s).

    The Lincoln spawns at X=-35 and drives west to X=-84.8 (ego lane
    center, 49.8 m).  With WaypointFollower accel ~5 m/s² the Lincoln
    needs ~18 m to reach 13.4 m/s (48 km/h).

    ONCOMING_SPEED_MPS env var overrides the default (boundary-scenario
    sweeps that need faster cross-traffic to expose the collision boundary).
    """
    import os
    return float(os.environ.get("ONCOMING_SPEED_MPS", 13.4))

def carla_running() -> bool:
    """True if server proc exists AND port answers."""
    try:
        ok_proc = subprocess.run(["pgrep", "-f", f"{CARLA_BIN}.*-carla-port={CARLA_PORT}(\\s|$)"], stdout=subprocess.DEVNULL).returncode == 0
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(0.5)
            ok_port = s.connect_ex(("127.0.0.1", CARLA_PORT)) == 0
        return ok_proc and ok_port
    except Exception:
        return False

def start_carla():
    print("    (re)starting CARLA ...", flush=True)
    global _CARLA_PROC
    _CARLA_PROC = subprocess.Popen([str(CARLA_SH), "-RenderOffScreen", f"-carla-port={CARLA_PORT}"],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    while time.time() - t0 < 120:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(0.5)
            if s.connect_ex(("127.0.0.1", CARLA_PORT)) == 0:
                print("      CARLA ready", flush=True)
                time.sleep(3)  # let the RPC layer settle past port-open
                return
        time.sleep(1)
    raise RuntimeError(f"CARLA failed to open port {CARLA_PORT} within 120 s")

def kill_carla():
    """Stop only the CARLA server bound to CARLA_PORT (the one this runner started)."""
    print("    stopping CARLA ...", flush=True)
    pat = f"{CARLA_BIN}.*-carla-port={CARLA_PORT}(\\s|$)"
    subprocess.run(["pkill", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if _CARLA_PROC is not None and _CARLA_PROC.poll() is None:
        try:
            _CARLA_PROC.terminate()
        except Exception:
            pass
    t0 = time.time()
    while time.time() - t0 < 15:
        subprocess.run(["pkill", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(0.5)
            if s.connect_ex(("127.0.0.1", CARLA_PORT)) != 0:
                print("      CARLA stopped", flush=True)
                return
        time.sleep(1)
    print("      (timeout - continuing anyway)", flush=True)

# ───────────────────── YAML helpers ──────────────────────────────────────
def get_cfg_file(baseline, ego_count=None):
    """Get the YAML config file path for a given baseline and ego count."""
    if baseline is None:
        name = args.scenario
    else:
        name = f"{args.scenario}_{baseline}"
    if ego_count is not None and ego_count > 1:
        name = f"{name}_{ego_count}ego"
    return CFG_DIR / f"{name}.yaml"

def load_original_cfg(baseline):
    """Load and return the original YAML config for a baseline."""
    cfg_file = get_cfg_file(baseline)
    if not cfg_file.exists():
        raise FileNotFoundError(f"Config not found: {cfg_file}")
    with cfg_file.open() as f:
        return yaml.safe_load(f)

def _patch_vehicle_localization(vehicle, gps_noise, gps_dropout):
    """Apply GPS noise and dropout settings to a single vehicle dict."""
    if gps_noise is not None:
        loc = vehicle.setdefault("sensing", {}).setdefault("localization", {})
        gnss = loc.setdefault("gnss", {})
        print(f"    setting GPS noise_lat/lon_stddev to {gps_noise}")
        gnss["noise_lat_stddev"] = gps_noise
        gnss["noise_lon_stddev"] = gps_noise
    if gps_dropout is not None:
        loc = vehicle.setdefault("sensing", {}).setdefault("localization", {})
        gnss = loc.setdefault("gnss", {})
        print(f"    setting GPS dropout rate to {gps_dropout}%")
        gnss["gnss_dropout_pct"] = gps_dropout


_SENTINEL = object()  # default: "not sweeping compute budget"

def patch_yaml(d, latency_ms, speed_kmh, packet_loss, anchoring,
               gps_noise=None, gps_dropout=None, compute_budget=_SENTINEL,
               jitter_std_ms=None, latency_distribution=None,
               manager_type=None, nms_threshold=None, timestamp_noise_ms=None,
               self_id_radius=None,
               see_v2x_trace=None, see_v2x_filter=None,
               backhaul_mu=None, backhaul_sigma=None,
               disable_backhaul=False,
               mac_type=None, mac_M=None, mac_p_keep=None, seed=None,
               per_tick_age_log=False, rep=0):
    """Updates the YAML dictionary with the current sweep parameters.

    *compute_budget*: float (ms) or None (unlimited).  The default
    sentinel ``_SENTINEL`` means "not part of this sweep, leave config
    as-is".
    *jitter_std_ms*: float (ms) or None.  Sets edge jitter_std in seconds.
    *latency_distribution*: str or None.  Sets edge latency_distribution model.
    *manager_type*: str or None.  Overrides edge manager_type for every edge.
    *nms_threshold*: float (m) or None.  Sets cross_camera_nms_threshold.
    *timestamp_noise_ms*: float (ms) or None.  Sets timestamp_noise_ms.
    *self_id_radius*: float (m) or None.  Sets self_id_radius.
    *see_v2x_trace*: str or None.  Explicit path to SEE-V2X merged_latency.csv.
    *see_v2x_filter*: str or None.  Filter expression for SEE-V2X trace.
    *backhaul_mu*: float or None.  Backhaul log-normal mu parameter.
    *backhaul_sigma*: float or None.  Backhaul log-normal sigma parameter.
    *disable_backhaul*: bool.  If True, skip backhaul component.
    """
    edge_present = bool(d.get("scenario", {}).get("edge_list", []))
    if edge_present:
        for edge in d["scenario"]["edge_list"]:
            # Override edge manager type
            if manager_type is not None:
                print(f"    setting manager_type to {manager_type}")
                edge["manager_type"] = manager_type
            if per_tick_age_log:
                blk = dict(edge.get("per_tick_age_log") or {})
                blk["enabled"] = True
                edge["per_tick_age_log"] = blk
            if latency_ms is not None:
                print(f"    setting edge latency to {latency_ms/1000.0} s")
                edge["latency"] = latency_ms / 1000.0

            # Set both uplink and downlink loss to the same value
            if packet_loss is not None:
                print(f"    setting packet loss to {packet_loss}%")
                edge["uplink_packet_loss_pct"] = packet_loss
                edge["downlink_packet_loss_pct"] = packet_loss

            # Set anchoring flag
            if anchoring is not None:
                print(f"    setting anchoring to {anchoring}")
                edge["anchoring"] = anchoring

            # Set compute budget (None = unlimited, float = ms cap)
            if compute_budget is not _SENTINEL:
                if compute_budget is not None:
                    print(f"    setting compute_budget_ms to {compute_budget}")
                    edge["compute_budget_ms"] = compute_budget
                else:
                    print("    setting compute_budget_ms to None (unlimited)")
                    edge.pop("compute_budget_ms", None)

            # Set jitter std
            if jitter_std_ms is not None:
                print(f"    setting jitter_std to {jitter_std_ms/1000.0} s")
                edge["jitter_std"] = jitter_std_ms / 1000.0

            # Set latency distribution model
            if latency_distribution is not None:
                print(f"    setting latency_distribution to {latency_distribution}")
                edge["latency_distribution"] = latency_distribution

            # Set timestamp noise (clock skew)
            if timestamp_noise_ms is not None:
                print(f"    setting timestamp_noise_ms to {timestamp_noise_ms}")
                edge["timestamp_noise_ms"] = timestamp_noise_ms

            for _k, _v in EDGE_KV.items():
                print(f"    setting edge {_k} to {_v!r}")
                edge[_k] = _v
            if args.see_v2x_replay:
                print(f"    setting see_v2x_replay to {args.see_v2x_replay}")
                edge["see_v2x_replay"] = args.see_v2x_replay

            # Set self-ID radius
            if self_id_radius is not None:
                print(f"    setting self_id_radius to {self_id_radius}")
                edge["self_id_radius"] = self_id_radius

            # SEE-V2X trace configuration
            if see_v2x_trace is not None:
                print(f"    setting see_v2x_trace to {see_v2x_trace}")
                edge["see_v2x_trace"] = see_v2x_trace
            if see_v2x_filter is not None:
                print(f"    setting see_v2x_filter to {see_v2x_filter}")
                edge["see_v2x_filter"] = see_v2x_filter
            if backhaul_mu is not None:
                print(f"    setting backhaul_mu to {backhaul_mu}")
                edge["backhaul_mu"] = backhaul_mu
            if backhaul_sigma is not None:
                print(f"    setting backhaul_sigma to {backhaul_sigma}")
                edge["backhaul_sigma"] = backhaul_sigma
            if disable_backhaul:
                print("    disabling backhaul")
                edge["disable_backhaul"] = True

            # MAC model configuration
            if mac_type is not None:
                mac_block = edge.setdefault("mac", {})
                mac_block["type"] = mac_type
                mac_block["seed"] = seed or 0
                print(f"    setting mac.type to {mac_type}, mac.seed to {seed or 0}")
            if mac_M is not None:
                mac_block = edge.setdefault("mac", {})
                mac_block["M"] = mac_M
                print(f"    setting mac.M to {mac_M}")
            if mac_p_keep is not None:
                mac_block = edge.setdefault("mac", {})
                mac_block["p_keep"] = mac_p_keep
                print(f"    setting mac.p_keep to {mac_p_keep}")

            # Set cross-camera NMS threshold for each vehicle's perception
            if nms_threshold is not None:
                print(f"    setting cross_camera_nms_threshold to {nms_threshold}")
                for veh in edge.get("vehicles", []):
                    perc = veh.setdefault("sensing", {}).setdefault("perception", {})
                    perc["cross_camera_nms_threshold"] = nms_threshold

            # Patch GPS noise / dropout for every vehicle in the edge
            for veh in edge.get("vehicles", []):
                _patch_vehicle_localization(veh, gps_noise, gps_dropout)

    # Scale ScenarioRunner watchdog timeout by vehicle count.
    # With many vehicles the CARLA tick time grows (each has 4 cameras to
    # render), and the ScenarioRunner subprocess may receive tick updates
    # with large gaps.  Use a generous timeout to avoid watchdog fires
    # during the spawning phase.  The main process has its own MAX_STEP
    # guard so this timeout is just a safety net.
    if edge_present:
        n_vehicles = sum(len(e.get("vehicles", [])) for e in d["scenario"]["edge_list"])
        if n_vehicles > 4:
            sr_timeout = max(300, n_vehicles * 20)
            d.setdefault("scenario_runner", {})["timeout"] = sr_timeout

    # Also handle single_cav_list (non-edge scenarios)
    if gps_noise is not None or gps_dropout is not None:
        for veh in d.get("scenario", {}).get("single_cav_list", []):
            _patch_vehicle_localization(veh, gps_noise, gps_dropout)

    # CARLA port for this campaign: the client and the scenario runner must agree with the server
    if isinstance(d.get("world"), dict):
        d["world"]["client_port"] = CARLA_PORT
    for _sec in d.values():
        if isinstance(_sec, dict) and "configFile" in _sec and "port" in _sec:
            _sec["port"] = CARLA_PORT
    if BEHAVIOR_KV:
        # Control policy knobs on every CAV's behavior block (edge members
        # and single_cav_list alike), so every vehicle drives the same policy.
        def _behaviors(node):
            if isinstance(node, dict):
                for k, v in node.items():
                    if k == "behavior" and isinstance(v, dict):
                        for bk, bv in BEHAVIOR_KV.items():
                            v[bk] = bv
                    else:
                        _behaviors(v)
            elif isinstance(node, list):
                for v in node:
                    _behaviors(v)
        _behaviors(d)
        print(f"    setting behavior {BEHAVIOR_KV} on every CAV")

    if not args.keep_visualize:
        # Campaign hosts are headless; every camera/lidar window is disabled.
        def _headless(node):
            if isinstance(node, dict):
                for k, v in node.items():
                    if k == "camera" and isinstance(v, dict) and "visualize" in v:
                        v["visualize"] = 0
                    elif k == "lidar" and isinstance(v, dict) and "visualize" in v:
                        v["visualize"] = False
                    else:
                        _headless(v)
            elif isinstance(node, list):
                for v in node:
                    _headless(v)
        _headless(d)

    if args.vehicle_state is not None:
        n_veh = 0
        pos = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                pos += 1
                if (args.vehicle_state_from is not None and pos < args.vehicle_state_from) or \
                        (args.vehicle_state_to is not None and pos > args.vehicle_state_to):
                    continue  # this vehicle keeps camera and LiDAR perception
                perc = veh.setdefault("sensing", {}).setdefault("perception", {})
                perc["activate"] = False
                if args.vehicle_state in ("gt_visible", "gt_noisy", "gt_model"):
                    perc["deactivate_range_m"] = float(perc.get("lidar", {}).get("range", 50))
                    perc["deactivate_line_of_sight"] = True
                if args.gt_camera_coverage and args.vehicle_state != "gt_all":
                    perc["deactivate_camera_coverage"] = True
                if args.vehicle_state == "gt_noisy":
                    perc["deactivate_error_model"] = {"type": "independent", "p_miss": args.perception_noise[0],
                                                      "pos_sigma_m": args.perception_noise[1], "seed": (seed or 0) * 1000 + int(rep)}
                if args.vehicle_state == "gt_model":
                    perc["deactivate_error_model"] = {"type": "calibrated", "seed": (seed or 0) * 1000 + int(rep),
                                                      "file": os.path.abspath(args.perception_model)}
                n_veh += 1
        print(f"    vehicle state {args.vehicle_state}: perception off on {n_veh} of {pos} vehicles")

    if args.spawn_gap_jitter:
        import random as _random
        _rng = _random.Random(7919 * int(rep) + 13)
        _extra = {}          # lane (rounded start x) -> accumulated extra distance
        _drawn = []
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                sp = veh.get("spawn_position")
                if not sp:
                    continue
                lane = round(float(sp[0]))
                _extra[lane] = _extra.get(lane, 0.0) + _rng.uniform(0.0, float(args.spawn_gap_jitter))
                # the column heads north (yaw 90): farther behind is a smaller y
                sp = list(sp); sp[1] = round(float(sp[1]) - _extra[lane], 2); veh["spawn_position"] = sp
                _drawn.append(round(_extra[lane], 2))
        print(f"    start gaps: accumulated extra distance per follower {_drawn}")

    if args.camera_fov is not None:
        n_cam = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                cam = veh.setdefault("sensing", {}).setdefault("perception", {}).setdefault("camera", {})
                cam["fov"] = float(args.camera_fov); n_cam += 1
        print(f"    camera field of view {args.camera_fov} degrees on {n_cam} vehicles")

    if args.lidar_dropoff is not None:
        n_lid = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                lid = veh.setdefault("sensing", {}).setdefault("perception", {}).setdefault("lidar", {})
                lid["dropoff_general_rate"], lid["dropoff_intensity_limit"], lid["dropoff_zero_intensity"] = (float(x) for x in args.lidar_dropoff)
                n_lid += 1
        print(f"    LiDAR drop-off {args.lidar_dropoff} on {n_lid} vehicles")

    if args.camera_resolution is not None:
        n_cam = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                cam = veh.setdefault("sensing", {}).setdefault("perception", {}).setdefault("camera", {})
                cam["image_width"], cam["image_height"] = int(args.camera_resolution[0]), int(args.camera_resolution[1]); n_cam += 1
        print(f"    camera resolution {args.camera_resolution[0]} x {args.camera_resolution[1]} on {n_cam} vehicles")

    if args.detector_input_size is not None:
        d.setdefault("ml_manager", {})["yolo_input_size"] = int(args.detector_input_size)
        print(f"    detector input size {args.detector_input_size}")

    if args.local_compute is not None:
        lc = ({"delay": "measured", "occupancy": False} if str(args.local_compute).lower() == "measured"
              else {"delay": "fixed", "fixed_ms": float(args.local_compute), "occupancy": False})
        n_lc = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                veh.setdefault("sensing", {}).setdefault("perception", {})["local_compute"] = dict(lc); n_lc += 1
        print(f"    local computation timing {lc} on {n_lc} vehicles")

    if args.local_prediction_steps is not None:
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                veh.setdefault("local_tracker", {}).setdefault("predictor", {})["num_future_steps"] = int(args.local_prediction_steps)
        print(f"    local forecast horizon {args.local_prediction_steps} steps on every vehicle")

    if args.tm_traffic is not None:
        tmc = d.setdefault("carla_traffic_manager", {})
        # x and y limits, grid steps, vehicle count: 120 m around the route from (-85, -30) past the junction at (-85, 128)
        tmc["range"] = [[-205, 35, -60, 250, 7, 7, int(args.tm_traffic)]]; tmc["random"] = True
        tmc["ignore_lights_percentage"] = 100   # signals off for the background: vehicles at a red light queue and hold the test vehicle
        tmc["port"] = 8010     # 8000 is held by the scenario runner's traffic manager, which this process cannot step
        if args.tm_exclude:
            tmc["exclude_models"] = list(args.tm_exclude)
        if args.tm_keep_out:
            tmc["keep_out"] = [list(args.tm_keep_out)]
        print(f"    traffic manager background: {args.tm_traffic} driving vehicles, excluded models {args.tm_exclude}")

    if args.rear_camera_x is not None:
        n_cam = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                cam = veh.setdefault("sensing", {}).setdefault("perception", {}).setdefault("camera", {})
                pos = [list(p) for p in (cam.get("positions") or [])]
                for p in pos:
                    if abs(float(p[3])) == 180.0:
                        p[0] = float(args.rear_camera_x); n_cam += 1
                cam["positions"] = pos
        print(f"    rear camera at x = {args.rear_camera_x} m on {n_cam} vehicles")

    if args.lidar_z is not None:
        n_lid = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                lid = veh.setdefault("sensing", {}).setdefault("perception", {}).setdefault("lidar", {})
                lid["mount_z"] = float(args.lidar_z); n_lid += 1
        print(f"    LiDAR mount height {args.lidar_z} m on {n_lid} vehicles")

    if args.lidar_points_per_second is not None:
        n_lid = 0
        for edge in d.get("scenario", {}).get("edge_list", []):
            for veh in edge.get("vehicles", []):
                lid = veh.setdefault("sensing", {}).setdefault("perception", {}).setdefault("lidar", {})
                lid["points_per_second"] = int(args.lidar_points_per_second); n_lid += 1
        print(f"    LiDAR points per second {args.lidar_points_per_second} on {n_lid} vehicles")

    if args.lidar_noise_std is not None:
        # every LiDAR of the scenario (vehicles and RSUs) gets the same range noise
        def _lidar_noise(node):
            n = 0
            if isinstance(node, dict):
                for k, v in node.items():
                    if k == "lidar" and isinstance(v, dict) and "noise_stddev" in v:
                        v["noise_stddev"] = float(args.lidar_noise_std); n += 1
                    else:
                        n += _lidar_noise(v)
            elif isinstance(node, list):
                for v in node:
                    n += _lidar_noise(v)
            return n
        print(f"    setting lidar noise_stddev to {args.lidar_noise_std} m on {_lidar_noise(d)} LiDAR blocks")

    if speed_kmh is not None:
        if "edge_list" in d.get("scenario", {}):
            # Patch only the focal ego (vehicles[0]) — other egos keep default
            # speed. oncoming_speed_for() computes Lincoln timing for the focal
            # ego's approach only.
            beh = (d["scenario"]["edge_list"][0].setdefault("vehicles", [{}])[0]
                   .setdefault("behavior", {}))
        else:
            beh = (d["scenario"]["single_cav_list"][0].setdefault("behavior", {}))
        beh["max_speed"] = int(speed_kmh)

        oc_speed = oncoming_speed_for(speed_kmh)
        d.setdefault("scenario_runner", {})["openscenarioparams"] = [
            f"ego_vehicle_max_speed={int(speed_kmh)}",
            f"oncoming_vehicle_speed={oc_speed}"
        ]

# ───────────────────── single run helper ─────────────────────────────────
MIN_EDGE_FRAMES = 100   # a run shorter than this never reached the conflict: void
# The simulator stopped answering mid-run: the metrics file then describes a
# truncated run and reads as a success (2026-10-18, blind overtake smoke: 274
# edge frames, hero 9 m from its start). Such a run is void.
SIM_TIMEOUT_SIG = "time-out of 10000ms while waiting for the simulator"


def _log_has_sim_timeout(log_path: Path) -> bool:
    try:
        with log_path.open("rb") as fh:
            fh.seek(0, 2)
            fh.seek(max(0, fh.tell() - 262144))
            return SIM_TIMEOUT_SIG.encode() in fh.read()
    except OSError:
        return False


def _edge_frames(metrics) -> int:
    """Frames the (first) edge processed, as campaign_check counts them."""
    try:
        edges = list((metrics.get("edges") or {}).values())
        return int(edges[0].get("total_frames", 0)) if edges else 0
    except (AttributeError, TypeError, ValueError):
        return 0


def _run_completed(run_dir: Path) -> bool:
    """A run counts as done for --stamp resume only if its metrics file holds
    vehicle results and the edge processed at least MIN_EDGE_FRAMES frames.
    The runner writes a metrics file on the error path too (with an "error"
    key and no vehicles), and a run whose simulator timed out at the start
    wrote a metrics file reading success after four ticks (2026-10-15);
    both are redone."""
    p = run_dir / "simulation_metrics.json"
    if not p.exists():
        return False
    try:
        m = json.loads(p.read_text())
    except (OSError, ValueError):
        return False
    if _log_has_sim_timeout(run_dir / "runner_stdout.txt"):
        return False
    return "error" not in m and bool(m.get("vehicles")) and (
        "edges" not in m or _edge_frames(m) >= MIN_EDGE_FRAMES)


def run_once(baseline, anchoring, lat_ms, spd_kmh, loss, gps_noise, gps_dropout,
             compute_budget, jitter_std, mgr_type, rep,
             nms_threshold=None, ego_count=None, timestamp_noise=None,
             self_id_radius=None, see_v2x_filter=None,
             mac_type=None, mac_M=None, mac_p_keep=None, _retry=False):
    base_str = f"baseline_{baseline}" if baseline is not None else "baseline_default"
    anchor_str = f"anchoring_{'on' if anchoring else 'off'}" if anchoring is not None else "anchoring_default"
    lat_str = f"lat_{int(lat_ms)}" if lat_ms is not None else "lat_orig"
    spd_str = f"spd_{spd_kmh}" if spd_kmh is not None else "spd_orig"
    loss_str = f"loss_{int(loss)}" if loss is not None else "loss_orig"
    gnoise_str = f"gnoise_{gps_noise}" if gps_noise is not None else "gnoise_orig"
    gdrop_str = f"gdrop_{int(gps_dropout)}" if gps_dropout is not None else "gdrop_orig"
    budget_str = f"budget_{int(compute_budget)}" if compute_budget is not None else "budget_unlim"
    jitter_str = f"jitter_{jitter_std}" if jitter_std is not None else "jitter_orig"
    mgr_str = f"mgr_{mgr_type}" if mgr_type is not None else "mgr_default"
    nms_str = f"nms_{nms_threshold}" if nms_threshold is not None else ""
    ego_str = f"ego_{ego_count}" if ego_count is not None else ""
    tsnoise_str = f"tsnoise_{timestamp_noise}" if timestamp_noise is not None else ""
    sidr_str = f"sidr_{self_id_radius}" if self_id_radius is not None else ""
    v2x_str = f"v2x_{see_v2x_filter.replace('=','')}" if see_v2x_filter is not None else ""
    mac_str = f"mac_{mac_type}" if mac_type is not None else ""
    macM_str = f"macM_{mac_M}" if mac_M is not None else ""
    macpk_str = f"macpk_{mac_p_keep}" if mac_p_keep is not None else ""
    kv_str = "_".join(f"{k}-{v}" for k, v in sorted(EDGE_KV.items())) if EDGE_KV else ""
    if BEHAVIOR_KV:
        kv_str = "_".join(x for x in [kv_str, "_".join(f"{k}-{v}" for k, v in sorted(BEHAVIOR_KV.items()))] if x)

    # Build config component string (filter out empty)
    config_parts = [lat_str, loss_str, gnoise_str, gdrop_str, budget_str, jitter_str]
    for extra in [nms_str, ego_str, tsnoise_str, sidr_str, v2x_str,
                  mac_str, macM_str, macpk_str, kv_str]:
        if extra:
            config_parts.append(extra)
    config_dir = "_".join(config_parts)

    run_dir = EXP_ROOT / f"speed_{spd_str}" / base_str / mgr_str / anchor_str / config_dir / f"run_{rep}"
    if _run_completed(run_dir):
        print(f"    skip (done): {run_dir.relative_to(EXP_ROOT)}", flush=True)
        return "skipped"
    run_dir.mkdir(parents=True, exist_ok=True)

    eval_name = f"{base_str}_{mgr_str}_{anchor_str}_{spd_str}_{config_dir}_rep_{rep}"
    if len(eval_name.encode()) > 240:
        # A path component holds at most 255 bytes; two edge kvs plus the
        # behaviour kvs push this scratch name past it (faults stage, Oct 21).
        # The run directory keeps the full configuration; this directory
        # only has to be unique, so the configuration part is hashed.
        eval_name = (f"{base_str}_{mgr_str}_{anchor_str}_{spd_str}_{lat_str}_"
                     f"{hashlib.md5(config_dir.encode()).hexdigest()[:12]}_rep_{rep}")
    eval_dir = OUT_BASE / STAMP / eval_name
    eval_dir.mkdir(parents=True, exist_ok=True)

    # Use the baseline-specific scenario name, with ego count suffix
    scenario_name = f"{args.scenario}_{baseline}" if baseline is not None else args.scenario
    if ego_count is not None and ego_count > 1:
        scenario_name = f"{scenario_name}_{ego_count}ego"
    cmd = [sys.executable, "ecav.py", "-t", scenario_name, "--apply_ml", "--output_dir", str(eval_dir)]
    _env = dict(os.environ)
    _env["ECAV_RUN_REP"] = str(rep)      # repetition number, for scenario knobs that draw one value per repetition
    if args.cross_trigger_dist is not None:
        _env["CROSS_TRIGGER_DIST"] = str(args.cross_trigger_dist)
    for kv in args.scenario_env:
        k, _, v = kv.partition("=")
        if k:
            _env[k] = v
    if os.environ.get("ECAV_PROFILE"):
        # ECAV_PROFILE=1: cProfile the main process; profile.pstats lands in the run dir
        cmd = [sys.executable, "-m", "cProfile", "-o", str(run_dir / "profile.pstats")] + cmd[1:]

    run_log = run_dir / "runner_stdout.txt"
    with run_log.open("w") as log_f:
        log_f.write(f"CMD: {' '.join(cmd)}\n\n")
        log_f.flush()
        # Stream stdout+stderr to both the per-run log and the shared live log
        with LIVE_LOG.open("a") as live_f:
            header = f"\n{'='*60}\n  {base_str} {mgr_str} {anchor_str} {lat_str} {loss_str} rep={rep}\n  CMD: {' '.join(cmd)}\n{'='*60}\n"
            live_f.write(header)
            live_f.flush()
            # The run gets its own session, so a watchdog kill also reaches the
            # scenario runner and the orchestration server it spawns.
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, encoding="utf-8", errors="replace", env=_env,
                                    start_new_session=True)
            _LIVE_RUN[0] = proc

            def _sink(line):
                log_f.write(line)
                live_f.write(line)
                live_f.flush()
            watchdog_reason = stream_with_watchdog(proc, _sink, args.no_output_timeout, args.run_timeout)
            _LIVE_RUN[0] = None
        log_f.write(f"\nRET: {proc.returncode}\n")
        if watchdog_reason:
            # a killed run is void; no earlier metrics file may stand in for it
            (eval_dir / "simulation_metrics.json").unlink(missing_ok=True)
            print(f"    watchdog: {watchdog_reason}", flush=True)

    try:
        shutil.copytree(eval_dir, run_dir / "evaluation_output", dirs_exist_ok=True)
        with (eval_dir / "simulation_metrics.json").open() as f:
            metrics = json.load(f)
        if "edges" in metrics and _edge_frames(metrics) < MIN_EDGE_FRAMES:
            # the simulator answered too late for the run to happen; same
            # handling as a run with no metrics (restart the simulator, retry once)
            raise RuntimeError(f"short run: {_edge_frames(metrics)} edge frames")
        if _log_has_sim_timeout(run_log):
            raise RuntimeError(f"simulator time-out mid-run after {_edge_frames(metrics)} edge frames")
    except Exception as e:
        # One retry for a run that produced no metrics (a map load that timed
        # out while the simulator was still tearing the previous run down is
        # the usual cause); the retry restarts the simulator first.
        if not _retry:
            print(f"    run produced no metrics ({str(e)[:80]}); restarting CARLA and retrying once", flush=True)
            kill_carla(); start_carla()
            return run_once(baseline, anchoring, lat_ms, spd_kmh, loss, gps_noise, gps_dropout,
                            compute_budget, jitter_std, mgr_type, rep,
                            nms_threshold=nms_threshold, ego_count=ego_count, timestamp_noise=timestamp_noise,
                            self_id_radius=self_id_radius, see_v2x_filter=see_v2x_filter,
                            mac_type=mac_type, mac_M=mac_M, mac_p_keep=mac_p_keep, _retry=True)
        metrics = {"success_rate": 0.0, "error": str(e)}

    # Add config parameters to metrics file for easier analysis
    if baseline is not None: metrics["config_baseline"] = baseline
    if anchoring is not None: metrics["config_anchoring"] = anchoring
    if lat_ms is not None: metrics["config_latency_ms"] = lat_ms
    if spd_kmh is not None: metrics["config_speed_kmh"] = spd_kmh
    if loss is not None: metrics["config_packet_loss_pct"] = loss
    if gps_noise is not None: metrics["config_gps_noise_stddev"] = gps_noise
    if args.lidar_noise_std is not None: metrics["config_lidar_noise_std"] = args.lidar_noise_std
    if args.lidar_points_per_second is not None: metrics["config_lidar_points_per_second"] = args.lidar_points_per_second
    if args.lidar_z is not None: metrics["config_lidar_z"] = args.lidar_z
    if args.rear_camera_x is not None: metrics["config_rear_camera_x"] = args.rear_camera_x
    if args.tm_traffic is not None: metrics["config_tm_traffic"] = args.tm_traffic
    if args.tm_exclude: metrics["config_tm_exclude"] = list(args.tm_exclude)
    if args.vehicle_state is not None: metrics["config_vehicle_state"] = args.vehicle_state
    if args.vehicle_state_from is not None: metrics["config_vehicle_state_from"] = args.vehicle_state_from
    if args.vehicle_state_to is not None: metrics["config_vehicle_state_to"] = args.vehicle_state_to
    if args.camera_fov is not None: metrics["config_camera_fov"] = args.camera_fov
    if args.camera_resolution is not None: metrics["config_camera_resolution"] = list(args.camera_resolution)
    if args.lidar_dropoff is not None: metrics["config_lidar_dropoff"] = list(args.lidar_dropoff)
    if args.detector_input_size is not None: metrics["config_detector_input_size"] = args.detector_input_size
    if args.local_compute is not None: metrics["config_local_compute"] = args.local_compute
    if args.spawn_gap_jitter: metrics["config_spawn_gap_jitter"] = args.spawn_gap_jitter
    if args.gt_camera_coverage: metrics["config_gt_camera_coverage"] = True
    if args.perception_noise is not None: metrics["config_perception_noise"] = list(args.perception_noise)
    if args.perception_model is not None: metrics["config_perception_model"] = args.perception_model
    if args.local_prediction_steps is not None: metrics["config_local_prediction_steps"] = args.local_prediction_steps
    if gps_dropout is not None: metrics["config_gps_dropout_pct"] = gps_dropout
    metrics["config_compute_budget_ms"] = compute_budget  # None = unlimited
    if mgr_type is not None: metrics["config_manager_type"] = mgr_type
    if jitter_std is not None: metrics["config_jitter_std_ms"] = jitter_std
    if LAT_DIST is not None: metrics["config_latency_distribution"] = LAT_DIST
    if nms_threshold is not None: metrics["config_nms_threshold"] = nms_threshold
    if ego_count is not None: metrics["config_ego_count"] = ego_count
    if EDGE_KV: metrics["config_edge_kv"] = dict(EDGE_KV)
    if BEHAVIOR_KV: metrics["config_behavior_kv"] = dict(BEHAVIOR_KV)
    if args.see_v2x_replay: metrics["config_see_v2x_replay"] = args.see_v2x_replay
    if args.cross_trigger_dist is not None: metrics["config_cross_trigger_dist"] = args.cross_trigger_dist
    if args.scenario_env: metrics["config_scenario_env"] = dict(kv.partition("=")[::2] for kv in args.scenario_env if "=" in kv)
    try:  # the scenario file's step cap, so the reduction knows what "completed" means
        import re as _re
        _m = _re.search(r"^MAX_STEP\s*=\s*(\d+)", (Path("ecav/scenario_testing") / f"{scenario_name}.py").read_text(), _re.M)
        if _m: metrics["config_max_step"] = int(_m.group(1))
        _senv = dict(kv.partition("=")[::2] for kv in (args.scenario_env or []) if "=" in kv)
        if _senv.get("SCENARIO_MAX_STEP"): metrics["config_max_step"] = int(float(_senv["SCENARIO_MAX_STEP"]))
    except Exception:
        pass
    if timestamp_noise is not None: metrics["config_timestamp_noise_ms"] = timestamp_noise
    if self_id_radius is not None: metrics["config_self_id_radius"] = self_id_radius
    if see_v2x_filter is not None: metrics["config_see_v2x_filter"] = see_v2x_filter
    if SEE_V2X_TRACE is not None: metrics["config_see_v2x_trace"] = SEE_V2X_TRACE
    if BACKHAUL_MU is not None: metrics["config_backhaul_mu"] = BACKHAUL_MU
    if BACKHAUL_SIGMA is not None: metrics["config_backhaul_sigma"] = BACKHAUL_SIGMA
    if DISABLE_BACKHAUL: metrics["config_disable_backhaul"] = True
    if SEED is not None: metrics["config_seed"] = SEED
    if mac_type is not None: metrics["config_mac_type"] = mac_type
    if mac_M is not None: metrics["config_mac_M"] = mac_M
    if mac_p_keep is not None: metrics["config_mac_p_keep"] = mac_p_keep
    if args.per_tick_age_log: metrics["config_per_tick_age_log"] = True
    (run_dir / "simulation_metrics.json").write_text(json.dumps(metrics, indent=2))

# ───────────────────── backup all relevant YAMLs ─────────────────────────
# Backup each baseline's YAML (and multi-ego variants) so we can patch and restore.
# Key: (baseline, ego_count) tuple → (cfg_file, bak_file, original_cfg)
yaml_backups = {}
for baseline in BASE_LIST:
    for ego_count in EGO_COUNT_LIST:
        cfg_file = get_cfg_file(baseline, ego_count)
        bak_file = cfg_file.with_suffix(".yaml.bak")
        if cfg_file.exists():
            shutil.copy(cfg_file, bak_file)
            with bak_file.open() as f:
                original = yaml.safe_load(f)
            yaml_backups[(baseline, ego_count)] = (cfg_file, bak_file, original)
        else:
            # Only warn if this combo will actually be used
            if ego_count is not None and ego_count > 1:
                print(f"WARNING: Multi-ego config not found: {cfg_file}", flush=True)
            elif ego_count is None or ego_count == 1:
                print(f"WARNING: Config file not found: {cfg_file}", flush=True)

# ───────────────────── sweep loop ────────────────────────────────────────
_SWEEP_DIMS = list(itertools.product(
    BASE_LIST, MGR_TYPE_LIST, ANCHOR_LIST, LAT_LIST, SPD_LIST,
    LOSS_LIST, GPS_NOISE_LIST, GPS_DROPOUT_LIST, BUDGET_LIST,
    JITTER_LIST, NMS_THRESH_LIST, EGO_COUNT_LIST, TS_NOISE_LIST,
    SELF_ID_RADIUS_LIST, SEE_V2X_FILTER_LIST,
    MAC_M_LIST, MAC_PK_LIST,
    range(1, args.repetitions + 1)))

# Set seed if specified
if SEED is not None:
    import random as _rnd
    _rnd.seed(SEED)
    print(f"  Random seed set to {SEED}", flush=True)

try:
    for run_idx, (baseline, mgr_type, anchor, lat, spd, loss, gnoise,
                  gdrop, cbudget, jitter, nms_thresh, ego_count,
                  ts_noise, sidr, v2x_filter,
                  mac_m, mac_pk, rep) in enumerate(_SWEEP_DIMS, 1):
        # Look up the correct YAML: ego_count>1 uses ego-specific YAML,
        # ego_count=1 or None uses base YAML.  get_cfg_file() handles this.
        backup_key = (baseline, ego_count)
        if backup_key not in yaml_backups:
            # Fall back: ego_count=1 might be stored as (baseline, None) or vice versa
            fallback_key = (baseline, None)
            if fallback_key not in yaml_backups:
                print(f"  Skipping baseline '{baseline}' ego={ego_count} (no config found)", flush=True)
                continue
            backup_key = fallback_key

        cfg_file, _, original_cfg = yaml_backups[backup_key]

        anchor_label = "default" if anchor is None else ("on" if anchor else "off")
        base_label = baseline if baseline else "default"
        mgr_label = mgr_type if mgr_type is not None else "default"
        v2x_label = v2x_filter if v2x_filter is not None else "none"
        mac_m_label = mac_m if mac_m is not None else "default"
        mac_pk_label = mac_pk if mac_pk is not None else "default"
        print(f"-> Run {run_idx}/{TOTAL_RUNS}: baseline={base_label} mgr={mgr_label} "
              f"anchoring={anchor_label} "
              f"lat={lat} spd={spd} loss={loss} gps_noise={gnoise} gps_dropout={gdrop} "
              f"budget={cbudget} jitter={jitter} nms={nms_thresh} ego={ego_count} "
              f"ts_noise={ts_noise} sidr={sidr} v2x={v2x_label} "
              f"mac_M={mac_m_label} mac_pk={mac_pk_label} rep={rep}", flush=True)

        if not carla_running():
            start_carla()

        patched = copy.deepcopy(original_cfg)
        patch_yaml(patched, lat, spd, loss, anchor,
                   gps_noise=gnoise, gps_dropout=gdrop,
                   compute_budget=cbudget,
                   jitter_std_ms=jitter,
                   latency_distribution=LAT_DIST,
                   manager_type=mgr_type,
                   nms_threshold=nms_thresh,
                   timestamp_noise_ms=ts_noise,
                   self_id_radius=sidr,
                   see_v2x_trace=SEE_V2X_TRACE,
                   see_v2x_filter=v2x_filter,
                   backhaul_mu=BACKHAUL_MU,
                   backhaul_sigma=BACKHAUL_SIGMA,
                   disable_backhaul=DISABLE_BACKHAUL,
                   mac_type=MAC_TYPE,
                   mac_M=mac_m,
                   mac_p_keep=mac_pk,
                   seed=SEED,
                   per_tick_age_log=args.per_tick_age_log, rep=rep)
        with cfg_file.open("w") as f:
            yaml.safe_dump(patched, f, sort_keys=False)

        _res = run_once(baseline, anchor, lat, spd, loss, gnoise, gdrop,
                 cbudget, jitter, mgr_type, rep,
                 nms_threshold=nms_thresh, ego_count=ego_count,
                 timestamp_noise=ts_noise, self_id_radius=sidr,
                 see_v2x_filter=v2x_filter,
                 mac_type=MAC_TYPE, mac_M=mac_m, mac_p_keep=mac_pk)

        if _res != "skipped" and run_idx < TOTAL_RUNS and run_idx % 5 == 0:
            kill_carla()
            start_carla()
finally:
    if _LIVE_RUN[0] is not None and _LIVE_RUN[0].poll() is None:
        kill_session(_LIVE_RUN[0])
    # Restore all backed-up YAMLs (base and multi-ego variants)
    for (baseline, ego_count), (cfg_file, bak_file, _) in yaml_backups.items():
        if bak_file.exists():
            bak_file.replace(cfg_file)
    print("\nYAML(s) restored. Sweep completed.", flush=True)
