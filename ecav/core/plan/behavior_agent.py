# -*- coding: utf-8 -*-

"""Behavior planning module
"""

# Author: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib


import json
import math
import os
import random
import sys
import time
import logging
import ecav.logging_ecloud
import numpy as np
import carla
import copy

from ecav.core.common.misc import get_speed, positive, cal_distance_angle
from ecav.core.plan.collision_check import CollisionChecker
from ecav.core.plan.forecast_age import reindex_forecast_by_age
from ecav.core.plan.local_planner_behavior import LocalPlanner, RoadOption
from ecav.core.plan.global_route_planner import GlobalRoutePlanner
from ecav.core.plan.global_route_planner_dao import GlobalRoutePlannerDAO
from ecav.core.plan.planning_metrics import PlanningMetrics
from ecav.core.sensing.perception.obstacle_vehicle import ObstacleVehicle
from ecav.core.sensing.tracking.obstacle_trajectory import ObstacleTrajectory

from ecav.core.common.misc import distance_vehicle, draw_trajetory_points
from ecav.core.prediction.linear_predictor_manager import LinearPredictorManager

logger = logging.getLogger(__name__)

SET_DESTINATION_WAYPOINT_LIMIT = 16 # TODO: move to config

PATH_RESOLUTION = 0.1  # meters per path point (ds=0.1 in local_planner)

# a lane whose direction is within this angle of the vehicle heading is
# one the vehicle can be driving on
ROUTE_START_ALIGN_DEG = 60.0


def route_start_waypoint(carla_map, location, ego_yaw, route_waypoints):
    """
    Waypoint a new route is traced from.

    map.get_waypoint snaps to the nearest lane centre. Inside a junction the
    lanes of several roads overlap: at the Town03 road 24 exit, lanes 316/1,
    350/1 and 255/1 (running the other way) and 282/-1 and 271/-1 (crossing)
    pass within a metre of the hero's lane 263/-1. A route traced from one of
    those leads around the block; the planner then bends the path onto it and
    the vehicle leaves the road at low speed (policy_smoke 2026-10-14). The
    nearest lane is kept only when it points the way the vehicle is heading;
    otherwise the route starts from the first waypoint of the current route
    that is still ahead and aligned, and failing that from the nearest lane.

    Parameters
    ----------
    carla_map : carla.Map
    location : carla.Location
        Where the route starts (the vehicle position).
    ego_yaw : float or None
        Vehicle heading in degrees; None skips the alignment check.
    route_waypoints : list
        (waypoint, road_option) pairs of the current route, in order.
    """
    nearest = carla_map.get_waypoint(location)
    if ego_yaw is None:
        return nearest

    def aligned(wpt):
        diff = (wpt.transform.rotation.yaw - ego_yaw + 180.0) % 360.0 - 180.0
        return abs(diff) <= ROUTE_START_ALIGN_DEG

    if aligned(nearest):
        return nearest
    fx, fy = math.cos(math.radians(ego_yaw)), math.sin(math.radians(ego_yaw))
    for wpt, _ in route_waypoints:
        dx = wpt.transform.location.x - location.x
        dy = wpt.transform.location.y - location.y
        if dx * fx + dy * fy > 0.0 and aligned(wpt):
            logger.debug("route start: nearest lane %d/%d is not aligned with the heading, "
                         "starting from route waypoint %d/%d", nearest.road_id,
                         nearest.lane_id, wpt.road_id, wpt.lane_id)
            return wpt
    # No aligned route waypoint ahead either: take an adjacent driving lane
    # of the nearest one that points the way the vehicle is heading. The
    # global-route reset can fire while the vehicle is still in the opposing
    # lane of an overtake (its short overtake path is consumed before the
    # subject is passed); a route traced from that lane runs back behind the
    # vehicle, the planner steers a U-turn into it and leaves the road
    # (blind overtake, 2026-10-17: five of ten seeds at 300 ms, one at zero).
    for adj in (nearest.get_left_lane(), nearest.get_right_lane()):
        if adj is not None and adj.lane_type == carla.LaneType.Driving \
                and aligned(adj):
            logger.warning("route start: nearest lane %d/%d points against the "
                           "heading; starting from adjacent lane %d/%d",
                           nearest.road_id, nearest.lane_id, adj.road_id, adj.lane_id)
            return adj
    return nearest

def will_prediction_collide_with_ego(
    prediction,
    ego_path_x,
    ego_path_y,
    ego_path_yaw,
    ego_speed_mps,
    time_step=0.05,
    lateral_threshold=2.0,
    max_steps=25
):
    """
    Checks if the predicted trajectory intersects ego path, and returns TTC.

    Time-synchronizes both paths: at each future time step, compare the
    obstacle's predicted position with the ego's expected position along
    its planned path.

    Returns:
        (bool, float): (True, time_to_collision_in_sec) if collision likely, else (False, None).
    """
    pred_traj = prediction.predicted_trajectory[:max_steps]
    if not pred_traj or len(ego_path_x) < 2:
        return False, None

    for i, pred_transform in enumerate(pred_traj):
        pred_time = i * time_step
        ego_distance_ahead = ego_speed_mps * pred_time
        ego_idx = min(int(ego_distance_ahead / PATH_RESOLUTION), len(ego_path_x) - 1)

        ego_x = ego_path_x[ego_idx]
        ego_y = ego_path_y[ego_idx]

        pred_loc = pred_transform.location
        dx = pred_loc.x - ego_x
        dy = pred_loc.y - ego_y
        lateral_dist = (dx**2 + dy**2) ** 0.5

        if lateral_dist < lateral_threshold:
            return True, pred_time

    return False, None

class BehaviorAgent(object):
    """
    A modulized version of carla BehaviorAgent.

    Parameters
    ----------
    vehicle : carla.Vehicle
        The carla.Vehicle. We need this class to spawn our gnss and imu sensor.

    carla_map : carla.map
        The carla HD map for simulation world.

    config_yaml : dict
        The configuration dictionary of the localization module.

    Attributes
    ----------
    _ego_pos : carla.position
        Posiion of the ego vehicle.

    _ego_speed : float
        Speed of the ego vehicle.

    _map : carla.map
        The HD map of the current simulation world.

    max_speed : float
        The current speed limit of the ego vehicles.

    break_distance : float
        The current distance needed for ego vehicle to reach a steady stop.

    _collision_check : collisionchecker
        A collision check class to estimate the collision with front obstacle.

    ignore_traffic_light : boolean
        Boolean indicator of whether to ignore traffic light.

    overtake_allowed : boolean
        Boolean indicator of whether to allow overtake.

    _local_planner : LocalPlanner
        A carla local planner class for behavior planning.

    lane_change_allowed : boolean
        Boolean indicator of whether the lane change is allowed.

    white_list : list
        The white list contains all position of target
        platoon member for joining.

    obstacle_vehicles : list
        The list contains all obstacle vehicles nearby.

    objects : dict
        The dictionary that contains all kinds of objects nearby.

    debug_helper : PlanningMetrics
        The helper class that help with the debug functions.
    """

    def __init__(self, vehicle, carla_map, config_yaml, is_dist=False,
                 exit_on_destination=True, anchoring=False):

        self.vehicle = vehicle
        self._exit_on_destination = exit_on_destination
        self._anchoring = anchoring
        # ego pos(transform) and speed(km/h) retrieved from localization module
        self._ego_pos = None
        self._ego_speed = 0.0
        self._map = carla_map
        self._is_dist = is_dist

        # speed related, check yaml file to see the meaning
        self.max_speed = config_yaml['max_speed']
        self.tailgate_speed = config_yaml['tailgate_speed']
        self.speed_lim_dist = config_yaml['speed_lim_dist']
        self.speed_decrease = config_yaml['speed_decrease']

        # safety related
        self.safety_time = config_yaml['safety_time']
        # follow_gap_s (seconds, unset by default): time gap held behind a vehicle that moves ahead in the
        # same direction. Unset, the direct-observation check below treats every vehicle on the path within
        # collision_time_ahead as a hazard at its current position, whatever its speed, so a follower brakes
        # fully behind a lead that drives at its own speed and a column cannot hold a gap below that horizon.
        # Set, such a lead is left to the forecast check (which brakes when the gap would close within the
        # horizon) and to a speed cap that holds the gap.
        _fg = config_yaml.get('follow_gap_s', None)
        self.follow_gap_s = float(_fg) if _fg is not None else None
        self._follow_lead = None      # (bumper gap m, lead speed m/s) of the nearest moving lead this step
        self._follow_gaps = []        # bumper gap to the nearest object on the path, one entry per planning step
        self._follow_miss = 0         # planning steps since the object was last observed (its gap is coasted meanwhile)
        self._follow_obj = None       # the object the gap samples belong to
        self._follow_rate = 0.0       # its last closing speed, m/s
        self.emergency_param = config_yaml['emergency_param']
        # Hazard response while the RSS proper response is active:
        #   'stop'        -> emergency stop (target 0, brake 1.0), today's behaviour
        #   'speed_adapt' -> slow to speed_adapt_target_kmh and hold; the
        #                    <3 m floor in step 10 still stops for contact
        #   'ttc_graded'  -> deceleration graded by the predicted time to
        #                    collision: the target speed is max_speed scaled
        #                    by ttc / ttc_graded_horizon_s, so a distant
        #                    threat slows the ego a little and an imminent
        #                    one stops it (reviewer C's second control policy)
        self.hazard_response = config_yaml.get('hazard_response', 'stop')
        self.speed_adapt_target_kmh = float(
            config_yaml.get('speed_adapt_target_kmh', 15.0))
        self.ttc_graded_horizon_s = float(
            config_yaml.get('ttc_graded_horizon_s', 3.0))
        # Vehicle-side self exclusion (2026-10-19, Tyler): a prediction whose first point lies
        # within this radius of the ego centre is dropped whatever its id, so the hero's own
        # beacon republished under a rotating temporary id (blind overtake landing v3) is not
        # consumed as a foreign vehicle. 0 keeps the id-only filter of the campaign so far;
        # the rerun sets it through --behavior-kv self_exclusion_m=1.0 (inside the ego's body).
        self.self_exclusion_m = float(config_yaml.get('self_exclusion_m', 0.0))
        self._speed_adapt_hold = False
        self._graded_ttc_held = None   # (ttc, tick) of the last flagged hazard under ttc_graded
        # How many prediction modes (by score) the collision check sweeps
        # for multimodal predictors; 1 = argmax-only, 6 = full mode set.
        self.prediction_mode_top_k = config_yaml.get(
            'prediction_mode_top_k', 2)
        self.break_distance = 0
        self.ttc = 1000
        # collision checker
        time_ahead = config_yaml['collision_time_ahead']
        # Proximity margin of the path check (m) and whether consumed edge
        # forecasts are re-indexed to the present by their age
        # (ecav/core/plan/forecast_age.py). Both default on for every arm.
        self.proximity_check_m = float(config_yaml.get('proximity_check_m', 2.5))
        self.forecast_age_reindex = bool(config_yaml.get('forecast_age_reindex', True))
        # footprint_offset_m (unset: 0, centre points only): the forecast conflict test covers each vehicle with
        # its centre and one point this far ahead and behind along its path (collision_check.py)
        self.footprint_offset_m = float(config_yaml.get('footprint_offset_m', 0.0) or 0.0)
        self._collision_check = CollisionChecker(
            time_ahead=time_ahead,
            proximity_check_m=self.proximity_check_m,
            footprint_offset_m=self.footprint_offset_m)
        # Separate TTC threshold for candidate lane-change-path safety checks
        # (overtake_management's dry-run/commit calls, lane_change_management,
        # the return-to-lane check — all call collision_manager with
        # adjacent_check=True). collision_time_ahead is tuned for braking
        # distance against a STATIONARY hazard (e.g. Scenario B's ambulance,
        # ~44m at cruise speed); reusing it for a FAST-moving hazard in the
        # target lane (e.g. Scenario B's 18 m/s NPC) demands a proportionally
        # much larger physical gap (v*time_ahead) before the candidate path
        # is accepted, which can burn through most of the braking-distance
        # margin the ambulance check was tuned around. Defaults to 2.0s
        # (collision_time_ahead's own value before the run-10/11 stationary-
        # obstacle-specific bump to 4) — a conventional car-following/merge
        # safety gap, independent of how conservatively braking is tuned for
        # a stopped obstacle. Override via config_yaml['overtake_lane_safety_time_ahead'].
        self.overtake_lane_safety_time_ahead = config_yaml.get(
            'overtake_lane_safety_time_ahead', 2.0)
        self.ignore_traffic_light = config_yaml['ignore_traffic_light']
        self.overtake_allowed = config_yaml['overtake_allowed']
        # start_hold_ticks: the planner commands a stop for this many ticks
        # after it starts. The scenario runner creates its actors a few
        # seconds after the focal CAV starts ticking (the overtake's oncoming
        # cars appear about 70 ticks in), and a planner that commits before
        # they exist decides on an empty opposing lane. 0 keeps the old
        # behaviour; test_runner --behavior-kv start_hold_ticks=90 sets it.
        self.start_hold_ticks = int(config_yaml.get('start_hold_ticks', 0))
        self.overtake_allowed_origin = config_yaml['overtake_allowed']
        # Lateral acceleration the local planner allows in the sharpest bend
        # ahead (m/s^2); 5 caps a 13 m junction turn at about 8 m/s, 8 at
        # about 10 m/s (the April behaviour). Set per run with --behavior-kv.
        self.curv_lat_accel = float(config_yaml.get('curv_lat_accel', 5.0))
        self.overtake_counter = 0
        self.overtake_other_direction = False
        self.overtake_end_wpts = []
        self.ego_location_buffer = []
        # used to indicate whether a vehicle is on the planned path
        self.hazard_flag = False
        # RSS-inspired proper response state
        self._committed_brake_ttl = 0
        self._rss_threat_carla_id = -1
        self._rss_last_lateral_dist = 0.0
        self._rss_lateral_growing_ticks = 0
        # Step counter for AoI tracking (incremented each run_step call)
        self._step_count = 0
        # Global sim tick, set by VehicleManager before run_step. Used as the
        # brake trigger timestamp so AoI-at-use shares the edge clock with the
        # prediction's source_tick. Falls back to _step_count if unset.
        self._current_global_tick = None

        # route planner related
        self._global_planner = None
        self.start_waypoint = None
        self.end_waypoint = None
        self._sampling_resolution = config_yaml['sample_resolution']

        # intersection agent related
        self.light_state = "Red"
        self.light_id_to_ignore = -1
        self.stop_sign_wait_count = 0
        self.left_turn = False

        # trajectory planner
        self._local_planner = LocalPlanner(
            self, carla_map, config_yaml['local_planner'])

        # special behavior rlated
        self.car_following_flag = False
        # lane change allowed flag
        self.lane_change_allowed = True
        # a planned lane change refused by the adjacent-lane check
        self.lane_change_blocked = False
        # destination temp push flag
        self.destination_push_flag = 0

        # overtaking
        self.overtake_wait_time = 18    # TODO: make this a parameter
        self.overtake_wait_counter = self.overtake_wait_time
        self.do_overtake = False
        self.num_overtake_collisions = 0

        # white list of vehicle managers that the cav does not consider as
        # obstacles
        self.white_list = []
        self.obstacle_vehicles = []
        self.static_obstacles = []
        self.objects = {}

        # debug helper
        self.planning_metrics = PlanningMetrics(self.vehicle.id)
        # braking attribution: shared list between behavior_agent and planning_metrics
        self.brake_attributions = self.planning_metrics.brake_attributions
        # logger.debug message in debug mode
        self.debug = False if 'debug' not in \
                              config_yaml else config_yaml['debug']
        # CARLA debug shapes are rendered into the scene and every camera
        # sees them: the collision checker's drawn ego path and predicted
        # obstacle points covered the crossing car in the roadside cameras
        # and the detector lost it through the junction (2026-10-20). The
        # world handle that enables that drawing is passed only in debug.
        self._draw_world = self.vehicle.get_world() if self.debug else None

        # Other Car Trajecories Dictionary
        self.other_car_trajectories = {}
        self.other_car_speeds = {}
        self.generated_predictions = [] # ObstaclePrediction list
        self._edge_pred_ids = set()     # id() of the edge-origin entries in generated_predictions

        # Local+Edge prediction pipelines
        self.tracked_obstacles   = {}   # {track_id: ObstacleTrajectory}
        self._num_future_steps = 25 # number of future steps to predict
        self._linear_predictor   = LinearPredictorManager(num_future_steps=self._num_future_steps)
        self.local_predictions   = []   # produced on-board each tick
        self.edge_predictions    = []   # filled when the edge sends predictions
        self._edge_pred_cache    = {}   # identity -> (tick, pred) for hold-over
        self._edge_pred_hold_absent = bool(
            (config_yaml or {}).get('edge_pred_hold_absent', False))


    def _maintain_tracks_and_predict(self, dt: float):
        """
        • Updates/creates ObstacleTrajectory objects for every currently
          detected local obstacle vehicle.
        • Removes trajectories unseen for >2 s.
        • Runs the linear predictor to populate self.local_predictions.
        """
        # 1. Update or create trajectories
        logger.debug("Obstacle Vehicles: %s", self.obstacle_vehicles)
        for obs in self.obstacle_vehicles:
            tid = getattr(obs, "carla_id", None) or obs.id      # robust id
            if tid not in self.tracked_obstacles:
                self.tracked_obstacles[tid] = ObstacleTrajectory(obs, [])
                self.tracked_obstacles[tid].time_since_update = 0.0
            self.tracked_obstacles[tid].update(obs.get_transform())

        # 2. Prune stale trajectories (>2 s since last update)
        stale_ids = []
        for tid, traj in self.tracked_obstacles.items():
            if hasattr(traj, "time_since_update"):
                traj.step(dt)          # advance internal timer
                if traj.time_since_update > 1.0:
                    stale_ids.append(tid)
        for tid in stale_ids:
            self.tracked_obstacles.pop(tid, None)

        # 3. Generate local predictions
        self.local_predictions = self._linear_predictor.generate_predicted_trajectories(
            self.tracked_obstacles
        )

    def update_information(self, ego_pos, ego_speed, objects):
        """
        Update the perception and localization information
        to the behavior agent.

        Parameters
        ----------
        ego_pos : carla.Transform
            Ego position from localization module.

        ego_speed : float
            km/h, ego speed.

        objects : dict
            Objects detection results from perception module.
        """
        if hasattr(self.vehicle, 'is_proxy'):
            return

        # update localization information
        self._ego_speed = ego_speed
        self._ego_pos = ego_pos
        self._tick_counter = getattr(self, '_tick_counter', 0) + 1
        self.break_distance = self._ego_speed / 3.6 * self.emergency_param
        # update the localization info to trajectory planner
        self.get_local_planner().update_information(ego_pos, ego_speed)
        self.objects = objects


        # ─── 1. Cache any edge-supplied predictions (may be an empty list) ────────
        #self.edge_predictions = list(self.generated_predictions)     # shallow copy

        # ─── 2. Merge prediction pipelines ────────────────────────────────────────
        # Edge and local predictions are a UNION, not either/or: the edge
        # adds occluded actors the vehicle cannot see; the local tracker
        # bridges edge misses and dropouts on directly visible obstacles.
        # Edge wins per obstacle (richer, multi-modal) — a local
        # prediction is added only when no edge prediction anchors within
        # the dedup radius of it.
        # Persist edge predictions across the edge's broadcast cadence. The
        # edge emits predictions on its own cycle (~every 4 ego ticks), so a
        # fast obstacle's prediction blips out between cycles; that cleared the
        # oncoming from the overtake sight-distance gate for a tick and let the
        # ego commit into it. Keep the most recent prediction per identity for
        # a short hold window so an occluded, migration-only obstacle stays
        # continuously visible to the planner.
        _tick = self._tick_counter
        # T12: inject a controlled forecast AGE at the planner. Buffer the
        # consumed forecast and serve the snapshot from d ms ago, so the
        # planner acts on a deliberately stale forecast with NO migration in
        # play. Sweeping d finds tau(u), the safe-age limit per scenario.
        import os as _osa
        _aoi_ms = _osa.environ.get('AOI_INJECT_MS')
        if _aoi_ms:
            _delay_ticks = int(round(float(_aoi_ms) / 1000.0 / 0.05))
            if not hasattr(self, '_aoi_buf'):
                from collections import deque as _dq
                self._aoi_buf = _dq(maxlen=max(1, _delay_ticks + 1))
            _fresh_n = len(self.edge_predictions or [])
            self._aoi_buf.append(list(self.edge_predictions or []))
            if len(self._aoi_buf) > _delay_ticks:
                self.edge_predictions = self._aoi_buf[0] \
                    if _delay_ticks > 0 else self.edge_predictions
            else:
                self.edge_predictions = []  # not enough history yet: no forecast
            # T12 evidence: prove the delay bites. Log the injected age, the
            # buffer depth, the fresh-vs-served forecast counts, and whether
            # the ego also has UNDELAYED local forecasts (bypass check).
            logger.info(
                "[AOIROW] tick=%d inject_ms=%s delay_ticks=%d bufdepth=%d "
                "fresh=%d served=%d local_undelayed=%d",
                self._tick_counter, _aoi_ms, _delay_ticks,
                len(self._aoi_buf), _fresh_n,
                len(self.edge_predictions or []),
                len(getattr(self, 'local_predictions', []) or []))
        # Edge prediction acceptance counters (planning_metrics): what the
        # downlink delivered this tick, before the hold cache and the merge
        _edge_in = list(self.edge_predictions or [])
        self.planning_metrics.edge_ticks_total += 1
        self.planning_metrics.edge_preds_received_total += len(_edge_in)
        if _edge_in:
            self.planning_metrics.edge_ticks_with_preds += 1
        self.planning_metrics.edge_preds_ego_filtered += sum(
            1 for _p in _edge_in
            if getattr(_p.obstacle_trajectory.obstacle, 'carla_id', None) == self.vehicle.id)
        _cache = self._edge_pred_cache
        _fresh_keys = set()
        for _p in (self.edge_predictions or []):
            _obs = _p.obstacle_trajectory.obstacle
            _cid = getattr(_obs, 'carla_id', None)
            _key = ('c', int(_cid)) if (_cid is not None and _cid >= 0) \
                else ('t', getattr(_obs, 'track_id', id(_p)))
            _cache[_key] = (_tick, _p)
            _fresh_keys.add(_key)
        _HOLD = 24  # ego ticks (~1.2 s): must cover the edge's worst-case
        # broadcast gap for a risk-budgeted track, else a momentary absence
        # reads as a clear road at the commit gate
        # A delivered frame is the edge's current world: an identity the
        # edge no longer publishes (its track aged out after the actor left)
        # is dropped with it. The hold only bridges ticks with no delivery.
        # edge_pred_hold_absent: true keeps identities absent from fresh
        # frames for the hold window (the migration hand-off case).
        if _fresh_keys and not self._edge_pred_hold_absent:
            for _k in [k for k in _cache if k not in _fresh_keys]:
                _cache.pop(_k, None)
        for _k in [k for k, (tk, _) in _cache.items() if _tick - tk > _HOLD]:
            _cache.pop(_k, None)
        # Re-index each edge forecast to the present by its age at use, so
        # the hazard check compares the obstacle's future with the ego's
        # future rather than the obstacle's past. Local forecasts (appended
        # below) have age zero and are left as they are.
        _now_tick = self._current_global_tick
        if self.forecast_age_reindex and _now_tick is not None:
            merged = [reindex_forecast_by_age(pr, _now_tick) for (tk, pr) in _cache.values()]
        else:
            merged = [pr for (tk, pr) in _cache.values()]
        self._edge_pred_ids = {id(pr) for pr in merged}
        if getattr(self, 'local_predictions', None):
            def _anchor(p):
                t = p.predicted_trajectory
                return (t[0].location.x, t[0].location.y) if t else None
            edge_anchors = [a for a in (_anchor(p) for p in merged) if a]
            for lp in self.local_predictions:
                a = _anchor(lp)
                if a is None:
                    continue
                if any((a[0] - ex) ** 2 + (a[1] - ey) ** 2 < 16.0
                       for ex, ey in edge_anchors):
                    continue
                merged.append(lp)
        if self.self_exclusion_m > 0 and self._ego_pos is not None:
            _exl = self._ego_pos.location
            _r2 = self.self_exclusion_m ** 2
            merged = [p for p in merged
                      if not (p.predicted_trajectory
                              and (p.predicted_trajectory[0].location.x - _exl.x) ** 2
                              + (p.predicted_trajectory[0].location.y - _exl.y) ** 2 < _r2)]
        self.generated_predictions = merged

        # current version only consider about vehicles
        obstacle_vehicles = objects['vehicles']
        self.obstacle_vehicles = self.white_list_match(obstacle_vehicles)
        if os.environ.get('ECAV_GT_SPEED_RETRIEVE', '1') == '0':
            self._set_detection_velocity_from_tracks()
        
        #if 'static' in objects:
            #self.static_obstacles = objects['static']
        #logger.debug(self.obstacle_vehicles)

        # update the debug helper
        self.planning_metrics.update(ego_speed, self.ttc)

        if self.ignore_traffic_light:
            self.light_state = "Green"
        else:
            # This method also includes stop signs and intersections.
            self.light_state = str(self.vehicle.get_traffic_light_state())

    def add_white_list(self, vm):
        """
        Add vehicle manager to white list.
        """
        self.white_list.append(vm)

    def white_list_match(self, obstacles):
        """
        Match the detected obstacles with the white list.
        Remove the obstacles that are in white list.
        The white list contains all position of target platoon
        member for joining.

        Parameters
        ----------
        obstacles : list
            A list of carla.Vehicle or ObstacleVehicle

        Returns
        -------
        new_obstacle_list : list
            The new list of obstacles.
        """
        new_obstacle_list = []

        for o in obstacles:
            flag = False
            o_x = o.get_location().x
            o_y = o.get_location().y

            o_waypoint = self._map.get_waypoint(o.get_location())
            o_lane_id = o_waypoint.lane_id

            for vm in self.white_list:
                pos = vm.v2x_manager.get_ego_pos()
                vm_x = pos.location.x
                vm_y = pos.location.y

                w_waypoint = self._map.get_waypoint(pos.location)
                w_lane_id = w_waypoint.lane_id

                # if the id is different, then not matched for sure
                if o_lane_id != w_lane_id:
                    continue

                if abs(vm_x - o_x) <= 3.0 and abs(vm_y - o_y) <= 3.0:
                    flag = True
                    break
            if not flag:
                new_obstacle_list.append(o)

        return new_obstacle_list

    def overtake_other_lane(
            self,
            waypoint_list):

        self.get_local_planner().get_waypoints_queue().clear()
        self.get_local_planner().get_trajectory().clear()
        self.get_local_planner().get_waypoint_buffer().clear()


    def set_destination(
            self,
            start_location,
            end_location,
            clean=False,
            end_reset=True,
            clean_history=False,
            waypoint_limit=SET_DESTINATION_WAYPOINT_LIMIT):
        """
        This method creates a list of waypoints from agent's
        position to destination location based on the route returned
        by the global router.

        Parameters
        ----------
        end_reset : boolean
            Flag to reset the waypoint queue.

        start_location : carla.location
            Initial position.

        end_location : carla.location
            Final position.

        clean : boolean
            Flag to clean the waypoint queue.

        clean_history : boolean
            Flag to clean the waypoint history.
        """
        # the route lane must be chosen before the buffers are cleared; the
        # heading check applies only to a route starting at the vehicle
        # (push, reset, overtake), not to one planned from a point elsewhere
        # (reroute from the end of the queue, a spawn-time start)
        _ego_yaw = None
        if self._ego_pos is not None and \
                self._ego_pos.location.distance(start_location) < 5.0:
            _ego_yaw = self._ego_pos.rotation.yaw
        self.start_waypoint = route_start_waypoint(
            self._map, start_location, _ego_yaw,
            list(self.get_local_planner().get_waypoint_buffer()) +
            list(self.get_local_planner().get_waypoints_queue()))

        if clean:
            self.get_local_planner().get_waypoints_queue().clear()
            self.get_local_planner().get_trajectory().clear()
            self.get_local_planner().get_waypoint_buffer().clear()
        if clean_history:
            self.get_local_planner().get_history_buffer().clear()

        logger.debug("Start Location: (%s, %s, %s)" %(start_location.x, start_location.y, start_location.z))
        logger.debug("Start Location Waypoint: (%s, %s, %s) (%s)" %(self.start_waypoint.transform.location.x, self.start_waypoint.transform.location.y, self.start_waypoint.transform.location.z, self.start_waypoint.transform.rotation.yaw))
        """
        # make sure the start waypoint is behind the vehicle
        waypoint_attempts = 0
        unable_to_find_wp = False
        if self._ego_pos:
            cur_loc = self._ego_pos.location
            cur_yaw = self._ego_pos.rotation.yaw
            _, angle = cal_distance_angle(
                self.start_waypoint.transform.location, cur_loc, cur_yaw)

            while angle > 90:
                self.start_waypoint = self.start_waypoint.next(1)[0]
                _, angle = cal_distance_angle(
                    self.start_waypoint.transform.location, cur_loc, cur_yaw)
                waypoint_attempts += 1
                logger.debug("%s is %s degrees from current loc %s | %s" % (self.start_waypoint.transform.location, angle, cur_loc, cur_yaw))
                if waypoint_attempts == waypoint_limit:
                    unable_to_find_wp = True
                    logger.error("unable to find valid start waypoint based on current location of %s, yaw = %s", cur_loc, cur_yaw)
                    break

        if unable_to_find_wp:
            return -1
        """
        end_waypoint = self._map.get_waypoint(end_location)
        logger.debug("End Location: (%s, %s, %s)" %(end_location.x, end_location.y, end_location.z))
        logger.debug("End Location Waypoint: (%s, %s, %s)" %(end_waypoint.transform.location.x, end_waypoint.transform.location.y, end_waypoint.transform.location.z))
        if end_reset:
            self.end_waypoint = end_waypoint

        route_trace = self._trace_route(self.start_waypoint, end_waypoint)

        # DEBUG: Conditional breakpoint - triggers if route seems to go backwards (y decreasing significantly)
        # Set BEHAVIOR_DEBUG=1 env var to enable: BEHAVIOR_DEBUG=1 python ecav.py ...
        import os
        if os.environ.get('BEHAVIOR_DEBUG') and route_trace and len(route_trace) > 1:
            first_wp = route_trace[0][0].transform.location
            last_wp = route_trace[-1][0].transform.location
            # Trigger breakpoint if route goes significantly backwards in Y (potential U-turn)
            if last_wp.y < first_wp.y - 10:
                logger.debug(f"[ROUTE DEBUG] Suspicious route: start=({first_wp.x:.1f}, {first_wp.y:.1f}), end=({last_wp.x:.1f}, {last_wp.y:.1f})")

        self._local_planner.set_global_plan(route_trace, clean)

        return 0

    def get_local_planner(self):
        """
        return the local planner
        """
        return self._local_planner

    def reroute(self, spawn_points):
        """
        This method implements re-routing for vehicles
        approaching its destination.  It finds a new target and
         computes another path to reach it.

        Parameters
        ----------
        spawn_points : list
            List of possible destinations for the agent.
        """

        logger.debug("Target almost reached, setting new destination...")
        random.shuffle(spawn_points)
        new_start = \
            self._local_planner.waypoints_queue[-1][0].transform.location
        destination = spawn_points[0].location if \
            spawn_points[0].location != new_start else spawn_points[1].location
        logger.debug("New destination: " + str(destination))
        #input("New Destination set - why?")

        self.set_destination(new_start, destination)

    def _trace_route(self, start_waypoint, end_waypoint):
        """
        This method sets up a global router and returns the
        optimal route from start_waypoint to end_waypoint.

        Parameters
        ----------
        start_waypoint : carla.waypoint
            Initial position.

        end_waypoint : carla.waypoint
            Final position.
        """
        # Setting up global router
        if self._global_planner is None:
            wld = self.vehicle.get_world()
            dao = GlobalRoutePlannerDAO(
                wld.get_map(), sampling_resolution=self._sampling_resolution)
            grp = GlobalRoutePlanner(dao)
            grp.setup()
            self._global_planner = grp

        # Obtain route plan
        route = self._global_planner.trace_route(
            start_waypoint.transform.location,
            end_waypoint.transform.location)
        
        #input("Route : %s" %(route))

        #draw_trajetory_points(self.vehicle.get_world(),
        #                          route,
        #                          z=0.1,
        #                          size=.1,
        #                          color=carla.Color(0, 0, 255),
        #                          lt=0.2)

        return route

    def traffic_light_manager(self, waypoint):
        """
        This method is in charge of behaviors for red lights and stops.
        WARNING: What follows is a proxy to avoid having a car brake after
        running a yellow light. This happens because the car is still under
        the influence of the semaphore, even after passing it.
        So, the semaphore id is temporarely saved to ignore it and go around
        this issue, until the car is near a new one.

        Parameters
        ----------
        waypoint : carla.waypoint
            Current waypoint of the agent.

        """

        # get_traffic_light() is a synchronous request to the simulator. ECAV_TL_SINGLE_RPC=1 makes it once per
        # tick, not twice (same value; the default keeps the two requests so existing runs are unchanged).
        _t_tl = time.time()
        if os.environ.get('ECAV_TL_SINGLE_RPC'):
            _tl = self.vehicle.get_traffic_light()
            light_id = _tl.id if _tl is not None else -1
        else:
            light_id = self.vehicle.get_traffic_light(
            ).id if self.vehicle.get_traffic_light() is not None else -1
        if os.environ.get('ECAV_SENSOR_TIMING'):
            print("[STEP TIMING] traffic_light_rpc_ms=%.1f" % ((time.time() - _t_tl) * 1000.0), flush=True)

        # this is the case where the vehicle just pass a stop sign, and won't
        # stop at any stop sign in the next 4 seconds.
        if 60 <= self.stop_sign_wait_count < 240:
            self.stop_sign_wait_count += 1
        elif self.stop_sign_wait_count >= 240:
            self.stop_sign_wait_count = 0

        if self.light_state == "Red":
            # when light state is red and light id is -1, it means the vehicle
            # is near a stop sign.
            if light_id == -1:
                # we force the vehicle wait for 2 sceconds in front of the
                # stop sign
                if self.stop_sign_wait_count < 60:
                    self.stop_sign_wait_count += 1
                    # indicate emergent stop needed
                    return 1
                # After pass a stop sign, the vehicle shouldn't stop at
                # the stop sign in the opposite direction
                else:
                    # indicate no need to stop
                    return 0

            if not waypoint.is_junction and (
                    self.light_id_to_ignore != light_id or light_id == -1):
                return 1
            elif waypoint.is_junction and light_id != -1:
                self.light_id_to_ignore = light_id
        if self.light_id_to_ignore != light_id:
            self.light_id_to_ignore = -1
        return 0

    def collision_manager(self, rx, ry, ryaw, waypoint, adjacent_check=False, is_left_turn_at_intersection=False, check_full_path=False):
        """
        This module is in charge of warning in case of a collision.

        Parameters
        ----------
        rx : float
            x coordinates of plan path.

        ry : float
            y coordinates of plan path.

        ryaw : float
            yaw angle.

        waypoint : carla.waypoint
            current waypoint of the agent.

        adjacent_check : boolean
            Whether it is a check for adjacent lane.
        """

        def dist(v):
            return v.get_location().distance(waypoint.transform.location)

        # adjacent_check=True means this call is evaluating a CANDIDATE
        # lane-change path (overtake dry-run/commit, lane_change_management,
        # return-to-lane), not ego's own intended path — use the lane-safety
        # threshold, sized for a fast-moving hazard in the target lane,
        # rather than collision_time_ahead, sized for braking distance
        # against ego's own-path hazard (may be a stationary obstacle).
        time_ahead = (self.overtake_lane_safety_time_ahead if adjacent_check
                      else self._collision_check.time_ahead)

        vehicle_state = False
        min_distance = 1000
        target_vehicle = None
        _ttc_before = self.ttc
        if not adjacent_check:
            self._follow_lead = None

        #logger.debug(adjacent_check)
        #logger.debug("generated predictions: %s" %self.generated_predictions)

        # While an overtake is committed, its subject is exempt from
        # hazard checks: the maneuver IS the response to that vehicle,
        # and the ego passes it deliberately close. Oncoming traffic
        # (checked below via predictions) is what may still abort.
        _subject_loc = getattr(self, '_overtake_subject_loc', None) \
            if self.do_overtake else None
        if _subject_loc is None and adjacent_check:
            # Overtake pre-checks (quick adjacent path) also exempt the
            # subject; refreshed at every overtake_management entry.
            _subject_loc = getattr(self, '_precheck_subject_loc', None)

        for vehicle in self.obstacle_vehicles:
            if _subject_loc is not None:
                _vl = vehicle.get_location()
                if ((_vl.x - _subject_loc[0]) ** 2 +
                        (_vl.y - _subject_loc[1]) ** 2) < 16.0:
                    continue
            logger.debug("Self Vehicle Location: (%s, %s, %s)" %(self.vehicle.get_location().x, self.vehicle.get_location().y, self.vehicle.get_location().z))
            logger.debug("Vehicle Id: %s" %vehicle.carla_id)
         
            collision_free = self._collision_check.collision_circle_check(
                rx, ry, ryaw, vehicle, self._ego_speed / 3.6, self._map,
                adjacent_check=adjacent_check, world=self._draw_world)

            if not collision_free:
                vehicle_state = True
                _vl = vehicle.get_location()
                logger.warning("[HAZARD-P1] cid=%s at (%.1f,%.1f) ext=(%.2f,%.2f) ego=(%.1f,%.1f) v=%.1f",
                               getattr(vehicle, 'carla_id', None), _vl.x, _vl.y,
                               vehicle.bounding_box.extent.x, vehicle.bounding_box.extent.y,
                               self.vehicle.get_location().x, self.vehicle.get_location().y, self._ego_speed)

                # gap between bumpers, not centers: subtract both actors'
                # half-lengths. The old hardcoded 3 m under-counted a
                # truck+SUV pair by ~2.3 m, so the stop condition
                # (distance < 3) fired with the ego already at the
                # truck's bumper.
                obs_half = 1.5
                bb = getattr(vehicle, 'bounding_box', None)
                if bb is not None and hasattr(bb, 'extent'):
                    obs_half = float(bb.extent.x)
                ego_half = float(self.vehicle.bounding_box.extent.x)
                distance = positive(dist(vehicle) - (ego_half + obs_half))
                if not adjacent_check:
                    # Directly-observed hazards need a TTC too: the RSS
                    # proper-response latch keys on self.ttc, which only
                    # the prediction pass wrote, so a flickering local
                    # detection released the brake between sightings
                    # (measured: 40.9 -> 17.5 -> 31.7 km/h into the truck).
                    self.ttc = min(self.ttc,
                                   distance / max(self._ego_speed / 3.6, 0.1))
                # if distance > 10:
                #     vehicle_state = False
                logger.debug("Vehicle non trajectory potential collision Distance: %s" %distance)
                
                if distance < min_distance:
                    min_distance = distance
                    target_vehicle = vehicle

        if self.follow_gap_s is not None and not adjacent_check:
            # Range-rate rule for the nearest object on the path. Its closing speed is the change of the observed
            # gap over 0.25 s, and its own speed is the ego's speed minus the closing speed. An object that moves
            # (2 m/s or more) is a lead: it is no hazard at its current position, the emergency brake is commanded
            # when the time to contact falls below 1.5 s or the deceleration needed to keep the gap open exceeds
            # 3 m/s^2, and the speed cap of the normal branch holds the time gap follow_gap_s behind it.
            # A lead that was observed stays a lead through missed observations: for up to 1 s its gap is coasted
            # at the last closing speed. Without this a single missed detection cleared the samples, and the lead's
            # return was handled as a standing object (full brake), which made followers on camera and LiDAR brake
            # behind a lead that drove on.
            _observed = target_vehicle is not None
            if _observed and self._follow_gaps and abs(self._follow_gaps[-1] - min_distance) > 4.0:
                self._follow_gaps = []; self._follow_miss = 0          # another object became the nearest
            if _observed:
                self._follow_gaps = (self._follow_gaps + [min_distance])[-6:]
                self._follow_miss = 0; self._follow_obj = target_vehicle
            elif len(self._follow_gaps) == 6 and self._follow_miss < 20:
                self._follow_miss += 1
                self._follow_gaps = (self._follow_gaps + [max(0.0, self._follow_gaps[-1] - self._follow_rate * 0.05)])[-6:]
            else:
                self._follow_gaps = []; self._follow_miss = 0; self._follow_obj = None
            if len(self._follow_gaps) == 6:
                if _observed or self._follow_miss == 0:
                    self._follow_rate = (self._follow_gaps[0] - self._follow_gaps[-1]) / 0.25
                _closing = self._follow_rate
                _lead_speed = self._ego_speed / 3.6 - _closing
                if _lead_speed >= 2.0:
                    _gap = self._follow_gaps[-1]
                    self._follow_lead = (_gap, _lead_speed)
                    if _closing > 0.5 and (_gap / _closing < 1.5 or _closing * _closing / (2.0 * max(_gap, 0.1)) > 3.0):
                        vehicle_state = True; target_vehicle = self._follow_obj; min_distance = _gap
                        self.ttc = min(_ttc_before, _gap / _closing)
                    else:
                        vehicle_state = False; target_vehicle = None; min_distance = 1000
                        self.ttc = _ttc_before

        # Pass 2: Edge/local prediction collision check
        _edge_coll_this_tick = False
        ego_speed_mps = self._ego_speed / 3.6
        ego_loc = self.vehicle.get_location()
        time_step = 0.05
        world = self._draw_world   # the second-pass drawing below, debug only

        # Detailed prediction inventory logging
        n_total = len(self.generated_predictions)
        n_ego = sum(1 for p in self.generated_predictions
                    if p.obstacle_trajectory.obstacle.carla_id == self.vehicle.id)
        logger.debug("[PRED INVENTORY] total=%d, ego_filtered=%d, to_check=%d | ego_pos=(%.1f,%.1f) ego_speed=%.1f m/s",
                     n_total, n_ego, n_total - n_ego, ego_loc.x, ego_loc.y, ego_speed_mps)
        for i, pred in enumerate(self.generated_predictions):
            obs = pred.obstacle_trajectory.obstacle
            traj = pred.predicted_trajectory
            start_loc = traj[0].location if traj else None
            end_loc = traj[-1].location if traj else None
            logger.debug("[PRED %d/%d] carla_id=%s track_id=%s start=(%.1f,%.1f) end=(%.1f,%.1f) traj_len=%d",
                         i+1, n_total,
                         obs.carla_id, obs.track_id,
                         start_loc.x if start_loc else 0, start_loc.y if start_loc else 0,
                         end_loc.x if end_loc else 0, end_loc.y if end_loc else 0,
                         len(traj))
            # Flag predictions near ego that aren't identified as ego
            if obs.carla_id != self.vehicle.id and start_loc is not None:
                dist_to_ego = ((start_loc.x - ego_loc.x)**2 + (start_loc.y - ego_loc.y)**2)**0.5
                if dist_to_ego < 10.0:
                    logger.warning("[POTENTIAL GHOST] carla_id=%s track_id=%s dist_to_ego=%.2fm "
                                   "start=(%.1f,%.1f) ego=(%.1f,%.1f)",
                                   obs.carla_id, obs.track_id, dist_to_ego,
                                   start_loc.x, start_loc.y, ego_loc.x, ego_loc.y)

        # Proximity self-suppression (anchoring OFF only):
        # Without cooperative identity, the vehicle suppresses the single
        # nearest prediction to its GPS fix.  With anchoring ON, the edge
        # already removed ego tracks at the publish boundary.
        _SELF_SUPPRESS_RADIUS_M = 5.0
        _proximity_suppress_id = None
        if not self._anchoring and self.generated_predictions:
            best_dist = float('inf')
            best_tid = None
            for pred in self.generated_predictions:
                traj = pred.predicted_trajectory
                if not traj:
                    continue
                ploc = traj[0].location
                d = ((ploc.x - ego_loc.x)**2 + (ploc.y - ego_loc.y)**2)**0.5
                tid = pred.obstacle_trajectory.obstacle.track_id
                if d < best_dist:
                    best_dist = d
                    best_tid = tid
            if best_tid is not None and best_dist < _SELF_SUPPRESS_RADIUS_M:
                _proximity_suppress_id = best_tid
                logger.debug(
                    "[VEHICLE SELF-SUPPRESS] nearest pred track=%d "
                    "dist=%.2fm (radius=%.1f)",
                    best_tid, best_dist, _SELF_SUPPRESS_RADIUS_M)

        for pred in self.generated_predictions:
            # Proximity self-suppression: skip the nearest prediction
            if _proximity_suppress_id is not None and \
                    pred.obstacle_trajectory.obstacle.track_id == _proximity_suppress_id:
                continue

            # Committed-overtake subject exemption (see pass 1)
            if _subject_loc is not None and pred.predicted_trajectory:
                _pl = pred.predicted_trajectory[0].location
                if ((_pl.x - _subject_loc[0]) ** 2 +
                        (_pl.y - _subject_loc[1]) ** 2) < 16.0:
                    continue

            # Derive obstacle speed from predicted trajectory
            pred_traj = pred.predicted_trajectory
            if len(pred_traj) >= 2:
                p0, p1 = pred_traj[0].location, pred_traj[1].location
                obs_speed = ((p1.x - p0.x)**2 + (p1.y - p0.y)**2)**0.5 / time_step
            else:
                obs_speed = 0.0

            if self.follow_gap_s is not None and not adjacent_check and len(pred_traj) >= 2 and obs_speed >= 2.0:
                # a vehicle that drives in the ego's direction: ahead, the range-rate rule above answers for it
                # without the tracker's speed; behind, it keeps its own gap, and braking for its forecast along the
                # ego's path would stop the ego in front of it
                _ey = math.radians(self._ego_pos.rotation.yaw)
                if ((p1.x - p0.x) * math.cos(_ey) + (p1.y - p0.y) * math.sin(_ey)) / (obs_speed * time_step) > 0.9:
                    continue

            # Candidate futures: multimodal predictors (MTR) attach all
            # modes + scores; check the top-K by score and act on the
            # earliest conflict (Apollo/Autoware pattern — the score head
            # picks the truly best mode only ~63% of the time, so a
            # single-mode check misses conflicts the model did predict).
            # Predictors without modes fall back to the one trajectory.
            all_modes = getattr(pred, 'predicted_trajectories_all', None)
            scores = getattr(pred, 'mode_scores', None)
            if all_modes and scores and len(all_modes) == len(scores):
                order = sorted(range(len(all_modes)),
                               key=lambda m: -scores[m])
                candidates = [all_modes[m]
                              for m in order[:self.prediction_mode_top_k]
                              if all_modes[m]]
            else:
                candidates = [pred.predicted_trajectory]

            # First pass: check collision WITHOUT drawing (world=None);
            # keep the earliest-TTC conflict across candidate modes.
            collision, ttc, conflict_traj = False, None, None
            conflict_rank = -1
            for rank, cand in enumerate(candidates):
                c, t = self._collision_check.trajectory_collision_check(
                    rx, ry, ego_speed_mps,
                    cand, obs_speed,
                    time_step=time_step,
                    world=None)
                if c and (ttc is None or t < ttc):
                    collision, ttc, conflict_traj = True, t, cand
                    conflict_rank = rank
            if ttc is None:
                ttc = 1e9
            elif conflict_rank > 0:
                # The argmax mode did NOT produce this conflict: the sweep
                # caught something single-mode consumption would miss.
                logger.info("[MODE SWEEP] earliest conflict from mode "
                            "rank %d (of %d), ttc=%.2fs track=%s",
                            conflict_rank, len(candidates), ttc,
                            pred.obstacle_trajectory.obstacle.track_id)

            # Only act on time-synchronized collisions (valid TTC).
            # TTC=1000 means only the spatial-overlap fallback triggered
            # (e.g. parked cars near the path) — not a real collision course.
            if collision and ttc < time_ahead:
                _o = pred.obstacle_trajectory.obstacle
                _s0 = conflict_traj[0].location if conflict_traj else None
                _s1 = conflict_traj[-1].location if conflict_traj else None
                logger.warning("[HAZARD-P2] track=%s cid=%s ttc=%.2f obs_speed=%.1f traj=(%.1f,%.1f)->(%.1f,%.1f) n=%d ego=(%.1f,%.1f) v=%.1f",
                               getattr(_o, 'track_id', None), getattr(_o, 'carla_id', None), ttc, obs_speed,
                               _s0.x if _s0 else 0, _s0.y if _s0 else 0, _s1.x if _s1 else 0, _s1.y if _s1 else 0,
                               len(conflict_traj or []), ego_loc.x, ego_loc.y, ego_speed_mps)
                # Re-run WITH drawing for confirmed collisions only,
                # on the mode that actually conflicted
                self._collision_check.trajectory_collision_check(
                    rx, ry, ego_speed_mps,
                    conflict_traj, obs_speed,
                    time_step=time_step,
                    world=world)

                if os.environ.get('HAZARD_TRACE'):
                    # The planner's inputs at a flagged hazard (its path and the
                    # consumed forecast), for offline replay of the collision check.
                    try:
                        _tk = (self._current_global_tick if self._current_global_tick is not None
                               else self._step_count)
                        logger.warning("[HAZARD-TRACE] %s", json.dumps({
                            'tick': _tk, 'ttc': round(float(ttc), 3),
                            'ego_speed': round(float(ego_speed_mps), 3),
                            'obs_speed': round(float(obs_speed), 3),
                            'track': getattr(_o, 'track_id', None), 'cid': getattr(_o, 'carla_id', None),
                            'ego': [round(float(ego_loc.x), 2), round(float(ego_loc.y), 2)],
                            'ego_path': [[round(float(x), 2), round(float(y), 2)] for x, y in zip(rx, ry)],
                            'obs_traj': [[round(float(t.location.x), 2), round(float(t.location.y), 2)]
                                         for t in (conflict_traj or [])]}))
                    except Exception as _e:
                        logger.warning("[HAZARD-TRACE] failed: %s", _e)
                self.ttc = ttc
                self.planning_metrics.update(ego_speed_mps, ttc)
                vehicle_state = True
                if id(pred) in self._edge_pred_ids:
                    self.planning_metrics.edge_collisions_total += 1
                    if not _edge_coll_this_tick:
                        self.planning_metrics.edge_ticks_with_collision += 1
                        _edge_coll_this_tick = True

                # TTC-derived distance for downstream car-following logic
                ttc_distance = max(ego_speed_mps * ttc, 0.5)
                if ttc_distance < min_distance:
                    min_distance = ttc_distance
                    target_vehicle = pred.obstacle_trajectory.obstacle

                obs = pred.obstacle_trajectory.obstacle
                obs_loc = obs.location
                logger.warning("[PRED COLLISION] carla_id=%s track_id=%s TTC=%.2fs dist=%.2fm "
                               "obs_speed=%.1f m/s obs_pos=(%.1f,%.1f) ego_pos=(%.1f,%.1f) "
                               "kf_speed=%s",
                               obs.carla_id, obs.track_id, ttc, ttc_distance,
                               obs_speed, obs_loc.x, obs_loc.y, ego_loc.x, ego_loc.y,
                               f"{getattr(obs, 'kf_speed_mps', None)}")

                # Braking attribution — spatial proximity catches the
                # real self-ghosting case where carla_id is unidentified
                trigger_cid = pred.obstacle_trajectory.obstacle.carla_id
                obs_loc_attr = pred.obstacle_trajectory.obstacle.location
                ego_dist = ((obs_loc_attr.x - ego_loc.x)**2 +
                            (obs_loc_attr.y - ego_loc.y)**2)**0.5

                # A ghost brake is triggered by a track that is:
                #   (a) carla_id matches ego (ID provenance — works with anchoring), OR
                #   (b) unidentified track within 8m of ego (proximity heuristic).
                #       Only used when anchoring is OFF, because with anchoring
                #       ON, NPC tracks also have carla_id=-1 and a nearby NPC
                #       (e.g., Lincoln crossing) would be falsely attributed.
                is_ego_by_id = (trigger_cid == self.vehicle.id)
                if not self._anchoring:
                    is_unidentified = (trigger_cid == -1 or trigger_cid > 10000)
                    is_ego_by_proximity = (is_unidentified and ego_dist < 8.0)
                else:
                    is_ego_by_proximity = False

                self.brake_attributions.append({
                    'trigger_track_id': pred.obstacle_trajectory.obstacle.track_id,
                    'trigger_carla_id': trigger_cid,
                    'is_ego_ghost': is_ego_by_id or is_ego_by_proximity,
                    'ghost_reason': 'id_match' if is_ego_by_id else ('proximity' if is_ego_by_proximity else 'none'),
                    'ego_dist_m': ego_dist,
                    'obstacle_speed': obs_speed,
                    'ttc': ttc,
                    # AoI tracking: source_tick = when detection was captured,
                    # publish_tick = when edge pushed prediction,
                    # trigger_tick = when brake decision was made
                    'source_tick': getattr(pred, 'source_tick', None),
                    'obs_tick': getattr(pred, 'obs_tick', None),
                    'publish_tick': getattr(pred, 'publish_tick', None),
                    'trigger_tick': (self._current_global_tick
                                     if self._current_global_tick is not None
                                     else self._step_count),
                    'ego_speed_mps': ego_speed_mps,
                    'delta_use_ticks': (
                        (self._current_global_tick - getattr(pred, 'source_tick'))
                        if (self._current_global_tick is not None
                            and getattr(pred, 'source_tick', None) is not None)
                        else None),
                    # Prediction horizon in seconds
                    'prediction_horizon_s': len(pred.predicted_trajectory) * 0.05 if pred.predicted_trajectory else None,
                    # Position for GT matching (edge manager will label)
                    'obs_x': obs_loc_attr.x,
                    'obs_y': obs_loc_attr.y,
                    'ego_x': ego_loc.x,
                    'ego_y': ego_loc.y,
                    # GT labels — set by edge manager after this tick
                    'gt_matched_actor_id': None,
                    'ghost_brake_gt': None,
                    'false_positive_gt': None,
                    'true_positive_gt': None,
                    'gt_brake_class': None,
                })

        return vehicle_state, target_vehicle, min_distance

    def _find_threat_distance(self, ego_loc, threat_carla_id):
        """Return Euclidean distance to the tracked threat obstacle, or None."""
        if threat_carla_id < 0:
            return None
        for pred in self.generated_predictions:
            obs = pred.obstacle_trajectory.obstacle
            if getattr(obs, 'carla_id', -1) == threat_carla_id:
                obs_loc = obs.get_location()
                return ((obs_loc.x - ego_loc.x)**2 +
                        (obs_loc.y - ego_loc.y)**2)**0.5
        return None

    def _find_blocking_lead(self, max_ahead=30.0, max_lateral=1.75):
        # max_lateral: inside the ego's own lane (half a 3.5 m lane). It was
        # 2.5 m until 2026-10-14: the near face of a 2.8 m wide vehicle
        # parked in the adjacent lane is 2.3 m from the ego's centre, so a
        # column of parked trucks read as a blocking lead from spawn, the
        # ego car-followed it at target 0 and never reached the 4 m/s that
        # releases the latch (scenario_3 occluders; April's planner predates
        # this detector).
        """Stationary predicted obstacle in the ego's lane just ahead.

        Used by the blocked-state overtake trigger (step 5b) and by the
        overtake branch to resolve its subject (the same-lane blocking
        lead) independently of the braking hazard target: scans the edge
        predictions for an obstacle within max_ahead meters along the ego
        heading, under 2.5 m lateral offset, moving slower than 1 m/s.
        Returns the ObstacleVehicle or None.
        """
        import os as _os
        _dbg = bool(_os.environ.get('BEHAVIOR_DEBUG'))
        if self._ego_pos is None:
            return None
        ex, ey = self._ego_pos.location.x, self._ego_pos.location.y
        eyaw = math.radians(self._ego_pos.rotation.yaw)
        cos_y, sin_y = math.cos(eyaw), math.sin(eyaw)
        # Onboard detections first: a blocking lead is directly visible,
        # so the local layer is its freshest source. Edge predictions
        # cover occluded actors and local dropouts.
        for v in getattr(self, 'obstacle_vehicles', None) or []:
            loc = v.get_location()
            dx, dy = loc.x - ex, loc.y - ey
            ahead = dx * cos_y + dy * sin_y
            lateral = abs(-dx * sin_y + dy * cos_y)
            if not (0.5 < ahead < max_ahead and lateral < max_lateral):
                continue
            if get_speed(v) > 3.6:  # km/h; above parked-jitter floor
                continue
            if _dbg:
                print(f"[LEAD] local id={getattr(v, 'carla_id', -1)} "
                      f"ahead={ahead:.1f} lat={lateral:.1f}")
            self._lead_cache = (v, getattr(self, '_tick_counter', 0))
            return v
        if not self.generated_predictions:
            if _dbg:
                logger.debug("[LEAD] no-preds=True")
            return None
        for pred in self.generated_predictions:
            obs = pred.obstacle_trajectory.obstacle
            if obs.carla_id == self.vehicle.id:
                continue
            traj = pred.predicted_trajectory
            if not traj:
                continue
            loc = traj[0].location
            dx, dy = loc.x - ex, loc.y - ey
            ahead = dx * cos_y + dy * sin_y
            lateral = abs(-dx * sin_y + dy * cos_y)
            if not (0.5 < ahead < max_ahead and lateral < max_lateral):
                if _dbg and abs(ahead) < 25 and lateral < 6:
                    logger.debug(f"[LEAD] reject-geom id={obs.carla_id} ahead={ahead:.1f} lat={lateral:.1f}")
                continue
            # Stationary judged by TRACK displacement over ~1 s, the only
            # signal that separates detection jitter from motion at this
            # noise level: single-frame velocities (raw or EMA) sit at the
            # jitter floor (~0.4 m/frame -> 1-2 m/s apparent for parked
            # vehicles), and MTR's hedged modes wander meters. A parked
            # vehicle moves ~0.4 m of jitter per second; a real mover many
            # meters.
            tdq = pred.obstacle_trajectory.trajectory
            # motion is not judgeable from <0.6 s of a fresh fragment
            # (re-acquisition jumps read as speed); treat as stationary
            # candidate and let the blocked-state integrator absorb errors
            if len(tdq) >= 4:
                j = min(5, len(tdq) - 1)  # ~1 s at the 0.2 s replay step
                d = ((tdq[0].location.x - tdq[j].location.x) ** 2 +
                     (tdq[0].location.y - tdq[j].location.y) ** 2) ** 0.5
                if d > 1.5:
                    if _dbg:
                        logger.debug(f"[LEAD] reject-moving id={obs.carla_id} d1s={d:.1f}")
                    continue
            self._lead_cache = (obs, getattr(self, '_tick_counter', 0))
            return obs
        # Both pipelines blinked: serve the cached lead briefly. A
        # stationary blocker resolved 3 ticks ago has not vanished; without
        # memory the acted-upon obstacle flip-flops to oncoming traffic on
        # gap ticks and car-following re-accelerates the ego into the lead
        # (measured sawtooth 33->17->25->9->30 km/h into contact). The
        # cached subject is stationary, so its stored location stays valid;
        # re-check geometry against the current pose before serving.
        cached = getattr(self, '_lead_cache', None)
        if cached is not None:
            obs, t0 = cached
            if getattr(self, '_tick_counter', 0) - t0 <= 15:  # ~3 s
                loc = obs.get_location()
                dx, dy = loc.x - ex, loc.y - ey
                ahead = dx * cos_y + dy * sin_y
                lateral = abs(-dx * sin_y + dy * cos_y)
                if 0.5 < ahead < max_ahead and lateral < max_lateral:
                    if _dbg:
                        print(f"[LEAD] cache id={getattr(obs, 'carla_id', -1)} "
                              f"ahead={ahead:.1f}")
                    return obs
            else:
                self._lead_cache = None
        return None

    # Spacing (s) between consecutive predicted-trajectory points. MTR and
    # the linear predictor both emit at this step; used to turn a per-step
    # displacement into a closing speed for the overtake ETA.
    _PRED_STEP_S = 0.2
    # Seconds the overtake gate keeps a lost oncoming vehicle (see
    # _nearest_oncoming_ahead); longer than the edge tracker's max_age
    # (6 ticks) by design, shorter than the sight window (6 s at 12 m/s).
    ONC_HOLD_S = 2.0
    _onc_hold_dt = 0.05   # planner step period (s)

    def _subject_passed(self, margin_m: float = 3.0) -> bool:
        """True when the committed overtake subject is behind the ego by
        margin_m along the ego heading. The return-to-lane phase must key on
        this, never on a timer: a mid-maneuver stall (RSS hold) used to
        exhaust the timer and steer the return path into the subject."""
        loc = getattr(self, '_overtake_subject_loc', None)
        if loc is None or self._ego_pos is None:
            return True  # no subject recorded; do not deadlock the return
        ex, ey = self._ego_pos.location.x, self._ego_pos.location.y
        eyaw = math.radians(self._ego_pos.rotation.yaw)
        ahead = ((loc[0] - ex) * math.cos(eyaw)
                 + (loc[1] - ey) * math.sin(eyaw))
        return ahead < -margin_m

    def _scan_oncoming_live(self):
        """(distance_m, closing_speed_mps) of the nearest oncoming vehicle in
        the opposing (adjacent) lane ahead of the ego among the live
        predictions; (+inf, 0.0) if none. Refreshes the oncoming hold when a
        vehicle qualifies. Runs every planning step (run_step), not only at
        the gate's evaluations, which can be seconds apart: a car tracked
        with speed on the steps in between must arm the hold (blind
        overtake 2026-10-18, dbg_ov_fix3 200 ms seed 1).

        The overtake go/no-go criterion: an overtake into opposing traffic
        must not start unless this clearance exceeds the overtaking sight
        distance (maneuver time x closing speed). Evaluating it requires
        seeing well down the oncoming lane — farther than one roadside RSU
        covers — so a correct decision needs the neighbour locale's tracks
        (cooperative perception / migration). Scans generated_predictions
        (edge + local + migrated).

        The closing speed is read from the migrated/edge PREDICTION, not a
        constant: a full-latent migration recovers the true (accelerating)
        speed, a snapshot under-predicts it, so the go/no-go depends on the
        migrated content.
        """
        if self._ego_pos is None or not self.generated_predictions:
            return float('inf'), 0.0
        ex, ey = self._ego_pos.location.x, self._ego_pos.location.y
        eyaw = math.radians(self._ego_pos.rotation.yaw)
        cos_y, sin_y = math.cos(eyaw), math.sin(eyaw)
        best = float('inf')
        best_speed = 0.0
        for pred in self.generated_predictions:
            obs = pred.obstacle_trajectory.obstacle
            if obs.carla_id == self.vehicle.id:
                continue
            traj = pred.predicted_trajectory
            if not traj:
                continue
            loc = traj[0].location
            dx, dy = loc.x - ex, loc.y - ey
            ahead = dx * cos_y + dy * sin_y
            lateral = -dx * sin_y + dy * cos_y
            # opposing/adjacent lane ~2-5 m off-centre, ahead of the ego.
            # abs(): the overtake side is +/- lateral depending on heading.
            # Upper bound 9 m (not 6): WorldFusion localizes the oncoming ~3 m
            # off in y, so a real oncoming in the adjacent lane sits at ~6-7 m
            # lateral and a 6 m band intermittently drops it, making the gate
            # flip to "clear" and the ego commit into it.
            if not (0.5 < ahead and 1.0 < abs(lateral) < 9.0):
                continue
            # Closing speed from the tracker's own velocity estimate, not a
            # per-step finite difference of the predicted trajectory: that
            # trajectory is finely sampled (~0.02 s steps, ~100 pts), so
            # traj[1]-traj[0] underestimates the speed ~10x and floored the
            # sight-distance need. kf_speed_mps is the track's ground speed.
            speed = float(getattr(obs, 'kf_speed_mps', 0.0) or 0.0)
            # Only MOVING oncoming traffic gates the overtake sight distance.
            # A stationary detection (parked car, or a WorldFusion false
            # positive that jitters around a point) has ~0 speed and is
            # handled by the normal path collision check, not the closing-
            # speed criterion; without this the gate latches onto stationary
            # clutter near the conflict instead of the real oncoming.
            if speed < 3.0:
                continue
            # oncoming = moving toward the ego (advance along ego heading
            # is negative); a same-direction lead is not an overtake threat.
            if len(traj) >= 2:
                sdx = traj[1].location.x - loc.x
                sdy = traj[1].location.y - loc.y
                adv = sdx * cos_y + sdy * sin_y
                if adv > 0:
                    continue
            if ahead < best:
                best = ahead
                best_speed = speed
                self._nearest_onc_dbg = (
                    len(traj),
                    (round(traj[0].location.x, 1), round(traj[0].location.y, 1)),
                    ((round(traj[1].location.x, 1), round(traj[1].location.y, 1))
                     if len(traj) >= 2 else None),
                    round(getattr(obs, 'kf_speed_mps', float('nan')), 2),
                    int(getattr(obs, 'carla_id', -1)),
                )
        if best != float('inf'):
            self._onc_hold = (self._step_count, best, best_speed)
        return best, best_speed

    def _nearest_oncoming_ahead(self):
        """Gate view of the oncoming lane: the live nearest oncoming vehicle,
        else the held one. The edge tracker drops a car for 0.5 to 1.2 s
        where the view hands over from a roadside unit behind it to one
        ahead of it (detections continue; the 2 m association gate and
        min_hits restart the track), and an absent track read as a clear
        lane committed the overtake into the car (blind overtake
        2026-10-17, three of ten seeds at zero delay). The held vehicle
        advances at its last speed (floored at the road speed) plus the
        ego's; the hold expires after ONC_HOLD_S or once the vehicle would
        have passed."""
        best, best_speed = self._scan_oncoming_live()
        if best != float('inf'):
            return best, best_speed
        hold = getattr(self, '_onc_hold', None)
        if hold is not None:
            t0, d0, v0 = hold
            dt = (self._step_count - t0) * self._onc_hold_dt
            if 0.0 <= dt <= self.ONC_HOLD_S:
                # the held vehicle closes at no less than the road speed, as
                # the gate assumes for a live one
                v_close = max(v0, self.max_speed / 3.6) + max(self._ego_speed, 0.0) / 3.6
                d = d0 - v_close * dt
                if d > 0.5:
                    return d, v0
            self._onc_hold = None
        return best, best_speed

    def overtake_management(self, obstacle_vehicle, set_destination=True):
        """
        Overtake behavior.

        Parameters
        ----------
        obstacle_vehicle : carla.vehicle
            The obstacle vehicle.

        Return
        ------
        vehicle_state : boolean
            Flag indicating whether the vehicle is in dangerous state.
        """
        # obstacle vehicle's location
        obstacle_vehicle_loc = obstacle_vehicle.get_location()
        # Record the subject for the adjacent-lane quick checks below:
        # they evaluate a maneuver AROUND this vehicle, so it must not
        # flag its own bypass path (it did on ~200 wait ticks per run,
        # driving num_overtake_collisions>1 and eternal commit restarts).
        self._precheck_subject_loc = (obstacle_vehicle_loc.x,
                                      obstacle_vehicle_loc.y)
        logger.debug("obstacle vehicle loc: %.1f, %.1f", obstacle_vehicle_loc.x, obstacle_vehicle_loc.y)
        obstacle_vehicle_wpt = self._map.get_waypoint(obstacle_vehicle_loc)
        if obstacle_vehicle_wpt is None:
            # subject off the road network: keep the current lane
            return False

        # whether a lane change is allowed
        left_turn = obstacle_vehicle_wpt.left_lane_marking.lane_change
        right_turn = obstacle_vehicle_wpt.right_lane_marking.lane_change
        import os
        if os.environ.get('BEHAVIOR_DEBUG'):
            print(f"[OVERTAKE DEBUG] lane perms: left={left_turn} right={right_turn} "
                  f"left_marking={obstacle_vehicle_wpt.left_lane_marking.type} "
                  f"left_wpt={obstacle_vehicle_wpt.get_left_lane() is not None}")
        #logger.debug("Left Lane Change: %s" %left_turn)
        #logger.debug("Right lane change: %s" %right_turn)

        #logger.debug("Lane Type: %s" %obstacle_vehicle_wpt.left_lane_marking.type)

        # left and right waypoint of the obstacle vehicle
        left_wpt = obstacle_vehicle_wpt.get_left_lane()
        right_wpt = obstacle_vehicle_wpt.get_right_lane()

        #logger.debug("Left Waypoint: %s" %left_wpt)
        #logger.debug("Right waypoint: %s" %right_wpt)

        #logger.debug("Left Waypoint LAne Id: %s" %left_wpt.lane_id)

        # if the vehicle is able to operate left overtake
        #if (left_turn == carla.LaneChange.Left or left_turn ==
        #    carla.LaneChange.Both or obstacle_vehicle_wpt.left_lane_marking.type == carla.LaneMarkingType.Broken) and \
        #        left_wpt and \
                #obstacle_vehicle_wpt.lane_id * left_wpt.lane_id > 0 and \
        #        left_wpt.lane_type == carla.LaneType.Driving or left_wpt.lane_type == carla.LaneType.Bidirectional:qq
        # get_left_lane() returns None when the subject is in the leftmost
        # lane (or in a junction); the lane_type test must stay inside the
        # guarded conjunction, so a None left lane means no lane change.
        if (left_turn == carla.LaneChange.Left or left_turn ==
            carla.LaneChange.Both or obstacle_vehicle_wpt.left_lane_marking.type == carla.LaneMarkingType.Broken) and \
                left_wpt is not None and \
                (left_wpt.lane_type == carla.LaneType.Driving or left_wpt.lane_type == carla.LaneType.Bidirectional):

            if self._draw_world is not None:
                self._draw_world.debug.draw_point(left_wpt.transform.location, size=.1, life_time=2.0)

            # this not the real plan path, but just a quick path to check
            # collision
            rx, ry, ryaw = self._collision_check.adjacent_lane_collision_check(
                ego_loc=self._ego_pos.location, target_wpt=left_wpt,
                carla_map=self._map,
                overtake=True, world=self._draw_world, oncoming_lane=True)
            vehicle_state, _qv, _qd = self.collision_manager(
                rx, ry, ryaw, self._map.get_waypoint(
                    self._ego_pos.location), True)
            if os.environ.get('BEHAVIOR_DEBUG') and vehicle_state:
                _ql = _qv.get_location() if _qv is not None else None
                print(f"[QUICKCHECK VETO] d={_qd:.1f} "
                      f"at=({_ql.x:.1f},{_ql.y:.1f})" if _ql else
                      "[QUICKCHECK VETO] no-vehicle")
            logger.debug("VehicleState: %s" %vehicle_state)
            #logger.debug("Checked for overtake but possibly saw collision")
            if not vehicle_state:
                logger.debug("left overtake is operated")
                if set_destination:
                    self.overtake_counter = 100
                #next_wpt_list = left_wpt.next(15)
                if left_turn == carla.LaneChange.NONE and obstacle_vehicle_wpt.left_lane_marking.type == carla.LaneMarkingType.Broken and self._ego_speed < 20:
                    logger.debug("performing overtake into opposing flow of traffic")
                    import os
                    if os.environ.get('BEHAVIOR_DEBUG'):
                        print(f"[OVERTAKE DEBUG] !!! OPPOSING TRAFFIC OVERTAKE !!! ego=({self._ego_pos.location.x:.1f}, {self._ego_pos.location.y:.1f})")
                    # self.overtake_counter = 200
                    if set_destination:
                        self.overtake_counter = 50  # just enough to be able to change lanes
                        self.overtake_other_direction = True
                    next_wpt_list = []
                    next_wpt_list.append((left_wpt.previous(5)[0], RoadOption.CHANGELANELEFT))
                    next_wpt_list.append((left_wpt.previous(7)[0], RoadOption.LANEFOLLOW))
                    next_wpt_list.append((left_wpt.previous(10)[0], RoadOption.LANEFOLLOW))
                    next_wpt_list.append((left_wpt.previous(13)[0], RoadOption.LANEFOLLOW))
                    next_wpt_list.append((left_wpt.previous(15)[0], RoadOption.LANEFOLLOW))
                    # input(next_wpt_list)
                    if set_destination:
                        self.overtake_end_wpts.append((obstacle_vehicle_wpt.next(30)[0], RoadOption.CHANGELANERIGHT))
                        self.overtake_end_wpts.append((obstacle_vehicle_wpt.next(32)[0], RoadOption.LANEFOLLOW))
                        self.overtake_end_wpts.append((obstacle_vehicle_wpt.next(34)[0], RoadOption.LANEFOLLOW))
                        self.overtake_end_wpts.append((obstacle_vehicle_wpt.next(36)[0], RoadOption.LANEFOLLOW))
                    # next_wpt_list.extend(self.overtake_end_wpts)
                elif left_turn != carla.LaneChange.NONE:
                    if set_destination:
                        self.overtake_other_direction = False
                    # Floor the lookahead: at crawl/standstill speeds a
                    # speed-proportional plan degenerates to a few meters
                    # (and next(0) raises), leaving the ego wedged mid-merge.
                    next_wpt_list = left_wpt.next(
                        max(self._ego_speed / 3.6 * 6, 15.0))
                    if len(next_wpt_list) == 0:
                        return True

                    next_wpt = next_wpt_list[0]
                    left_wpt = left_wpt.next(5)[0]
                    if set_destination:
                        self.set_destination(
                            left_wpt.transform.location,
                            next_wpt.transform.location,
                            clean=True,
                            end_reset=False)
                    return vehicle_state
                else:
                    return True
                
                if len(next_wpt_list) == 0:
                    #input("Next Waypoint empty")
                    return True
                #self.vehicle.get_world().debug.draw_point(left_wpt.transform.location, color=carla.Color(255,255,0), size=.1, life_time=2.0)

                #input("Next waypoint list size : %s"%len(next_wpt_list))
                #input("Next waypoint calculated")
                next_wpt = next_wpt_list[0]
                #input("Left waypoint next")
                left_wpt = left_wpt.previous(5)[0]
                #input("Drawing Point")

                # for wpt in next_wpt_list:
                #     if isinstance(wpt, tuple):
                #         wpt = wpt[0]
                #     self.vehicle.get_world().debug.draw_point(wpt.transform.location, size=.1, life_time=2.0, color=carla.Color(255,255,0))

                #input("Setting Destination")
                # self.set_destination(
                #     next_wpt.transform.location,
                #     left_wpt.transform.location,
                #     clean=True,
                #     end_reset=False)
                
                if set_destination:
                    self.get_local_planner().get_waypoints_queue().clear()
                    self.get_local_planner().get_trajectory().clear()
                    self.get_local_planner().get_waypoint_buffer().clear()

                    # DEBUG: Breakpoint when overtake path is set
                    import os
                    if os.environ.get('BEHAVIOR_DEBUG'):
                        print(f"[OVERTAKE DEBUG] Setting overtake path with {len(next_wpt_list)} waypoints")

                    self._local_planner.set_global_plan(next_wpt_list, clean=True)
                    rx, ry, rk, ryaw = self._local_planner.generate_path()
                    vehicle_state, _, _ = self.collision_manager(
                        rx, ry, ryaw, self._map.get_waypoint(
                            self._ego_pos.location), True, check_full_path=True)
                    
                    return vehicle_state
                else:
                    logger.debug("checking for collisions along overtake path")
                    dt = 0.05
                    for pred in self.generated_predictions:
                        # Identity filter via anchoring protocol
                        if pred.obstacle_trajectory.obstacle.carla_id == self.vehicle.id:
                            continue

                        # The overtake SUBJECT cannot veto its own
                        # overtake: the candidate path passes deliberately
                        # close beside it (measured: 51/51 commit attempts
                        # rejected by the subject's own prediction).
                        # Oncoming and other traffic still decide.
                        _pt = pred.predicted_trajectory
                        if _pt:
                            _p0 = _pt[0].location
                            if ((_p0.x - obstacle_vehicle_loc.x) ** 2 +
                                    (_p0.y - obstacle_vehicle_loc.y) ** 2) < 16.0:
                                continue

                        # Derive obstacle speed from predicted trajectory
                        pred_traj = pred.predicted_trajectory
                        if len(pred_traj) >= 2:
                            p0, p1 = pred_traj[0].location, pred_traj[1].location
                            obstacle_speed = ((p1.x - p0.x)**2 + (p1.y - p0.y)**2)**0.5 / dt
                        else:
                            obstacle_speed = 0.0

                        collision, ttc = self._collision_check.waypoint_collision_check(
                                next_wpt_list, self._ego_pos.location, self._ego_speed / 3.6,
                                pred.predicted_trajectory, obstacle_speed,
                                world=self._draw_world)

                        # Time-synchronized conflicts inside the maneuver
                        # window only: ttc=1000 is the spatial-overlap
                        # fallback (same convention as the main collision
                        # pass) — stationary ghosts and the WF duplicate
                        # of the subject vetoed 80/84 commit attempts.
                        if collision and ttc < 20.0:
                            import os as _os2
                            if _os2.environ.get('BEHAVIOR_DEBUG'):
                                _o = pred.obstacle_trajectory.obstacle
                                _a = pred.predicted_trajectory[0].location \
                                    if pred.predicted_trajectory else None
                                print(f"[PRECHECK VETO] cid={_o.carla_id} "
                                      f"tid={_o.track_id} ttc={ttc} "
                                      f"anchor=({_a.x:.1f},{_a.y:.1f})"
                                      if _a else "[PRECHECK VETO] no-anchor")
                            self.planning_metrics.update(self._ego_speed / 3.6, ttc)
                            return True

                    return False

        if (right_turn == carla.LaneChange.Right or right_turn ==
            carla.LaneChange.Both) and \
                right_wpt and \
                obstacle_vehicle_wpt.lane_id * right_wpt.lane_id > 0 \
                and right_wpt.lane_type == carla.LaneType.Driving:
            rx, ry, ryaw = self._collision_check.adjacent_lane_collision_check(
                ego_loc=self._ego_pos.location,
                target_wpt=right_wpt,
                overtake=True,
                carla_map=self._map,
                world=self._draw_world)

            vehicle_state, _, _ = self.collision_manager(
                rx, ry, ryaw, self._map.get_waypoint(
                    self._ego_pos.location), True)
            if not vehicle_state:
                logger.debug("right overtake is operated")
                # Same floor as the left branch: keep the merge plan viable
                # from standstill.
                next_wpt_list = right_wpt.next(
                    max(self._ego_speed / 3.6 * 6, 15.0))
                if len(next_wpt_list) == 0:
                    return True

                next_wpt = next_wpt_list[0]
                right_wpt = right_wpt.next(5)[0]
                if set_destination:
                    self.overtake_other_direction = False
                    self.overtake_counter = 100
                    self.set_destination(
                        right_wpt.transform.location,
                        next_wpt.transform.location,
                        clean=True,
                        end_reset=False)
                #input("Destination Reset due to right turn or overtake")
                return vehicle_state

        return True

    def lane_change_management(self):
        """
        Identify whether a potential hazard exits if operating lane change.

        Returns
        -------
        vehicle_state : boolean
            Whether the lane change is dangerous.
        """
        ego_wpt = self._map.get_waypoint(self._ego_pos.location)
        ego_lane_id = ego_wpt.lane_id
        target_wpt = None

        # check the closest waypoint on the adjacent lane
        for wpt in self.get_local_planner().get_waypoint_buffer():
            if wpt[0].lane_id != ego_lane_id:
                target_wpt = wpt[0]
                break
        if not target_wpt:
            return True

        rx, ry, ryaw = self._collision_check.adjacent_lane_collision_check(
            ego_loc=self._ego_pos.location,
            target_wpt=target_wpt,
            overtake=False,
            carla_map=self._map,
            world=self._draw_world)
        vehicle_state, _, _ = self.collision_manager(
            rx, ry, ryaw, self._map.get_waypoint(
                self._ego_pos.location), adjacent_check=True)
        return not vehicle_state

    def _set_detection_velocity_from_tracks(self):
        """Give each detection the velocity of the vehicle's own tracking (ECAV_GT_SPEED_RETRIEVE=0).

        Without the simulator's velocity a detection carries none. The forecast nearest to the detection (within
        3 m, the radius of the simulator match it replaces) gives the velocity, from its first two points one tick
        apart, as in the forecast conflict test of the collision manager. Every reader of a detection's speed
        (blocking lead, car following, hazard branch) then uses that estimate. A detection without a forecast
        keeps zero velocity.
        """
        speeds = []
        for vehicle in self.obstacle_vehicles:
            if not isinstance(vehicle, ObstacleVehicle) or getattr(vehicle, 'carla_id', -1) != -1:
                continue
            speeds.append(None)
            loc = vehicle.get_location()
            best, best_d2 = None, 9.0
            for pred in self.generated_predictions or []:
                traj = pred.predicted_trajectory
                if len(traj) < 2:
                    continue
                p0, p1 = traj[0].location, traj[1].location
                d2 = (p0.x - loc.x) ** 2 + (p0.y - loc.y) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best = ((p1.x - p0.x) / 0.05, (p1.y - p0.y) / 0.05)
            if best is not None:
                vehicle.set_velocity(carla.Vector3D(best[0], best[1], 0.0))
                speeds[-1] = round(math.hypot(best[0], best[1]), 1)
        if os.environ.get('PERC_TRACE') and speeds and self._tick_counter % 20 == 0:
            logger.info("[SENSOR VEL] id=%s tick=%d detections=%d with_forecast=%d speed_mps=%s", self.vehicle.id,
                        self._tick_counter, len(speeds), sum(s is not None for s in speeds), speeds)

    def car_following_manager(self, vehicle, distance, target_speed=None):
        """
        Module in charge of car-following behaviors when there's
        someone in front of us.

        Parameters
        ----------
        vehicle : carla.vehicle)
            Leading vehicle to follow.

        distance : float
            distance from leading vehicle.

        target_speed : float
            The target car following speed.

        Returns
        -------
        target_speed : float
            The target speed for the next step.

        target_loc : carla.Location
            The target location.
        """
        if not isinstance(vehicle, ObstacleVehicle):
            return
        if not target_speed:
            target_speed = self.max_speed - self.speed_lim_dist

        vehicle_speed = get_speed(vehicle)

        # Deterministic standoff behind a STOPPED lead: stop the approach at
        # ~15 m center distance (~8 m bumper gap) instead of letting RSS
        # emergency braking pick the stop point. RSS braking from full speed
        # halts anywhere from 8 m down to <1 m bumper gap run-to-run, and an
        # overtake launched from a sub-2 m gap clips the subject's corner
        # while steering out (measured). Not applied during the launch
        # itself, where distance shrinks as the ego pulls alongside.
        if not self.do_overtake and vehicle_speed < 2.0:
            if distance < 25.0:
                return 0
            if distance < 50.0:
                # approach a stopped lead slowly so the 25 m standoff stop is
                # reachable within braking distance (from 40 km/h it is not)
                return min(15.0, target_speed)

        delta_v = max(1, (self._ego_speed - vehicle_speed) / 3.6)
        ttc = distance / delta_v if delta_v != 0 else distance / \
                                                      np.nextafter(0., 1.)

        if self.ttc is not None:
            self.ttc = ttc
        # Under safety time distance, slow down.
        if self.safety_time > ttc > 0.0:
            target_speed = min(positive(vehicle_speed - self.speed_decrease),
                               target_speed)

        # Actual safety distance area, try to follow the speed of the vehicle
        # in front.
        else:
            # A stopped lead is never PERCEIVED at exactly 0 (tracking jitter
            # ~0.5-2 km/h), so an == 0 test hands the PID vehicle_speed+1 and
            # the ego creeps into the lead's bumper (measured: 883 contact
            # ticks grinding a stopped truck). Treat near-stopped as stopped —
            # except while an overtake is executing: the launch phase still
            # sees the stopped subject on the early curved path, and a 0
            # target deadlocks the maneuver into a corner-grind at the truck.
            if self.do_overtake and vehicle_speed < 2.0:
                # Committed overtake of a stationary subject: the subject is
                # constantly predicted (edge/GT), so this branch re-triggers
                # every tick; following it at vehicle_speed+1 pins the launch
                # to a 1-2 km/h creep into its corner. Proceed at the reduced
                # overtake speed; the <3 m emergency stop still guards.
                target_speed = min(25.0, target_speed)
            elif vehicle_speed < 2.0:
                target_speed = 0
            else:
                target_speed = min(vehicle_speed + 1, target_speed)
        return target_speed

    def left_turn_at_intersection(self, waypoint_buffer):
        """
        Check the next waypoints to see if it is a left turn at the intersection.

        Parameters
        ----------
        objects : dict
            The dictionary contains all objects info.

        waypoint_buffer : deque
            The waypoint buffer.

        Returns
        -------
        is_junc : boolean
            Whether there is any future waypoint in the junction shortly.
        """
        
        yaw_change = 0
        starting_yaw = waypoint_buffer[0][0].transform.rotation.yaw
        #logger.debug("Waypoint buffer size: %s" %len(waypoint_buffer))
        for i, (wpt, _) in enumerate(waypoint_buffer):
            #logger.debug("Waypoint is junction: %s" %wpt.is_junction)
            if wpt.is_junction and i < 3:
                for wpt, _ in waypoint_buffer:
                    yaw_change = wpt.transform.rotation.yaw - starting_yaw
                    #logger.debug("Yaw Change: %s" %yaw_change)
                    #logger.debug("Waypoint road id: %s Waypoint start road id: %s" %(wpt.road_id, waypoint_buffer[0][0].road_id))
                    
                    #self.vehicle.get_world().debug.draw_point(wpt.transform.location, size=.1, life_time=2.0)
                    #if wpt.road_id != waypoint_buffer[0][0].road_id and \
                    if yaw_change < -60 and \
                            yaw_change > -120:
                        #logger.debug("Making a left turn at intersection")
                        return True
        return False

    def is_intersection(self, objects, waypoint_buffer):
        """
        Check the next waypoints is near the intersection. This is done by
        check the distance between the waypoints and the traffic light.

        Parameters
        ----------
        objects : dict
            The dictionary contains all objects info.

        waypoint_buffer : deque
            The waypoint buffer.

        Returns
        -------
        is_junc : boolean
            Whether there is any future waypoint in the junction shortly.
        """
        #logger.debug("Check intersection")
        for tl in objects['traffic_lights']:
            for wpt, _ in waypoint_buffer:
                distance = \
                    tl.get_location().distance(wpt.transform.location)
                #logger.debug(distance)
                if distance < 15:
                    #logger.debug("is Intersection")
                    return True
        return False

    def _graded_hazard_speed_kmh(self, base_kmh=None):
        """Target speed while a hazard response other than 'stop' holds.
        speed_adapt: the fixed adapt speed. ttc_graded: max_speed scaled by
        ttc / horizon, clipped to [0, 1], so the deceleration grows as the
        predicted time to collision shrinks. Never above base_kmh when given."""
        if self.hazard_response == 'ttc_graded':
            ttc = getattr(self, 'ttc', None)
            tick = (self._current_global_tick
                    if getattr(self, '_current_global_tick', None) is not None
                    else getattr(self, '_step_count', 0))
            try:
                ttc_f = float(ttc)
            except (TypeError, ValueError):
                ttc_f = None
            if ttc_f is not None and ttc_f < self.ttc_graded_horizon_s:
                # a hazard flagged this tick: keep it for the ticks between flags
                self._graded_ttc_held = (ttc_f, tick)
            elif self._speed_adapt_hold and self._graded_ttc_held is not None:
                # No flag this tick while the response holds. self.ttc is reset
                # to 1000 every step and the time-synchronised check flags a
                # perpendicular crossing only intermittently (the predicted
                # miss hovers at its threshold), so the target used to revert
                # to max speed between flags and the hero never slowed
                # (straight crossing, every seed at 0 to 200 ms, 2026-10-22).
                # Carry the last flagged TTC forward, less the time elapsed.
                t0, tick0 = self._graded_ttc_held
                ttc_f = max(0.0, t0 - (tick - tick0) * 0.05)
            try:
                frac = min(1.0, max(0.0, ttc_f / self.ttc_graded_horizon_s))
            except (TypeError, ZeroDivisionError):
                frac = 0.0
            target = self.max_speed * frac
        else:
            target = self.speed_adapt_target_kmh
        if base_kmh:
            target = min(base_kmh, target)
        return target

    def is_close_to_destination(self):
        """
        Check if the current ego vehicle's position is close to destination

        Returns
        -------
        flag : boolean
            It is True if the current ego vehicle's position is close to destination

        """
        flag = abs(self._ego_pos.location.x - self.end_waypoint.transform.location.x) <= 10 and \
               abs(self._ego_pos.location.y - self.end_waypoint.transform.location.y) <= 10
        return flag

    def check_lane_change_permission(self, lane_change_allowed, collision_detector_enabled, rk):
        """
        Check if lane change is allowed.
        Several conditions will influence the result such as the road curvature, collision detector, overtake and push status.
        Please refer to the code for complete conditions.

        Parameters
        ----------
        lane_change_allowed : boolean
            Previous lane change permission.

        collision_detector_enabled : boolean
            True if collision detector is enabled.

        rk : list
            List of planned path points' curvatures.

        Returns
        -------
        lane_change_enabled : boolean
            True if lane change is allowed


        """
        # the lane change is forbidden if driving within a large curve
        if len(rk) > 2 and np.mean(np.abs(np.array(rk))) > 0.04:
            lane_change_allowed = False
        # change the lane change permission only when all of the following conditions are satisfied:
        # * collision detector is enabled : otherwise we won't perform collision check for lane change.
        # * lane id changes and lane lateral changes : makes sure it is indeed a lane change happen in our planned route.
        # * overtake hasn't happened : if previously we have been doing an overtake, then lane change should not be allowed.
        # * destination is not pushed : if we have been doing destination pushed, then lane change should not be allowed.
        lane_change_enabled_flag = collision_detector_enabled and \
               self.get_local_planner().lane_id_change and \
               self.get_local_planner().lane_lateral_change and \
               self.overtake_counter <= 0 and \
               not self.destination_push_flag
        # Only a lane change refused by the adjacent-lane check is "blocked";
        # the curvature refusal above is not. The push case keys on this flag,
        # not on lane_change_allowed: with the latter, every sharp turn pushed
        # the destination along the nearest lane, which inside Town03's
        # junction is a different road (291 straight on instead of 263, or
        # 316/350/255 the other way), and the hero overshot the turn entry or
        # was routed around the block (oracle_diag / policy_smoke 2026-10-14).
        self.lane_change_blocked = False
        if lane_change_enabled_flag:
            self.lane_change_blocked = not self.lane_change_management()
            lane_change_allowed = lane_change_allowed and not self.lane_change_blocked
            if not lane_change_allowed:
                logger.debug("lane change not allowed")

        return lane_change_allowed

    def get_push_destination(self, ego_vehicle_wp, is_intersection):
        """
        Get the destination for push operation.

        Parameters
        ----------
        ego_vehicle_wp : carla.waypoint
            Ego vehicle's waypoint.

        is_intersection : boolean
            True if in the intersection.

        Returns
        -------
        reset_target : carla.waypoint
            Temporal push destination.

        """
        waypoint_buffer = self.get_local_planner().get_waypoint_buffer()
        reset_index = len(waypoint_buffer) // 2

        # when it comes to the intersection, we need to use the future
        # waypoint to make sure the next waypoint is at the same lane
        # next() returns an empty list at the end of a road segment (a hero
        # held at a junction stop line hit this); fall back to the waypoint
        # itself rather than raising out of the planner step.
        if is_intersection and len(waypoint_buffer) > 0:
            base_wp = waypoint_buffer[reset_index][0]
            nxt = base_wp.next(max(self._ego_speed / 3.6, 10.0))
        else:
            base_wp = ego_vehicle_wp
            nxt = ego_vehicle_wp.next(max(self._ego_speed / 3.6 * 3, 10.0))
        reset_target = nxt[0] if nxt else base_wp
        logger.debug(
            'Vehicle id: %d :destination pushed forward because of '
            'potential collision, reset destination :%f. %f, %f' %
            (self.vehicle.id, reset_target.transform.location.x,
             reset_target.transform.location.y,
             reset_target.transform.location.z))
        return reset_target

    def run_step(
            self,
            target_speed=None,
            collision_detector_enabled=True,
            lane_change_allowed=True):
        """
        Execute one step of navigation

        Parameters
        __________
        collision_detector_enabled : boolean
            Whether to enable collision detection.

        target_speed : float
            A manual order to achieve certain speed.

        lane_change_allowed : boolean
            Whether lane change is allowed. This is passed from
            platoon behavior agent.

        Returns
        -------
        control : carla.VehicleControl
            Vehicle control of the next step.
        """

        agent_step_start_time = time.time()
        self._step_count += 1
        if self._step_count <= self.start_hold_ticks:
            if self._step_count == 1:
                logger.info("[HOLD] start hold for %d ticks", self.start_hold_ticks)
            return 0, None
        if self.overtake_allowed_origin:
            # every step, so the oncoming hold follows the live tracks
            self._scan_oncoming_live()
        # retrieve ego location
        ego_vehicle_loc = self._ego_pos.location
        if len(self.ego_location_buffer) == 10:
            self.ego_location_buffer.pop(0)
        self.ego_location_buffer.append(ego_vehicle_loc)
        ego_vehicle_wp = self._map.get_waypoint(ego_vehicle_loc)
        waipoint_buffer = self.get_local_planner().get_waypoint_buffer()
        #logger.debug(waipoint_buffer)
        # ttc reset to 1000 at the beginning
        self.ttc = 1000
        # when overtake_counter > 0, another overtake/lane change is forbidden
        if self.overtake_counter > 0 and not self.overtake_other_direction \
                and self._committed_brake_ttl <= 0:
            # Do not burn maneuver time while RSS proper response has the ego
            # stopped: the timer expiring mid-stall advanced the state machine
            # to return-to-lane while still behind the subject (measured:
            # return path rejoined into the truck at 11 m/s).
            self.overtake_counter -= 1

        # we reset destination push flag for every n rounds
        if self.destination_push_flag > 0:
            self.destination_push_flag -= 1
        
        #logger.debug(self.objects)
        # use traffic light to detect intersection
        is_intersection = self.is_intersection(self.objects, waipoint_buffer)
        #logger.debug("Is Intersection: %s" %is_intersection)

        start_time = time.time()
        # 0. Simulation ends condition
        if self.is_close_to_destination():

            # eCLOUD
            if self._is_dist:
                return -1, None # eCloud: Use -1 to indicate simulation end. Need a better way than this.
            elif self._exit_on_destination:
                sys.exit(0)
            else:
                # Non-hero ego in multi-ego scenario: just stop, don't kill sim
                return 0, None
        end_time = time.time()
        self.planning_metrics.update_agent_step_list(0, end_time-start_time)
        logger.debug("step 0 complete")

        start_time = time.time()
        # 1. Traffic light management
        if self.traffic_light_manager(ego_vehicle_wp) != 0:
            # TODO - eCLOUD: (we have no traffic lights in sims yet)
            logger.warning("[STOP] traffic light")
            return 0, None
        end_time = time.time()
        self.planning_metrics.update_agent_step_list(1, end_time-start_time)
        logger.debug("step 1 complete")

        start_time = time.time()
        # 2. when the temporary route is finished, we return to the global route
        if len(self.get_local_planner().get_waypoints_queue()) == 0 \
                and len(self.get_local_planner().get_waypoint_buffer()) <= 1:
            logger.debug('Global Destination Reset!')
            #input("Waypoint Buffer Size: %s"  %len(self.get_local_planner().get_waypoint_buffer()))
            # in case the vehicle is disabled overtaking function
            # at the beginning
            self.overtake_allowed = True and self.overtake_allowed_origin
            self.lane_change_allowed = True
            self.destination_push_flag = 0
            rerouted = self.set_destination(
                ego_vehicle_loc,
                self.end_waypoint.transform.location,
                clean=True,
                clean_history=True)
            
            if rerouted == -1:
                logger.warning("[STOP] reroute failed")
                return 0, None

        end_time = time.time()
        logger.debug("Local planner destination reached block: %s" %(end_time - start_time))
        self.planning_metrics.update_agent_step_list(2, end_time-start_time)
        logger.debug("step 2 complete")

        # intersection behavior. if the car is near a intersection, no overtake is allowed
        if is_intersection:
            logger.debug("Overake not allowed because of intersection")
            self.overtake_allowed = False
        else:
            logger.debug("Overtake is allowed because not in intersection")
            self.overtake_allowed = True and self.overtake_allowed_origin

        start_time = time.time()
        # 3. Path generation based on the global route
        rx, ry, rk, ryaw = self._local_planner.generate_path()
        end_time = time.time()
        logger.debug("Local planner path generation time: %s" %(end_time - start_time))
        self.planning_metrics.update_agent_step_list(3, end_time-start_time)
        logger.debug("step 3 complete")

        # 4. check whether lane change is allowed
        start_time = time.time()
        self.lane_change_allowed = self.check_lane_change_permission(lane_change_allowed, collision_detector_enabled, rk)
        end_time = time.time()
        self.planning_metrics.update_agent_step_list(4, end_time-start_time)
        logger.debug("step 4 complete")
        logger.debug("Lane change Allowed: %s" %self.lane_change_allowed)

        # 5. Check if left turn at intersection
        if is_intersection:
            left_turn = self.left_turn_at_intersection(waipoint_buffer)
            #logger.debug("Left Turn at Intersection: %s" %left_turn)
        else:
            left_turn = False

        # 5. Collision check
        start_time = time.time()
        is_hazard = False
        if collision_detector_enabled:
            is_hazard, obstacle_vehicle, distance = self.collision_manager(
                rx, ry, ryaw, ego_vehicle_wp, is_left_turn_at_intersection=left_turn)

        # 5b. Blocked-state detection for overtake arming. TTC-based hazard
        # clears once the ego has stopped behind a stationary lead (no
        # time-synchronized conflict), so branch 9 (overtake) can never arm
        # from predictions alone and the ego holds forever. A stationary
        # predicted obstacle in-lane just ahead of a crawling ego IS the
        # overtake trigger state.
        if (not is_hazard and self.overtake_allowed
                and not self.do_overtake
                and self._ego_speed < 4.0 and self._ego_pos is not None):
            # (once the overtake is committed, the maneuver IS the response
            # to the blockage: keeping the hazard latched routed the ladder
            # into car-following behind the very truck being overtaken)
            lead = self._find_blocking_lead()
            if lead is not None:
                self._blocked_ticks = getattr(self, '_blocked_ticks', 0) + 1
                self._blocked_absent = 0
                self._blocked_subject = lead
            else:
                # LATCH, don't decay: a stopped ego occludes its own blocker
                # from the RSU (measured: truck track culled ~12 s after the
                # ego parks behind it, arming permanently lost). At 2 m
                # range, absence of new evidence is not evidence of absence.
                # Release only on sustained POSITIVE absence.
                self._blocked_absent = getattr(self, '_blocked_absent', 0) + 1
                if self._blocked_absent > 25:  # ~5 s of affirmative clear
                    self._blocked_ticks = 0
                    self._blocked_subject = None
            subject = lead if lead is not None                 else getattr(self, '_blocked_subject', None)
            if getattr(self, '_blocked_ticks', 0) > 15 and subject is not None:
                is_hazard = True
                obstacle_vehicle = subject
                lloc = subject.get_location()
                distance = ((lloc.x - self._ego_pos.location.x) ** 2 +
                            (lloc.y - self._ego_pos.location.y) ** 2) ** 0.5
        elif self._ego_speed >= 4.0:
            # moving again: the latch releases
            self._blocked_subject = None
            self._blocked_ticks = 0
            self._blocked_absent = 0

        # 5c. In-path stationary lead during APPROACH. The TTC hazard check
        # classifies a stopped vehicle ON the ego's path as a parked car
        # (spatial fallback, ttc=1000, no collision course), so car-following
        # never engages on approach; the only stop then comes from an RSS
        # emergency latch whose full-brake stop point scatters 2-8 m from the
        # lead's bumper, and an overtake launched from that gap understeers
        # into the lead's corner (measured). A stationary vehicle on the path
        # IS a lead: engage car-following early so the approach decelerates
        # to the standoff deterministically. The standoff exists for the
        # overtake launch; a scenario that forbids overtaking (the junction
        # geometries) must not stop for a stationary object beside its path.
        # The hero's own perception places the junction's parked column at
        # 1.6 to 1.7 m lateral, inside the 1.75 m lane gate, and the hero
        # then stalled on the approach in seven of ten seeds (2026-10-16).
        if (not is_hazard and not self.do_overtake
                and self.overtake_allowed_origin
                and self._ego_speed >= 4.0 and self._ego_pos is not None):
            _lead = self._find_blocking_lead(max_ahead=60.0)
            if _lead is not None:
                _ll = _lead.get_location()
                is_hazard = True
                obstacle_vehicle = _lead
                distance = ((_ll.x - self._ego_pos.location.x) ** 2 +
                            (_ll.y - self._ego_pos.location.y) ** 2) ** 0.5

        # RSS-inspired proper response: once a prediction collision is
        # detected, the ego must execute a "proper response" (braking) until
        # a provably safe state is reached.  Without this, decelerating
        # changes the ego's projected path → collision check says "safe" →
        # ego accelerates → collision reappears (oscillation).
        #
        # Enter condition:  prediction collision with TTC < time_ahead
        # Proper response:  emergency stop (target_speed = 0)
        # Exit conditions:  (a) ego has stopped (speed < 2 km/h), OR
        #                   (b) obstacle has cleared — its lateral distance
        #                       to ego is growing for consecutive ticks, OR
        #                   (c) safety TTL expires (fallback upper bound)
        ego_loc = self._ego_pos.location if self._ego_pos else None

        # The committed overtake SUBJECT is exempt from proper response:
        # passing it closely is the maneuver, and with edge/GT perception the
        # stationary subject is predicted every tick, so RSS re-latched on it
        # each time the ego moved to pass (measured: ego pinned at the truck
        # tail for the whole run, 32 latches on cid=198). Every other threat,
        # in particular the oncoming, still triggers proper response.
        _rss_subject_exempt = False
        if is_hazard and self.do_overtake and obstacle_vehicle is not None \
                and getattr(self, '_overtake_subject_loc', None) is not None:
            _ol = obstacle_vehicle.get_location()
            _sx, _sy = self._overtake_subject_loc
            if ((_ol.x - _sx)**2 + (_ol.y - _sy)**2) ** 0.5 < 4.0:
                _rss_subject_exempt = True

        if is_hazard and not _rss_subject_exempt \
                and self.ttc < self._collision_check.time_ahead:
            # Enter proper response — record the threatening obstacle
            # and force emergency stop immediately (distance=0 bypasses
            # car_following → local_planner → PID, which only gives
            # gentle braking; emergency stop gives brake=1.0)
            self._committed_brake_ttl = max(
                self._committed_brake_ttl,
                max(20, int(self.ttc / 0.05)))
            if self.hazard_response in ('speed_adapt', 'ttc_graded'):
                self._speed_adapt_hold = True
            else:
                distance = 0  # force emergency stop on FIRST tick too
            if obstacle_vehicle is not None and ego_loc is not None:
                obs_loc = obstacle_vehicle.get_location()
                self._rss_threat_carla_id = getattr(
                    obstacle_vehicle, 'carla_id', -1)
                self._rss_last_lateral_dist = (
                    (obs_loc.x - ego_loc.x)**2 +
                    (obs_loc.y - ego_loc.y)**2)**0.5
                self._rss_lateral_growing_ticks = 0
            logger.warning("[RSS] Enter proper response — TTC=%.2fs, "
                          "ego_speed=%.1f km/h, threat_cid=%s",
                          self.ttc, self._ego_speed, self._rss_threat_carla_id)

        elif self._committed_brake_ttl > 0:
            # In proper response. Evaluate ONLY the formal exit conditions,
            # regardless of the instantaneous hazard flag: as braking
            # succeeds, TTC = gap/speed balloons past time_ahead, which
            # used to satisfy neither the enter branch (needs TTC small)
            # nor this hold (needed is_hazard False) — the forced stop
            # evaporated mid-brake and car-following re-accelerated into
            # the blocker (measured oscillation 40->17->25->9->34 km/h).
            safe = False

            # (a) Ego has stopped
            if self._ego_speed < 2.0:
                safe = True
                logger.warning("[RSS] Exit: ego stopped (%.1f km/h)",
                               self._ego_speed)

            # (b) Obstacle lateral distance growing (cleared the path)
            if not safe and ego_loc is not None:
                threat_dist = self._find_threat_distance(
                    ego_loc, self._rss_threat_carla_id)
                if threat_dist is not None:
                    if threat_dist > self._rss_last_lateral_dist + 0.5:
                        self._rss_lateral_growing_ticks += 1
                    else:
                        self._rss_lateral_growing_ticks = 0
                    self._rss_last_lateral_dist = threat_dist
                    if self._rss_lateral_growing_ticks >= 3:
                        safe = True
                        logger.warning(
                            "[RSS] Exit: obstacle clearing (dist=%.1f, "
                            "growing %d ticks)", threat_dist,
                            self._rss_lateral_growing_ticks)

            # (c) TTL fallback (upper bound safety net)
            self._committed_brake_ttl -= 1
            if self._committed_brake_ttl <= 0:
                safe = True
                logger.warning("[RSS] Exit: TTL expired")

            if not safe:
                is_hazard = True
                if self.hazard_response in ('speed_adapt', 'ttc_graded'):
                    self._speed_adapt_hold = True
                else:
                    distance = 0  # force emergency stop
                logger.debug(
                    "[RSS] Proper response active — TTL=%d, "
                    "ego_speed=%.1f km/h",
                    self._committed_brake_ttl, self._ego_speed)
            else:
                self._committed_brake_ttl = 0
                self._rss_lateral_growing_ticks = 0
                self._speed_adapt_hold = False
                self._graded_ttc_held = None

        car_following_flag = False

        import os as _os
        if _os.environ.get('BEHAVIOR_DEBUG'):
            print(f"[BRANCH] hz={int(is_hazard)} v={self._ego_speed:.1f} "
                  f"oc={self.overtake_counter} wc={self.overtake_wait_counter} "
                  f"do={int(self.do_overtake)} "
                  f"bt={getattr(self, '_blocked_ticks', 0)} "
                  f"lca={int(self.lane_change_allowed)} "
                  f"oa={int(self.overtake_allowed)} "
                  f"ii={int(bool(is_intersection))} "
                  f"pcr={int(bool(self.get_local_planner().potential_curved_road))} "
                  f"d={distance if is_hazard else -1:.1f}")
        end_time = time.time()
        self.planning_metrics.update_agent_step_list(5, end_time-start_time)
        logger.debug("step 5 complete")

        # hazard_response 'none': the free-flow arm of the encounter check
        # (review of Oct 29). The planner follows its route at the target
        # speed and never responds to a hazard, so the run records the
        # ego's unbraked arrival at the conflict and the collision that
        # follows. Every hazard source above is ignored, not only the
        # shared forecasts.
        if self.hazard_response == 'none':
            is_hazard = False
            obstacle_vehicle = None

        if is_hazard and obstacle_vehicle is None:
            # Hazard with no actionable obstacle (detection-gap tick while
            # the RSS hold keeps the hazard raised): every branch below is
            # obstacle-centric, so this state used to fall through to
            # NORMAL BEHAVIOR at max speed (measured: acceleration bursts
            # between braking clusters, straight into the blocker). The
            # only safe response is to keep braking.
            if self.hazard_response in ('speed_adapt', 'ttc_graded') and self._speed_adapt_hold:
                return self._local_planner.run_step(
                    rx, ry, rk, target_speed=self._graded_hazard_speed_kmh())
            logger.warning("[STOP] hazard without obstacle (ttl=%d)", self._committed_brake_ttl)
            # The hold skips run_step, the only caller of pop_buffer. Keep
            # consuming the path here: at highway speed the ego covers 50 m
            # under the hold, the passed waypoints stay at the head of the
            # buffer (pop_buffer only drops waypoints within min_dist), and
            # on release the target is behind the car (measured on the
            # highway merge: err_deg=-145, full steer, off the carriageway).
            self._local_planner.pop_buffer(self._ego_pos)
            return 0, None

        if not is_hazard:
            if self.overtake_counter > 0 and self.overtake_other_direction \
                    and self._committed_brake_ttl <= 0:
                self.overtake_counter -= 1
            self.hazard_flag = False

        # 6. composite steps 7 - 9
        # 7. push case. Push the car to a temporary destination when original lane change action can't be executed
        # The case that the vehicle is doing lane change as planned
        # but found vehicle blocking on the other lane
        start_time = time.time()
        end_time_7 = start_time
        end_time_8 = start_time
        end_time_9 = start_time
        logger.debug("Hazard: %s" %(is_hazard))
        # if is_hazard:
        #     input("Hazard: %s" %(is_hazard))
        if self.lane_change_blocked and \
                self.get_local_planner().potential_curved_road \
                and not self.destination_push_flag and \
                self.overtake_counter <= 0 and \
                not self.overtake_other_direction:
            self.overtake_allowed = False
            # get push destination based on intersection flag and current waypoint (rule-based)
            reset_target = self.get_push_destination(ego_vehicle_wp, is_intersection)
            # set the flag, so the push operation is not allowed for the next few frames.
            self.destination_push_flag = 90
            # DEBUG: Breakpoint when push destination is set
            import os
            if os.environ.get('BEHAVIOR_DEBUG'):
                print(f"[PUSH DEBUG] Push destination: ego=({ego_vehicle_loc.x:.1f}, {ego_vehicle_loc.y:.1f}), target=({reset_target.transform.location.x:.1f}, {reset_target.transform.location.y:.1f})")
            self.set_destination(
                ego_vehicle_loc,
                reset_target.transform.location,
                clean=True,
                end_reset=False)
            logger.debug("Doing lane change as planned but found vehicle blocking other lane")
            rx, ry, rk, ryaw = self._local_planner.generate_path()
            end_time_7 = time.time()

        # 8. the case that vehicle is blocking in front and overtake not
        # allowed or it is doing overtaking the second condition is to
        # prevent successive overtaking
        #
        # potential_curved_road removed from this guard (2026-08-22): it
        # latches True on merge-zone geometry the local planner reads as
        # curved and then does not reliably clear, permanently forcing
        # car-following even once overtake_allowed=True and
        # overtake_counter<=0 — confirmed as the proximate cause of a
        # sustained ego/stationary-obstacle collision (creep-into-obstacle;
        # see docs/kb/wiki/current_state.md, Phase 2 Step 1 collision
        # investigation). The two remaining conditions (overtake not
        # allowed, or an overtake already in its cooldown counter) are
        # sufficient to justify car-following on their own.
        elif is_hazard and (not left_turn) and (not self.overtake_allowed or
                self.overtake_counter > 0):
            #logger.debug("Vehicle is blocking in front or overtake is not allowed")
            #logger.debug("Overtake Allowed: %s" %self.overtake_allowed)
            #logger.debug("Overtake Counter: %s" %self.overtake_counter)
            car_following_flag = True
            end_time_8 = time.time()
        # 9. overtake handeling
        elif is_hazard and self.overtake_allowed and \
                self.overtake_counter <= 0  and obstacle_vehicle != None:
            logger.debug("Overtake Allowed and overtake counter is 0")
            import os
            # The braking hazard target (earliest conflicting trajectory —
            # any lane, any prediction mode) is NOT the overtake subject.
            # The overtake subject is by definition the same-lane blocking
            # lead; resolve it independently. Conflating the two handed
            # cross-road prediction modes to the lane gate, which then
            # (correctly) rejected every overtake.
            overtake_subject = self._find_blocking_lead(max_ahead=30.0) \
                or getattr(self, '_blocked_subject', None)
            if overtake_subject is not None:
                obstacle_vehicle = overtake_subject
                # Keep distance consistent with the resolved subject:
                # min-distance selection may have priced a DIFFERENT
                # vehicle (a far oncoming conflict's TTC-distance), and a
                # subject/distance mismatch lets car-following chase the
                # far target straight into the near one.
                _sl = overtake_subject.get_location()
                distance = positive(
                    ((_sl.x - self._ego_pos.location.x) ** 2 +
                     (_sl.y - self._ego_pos.location.y) ** 2) ** 0.5
                    - float(self.vehicle.bounding_box.extent.x) - 2.6)
            if os.environ.get('BEHAVIOR_DEBUG'):
                print(f"[OVERTAKE DEBUG] Hazard detected! subject="
                      f"{'resolved' if overtake_subject is not None else 'FALLBACK ttc target'}, "
                      f"ego_pos=({self._ego_pos.location.x:.1f}, {self._ego_pos.location.y:.1f})")
            obstacle_speed = 0.0
            if isinstance(obstacle_vehicle, ObstacleVehicle):
                obstacle_speed = get_speed(obstacle_vehicle)
            obstacle_lane_id = self._map.get_waypoint(obstacle_vehicle.get_location()).lane_id
            ego_lane_id = self._map.get_waypoint(
                self._ego_pos.location).lane_id
            if os.environ.get('BEHAVIOR_DEBUG'):
                _ol = obstacle_vehicle.get_location()
                print(f"[OVERTAKE DEBUG] gates: ego_lane={ego_lane_id} "
                      f"obs_lane={obstacle_lane_id} ego_v={self._ego_speed:.1f} "
                      f"obs_v={obstacle_speed:.1f} obs_loc=({_ol.x:.1f},{_ol.y:.1f})")
            #logger.debug("Ego Lane Id: %s" %ego_lane_id)
            #logger.debug("Obstacle Lane ID: %s" %obstacle_lane_id)
            # overtake the obstacle vehicle only when speed is bigger and the
            # lane id is the same
            if ego_lane_id == obstacle_lane_id:
                # this flag is used for transition from cut-in joining to back
                # joining
                self.hazard_flag = is_hazard
                # we only consider overtaking when speed is faster than the
                # front obstacle
                if self._ego_speed >= obstacle_speed - 5:
                    # we want to perform an overtake, but we have to wait first
                    if self.overtake_wait_counter > 0 and not self.do_overtake:
                        logger.debug("overtake wait counter: %s", self.overtake_wait_counter)
                        self.overtake_wait_counter -= 1
                        collision = self.overtake_management(obstacle_vehicle, set_destination=False)
                        if collision:
                            self.num_overtake_collisions += 1
                            if os.environ.get('BEHAVIOR_DEBUG'):
                                print(f"[WAIT VETO] num={self.num_overtake_collisions}")
                            logger.debug("num collisions in overtake: %s", self.num_overtake_collisions)
                        car_following_flag = True
                        # Hold position while waiting to overtake a
                        # STATIONARY subject: car-following against a
                        # stopped lead creeps to its standstill gap (<3 m)
                        # and forfeits the steer-out room the commit needs
                        # (measured: stop/lurch cycles walked the ego from
                        # a clean RSS stop onto the truck's bumper).
                        if obstacle_speed < 1.0:
                            return 0, None
                    elif self.overtake_wait_counter <= 0 and not self.do_overtake:
                        car_following_flag = self.overtake_management(obstacle_vehicle, set_destination=False)
                        if os.environ.get('BEHAVIOR_DEBUG'):
                            print(f"[COMMIT ATTEMPT] pre={car_following_flag} "
                                  f"num={self.num_overtake_collisions}")
                        if self.num_overtake_collisions > 1 or car_following_flag:
                            # we saw too many potential collisions, wait a little bit
                            logger.debug("Saw too many collisions, restarting overtake timer")
                            self.overtake_wait_counter = self.overtake_wait_time / 2
                            # Fresh count for the next wait window: the
                            # hold below returns before the shared reset
                            # at line "num_overtake_collisions = 0", which
                            # froze the counter at its first Leon-pass
                            # value and blocked every later commit
                            # (measured num 44-139 vs threshold 1 with the
                            # pre-check passing).
                            self.num_overtake_collisions = 0
                            # same stationary-subject hold as the wait
                            # branch: without it this tick car-follows the
                            # stopped lead at midrange gap (one chase tick
                            # per wait cycle = slow creep to the bumper)
                            if obstacle_speed < 1.0:
                                return 0, None
                        else:
                            # Overtaking sight-distance criterion: do not
                            # commit unless the oncoming lane is clear for the
                            # time the maneuver takes. need = t_man x closing
                            # speed (ego overtake speed + oncoming speed).
                            # This is the standard overtake-assist go/no-go
                            # the planner lacked; it is what a short-horizon
                            # path collision check misses on a far but closing
                            # oncoming vehicle (root cause of the head-ons).
                            # Maneuver time measured at 43 km/h on
                            # sensys_nov27_ov2: from the wait position behind
                            # the subject to the merge-back point (53 m) the
                            # oracle takes 6.5 s and the V2X arm 7.2 to 8.1 s
                            # (it slows for a roadside false detection), past
                            # the subject at 4.2 to 5.4 s, peak 11.8 m/s.
                            # The earlier 4 s / 7 m/s sized the need at 76 m,
                            # and a car first seen at 79 to 89 m, then
                            # untracked for one evaluation, met the ego
                            # beside the subject (ov2 contract 200 ms seed 1).
                            _t_man = 7.5      # s from the wait position to the merge-back point
                            _ov = 8.2         # m/s, mean ego speed over the maneuver (53 m / 6.5 s)
                            _clear, _onc = self._nearest_oncoming_ahead()
                            # Closing speed comes from the migrated/edge
                            # prediction, floored at the ego's own road speed:
                            # an oncoming vehicle is assumed to close at no
                            # less than that. The edge tracker's velocity on a
                            # track that has just (re)started is far below the
                            # true speed (3.8 against 12 m/s, blind overtake
                            # 2026-10-18), and a need sized from it let the
                            # ego commit into a car 49 m away. A full-latent
                            # migration recovers an accelerating speed above
                            # the floor and widens the need further.
                            _onc = max(_onc, self.max_speed / 3.6)
                            _need = _t_man * (_ov + _onc)
                            if os.environ.get('BEHAVIOR_DEBUG'):
                                print(f"[OT SIGHT] oncoming_ahead={_clear:.0f}m "
                                      f"onc_spd={_onc:.1f} need={_need:.0f}m -> "
                                      f"{'GO' if _clear >= _need else 'WAIT'} "
                                      f"dbg={getattr(self, '_nearest_onc_dbg', None)} "
                                      f"npreds={len(self.generated_predictions)}")
                                _ex, _ey = self._ego_pos.location.x, self._ego_pos.location.y
                                _ey_rad = math.radians(self._ego_pos.rotation.yaw)
                                _c, _s = math.cos(_ey_rad), math.sin(_ey_rad)
                                for _p in self.generated_predictions:
                                    _o = _p.obstacle_trajectory.obstacle
                                    _t = _p.predicted_trajectory
                                    if _t:
                                        _dx, _dy = _t[0].location.x - _ex, _t[0].location.y - _ey
                                        _ah = _dx * _c + _dy * _s
                                        _lat = -_dx * _s + _dy * _c
                                        _adv = ((_t[1].location.x - _t[0].location.x) * _c
                                                + (_t[1].location.y - _t[0].location.y) * _s) \
                                            if len(_t) >= 2 else 0.0
                                        print(f"[OT PREDS] cid="
                                              f"{getattr(_o, 'carla_id', '?')} "
                                              f"pos=({_t[0].location.x:.1f},"
                                              f"{_t[0].location.y:.1f}) "
                                              f"spd={getattr(_o, 'kf_speed_mps', 0.0):.1f} "
                                              f"ahead={_ah:.1f} lat={_lat:.1f} adv={_adv:.2f} "
                                              f"n={len(_t)} ego=({_ex:.1f},{_ey:.1f},"
                                              f"{self._ego_pos.rotation.yaw:.0f})")
                            if _clear >= _need:
                                # consecutive means within 1 s: the gate's
                                # evaluations can be seconds apart, and two
                                # clear readings 4.5 s apart each caught a
                                # lapse (dbg_ov_fix3 200 ms seed 1)
                                _last = getattr(self, '_ot_go_tick', -10**6)
                                self._ot_go_streak = (getattr(
                                    self, '_ot_go_streak', 0) + 1
                                    if self._step_count - _last <= 20 else 1)
                                self._ot_go_tick = self._step_count
                            else:
                                self._ot_go_streak = 0
                            if _clear < _need or self._ot_go_streak < 2:
                                # Two consecutive clear evaluations required:
                                # a single instantaneous "clear" can be a
                                # broadcast gap, and committing on it put the
                                # ego into the closing oncoming (measured).
                                self.overtake_wait_counter = \
                                    self.overtake_wait_time / 2 \
                                    if _clear < _need else 6
                                self.num_overtake_collisions = 0
                                if obstacle_speed < 1.0:
                                    return 0, None
                                car_following_flag = True
                            else:
                                self.do_overtake = True
                                _sl = obstacle_vehicle.get_location()
                                self._overtake_subject_loc = (_sl.x, _sl.y)
                                car_following_flag = self.overtake_management(obstacle_vehicle, set_destination=True)
                                logger.debug("vehicle state in overtake %s", car_following_flag)
                        self.num_overtake_collisions = 0

                    rx, ry, rk, ryaw = self._local_planner.generate_path()
                else:
                    car_following_flag = True
                end_time_9 = time.time()
        # return to other lane if overtaking
        elif self.overtake_counter <= 0 and self.overtake_other_direction and len(self.overtake_end_wpts) > 0 \
                and self._subject_passed():
            self.overtake_counter = 100 # perform another lane change

            # DEBUG: Breakpoint when returning from overtake
            import os
            if os.environ.get('BEHAVIOR_DEBUG'):
                print(f"[OVERTAKE DEBUG] Returning from overtake with {len(self.overtake_end_wpts)} waypoints")

            self._local_planner.set_global_plan(self.overtake_end_wpts)
            self.overtake_end_wpts.clear()
            rx, ry, rk, ryaw = self._local_planner.generate_path()
            car_following_flag, _, _ = self.collision_manager(
                    rx, ry, ryaw, self._map.get_waypoint(
                        self._ego_pos.location), True)
        elif self.overtake_counter <= 0 and self.overtake_other_direction and len(self.overtake_end_wpts) == 0:
            self.overtake_other_direction = False
        elif is_hazard and left_turn:
            if distance < max(self.break_distance, 3):
                logger.debug("Car Entering Intersection and break distance is closer than 3 meters")
                return 0, None
        
        if self.overtake_counter <= 0 and not self.overtake_other_direction and self.do_overtake:
            self.do_overtake = False
            self._overtake_subject_loc = None
            self.num_overtake_collisions = 0
            self.overtake_wait_counter = self.overtake_wait_time

        end_time = time.time()

        self.planning_metrics.update_agent_step_list(6, end_time-start_time)
        self.planning_metrics.update_agent_step_list(7, end_time_7-start_time)
        self.planning_metrics.update_agent_step_list(8, end_time_8-start_time)
        self.planning_metrics.update_agent_step_list(9, end_time_9-start_time)
        logger.debug("steps 6, 7, 8, 9 complete")

        # 10. Car following behavior
        start_time = time.time()
        if car_following_flag:
            #logger.debug("Distance: %s" %distance)
            if distance < max(self.break_distance, 3):
                logger.debug("Car Following/Hazard in front and break distance is closer than 3 meters, stopping")
                logger.debug("Current Speed: %s" %self._ego_speed)
                end_time = time.time()
                self.planning_metrics.update_agent_step_list(10, end_time-start_time)
                self.planning_metrics.update_agent_step_list(11, 0)
                return 0, None

            target_speed = self.car_following_manager(obstacle_vehicle, distance, target_speed)
            if self.hazard_response in ('speed_adapt', 'ttc_graded') and self._speed_adapt_hold:
                # speed adaptation / graded deceleration instead of a stop
                target_speed = self._graded_hazard_speed_kmh(
                    target_speed if target_speed else self.max_speed)
            _ts_in = target_speed
            target_speed, target_loc = self._local_planner.run_step(
                rx, ry, rk, target_speed=target_speed)
            import os as _osd
            if _osd.environ.get('BEHAVIOR_DEBUG'):
                print(f"[SPD-DBG] br=follow do_ov={self.do_overtake} "
                      f"ts_in={_ts_in} ts_out={target_speed:.1f}")
            end_time = time.time()
            self.planning_metrics.update_agent_step_list(10, end_time-start_time)
            logger.debug("step 10 complete - following and exiting")
            self.planning_metrics.update_agent_step_list(11, 0)
            return target_speed, target_loc
        end_time = time.time()
        #self.planning_metrics.update_agent_step_list(10, end_time-start_time)
        
        # 11. Normal behavior
        start_time = time.time()
        import os as _osd2
        if _osd2.environ.get('BEHAVIOR_DEBUG') and self.do_overtake:
            print(f"[SPD-DBG] br=normal do_ov=True entering planner")
        if self.hazard_response in ('speed_adapt', 'ttc_graded') and self._speed_adapt_hold:
            # speed adaptation / graded deceleration on a branch that would
            # otherwise resume full speed (e.g. the left-turn hazard branch
            # past its 3 m floor)
            target_speed = self._graded_hazard_speed_kmh()
        if self.follow_gap_s is not None and self._follow_lead is not None:
            # hold the time gap behind a moving lead: at the gap the cap is the lead's speed, closer it is lower
            _gap, _ls = self._follow_lead
            _want = 2.0 + self.follow_gap_s * self._ego_speed / 3.6
            if _gap < _want:
                _cap = max(0.0, (_ls + 0.5 * (_gap - _want)) * 3.6)
                target_speed = min(target_speed if target_speed else self.max_speed - self.speed_lim_dist, _cap)
                if target_speed <= 0.0:
                    target_speed = 0.01      # 0 would select the default speed below; the controller brakes to a crawl
        target_speed, target_loc = self._local_planner.run_step(
            rx, ry, rk, target_speed=self.max_speed - self.speed_lim_dist
            if not target_speed else target_speed)
        logger.debug("Target Speed: %s" %target_speed)
        logger.debug("Target Loc: %s" %target_loc)
        logger.debug("Current Speed: %s" %self._ego_speed)
        end_time = time.time()
        logger.debug("Local planner run step time: %s" %(end_time - start_time))
        self.planning_metrics.update_agent_step_list(11, end_time-start_time)
        logger.debug("step 11 complete")
        #if(self.overtake_counter == 100):
                #input("Check logs, check trajectory")


        return target_speed, target_loc


