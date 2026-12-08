# -*- coding: utf-8 -*-
# Author: Tyler Landle <tlandle3@gatech.edu>, Jordan Rapp <jrapp7@gatech.edu>
# Original: Runsheng Xu <rxx3386@ucla.edu>
# License: TDG-Attribution-NonCommercial-NoDistrib

"""
Connected Autonomous Vehicle (CAV) manager.
"""

import random
import uuid
import ecav.logging_ecloud
import logging
import time
import random
import weakref
import logging

import carla
import numpy as np
from omegaconf import OmegaConf
from omegaconf.listconfig import ListConfig

from ecav.core.common.cav_world import CavWorld
from ecav.core.actuation.control_manager \
    import ControlManager
from ecav.core.application.platooning.platoon_behavior_agent\
    import PlatooningBehaviorAgent
from ecav.core.common.v2x_manager \
    import V2XManager
from ecav.core.sensing.localization.localization_manager \
    import LocalizationManager
from ecav.core.sensing.perception.perception_manager \
    import PerceptionManager
from ecav.core.sensing.perception.bm2cp_perception_manager import \
     BM2CPPerceptionManager
from ecav.core.sensing.perception.worldfusion_perception_manager import \
     WorldFusionPerceptionManager
from ecav.core.sensing.tracking.tracking_manager \
    import TrackingManager
from ecav.core.safety.safety_manager import SafetyManager
from ecav.core.plan.behavior_agent \
    import BehaviorAgent
from ecav.core.prediction.obstacle_prediction \
    import ObstaclePrediction
from ecav.core.sensing.tracking.obstacle_trajectory \
    import ObstacleTrajectory
from ecav.core.tracking.ab3dmot_format import vehicles_to_ab3dmot_dets
from ecav.core.prediction.linear_predictor_manager import LinearPredictorManager
from ecav.core.map.map_manager import MapManager
from ecav.core.common.data_dumper import DataDumper
from ecav.core.common.misc import compute_distance
from ecav.scenario_testing.utils.yaml_utils import load_yaml
from ecav.scenario_testing.utils.route_parser import RouteParser
from ecav.client_metrics import ClientMetrics
from ecav.core.common.ecloud_config import eLocationType
from ecav.core.common.traffic_event import TrafficEvent, TrafficEventType

logger = logging.getLogger(__name__)

cloud_config = load_yaml("cloud_config.yaml")
CARLA_IP = cloud_config["carla_server_public_ip"]
MIN_DESTINATION_DISTANCE_M = 500 # TODO: config?
COLLISION_ERROR = "Spawn failed because of collision at spawn position"
MAX_SPAWN_RETRIES = 5

if cloud_config["log_level"] == "error":
    logger.setLevel(logging.ERROR)
elif cloud_config["log_level"] == "warning":
    logger.setLevel(logging.WARNING)
elif cloud_config["log_level"] == "info":
    logger.setLevel(logging.INFO)


_VEHICLE_DET_GUID = 0


def _next_vehicle_guid() -> int:
    global _VEHICLE_DET_GUID
    _VEHICLE_DET_GUID += 1
    return _VEHICLE_DET_GUID


class VehicleManager(object):
    """
    A class manager to embed different modules with vehicle together.

    Parameters
    ----------
    vehicle : carla.Vehicle
        The carla.Vehicle. We need this class to spawn our gnss and imu sensor.

    config_yaml : dict
        The configuration dictionary of this CAV.

    application : list
        The application category, currently support:['single','platoon'].

    carla_map : carla.Map
        The CARLA simulation map.

    cav_world : ecav object
        CAV World. This is used for V2X communication simulation.

    current_time : str
        Timestamp of the simulation beginning, used for data dumping.

    data_dumping : bool
        Indicates whether to dump sensor data during simulation.

    Attributes
    ----------
    v2x_manager : ecav object
        The current V2X manager.

    localizer : ecav object
        The current localization manager.

    perception_manager : ecav object
        The current V2X perception manager.

    agent : ecav object
        The current carla agent that handles the basic behavior
         planning of ego vehicle.

    controller : ecav object
        The current control manager.

    data_dumper : ecav object
        Used for dumping sensor data.
    """

    def __init__(
            self,
            vehicle=None,
            config_yaml=None,
            vehicle_index=None,
            application=['single'],
            carla_world=None,
            carla_map=None,
            cav_world=None,
            carla_version='0.9.15',
            current_time='',
            data_dumping=False,
            location_type=eLocationType.EXPLICIT,
            run_distributed=False,
            map_helper=None,
            is_edge=False,
            perception_active=False,
            is_proxy=False):

        # an unique uuid for this vehicle
        self.vid = str(uuid.uuid1())

        self.vehicle = vehicle
        self.vehicle_index = vehicle_index
        self.location_type = location_type
        self.run_distributed = run_distributed
        self.is_proxy = is_proxy
        self.scenario_params = config_yaml
        self.carla_version = carla_version
        self.perception_active = perception_active
        self.rsu_manager = None

        self.edge_objects = {}
        self.vehicles_detected = {}
        self.tracked_trajectories = {}
        # set random seed if stated
        seed = time.time()
        logger.debug(config_yaml)
        if 'seed' in config_yaml['world']:
            seed = config_yaml['world']['seed']

        if self.location_type == eLocationType.RANDOM:
            assert( 'seed' in config_yaml['world'] )
            seed = seed + self.vehicle_index # speeds up finding a start because we don't get a guaranteed collision with the same seed so every vehicle will at least try a different spawn point to start

        np.random.seed(seed)
        random.seed(seed)

        edge_sets_destination = False
        logger.debug(vehicle_index)
        if not is_edge:
            cav_config = self.scenario_params['scenario']['single_cav_list'][vehicle_index] if location_type == eLocationType.EXPLICIT \
                        else self.scenario_params['scenario']['single_cav_list'][0] 
            cav_config = OmegaConf.merge(self.scenario_params['vehicle_base'],
                                         cav_config)
        #print(cav_config)

        self.linear_predictor_manager = LinearPredictorManager(num_future_steps=25)

        # ORIGINAL FLOW

        

        if run_distributed == False or is_proxy:
            assert( carla_world is not None )
            self.world = carla_world
            self.carla_map = self.world.get_map()

            if is_edge:
                assert('edge_list' in self.scenario_params['scenario'])
                # TODO: support multiple edges...
                cav_config = self.scenario_params['scenario']['edge_list'][0]['vehicles'][vehicle_index]
                logger.debug(cav_config)
                edge_sets_destination = self.scenario_params['scenario']['edge_list'][0]['edge_sets_destination'] \
                    if 'edge_sets_destination' in self.scenario_params['scenario']['edge_list'][0] else False

            else:
                assert False, "no known vehicle indexing format found"


        # eCLOUD BEGIN

        else: # run_distributed == True

            if carla_world is not None:
                # The orchestrator builds one of these per vehicle and passes its own
                # world. A CARLA client per vehicle in one process ran out of file
                # descriptors at the 98th vehicle (epoll: Too many open files).
                self.world = carla_world
                self.carla_map = carla_map if carla_map is not None else carla_world.get_map()
            else:
                self.initialize_process() # get world & map info
            self.carla_version = carla_version

            # if the spawn position is a single scalar, we need to use map
            # helper to transfer to spawn transform
            if is_edge:
                assert('edge_list' in self.scenario_params['scenario'])
                # TODO: support multiple edges...
                cav_config = self.scenario_params['scenario']['edge_list'][0]['vehicles'][vehicle_index]
                logger.debug(cav_config)
                edge_sets_destination = self.scenario_params['scenario']['edge_list'][0]['edge_sets_destination'] \
                    if 'edge_sets_destination' in self.scenario_params['scenario']['edge_list'][0] else False

            else:
                assert False, "no known vehicle indexing format found"

        spawned = False
        while not spawned:
            try:
                if 'spawn_special' in cav_config:
                    self.spawn_transform = map_helper(self.carla_version,
                                             *cav_config['spawn_special'])
                elif location_type == eLocationType.EXPLICIT:
                    if 'spawn_position' in cav_config:
                        self.spawn_transform = carla.Transform(
                        carla.Location(
                            x=cav_config['spawn_position'][0],
                            y=cav_config['spawn_position'][1],
                            z=cav_config['spawn_position'][2]),
                        carla.Rotation(
                            pitch=cav_config['spawn_position'][5],
                            yaw=cav_config['spawn_position'][4],
                            roll=cav_config['spawn_position'][3]))
                    else:
                        break

                    self.destination = {}
                    self.route = None  # Multi-waypoint route if available

                    if edge_sets_destination:
                        self.destination['x'] = self.scenario_params['scenario']['edge_list'][0]['destination'][0]
                        self.destination['y'] = self.scenario_params['scenario']['edge_list'][0]['destination'][1]
                        self.destination['z'] = self.scenario_params['scenario']['edge_list'][0]['destination'][2]
                    elif 'route_file' in cav_config:
                        # Load route from XML file
                        import os
                        config_dir = self.scenario_params.get('_config_dir', '')
                        if not config_dir:
                            config_dir = os.path.join(os.path.dirname(__file__),
                                                      '../../scenario_testing/config_yaml')
                        self.route = RouteParser.get_route_from_config(cav_config, base_path=config_dir)
                        if self.route and self.route.destination:
                            dest_wp = self.route.destination
                            self.destination['x'] = dest_wp.x
                            self.destination['y'] = dest_wp.y
                            self.destination['z'] = dest_wp.z
                            logger.info("[VehicleManager] Loaded route '%s' with %d waypoints from %s",
                                       self.route.id, len(self.route.waypoints), cav_config['route_file'])
                        else:
                            raise ValueError(f"Failed to load route from {cav_config['route_file']}")
                    elif 'destination' in cav_config:
                        self.destination['x'] = cav_config['destination'][0]
                        self.destination['y'] = cav_config['destination'][1]
                        self.destination['z'] = cav_config['destination'][2]
                    else:
                        raise ValueError("Vehicle config must have 'destination', 'route_file', or edge_sets_destination")

                    self.destination_location = carla.Location(
                            x=self.destination['x'],
                            y=self.destination['y'],
                            z=self.destination['z'])

                elif location_type == eLocationType.RANDOM:
                    spawn_points = self.world.get_map().get_spawn_points()
                    self.spawn_transform = spawn_points[random.randint(0, len(spawn_points) - 1)]
                    self.spawn_location = carla.Location(
                            x=self.spawn_transform.location.x,
                            y=self.spawn_transform.location.y,
                            z=self.spawn_transform.location.z)

                else:
                    logger.debug("No spawn location specified")
                    break

                # If vehicle was already provided (e.g., from ScenarioRunner), use it
                if self.vehicle is not None:
                    logger.debug("Using existing vehicle %s", self.vehicle.id)
                    self.spawn_transform = self.vehicle.get_transform()
                    spawned = True
                    continue

                # By default, we use lincoln as our cav model.
                default_model = 'vehicle.lincoln.mkz2017' \
                    if self.carla_version == '0.9.11' else 'vehicle.lincoln.mkz_2017'

                cav_vehicle_bp = self.world.get_blueprint_library().find(default_model)
                cav_vehicle_bp.set_attribute('color', '0, 0, 255')
                print(f"[VM __init__] spawn_actor at ({self.spawn_transform.location.x:.1f},"
                      f"{self.spawn_transform.location.y:.1f},"
                      f"{self.spawn_transform.location.z:.1f})...", flush=True)
                self.vehicle = self.world.spawn_actor(cav_vehicle_bp, self.spawn_transform)
                print(f"[VM __init__] spawn_actor done, id={self.vehicle.id}", flush=True)

                logger.debug("spawned @ %s", self.spawn_transform)

                if location_type == eLocationType.RANDOM:
                    dist = 0
                    min_dist = MIN_DESTINATION_DISTANCE_M
                    count = 0
                    while dist < min_dist:
                        destination_transform = spawn_points[random.randint(0, len(spawn_points) - 1)]
                        destination_location = carla.Location(
                            x=destination_transform.location.x,
                            y=destination_transform.location.y,
                            z=destination_transform.location.z)
                        dist = compute_distance(destination_location, self.spawn_location)
                        count += 1
                        if count % 10 == 0:
                            min_dist = min_dist / 2

                    logger.debug("it took %s tries to find a destination that's %sm away", count, int(dist))
                    self.destination_location = destination_location
                    self.destination = {}
                    self.destination['x'] = destination_location.x
                    self.destination['y'] = destination_location.y
                    self.destination['z'] = destination_location.z

                logger.debug("set destination to %s", self.destination)

                spawned = True

            except Exception as e:
                if COLLISION_ERROR not in f'{e}':
                    raise

                spawn_retries = getattr(self, '_spawn_retries', 0) + 1
                self._spawn_retries = spawn_retries
                if spawn_retries <= 3 or spawn_retries % 10 == 0:
                    print(f"[VM __init__] spawn collision retry #{spawn_retries} "
                          f"at ({self.spawn_transform.location.x:.1f},"
                          f"{self.spawn_transform.location.y:.1f},"
                          f"{self.spawn_transform.location.z:.1f})", flush=True)
                if spawn_retries >= MAX_SPAWN_RETRIES:
                    raise RuntimeError(
                        f"Failed to spawn vehicle after {MAX_SPAWN_RETRIES} retries "
                        f"at ({self.spawn_transform.location.x:.1f},"
                        f"{self.spawn_transform.location.y:.1f},"
                        f"{self.spawn_transform.location.z:.1f}). "
                        f"Check for overlapping spawn positions in scenario YAML."
                    ) from e
                # Nudge z upward on retries to clear minor ground collisions
                if spawn_retries >= 3:
                    self.spawn_transform.location.z += 0.2
                continue

        # teleport vehicle to desired spawn point
        # self.vehicle.set_transform(spawn_transform)
        # self.world.tick()

        # Handle destination for vehicles spawned externally (e.g., by ScenarioRunner)
        # This runs when spawn_position is not in config but route_file or destination is
        if not hasattr(self, 'destination_location') or self.destination_location is None:
            import os
            self.destination = {}
            self.route = None

            if 'route_file' in cav_config:
                config_dir = self.scenario_params.get('_config_dir', '')
                if not config_dir:
                    config_dir = os.path.join(os.path.dirname(__file__),
                                              '../../scenario_testing/config_yaml')
                self.route = RouteParser.get_route_from_config(cav_config, base_path=config_dir)
                if self.route and self.route.destination:
                    dest_wp = self.route.destination
                    self.destination['x'] = dest_wp.x
                    self.destination['y'] = dest_wp.y
                    self.destination['z'] = dest_wp.z
                    logger.info("[VehicleManager] Loaded route '%s' with %d waypoints from %s",
                               self.route.id, len(self.route.waypoints), cav_config['route_file'])
            elif 'destination' in cav_config:
                self.destination['x'] = cav_config['destination'][0]
                self.destination['y'] = cav_config['destination'][1]
                self.destination['z'] = cav_config['destination'][2]

            if self.destination:
                self.destination_location = carla.Location(
                    x=self.destination['x'],
                    y=self.destination['y'],
                    z=self.destination['z'])

        # eCLOUD END

        self.client_metrics = ClientMetrics(0)
        # retrieve the configure for different modules
        sensing_config = cav_config['sensing']
        map_config = cav_config['map_manager']
        behavior_config = cav_config['behavior']
        control_config = cav_config['controller']
        v2x_config = cav_config['v2x']

        # v2x module
        self.v2x_manager = V2XManager(cav_world, v2x_config, self.vid)
        logger.debug("V2XManager created")
        
        # localization module
        # Distributed proxy VMs get position via vehicle.get_transform() directly;
        # sensor attachment would fail because the ego actor lives in another process.
        if carla_world is not None and run_distributed:
            sensing_config['localization']['activate'] = False
        print(f"[VM __init__] creating LocalizationManager...", flush=True)
        self.localizer = LocalizationManager(
            self.vehicle, sensing_config['localization'], self.carla_map)
        logger.debug("LocalizationManager created")
        
        # perception module
        print(f"[VM __init__] creating PerceptionManager...", flush=True)
        # When perception_active=False (distributed scenario server),
        # override config so PerceptionManager runs in deactivate_mode.
        # detect() returns server-side objects instead of running ML.
        # Actual ML perception runs on the vehicle clients.
        if not self.perception_active:
            sensing_config['perception']['activate'] = False
            # Must use nested keys — PerceptionManager reads config_yaml['camera']['visualize'],
            # not the flat 'camera_visualize' key.  The flat keys were silently ignored,
            # leaving camera.visualize=4 in effect and causing 4 CARLA camera actors to be
            # spawned per proxy VM even though they are never read.
            sensing_config['perception']['camera']['visualize'] = 0
            sensing_config['perception']['lidar']['visualize'] = False

        self.tracking_manager = TrackingManager(self.vehicle, cav_world, data_dumping, tracker_type = "SORT")
        percep_cfg = sensing_config['perception']
        percep_type = percep_cfg.get('type', percep_cfg.get('backend', 'default'))
        percep_type = str(percep_type).lower()

        # In distributed mode, server-side proxies receive features via gRPC
        # and don't need GPU models. Server passes carla_world explicitly;
        # clients leave it None and get it later via initialize_process().
        use_base_pm = (carla_world is not None
                       and run_distributed)

        if use_base_pm:
            self.perception_manager = PerceptionManager(
                self.vehicle, percep_cfg, cav_world,
                data_dumping, tracking_manager=self.tracking_manager,
                debug_helper=self.client_metrics)
            print(f"[VehicleManager] Distributed proxy — using base PerceptionManager (type={percep_type})")
        elif percep_type in ('bm2cp', 'fusion'):
            self.perception_manager = BM2CPPerceptionManager(
                self.vehicle, percep_cfg, cav_world,
                data_dumping, tracking_manager=self.tracking_manager,
                debug_helper=self.client_metrics)
        elif percep_type == 'worldfusion':
            self.perception_manager = WorldFusionPerceptionManager(
                self.vehicle, percep_cfg, cav_world,
                data_dumping, tracking_manager=self.tracking_manager,
                debug_helper=self.client_metrics)
        else:
            self.perception_manager = PerceptionManager(
                self.vehicle, percep_cfg, cav_world,
                data_dumping, tracking_manager=self.tracking_manager,
                debug_helper=self.client_metrics)
        logger.debug("PerceptionManager created")

        # Local computation timing (sensing.perception.local_compute, ecav/core/common/local_compute.py).
        # Unset: perception completes within its tick, as before.
        self._local_compute = None
        self._lc_predictions = []
        _lc_cfg = percep_cfg.get('local_compute', None) if hasattr(percep_cfg, 'get') else None
        if _lc_cfg:
            from ecav.core.common.local_compute import LocalCompute
            self._local_compute = LocalCompute(_lc_cfg, dt_ms=float(_lc_cfg.get('dt_ms', 50.0)))
            if self._local_compute.gate.enabled:
                # the vehicle-side tracker and predictor take one detection set per tick; with occupancy the
                # sets come at irregular strides, which they do not handle yet
                raise NotImplementedError("local_compute.occupancy is not supported by the vehicle-side tracker; set occupancy: false")
            logger.info("[LOCAL COMPUTE] vehicle %s: delay %s, fixed_ms %.1f", self.vid, self._local_compute.mode,
                        self._local_compute.fixed_ms)

        # map manager
        self.map_manager = MapManager(self.vehicle,
                                      self.carla_map,
                                      map_config)
        # safety manager
        self.safety_manager = SafetyManager(vehicle=self.vehicle,
                                            params=cav_config['safety_manager'],
                                            logger=logger)
        # behavior agent
        self.agent = None
        if 'platooning' in application:
            platoon_config = cav_config['platoon']
            self.agent = PlatooningBehaviorAgent(
                self.vehicle,
                self,
                self.v2x_manager,
                behavior_config,
                platoon_config,
                self.carla_map)
        else:
            self.agent = BehaviorAgent(self.vehicle, self.carla_map, behavior_config, is_dist=self.run_distributed)
            logger.debug("BehaviorAgent created")

        # Vehicle-side tracker + predictor. Always on: every real AV has
        # local detect -> track -> predict as the fallback regardless of
        # cooperative input. Cooperative input is an overlay that takes
        # priority when present; if edge predictions are absent or stale,
        # the planner falls back to local predictions produced here.
        from ecav.core.sensing.tracking.vehicle_side_tracker import (
            VehicleSideTracker,
        )
        self.local_tracker = VehicleSideTracker(
            cav_config.get('local_tracker', {}) or {})

        # Control module
        self.controller = ControlManager(control_config)
        logger.debug("ControlManager created")

        # Stats Gathering — skipped for proxy VMs; sensors belong to the actor process
        self._collision_sensor = None
        self._lane_sensor = None
        if not is_proxy:
            blueprint = self.world.get_blueprint_library().find('sensor.other.collision')
            self._collision_sensor = self.world.spawn_actor(blueprint, carla.Transform(), attach_to=self.vehicle)
            self._collision_sensor.listen(lambda event: self._count_collisions(weakref.ref(self), event))

            blueprint = self.world.get_blueprint_library().find('sensor.other.lane_invasion')
            self._lane_sensor = self.world.spawn_actor(blueprint, carla.Transform(), attach_to=self.vehicle)
            self._lane_sensor.listen(lambda event: self._count_lane_invasion(weakref.ref(self), event))

        if data_dumping:
            self.data_dumper = DataDumper(self.perception_manager,
                                          self.vehicle.id,
                                          save_time=current_time)
        else:
            self.data_dumper = None

        cav_world.update_vehicle_manager(self)
        logger.debug("VehicleManager __init__ complete")

    def set_rsu_manager(self, rsu_manager):
      self.rsu_manager = rsu_manager
      #print(self.rsu_manager)

    
    @staticmethod
    def _count_lane_invasion(weak_self, event):
        """
        Callback to update lane invasion count
        """
        logger.warning("Lane Invasion") 

        self = weak_self()
        if not self:
            logger.error("Lane Invasion - no weak self ref")
            return

        actor_location = self.vehicle.get_location()
        lane_invasion_event = TrafficEvent(event_type=TrafficEventType.LANE_INVASION)
        lane_invasion_event.set_dict({
            'x': actor_location.x,
            'y': actor_location.y,
            'z': actor_location.z})

        self.client_metrics.update_lane_invasions(lane_invasion_event)

    @staticmethod
    def _count_collisions(weak_self, event):
        """
        Callback to update collision count
        """

        logger.warning("Collision\n")

        self = weak_self()
        if not self:
            logger.error("Collision - no weak self ref")
            return

        
        actor_location = self.vehicle.get_location()

        if ('static' in event.other_actor.type_id or 'traffic' in event.other_actor.type_id) \
                and 'sidewalk' not in event.other_actor.type_id:
            actor_type = TrafficEventType.COLLISION_STATIC
        elif 'vehicle' in event.other_actor.type_id:
            actor_type = TrafficEventType.COLLISION_VEHICLE
        elif 'walker' in event.other_actor.type_id:
            actor_type = TrafficEventType.COLLISION_PEDESTRIAN
        else:
            return

        impulse = event.normal_impulse
        intensity = np.linalg.norm([impulse.x, impulse.y, impulse.z])
        if intensity < 1:
            return

        collision_event = TrafficEvent(event_type=actor_type)
        collision_event.set_dict({
            'type': event.other_actor.type_id,
            'id': event.other_actor.id,
            'x': actor_location.x,
            'y': actor_location.y,
            'z': actor_location.z,
            'tick': getattr(self, 'step_id', None)})
        collision_event.set_message(
            "Agent collided against object with type={} and id={} at (x={}, y={}, z={})".format(
                event.other_actor.type_id,
                event.other_actor.id,
                round(actor_location.x, 3),
                round(actor_location.y, 3),
                round(actor_location.z, 3)))

        logger.debug(
            "Agent collided against object with type={} and id={} at (x={}, y={}, z={})".format(
                event.other_actor.type_id,
                event.other_actor.id,
                round(actor_location.x, 3),
                round(actor_location.y, 3),
                round(actor_location.z, 3)))

        #for obj in self.agent.objects['vehicles']:
            #print("Identified Vehicle at (%s, %s, %s)" %(obj.get_location().x, obj.get_location().y, obj.get_location().z))

        #for obj in self.agent.objects['static']:
            #print("Identified Static Object at (%s, %s, %s)" %(obj.get_location().x, obj.get_location().y, obj.get_location().z))

        #input()
        #print(self.agent.objects)

        self.client_metrics.update_collision(collision_event)

        # Number 0: static objects -> ignore it
        if event.other_actor.id != 0:
            self.last_id = event.other_actor.id

    def is_close_to_scenario_destination(self):
        """
        Check if the current ego vehicle's position is close to destination

        Returns
        -------
        flag : boolean
            It is True if the current ego vehicle's position is close to destination

        """
        ego_pos = self.vehicle.get_location()
        flag = abs(ego_pos.x - self.destination['x']) <= 10 and \
            abs(ego_pos.y - self.destination['y']) <= 10
        return flag

    def initialize_process(self):
        simulation_config = self.scenario_params['world']

        self.client = \
            carla.Client(CARLA_IP, simulation_config['client_port'])
        self.client.set_timeout(10.0)
        self.world = self.client.get_world()
        self.carla_map = self.world.get_map()


    def _update_local_trajectories(self, objects_dict, sim_time):
        """
        objects_dict : output of o3d_camera_lidar_fusion_from_tracker
                       { "vehicles": [ObstacleVehicle, …] }
        sim_time     : world timestamp (s)
        """
        vehicles = objects_dict.get("vehicles", [])
        for veh in vehicles:
            if veh.track_id is None:
                continue
            tf = veh.get_transform() or veh.transform       # carla.Transform
            self._local_trajs[veh.track_id].append(tf)

        # purge trajectories that have not been seen for 2 seconds
        stale_ids = [tid for tid, traj in self._local_trajs.items()
                     if (sim_time - traj[-1].timestamp) > 2.0]
        for tid in stale_ids:
            del self._local_trajs[tid]

    def set_destination(
            self,
            start_location,
            end_location,
            clean=False,
            end_reset=True):
        """
        Set global route.

        Parameters
        ----------
        start_location : carla.location
            The CAV start location.

        end_location : carla.location
            The CAV destination.

        clean : bool
             Indicator of whether clean waypoint queue.

        end_reset : bool
            Indicator of whether reset the end location.

        Returns
        -------
        """

        self.agent.set_destination(
            start_location, end_location, clean, end_reset)

        #self.world.debug.draw_point(start_location, size=.1, life_time=1000)
        #self.world.debug.draw_point(end_location, size=.1, life_time=1000)

    def update_info(self, step_id=None):
        """
        Call perception and localization module to
        retrieve surrounding info an ego position.
        """
        # localization
        start_time = time.time()
        self.localizer.localize()
        self.step_id = step_id

        ego_pos = self.localizer.get_ego_pos()
        ego_spd = self.localizer.get_ego_spd()
        end_time = time.time()
        t_localize_ms = (end_time - start_time) * 1000
        logger.debug("Localizer time: %s" %(end_time - start_time))
        self.client_metrics.update_localization_time(t_localize_ms)

        # object detection
        start_time = time.time()
        lc = self._local_compute
        lc_new, lc_src = True, int(self.step_id or 0)
        if lc is None:
            objects = self.perception_manager.detect(ego_pos)
            t_detect_ms = (time.time() - start_time) * 1000
        else:
            # Local computation timing: the detections of the frames of this tick become visible to the tracker
            # and the planner at the first tick at or after the end of their processing. Until then the vehicle
            # keeps the newest result it has (local_compute.py).
            _tick = int(self.step_id or 0)
            t_detect_ms = 0.0
            _due = None
            if lc.admit(_tick):
                _objs = self.perception_manager.detect(ego_pos)
                t_detect_ms = (time.time() - start_time) * 1000
                _wait = float(getattr(self.perception_manager, 'sync_wait_ms', 0.0) or 0.0)
                _due = lc.submit(_tick, _objs, t_detect_ms - _wait)
            else:
                self.perception_manager.ego_pos = ego_pos
            _vis, lc_src, lc_new = lc.visible(_tick)
            objects = ({k: list(v) for k, v in _vis.items()} if _vis is not None
                       else {'vehicles': [], 'traffic_lights': []})
            print("[LOCAL COMPUTE] v=%s tick=%d compute_ms=%.1f due=%s visible_source=%s new=%d age_ticks=%s vehicles=%d"
                  % (self.vid, _tick, lc.invocations[-1][1] if (_due is not None) else -1.0, _due, lc_src, int(lc_new),
                     (_tick - lc_src) if lc_src is not None else None, len(objects.get('vehicles', []))), flush=True)
        print(f"[VehicleManager update_info] localize={t_localize_ms:.0f}ms | "
              f"detect={t_detect_ms:.0f}ms | "
              f"total={t_localize_ms + t_detect_ms:.0f}ms", flush=True)
        #logger.debug(f"Objects", {objects})

        #self.tracked_local_trajectories = self.update_local_trajectories(objects, self.localizer.get_sim_time())


        #objects = {**objects ,  **self.edge_objects}
        if 'vehicles' in self.edge_objects:
            self.edge_objects['vehicles'] = [v for v in self.edge_objects['vehicles'] if self.perception_manager.dist(v) > 2]
            if 'vehicles' in objects:
                objects['vehicles'].extend(self.edge_objects['vehicles'])
            else:
                objects['vehicles'] = self.edge_objects['vehicles']

        if 'traffic_lights' in self.edge_objects:
            if 'traffic_lights' in objects:
                objects['traffic_lights'].extend(self.edge_objects['traffic_lights'])
            else:
                objects['traffic_lights'] = self.edge_objects['traffic_lights']

        if 'static' in self.edge_objects:
            if 'static' in objects:
                objects['static'].extend(self.edge_objects['static'])
            else:
                objects['static'] = self.edge_objects['static']

        #logger.debug("Edge Objects", self.edge_objects)

        # generate predicted trajectories

        #local_predictions = self.linear_predictor_manager.generate_predicted_trajectories(self.tracked_local_trajectories)

        #if edge_predictions is None:
        #    edge_predictions = self.linear_predictor_manager.generate_predicted_trajectories(self.edge_tracked_trajectories)

        
        # if self.rsu_manager:
          #objects = {**objects ,  **self.rsu_manager.perception_manager.detect(ego_pos, self.vehicle.id)}
        logger.debug(f"Combined Objects: {objects}")
        end_time = time.time()
        logger.debug("Perception time: %s" %(end_time - start_time))
        self.client_metrics.update_perception_time((end_time-start_time)*1000)

        # ── Vehicle-side tracker + predictor ──
        # Always-on fallback. Feed it the combined detection set
        # (local perception merged with any edge-shipped detections in
        # self.edge_objects). Its output is the local-prediction list the
        # planner uses when edge_predictions is empty or stale.
        try:
            if lc is None:
                ab3d_dets = vehicles_to_ab3dmot_dets(
                    objects.get('vehicles', []),
                    frame_idx=self.step_id or 0,
                    guid_provider=_next_vehicle_guid,
                )
                self.agent.local_predictions = self.local_tracker.process_detections(
                    ab3d_dets, tick=self.step_id or 0,
                )
            else:
                # the tracker takes a result once, at the tick it becomes visible, with the tick of its frames.
                # The forecasts are then re-indexed by their age, as edge forecasts are (forecast_age.py).
                if lc_new and lc_src is not None:
                    ab3d_dets = vehicles_to_ab3dmot_dets(
                        objects.get('vehicles', []),
                        frame_idx=lc_src,
                        guid_provider=_next_vehicle_guid,
                    )
                    self._lc_predictions = self.local_tracker.process_detections(ab3d_dets, tick=lc_src)
                from ecav.core.plan.forecast_age import reindex_forecast_by_age
                self.agent.local_predictions = [reindex_forecast_by_age(p, int(self.step_id or 0))
                                                for p in (self._lc_predictions or [])]
        except Exception:
            logger.exception("Vehicle-side tracker step failed; "
                             "planner will see empty local predictions")
            self.agent.local_predictions = []

        #assignments = self.tracking_manager.deactivate_mode(objects, ego_pos)
        
        #for vid in assignments:
            #if vid not in self.vehicles_detected:
                #self.vehicles_detected[vid] = self.step_id

        # update the ego pose for map manager
        self.map_manager.update_information(ego_pos)

        # this is required by safety manager
        safety_input = {'ego_pos': ego_pos,
                        'ego_speed': ego_spd,
                        'objects': objects,
                        'carla_map': self.carla_map,
                        'world': self.vehicle.get_world(),
                        'static_bev': self.map_manager.static_bev}
        self.safety_manager.update_info(safety_input)

        # update ego position and speed to v2x manager,
        # and then v2x manager will search the nearby cavs
        start_time = time.time()
        self.v2x_manager.update_info(ego_pos, ego_spd)
        end_time = time.time()
        logger.debug("v2x manager update info time: %s" %(end_time - start_time))

        start_time = time.time()
        self.agent.update_information(ego_pos, ego_spd, objects)
        end_time = time.time()
        logger.debug("Agent Update info time: %s" %(end_time - start_time))
        self.client_metrics.update_agent_update_info_time((end_time-start_time)*1000)

        # pass position and speed info to controller
        start_time = time.time()
        self.controller.update_info(ego_pos, ego_spd)
        end_time = time.time()
        logger.debug("Controller update time: %s" %(end_time - start_time))
        self.client_metrics.update_controller_update_info_time((end_time-start_time)*1000)

    def run_step(self, target_speed=None):
        """
        Execute one step of navigation.
        """

        # eCLOUD - must check FIRST to ensure sim doesn't try to progress a DONE vehicle
        if target_speed == -1 and self.run_distributed:
            logger.info("run_step: simulation is over")
            return None # -1 indicates the simulation is over. TODO Need a const here.

        pre_vehicle_step_time = time.time()
        try:
            # Hand the agent the global sim tick so brake-event AoI-at-use is
            # measured on the edge clock (publish/source ticks), not the
            # agent's private _step_count which starts at 0 on agent creation.
            self.agent._current_global_tick = self.step_id
            target_speed, target_pos = self.agent.run_step(target_speed)
            # visualize the bev map if needed
            self.map_manager.run_step()

        except Exception as e:
            logger.warning("can't successfully complete agent.run_step; setting to done. Error: %s" %(e), exc_info=True)
            target_speed = 0
            ego_pos = self.localizer.get_ego_pos()
            target_pos = ego_pos.location
        end_time = time.time()
        logger.debug("Agent step time: %s" %(end_time - pre_vehicle_step_time))

        control = self.controller.run_step(target_speed, target_pos)
        post_vehicle_step_time = time.time()
        logger.debug("Controller step time: %s" %(post_vehicle_step_time - end_time))
        logger.debug("Vehicle step time: %s" %(post_vehicle_step_time - pre_vehicle_step_time))
        self.client_metrics.update_controller_step_time((post_vehicle_step_time - end_time)*1000)
        self.client_metrics.update_vehicle_step_time((post_vehicle_step_time - pre_vehicle_step_time)*1000)
        self.client_metrics.update_agent_step_time((end_time - pre_vehicle_step_time)*1000)

        # dump data
        if self.data_dumper:
            self.data_dumper.run_step(self.perception_manager,
                                      self.localizer,
                                      self.agent)

        return control

    def apply_control(self, control):
        """
        Apply the controls to the vehicle
        """
        start_time = time.time()
        self.vehicle.apply_control(control)
        end_time = time.time()
        self.client_metrics.update_control_time((end_time - start_time)*1000)

    def destroy(self):
        """
        Destroy the actor vehicle
        """
        self.perception_manager.destroy()
        self.localizer.destroy()
        self.vehicle.destroy()
        self.map_manager.destroy()
