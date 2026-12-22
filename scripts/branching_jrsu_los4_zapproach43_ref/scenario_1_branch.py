#!/usr/bin/env python
# Branching-junction scenario (NSDI experiment 1). One road user (the NPC,
# other_actors[0]) approaches a k-way junction and takes the branch named by
# BRANCH_TAKEN (a locale id from branching_sites.json), routed with the CARLA
# GlobalRoutePlanner so the turn is committed late and is not inferable from
# the approach geometry. Each branch holds a recipient CAV (ego_vehicles[i],
# XML order == branch order) behind a stopped blocker (other_actors[1+i]); the
# CAV must overtake the blocker into the NPC's lane at the branch's conflict
# point, so the NPC is the oncoming for whichever branch it takes and the
# overtake gate / first-use / collision machinery of the flow scenario is
# reused unchanged. Blockers are static from spawn; only the NPC is hidden
# (z-500 in the XML) and released by a trigger on the taken branch's CAV.
import json
import logging
import math
import os
import random

import carla
import py_trees

from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import (
    ActorTransformSetter, Idle, WaypointFollower)
from srunner.scenariomanager.scenarioatomics.atomic_criteria import CollisionTest
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (
    DriveDistance, InTriggerDistanceToLocation)
from srunner.scenarios.basic_scenario import BasicScenario

logger = logging.getLogger(__name__)

SITES_JSON = os.environ.get(
    'BRANCH_SITES_JSON', 'ecav/scenario_testing/scenarios/branching_sites.json')


class Scenario_1(BasicScenario):

    def __init__(self, world, ego_vehicles, config, randomize=False,
                 debug_mode=False, criteria_enable=True, timeout=180,
                 vehicle_index=-1, scenario_params=None, distributed=False):
        self._map = CarlaDataProvider.get_map()
        self.timeout = timeout
        self.site_key = os.environ['BRANCH_SITE']            # k2 | k3 | k4
        self.site = json.load(open(SITES_JSON))[self.site_key]
        self.branches = [l for l in self.site['locales']
                         if l['id'].startswith('locale_branch_')]
        self.taken = os.environ['BRANCH_TAKEN']              # locale id
        self.taken_idx = [b['id'] for b in self.branches].index(self.taken)
        self.npc_speed = float(os.environ.get('ONCOMING_SPEED', '12') or 12.0)
        self._trigger_distance = float(os.environ.get('TRIGGER_DIST', '300') or 300.0)
        self.agents = []
        self.npc_plan = None
        super(Scenario_1, self).__init__("Scenario_1", ego_vehicles, config,
                                         world, debug_mode,
                                         criteria_enable=criteria_enable)

    def _initialize_actors(self, config):
        for actor_config in config.other_actors:
            actor = CarlaDataProvider.request_new_actor(
                actor_config.model, actor_config.transform)
            self.other_actors.append(actor)
            actor.set_simulate_physics(enabled=False)

        npc = self.other_actors[0]
        t = npc.get_transform()
        seed_idx = int(os.environ.get('KHONSU_SEED', '0') or 0)
        band = float(os.environ.get('KHONSU_SEED_BAND_M', '4.0') or 4.0)
        off = random.Random(seed_idx).uniform(-band, band) if seed_idx > 0 else 0.0
        fwd = t.get_forward_vector()
        # spawn-phase seed: shift the NPC back along its own heading by `off`
        self.npc_visible = carla.Transform(
            carla.Location(t.location.x - fwd.x * off, t.location.y - fwd.y * off,
                           t.location.z + 501.0), t.rotation)
        logger.info("[SEEDROW] seed_idx=%d band_m=%.2f spawn_offset_m=%.3f "
                    "site=%s taken=%s taken_idx=%d",
                    seed_idx, band, off, self.site_key, self.taken, self.taken_idx)
        self.npc_trigger_location = carla.Location(
            self.npc_visible.location.x, self.npc_visible.location.y,
            self.npc_visible.location.z)

        # route: visible spawn -> the taken branch's route end (outward lane,
        # min(L-3, 45) m past the mouth, from branching_sites.json)
        br = self.branches[self.taken_idx]
        ex, ey, ez = br['npc_route_end']
        end = carla.Location(ex, ey, ez)
        from agents.navigation.global_route_planner import GlobalRoutePlanner
        grp = GlobalRoutePlanner(self._map, 2.0)
        self.npc_plan = grp.trace_route(self.npc_visible.location, end)
        n_turn = sum(1 for _, ro in self.npc_plan if str(ro).endswith(('LEFT', 'RIGHT')))
        logger.info("[BRANCHROUTE] taken=%s plan_len=%d turn_steps=%d "
                    "end=(%.1f,%.1f)", self.taken, len(self.npc_plan), n_turn,
                    end.x, end.y)
        self.npc_route_end = end

        # reference-speed start: the CAVs and the end condition do not depend
        # on the NPC speed, so a slower NPC from the same start reaches the
        # junction after the taken branch's CAV has passed. With
        # ONCOMING_SPEED_REF above the NPC speed the NPC starts further along
        # its route, so that it reaches the taken branch's conflict point when
        # it would at the reference speed.
        v_ref = float(os.environ.get('ONCOMING_SPEED_REF', '0') or 0.0)
        if v_ref > self.npc_speed > 0.0 and len(self.npc_plan) > 2:
            pts = [wp.transform.location for wp, _ in self.npc_plan]
            arc = [0.0]
            for a, b in zip(pts[:-1], pts[1:]):
                arc.append(arc[-1] + math.hypot(b.x - a.x, b.y - a.y))
            cx, cy = br['conflict_point']
            i_c = min(range(len(pts)),
                      key=lambda i: math.hypot(pts[i].x - cx, pts[i].y - cy))
            # Exact start (this variant). The planner's first point is the map point nearest
            # the seeded spawn, 2 m apart along the lane, and the earlier variants start at a
            # plan point, so the ten seeds fell onto one to three starts per exit. Here the
            # arc is measured from the seeded spawn itself (d0 = distance from the spawn to
            # the first plan point along the route) and the start is placed at the exact arc
            # position between two plan points. The time to the conflict point is then
            # (arc + d0) / v_ref for every seed, as from the seeded spawn at the reference
            # speed, and the spawn offset of the seed carries into the start.
            sp0 = self.npc_visible.location
            seg = math.hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y) or 1.0
            d0 = ((pts[0].x - sp0.x) * (pts[1].x - pts[0].x)
                  + (pts[0].y - sp0.y) * (pts[1].y - pts[0].y)) / seg
            adv = (1.0 - self.npc_speed / v_ref) * (arc[i_c] + d0)
            s_a = min(max(adv - d0, 0.0), arc[i_c])
            i_a = next(i for i, s in enumerate(arc) if s >= s_a)
            wt = self.npc_plan[i_a][0].transform
            sx, sy, sz = wt.location.x, wt.location.y, wt.location.z
            if i_a > 0 and arc[i_a] > arc[i_a - 1]:
                w = (s_a - arc[i_a - 1]) / (arc[i_a] - arc[i_a - 1])
                pa, pb = pts[i_a - 1], pts[i_a]
                sx, sy, sz = (pa.x + w * (pb.x - pa.x), pa.y + w * (pb.y - pa.y),
                              pa.z + w * (pb.z - pa.z))
            dz = self.npc_visible.location.z - pts[0].z
            self.npc_visible = carla.Transform(
                carla.Location(sx, sy, sz + dz), wt.rotation)
            self.npc_trigger_location = carla.Location(sx, sy, sz + dz)
            self.npc_plan = self.npc_plan[i_a:]
            logger.info("[SPAWNADV] v=%.2f v_ref=%.2f arc_to_conflict_m=%.1f "
                        "advance_m=%.1f start=(%.1f,%.1f) plan_len=%d exact=1 d0_m=%.2f "
                        "start_arc_m=%.2f start_xy=(%.2f,%.2f)",
                        self.npc_speed, v_ref, arc[i_c], arc[i_a],
                        wt.location.x, wt.location.y, len(self.npc_plan), d0, s_a, sx, sy)

    def _create_behavior(self):
        npc = self.other_actors[0]
        taken_ego = self.ego_vehicles[self.taken_idx]
        seq = py_trees.composites.Sequence("branching_npc")
        seq.add_child(ActorTransformSetter(npc, self.npc_visible))
        # release the NPC when the taken branch's CAV is within TRIGGER_DIST of
        # the NPC's spawn; tuned per site in the smoke (Oracle ~100% ready).
        seq.add_child(InTriggerDistanceToLocation(
            taken_ego, self.npc_trigger_location, self._trigger_distance))
        drive = WaypointFollower(npc, self.npc_speed, plan=self.npc_plan)
        seq.add_child(drive)
        seq.add_child(Idle())
        self.agents.append(drive)

        root = py_trees.composites.Parallel(
            "Parallel Behavior",
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
        root.add_child(seq)
        # end when the NPC reaches its route end, or the taken branch's CAV has
        # driven through the junction (it starts ~79 m before the mouth).
        root.add_child(InTriggerDistanceToLocation(npc, self.npc_route_end, 4.0))
        root.add_child(DriveDistance(taken_ego, 130.0))
        return root

    def _create_test_criteria(self):
        # collision on every CAV; the lander scores the taken branch's CAV
        return [CollisionTest(ego) for ego in self.ego_vehicles]

    def __del__(self):
        self.remove_all_actors()
