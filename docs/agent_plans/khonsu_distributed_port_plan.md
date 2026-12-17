# Khonsu on the distributed path: eight locales on Town12

Written 2026-12-16 from a read-only code survey (develop ff722cd8). Not verified by any run: a live Town12 run, memory per edge process, tick time of this configuration.

## Target
One shared CARLA simulation on Town12, eight locales in a 2 x 4 grid of 300 m tiles at CARLA x -300..900, y 3600..4200 (27.6 driving lane-km, 12 to 20 junctions per tile, all ten tile borders crossed in both directions, road elevation 362 to 373 m so spawn heights come from waypoints). One edge prediction process per locale. Reference: 8 CAVs with the planner, 56 background vehicles, at least one RSU per locale, 50 ms step, 200 ms edge cycle, 180 s, 20 seeds. Then 128 and 256 road users.

Policies, one per run, chosen by environment: no transfer; history at the crossing; proximity at distance d; constant-velocity trigger with lead L; MTR probability with threshold theta; one-shot preparation; state at all neighbors with prediction at the selected one; capacity-aware activation; replication with prediction everywhere; oracle. Lifecycle at the destination: STAGED (state, no prediction), PREPARED (predicted, not published), COMMITTED (published), with REVISE and CANCEL.

Measurements: forecast available before first use, forecast age at use, wrong destination, late prepare, destination's added compute per cycle, edge cycle time against 130 ms, messages and bytes per crossing, collision and route completion per CAV.

## The distributed path today
- Orchestrator `ecav.py -t scale_town06 -d` plus the C++ server; one `ecav/ecav2/edge_process.py -e k` per `edge_list` entry; one `ecav.py -d -i k` per ego; one `ecloud_actor_client.py -i j` per RSU (scripts/ispass/launch_scale.sh:257-327).
- Binding is static: global indices in YAML order (sim_api.py:545-577), `Server_SetEdgeMappings`, `Client_GetConnectionInfo`, `Edge_ActorRegister` (edge_process.py:187-239). The edge takes its members from the `Edge_Register` reply (:508-557) and `edge_list[edge_index]` (:594).
- Tick: `Server_DoTick` pushes to every edge; each edge pushes to its actors, waits for one `Edge_ActorSendUpdate` per actor (counted, not identified, 30 s), runs `edge_manager.run_step` (:788, :865), sends `Edge_TickComplete`; the server releases the orchestrator when all edges replied; then `world.tick()`.
- Forecasts are stored per recipient by position in the member list (:869-873), returned in the next tick's reply, and set after the client's planner step: a forecast is used two ticks after the edge step.
- No locale, migration, handoff or ownership code in ecav/ecav2, ecloud_server.cc, ecloud.proto, the launcher or the generator. Scale scenarios have no background vehicles.

## The in-process handoff today
- Runs execute at 71c9f37e with overlays copied in (scripts/branch_any.sh). That commit is not an ancestor of develop (merge-base b68251ec). develop lacks `last_mtr_modes`, `owner_epoch` and the source fence.
- PREPARE: the runner picks a fire set and calls `daemon.transfer_obstacle_state` (runner_branch.py:702-869): `src.export_tracked_obstacle_state` (code_overlay/pluggable_base_wired.py:428), pickle round trip and epoch (scripts/branching/daemon_branch.py:161-190), `dst.import_tracked_obstacle_state` (factories_1l.py:140), `_shadow_obstacles[cid]=True`.
- COMMIT: the runner tests ground-truth containment and clears the shadow flag; the final update is a second transfer with `committed=True`; publish gate edge_manager_merged_1l_epoch.py:826-843. A CAV handoff moves the VehicleManager object between edges.
- Single-process assumptions: position, velocity and identity from `world.get_actor` for every trigger; MTR probabilities looked up by ground-truth id; transfer delay modelled, never applied; first use read from the planner object; under `-d` the runner's edges are proxies with no tracker.

## Port design
- Lineage: branch from develop, merge the overlays three-way (measured: 10 conflict hunks: WF edge manager 5, behavior_agent 3, factories 1, tracklet 1; payload, tracker, wrapper, predictor apply verbatim).
- New package `ecav/core/application/edge/migration/dist/`: a `HandoffAgent` per edge process with three hooks in `EdgeProcess`: `pre_step(tick)` applies the inbox, `post_step(tick)` evaluates the policy on the edge's own tracks (tracker state and `predictor.last_mtr_modes`), `await flush()` before the tick-complete report.
- Transport: edge-to-edge gRPC, a second servicer on the edge's server, in `migration.proto` (Python-only, no C++ rebuild). Peers from a launcher variable (`KHONSU_PEERS`).

```proto
service LocalePeer { rpc Handoff(HandoffMsg) returns (HandoffAck); rpc AttachActor(ActorAttach) returns (HandoffAck); }
enum Phase { STAGE=0; PREPARE=1; REVISE=2; COMMIT=3; CANCEL=4; }
message HandoffMsg { Phase phase=1; string track_uid=2; int64 gt_actor_id=3; int64 epoch=4; uint32 revision=5;
  string src_locale=6; string dst_locale=7; int64 sent_tick=8; int64 apply_tick=9;
  bool activate_prediction=10; int64 predict_from_tick=11; bytes payload=12; string rule=13; }
message HandoffAck { bool ok=1; int64 epoch=2; string state=3; float headroom_ms=4; }
message ActorAttach { int32 vehicle_index=1; int64 carla_actor_id=2; string push_ip=3; int32 push_port=4; int64 effective_tick=5; bytes ego_track=6; }
```

- Timing: `apply_tick = sent_tick + max(1, ceil(model_ms / 50))`; wall time logged, not applied.
- Policy interface: `on_track(ctx) -> [Stage|Prepare|Revise|Cancel]`, `on_crossed(ctx, dst) -> [Commit]` at the source; `admit(record, headroom_ms) -> STAGED|PREDICT` at the destination. Ground truth is in `ctx` only for the oracle. Selection `KHONSU_POLICY=cv:L=1.0`.
- CAV re-binding without touching the C++ server: the source detects the crossing from `VehicleUpdate.transform` with a 4-tick dwell, sends `AttachActor`, awaits the ack before reporting tick t; the destination applies it at the top of tick t+1; a new additive `Tick` field carries the serving edge and the client switches its edge stub; a proxy per CAV exists on every edge; the actor wait becomes identity-based. RSUs stay static.
- Markers. Edge: `[FIREROW] [PREPROW] [COMMITROW] [CANCELROW] [INSTALLROW] [ACTIVROW] [PUBROW] [ADDCOMPROW] [CYCLEROW]`. Client: `[USEROW] [REBINDROW] [CAVROW]`. Orchestrator: `[GTROW] [XROW] [RUNROW]`.

## Town12 scenario
Start from scripts/ispass/gen_scale_town06.py, `scale_town06_base.yaml`, its runner and scenario class; edge blocks from openscenario_1_corridor_gt.yaml:157-171. `carla.Map('Town12', xodr)` parses offline in 1 s. Per-edge `locale: {id, polygon, neighbors}` with tiles dilated 10 m, plus `border_gates`. RSUs at the junction nearest each tile centre and nearest each gate. CAV routes: shortest paths on `get_topology()` crossing 3 to 6 tiles, written as `route_file`. Background traffic by `sim_api.create_traffic_carla` in the orchestrator on a traffic-manager port other than 8000. Town12 is a tiled large map (`tile_stream_distance` 3000 m, `actor_active_distance` 2000 m); behaviour with hero1..N and rendering secondaries is untested.

## Stages
| Stage | Content | Hours | Gate |
|---|---|---|---|
| M0a | Town12 on the unchanged distributed path, 8 edges | 6-8 | 200 ticks, every edge reports, no dormant actor |
| M0b | Lineage merge | 6-10 | corridor in-process, 3 seeds x 3 arms match the freeze distribution |
| M0c | Policies, lifecycle, transport on fake edges | 6-8 | unit tests including fault cases |
| M1 | 8 edge processes on one host, ground-truth detections, three policies, 8 CAVs re-binding, 56 background vehicles | 30-40 | no barrier timeout over 50 re-binds; one COMMIT per crossing; at most one publishable epoch per track; all metrics non-empty |
| M2 | All policies, capacity-aware activation, 20 seeds x 180 s | 20-28 plus runs | paired-seed distributions |
| M3 | Camera and LiDAR | 30-45 | detection recall per tile |
| M4 | 128 and 256 road users | 8-12 | cycle time recorded |

Work packages on disjoint files: W1 generator and runner (new files); W2 lineage merge (edge manager, planner, tracker); W3 dist package and proto (new files); W4 edge_process.py, ecloud_actor_client.py, the `Tick` field; W5 launcher and lander.

## What would make results misleading
1. Ground truth in triggers, export and commit. After the port only the oracle and the scorer may read it.
2. Source fence at PREPARE: `source_commit` runs inside every transfer and the source fence drops non-publishable tracks while the destination holds a shadow; from code reading neither side publishes during the lead window (not confirmed in a log).
3. Coverage: the fusion model sees +-40 m around one anchor, ground-truth injection 50 m, the MTR lane raster 90 m. A 300 m tile needs several anchors per locale or another fusion backend.
4. Compute: the fusion model loads even with `skip_model`; eight processes on one GPU contend, and `compute_delay: measured` turns that into simulated delay. One edge per GPU on carla-ndm, or `compute_delay=replay`.
5. Forecast age: the two-tick delivery lag and an applied transfer delay make it incomparable with the in-process numbers.
6. CAV metrics are serialized only at TICK_DONE; fixed-length runs need `[CAVROW]`.
7. Identity: tracks are keyed by CARLA actor id; under real perception a non-connected road user has none.
8. MTR destination uses 5 s mode endpoints, which can land two tiles away.
9. An edge with no actor never becomes ready (edge_process.py:256-257).
