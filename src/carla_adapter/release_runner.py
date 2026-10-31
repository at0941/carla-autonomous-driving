"""Parked full-stack release composition; default is offline preflight only.

--execute connects to an already running simulator. It never launches CARLA.
Every operational packet is forced to full brake before the shared dispatch
boundary. This profile grants neither motion admission nor first-stop PASS.
"""

import argparse
import hashlib
import json
import math
import subprocess
import time
import uuid
from contextlib import ExitStack
from dataclasses import asdict, replace
from pathlib import Path

from autonomy.admission import load_admitted_baseline, source_inventory
from autonomy.baseline_operation import frozen_governor_config
from autonomy.bounded_local_detector import BoundedLocalDetector
from autonomy.interfaces import LaneGraph
from autonomy.joined_lidar import JoinedLidarSource
from autonomy.lidar_fusion import FusedObservationProvider, LidarCorridorSource
from autonomy.obstacle_policy import TrackedGovernancePolicy
from autonomy.route_controller import RouteController
from autonomy.surface_provider import TrackedSurfaceProvider
from carla_adapter.first_stop_runner import evaluation_gap, frozen_route_scene, hold_startup_brake
from carla_adapter.lidar import LidarCapture, LidarRig
from carla_adapter.rgbd_control_loop import CycleJournal, LidarFrameInput, create_baseline_rgbd_loop
from carla_adapter.sensors import CameraRig, RGBDCapture
from carla_adapter.vehicle import FixedVehicleAdapter
from carla_adapter.world import SynchronousWorldSession, WorldTiming
from navigation_control.types import ControlCommand, ControllerConfig
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.lidar_obstacles import EgoBody, EgoRoutePose
from obstacle_perception.tracking import TrackDepthFilter, TrackPolicy
from planning.corridor import RouteGeometry
from planning.lane_graph import LaneTopology
from planning.speed_governor import SpeedGovernor
from planning.wayfinder import PoiRegistry, RouteTracker, SpeedPolicy, plan_named_route


class ParkedStack:
    """Safety restriction after normal policy evaluation; never changes its expiry."""

    def __init__(self, stack):
        self.stack = stack
        self.proposed_command = None

    def reset(self, **kwargs):
        return self.stack.reset(**kwargs)

    def step(self, frame):
        packet = self.stack.step(frame)
        self.proposed_command = packet.command
        return replace(packet, command=ControlCommand(0, 0, 1))

    def close(self):
        self.stack.close()



def require_parked_pose(pose, report):
    """Reject drift before processing; use the fresh pose at the owned tick.

    World time does not advance between this capture and acknowledged dispatch.
    This avoids redundant post-dispatch apply/get RPCs consuming the next lease.
    """
    speed = pose.state.speed_mps
    if speed > .1:
        raise RuntimeError("Parked-only capture detected vehicle motion")
    report["max_observed_speed_mps"] = max(report.get("max_observed_speed_mps", 0.), speed)
    return pose

def execute(root, baseline, config, args, report):
    import carla
    import numpy as np

    from perception.object_detection import ObjectDetector
    from perception.recorded_detector import verify_local_asset
    from perception.types import PerceptionConfig

    freeze = baseline["baseline_threshold_freeze"]
    calibration = json.loads((root / "docs/evidence/BL-D-06/sources/depth-calibration.json").read_text())
    rig = CameraRig(**freeze["camera_rig"])
    if calibration["status"] != "MEASURED_PASS" or calibration["convention"] != "axial" or asdict(rig) != calibration["rig"]:
        raise ValueError("Measured RGB-D rig/convention required")
    weights = verify_local_asset(root / "yolo26n.pt", freeze["detector"]["model_sha256"])
    client = carla.Client(args.host, args.port)
    client.set_timeout(10.)
    world = client.get_world()
    map_ = world.get_map()
    digest = hashlib.sha256(map_.to_opendrive().replace("\r\n", "\n").encode()).hexdigest()
    if client.get_server_version() != config["carla_version"] or client.get_client_version() != config["carla_version"] or map_.name.split("/")[-1] != config["map_asset"] or digest != calibration["opendrive_sha256"]:
        raise ValueError("Matching CARLA 0.9.16 / measured Town10HD_Opt required")
    if any(a.type_id.startswith(("vehicle.", "walker.", "sensor.")) for a in world.get_actors()):
        raise RuntimeError("Empty world and exclusive tick ownership required")
    adapter = None
    with ExitStack() as resources:
        owner = resources.enter_context(SynchronousWorldSession(
            client, WorldTiming(fixed_delta_seconds=freeze["fixed_delta_seconds"]),
            ownership_key=f"{args.host}:{args.port}"))
        settings = world.get_settings()
        settings.no_rendering_mode = False
        world.apply_settings(settings)
        spawn, points, waypoints, route_hash, site = frozen_route_scene(carla, map_, root, baseline)
        ego = owner.try_spawn(world.get_blueprint_library().find("vehicle.tesla.model3"), spawn)
        if ego is None:
            raise RuntimeError("Ego spawn failed")
        ego.apply_control(carla.VehicleControl(brake=1))
        for _ in range(20):
            owner.tick()
        adapter = FixedVehicleAdapter(ego, baseline["controller"]["max_steering_angle_rad"])
        report.update(map=map_.name, opendrive_sha256=digest, weather=str(world.get_weather()),
                      ego_geometry=asdict(adapter.geometry), rgbd_rig=asdict(rig))
        resources.callback(adapter.stop)
        hold_startup_brake(adapter, client, .1)
        if args.target:
            distance = config["parked_target_distance_m"]
            if type(distance) is not int or not 1 <= distance <= len(points):
                raise ValueError("Parked target must be on the checked straight route")
            position = points[distance - 1].transform
            target = owner.try_spawn(world.get_blueprint_library().find("vehicle.tesla.model3"),
                carla.Transform(carla.Location(position.location.x, position.location.y,
                                               position.location.z + .05), position.rotation))
            if target is None:
                raise RuntimeError("Parked presentation target spawn failed")
            target.set_simulate_physics(False)
            report["parked_target"] = dict(actor_id=target.id, setup_route_distance_m=distance,
                setup_evaluation_only=True,
                normal_stop_acceptance=False)
        episode = "release-parked-" + str(uuid.uuid4())
        depth_policy = DepthPolicy(**freeze["depth_policy"])
        route_geometry = RouteGeometry([(p.x_m, p.y_m) for p in waypoints])
        front = ego.bounding_box.location.x + ego.bounding_box.extent.x + adapter.geometry.rear_axle_offset_m
        lidar = JoinedLidarSource(LidarCorridorSource(route_geometry, body=EgoBody(front_m=front)),
                                  budget_s=freeze["operational_gate"]["max_step_wall_s"], process=True,
                                  poll_s=config["lidar_poll_budget_s"],
                                  dispatch_reserve_s=config["dispatch_reserve_s"])
        resources.callback(lidar.close)
        lidar.reset(episode_id=episode)
        provider = FusedObservationProvider(TrackedSurfaceProvider(
            front_from_rear_m=front, depth_policy=depth_policy), lidar)
        controller = RouteController(ControllerConfig(**baseline["controller"]), waypoints,
                                     route_hash, dt_s=freeze["fixed_delta_seconds"])
        policy = TrackedGovernancePolicy(TrackDepthFilter(source_id="front-rgbd",
            model_version=freeze["detector"]["model_sha256"],
            policy=TrackPolicy(**freeze["track_policy"]), depth_policy=depth_policy),
            SpeedGovernor(frozen_governor_config(root / config["baseline"])), provider,
            controller, dt_s=freeze["fixed_delta_seconds"])
        backend = ObjectDetector(PerceptionConfig(model_name=str(weights),
            confidence_threshold=freeze["detector"]["confidence"], image_size=freeze["detector"]["image_size"],
            tracker_config=freeze["detector"]["tracker"], allowed_classes=tuple(freeze["detector"]["allowed_classes"])))
        resources.callback(backend.close)
        rgbd = resources.enter_context(RGBDCapture(owner, ego, episode, rig=rig))
        lidar_capture = resources.enter_context(LidarCapture(owner, ego, episode,
            rear_axle_offset_m=adapter.geometry.rear_axle_offset_m,
            rig=LidarRig(**json.loads((root / config["lidar"]).read_text())),
            raw_directory=args.output / "lidar"))
        resources.callback(lambda: (args.output / "lidar-records.json").write_text(
            json.dumps(lidar_capture.records, indent=2) + "\n"))
        journal = CycleJournal(args.output / "cycles.jsonl", provenance=report)
        resources.callback(journal.close)
        topology = LaneTopology.load(root / "tests/fixtures/Town10HD.lane_graph.json")
        route = plan_named_route(topology, PoiRegistry.load(root / "configs/wayfinder/pois_town10hd.json"),
                                 "baseline_start", "baseline_goal")
        guidance = RouteTracker(route, SpeedPolicy())
        raw = args.output / "rgbd"
        raw.mkdir()
        observers = []
        hud_worker = None
        def retain(frame, packet):
            state = frame.ego.state
            guide = guidance.update(frame.sim_time_s, state.x_m, state.y_m, state.speed_mps)
            np.savez(raw / f"frame-{frame.frame_id}.npz", rgb=frame.rgb, depth_m=frame.depth_m)
            journal.write(dict(event="parked_observation", frame_id=frame.frame_id,
                               guidance=guide.to_dict(), applied_mode="FULL_BRAKE_ONLY"))
        # Evidence retention is mandatory; errors stop rather than disappear.
        pending_evidence = []
        def retain_input(frame):
            pending_evidence[:] = [frame]
        report["hud_requested"] = args.hud
        report["hud_live_enabled"] = bool(args.hud and config["live_diagnostic_hud_enabled"])
        if args.hud and not config["live_diagnostic_hud_enabled"]:
            journal.write(dict(event="optional_hud_unavailable",
                               reason=config["live_diagnostic_hud_disabled_reason"],
                               baseline_continues=True))
        if args.hud and config["live_diagnostic_hud_enabled"]:
            try:
                import cv2

                from autonomy.paths import model_path
                from visualisation.release_observer import ProcessHudObserver
                def sink(image, row):
                    journal.write(dict(event="hud", diagnostic_completed_monotonic_s=time.monotonic(),
                                       display_only_async=True, command_apply_dependency=False,
                                       capture_to_snapshot_s=time.monotonic()-row["capture_started_monotonic_s"], **row))
                    if row["computed"]:
                        cv2.imwrite(str(args.output / f"hud-{row['frame_id']}.png"), cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
                assets = json.loads((root / config["models"]).read_text())["assets"]
                for asset in assets:
                    if asset["name"] in ("lane", "segmentation"):
                        verify_local_asset(model_path(asset["name"]), asset["sha256"])
                hud_worker = ProcessHudObserver(
                    lane_path=str(model_path("lane")), semantic_path=str(model_path("segmentation")),
                    topology_path=str(root / "tests/fixtures/Town10HD.lane_graph.json"),
                    period_ticks=config["diagnostic_cadence_ticks"], shape=(rig.height, rig.width), sink=sink)
                journal.write(dict(event="diagnostic_warmup_discarded", calls_per_model=2,
                                   device="cpu", isolation="spawned_process"))
                observers.append(hud_worker)
            except Exception as error:
                journal.write(dict(event="optional_hud_unavailable", error=str(error)))
        def pose(frame):
            s = frame.ego.state
            p = EgoRoutePose(s.x_m, s.y_m, s.yaw_rad)
            return p, route_geometry.project(s.x_m, s.y_m).s_m
        loop = create_baseline_rgbd_loop(owner, rgbd, adapter, backend, policy,
            baseline_path=root / config["baseline"], source_id="front-rgbd",
            model_version=freeze["detector"]["model_sha256"], established_depth_convention="axial",
            capture_timeout_s=.5, episode_id=episode, graph=LaneGraph((), ()), journal=journal,
            pre_operational_warmup=True, observers=observers,
            frame_inputs=(LidarFrameInput(lidar_capture, lidar, journal, timeout_s=.5, pose_provider=pose,
                join_budget_s=freeze["operational_gate"]["max_step_wall_s"]-config["dispatch_reserve_s"]), retain_input))
        resources.callback(loop.close)
        # Select the existing backend device after the factory reset, before warm-up.
        backend.model.to(config["local_inference_device"])
        report["local_inference_device"] = config["local_inference_device"]
        if hud_worker is not None:
            def drain_hud():
                hud_worker.close()
                report["hud_worker_error"] = hud_worker.error
                journal.write(dict(event="hud_worker_drained", error=hud_worker.error))
            resources.callback(drain_hud)
        original_ego_pose = loop.ego_pose
        loop.ego_pose = lambda: require_parked_pose(original_ego_pose(), report)
        journal.write(dict(event="camera_calibration", calibration=asdict(loop.calibration)))
        loop.cycle.stack = ParkedStack(loop.cycle.stack)
        loop.warm_up_backend(calls=2, hold_brake=lambda: hold_startup_brake(adapter, client, .1))
        # Prime the actual dense-sweep path while braked, then discard all LiDAR
        # tracking outputs. Operational frames still require fresh confirmation.
        for _ in range(2):
            hold_startup_brake(adapter, client, .1)
            warm_frame = loop._capture(warmup=True)
            loop.frame_inputs[0](warm_frame)
            lidar._drain()  # Complete and discard warm-up work while braked.
            hold_startup_brake(adapter, client, .1)
        lidar.reset(episode_id=episode)
        journal.write(dict(event="lidar_warmup_discarded", calls=2))
        local_detector = BoundedLocalDetector(loop.cycle.stack.stack.detector,
            episode_id=episode, budget_s=freeze["operational_gate"]["max_step_wall_s"],
            poll_s=config["local_inference_poll_budget_s"],
            dispatch_reserve_s=config["dispatch_reserve_s"])
        hold_startup_brake(adapter, client, .1)
        local_detector.warm_up(loop._capture(warmup=True))
        hold_startup_brake(adapter, client, .1)
        journal.write(dict(event="local_worker_warmup_discarded", calls=1))
        loop.cycle.stack.stack.detector = local_detector
        loop.frame_inputs = (local_detector.submit, *loop.frame_inputs)
        if args.target:
            gap = evaluation_gap(ego, target)
            if not math.isfinite(gap) or gap <= 0:
                raise RuntimeError("Parked target evaluation requires a current positive gap")
            report["parked_target"]["evaluation_gap_m"] = gap
            journal.write(dict(event="parked_target_evaluation", frame_id=world.get_snapshot().frame,
                               evaluation_gap_m=gap, setup_evaluation_only=True))
        report.update(site=site, live_acceptance=False, applied_mode="FULL_BRAKE_ONLY", cycles=0)
        for _ in range(args.frames):
            try:
                result = loop.step()
            finally:
                # Disk I/O is not a safety input. Preserve even failed attempts,
                # after acknowledgement or after step has requested a stop.
                if pending_evidence:
                    retain(pending_evidence.pop(), None)
            if result.packet.command.throttle != 0 or result.packet.command.brake != 1:
                raise RuntimeError("Parked-only invariant violated")
            work = local_detector.worker.work
            completed = work is not None and work.done.is_set()
            diagnostic_work = work if completed else local_detector.last_completed
            journal.write(dict(event="local_completed_diagnostic",
                source_frame_id=diagnostic_work.frame.frame_id if diagnostic_work is not None else None,
                completed_monotonic_s=diagnostic_work.completed if diagnostic_work is not None else None,
                error=diagnostic_work.error if diagnostic_work is not None else None,
                batch=asdict(diagnostic_work.result) if diagnostic_work is not None and diagnostic_work.result is not None else None))
            journal.write(dict(event="local_inference_status", frame_id=result.packet.source_frame_id,
                accepted_for_decision=local_detector.last_valid,
                source_frame_id=work.frame.frame_id if work is not None else None,
                completed_monotonic_s=work.completed if completed else None,
                error=work.error if completed else None,
                batch=asdict(work.result) if completed and work.result is not None else None))
            current_policy = lidar.last_report_frame == result.packet.source_frame_id
            journal.write(dict(event="lidar_join_status", frame_id=result.packet.source_frame_id,
                               query_frame_id=lidar.last_report_frame, reason=lidar.last_reason,
                               dropped_current_sweeps=lidar.dropped,
                               fused=asdict(provider.last_fused) if current_policy else None,
                               tracks=getattr(policy, "track_diagnostics", []) if current_policy else [],
                               target_mps=policy.last_target_mps, mission_status=controller.mission.status,
                               route_install_count=controller.mission.route_install_count))
            report["cycles"] += 1
        report["observer_errors"] = loop.cycle.observer_errors


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--hud", action="store_true")
    parser.add_argument("--target", action="store_true", help="Parked sensor demonstration only; never a normal stop")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.frames < 1:
        parser.error("Positive frame count required")
    root = Path(__file__).resolve().parents[2]
    config = json.loads((root / "configs/release_demo.json").read_text())
    baseline = load_admitted_baseline(root / config["baseline"])
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(status="OFFLINE_PREFLIGHT_PASS", live_acceptance=False,
                  source_hashes=source_inventory(root), config=config, started_monotonic_s=time.monotonic(),
                  execution_requested=args.execute, motion_authorized=False, parked_target_requested=args.target,
                  git_commit=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip(),
                  git_status=subprocess.check_output(["git", "status", "--porcelain"], cwd=root, text=True))
    try:
        if args.execute:
            execute(root, baseline, config, args, report)
            report["status"] = "PARKED_COLLECTION_COMPLETE_NOT_ACCEPTANCE"
    except BaseException as error:
        report.update(status="FAILED_SAFE", error=f"{type(error).__name__}: {error}")
        raise
    finally:
        (args.output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(dict(status=report["status"], motion_authorized=False)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
