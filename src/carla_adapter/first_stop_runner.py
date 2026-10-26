"""Bounded first-stop evidence collection; never an automatic acceptance verdict.

Run with ``python -m carla_adapter.first_stop_runner --output NEW_DIRECTORY``.
The default is an offline admission check. --execute requires the existing G1
freeze and an explicit binding of this source/scope fingerprint in that freeze.
"""

import argparse
import hashlib
import importlib.metadata
import json
import math
import shutil
import sys
import time
import uuid
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from autonomy.baseline_operation import frozen_governor_config
from autonomy.interfaces import LaneGraph
from autonomy.obstacle_policy import TrackedGovernancePolicy
from autonomy.route_controller import RouteController
from autonomy.surface_provider import TrackedSurfaceProvider
from carla_adapter.rgbd_control_loop import CycleJournal, create_baseline_rgbd_loop
from carla_adapter.sensors import CameraRig, RGBDCapture
from carla_adapter.vehicle import FixedVehicleAdapter
from carla_adapter.world import SynchronousWorldSession, WorldTiming, _settings_record
from navigation_control.path import ReferencePath
from navigation_control.types import ControlCommand, ControllerConfig, VehicleState, Waypoint
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.tracking import TrackDepthFilter, TrackPolicy
from perception.frame_detector import FrameDetector
from planning.speed_governor import SpeedGovernor, stopping_distance

SCOPE = {
    "kind": "bounded_stationary_vehicle_first_stop_no_removal_or_resume",
    "server": "0.9.16", "map": "Town10HD_Opt", "ego_route_s_m": 79.0,
    "straight_length_m": 25.0, "max_target_actor_distance_m": 25.0,
    "target_start_policy": "smallest_1m_offset_with_full_candidate_gap_and_supported_bbox_depth",
    "pre_operational_tracking_calls": 2,
    "warmup_outputs": "discarded; fresh post-warmup confirmation required",
    "max_heading_error_deg": 2.0, "max_lateral_deviation_m": 0.5,
    "max_sim_seconds": 30.0, "settle_ticks": 20,
    "fault_cycle": 40, "post_fault_brake_ticks": 20,
    "provider": "all-current-confirmed-track-surface-points; no lateral exclusion",
    "clearance_or_resume_established": False,
}
FAULTS = ("none", "capture_timeout", "missing_depth", "invalid_depth")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_fingerprint(root):
    # Normalize line endings for the same archive on Windows and Linux.
    paths = sorted((root / "src").rglob("*.py"))
    paths += sorted(p for p in (root / "configs").rglob("*")
                    if p.is_file() and p.name != "mission_baseline.json")
    calibration = root / "docs/evidence/BL-D-06/sources/depth-calibration.json"
    if calibration.is_file():
        paths.append(calibration)
    hashes = {
        p.relative_to(root).as_posix(): hashlib.sha256(
            p.read_bytes().replace(b"\r\n", b"\n")
        ).hexdigest() for p in paths
    }
    value = {"scope": SCOPE, "source_hashes": hashes}
    fingerprint = hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()
    return fingerprint, hashes


def admission(root, baseline_path):
    baseline = json.loads(baseline_path.read_text())
    fingerprint, hashes = source_fingerprint(root)
    reasons = []
    try:
        frozen_governor_config(baseline_path)
    except (ValueError, KeyError, TypeError) as error:
        reasons.append(str(error))
    freeze = baseline["baseline_threshold_freeze"]
    if freeze.get("issue41_runner_scope_sha256") != fingerprint:
        reasons.append("G1 has not bound this exact first-stop runner source and scope")
    return baseline, {
        "status": "BLOCKED" if reasons else "ADMISSION_CHECK_PASSED",
        "reasons": reasons, "scope": SCOPE,
        "required_issue41_runner_scope_sha256": fingerprint,
        "source_hashes": hashes, "baseline_sha256": digest(baseline_path),
        "live_acceptance": False,
    }


class RecordedSurfaceProvider(TrackedSurfaceProvider):
    """Record perceived input/output without access to scenario actor truth."""

    def __call__(self, frame, batch, tracks):
        self.last_batch = asdict(batch)
        self.last_tracks = asdict(tracks)
        result = super().__call__(frame, batch, tracks)
        self.last_observation = asdict(result)
        return result


class RecordedCapture:
    """Keep the real source separately from any labelled injected control input.

    Disk writing happens after dispatch (or after fault braking), never before
    stamping capture start or before the control decision. The watchdog remains
    armed during writing. A slow writer may therefore abort the run.
    """

    def __init__(self, capture, fault):
        self.raw = capture
        self.owner, self.vehicle = capture.owner, capture.vehicle
        self.joiner, self.rig = capture.joiner, capture.rig
        self.callback_errors = capture.callback_errors
        self.fault = fault
        self.cycle = 0
        self.source = self.input = None
        self.injected = False
        self.phase = "operational"

    def capture(self, frame_id, ego, timeout_s):
        self.source = self.input = None
        if self.phase == "operational":
            self.cycle += 1
        self.injected = (self.phase == "operational" and self.fault != "none"
                         and self.cycle >= SCOPE["fault_cycle"])
        self.source = self.raw.capture(frame_id, ego, timeout_s)
        if self.injected and self.fault == "capture_timeout":
            raise TimeoutError("INJECTED timeout after real source read; input withheld")
        outer = self

        class Captured:
            frame_id = outer.source.frame_id

            def to_bundle(self, calibration, **kwargs):
                bundle = outer.source.to_bundle(calibration, **kwargs)
                if outer.injected:
                    if outer.fault == "missing_depth":
                        bundle = replace(bundle, depth_m=None, depth_frame_id=None)
                    elif outer.fault == "invalid_depth":
                        bundle = replace(bundle, depth_m=np.full_like(bundle.depth_m, np.nan))
                outer.input = bundle
                return bundle

        return Captured()

    def archive(self, directory, journal):
        if self.source is None:
            return
        files = {}
        for name, array in (("rgb", self.source.rgb),
                            ("decoded_depth", self.source.decoded_depth_m)):
            path = directory / f"{self.source.frame_id}-{name}.npy"
            with path.open("xb") as stream:
                np.save(stream, array, allow_pickle=False)
            files[name] = {"file": path.name, "sha256": digest(path)}
        journal.write({
            "event": "source_archived", "phase": self.phase, "frame_id": self.source.frame_id,
            "sim_time_s": self.source.sim_time_s, "ego": asdict(self.source.ego),
            "received_monotonic_s": self.source.received_monotonic_s,
            "files": files, "injection": self.fault if self.injected else None,
            "input_depth": "withheld" if self.input is None else
            "missing" if self.input.depth_m is None else
            "all_nan" if self.injected and self.fault == "invalid_depth" else "source",
        })


def checked_straight(map_, spawn):
    """Check every metre, rather than just the endpoints of a bent road."""
    origin = map_.get_waypoint(spawn.location)
    yaw = math.radians(origin.transform.rotation.yaw)
    points = []
    for distance in range(1, int(SCOPE["straight_length_m"]) + 1):
        choices = origin.next(float(distance))
        if len(choices) != 1:
            raise ValueError("Ambiguous straight approach")
        point = choices[0]
        angle = math.radians(point.transform.rotation.yaw) - yaw
        delta = abs(math.atan2(math.sin(angle), math.cos(angle)))
        x = point.transform.location.x - origin.transform.location.x
        y = point.transform.location.y - origin.transform.location.y
        lateral = abs(-math.sin(yaw) * x + math.cos(yaw) * y)
        if (point.is_junction or delta > math.radians(SCOPE["max_heading_error_deg"])
                or lateral > SCOPE["max_lateral_deviation_m"]):
            raise ValueError("Site exceeds bounded straight-approach scope")
        points.append(point)
    if origin.is_junction:
        raise ValueError("Junction start is outside scope")
    return points


def frozen_route_scene(api, map_, root, baseline):
    """Place the actor on the frozen rear-axle route; keep the entire control path.

    Map queries are setup checks only. No obstacle truth enters control.
    """
    route_path = root / "configs" / baseline["route_file"]
    route = json.loads(route_path.read_text())
    waypoints = tuple(Waypoint(x, y) for x, y, _ in route["points_xyz_m"])
    path = ReferencePath(waypoints)
    start = SCOPE["ego_route_s_m"]
    if not math.isfinite(start) or not 0 <= start <= path.length_m - SCOPE["straight_length_m"]:
        raise ValueError("Site lies outside the frozen route")
    rear = path.point_at(start)
    ahead = path.point_at(start + 1)
    yaw = math.atan2(ahead.y_m - rear.y_m, ahead.x_m - rear.x_m)
    original = route["spawn_pose"]
    first = waypoints[0]
    offset = math.hypot(original["x_m"] - first.x_m, original["y_m"] - first.y_m)
    spawn = api.Transform(api.Location(
        rear.x_m + offset * math.cos(yaw), -(rear.y_m + offset * math.sin(yaw)),
        original["z_m"]), api.Rotation(yaw=-math.degrees(yaw)))
    points = checked_straight(map_, spawn)
    # Native road membership, not projection of a distant/off-road pose.
    native = map_.get_waypoint(spawn.location, project_to_road=False)
    if native is None or native.lane_type != api.LaneType.Driving:
        raise ValueError("Site must be on a native driving lane")
    for distance, point in enumerate(points, 1):
        expected = path.point_at(start + offset + distance)
        if math.hypot(point.transform.location.x - expected.x_m,
                      -point.transform.location.y - expected.y_m) > SCOPE["max_lateral_deviation_m"]:
            raise ValueError("Straight approach diverges from frozen route")
    return spawn, points, waypoints, digest(route_path), {
        "ego_route_s_m": start, "road_id": native.road_id, "lane_id": native.lane_id,
        "route_file": baseline["route_file"], "evaluation_only": True,
    }


def acknowledge_terminal_brake(adapter, client, journal, report):
    """Owner-thread full-brake RPC with the existing delivery-reserve timeout.

    This does not authorize motion or replace the independent watchdog.
    """
    started = time.monotonic()
    event = {"event": "terminal_brake_acknowledgement", "request_monotonic_s": started}
    try:
        adapter.apply(ControlCommand(0, 0, 1), client=client)
        event.update(acknowledged=True, completion_monotonic_s=time.monotonic())
    except Exception as error:
        event.update(acknowledged=False, completion_monotonic_s=time.monotonic(),
                     error=f"{type(error).__name__}: {error}")
    report["terminal_brake"] = event
    journal.write(event)
    return event


def preflight_scene(loop, recorded, backend, provider, profile, model_version,
                    stopped_speed, adapter, client, output, journal, episode):
    """Braked sensor-only all-track feasibility check; discard every output.

    The existing confirmation window and one stopped-duration interval define
    coverage. Any invalid current track fails; target labels never filter input.
    """
    detector = FrameDetector(backend, source_id="front-rgbd", model_version=model_version)
    filter_ = TrackDepthFilter(source_id="front-rgbd", model_version=model_version,
                              policy=TrackPolicy(**profile["track_policy"]),
                              depth_policy=DepthPolicy(**profile["depth_policy"]))
    filter_.reset(episode_id=episode)
    count = profile["track_policy"]["window"] + math.ceil(
        profile["preflight_stopped_duration_s"] / profile["fixed_delta_seconds"])
    recorded.phase = "preflight"
    try:
        for index in range(count):
            hold_startup_brake(adapter, client, stopped_speed)
            frame = loop._capture(warmup=True)
            try:
                batch = detector.track(frame)
                tracks = filter_.update(frame, batch)
                observation = provider(frame, batch, tracks)
                journal.write({"event": "braked_scene_preflight", "frame_id": frame.frame_id,
                               "batch": asdict(batch), "tracks": asdict(tracks),
                               "observation": asdict(observation),
                               "provider_reason": provider.last_reason, "motion_authorized": False})
                if index >= profile["track_policy"]["window"] - 1 and not observation.valid:
                    raise ValueError("Braked scene preflight lacks all-track supported observations")
                hold_startup_brake(adapter, client, stopped_speed)
            finally:
                recorded.archive(output / "frames", journal)
    finally:
        # Invalidate warmup generation; fresh warmup and fresh confirmation follow.
        backend.reset(episode_id=episode)
        recorded.phase = "operational"


def evaluation_gap(ego, target):
    """Evaluation only: project actor boxes along ego forward after the decision.

    Not a full swept-corridor metric and never fed to policy/governor/controller.
    """
    direction = ego.get_transform().get_forward_vector()

    def interval(actor):
        values = [v.x * direction.x + v.y * direction.y + v.z * direction.z
                  for v in actor.bounding_box.get_world_vertices(actor.get_transform())]
        return min(values), max(values)

    return interval(target)[0] - interval(ego)[1]


def choose_supported_target_pose(api, points, ego, target, rig, governor, max_depth_m):
    """Setup/evaluation geometry only; never supplied to policy or control.

    Choose the first metre-spaced route point leaving the full 4 m/s envelope
    and placing the entire target box inside the reviewed axial-depth support.
    """
    transform = ego.get_transform()
    direction = transform.get_forward_vector()

    def project(vertex):
        return vertex.x * direction.x + vertex.y * direction.y + vertex.z * direction.z

    ego_front = max(project(v) for v in ego.bounding_box.get_world_vertices(transform))
    camera_origin = project(transform.location) + rig.x_actor_m
    required_gap = governor.stop_margin_m + stopping_distance(
        governor.cruise_mps, governor.deceleration_mps2, governor.response_budget_s
    )
    for distance, point in enumerate(points[:int(SCOPE["max_target_actor_distance_m"])], 1):
        t = point.transform
        pose = api.Transform(api.Location(t.location.x, t.location.y, t.location.z + 0.05),
                             t.rotation)
        depths = [project(v) - camera_origin
                  for v in target.bounding_box.get_world_vertices(pose)]
        gap = min(depths) + camera_origin - ego_front
        if gap >= required_gap and 0 < min(depths) <= max(depths) <= max_depth_m:
            return pose, dict(actor_distance_m=distance, setup_gap_m=gap,
                              required_gap_m=required_gap, near_axial_m=min(depths),
                              far_axial_m=max(depths), evaluation_only=True)
    raise ValueError("No initial target placement satisfies unchanged gap/depth bounds")


def hold_startup_brake(adapter, client, stopped_speed_mps):
    """Acknowledge full brake and verify actual control/stationarity before warm-up."""
    adapter.apply(ControlCommand(0, 0, 1), client=client)
    control = adapter.vehicle.get_control()
    speed = adapter.state().speed_mps
    if control.throttle != 0 or control.brake != 1 or abs(speed) > stopped_speed_mps:
        raise RuntimeError("Pre-operational warm-up requires a stopped, fully braked ego")
    return dict(throttle=control.throttle, brake=control.brake, speed_mps=speed)


def check_approach_state(state, origin):
    """Keep the sensor-point provider inside its bounded navigation scope."""
    angle = state.yaw_rad - origin.yaw_rad
    x, y = state.x_m - origin.x_m, state.y_m - origin.y_m
    lateral = abs(-math.sin(origin.yaw_rad) * x + math.cos(origin.yaw_rad) * y)
    if (abs(math.atan2(math.sin(angle), math.cos(angle)))
            > math.radians(SCOPE["max_heading_error_deg"])
            or lateral > SCOPE["max_lateral_deviation_m"]):
        raise ValueError("Ego left bounded straight-approach scope")


def run_live(root, baseline_path, baseline, output, report, *, host, port, fault):
    # All simulator/model imports and connection attempts follow admission.
    import carla

    from perception.object_detection import ObjectDetector
    from perception.recorded_detector import verify_local_asset
    from perception.types import PerceptionConfig

    profile = baseline["baseline_threshold_freeze"]
    calibration = json.loads((root / "docs/evidence/BL-D-06/sources/depth-calibration.json").read_text())
    rig = CameraRig(**profile["camera_rig"])
    if (calibration["status"] != "MEASURED_PASS" or calibration["convention"] != "axial"
            or rig != CameraRig(**calibration["rig"])):
        raise ValueError("Measured depth convention/rig required")
    model = json.loads((root / "configs/models.yaml").read_text())["models"][0]
    asset = verify_local_asset(root / model["path"], profile["detector"]["model_sha256"])
    config = PerceptionConfig(
        model_name=str(asset), confidence_threshold=profile["detector"]["confidence"],
        image_size=profile["detector"]["image_size"],
        allowed_classes=tuple(profile["detector"]["allowed_classes"]),
        tracker_config=profile["detector"]["tracker"],
    )
    client = carla.Client(host, port)
    client.set_timeout(10.0)
    world = client.get_world()
    map_ = world.get_map()
    map_hash = hashlib.sha256(map_.to_opendrive().replace("\r\n", "\n").encode()).hexdigest()
    if (client.get_server_version() != SCOPE["server"]
            or client.get_client_version() != SCOPE["server"]
            or map_.name.split("/")[-1] != SCOPE["map"]
            or map_hash != calibration["opendrive_sha256"]):
        raise ValueError("Client/server/map differs from measured environment")
    if any(a.type_id.startswith(("vehicle.", "walker.", "sensor.")) for a in world.get_actors()):
        raise RuntimeError("Empty world and exclusive tick ownership required")
    before_ids = {a.id for a in world.get_actors()}
    before_settings = _settings_record(world.get_settings())
    report.update(server=client.get_server_version(), client=client.get_client_version(),
                  map=map_.name, opendrive_sha256=map_hash, weather=str(world.get_weather()),
                  versions={n: importlib.metadata.version(n)
                            for n in ("numpy", "ultralytics", "torch", "lap")})
    terminal_client = carla.Client(host, port)
    terminal_client.set_timeout(profile["response_composition"]["post_decision_delivery_reserve_s"])
    backend = None
    owner = SynchronousWorldSession(
        client, WorldTiming(fixed_delta_seconds=profile["fixed_delta_seconds"]),
        ownership_key=f"{host}:{port}",
    )
    try:
        backend = ObjectDetector(config)
        # Explicit close below records cleanup failures instead of losing them
        # as notes on an earlier exception from a context manager.
        owner.open()
        settings = world.get_settings()
        settings.no_rendering_mode = False
        world.apply_settings(settings)
        spawn, points, waypoints, route_hash, site = frozen_route_scene(
            carla, map_, root, baseline)
        report["frozen_route_site"] = site
        blueprint = world.get_blueprint_library().find("vehicle.tesla.model3")
        ego = owner.try_spawn(blueprint, spawn)
        if ego is None:
            raise RuntimeError("Ego spawn failed")
        ego.apply_control(carla.VehicleControl(brake=1))
        for _ in range(SCOPE["settle_ticks"]):
            owner.tick()
        adapter = FixedVehicleAdapter(ego, baseline["controller"]["max_steering_angle_rad"])
        position = points[int(SCOPE["max_target_actor_distance_m"]) - 1].transform
        target_pose = carla.Transform(
            carla.Location(position.location.x, position.location.y, position.location.z + 0.05),
            position.rotation,
        )
        target = owner.try_spawn(blueprint, target_pose)
        if target is None:
            raise RuntimeError("Obstacle spawn failed")
        target.set_simulate_physics(False)
        governor_config = frozen_governor_config(baseline_path)
        start_pose, placement = choose_supported_target_pose(
            carla, points, ego, target, rig, governor_config, profile["depth_policy"]["max_depth_m"]
        )
        target.set_transform(start_pose)
        report["startup_placement"] = placement  # Evaluation/setup only.
        origin = adapter.state()
        check_approach_state(origin, VehicleState(
            origin.x_m, origin.y_m, -math.radians(points[0].transform.rotation.yaw), 0))
        route = [asdict(p) for p in waypoints]
        front = ego.bounding_box.location.x + ego.bounding_box.extent.x + adapter.geometry.rear_axle_offset_m
        depth_policy = DepthPolicy(**profile["depth_policy"])
        provider = RecordedSurfaceProvider(front_from_rear_m=front, depth_policy=depth_policy)
        controller = RouteController(ControllerConfig(**baseline["controller"]), waypoints,
                                     route_hash, dt_s=profile["fixed_delta_seconds"])
        policy = TrackedGovernancePolicy(
            TrackDepthFilter(source_id="front-rgbd", model_version=model["sha256"],
                             policy=TrackPolicy(**profile["track_policy"]), depth_policy=depth_policy),
            SpeedGovernor(governor_config),
            provider, controller, dt_s=profile["fixed_delta_seconds"],
        )
        report.update(route=route, route_sha256=route_hash, front_from_rear_m=front,
                      ego_geometry=asdict(adapter.geometry), fault=fault,
                      ego_actor_id=ego.id, obstacle_actor_id=target.id,
                      obstacle_removal_enabled=False)
        episode = "issue41-" + str(uuid.uuid4())
        with RGBDCapture(owner, ego, episode, rig=rig) as capture:
            recorded = RecordedCapture(capture, fault)
            journal = CycleJournal(output / "cycles.jsonl", provenance=report.copy())
            loop = None
            try:
                loop = create_baseline_rgbd_loop(
                    owner, recorded, adapter, backend, policy, baseline_path=baseline_path,
                    source_id="front-rgbd", model_version=model["sha256"],
                    established_depth_convention="axial", capture_timeout_s=0.5,
                    episode_id=episode, graph=LaneGraph((), ()), journal=journal,
                    pre_operational_warmup=True,
                )
                original_pose = loop.ego_pose

                def checked_pose():
                    pose = original_pose()
                    check_approach_state(pose.state, origin)
                    return pose

                loop.ego_pose = checked_pose
                report["calibration"] = asdict(loop.calibration)
                stopped_speed = json.loads((root / "configs/acceptance.json").read_text())[
                    "stopped_speed_mps"
                ]
                recorded.phase = "warmup"
                try:
                    loop.warm_up_backend(
                        calls=SCOPE["pre_operational_tracking_calls"],
                        hold_brake=lambda: hold_startup_brake(adapter, client, stopped_speed),
                        archive_source=lambda: recorded.archive(output / "frames", journal),
                    )
                finally:
                    recorded.phase = "operational"
                preflight_profile = dict(profile, preflight_stopped_duration_s=
                    json.loads((root / "configs/acceptance.json").read_text())["stopped_duration_s"])
                preflight_scene(loop, recorded, backend, provider, preflight_profile, model["sha256"],
                                stopped_speed, adapter, client, output, journal, episode)
                recorded.phase = "warmup"
                try:
                    loop.warm_up_backend(
                        calls=SCOPE["pre_operational_tracking_calls"],
                        hold_brake=lambda: hold_startup_brake(adapter, client, stopped_speed),
                        archive_source=lambda: recorded.archive(output / "frames", journal),
                    )
                finally:
                    recorded.phase = "operational"
                report["warmup_completed"] = loop.warmup_ready
                report["cycles"] = 0
                report["positive_command_cycles"] = 0
                report["moving_observation_cycles"] = 0
                for _ in range(math.ceil(SCOPE["max_sim_seconds"] / policy.dt_s)):
                    provider.last_batch = provider.last_tracks = provider.last_observation = None
                    try:
                        result = loop.step()
                    except Exception:
                        acknowledge_terminal_brake(adapter, terminal_client, journal, report)
                        # Cycle has already requested braking; preserve the
                        # withheld real source too, then propagate the failure.
                        recorded.archive(output / "frames", journal)
                        raise
                    report["cycles"] += 1
                    report["positive_command_cycles"] += result.packet.command.throttle > 0
                    report["moving_observation_cycles"] += recorded.input.ego.state.speed_mps > 0.1
                    recorded.archive(output / "frames", journal)
                    journal.write({
                        "event": "evaluation_after_dispatch", "frame_id": result.packet.source_frame_id,
                        "speed_mps": adapter.state().speed_mps,
                        "projected_box_gap_m": evaluation_gap(ego, target),
                        "target_mps": policy.last_target_mps,
                        "policy_observation_valid": policy.observation_valid,
                        "provider_reason": provider.last_reason,
                        "tracks": getattr(policy, "track_diagnostics", []),
                        "perception_batch": provider.last_batch,
                        "track_batch": provider.last_tracks,
                        "surface_observation": provider.last_observation,
                    })
                report["status"] = "EVIDENCE_COLLECTED_REVIEW_REQUIRED"
            finally:
                report["fault_injected"] = recorded.injected
                report["watchdog_at_close"] = loop.watchdog.status() if loop is not None else None
                # Stay braked and sample the real moving ego after the last
                # control decision/fault. These samples are evaluation only.
                try:
                    if loop is not None:
                        loop.close()
                    else:
                        adapter.stop()
                        journal.close()
                finally:
                    samples = []
                    report["post_run_braking_samples"] = samples
                    for _ in range(SCOPE["post_fault_brake_ticks"]):
                        adapter.stop()
                        frame = owner.tick()
                        samples.append({"frame_id": frame, "speed_mps": adapter.state().speed_mps,
                                        "monotonic_s": time.monotonic(),
                                        "sim_time_s": world.get_snapshot().timestamp.elapsed_seconds,
                                        "projected_box_gap_m": evaluation_gap(ego, target)})
    finally:
        cleanup_errors = []
        for cleanup in (owner.close, backend.close if backend is not None else lambda: None):
            try:
                cleanup()
            except Exception as error:
                cleanup_errors.append(f"{type(error).__name__}: {error}")
        try:
            report["settings_restored"] = _settings_record(world.get_settings()) == before_settings
            report["no_actor_leaks"] = {a.id for a in world.get_actors()} == before_ids
        except Exception as error:
            cleanup_errors.append(str(error))
        report["cleanup_errors"] = cleanup_errors
        if cleanup_errors or not report.get("settings_restored") or not report.get("no_actor_leaks"):
            raise RuntimeError("World cleanup verification failed")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--execute", action="store_true", help="Connect and drive only after admission")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--fault", choices=FAULTS, default="none")
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535:
        parser.error("Invalid port")
    root = Path(__file__).resolve().parents[2]
    baseline_path = root / "configs/mission_baseline.json"
    baseline, report = admission(root, baseline_path)
    args.output.mkdir(parents=True, exist_ok=False)
    report.update(command=sys.argv if argv is None else list(argv), execute=args.execute,
                  host=args.host, port=args.port, requested_fault=args.fault,
                  physical_stop_verified=False, python=sys.version)
    try:
        if report["status"] == "BLOCKED":
            return 2
        if not args.execute:
            return 0
        for name in report["source_hashes"]:
            dest = args.output / "source" / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(root / name, dest)
        shutil.copyfile(baseline_path, args.output / "mission_baseline.json")
        (args.output / "frames").mkdir()
        report["status"] = "INCOMPLETE"
        run_live(root, baseline_path, baseline, args.output, report,
                 host=args.host, port=args.port, fault=args.fault)
        return 0
    except BaseException as error:
        report.update(status="INCOMPLETE", error=f"{type(error).__name__}: {error}",
                      error_notes=getattr(error, "__notes__", []))
        if isinstance(error, KeyboardInterrupt):
            return 130
        return 1
    finally:
        (args.output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        print(report["status"])
        for reason in report.get("reasons", []):
            print(reason)


if __name__ == "__main__":
    raise SystemExit(main())
