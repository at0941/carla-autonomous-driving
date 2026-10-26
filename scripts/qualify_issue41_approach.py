"""Braked sensor-only route survey; cannot emit operational control packets.

Diagnostic qualification is not physical-stop acceptance or admission. The
unchanged production admission must pass before any CARLA connection.
"""

# ruff: noqa: TID251 -- deliberately CARLA-facing diagnostic entry point
import argparse
import hashlib
import json
import math
import shutil
import time
import uuid
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from autonomy.baseline_operation import frozen_governor_config
from autonomy.interfaces import EgoPose
from autonomy.surface_provider import TrackedSurfaceProvider
from carla_adapter.first_stop_runner import (
    SCOPE,
    checked_straight,
    choose_supported_target_pose,
    hold_startup_brake,
    source_fingerprint,
)
from carla_adapter.scenario_world import route_z
from carla_adapter.sensors import CameraRig, RGBDCapture
from carla_adapter.vehicle import FixedVehicleAdapter
from carla_adapter.world import SynchronousWorldSession, WorldTiming, _settings_record
from geometry.camera import CameraIntrinsics
from navigation_control.path import ReferencePath
from navigation_control.types import Waypoint
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.tracking import TrackDepthFilter, TrackPolicy
from perception.frame_detector import FrameDetector


def sample_distances(initial_gap_m, minimum_margin_m, cruise_mps, dt_s):
    """Cover through the lower allowed stop region; at most one 4 m/s tick apart."""
    step = cruise_mps * dt_s
    end = initial_gap_m - minimum_margin_m
    if not all(math.isfinite(x) for x in (step, end)) or step <= 0 or end < 0:
        raise ValueError("Invalid qualification extent")
    result = [i * step for i in range(math.ceil(end / step))]
    if not result or result[-1] != end:
        result.append(end)
    return result


def require_support(observation, *, pose_index, sample_index, confirmation_window):
    # Initial confirmation is allowed once only, never at a later pose.
    if (pose_index > 0 or sample_index >= confirmation_window - 1) and not observation.valid:
        raise ValueError("Approach contains unsupported/unconfirmed all-track observation")


def route_pose(api, route, path, s):
    if not math.isfinite(s) or not 0 <= s < path.length_m - 1:
        raise ValueError("Pose outside route")
    a, b = path.point_at(s), path.point_at(s + 1)
    yaw = math.atan2(b.y_m - a.y_m, b.x_m - a.x_m)
    spawn, first = route["spawn_pose"], path.points[0]
    offset = math.hypot(spawn["x_m"] - first.x_m, spawn["y_m"] - first.y_m)
    z = route_z(route["points_xyz_m"], path, s)
    return api.Transform(
        api.Location(
            a.x_m + offset * math.cos(yaw), -(a.y_m + offset * math.sin(yaw)), z + spawn["z_m"]
        ),
        api.Rotation(yaw=-math.degrees(yaw)),
    )


def qualify(root, baseline, governor, route, path, start, output, host, port):
    import carla

    from perception.object_detection import ObjectDetector
    from perception.recorded_detector import verify_local_asset
    from perception.types import PerceptionConfig

    output.mkdir(parents=True, exist_ok=False)
    report = {
        "route_s_m": start,
        "status": "INCOMPLETE",
        "qualification_only": True,
        "acceptance": False,
        "motion_authorized": False,
        "poses": [],
        "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "baseline_sha256": hashlib.sha256(
            (root / "configs/mission_baseline.json").read_bytes()
        ).hexdigest(),
    }
    profile = baseline["baseline_threshold_freeze"]
    rig = CameraRig(**profile["camera_rig"])
    calibration_evidence = json.loads(
        (root / "docs/evidence/BL-D-06/sources/depth-calibration.json").read_text()
    )
    if (
        rig != CameraRig(**calibration_evidence["rig"])
        or calibration_evidence["convention"] != "axial"
    ):
        raise ValueError("Measured aligned axial rig required")
    model = json.loads((root / "configs/models.yaml").read_text())["models"][0]
    asset = verify_local_asset(root / model["path"], profile["detector"]["model_sha256"])
    client = carla.Client(host, port)
    client.set_timeout(5.0)
    owner = None
    backend = None
    before = None
    before_ids = None
    try:
        world = client.get_world()
        map_ = world.get_map()
        map_hash = hashlib.sha256(map_.to_opendrive().replace("\r\n", "\n").encode()).hexdigest()
        if (
            client.get_client_version() != SCOPE["server"]
            or client.get_server_version() != SCOPE["server"]
            or map_.name.split("/")[-1] != SCOPE["map"]
            or map_hash != calibration_evidence["opendrive_sha256"]
        ):
            raise ValueError("Server/client/map mismatch")
        if any(
            a.type_id.startswith(("vehicle.", "walker.", "sensor.")) for a in world.get_actors()
        ):
            raise ValueError("Empty world and exclusive tick ownership required")
        before_ids = {a.id for a in world.get_actors()}
        before = _settings_record(world.get_settings())
        pose = route_pose(carla, route, path, start)
        lane = map_.get_waypoint(pose.location, project_to_road=False)
        if lane is None or lane.lane_type != carla.LaneType.Driving:
            raise ValueError("No native driving lane")
        points = checked_straight(map_, pose)
        for i, point in enumerate(points, 1):
            expected = route_pose(carla, route, path, start + i)
            if (
                math.hypot(
                    point.transform.location.x - expected.location.x,
                    point.transform.location.y - expected.location.y,
                )
                > SCOPE["max_lateral_deviation_m"]
            ):
                raise ValueError("Straight site diverges from unchanged frozen route")
        report.update(
            road_id=lane.road_id,
            lane_id=lane.lane_id,
            map=map_.name,
            client=client.get_client_version(),
            server=client.get_server_version(),
            opendrive_sha256=map_hash,
        )
        owner = SynchronousWorldSession(
            client,
            WorldTiming(fixed_delta_seconds=profile["fixed_delta_seconds"]),
            ownership_key=f"{host}:{port}",
        )
        owner.open()
        settings = world.get_settings()
        settings.no_rendering_mode = False
        world.apply_settings(settings)
        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        ego = owner.try_spawn(bp, pose)
        if ego is None:
            raise RuntimeError("Ego spawn failed")
        ego.apply_control(carla.VehicleControl(brake=1))
        for _ in range(SCOPE["settle_ticks"]):
            owner.tick()
        adapter = FixedVehicleAdapter(ego, baseline["controller"]["max_steering_angle_rad"])
        settled_z = ego.get_transform().location.z - route_z(route["points_xyz_m"], path, start)
        target_pose = points[-1].transform
        target = owner.try_spawn(
            bp,
            carla.Transform(
                carla.Location(
                    target_pose.location.x, target_pose.location.y, target_pose.location.z + 0.05
                ),
                target_pose.rotation,
            ),
        )
        if target is None:
            raise RuntimeError("Target spawn failed")
        target.set_simulate_physics(False)
        target_pose, placement = choose_supported_target_pose(
            carla, points, ego, target, rig, governor, profile["depth_policy"]["max_depth_m"]
        )
        target.set_transform(target_pose)
        report.update(
            startup_placement=placement,
            target_transform={
                "x": target_pose.location.x,
                "y": target_pose.location.y,
                "z": target_pose.location.z,
                "yaw": target_pose.rotation.yaw,
            },
        )
        backend = ObjectDetector(
            PerceptionConfig(
                model_name=str(asset),
                confidence_threshold=profile["detector"]["confidence"],
                image_size=profile["detector"]["image_size"],
                allowed_classes=tuple(profile["detector"]["allowed_classes"]),
                tracker_config=profile["detector"]["tracker"],
            )
        )
        episode = "qualification-" + str(uuid.uuid4())
        backend.reset(episode_id=episode)
        detector = FrameDetector(backend, source_id="front-rgbd", model_version=model["sha256"])
        temporal = TrackDepthFilter(
            source_id="front-rgbd",
            model_version=model["sha256"],
            policy=TrackPolicy(**profile["track_policy"]),
            depth_policy=DepthPolicy(**profile["depth_policy"]),
        )
        temporal.reset(episode_id=episode)
        front = (
            ego.bounding_box.location.x
            + ego.bounding_box.extent.x
            + adapter.geometry.rear_axle_offset_m
        )
        provider = TrackedSurfaceProvider(
            front_from_rear_m=front, depth_policy=DepthPolicy(**profile["depth_policy"])
        )
        matrix = np.array(
            [
                [0, 0, 1, rig.x_actor_m + adapter.geometry.rear_axle_offset_m],
                [-1, 0, 0, 0],
                [0, -1, 0, rig.z_actor_m],
                [0, 0, 0, 1],
            ],
            dtype=float,
        )
        cal = CameraIntrinsics.from_horizontal_fov(
            rig.width, rig.height, math.radians(rig.fov_deg)
        ).calibration(matrix)
        acceptance = json.loads((root / "configs/acceptance.json").read_text())
        distances = sample_distances(
            placement["setup_gap_m"],
            acceptance["margin_min_m"],
            governor.cruise_mps,
            profile["fixed_delta_seconds"],
        )
        report.update(
            sample_distances_m=distances,
            calibration=asdict(cal),
            rig=asdict(rig),
            detector=profile["detector"],
            track_policy=profile["track_policy"],
            depth_policy=profile["depth_policy"],
        )
        frames = output / "frames"
        frames.mkdir()
        with (
            RGBDCapture(owner, ego, episode, rig=rig) as capture,
            (output / "samples.jsonl").open("x") as log,
        ):

            def observe(phase, pose_index, sample_index):
                brake = hold_startup_brake(adapter, client, acceptance["stopped_speed_mps"])
                started = time.monotonic()
                frame_id = owner.tick()
                raw = capture.capture(
                    frame_id, EgoPose(adapter.state(), ego.get_transform().location.z), 0.5
                )
                frame = raw.to_bundle(
                    cal, established_depth_convention="axial", capture_started_monotonic_s=started
                )
                files = {}
                for name, array in (("rgb", raw.rgb), ("decoded_depth", raw.decoded_depth_m)):
                    file = frames / f"{frame_id}-{name}.npy"
                    np.save(file, array, allow_pickle=False)
                    files[name] = {
                        "file": file.name,
                        "sha256": hashlib.sha256(file.read_bytes()).hexdigest(),
                    }
                row = {
                    "frame_id": frame_id,
                    "sim_time_s": frame.sim_time_s,
                    "phase": phase,
                    "pose_index": pose_index,
                    "sample_index": sample_index,
                    "ego": asdict(frame.ego),
                    "brake": brake,
                    "files": files,
                    "motion_authorized": False,
                }
                if phase == "warmup":
                    backend.track(frame.rgb)
                    row["outputs_discarded"] = True
                else:
                    batch = detector.track(frame)
                    tracks = temporal.update(frame, batch)
                    obs = provider(frame, batch, tracks)
                    row.update(
                        batch=asdict(batch),
                        tracks=asdict(tracks),
                        observation=asdict(obs),
                        reason=provider.last_reason,
                    )
                hold_startup_brake(adapter, client, acceptance["stopped_speed_mps"])
                row["source_age_at_completion_s"] = time.monotonic() - started
                log.write(json.dumps(row, sort_keys=True, allow_nan=False) + "\n")
                log.flush()
                return row

            for i in range(SCOPE["pre_operational_tracking_calls"]):
                observe("warmup", 0, i)
            backend.reset(episode_id=episode)
            for index, distance in enumerate(distances):
                if index:
                    next_pose = route_pose(carla, route, path, start + distance)
                    next_pose.location.z = (
                        route_z(route["points_xyz_m"], path, start + distance) + settled_z
                    )
                    ego.apply_control(carla.VehicleControl(brake=1))
                    ego.set_transform(next_pose)
                    ego.set_target_velocity(carla.Vector3D())
                    ego.set_target_angular_velocity(carla.Vector3D())
                    owner.tick()
                    owner.tick()  # synchronize the new braked pose, below track expiry
                pose_record = {
                    "distance_m": distance,
                    "route_s_m": start + distance,
                    "status": "INCOMPLETE",
                }
                report["poses"].append(pose_record)
                samples = (
                    profile["track_policy"]["window"]
                    + math.ceil(acceptance["stopped_duration_s"] / profile["fixed_delta_seconds"])
                    if index == 0
                    else 1
                )
                for sample in range(samples):
                    row = observe("qualification", index, sample)
                    pose_record.update(last_frame_id=row["frame_id"], last_reason=row["reason"])
                    require_support(
                        SimpleNamespace(**row["observation"]),
                        pose_index=index,
                        sample_index=sample,
                        confirmation_window=profile["track_policy"]["window"],
                    )
                pose_record["status"] = "SUPPORTED"
        report["status"] = "QUALIFIED_SAMPLED_APPROACH_NOT_ACCEPTANCE"
    except Exception as error:
        status = (
            "INFRASTRUCTURE_BLOCKED" if before is None and "time-out" in str(error) else "REJECTED"
        )
        report.update(status=status, reason=f"{type(error).__name__}: {error}")
    finally:
        errors = []
        for cleanup in (
            owner.close if owner else lambda: None,
            backend.close if backend else lambda: None,
        ):
            try:
                cleanup()
            except Exception as error:
                errors.append(str(error))
        if before is not None:
            try:
                report["settings_restored"] = _settings_record(world.get_settings()) == before
                report["no_actor_leaks"] = {a.id for a in world.get_actors()} == before_ids
            except Exception as error:
                errors.append(str(error))
            if not report.get("settings_restored") or not report.get("no_actor_leaks"):
                errors.append("World restoration/leak verification failed")
        if errors:
            report["status"] = "REJECTED"
            report["reason"] = "Cleanup failed; candidate cannot qualify"
        report["cleanup_errors"] = errors
        (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="172.28.176.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--route-s", type=float, nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535 or (
        args.route_s and any(not math.isfinite(s) or s < 0 for s in args.route_s)
    ):
        parser.error("Invalid port or route progress")
    root = Path(__file__).resolve().parents[1]
    governor = frozen_governor_config(root / "configs/mission_baseline.json")
    baseline = json.loads((root / "configs/mission_baseline.json").read_text())
    route = json.loads((root / "configs" / baseline["route_file"]).read_text())
    path = ReferencePath(Waypoint(x, y) for x, y, _ in route["points_xyz_m"])
    args.output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(__file__, args.output / "qualification-script.py")
    shutil.copyfile(root / "configs/mission_baseline.json", args.output / "mission_baseline.json")
    fingerprint, source_hashes = source_fingerprint(root)
    (args.output / "source-manifest.json").write_text(
        json.dumps({"runner_fingerprint": fingerprint, "source_hashes": source_hashes}, indent=2)
        + "\n"
    )
    candidates = (
        args.route_s
        if args.route_s is not None
        else range(math.floor(path.length_m - SCOPE["straight_length_m"]) + 1)
    )
    reports = []
    for index, s in enumerate(candidates):
        report = qualify(
            root,
            baseline,
            governor,
            route,
            path,
            float(s),
            args.output / f"candidate-{index:03d}",
            args.host,
            args.port,
        )
        reports.append(report)
        (args.output / "survey.json").write_text(
            json.dumps({"qualification_only": True, "candidates": reports}, indent=2) + "\n"
        )
        print(s, report["status"], report.get("reason", ""), flush=True)
        if report["status"].startswith("QUALIFIED"):
            return 0
        if report.get("cleanup_errors") or "time-out" in report.get("reason", ""):
            return 2
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
