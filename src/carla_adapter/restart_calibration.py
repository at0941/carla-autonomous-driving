"""Isolated physical RESUME command calibration; NOT an obstacle/resume runner.

Default invocation prints the experiment without importing/connecting to CARLA.
Execution is deferred while #40 lacks a supported regional free-space contract.
This task's agent must not execute it until that is the only missing prerequisite.
No perception CLEAR, #40 acceptance or adopted physical bound is fabricated.
"""

import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path

from autonomy.admission import load_admitted_baseline
from autonomy.baseline_operation import frozen_governor_config
from navigation_control import ControllerConfig, PathFollower, Waypoint
from navigation_control.types import ControlCommand
from planning.speed_governor import SpeedGovernor


def experiment():
    return dict(
        status="PREPARED_NOT_EXECUTED",
        server="0.9.16",
        map="Town10HD_Opt",
        vehicle="vehicle.tesla.model3",
        control_dt_s=0.05,
        sample_dt_s=[0.01, 0.05],
        seeds=[5308, 5309, 5310, 5311, 5312],
        hold_s=2.0,
        release_s=1.0,
        brake_s=2.0,
        command_path="Frozen SpeedGovernor -> canonical PathFollower -> FixedVehicleAdapter acknowledged apply",
        high_rate_caveat=".01s world tick is a dynamics variant; paired .05s production-tick trials are mandatory",
        repeat_seed_caveat="Repeat labels do not assert physics-engine stochastic seed coverage",
        no_obstacle_clearance_claim=True,
        adopted_physical_bound_mps2=None,
    )


def command_step(governor, follower, state):
    """Exact normal speed-ramp/PID mapping on a checked straight calibration pad.

    No fake visibility limit is supplied just to fit6.5m. This isolated actuator
    experiment does not create or bypass a production sensor-clearance decision.
    """
    target, emergency = governor.limit(speed_mps=state.speed_mps, dt_s=0.05)
    if emergency:
        raise RuntimeError("Unexpected calibration emergency")
    return target, follower.update(state, target, 0.05, completion_allowed=False).command


def collect(args):
    # Admission is checked before the lazy simulator import/connection.
    baseline = load_admitted_baseline(args.mission)
    config = frozen_governor_config(args.mission)
    import carla

    from carla_adapter.vehicle import FixedVehicleAdapter
    from carla_adapter.world import SynchronousWorldSession, WorldTiming, _settings_record
    from scripts.capture_lidar_sweeps import straight_site, validate_environment, verify_cleanup

    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client(args.host, args.port)
    client.set_timeout(15)
    world = client.get_world()
    map_ = world.get_map()
    validate_environment(client.get_client_version(), client.get_server_version(), map_.name)
    if world.get_settings().synchronous_mode or any(
        a.type_id.startswith(("vehicle.", "sensor.", "walker.")) for a in world.get_actors()
    ):
        raise RuntimeError("Exclusive empty asynchronous calibration world required")
    weather = world.get_weather()
    report = experiment()
    report.update(status="INCOMPLETE", trials=[], failures=[], carla_connected=True)
    try:
        for dt in (0.01, 0.05):
            for seed in experiment()["seeds"]:
                trial = dict(seed=seed, sample_dt_s=dt, rows=[], status="INCOMPLETE")
                report["trials"].append(trial)
                owned = []
                before = _settings_record(world.get_settings())
                try:
                    world.set_weather(carla.WeatherParameters.ClearNoon)
                    _, spawn, _ = straight_site(map_, args.site)
                    with SynchronousWorldSession(
                        client,
                        WorldTiming(fixed_delta_seconds=dt),
                        ownership_key=f"{args.host}:{args.port}",
                    ) as owner:
                        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
                        bp.set_attribute("role_name", f"resume-calibration-{seed}")
                        vehicle = owner.try_spawn(bp, spawn)
                        if vehicle is None:
                            raise RuntimeError("Spawn failed")
                        owned.append(vehicle.id)
                        adapter = FixedVehicleAdapter(vehicle)
                        adapter.stop()
                        for _ in range(round(2.0 / dt)):
                            owner.tick()
                        initial = adapter.state()
                        if initial.speed_mps > 0.1:
                            raise RuntimeError("Initial state is not stopped")
                        follower = PathFollower(ControllerConfig(**baseline["controller"]))
                        follower.set_path(
                            [
                                Waypoint(
                                    initial.x_m + i * math.cos(initial.yaw_rad),
                                    initial.y_m + i * math.sin(initial.yaw_rad),
                                )
                                for i in (0.0, 30.0, 60.0)
                            ]
                        )
                        governor = SpeedGovernor(config)
                        # Match normal HOLD's reset of longitudinal integral.
                        for _ in range(5):
                            follower.update(adapter.state(), 0.0, 0.05, completion_allowed=False)
                        collisions = []
                        sensor = world.try_spawn_actor(
                            world.get_blueprint_library().find("sensor.other.collision"),
                            carla.Transform(),
                            attach_to=vehicle,
                        )
                        if sensor is None:
                            raise RuntimeError("Collision sensor spawn failed")
                        owner._actors.append(
                            sensor
                        )  # same owned-sensor registration as canonical capture
                        owned.append(sensor.id)
                        sensor.listen(lambda event: collisions.append(event.frame))
                        start = world.get_snapshot().timestamp.elapsed_seconds
                        target = 0.0
                        command = ControlCommand(0.0, 0.0, 1.0)
                        for tick in range(round(3.0 / dt)):
                            state = adapter.state()
                            snap = world.get_snapshot()
                            elapsed = snap.timestamp.elapsed_seconds - start
                            if collisions:
                                raise RuntimeError("Collision retained as failed trial")
                            distance = math.hypot(state.x_m - initial.x_m, state.y_m - initial.y_m)
                            if distance > 8.0 or abs(state.yaw_rad - initial.yaw_rad) > 0.1:
                                raise RuntimeError("Calibration pad bounds exceeded")
                            if tick < round(1.0 / dt) and tick % round(0.05 / dt) == 0:
                                target, command = command_step(governor, follower, state)
                                adapter.apply(command, client=client)
                            elif tick >= round(1.0 / dt):
                                target = 0.0
                                command = ControlCommand(0.0, 0.0, 1.0)
                                adapter.apply(command, client=client)
                            acceleration = vehicle.get_acceleration()
                            yaw = math.radians(vehicle.get_transform().rotation.yaw)
                            row = dict(
                                frame_id=snap.frame,
                                sim_time_s=snap.timestamp.elapsed_seconds,
                                elapsed_s=elapsed,
                                phase="release" if tick < round(1.0 / dt) else "brake",
                                speed_mps=state.speed_mps,
                                actual_longitudinal_acceleration_mps2=acceleration.x * math.cos(yaw)
                                + acceleration.y * math.sin(yaw),
                                target_mps=target,
                                command=asdict(command),
                                distance_m=distance,
                            )
                            trial["rows"].append(row)
                            with (output / f"dt-{dt}-seed-{seed}.jsonl").open("a") as stream:
                                stream.write(json.dumps(row) + "\n")
                            owner.tick()
                        adapter.stop()
                        sensor.stop()
                        if adapter.state().speed_mps > 0.1:
                            raise RuntimeError("Calibration did not stop within brake interval")
                        trial["status"] = "MEASURED_NOT_BOUND_ADOPTED"
                except Exception as error:
                    trial["status"] = "FAIL"
                    trial["error"] = f"{type(error).__name__}: {error}"
                    report["failures"].append(dict(seed=seed, dt_s=dt, error=trial["error"]))
                finally:
                    trial["cleanup"] = verify_cleanup(world, owned, before)
                    if (
                        trial["cleanup"]["leaked_owned_ids"]
                        or not trial["cleanup"]["settings_restored"]
                    ):
                        raise RuntimeError("Cleanup failed; no further trials")
                    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        observed = [
            r["actual_longitudinal_acceleration_mps2"] for t in report["trials"] for r in t["rows"]
        ]
        report["maximum_observed_acceleration_mps2"] = max(observed) if observed else None
        report["status"] = (
            "MEASURED_REQUIRES_ENGINEERING_REVIEW" if not report["failures"] else "FAIL"
        )
    finally:
        world.set_weather(weather)
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--mission", type=Path, default=Path("configs/mission_baseline.json"))
    parser.add_argument("--host", default="172.28.176.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--site", type=int, default=22)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    if not args.execute:
        print(json.dumps(experiment(), indent=2))
        return 0
    if args.output is None:
        parser.error("--execute needs a new --output directory")
    report = collect(args)
    print(report["status"])
    return 0 if report["status"] == "MEASURED_REQUIRES_ENGINEERING_REVIEW" else 1


if __name__ == "__main__":
    raise SystemExit(main())
