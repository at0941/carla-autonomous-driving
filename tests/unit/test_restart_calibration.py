"""Calibration recipe dry-run and exact canonical governor/PID mapping only."""

import builtins
import json
from pathlib import Path

import pytest

from carla_adapter.restart_calibration import command_step, experiment, main
from navigation_control import ControllerConfig, PathFollower, VehicleState, Waypoint
from planning.speed_governor import GovernorConfig, SpeedGovernor
from scripts.audit_issue40_acceleration import analyse_csv


def test_default_recipe_never_imports_or_connects_carla(monkeypatch, capsys):
    original = builtins.__import__

    def guarded(name, *args, **kwargs):
        if name == "carla":
            raise AssertionError("Plan must not load CARLA")
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", guarded)
    assert main([]) == 0
    plan = json.loads(capsys.readouterr().out)
    assert plan["status"] == "PREPARED_NOT_EXECUTED"
    assert plan["adopted_physical_bound_mps2"] is None
    assert plan["sample_dt_s"] == [0.01, 0.05] and len(plan["seeds"]) == 5


def test_release_uses_frozen_governor_and_controller_without_artificial_crawl_cap():
    document = json.loads(
        (Path(__file__).resolve().parents[2] / "configs/mission_baseline.json").read_text()
    )
    follower = PathFollower(ControllerConfig(**document["controller"]))
    follower.set_path([Waypoint(0, 0), Waypoint(30, 0), Waypoint(60, 0)])
    state = VehicleState(0, 0, 0, 0)
    follower.update(state, 0, 0.05, completion_allowed=False)
    governor = SpeedGovernor(
        GovernorConfig(4.0, 1.497566177392398, 1.5, 0.9500000052154064, 6.0, 1.0, 2.0)
    )
    target, command = command_step(governor, follower, state)
    assert target == pytest.approx(0.05) and command.throttle == pytest.approx(0.0252)
    next_target, _ = command_step(governor, follower, state)
    assert next_target == pytest.approx(0.1)
    assert experiment()["no_obstacle_clearance_claim"]


def test_acceleration_audit_preserves_extremes_and_excludes_cross_trial_reset():
    data = b"trial,sim_time_s,speed_mps,throttle,brake\n1,1,0,1,0\n1,1.05,1,0,0\n2,1.1,100,0,0\n2,1.15,100,0,0\n"
    result = analyse_csv(data, "explicit synthetic CSV test")
    assert result["maximum"]["interval_mean_acceleration_mps2"] == pytest.approx(20.0)
    assert result["maximum"]["preceding_throttle"] == "1"
    assert not result["instantaneous_upper_bound_established"]


def test_prepared_collector_runs_all_pairs_with_fake_world_and_retains_no_adopted_bound(
    tmp_path, monkeypatch
):
    import sys
    from types import SimpleNamespace as NS

    from carla_adapter import restart_calibration as module
    from carla_adapter import vehicle as vehicle_module
    from carla_adapter import world as world_module
    from scripts import capture_lidar_sweeps as helpers

    baseline = json.loads(
        (Path(__file__).resolve().parents[2] / "configs/mission_baseline.json").read_text()
    )
    monkeypatch.setattr(module, "load_admitted_baseline", lambda path: baseline)
    monkeypatch.setattr(
        module,
        "frozen_governor_config",
        lambda path: GovernorConfig(4.0, 1.497566177392398, 1.5, 0.9500000052154064, 6.0, 1.0, 2.0),
    )

    class Actor:
        sequence = 0

        def __init__(self, kind):
            Actor.sequence += 1
            self.id = Actor.sequence
            self.type_id = kind

        def get_acceleration(self):
            return NS(x=0.0, y=0.0, z=0.0)

        def get_transform(self):
            return NS(rotation=NS(yaw=0.0))

        def listen(self, callback):
            pass

        def stop(self):
            pass

    class BP:
        def __init__(self, name):
            self.id = name

        def set_attribute(self, *args):
            pass

    class World:
        time = 0.0
        frame = 0
        dt = 0.05

        def __init__(self):
            self.actors = []
            self.weather = object()

        def get_map(self):
            return NS(name="Carla/Maps/Town10HD_Opt")

        def get_settings(self):
            return NS(synchronous_mode=False)

        def get_actors(self):
            return self.actors

        def get_weather(self):
            return self.weather

        def set_weather(self, value):
            self.weather = value

        def get_blueprint_library(self):
            return NS(find=lambda name: BP(name))

        def get_snapshot(self):
            return NS(frame=self.frame, timestamp=NS(elapsed_seconds=self.time))

        def try_spawn_actor(self, bp, transform, attach_to=None):
            actor = Actor(bp.id)
            self.actors.append(actor)
            return actor

    world = World()
    old_weather = world.weather

    class Owner:
        def __init__(self, client, timing, ownership_key):
            self.world = world
            world.dt = timing.fixed_delta_seconds
            self._actors = []

        def __enter__(self):
            return self

        def __exit__(self, *args):
            world.actors = []

        def try_spawn(self, bp, transform):
            actor = world.try_spawn_actor(bp, transform)
            self._actors.append(actor)
            return actor

        def tick(self):
            world.frame += 1
            world.time += world.dt

    class Adapter:
        def __init__(self, vehicle):
            self.vehicle = vehicle

        def state(self):
            return VehicleState(0.0, 0.0, 0.0, 0.0)

        def stop(self):
            pass

        def apply(self, command, client=None):
            pass

    client = NS(
        get_world=lambda: world,
        get_client_version=lambda: "0.9.16",
        get_server_version=lambda: "0.9.16",
        set_timeout=lambda value: None,
    )
    fake = NS(
        Client=lambda *args: client,
        WeatherParameters=NS(ClearNoon=object()),
        Transform=lambda: object(),
    )
    monkeypatch.setitem(sys.modules, "carla", fake)
    monkeypatch.setattr(vehicle_module, "FixedVehicleAdapter", Adapter)
    monkeypatch.setattr(world_module, "SynchronousWorldSession", Owner)
    monkeypatch.setattr(world_module, "_settings_record", lambda settings: {"sync": False})
    monkeypatch.setattr(helpers, "straight_site", lambda *args: (22, object(), None))
    monkeypatch.setattr(
        helpers, "verify_cleanup", lambda *args: {"leaked_owned_ids": [], "settings_restored": True}
    )
    report = module.collect(
        NS(
            mission=Path("unused"),
            output=tmp_path / "synthetic-only",
            host="fake",
            port=2000,
            site=22,
        )
    )
    assert len(report["trials"]) == 10 and not report["failures"]
    assert report["adopted_physical_bound_mps2"] is None
    assert all(t["rows"][0]["target_mps"] == pytest.approx(0.05) for t in report["trials"])
    assert world.weather is old_weather and not world.actors
