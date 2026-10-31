"""Recovered setup/fault changes must not authorize motion or bypass validity."""
# ruff: noqa: TID251 -- CARLA adapter tests with simulator-free fakes
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from carla_adapter import first_stop_runner as runner
from navigation_control.path import ReferencePath
from navigation_control.types import Waypoint


@dataclass
class Observation:
    valid: bool = True


def test_terminal_ack_is_full_brake_and_failure_is_explicit():
    rows = []
    commands = []
    client = object()
    def apply(command, **kwargs):
        commands.append(command)
        assert kwargs["client"] is client
    report = {}
    result = runner.acknowledge_terminal_brake(NS(apply=apply), client,
                                              NS(write=rows.append), report)
    assert result["acknowledged"]
    assert commands[0].throttle == 0 and commands[0].brake == 1
    assert rows == [result] and report["terminal_brake"] == result
    def fail(*args, **kwargs):
        raise TimeoutError("bounded RPC expired")
    result = runner.acknowledge_terminal_brake(NS(apply=fail), client,
                                              NS(write=rows.append), report)
    assert not result["acknowledged"] and "TimeoutError" in result["error"]


@pytest.mark.parametrize("valid", [True, False])
def test_preflight_discards_all_outputs_and_resets_even_on_invalidity(monkeypatch, tmp_path, valid):
    events, archives, resets, brakes = [], [], [], []
    batch = Observation()
    backend = NS(reset=lambda **kw: resets.append(kw))
    monkeypatch.setattr(runner, "FrameDetector", lambda *a, **kw: NS(track=lambda f: batch))
    monkeypatch.setattr(runner, "TrackDepthFilter", lambda **kw: NS(
        reset=lambda **kw: None, update=lambda f, b: Observation()))
    monkeypatch.setattr(runner, "hold_startup_brake", lambda *a: brakes.append(True))
    frames = iter(range(100, 130))
    loop = NS(_capture=lambda **kw: NS(frame_id=next(frames)))
    recorded = NS(phase="warmup", archive=lambda *a: archives.append(True))
    class Provider:
        last_reason = "bounded_surface_only" if valid else "invalid_current_depth"
        def __call__(self, *args):
            return Observation(valid)
    profile = {"track_policy": {"hits": 2, "window": 3, "expiry_s": .5,
                                "distance_samples": 5},
               "depth_policy": {}, "fixed_delta_seconds": .05,
               "preflight_stopped_duration_s": 1.0}
    def run():
        runner.preflight_scene(loop, recorded, backend, Provider(), profile, "model", .1,
                               object(), object(), tmp_path, NS(write=events.append), "episode")
    if valid:
        run()
        assert len(events) == len(archives) == 23
    else:
        with pytest.raises(ValueError, match="all-track"):
            run()
        assert len(events) == len(archives) == 3
    assert all(not e["motion_authorized"] for e in events)
    assert resets == [{"episode_id": "episode"}]
    assert recorded.phase == "operational" and brakes


def test_scene_uses_whole_frozen_route_and_native_lane(monkeypatch):
    import json
    import math
    root = Path(__file__).resolve().parents[2]
    baseline = json.loads((root / "configs/mission_baseline.json").read_text())
    data = json.loads((root / "configs" / baseline["route_file"]).read_text())
    expected = tuple(Waypoint(x, y) for x, y, _ in data["points_xyz_m"])
    path = ReferencePath(expected)
    spawn = data["spawn_pose"]
    offset = math.hypot(spawn["x_m"] - expected[0].x_m, spawn["y_m"] - expected[0].y_m)
    points = []
    for i in range(1, 26):
        point = path.point_at(79 + offset + i)
        points.append(NS(transform=NS(location=NS(x=point.x_m, y=-point.y_m))))
    monkeypatch.setattr(runner, "checked_straight", lambda *a: points)
    api = NS(Location=lambda x, y, z: NS(x=x, y=y, z=z),
             Rotation=lambda **kw: NS(**kw), Transform=lambda loc, rot: NS(location=loc, rotation=rot),
             LaneType=NS(Driving="Driving"))
    calls = []
    def native(location, **kw):
        calls.append(kw)
        return NS(lane_type="Driving", road_id=21, lane_id=-1)
    result = runner.frozen_route_scene(api, NS(get_waypoint=native), root, baseline)
    assert result[2] == expected
    assert result[3] == runner.digest(root / "configs" / baseline["route_file"])
    assert result[4]["ego_route_s_m"] == 79
    assert calls == [{"project_to_road": False}]
    with pytest.raises(ValueError, match="native driving"):
        runner.frozen_route_scene(api, NS(get_waypoint=lambda *a, **kw: None), root, baseline)
