"""Offline rejection, source-preserving injections and exact-frame fault braking."""

# ruff: noqa: TID251 -- adapter runner integration tests

import json
import shutil
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from autonomy.control_cycle import ControlCycle
from autonomy.interfaces import CameraCalibration, EgoPose, LaneGraph
from carla_adapter import first_stop_runner as runner
from carla_adapter.rgbd_control_loop import CycleJournal, RGBDControlLoop
from carla_adapter.sensors import AlignedCapture
from navigation_control.types import VehicleState

ROOT = Path(__file__).resolve().parents[2]


def candidate(tmp_path, monkeypatch):
    root = tmp_path / "repo"
    module = root / "src/carla_adapter/first_stop_runner.py"
    module.parent.mkdir(parents=True)
    module.write_text("# source\n")
    (root / "configs").mkdir()
    shutil.copyfile(ROOT / "configs/mission_baseline.json", root / "configs/mission_baseline.json")
    monkeypatch.setattr(runner, "__file__", str(module))
    return root


def test_current_candidate_rejected_before_live_function(tmp_path, monkeypatch):
    candidate(tmp_path, monkeypatch)
    monkeypatch.setattr(runner, "run_live", lambda *a, **k: pytest.fail("Must not connect"))
    output = tmp_path / "run"
    assert runner.main(["--execute", "--output", str(output)]) == 2
    report = json.loads((output / "report.json").read_text())
    assert report["status"] == "BLOCKED" and len(report["reasons"]) == 2
    assert report["live_acceptance"] is report["physical_stop_verified"] is False
    assert not (output / "frames").exists()


def test_rejection_report_is_exclusive(tmp_path, monkeypatch):
    candidate(tmp_path, monkeypatch)
    output = tmp_path / "run"
    assert runner.main(["--output", str(output)]) == 2
    original = (output / "report.json").read_bytes()
    with pytest.raises(FileExistsError):
        runner.main(["--output", str(output)])
    assert (output / "report.json").read_bytes() == original


def test_execution_error_preserves_partial_evidence_and_failure_status(tmp_path, monkeypatch):
    candidate(tmp_path, monkeypatch)
    original = runner.admission

    def admitted(root, path):
        baseline, report = original(root, path)
        report.update(status="ADMISSION_CHECK_PASSED", reasons=[])
        return baseline, report

    def failure(root, path, baseline, output, report, **kwargs):
        (output / "partial.jsonl").write_text('{"event":"fault"}\n')
        report["cleanup_errors"] = ["unreachable server"]
        raise RuntimeError("injected lifecycle failure")

    monkeypatch.setattr(runner, "admission", admitted)
    monkeypatch.setattr(runner, "run_live", failure)
    output = tmp_path / "run"
    assert runner.main(["--execute", "--output", str(output)]) == 1
    report = json.loads((output / "report.json").read_text())
    assert report["status"] == "INCOMPLETE" and "lifecycle failure" in report["error"]
    assert report["cleanup_errors"] == ["unreachable server"]
    assert (output / "partial.jsonl").exists()
    assert report["physical_stop_verified"] is False


def test_scope_binding_is_independent_of_frozen_status(tmp_path, monkeypatch):
    root = candidate(tmp_path, monkeypatch)
    monkeypatch.setattr(runner, "frozen_governor_config", lambda path: object())
    path = root / "configs/mission_baseline.json"
    baseline, report = runner.admission(root, path)
    assert report["status"] == "BLOCKED" and len(report["reasons"]) == 1
    baseline["baseline_threshold_freeze"]["issue41_runner_scope_sha256"] = report["required_issue41_runner_scope_sha256"]
    path.write_text(json.dumps(baseline))
    assert runner.admission(root, path)[1]["status"] == "ADMISSION_CHECK_PASSED"
    Path(runner.__file__).write_text("# changed source\n")
    assert runner.admission(root, path)[1]["status"] == "BLOCKED"


def test_scope_fingerprint_line_endings_and_config_changes(tmp_path, monkeypatch):
    root = candidate(tmp_path, monkeypatch)
    original = runner.source_fingerprint(root)[0]
    Path(runner.__file__).write_bytes(b"# source\r\n")
    assert runner.source_fingerprint(root)[0] == original
    (root / "configs/new.json").write_text("{}")
    assert runner.source_fingerprint(root)[0] != original


class Source:
    def __init__(self):
        self.owner = self.vehicle = object()
        self.joiner = self.rig = object()
        self.callback_errors = []

    def capture(self, frame_id, ego, timeout_s):
        return AlignedCapture("e", frame_id, frame_id * 0.05, time.monotonic(), ego,
                              np.zeros((4, 4, 3), np.uint8), np.full((4, 4), 20.0))


def pose():
    return EgoPose(VehicleState(0, 0, 0, 0))


@pytest.mark.parametrize("fault", ["missing_depth", "invalid_depth", "capture_timeout"])
def test_injected_input_keeps_original_source_and_archives_it(tmp_path, fault):
    capture = runner.RecordedCapture(Source(), fault)
    capture.cycle = runner.SCOPE["fault_cycle"] - 1
    start = time.monotonic()
    calibration = CameraCalibration(2, 2, 2, 2, tuple(map(tuple, np.eye(4))))
    if fault == "capture_timeout":
        with pytest.raises(TimeoutError, match="INJECTED"):
            capture.capture(40, pose(), 0.1)
    else:
        aligned = capture.capture(40, pose(), 0.1)
        bundle = aligned.to_bundle(calibration, established_depth_convention="axial",
                                   capture_started_monotonic_s=start)
        assert bundle.depth_m is None if fault == "missing_depth" else np.isnan(bundle.depth_m).all()
    assert np.all(capture.source.decoded_depth_m == 20)
    journal = CycleJournal(tmp_path / "journal.jsonl", provenance={})
    capture.archive(tmp_path, journal)
    journal.close()
    event = json.loads((tmp_path / "journal.jsonl").read_text().splitlines()[-1])
    assert event["injection"] == fault
    assert np.all(np.load(tmp_path / event["files"]["decoded_depth"]["file"]) == 20)
    assert runner.digest(tmp_path / event["files"]["rgb"]["file"]) == event["files"]["rgb"]["sha256"]


@pytest.mark.parametrize("fault", ["capture_timeout", "missing_depth"])
def test_terminal_fault_brakes_without_dispatch_or_next_tick(tmp_path, fault):
    source = Source()
    capture = runner.RecordedCapture(source, fault)
    capture.cycle = runner.SCOPE["fault_cycle"] - 1

    class Actuator:
        stops = 0

        def stop(self):
            self.stops += 1

        def apply_packet(self, *a, **k):
            pytest.fail("Fault input must not dispatch a packet")

    class Stack:
        def reset(self, **k):
            pass

        def step(self, frame):
            pytest.fail("Fault must be rejected before inference")

        def close(self):
            pass

    ticks = []

    def tick():
        ticks.append(40)
        return 40

    actuator = Actuator()
    cycle = ControlCycle(Stack(), actuator, simulation_clock=lambda: 2.0)
    cycle.reset(episode_id="e", graph=LaneGraph((), ()))
    loop = RGBDControlLoop(
        SimpleNamespace(tick=tick), capture, cycle,
        calibration=CameraCalibration(2, 2, 2, 2, tuple(map(tuple, np.eye(4)))),
        ego_pose=pose, established_depth_convention="axial", capture_timeout_s=0.1,
        journal=CycleJournal(tmp_path / "journal.jsonl", provenance={}),
    )
    with pytest.raises((TimeoutError, ValueError)):
        loop.step()
    assert actuator.stops >= 2 and ticks == [40]
    with pytest.raises(RuntimeError, match="closed"):
        loop.step()
    assert ticks == [40]
    loop.close()


def test_straight_check_rejects_hidden_midroute_bend():
    def point(distance):
        return SimpleNamespace(is_junction=False, transform=SimpleNamespace(
            rotation=SimpleNamespace(yaw=0),
            location=SimpleNamespace(x=distance, y=1 if distance == 25 else 0)))

    origin = point(0)
    origin.next = lambda distance: [point(distance)]
    map_ = SimpleNamespace(get_waypoint=lambda location: origin)
    with pytest.raises(ValueError, match="scope"):
        runner.checked_straight(map_, SimpleNamespace(location=object()))


def test_evaluation_projection_never_reads_perceived_depth():
    class Actor:
        def __init__(self, low, high):
            self.bounding_box = SimpleNamespace(get_world_vertices=lambda transform: [
                SimpleNamespace(x=low, y=0, z=0), SimpleNamespace(x=high, y=0, z=0)])

        def get_transform(self):
            return SimpleNamespace(get_forward_vector=lambda: SimpleNamespace(x=1, y=0, z=0))

    assert runner.evaluation_gap(Actor(-2, 2), Actor(30, 34)) == 28


@pytest.mark.parametrize("state", [VehicleState(5, 0.6, 0, 1), VehicleState(5, 0, 0.1, 1)])
def test_navigation_scope_rejects_lateral_or_heading_departure(state):
    with pytest.raises(ValueError, match="scope"):
        runner.check_approach_state(state, VehicleState(0, 0, 0, 0))


def test_navigation_scope_accepts_straight_motion():
    runner.check_approach_state(VehicleState(15, 0.1, 0.01, 4), VehicleState(0, 0, 0, 0))


@pytest.mark.parametrize("yaw", [0, 90, 180])
def test_start_placement_is_minimum_supported_route_offset(yaw):
    import math

    from planning.speed_governor import GovernorConfig

    angle = math.radians(yaw)
    dx, dy = math.cos(angle), math.sin(angle)
    def vector(x, y, z=0):
        return SimpleNamespace(x=x, y=y, z=z)

    transform = SimpleNamespace(location=vector(0, 0), rotation=SimpleNamespace(yaw=yaw),
                                get_forward_vector=lambda: vector(dx, dy))

    def vertices(pose):
        return [vector(pose.location.x + side * 2.5 * dx,
                       pose.location.y + side * 2.5 * dy) for side in (-1, 1)]

    ego = SimpleNamespace(get_transform=lambda: transform,
                          bounding_box=SimpleNamespace(get_world_vertices=vertices))
    target = SimpleNamespace(bounding_box=SimpleNamespace(get_world_vertices=vertices))
    points = [SimpleNamespace(transform=SimpleNamespace(
        location=vector(d * dx, d * dy), rotation=SimpleNamespace(yaw=yaw))) for d in range(1, 51)]
    api = SimpleNamespace(Location=vector,
                          Transform=lambda location, rotation: SimpleNamespace(location=location, rotation=rotation))
    config = GovernorConfig(4, 1.497566177392398, 1.5, .9500000052154064, 6, 1, 2)
    _, placement = runner.choose_supported_target_pose(
        api, points, ego, target, SimpleNamespace(x_actor_m=1.5), config, 25)
    assert placement["actor_distance_m"] == 21
    assert placement["setup_gap_m"] == pytest.approx(16)
    assert placement["required_gap_m"] == pytest.approx(15.142001009378749)
    assert 0 < placement["near_axial_m"] <= placement["far_axial_m"] <= 25
    assert 20 - 5 < placement["required_gap_m"]  # Prior metre fails full-speed gap.
    with pytest.raises(ValueError, match="No initial target placement"):
        runner.choose_supported_target_pose(
            api, points, ego, target, SimpleNamespace(x_actor_m=1.5), config, 18)


@pytest.mark.parametrize("speed,throttle,brake,ok", [
    (0, 0, 1, True), (.2, 0, 1, False), (0, .1, 1, False), (0, 0, .5, False),
])
def test_startup_brake_is_acknowledged_and_checked(speed, throttle, brake, ok):
    from unittest.mock import Mock

    control = SimpleNamespace(throttle=throttle, brake=brake)
    adapter = SimpleNamespace(apply=Mock(), state=lambda: SimpleNamespace(speed_mps=speed),
                              vehicle=SimpleNamespace(get_control=lambda: control))
    client = object()
    if ok:
        result = runner.hold_startup_brake(adapter, client, .1)
        assert result == dict(throttle=0, brake=1, speed_mps=0)
    else:
        with pytest.raises(RuntimeError, match="stopped, fully braked"):
            runner.hold_startup_brake(adapter, client, .1)
    assert adapter.apply.call_args.kwargs["client"] is client
    assert adapter.apply.call_args.args[0].throttle == 0
    assert adapter.apply.call_args.args[0].brake == 1


def test_warmup_captures_do_not_consume_or_inject_operational_fault_cycles(tmp_path):
    capture = runner.RecordedCapture(Source(), "capture_timeout")
    capture.phase = "warmup"
    capture.cycle = runner.SCOPE["fault_cycle"] - 1
    capture.capture(10, pose(), .1)
    assert not capture.injected and capture.cycle == runner.SCOPE["fault_cycle"] - 1
    capture.phase = "operational"
    with pytest.raises(TimeoutError, match="INJECTED"):
        capture.capture(11, pose(), .1)
    assert capture.injected and capture.cycle == runner.SCOPE["fault_cycle"]
