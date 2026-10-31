"""Real frame join and control boundary with fake world, detector and actuator."""

# ruff: noqa: TID251 -- adapter integration test

import json
import time
from types import SimpleNamespace

import numpy as np
import pytest

from autonomy.control_cycle import ControlCycle
from autonomy.interfaces import CameraCalibration, ControlPacket, Diagnostics, EgoPose, LaneGraph
from carla_adapter.rgbd_control_loop import CycleJournal, RGBDControlLoop, create_baseline_rgbd_loop
from carla_adapter.sensors import RGBDCapture
from navigation_control.types import ControlCommand, VehicleState


class Stack:
    def reset(self, **kwargs):
        self.episode = kwargs["episode_id"]

    def step(self, frame):
        self.frame = frame
        return ControlPacket(
            self.episode, frame.frame_id, frame.sim_time_s, frame.sim_time_s + 0.1,
            ControlCommand(0, 0.25, 0), Diagnostics(), time.monotonic() + 0.5,
        )

    def close(self):
        self.closed = True


class Actuator:
    def __init__(self):
        self.packets, self.stops = [], 0

    def stop(self):
        self.stops += 1

    def apply_packet(self, packet, *, episode_id, sim_time_s, clock):
        assert packet.is_current(episode_id, sim_time_s, monotonic_s=clock())
        self.packets.append(packet)


class Owner:
    def __init__(self):
        self.frame, self.ticks, self.stops = 0, 0, 0
        self.world = SimpleNamespace(get_snapshot=self.snapshot)
        self.missing_depth = False

    def snapshot(self):
        return SimpleNamespace(frame=self.frame, timestamp=SimpleNamespace(elapsed_seconds=self.frame * 0.05))

    def tick(self):
        self.tick_started = time.monotonic()
        self.ticks += 1
        self.frame += 1
        for kind, data in (("rgb", np.zeros((4, 4, 3), np.uint8)),
                           ("depth", np.full((4, 4), 20.0))):
            if kind == "depth" and self.missing_depth:
                continue
            self.capture.joiner.put(kind, "e", self.frame, self.frame * 0.05, data)
        return self.frame

    def emergency_stop(self):
        self.stops += 1


def rig(tmp_path):
    owner, stack, actuator = Owner(), Stack(), Actuator()
    capture = RGBDCapture(owner, object(), "e")
    owner.capture = capture
    cycle = ControlCycle(
        stack, actuator, simulation_clock=lambda: owner.snapshot().timestamp.elapsed_seconds
    )
    cycle.reset(episode_id="e", graph=LaneGraph((), ()))
    journal = CycleJournal(tmp_path / "run.jsonl", provenance={"scope": "offline test"})
    loop = RGBDControlLoop(
        owner, capture, cycle,
        calibration=CameraCalibration(2, 2, 2, 2, tuple(map(tuple, np.eye(4)))),
        ego_pose=lambda: EgoPose(VehicleState(0, 0, 0, 0)),
        established_depth_convention="axial", capture_timeout_s=0.01, journal=journal,
    )
    return loop, owner, stack, actuator, journal


def records(tmp_path):
    return [json.loads(line) for line in (tmp_path / "run.jsonl").read_text().splitlines()]


def test_exact_join_single_tick_original_clock_and_ack_log(tmp_path):
    loop, owner, stack, actuator, _ = rig(tmp_path)
    result = loop.step()
    assert owner.ticks == 1 and len(actuator.packets) == 1
    assert stack.frame.frame_id == stack.frame.depth_frame_id == 1
    assert stack.frame.capture_started_monotonic_s <= owner.tick_started
    assert stack.frame.capture_started_monotonic_s <= stack.frame.received_monotonic_s
    events = records(tmp_path)
    assert [e["event"] for e in events] == [
        "run_started", "cycle_started", "capture_joined", "command_acknowledged"
    ]
    assert events[-1]["packet"]["source_frame_id"] == 1
    assert events[-1]["packet"]["command"]["throttle"] == 0.25
    assert events[-1]["acknowledged_monotonic_s"] == result.acknowledged_monotonic_s
    loop.close()


def test_missing_depth_stops_and_closes_without_dispatch(tmp_path):
    loop, owner, stack, actuator, _ = rig(tmp_path)
    owner.missing_depth = True
    with pytest.raises(TimeoutError):
        loop.step()
    assert not actuator.packets and actuator.stops >= 2 and owner.stops == 1
    assert stack.closed
    assert records(tmp_path)[-1]["event"] == "cycle_failed"
    assert not records(tmp_path)[-1]["physical_stop_verified"]
    with pytest.raises(RuntimeError, match="closed"):
        loop.step()
    assert owner.ticks == 1
    loop.close()


@pytest.mark.parametrize("during_capture", [False, True])
def test_callback_error_never_dispatches(tmp_path, during_capture):
    loop, owner, _, actuator, _ = rig(tmp_path)
    if during_capture:
        tick = owner.tick

        def faulty_tick():
            frame = tick()
            owner.capture.callback_errors.append("decode failure")
            return frame

        owner.tick = faulty_tick
    else:
        owner.capture.callback_errors.append("decode failure")
    with pytest.raises(RuntimeError, match="callback"):
        loop.step()
    assert not actuator.packets and owner.ticks == int(during_capture)
    loop.close()


def test_logging_failure_after_dispatch_stops_before_another_tick(tmp_path):
    loop, owner, stack, actuator, journal = rig(tmp_path)
    write = journal.write

    def failing_write(event):
        if event["event"] == "command_acknowledged":
            raise OSError("disk full")
        write(event)

    journal.write = failing_write
    with pytest.raises(OSError, match="disk full"):
        loop.step()
    assert len(actuator.packets) == 1 and actuator.stops == 2 and stack.closed
    with pytest.raises(RuntimeError, match="closed"):
        loop.step()
    assert owner.ticks == 1
    loop.close()


def test_log_failure_before_capture_prevents_tick(tmp_path):
    loop, owner, _, actuator, journal = rig(tmp_path)
    journal.close()
    with pytest.raises(ValueError):
        loop.step()
    assert owner.ticks == 0 and not actuator.packets and actuator.stops == 2
    loop.close()


def test_world_snapshot_mismatch_stops(tmp_path):
    loop, owner, _, actuator, _ = rig(tmp_path)
    owner.world.get_snapshot = lambda: SimpleNamespace(frame=99)
    with pytest.raises(ValueError, match="snapshot"):
        loop.step()
    assert not actuator.packets and owner.stops == 1
    loop.close()


def test_joined_frame_must_match_owned_tick(tmp_path):
    loop, owner, _, actuator, _ = rig(tmp_path)
    capture = owner.capture.capture

    def wrong_frame(*args, **kwargs):
        from dataclasses import replace

        return replace(capture(*args, **kwargs), frame_id=2)

    owner.capture.capture = wrong_frame
    with pytest.raises(ValueError, match="owned tick"):
        loop.step()
    assert not actuator.packets
    loop.close()


def test_journal_never_overwrites_existing_run(tmp_path):
    path = tmp_path / "existing.jsonl"
    path.write_text("preserve")
    with pytest.raises(FileExistsError):
        CycleJournal(path, provenance={})
    assert path.read_text() == "preserve"


def test_journal_rejects_nonfinite_json(tmp_path):
    journal = CycleJournal(tmp_path / "run.jsonl", provenance={})
    with pytest.raises(ValueError):
        journal.write({"value": float("nan")})
    assert len(records(tmp_path)) == 1
    journal.close()


def test_candidate_baseline_cannot_start_loop_or_tick(tmp_path):
    from unittest.mock import Mock

    vehicle, owner, adapter, journal = object(), Mock(), Mock(), Mock()
    adapter.vehicle = vehicle
    capture = SimpleNamespace(owner=owner, vehicle=vehicle, joiner=SimpleNamespace(episode_id="e"))
    baseline_path = tmp_path / "candidate.json"
    baseline_path.write_text(json.dumps({
        "baseline_threshold_freeze": {"status": "TECHNICALLY_VALIDATED_CANDIDATE"}
    }))
    with pytest.raises(ValueError, match="not frozen"):
        create_baseline_rgbd_loop(
            owner, capture, adapter, Mock(), Mock(), baseline_path=baseline_path,
            source_id="rgb", model_version="model", established_depth_convention="axial",
            capture_timeout_s=0.1, episode_id="e", graph=LaneGraph((), ()), journal=journal,
        )
    owner.tick.assert_not_called()
    adapter.stop.assert_called_once_with()


@pytest.fixture
def factory_rig(tmp_path, monkeypatch):
    from dataclasses import asdict
    from unittest.mock import Mock

    from carla_adapter.sensors import CameraRig

    owner, adapter, stack, journal = Mock(), Mock(), Mock(), Mock()
    rig = CameraRig()
    owner.timing.fixed_delta_seconds = 0.05
    owner.world.get_snapshot.return_value.timestamp.elapsed_seconds = 0.0
    adapter.geometry.rear_axle_offset_m = 1.38641
    capture = SimpleNamespace(
        owner=owner, vehicle=adapter.vehicle, rig=rig,
        joiner=SimpleNamespace(episode_id="e"),
    )
    baseline_path = tmp_path / "baseline.json"
    baseline_path.write_text(json.dumps({"baseline_threshold_freeze": {
        "camera_rig": asdict(rig), "fixed_delta_seconds": 0.05,
        "operational_gate": {"max_step_wall_s": 0.1},
    }}))
    builder = Mock(return_value=stack)
    monkeypatch.setattr("carla_adapter.rgbd_control_loop.baseline_operational_stack", builder)

    def build(**changes):
        args = dict(
            baseline_path=baseline_path, source_id="rgb", model_version="model",
            established_depth_convention="axial", capture_timeout_s=0.1,
            episode_id="e", graph=LaneGraph((), ()), journal=journal,
        )
        args.update(changes)
        return create_baseline_rgbd_loop(owner, capture, adapter, Mock(), Mock(), **args)

    return build, owner, adapter, capture, stack, builder


def test_factory_calls_existing_gate_and_builds_rear_axle_calibration(factory_rig):
    build, owner, adapter, capture, stack, builder = factory_rig
    loop = build()
    builder.assert_called_once()
    assert builder.call_args.kwargs["simulation_clock"]() == 0
    stack.reset.assert_called_once_with(episode_id="e", graph=LaneGraph((), ()))
    assert loop.calibration.camera_to_ego[0][3] == pytest.approx(
        capture.rig.x_actor_m + adapter.geometry.rear_axle_offset_m
    )
    owner.tick.assert_not_called()
    loop.close()


@pytest.mark.parametrize("change", [
    {"established_depth_convention": "unknown"}, {"capture_timeout_s": 0},
    {"capture_timeout_s": float("nan")}, {"capture_timeout_s": True},
])
def test_factory_bad_capture_config_closes_stack_and_stops(factory_rig, change):
    build, owner, adapter, _, stack, _ = factory_rig
    with pytest.raises(ValueError):
        build(**change)
    stack.close.assert_called_once()
    adapter.stop.assert_called_once()
    owner.tick.assert_not_called()


@pytest.mark.parametrize("field", ["rig", "timestep", "episode", "vehicle", "owner"])
def test_factory_rejects_mismatched_capture_ownership_and_profile(factory_rig, field):
    from dataclasses import replace

    build, owner, adapter, capture, _, _ = factory_rig
    if field == "rig":
        capture.rig = replace(capture.rig, width=320)
    elif field == "timestep":
        owner.timing.fixed_delta_seconds = 0.1
    elif field == "episode":
        capture.joiner.episode_id = "other"
    else:
        setattr(capture, field, object())
    with pytest.raises(ValueError):
        build()
    adapter.stop.assert_called_once()
    owner.tick.assert_not_called()


@pytest.mark.parametrize("stage", ["capture", "inference", "journal"])
def test_watchdog_brakes_during_stalled_loop_and_rejects_late_result(tmp_path, stage):
    import threading

    from autonomy.watchdog import WatchdogPacketActuator

    loop, owner, stack, actuator, journal = rig(tmp_path)
    entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
    original_stop = actuator.stop

    def stop():
        original_stop()
        stopped.set()

    actuator.stop = stop
    watchdog = WatchdogPacketActuator(actuator, timeout_s=0.05)
    loop.cycle.actuator = watchdog
    loop.watchdog = watchdog
    target, attribute = {
        "capture": (owner.capture, "capture"),
        "inference": (stack, "step"),
        "journal": (journal, "write"),
    }[stage]
    original = getattr(target, attribute)

    def blocked(*args, **kwargs):
        entered.set()
        if not release.wait(2):
            raise RuntimeError("Test did not release stalled stage")
        return original(*args, **kwargs)

    setattr(target, attribute, blocked)
    errors = []

    def run():
        try:
            loop.step()
        except Exception as error:
            errors.append(error)

    worker = threading.Thread(target=run)
    worker.start()
    try:
        assert entered.wait(1)
        assert stopped.wait(1), "No brake request while stage was stalled"
        release.set()
        worker.join(1)
        assert not worker.is_alive()
        assert errors and isinstance(errors[0], TimeoutError)
        assert not actuator.packets
        assert owner.ticks == (0 if stage == "journal" else 1)
        with pytest.raises(RuntimeError, match="closed"):
            loop.step()
    finally:
        release.set()
        worker.join(1)
        loop.close()


@pytest.fixture
def warmed_rig(tmp_path):
    """Actual policy/filter/controller/cycle; only sensors/backend/actuator are fake."""
    from autonomy.obstacle_policy import TrackedGovernancePolicy
    from autonomy.operational import operational_stack
    from autonomy.route_controller import RouteController
    from autonomy.stack import StackConfig
    from autonomy.surface_provider import TrackedSurfaceProvider
    from autonomy.watchdog import WatchdogPacketActuator
    from navigation_control.types import ControllerConfig, Waypoint
    from obstacle_perception.box_depth import DepthPolicy
    from obstacle_perception.tracking import TrackDepthFilter
    from planning.speed_governor import GovernorConfig, SpeedGovernor
    from sim_harness.issue41_contracts import _Backend

    class Backend(_Backend):
        def reset(self, **kwargs):
            super().reset(**kwargs)
            self.calls = 0
            self.delay = 0

        def track(self, rgb):
            self.calls += 1
            if self.calls == 1:
                # Longer than the unchanged operational watchdog budget.
                assert not actuator.packets and braked[0]
                assert watchdog.status()["deadline_monotonic_s"] is None
                time.sleep(0.12)
            if self.delay:
                time.sleep(self.delay)
            return super().track(rgb)

    class WarmOwner(Owner):
        depth = 20.0

        def tick(self):
            self.ticks += 1
            self.frame += 1
            for kind, data in (("rgb", np.zeros((40, 40, 3), np.uint8)),
                               ("depth", np.full((40, 40), self.depth))):
                self.capture.joiner.put(kind, "e", self.frame, self.frame * 0.05, data)
            return self.frame

    owner, actuator, backend = WarmOwner(), Actuator(), Backend()
    depth_policy = DepthPolicy(max_depth_m=25)
    provider = TrackedSurfaceProvider(front_from_rear_m=4, depth_policy=depth_policy)
    controller = RouteController(ControllerConfig(2.8, .5),
        (Waypoint(0, 0), Waypoint(50, 0)), "a" * 64, dt_s=.05)
    policy = TrackedGovernancePolicy(
        TrackDepthFilter(source_id="fixture", model_version="scripted", depth_policy=depth_policy),
        SpeedGovernor(GovernorConfig(4, 1.497566177392398, 1.5, .9500000052154064, 6, 1, 2)),
        provider, controller, dt_s=.05)
    stack = operational_stack(backend, policy, source_id="fixture", model_version="scripted",
        simulation_clock=lambda: owner.snapshot().timestamp.elapsed_seconds,
        config=StackConfig(require_depth=True))
    cycle = ControlCycle(stack, actuator,
        simulation_clock=lambda: owner.snapshot().timestamp.elapsed_seconds)
    cycle.reset(episode_id="e", graph=LaneGraph((), ()))
    watchdog = WatchdogPacketActuator(actuator, timeout_s=.1)
    cycle.actuator = watchdog
    capture = RGBDCapture(owner, object(), "e")
    owner.capture = capture
    loop = RGBDControlLoop(owner, capture, cycle,
        calibration=CameraCalibration(40, 40, 20, 20,
            ((0, 0, 1, 1), (-1, 0, 0, 0), (0, -1, 0, 1.5), (0, 0, 0, 1))),
        ego_pose=lambda: EgoPose(VehicleState(0, 0, 0, 0)),
        established_depth_convention="axial", capture_timeout_s=.01,
        journal=CycleJournal(tmp_path / "warm.jsonl", provenance={}),
        watchdog=watchdog, warmup_backend=backend)
    braked = [False]

    def brake():
        braked[0] = True
        actuator.stop()
        return dict(throttle=0, brake=1, speed_mps=0)

    yield loop, owner, backend, actuator, policy, brake
    loop.close()


def test_cold_warmup_discards_outputs_and_requires_fresh_confirmation(warmed_rig, tmp_path):
    loop, owner, backend, actuator, policy, brake = warmed_rig
    loop.warm_up_backend(calls=2, hold_brake=brake)
    assert loop.warmup_ready and backend.calls == 2
    assert not actuator.packets
    assert not policy.temporal_filter._states
    assert loop.cycle.stack.freshness_gate.fresh_results == 0
    assert loop.watchdog.status()["fault"] is None
    assert loop.watchdog.status()["deadline_monotonic_s"] is None
    rows = [json.loads(x) for x in (tmp_path / "warm.jsonl").read_text().splitlines()]
    warm = [x for x in rows if x["event"] == "warmup_result_discarded"]
    assert warm[0]["tracking_wall_s"] > .1
    assert all(not x["motion_authorized"] for x in warm)
    assert loop.step().packet.command.brake == 1
    assert loop.step().packet.command.throttle > 0
    assert [x.source_frame_id for x in actuator.packets] == [3, 4]
    assert owner.ticks == 4


def test_reset_revokes_warmup_readiness_and_old_sources(warmed_rig):
    loop, _, backend, actuator, _, brake = warmed_rig
    loop.warm_up_backend(calls=2, hold_brake=brake)
    loop.cycle.reset(episode_id="e", graph=LaneGraph((), ()))
    assert not loop.warmup_ready and loop._warmup_source is None
    assert backend.calls == 0
    with pytest.raises(RuntimeError, match="Warm-up required"):
        loop.step()
    assert not actuator.packets
    assert not loop.warmup_ready


def test_step_before_warmup_fails_closed(warmed_rig):
    loop, owner, backend, actuator, _, _ = warmed_rig
    with pytest.raises(RuntimeError, match="Warm-up required"):
        loop.step()
    assert owner.ticks == backend.calls == 0 and not actuator.packets


def test_warmup_source_cannot_be_relabelled_as_operational(warmed_rig):
    from dataclasses import replace

    loop, _, backend, actuator, _, brake = warmed_rig
    loop.warm_up_backend(calls=2, hold_brake=brake)
    last_time = loop._warmup_source[1]
    original = loop.capture.capture
    loop.capture.capture = lambda *a, **kw: replace(original(*a, **kw), sim_time_s=last_time)
    with pytest.raises(ValueError, match="follow discarded warm-up"):
        loop.step()
    assert backend.calls == 2 and not actuator.packets


def test_far_startup_holds_until_supported_fresh_observations(warmed_rig):
    loop, owner, _, actuator, policy, brake = warmed_rig
    loop.warm_up_backend(calls=2, hold_brake=brake)
    owner.depth = 38.0
    for _ in range(4):
        assert loop.step().packet.command.brake == 1
        assert not policy.observation_valid
    assert not any(p.command.throttle for p in actuator.packets)
    owner.depth = 20.0
    assert any(loop.step().packet.command.throttle > 0 for _ in range(3))


def test_operational_overrun_after_warmup_still_trips_watchdog(warmed_rig):
    loop, _, backend, actuator, _, brake = warmed_rig
    loop.warm_up_backend(calls=2, hold_brake=brake)
    backend.delay = .15
    with pytest.raises(TimeoutError):
        loop.step()
    assert not actuator.packets and loop.watchdog.status()["fault"]
    assert not loop.warmup_ready


def test_warmup_backend_failure_closes_and_never_dispatches(warmed_rig):
    loop, _, backend, actuator, _, brake = warmed_rig
    backend.mode = "error"
    with pytest.raises(RuntimeError, match="detector failure"):
        loop.warm_up_backend(calls=2, hold_brake=brake)
    assert not loop.warmup_ready and not actuator.packets


def test_factory_opt_in_requires_explicit_warmup_before_operation(factory_rig):
    build, owner, _, _, _, builder = factory_rig
    loop = build(pre_operational_warmup=True)
    assert loop._warmup_backend is builder.call_args.args[0]
    assert not loop.warmup_ready
    owner.tick.assert_not_called()
    loop.close()


def test_reset_during_warmup_cannot_mark_backend_ready(warmed_rig):
    loop, _, backend, actuator, _, brake = warmed_rig
    original = backend.track

    def reset_after_result(rgb):
        result = original(rgb)
        backend.reset(episode_id="e")
        return result

    backend.track = reset_after_result
    with pytest.raises(RuntimeError, match="Detector reset during warm-up"):
        loop.warm_up_backend(calls=2, hold_brake=brake)
    assert not loop.warmup_ready and not actuator.packets


def test_warmup_cannot_disable_watchdog_after_operation_begins(warmed_rig):
    loop, _, _, actuator, _, brake = warmed_rig
    loop.warm_up_backend(calls=2, hold_brake=brake)
    loop.step()
    assert loop.step().packet.command.throttle > 0
    count = len(actuator.packets)
    with pytest.raises(RuntimeError, match="fresh pre-operational loop"):
        loop.warm_up_backend(calls=2, hold_brake=brake)
    assert len(actuator.packets) == count
    assert loop.watchdog.status()["fault"]
    assert not loop.warmup_ready


def test_latched_watchdog_cannot_be_rearmed_by_warmup(warmed_rig):
    loop, _, backend, actuator, _, brake = warmed_rig
    loop.warm_up_backend(calls=2, hold_brake=brake)
    loop.cycle.reset(episode_id="e", graph=LaneGraph((), ()))
    assert not loop.warmup_ready and backend.calls == 0
    with pytest.raises(RuntimeError, match="unarmed, fault-free watchdog"):
        loop.warm_up_backend(calls=2, hold_brake=brake)
    assert backend.calls == 0 and not actuator.packets
    assert not loop.warmup_ready


def test_additional_sensor_input_runs_before_policy_without_an_extra_tick(tmp_path):
    loop, owner, stack, actuator, _ = rig(tmp_path)
    seen = []
    def joined(frame):
        assert not hasattr(stack, "frame")
        seen.append(frame.frame_id)
    loop.frame_inputs = (joined,)
    loop.step()
    assert seen == [1] and owner.ticks == 1 and len(actuator.packets) == 1
    loop.close()


def test_mandatory_input_failure_stops_before_dispatch(tmp_path):
    loop, owner, stack, actuator, _ = rig(tmp_path)
    def broken(frame):
        raise RuntimeError("sensor input failed")
    loop.frame_inputs = (broken,)
    with pytest.raises(RuntimeError, match="sensor input failed"):
        loop.step()
    assert not actuator.packets and actuator.stops >= 2
