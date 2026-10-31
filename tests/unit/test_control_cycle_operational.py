"""Actual tracked-governance stack composed with the packet dispatch boundary."""

import numpy as np
import pytest

from autonomy.control_cycle import ControlCycle
from autonomy.interfaces import EgoPose, FrameBundle, LaneGraph
from autonomy.obstacle_policy import CorridorObservation, TrackedGovernancePolicy
from autonomy.operational import operational_stack
from autonomy.route_controller import RouteController
from autonomy.stack import StackConfig
from geometry.camera import CameraIntrinsics
from navigation_control.types import ControlCommand, ControllerConfig, VehicleState, Waypoint
from obstacle_perception.tracking import TrackDepthFilter
from obstacle_perception.types import PixelBox
from perception.types import Detection
from planning.speed_governor import GovernorConfig, SpeedGovernor


class Clock:
    value = 100.0

    def __call__(self):
        return self.value


class Backend:
    def __init__(self, clock):
        self.clock = clock
        self.generation = 0
        self.duration = 0.01

    def reset(self, *, episode_id):
        self.episode_id = episode_id
        self.generation += 1

    def track(self, rgb):
        self.clock.value += self.duration
        return (Detection("car", 0.9, PixelBox(0, 0, 40, 40), 0),)

    def close(self):
        pass


class Actuator:
    def __init__(self):
        self.packets = []
        self.stops = 0

    def stop(self):
        self.stops += 1

    def apply_packet(self, packet, *, episode_id, sim_time_s, clock):
        assert packet.is_current(episode_id, sim_time_s, monotonic_s=clock())
        self.packets.append(packet)


def rig(controller=None):
    host, sim, actuator = Clock(), [0.0], Actuator()
    backend = Backend(host)

    def provider(frame, batch, tracks):
        valid = bool(tracks.tracks and all(t.depth_valid for t in tracks.tracks))
        return CorridorObservation(
            batch.metadata, valid, 20.0 if valid else None, 20.0 if valid else None
        )

    policy = TrackedGovernancePolicy(
        TrackDepthFilter(source_id="rgb", model_version="model"),
        SpeedGovernor(GovernorConfig(4.0, 1.497566177392398, 1.5, 0.95, 6.0, 1.0, 2.0)),
        provider,
        controller or (lambda frame, target, dt: ControlCommand(0, 0.5 if target > 0 else 0, 0)),
        dt_s=0.05,
    )
    stack = operational_stack(
        backend, policy, source_id="rgb", model_version="model",
        simulation_clock=lambda: sim[0], config=StackConfig(require_depth=True),
    )
    stack.clock = host
    cycle = ControlCycle(stack, actuator, simulation_clock=lambda: sim[0], clock=host)
    cycle.reset(episode_id="e", graph=LaneGraph((), ()))

    def step(index, age=0):
        host.value += 0.05
        sim[0] = index * 0.05
        frame = FrameBundle(
            "e", index, sim[0], host(), EgoPose(VehicleState(0, 0, 0, 0)),
            np.zeros((40, 40, 3), np.uint8),
            CameraIntrinsics(40, 40, 20, 20, 20, 20).calibration(np.eye(4)),
            np.full((40, 40), 20.0), index, host() - age,
        )
        return cycle.step(frame)

    return cycle, backend, actuator, step


def test_actual_stack_warmup_then_governed_command_reaches_dispatch():
    cycle, _, actuator, step = rig()
    first, second = step(0), step(1)
    assert first.packet.command.brake == 1 and first.packet.command.throttle == 0
    assert second.packet.command.throttle > 0
    assert actuator.packets == [first.packet, second.packet]
    cycle.close()


def test_actual_stack_stale_capture_never_reaches_positive_dispatch():
    cycle, _, actuator, step = rig()
    step(0)
    step(1)
    assert actuator.packets[-1].command.throttle > 0
    # An already expired HOLD packet is rejected by the boundary; stop is requested.
    with pytest.raises(ValueError, match="expired"):
        step(2, age=0.6)
    assert len(actuator.packets) == 2 and actuator.stops == 2
    assert cycle.fault


def test_actual_stack_slow_inference_stops_before_dispatch():
    cycle, backend, actuator, step = rig()
    step(0)
    backend.duration = 0.6
    with pytest.raises(ValueError, match="expired"):
        step(1)
    assert len(actuator.packets) == 1
    assert actuator.packets[0].command.throttle == 0
    assert cycle.fault and actuator.stops == 2


def test_real_route_controller_warmup_motion_and_fault_hold_share_one_mission():
    controller = RouteController(
        ControllerConfig(2.8, 0.5), (Waypoint(0, 0), Waypoint(50, 0)), "a" * 64, dt_s=0.05
    )
    cycle, _, actuator, step = rig(controller)
    try:
        mission = controller.mission
        assert step(0).packet.command.brake == 1
        assert mission.status == "holding"
        assert step(1).packet.command.throttle > 0
        assert mission.status == "running"
        with pytest.raises(ValueError, match="expired"):
            step(2, age=0.6)
        assert mission.status == "holding"
        assert controller.mission is mission and mission.route_install_count == 1
        assert len(actuator.packets) == 2 and actuator.stops >= 2
    finally:
        cycle.close()


def test_optional_observer_failure_disables_it_without_losing_control():
    cycle, _, actuator, step = rig()
    def broken(frame, packet):
        raise RuntimeError("display unavailable")
    cycle.observers.append(broken)
    step(0)
    assert step(1).packet.command.throttle > 0
    assert len(actuator.packets) == 2 and not cycle.fault
    assert cycle.observer_errors == ["RuntimeError: display unavailable"]
    assert cycle.observers == []
    cycle.close()


def test_optional_observer_cost_cannot_extend_command_deadline():
    cycle, backend, actuator, step = rig()
    step(0)
    def slow(frame, packet):
        backend.clock.value += 0.6
    cycle.observers.append(slow)
    with pytest.raises(ValueError, match="expired"):
        step(1)
    assert len(actuator.packets) == 1 and cycle.fault
    cycle.close()


def test_decision_timestamp_precedes_optional_observer_and_dispatch():
    cycle, backend, _, step = rig()
    def display(frame, packet):
        backend.clock.value += .01
    cycle.observers.append(display)
    result = step(0)
    assert result.decision_monotonic_s < result.dispatch_monotonic_s
    assert result.acknowledged_monotonic_s >= result.dispatch_monotonic_s
    cycle.close()
