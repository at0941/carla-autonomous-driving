"""Observation-to-dispatch contract and fault containment without CARLA."""

from dataclasses import replace

import numpy as np
import pytest

from autonomy.control_cycle import ControlCycle
from autonomy.interfaces import (
    CameraCalibration,
    ControlPacket,
    Diagnostics,
    EgoPose,
    FrameBundle,
    LaneGraph,
)
from navigation_control.types import ControlCommand, VehicleState


class Clock:
    value = 100.0

    def __call__(self):
        return self.value


def observation(index=0, **changes):
    return replace(FrameBundle(
        "e", index, index * 0.05, 100.0, EgoPose(VehicleState(0, 0, 0, 0)),
        np.zeros((4, 4, 3), dtype=np.uint8),
        CameraCalibration(2, 2, 2, 2, tuple(map(tuple, np.eye(4)))),
        np.full((4, 4), 20.0), index, 99.99,
    ), **changes)


class Stack:
    def __init__(self):
        self.transform = lambda packet: packet
        self.steps = 0
        self.closed = False

    def reset(self, **kwargs):
        self.reset_args = kwargs

    def step(self, frame):
        self.steps += 1
        return self.transform(ControlPacket(
            frame.episode_id, frame.frame_id, frame.sim_time_s, frame.sim_time_s + 0.1,
            ControlCommand(0, 0.5, 0), Diagnostics(), 100.5,
        ))

    def close(self):
        self.closed = True


class Actuator:
    def __init__(self):
        self.packets = []
        self.stops = 0
        self.dispatch_delay = 0

    def stop(self):
        self.stops += 1

    def apply_packet(self, packet, *, episode_id, sim_time_s, clock):
        clock.value += self.dispatch_delay
        if not packet.is_current(episode_id, sim_time_s, monotonic_s=clock()):
            raise ValueError("Expired at actuator")
        self.packets.append(packet)


@pytest.fixture
def rig():
    stack, actuator, host = Stack(), Actuator(), Clock()
    sim = [0.0]
    cycle = ControlCycle(stack, actuator, simulation_clock=lambda: sim[0], clock=host)
    cycle.reset(episode_id="e", graph=LaneGraph((), ()))
    return cycle, stack, actuator, host, sim


def test_valid_capture_reaches_packet_actuator(rig):
    cycle, stack, actuator, _, _ = rig
    result = cycle.capture_and_step(observation)
    assert actuator.packets == [result.packet]
    assert stack.reset_args == {"episode_id": "e", "graph": LaneGraph((), ())}
    assert result.dispatch_sim_time_s == 0
    assert result.acknowledged_monotonic_s >= result.dispatch_monotonic_s


@pytest.mark.parametrize("change", [
    {"episode_id": "other"},
    {"depth_m": None, "depth_frame_id": None},
    {"capture_started_monotonic_s": None},
])
def test_bad_capture_stops_before_inference(rig, change):
    cycle, stack, actuator, _, _ = rig
    with pytest.raises(ValueError):
        cycle.step(observation(**change))
    assert stack.steps == 0 and not actuator.packets
    assert actuator.stops == 2 and cycle.fault


@pytest.mark.parametrize("change", [
    {"episode_id": "other"}, {"source_frame_id": 1}, {"source_sim_time_s": 0.01},
    {"valid_until_monotonic_s": None}, {"valid_until_monotonic_s": 99.0},
    {"diagnostics": Diagnostics(observation_valid=False, reasons=("invalid",))},
])
def test_bad_packet_never_reaches_actuator(rig, change):
    cycle, stack, actuator, _, _ = rig
    stack.transform = lambda packet: replace(packet, **change)
    with pytest.raises(ValueError):
        cycle.step(observation())
    assert not actuator.packets and cycle.fault


def test_sim_expiry_is_independent_of_host_expiry(rig):
    cycle, _, actuator, _, sim = rig
    sim[0] = 0.2
    with pytest.raises(ValueError, match="expired"):
        cycle.step(observation())
    assert not actuator.packets


def test_expiry_between_boundary_and_actuator_is_rechecked(rig):
    cycle, _, actuator, _, _ = rig
    actuator.dispatch_delay = 0.6
    with pytest.raises(ValueError, match="Expired at actuator"):
        cycle.step(observation())
    assert not actuator.packets and actuator.stops == 2


def test_invalid_observation_can_only_dispatch_full_brake(rig):
    cycle, stack, actuator, _, _ = rig
    stack.transform = lambda packet: replace(
        packet, command=ControlCommand(0, 0, 1),
        diagnostics=Diagnostics(observation_valid=False, reasons=("hold",)),
    )
    result = cycle.step(observation())
    assert actuator.packets == [result.packet]
    assert result.packet.command.brake == 1


@pytest.mark.parametrize("error", [TimeoutError("capture timeout"), RuntimeError("sensor failed")])
def test_capture_failure_stops_and_requires_reset(rig, error):
    cycle, stack, actuator, _, _ = rig

    def capture():
        raise error

    with pytest.raises(type(error)):
        cycle.capture_and_step(capture)
    with pytest.raises(RuntimeError, match="Reset"):
        cycle.step(observation())
    assert stack.steps == 0 and not actuator.packets
    cycle.reset(episode_id="e", graph=LaneGraph((), ()))
    cycle.step(observation())
    assert len(actuator.packets) == 1


def test_inference_exception_stops(rig):
    cycle, stack, actuator, _, _ = rig

    def fail(_):
        raise RuntimeError("inference failed")

    stack.transform = fail
    with pytest.raises(RuntimeError, match="inference failed"):
        cycle.step(observation())
    assert not actuator.packets and actuator.stops == 2


@pytest.mark.parametrize("second", [observation(), observation(1, sim_time_s=0)])
def test_duplicate_frame_or_time_stops(rig, second):
    cycle, stack, actuator, _, _ = rig
    cycle.step(observation())
    with pytest.raises(ValueError, match="Nonmonotonic"):
        cycle.step(second)
    assert stack.steps == 1 and len(actuator.packets) == 1


def test_close_stops_and_closes_stack_once(rig):
    cycle, stack, actuator, _, _ = rig
    cycle.close()
    cycle.close()
    assert stack.closed and actuator.stops == 2
    with pytest.raises(RuntimeError):
        cycle.step(observation())


def test_stop_failure_is_not_hidden_and_stack_still_closes(rig):
    cycle, stack, actuator, _, _ = rig

    def fail():
        raise OSError("actuator unreachable")

    actuator.stop = fail
    with pytest.raises(OSError, match="unreachable"):
        cycle.close()
    assert stack.closed
