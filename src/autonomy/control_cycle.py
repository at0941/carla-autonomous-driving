"""Shared, simulator-independent observation-to-actuator boundary.

This is integration infrastructure, not a live CARLA runner or gate admission.
The capture owner must bound blocking calls and own ticks and sensor alignment.
"""

import time
from dataclasses import dataclass, replace
from typing import Protocol

from .interfaces import AutonomyStack, ControlPacket, FrameBundle, LaneGraph


class PacketActuator(Protocol):
    """An actuator that rechecks expiry immediately before dispatch."""

    def apply_packet(self, packet, *, episode_id, sim_time_s, clock): ...
    def stop(self): ...


@dataclass(frozen=True)
class CycleResult:
    packet: ControlPacket
    dispatch_sim_time_s: float
    dispatch_monotonic_s: float
    acknowledged_monotonic_s: float
    decision_monotonic_s: float | None = None


class ControlCycle:
    """Bind one reset stack to a packet actuator and independent current clocks.

    Failures request a stop and latch this boundary until explicit reset. Stop
    failures propagate, since braking must never be reported as acknowledged
    when the actuator is unreachable. Calls are synchronous and single-owner.
    """

    def __init__(self, stack: AutonomyStack, actuator: PacketActuator, *,
                 simulation_clock, clock=time.monotonic, observers=()):
        self.stack = stack
        self.actuator = actuator
        self.simulation_clock = simulation_clock
        self.clock = clock
        self.observers = list(observers)
        self.observer_errors = []
        self._episode = None
        self._last_frame = None
        self._last_sim_time = None
        self._fault = None
        self._closed = False

    @property
    def fault(self):
        return self._fault

    def _stop(self, error):
        self._fault = f"{type(error).__name__}: {error}"
        self.actuator.stop()

    def reset(self, *, episode_id: str, graph: LaneGraph):
        """Stop first; reset tracking and policy state before permitting a cycle."""
        try:
            if self._closed:
                raise RuntimeError("Control cycle is closed")
            if not isinstance(episode_id, str) or not episode_id.strip():
                raise ValueError("Episode ID must be nonempty")
            if not isinstance(graph, LaneGraph):
                raise TypeError("Expected LaneGraph")
            self._fault = "reset_in_progress"
            self.actuator.stop()
            self.stack.reset(episode_id=episode_id, graph=graph)
            self._episode = episode_id
            self._last_frame = self._last_sim_time = None
            self._fault = None
        except Exception as error:
            self._stop(error)
            raise

    def _ready(self):
        if self._closed or self._episode is None or self._fault is not None:
            raise RuntimeError("Reset an open, fault-free control cycle before stepping")

    def capture_and_step(self, capture):
        """Call a bounded capture owner returning a FrameBundle, then dispatch.

        A TimeoutError requests a stop when raised. This method cannot interrupt
        a hung capture/inference call; a live owner still needs bounded capture
        and an independent actuator watchdog. Do not relabel receipt as capture.
        """
        try:
            self._ready()
            frame = capture()
        except Exception as error:
            self._stop(error)
            raise
        return self.step(frame)

    def step(self, frame: FrameBundle) -> CycleResult:
        try:
            self._ready()
            if not isinstance(frame, FrameBundle):
                raise TypeError("Expected FrameBundle")
            frame = replace(frame)
            if frame.episode_id != self._episode:
                raise ValueError("Observation episode mismatch")
            if frame.depth_m is None or frame.capture_started_monotonic_s is None:
                raise ValueError("Aligned depth and original capture clock are required")
            if self._last_frame is not None and (
                frame.frame_id <= self._last_frame or frame.sim_time_s <= self._last_sim_time
            ):
                raise ValueError("Nonmonotonic observation")
            self._last_frame, self._last_sim_time = frame.frame_id, frame.sim_time_s
            packet = self.stack.step(frame)
            decision_monotonic_s = self.clock()
            if not isinstance(packet, ControlPacket):
                raise TypeError("Expected ControlPacket")
            packet = replace(packet, command=replace(packet.command),
                             diagnostics=replace(packet.diagnostics))
            if (packet.episode_id, packet.source_frame_id, packet.source_sim_time_s) != (
                frame.episode_id, frame.frame_id, frame.sim_time_s
            ):
                raise ValueError("Command source differs from observation")
            if packet.valid_until_monotonic_s is None:
                raise ValueError("Operational command requires host expiry")
            if not packet.diagnostics.observation_valid and (
                packet.command.throttle != 0 or packet.command.brake != 1
            ):
                raise ValueError("Invalid observation requires full brake")
            # Diagnostics receive copies, cannot mutate the command sent to the actuator.
            # Optional failures disable that observer; its elapsed time still counts
            # against the unchanged command deadline checked below.
            for observer in tuple(self.observers):
                try:
                    observer(frame, replace(packet, command=replace(packet.command),
                                            diagnostics=replace(packet.diagnostics)))
                except Exception as error:
                    self.observers.remove(observer)
                    self.observer_errors.append(f"{type(error).__name__}: {error}")
            sim_now, host_now = self.simulation_clock(), self.clock()
            if not packet.is_current(self._episode, sim_now, monotonic_s=host_now):
                raise ValueError("Command expired before dispatch")
            self.actuator.apply_packet(
                packet, episode_id=self._episode, sim_time_s=sim_now, clock=self.clock
            )
            return CycleResult(packet, sim_now, host_now, self.clock(), decision_monotonic_s)
        except Exception as error:
            self._stop(error)
            raise

    def close(self):
        """Stop and close the stack; world/sensor cleanup remains owner-managed."""
        if self._closed:
            return
        self._closed = True
        try:
            self.actuator.stop()
        finally:
            self.stack.close()
