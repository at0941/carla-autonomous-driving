"""Adapt a fixed-route mission to TrackedGovernancePolicy's controller hooks."""

import math

from autonomy.interfaces import FrameBundle
from autonomy.mission import MissionEpisode
from navigation_control.types import ControlCommand


class RouteController:
    """One mission per explicit reset; HOLD never reinstalls its route.

    Inputs are observation packets and governed speeds, with no simulator or
    obstacle-truth dependency. A zero governed target suppresses new endpoint
    completion until positive motion is permitted again. This class calculates
    commands only; the shared control cycle owns dispatch and fault braking.
    """

    def __init__(self, config, waypoints, route_sha256, *, dt_s):
        if isinstance(dt_s, bool) or not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError("dt_s must be positive and finite")
        self._config = config
        self._waypoints = tuple(waypoints)
        self._route_sha256 = route_sha256
        self.dt_s = dt_s
        # Validate route/config/identity now; retain this first unstepped mission.
        self.mission = MissionEpisode(config, self._waypoints, route_sha256)
        self._active = False
        self.last_result = None

    def reset(self):
        """Start a fresh mission; called only by explicit policy episode reset."""
        if self._active:
            self.mission = MissionEpisode(self._config, self._waypoints, self._route_sha256)
        self._active = True
        self._episode_id = None
        self._last_frame = None
        self._last_time = None
        self._last_input = None
        self.last_result = None

    def _step(self, frame, target_mps, dt_s, *, hold):
        if not self._active:
            raise RuntimeError("Reset the controller before stepping")
        if not isinstance(frame, FrameBundle):
            raise TypeError("frame must be FrameBundle")
        if isinstance(dt_s, bool) or dt_s != self.dt_s:
            raise ValueError("Controller timestep differs from configured timestep")
        if self._episode_id is not None and frame.episode_id != self._episode_id:
            raise ValueError("Episode changed without controller reset")
        same_input_hold = hold and frame is self._last_input
        if not same_input_hold and self._last_frame is not None and (
            frame.frame_id <= self._last_frame or frame.sim_time_s <= self._last_time
        ):
            raise ValueError("Controller observations must advance")
        if same_input_hold and self.mission.status in ("holding", "finished"):
            return self.last_result.command
        result = self.mission.step(frame.ego.state, target_mps, dt_s, hold=hold)
        self._episode_id = frame.episode_id
        self._last_frame, self._last_time = frame.frame_id, frame.sim_time_s
        self._last_input = frame
        self.last_result = result
        return result.command

    def __call__(self, frame, target_mps, dt_s):
        """Track the route using the governance target; zero means temporary HOLD."""
        return self._step(frame, target_mps, dt_s, hold=target_mps == 0)

    def hold(self, frame, dt_s):
        """Update mission/PID HOLD state while requiring zero throttle/full brake."""
        self._step(frame, 0.0, dt_s, hold=True)
        return ControlCommand(0.0, 0.0, 1.0)
