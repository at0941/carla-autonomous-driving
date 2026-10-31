"""Route/controller bridge lifecycle and observation identity regressions."""

from dataclasses import replace

import numpy as np
import pytest

from autonomy.interfaces import CameraCalibration, EgoPose, FrameBundle
from autonomy.route_controller import RouteController
from navigation_control.types import ControllerConfig, VehicleState, Waypoint


def controller():
    result = RouteController(
        ControllerConfig(2.8, 0.5), (Waypoint(0, 0), Waypoint(50, 0)), "a" * 64, dt_s=0.05
    )
    result.reset()
    return result


def frame(index, x=10, speed=0):
    return FrameBundle(
        "e", index, index * 0.05, 100 + index * 0.05,
        EgoPose(VehicleState(x, 0, 0, speed)), np.zeros((2, 2, 3), np.uint8),
        CameraCalibration(2, 2, 1, 1, tuple(map(tuple, np.eye(4)))),
    )


def test_route_survives_hold_resume_and_progress_noise():
    c = controller()
    mission = c.mission
    assert c(frame(1), 3, 0.05).throttle > 0
    held = c.hold(frame(2, 12), 0.05)
    assert (held.throttle, held.brake) == (0, 1)
    assert c.mission.status == "holding"
    assert c(frame(3, 11.9), 3, 0.05).throttle > 0
    assert c.mission is mission
    assert mission.route_install_count == 1 and mission.progress_m == 12


def test_zero_target_at_goal_cannot_finish_but_release_can():
    c = controller()
    c(frame(1, 50), 0, 0.05)
    assert c.mission.status == "holding"
    c(frame(2, 50), 3, 0.05)
    assert c.mission.status == "finished"
    assert c(frame(3, 40), 3, 0.05).throttle == 0
    assert c.mission.status == "finished"


def test_explicit_reset_clears_goal_and_observation_identity():
    c = controller()
    c(frame(1, 50), 3, 0.05)
    previous = c.mission
    c.reset()
    assert c.mission is not previous
    assert c.last_result is None and c.mission.status == "ready"
    assert c(replace(frame(0), episode_id="new"), 3, 0.05).throttle > 0


def test_late_fault_can_hold_the_same_observation_without_reinstalling_route():
    c = controller()
    observation = frame(1)
    assert c(observation, 3, 0.05).throttle > 0
    assert c.hold(observation, 0.05).brake == 1
    assert c.mission.status == "holding"
    count = c.mission.step_count
    assert c.hold(observation, 0.05).brake == 1
    assert c.mission.step_count == count
    with pytest.raises(ValueError):
        c(observation, 3, 0.05)
    assert c(frame(2), 3, 0.05).throttle > 0


@pytest.mark.parametrize("bad", [
    lambda f: f,
    lambda f: replace(f, frame_id=0),
    lambda f: replace(f, frame_id=2, sim_time_s=0),
    lambda f: replace(f, frame_id=2, sim_time_s=0.1, episode_id="other"),
])
def test_rejected_observation_does_not_advance_mission(bad):
    c = controller()
    first = frame(1)
    c(first, 3, 0.05)
    with pytest.raises(ValueError):
        c(bad(first), 3, 0.05)
    assert c.mission.step_count == 1


@pytest.mark.parametrize("dt", [True, 0.1, float("nan")])
def test_changed_timestep_is_rejected(dt):
    c = controller()
    with pytest.raises(ValueError):
        c(frame(1), 3, dt)
    assert c.mission.step_count == 0


def test_requires_explicit_reset():
    c = RouteController(
        ControllerConfig(2.8, 0.5), (Waypoint(0, 0), Waypoint(50, 0)), "a" * 64, dt_s=0.05
    )
    with pytest.raises(RuntimeError):
        c(frame(1), 3, 0.05)


@pytest.mark.parametrize("target", [-1, float("nan"), True])
def test_invalid_governed_target_does_not_advance_mission(target):
    c = controller()
    with pytest.raises(ValueError):
        c(frame(1), target, 0.05)
    assert c.mission.step_count == 0
