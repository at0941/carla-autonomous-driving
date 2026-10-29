"""BL-D-08/09 policy transitions; provider validity is a contract, not a truth oracle."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from autonomy.obstacle_policy import CorridorObservation, TrackedGovernancePolicy
from navigation_control.types import ControlCommand
from planning.speed_governor import GovernorConfig, SpeedGovernor


class Filter:
    def __init__(self):
        self.unknown = None

    def reset(self, **kwargs):
        self.unknown = None

    def update(self, frame, batch):
        track = NS(current=self.unknown != "stale", depth_valid=self.unknown != "depth",
                   detection=NS(class_name="car"), identity=NS(track_id=1), invalid_reason=None)
        return NS(tracks=[track] if self.unknown != "missing" else [],
                  expired=[1] if self.unknown == "expired" else [],
                  untracked=[NS(class_name="car")] if self.unknown == "id" else [])


@pytest.fixture
def rig():
    temporal = Filter()
    perceived = dict(valid=True, obstacle_gap_m=None, visible_distance_m=25., clearance_valid=True)
    def provider(frame, batch, tracks):
        return CorridorObservation(batch.metadata, **perceived)
    policy = TrackedGovernancePolicy(
        temporal, SpeedGovernor(GovernorConfig(4., 1.497566177392398, 1.5,
                                               .9500000052154064, 6., 1., 2.)),
        provider, lambda f, target, dt: ControlCommand(0, .5 if target > 0 else 0, 0),
        dt_s=.05)
    policy.reset(episode_id="e", graph=None)
    time = [0.]
    def step(*, gap=None, clear=True, valid=True, fresh=True, ready=True, speed=0., depth=True):
        time[0] += .05
        perceived.update(obstacle_gap_m=gap, clearance_valid=clear, valid=valid)
        frame = NS(sim_time_s=time[0], depth_m=np.ones((2, 2)) if depth else None,
                   ego=NS(state=NS(speed_mps=speed)))
        return policy.evaluate(frame, NS(valid=True, metadata=("e", time[0])), fresh=fresh, ready=ready)
    return policy, temporal, step


def blocked(rig):
    p, _, step = rig
    step()
    step(gap=12., speed=1.)
    assert p.behaviour == "STOP"
    cmd = step(gap=6.)
    assert p.behaviour == "HOLD" and cmd.brake == 1
    return p, step


def test_cruise_stop_hold_resume_cruise(rig):
    p, _, step = rig
    assert p.behaviour == "HOLD"
    step()
    assert p.behaviour == "CRUISE"
    step()
    assert p.behaviour == "CRUISE"
    p, step = blocked(rig)
    # Both five frames AND .4 s from first clear are required (9 ticks at .05).
    for i in range(8):
        assert step().brake == 1
        assert p.behaviour == "HOLD"
    assert step().throttle > 0
    assert p.behaviour == "RESUME"
    step()
    assert p.behaviour == "CRUISE"


def test_valid_outside_corridor_is_clear_not_stop(rig):
    p, _, step = rig
    step()  # Provider has validated corridor coverage and no in-corridor gap.
    step()
    assert p.behaviour == "CRUISE" and p.last_target_mps > 0


def test_hold_persists_for_blocker_even_after_governor_reset(rig):
    p, step = blocked(rig)
    for _ in range(12):
        assert step(gap=7.).brake == 1
        assert p.behaviour == "HOLD"


@pytest.mark.parametrize("invalid", ["visibility", "depth", "expired", "stale", "id",
                                    "missing", "capture", "warmup", "no_depth"])
def test_invalid_or_missing_never_releases_hold(rig, invalid):
    p, step = blocked(rig)
    _, temporal, _ = rig
    for _ in range(4):
        step()
    if invalid in ("depth", "expired", "stale", "id", "missing"):
        temporal.unknown = invalid
    for _ in range(12):
        cmd = step(valid=invalid != "visibility", clear=invalid != "missing",
                   fresh=invalid != "capture", ready=invalid != "warmup",
                   depth=invalid != "no_depth")
        assert cmd.throttle == 0 and cmd.brake == 1
        assert p.behaviour == "HOLD"
        assert p.guard.clear_count == 0


def test_resume_reblocking_returns_hold_same_cycle(rig):
    p, step = blocked(rig)
    for _ in range(9):
        step()
    assert p.behaviour == "RESUME"
    assert step(gap=12.).brake == 1
    assert p.behaviour == "HOLD"


@pytest.mark.parametrize("state", ["CRUISE", "STOP", "HOLD", "RESUME"])
def test_emergency_precedes_all_states(rig, state):
    p, _, step = rig
    step()
    if state in ("HOLD", "RESUME"):
        blocked(rig)
        if state == "RESUME":
            for _ in range(9):
                step()
    elif state == "STOP":
        step(gap=12., speed=1.)
    else:
        step()
    assert p.behaviour == state
    cmd = step(gap=1., speed=1.)
    assert cmd.brake == 1 and cmd.throttle == 0
    assert p.last_emergency and p.behaviour == "EMERGENCY_STOP"


def test_reset_clears_episode_hysteresis(rig):
    p, step = blocked(rig)
    for _ in range(8):
        step()
    assert p.guard.clear_count == 8
    p.reset(episode_id="new", graph=None)
    assert p.guard.clear_count == 0 and not p.guard.blocked_latch
    assert p.behaviour == "HOLD" and p.last_target_mps == 0
    assert step(ready=False).brake == 1


def test_invalid_breaks_clear_interval_and_requires_full_new_window(rig):
    p, step = blocked(rig)
    for _ in range(8):
        step()
    assert step(valid=False).brake == 1
    for _ in range(8):
        assert step().brake == 1
    assert step().throttle > 0
    assert p.behaviour == "RESUME"
