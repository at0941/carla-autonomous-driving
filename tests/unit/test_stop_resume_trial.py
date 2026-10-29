"""Scenario observer consumes policy evidence, never supplies truth to policy."""
from types import SimpleNamespace as NS

import pytest

from autonomy.interfaces import ControlPacket, Diagnostics
from carla_adapter.stop_resume_trial import StopResumeTrial
from evaluation.scenarios import Removal
from navigation_control.types import ControlCommand
from planning.behaviour import ClearanceGuard


class Obstacle:
    def __init__(self, fail=False):
        self.present, self.fail, self.calls = True, fail, 0

    def remove(self, **kwargs):
        self.calls += 1
        if self.fail:
            raise RuntimeError("destroy failed; remains present")
        self.present = False
        return dict(destroyed=True, **kwargs)


def make(tmp_path, fail=False):
    obstacle = Obstacle(fail)
    trial = StopResumeTrial(NS(removal=Removal("after_steady_hold", .1)), obstacle,
                            tmp_path / "run", dt_s=.05)
    policy = NS(last_observation=None, obstacle_hold=True, behaviour="HOLD",
                observation_valid=True, last_emergency=False, last_target_mps=0,
                guard=ClearanceGuard(), observation_provider=None)
    def step(i, speed=0., valid=True, ack=True, blocking=True):
        t = i*.05
        frame = NS(episode_id="e", frame_id=i, sim_time_s=t,
                   ego=NS(state=NS(speed_mps=speed)))
        policy.last_observation = NS(metadata=NS(episode_id="e", frame_id=i, sim_time_s=t),
                                     obstacle_gap_m=6. if blocking else None)
        packet = ControlPacket("e", i, t, t+.1, ControlCommand(0, 0, 1),
                               Diagnostics(observation_valid=valid,
                                           reasons=() if valid else ("fault",)))
        return trial.record(frame, packet, policy, acknowledged=ack,
                            evaluation=dict(truth_front_gap_m=6.))
    return trial, obstacle, policy, step


def test_only_completed_obstacle_hold_after_motion_can_remove(tmp_path):
    trial, obstacle, policy, step = make(tmp_path)
    for i in range(10):
        step(i)
    assert obstacle.calls == 0  # Startup standstill cannot arm removal.
    step(10, speed=1.)
    for i in range(11, 14):
        step(i)
    assert obstacle.calls == 1 and not obstacle.present
    assert not trial.failed
    assert len((trial.directory / "evaluation.jsonl").read_text().splitlines()) == 14


@pytest.mark.parametrize("condition", ["unrelated", "fault", "noack", "notblocking"])
def test_unrelated_or_invalid_hold_never_removes(tmp_path, condition):
    trial, obstacle, policy, step = make(tmp_path)
    step(0, speed=1.)
    if condition == "unrelated":
        policy.obstacle_hold = False
    for i in range(1, 10):
        step(i, valid=condition != "fault", ack=condition != "noack",
             blocking=condition != "notblocking")
    assert obstacle.present and obstacle.calls == 0


def test_failed_destroy_retains_presence_failure_and_every_row(tmp_path):
    trial, obstacle, _, step = make(tmp_path, True)
    step(0, speed=1.)
    for i in range(1, 6):
        step(i)
    assert trial.failed and obstacle.present and obstacle.calls == 1
    assert len(trial.rows) == 6
    attempts = [r for r in trial.rows if r["removal_requested"]]
    assert len(attempts) == 1 and not attempts[0]["removal_result"]["destroyed"]


def test_missing_tick_resets_qualified_hold_before_removal(tmp_path):
    _, obstacle, _, step = make(tmp_path)
    step(0, speed=1.)
    step(1)
    step(2)
    step(5)
    assert obstacle.calls == 0
    step(6)
    step(7)
    assert obstacle.calls == 1


def test_twenty_trial_plan_reuses_original_scenarios_and_seeds():
    from pathlib import Path

    from scripts.prepare_issue40_matrix import plan
    matrix = plan(Path(__file__).resolve().parents[2])
    assert len(matrix["trials"]) == 20
    for scenario in ("S1", "S3", "S4", "S5"):
        rows = [r for r in matrix["trials"] if r["scenario"] == scenario]
        assert len(rows) == 5 and len({r["seed"] for r in rows}) == 5
    assert matrix["retain_failed_runs"]


def test_release_tick_preserves_completed_hysteresis_diagnostics():
    guard = ClearanceGuard()
    guard.update(time_s=0., obstacle_present=True, observation_valid=True)
    for i in range(1, 10):
        released = guard.update(time_s=i*.05, obstacle_present=False, observation_valid=True)
    assert released and guard.clear_count == 0
    assert guard.last_clear_count == 9
    assert guard.last_clear_duration_s == pytest.approx(.4)
