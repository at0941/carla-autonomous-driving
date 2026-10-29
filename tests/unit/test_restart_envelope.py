"""Conditional physical equations and target-policy countermodels; no live claims."""

import pytest

from planning.restart_envelope import RestartEnvelope
from planning.speed_governor import GovernorConfig, SpeedGovernor


def test_missing_physical_bound_is_not_replaced_by_target_ramp():
    bound = RestartEnvelope()
    assert bound.movement(0.05) is None and bound.required_clearance_m is None
    assert not bound.permits(6.5) and not bound.permits(25.0)


def test_conditional_equations_include_acceleration_during_response_and_braking():
    bound = RestartEnvelope(
        physical_acceleration_bound_mps2=1.0
    )  # synthetic premise, not calibration
    assert bound.movement(0.05) == pytest.approx(0.00625)
    assert bound.movement(bound.response_s) == pytest.approx(0.1 * 0.95 + 0.5 * 0.95**2)
    v = 0.1 + bound.response_s
    assert bound.required_clearance_m == pytest.approx(
        6.0 + bound.movement(bound.response_s) + v * v / (2 * bound.deceleration_mps2)
    )
    assert not bound.permits(6.5)
    assert bound.permits(bound.required_clearance_m)


def test_identical_governor_targets_do_not_determine_physical_displacement():
    config = GovernorConfig(4.0, 1.497566177392398, 1.5, 0.9500000052154064, 6.0, 1.0, 2.0)
    governor = SpeedGovernor(config)
    target, emergency = governor.limit(speed_mps=0.0, dt_s=0.05, visible_distance_m=6.5)
    assert target == 0.05 and not emergency
    slow = RestartEnvelope(physical_acceleration_bound_mps2=0.0)
    fast = RestartEnvelope(physical_acceleration_bound_mps2=10.0)
    # Both countermodels are compatible with the same target command API. This
    # does not assert either countermodel is the observed CARLA plant.
    assert slow.movement(0.05) != fast.movement(0.05)
    assert not fast.permits(6.5)


@pytest.mark.parametrize("value", [-1.0, float("inf"), float("nan"), True])
def test_bad_physical_bound_is_rejected(value):
    with pytest.raises(ValueError):
        RestartEnvelope(physical_acceleration_bound_mps2=value)
