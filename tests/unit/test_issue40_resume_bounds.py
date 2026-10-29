"""Staged-resume counterexamples and conditional planning bounds, not live evidence."""

from pathlib import Path

import pytest

from autonomy.interfaces import CameraCalibration
from geometry.camera import ego_point_to_pixel
from scripts.review_issue40_resume_bounds import review, supported_speed_cap


ROOT = Path(__file__).resolve().parents[2]


def test_next_target_uses_existing_governor_rate_not_an_invented_crawl_speed():
    result = review(ROOT)
    assert result["first_target_from_zero_mps"] == pytest.approx(0.05)
    assert result["target_times_tick_m"] == pytest.approx(0.0025)
    assert not result["target_times_tick_is_physical_displacement_bound"]
    assert result["conditional_response_and_braking_m"] == pytest.approx(
        0.05 * 0.9500000052154064 + 0.05**2 / (2 * 1.497566177392398)
    )


def test_no_positive_cap_from_missing_prefix_certificate():
    assert (
        supported_speed_cap(
            None, margin_m=6.0, deceleration_mps2=1.497566177392398, response_s=0.9500000052154064
        )
        == 0
    )
    # An arbitrarily small unsupported gap cannot be certified by a far ROI.
    assert (
        supported_speed_cap(
            0.0, margin_m=6.0, deceleration_mps2=1.497566177392398, response_s=0.9500000052154064
        )
        == 0
    )


def test_positive_cap_is_mathematically_possible_with_sufficient_supported_prefix():
    result = review(ROOT)
    prefix = result["conditional_required_prefix_with_margin_m"]
    assert supported_speed_cap(
        prefix, margin_m=6.0, deceleration_mps2=1.497566177392398, response_s=0.9500000052154064
    ) == pytest.approx(0.05)


def test_forward_probe_does_not_reveal_already_blind_lower_point():
    # Recorded optical transform; z=0 is a coordinate counterexample, not a
    # ground-plane free-space inference or a minimum obstacle-height threshold.
    c = CameraCalibration(
        320.0,
        320.0,
        320.0,
        180.0,
        ((0, 0, 1, 2.8864071312320974), (-1, 0, 0, 0), (0, -1, 0, 2.0), (0, 0, 0, 1)),
    )
    point = (3.811515752129033 + 1.0, 0.0, 0.0)
    rows = [
        ego_point_to_pixel((point[0] - d, point[1], point[2]), c)[1] for d in (0.0, 0.0025, 0.05)
    ]
    assert rows[0] > 359
    assert rows[0] < rows[1] < rows[2]


def test_stopped_definition_is_not_exact_zero_velocity():
    result = review(ROOT)
    assert result["stopped_speed_definition_mps"] == 0.1
    assert result["conditional_residual_stop_distance_at_stopped_threshold_m"] == pytest.approx(
        0.1 * 0.9500000052154064 + 0.1**2 / (2 * 1.497566177392398)
    )
