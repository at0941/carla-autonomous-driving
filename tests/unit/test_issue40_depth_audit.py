"""Retained-data audit invariants; no new sensor safety threshold."""

import numpy as np
import pytest

from scripts.audit_issue40_depth import encoding_check, residual_stats, visibility


def measured_rig():
    return dict(
        front_from_rear_m=3.811515752129033,
        calibration=dict(
            fx_px=320.0,
            fy_px=320.0,
            cx_px=320.0,
            cy_px=180.0,
            camera_to_ego=(
                (0, 0, 1, 2.8864071312320974),
                (-1, 0, 0, 0),
                (0, -1, 0, 2.0),
                (0, 0, 0, 1),
            ),
        ),
    )


def test_error_statistics_retain_outlier_and_signed_errors():
    rows = [dict(error_m=x, reference_m=5.0) for x in [-0.1, 0.2, 10.0]]
    stats = residual_stats(rows)
    assert stats["count"] == 3
    assert stats["absolute_quantiles_m"]["1.0"] == 10.0
    assert stats["signed_range_m"] == [-0.1, 10.0]


def test_exhaustive_operational_range_codes_decode_with_only_float32_rounding():
    result = encoding_check()
    assert result["checked_codes"] == 419430
    assert result["code_spacing_m"] == pytest.approx(1000 / (2**24 - 1))
    assert result["max_float32_decode_error_m"] <= np.spacing(np.float32(25)) / 2
    assert "NOT a render-to-collision" in result["conclusion"]


def test_measured_bumper_volume_has_unobservable_lower_region():
    result = visibility(measured_rig())
    assert result["bumper_ahead_of_camera_m"] == pytest.approx(0.9251086208969355)
    assert result["lower_image_border_height_at_bumper_ego_m"] == pytest.approx(1.4825173651857768)
    assert result["bumper_plane_ego_z_zero_pixel"][1] > 359
    assert not result["full_height_bumper_volume_observable"]


def test_better_depth_precision_cannot_cure_the_measured_fov_gap():
    from types import SimpleNamespace as NS

    from autonomy.clearance import DepthCoverage
    from autonomy.interfaces import CameraCalibration
    from obstacle_perception.types import ObservationMetadata

    r = measured_rig()
    c = CameraCalibration(**r["calibration"])
    f = NS(
        episode_id="e",
        frame_id=1,
        sim_time_s=0.05,
        depth_frame_id=1,
        depth_m=np.full((360, 640), 20.0),
        rgb=np.zeros((360, 640, 3), np.uint8),
        calibration=c,
        ego=NS(z_m=0.0, state=NS(x_m=0.0, y_m=0.0, yaw_rad=0.0)),
    )
    box = (((r["front_from_rear_m"], -1.0, 0.0), (10.0, 1.0, 1.5)),)
    # Zero error is a mathematical counterexample only, never a runtime setting.
    result = DepthCoverage(axial_error_bound_m=0.0).evaluate(
        f, ObservationMetadata("e", 1, 0.05, "rgb", "m"), box
    )
    assert not result.valid_clear and result.reason == "outside_fov"
