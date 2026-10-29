"""Synthetic ray coverage tests; numerical examples are NOT calibration evidence."""
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest

from autonomy.clearance import (
    ClearanceCoverageProvider,
    DepthCoverage,
    RestartGeometry,
    restart_boxes,
)
from autonomy.interfaces import CameraCalibration, EgoPose, FrameBundle
from autonomy.obstacle_policy import CorridorObservation
from navigation_control.types import VehicleState
from obstacle_perception.types import ObservationMetadata
from planning.corridor import RouteGeometry
from planning.speed_governor import GovernorConfig, SpeedGovernor


def scene(depth=15.):
    # Optical right/down/forward -> ego forward/left/up.
    rotation = ((0, 0, 1, 0), (-1, 0, 0, 0), (0, -1, 0, 0), (0, 0, 0, 1))
    frame = FrameBundle("e", 1, .05, 100., EgoPose(VehicleState(0, 0, 0, 0)),
                        np.zeros((80, 100, 3), np.uint8),
                        CameraCalibration(50, 50, 50, 40, rotation),
                        np.full((80, 100), depth), 1, 100.)
    return frame, ObservationMetadata("e", 1, .05, "rgb", "m")


BOX = (((5., -1., -1.), (7., 1., 1.)),)


def test_fully_observed_superset_can_be_clear():
    f, m = scene()
    result = DepthCoverage(axial_error_bound_m=.1).evaluate(f, m, BOX)
    assert result.valid_clear and result.reason == "observed_free"
    assert result.required_pixels > 0


@pytest.mark.parametrize(("depth", "reason"), [(3., "occluded"), (6., "occupied_or_uncertain"),
                                              (float("nan"), "invalid_depth"),
                                              (25., "unsupported_depth")])
def test_required_pixels_fail_closed(depth, reason):
    f, m = scene(depth)
    r = DepthCoverage(axial_error_bound_m=.1).evaluate(f, m, BOX)
    assert not r.valid_clear and r.reason == reason


def test_uncertainty_could_put_surface_inside_volume():
    f, m = scene(7.05)
    assert not DepthCoverage(axial_error_bound_m=.1).evaluate(f, m, BOX).valid_clear
    assert DepthCoverage(axial_error_bound_m=.01).evaluate(f, m, BOX).valid_clear


def test_no_calibrated_error_bound_is_unknown_not_zero_error():
    f, m = scene()
    assert DepthCoverage().evaluate(f, m, BOX).reason == "unsupported_depth_uncertainty"


def test_partial_fov_is_invalid_even_when_every_depth_is_finite():
    f, m = scene()
    assert DepthCoverage(axial_error_bound_m=.1).evaluate(
        f, m, (((1., -10., -1.), (7., 1., 1.)),)).reason == "outside_fov"


def test_single_occluding_or_missing_pixel_prevents_clearance():
    f, m = scene()
    for value in (3., float("nan")):
        depth = f.depth_m.copy()
        depth[40, 50] = value
        sample = replace(f, depth_m=depth)
        assert not DepthCoverage(axial_error_bound_m=.1).evaluate(sample, m, BOX).valid_clear


def test_mismatched_source_is_not_clear():
    f, _ = scene()
    m = ObservationMetadata("e", 2, .1, "rgb", "m")
    assert DepthCoverage(axial_error_bound_m=.1).evaluate(f, m, BOX).reason == "source_mismatch"


def test_ground_only_or_missing_geometry_never_proves_clearance():
    f, m = scene()
    assert DepthCoverage(axial_error_bound_m=.1).evaluate(f, m, ()).reason == "unsupported_geometry"


def test_restart_region_requires_physical_acceleration_premise_and_margin():
    f, _ = scene()
    governor = SpeedGovernor(GovernorConfig(4, 1.497566177392398, 1.5,
                                           .9500000052154064, 6, 1, 2))
    route = RouteGeometry(((0, 0), (20, 0), (20, 20)))
    geometry = RestartGeometry(2, 1, .2, (-1, 1))
    boxes, horizon = restart_boxes(route, f, geometry, governor, .05, physical_acceleration_bound_mps2=1.)
    from planning.restart_envelope import RestartEnvelope
    assert horizon == pytest.approx(RestartEnvelope(physical_acceleration_bound_mps2=1.).required_clearance_m)
    assert restart_boxes(route, f, geometry, governor, .05) == ((), None)
    assert boxes[0][0][1] == pytest.approx(-1.2)
    assert restart_boxes(route, f, RestartGeometry(2, 1, .2, None), governor, .05) == ((), None)


def test_empty_detection_needs_independent_coverage_and_expiry_still_invalid():
    f, m = scene()
    gov = SpeedGovernor(GovernorConfig(4, 1.497566177392398, 1.5, .95, 6, 1, 2))
    # Protected volume wholly in FOV for this mathematical example only.
    provider = ClearanceCoverageProvider(
        lambda f, b, t: CorridorObservation(b.metadata, False, None, None),
        RouteGeometry(((0, 0), (30, 0))), RestartGeometry(5, .2, 0, (-.2, .2)),
        gov, DepthCoverage(axial_error_bound_m=.1), dt_s=.05,
        physical_acceleration_bound_mps2=1.)  # synthetic premise only
    batch = NS(metadata=m, valid=True, detections=())
    tracks = NS(tracks=(), expired=(), untracked=())
    assert provider(f, batch, tracks).clearance_valid
    tracks.expired = (1,)
    assert not provider(f, batch, tracks).clearance_valid


def test_missing_depth_and_assumed_ground_fallback_cannot_clear():
    from obstacle_perception.box_depth import ground_fallback
    from obstacle_perception.types import PixelBox
    f, m = scene()
    fallback = ground_fallback(PixelBox(40, 30, 60, 60), f.calibration)
    assert not fallback.valid and not fallback.usable_for_clearance
    no_sensor = replace(f, depth_m=None, depth_frame_id=None)
    assert DepthCoverage(axial_error_bound_m=.1).evaluate(no_sensor, m, BOX).reason == "missing_depth"


def test_depth_frame_mismatch_fails_even_when_rgb_and_detection_match():
    f, m = scene()
    # FrameBundle refuses mismatched aligned depth before coverage is reached.
    with pytest.raises(ValueError):
        replace(f, depth_frame_id=2)


def test_real_filter_expiry_needs_new_depth_coverage_then_full_hysteresis():
    from autonomy.obstacle_policy import TrackedGovernancePolicy
    from navigation_control.types import ControlCommand
    from obstacle_perception.box_depth import DepthPolicy
    from obstacle_perception.tracking import TrackDepthFilter
    from obstacle_perception.types import CallTiming, DetectionBatch, DetectionObservation, PixelBox

    template, _ = scene()
    gov = SpeedGovernor(GovernorConfig(4, 1.497566177392398, 1.5, .95, 6, 1, 2))
    def obstacle_provider(frame, batch, tracks):
        valid = bool(tracks.tracks and all(t.current and t.depth_valid for t in tracks.tracks))
        gap = min(t.distance_m for t in tracks.tracks) - 1 if valid else None
        return CorridorObservation(batch.metadata, valid, gap, gap)
    provider = ClearanceCoverageProvider(
        obstacle_provider, RouteGeometry(((0, 0), (30, 0))),
        RestartGeometry(1, .2, 0, (-.2, .2)), gov,
        DepthCoverage(axial_error_bound_m=.1), dt_s=.05,
        physical_acceleration_bound_mps2=1.)  # synthetic premise only
    policy = TrackedGovernancePolicy(
        TrackDepthFilter(source_id="rgb", model_version="m", depth_policy=DepthPolicy(max_depth_m=25)),
        gov, provider, lambda f, v, dt: ControlCommand(0, .5 if v > 0 else 0, 0), dt_s=.05)
    policy.reset(episode_id="e", graph=None)
    def step(i, detected=False, depth=15., fresh=True):
        f = replace(template, frame_id=i, sim_time_s=i*.05,
                    depth_m=np.full(template.depth_m.shape, depth), depth_frame_id=i)
        m = ObservationMetadata("e", i, i*.05, "rgb", "m")
        d = (DetectionObservation("car", .9, PixelBox(40, 30, 60, 50), 1),) if detected else ()
        b = DetectionBatch(m, d, 100, 80, CallTiming(.01))
        return policy.evaluate(f, b, fresh=fresh, ready=True)
    step(0, True, 7.)
    step(1, True, 7.)
    assert policy.behaviour == "HOLD" and policy.obstacle_hold
    for i in range(2, 14):
        assert step(i).brake == 1
    assert policy.guard.clear_count < 5
    # Missing/stale evidence discards any accumulated coverage observations.
    assert step(14, fresh=False).brake == 1
    assert policy.guard.clear_count == 0
    for i in range(15, 23):
        assert step(i).brake == 1
    assert step(23).throttle > 0 and policy.behaviour == "RESUME"
    step(24)
    assert policy.behaviour == "CRUISE"


def test_restart_volume_includes_outer_turn_sweep():
    f, _ = scene()
    f = replace(f, ego=EgoPose(VehicleState(14, 0, 0, 0)))
    governor = SpeedGovernor(GovernorConfig(4, 1.497566177392398, 1.5, .95, 6, 1, 2))
    boxes, _ = restart_boxes(RouteGeometry(((0, 0), (20, 0), (20, 30))), f,
                             RestartGeometry(2, 1, 0, (-1, 1)), governor, .05, physical_acceleration_bound_mps2=1.)
    assert any(np.all(np.array(lo) <= (20.2, -.2, 0))
               and np.all(np.array(hi) >= (20.2, -.2, 0)) for lo, hi in boxes)


def test_provider_cannot_release_on_depth_coverage_without_physical_envelope():
    f, m = scene()
    gov = SpeedGovernor(GovernorConfig(4, 1.497566177392398, 1.5, .95, 6, 1, 2))
    provider = ClearanceCoverageProvider(
        lambda f,b,t: CorridorObservation(b.metadata, False, None, None),
        RouteGeometry(((0,0),(30,0))), RestartGeometry(5,.2,0,(-.2,.2)),
        gov, DepthCoverage(axial_error_bound_m=.1), dt_s=.05)
    result = provider(f, NS(metadata=m, valid=True, detections=()),
                      NS(tracks=(), expired=(), untracked=()))
    assert not result.clearance_valid
    assert provider.last_coverage.reason == "unsupported_restart_envelope"
