"""Current sensor evidence cannot silently become empty-road clearance."""

from dataclasses import replace

import numpy as np
import pytest

from autonomy.interfaces import CameraCalibration, EgoPose, FrameBundle
from autonomy.surface_provider import TrackedSurfaceProvider
from navigation_control.types import VehicleState
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.tracking import TrackBatch, TrackDepthFilter
from obstacle_perception.types import (
    CallTiming,
    DetectionBatch,
    DetectionObservation,
    ObservationMetadata,
    PixelBox,
)


def sample(index=0, depth=20.0, detections=None):
    metadata = ObservationMetadata("e", index, index * 0.05, "rgb", "model")
    calibration = CameraCalibration(40, 40, 20, 20, (
        (0, 0, 1, 1), (-1, 0, 0, 0), (0, -1, 0, 1.5), (0, 0, 0, 1),
    ))
    frame = FrameBundle(
        "e", index, index * 0.05, 100.0, EgoPose(VehicleState(0, 0, 0, 0)),
        np.zeros((40, 40, 3), np.uint8), calibration,
        np.full((40, 40), depth, dtype=float), index, 100.0,
    )
    detections = (DetectionObservation("car", 0.9, PixelBox(0, 0, 40, 40), 0),) if detections is None else detections
    batch = DetectionBatch(metadata, detections, 40, 40, CallTiming(0, 0))
    return frame, batch


def ready():
    policy = DepthPolicy()
    tracker = TrackDepthFilter(source_id="rgb", model_version="model", depth_policy=policy)
    tracker.reset(episode_id="e")
    tracker.update(*sample())
    frame, batch = sample(1)
    tracks = tracker.update(frame, batch)
    return TrackedSurfaceProvider(front_from_rear_m=4, depth_policy=policy), frame, batch, tracks


def test_current_depth_and_camera_offset_apply_front_offset_once():
    provider, frame, batch, tracks = ready()
    result = provider(frame, batch, tracks)
    assert result.valid and result.obstacle_gap_m == pytest.approx(17)
    assert result.visible_distance_m == result.obstacle_gap_m
    assert result.clearance_valid is False
    # A nearer current surface must replace, not inherit, farther track history.
    near = replace(frame, depth_m=np.full((40, 40), 8.0))
    assert provider(near, batch, tracks).obstacle_gap_m == pytest.approx(5)


@pytest.mark.parametrize("field,value", [
    ("confirmed", False), ("current", False), ("depth_valid", False),
])
def test_unknown_track_holds(field, value):
    provider, frame, batch, tracks = ready()
    tracks = replace(tracks, tracks=(replace(tracks.tracks[0], **{field: value}),))
    result = provider(frame, batch, tracks)
    assert not result.valid and not result.clearance_valid and result.obstacle_gap_m is None


def test_empty_detection_is_not_clearance():
    provider, _, _, _ = ready()
    frame, batch = sample(2, detections=())
    result = provider(frame, batch, TrackBatch((), (), ()))
    assert not result.valid and not result.clearance_valid


def test_missing_id_or_expired_track_is_unknown():
    provider, frame, batch, tracks = ready()
    for changed in (
        replace(tracks, expired=(tracks.tracks[0].identity,)),
        replace(tracks, untracked=(replace(batch.detections[0], track_id=None),)),
        replace(tracks, tracks=()),
    ):
        assert not provider(frame, batch, changed).valid


def test_invalid_depth_never_inherits_previous_valid_gap():
    provider, frame, batch, tracks = ready()
    assert provider(frame, batch, tracks).valid
    for changed in (
        replace(frame, depth_m=np.full((40, 40), np.nan)),
        replace(frame, depth_m=None, depth_frame_id=None),
    ):
        result = provider(changed, batch, tracks)
        assert not result.valid and result.obstacle_gap_m is None


def test_wrong_observation_or_track_source_is_rejected():
    provider, frame, batch, tracks = ready()
    with pytest.raises(ValueError, match="source mismatch"):
        provider(replace(frame, sim_time_s=0.2), batch, tracks)
    track = replace(tracks.tracks[0], metadata=replace(batch.metadata, source_id="other"))
    assert not provider(frame, batch, replace(tracks, tracks=(track,))).valid


@pytest.mark.parametrize("offset", [True, 0, -1, float("nan")])
def test_invalid_geometry_is_rejected(offset):
    with pytest.raises(ValueError):
        TrackedSurfaceProvider(front_from_rear_m=offset, depth_policy=DepthPolicy())
