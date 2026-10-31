"""Later diagnostic poses cannot receive a new confirmation grace window."""

# ruff: noqa: TID251 -- offline tests of CARLA-facing survey
from types import SimpleNamespace

import numpy as np
import pytest

from autonomy.interfaces import CameraCalibration, EgoPose, FrameBundle
from autonomy.surface_provider import TrackedSurfaceProvider
from navigation_control.types import VehicleState
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.tracking import TrackDepthFilter
from obstacle_perception.types import (
    CallTiming,
    DetectionBatch,
    DetectionObservation,
    ObservationMetadata,
    PixelBox,
)
from scripts.qualify_issue41_approach import require_support, sample_distances


def test_sampling_covers_whole_stop_region_at_one_cruise_tick_spacing():
    samples = sample_distances(15.208225718218515, 2.5, 4, 0.05)
    assert samples[0] == 0 and samples[-1] == pytest.approx(12.708225718218515)
    assert max(b - a for a, b in zip(samples, samples[1:])) <= 0.2 + 1e-12
    with pytest.raises(ValueError):
        sample_distances(1, 2.5, 4, 0.05)


@pytest.mark.parametrize("second_depth", [10.0, 30.0])
def test_later_pose_new_track_rejects_even_when_initial_target_remains_supported(second_depth):
    calibration = CameraCalibration(
        40, 40, 20, 20, ((0, 0, 1, 1), (-1, 0, 0, 0), (0, -1, 0, 1.5), (0, 0, 0, 1))
    )
    policy = DepthPolicy(max_depth_m=25.0)
    temporal = TrackDepthFilter(source_id="rgb", model_version="model", depth_policy=policy)
    temporal.reset(episode_id="episode")
    provider = TrackedSurfaceProvider(front_from_rear_m=4, depth_policy=policy)

    def observe(index, second=False):
        depth = np.full((40, 40), 20.0, dtype=float)
        detections = [DetectionObservation("car", 0.9, PixelBox(0, 0, 18, 40), 1)]
        if second:
            depth[:, 20:] = second_depth
            detections.append(DetectionObservation("car", 0.8, PixelBox(22, 0, 40, 40), 2))
        frame = FrameBundle(
            "episode",
            index,
            index * 0.05,
            100.0,
            EgoPose(VehicleState(0, 0, 0, 0)),
            np.zeros((40, 40, 3), np.uint8),
            calibration,
            depth,
            index,
            100.0,
        )
        batch = DetectionBatch(
            ObservationMetadata("episode", index, index * 0.05, "rgb", "model"),
            tuple(detections),
            40,
            40,
            CallTiming(0),
        )
        tracks = temporal.update(frame, batch)
        return provider(frame, batch, tracks), tracks

    for i in range(3):
        observation, tracks = observe(i)
        require_support(observation, pose_index=0, sample_index=i, confirmation_window=3)
    assert observation.valid and tracks.tracks[0].confirmed
    observation, tracks = observe(3, True)
    assert tracks.tracks[0].confirmed and tracks.tracks[0].depth_valid
    assert not tracks.tracks[1].confirmed and not observation.clearance_valid
    with pytest.raises(ValueError, match="unsupported/unconfirmed"):
        require_support(observation, pose_index=1, sample_index=0, confirmation_window=3)
    observation, tracks = observe(4, True)
    assert tracks.tracks[1].confirmed
    if second_depth > 25:
        assert not tracks.tracks[1].depth_valid
        with pytest.raises(ValueError):
            require_support(observation, pose_index=1, sample_index=1, confirmation_window=3)
    else:
        assert observation.valid  # Later support must not erase the already-recorded rejection.


def test_only_initial_pose_gets_confirmation_grace():
    unknown = SimpleNamespace(valid=False)
    require_support(unknown, pose_index=0, sample_index=0, confirmation_window=3)
    with pytest.raises(ValueError):
        require_support(unknown, pose_index=1, sample_index=0, confirmation_window=3)
    with pytest.raises(ValueError):
        require_support(unknown, pose_index=0, sample_index=2, confirmation_window=3)


def test_survey_admission_rejection_precedes_any_live_function(monkeypatch, tmp_path):
    from scripts import qualify_issue41_approach as survey

    def reject(path):
        raise ValueError("unadmitted configuration")

    monkeypatch.setattr(survey, "frozen_governor_config", reject)
    monkeypatch.setattr(survey, "qualify", lambda *a: pytest.fail("Must not connect"))
    with pytest.raises(ValueError, match="unadmitted"):
        survey.main(["--route-s", "79", "--output", str(tmp_path / "run")])
    assert not (tmp_path / "run").exists()
