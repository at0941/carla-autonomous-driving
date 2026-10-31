"""Real sensor regression: preserve true-car evidence and fail closed on new tracks.

These tests do not claim the learned false positive has been fixed. They prevent
silently accepting a suppression rule or bypassing the real all-track guard.
"""

import hashlib
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from autonomy.baseline_operation import frozen_governor_config
from autonomy.interfaces import CameraCalibration, EgoPose, FrameBundle, LaneGraph
from autonomy.obstacle_policy import TrackedGovernancePolicy
from autonomy.surface_provider import TrackedSurfaceProvider
from navigation_control.types import ControlCommand, VehicleState
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.tracking import TrackDepthFilter, TrackPolicy
from obstacle_perception.types import (
    CallTiming,
    DetectionBatch,
    DetectionObservation,
    ObservationMetadata,
    PixelBox,
)
from planning.speed_governor import SpeedGovernor

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT / "docs/evidence/issue41-recovery-20261026/perception-fp-20261027"


def observations():
    record = json.loads((EVIDENCE / "sensor-case.json").read_text())
    file = EVIDENCE / record["array_file"]
    assert hashlib.sha256(file.read_bytes()).hexdigest() == record["array_sha256"]
    with np.load(file, allow_pickle=False) as arrays:
        for row in record["frames"]:
            frame_id = row["frame_id"]
            frame = FrameBundle(
                row["batch"]["metadata"]["episode_id"],
                frame_id,
                row["sim_time_s"],
                row["received_monotonic_s"],
                EgoPose(VehicleState(**row["ego"]["state"]), row["ego"]["z_m"]),
                arrays[f"{frame_id}_rgb"],
                CameraCalibration(**record["calibration"]),
                arrays[f"{frame_id}_depth"],
                frame_id,
                row["capture_started_monotonic_s"],
            )
            b = row["batch"]
            batch = DetectionBatch(
                ObservationMetadata(**b["metadata"]),
                tuple(
                    DetectionObservation(
                        d["class_name"], d["confidence"], PixelBox(**d["box"]), d["track_id"]
                    )
                    for d in b["detections"]
                ),
                b["image_width"],
                b["image_height"],
                CallTiming(**b["timing"]),
            )
            yield frame, batch


def tracker_and_provider():
    profile = json.loads((EVIDENCE / "sensor-case.json").read_text())["profile"]
    temporal = TrackDepthFilter(
        source_id="front-rgbd",
        model_version=profile["detector"]["model_sha256"],
        policy=TrackPolicy(**profile["track_policy"]),
        depth_policy=DepthPolicy(**profile["depth_policy"]),
    )
    provider = TrackedSurfaceProvider(
        front_from_rear_m=3.811515752129033, depth_policy=DepthPolicy(**profile["depth_policy"])
    )
    return temporal, provider


def test_recorded_true_car_stays_confirmed_and_new_false_positive_is_not_association_merge():
    samples = list(observations())
    temporal, provider = tracker_and_provider()
    temporal.reset(episode_id=samples[0][0].episode_id)
    for frame, batch in samples:
        tracks = temporal.update(frame, batch)
        observation = provider(frame, batch, tracks)
        by_id = {t.identity.track_id: t for t in tracks.tracks}
        if frame.frame_id >= 27145:
            assert by_id[1].confirmed and by_id[1].current and by_id[1].depth_valid
        if frame.frame_id == 27146:
            assert by_id[2].current and not by_id[2].confirmed
            assert not observation.valid and not observation.clearance_valid
        if frame.frame_id == 27147:
            assert by_id[2].confirmed and by_id[2].depth_valid
            assert observation.valid and not observation.clearance_valid


class RecordingController:
    def reset(self):
        pass

    def __call__(self, frame, target, dt):
        return ControlCommand(0, 0.2 if target > 0 else 0, 0 if target > 0 else 1)


def test_real_policy_holds_on_new_track_and_cannot_resume_from_later_confirmation():
    samples = list(observations())
    temporal, provider = tracker_and_provider()
    policy = TrackedGovernancePolicy(
        temporal,
        SpeedGovernor(frozen_governor_config(ROOT / "configs/mission_baseline.json")),
        provider,
        RecordingController(),
        dt_s=0.05,
    )
    policy.reset(episode_id=samples[0][0].episode_id, graph=LaneGraph((), ()))
    commands = [policy.evaluate(frame, batch, fresh=True, ready=True) for frame, batch in samples]
    assert commands[1].throttle > 0  # Real target already confirmed.
    assert all(c.throttle == 0 and c.brake == 1 for c in commands[2:])
    assert policy.last_target_mps == 0


@pytest.mark.parametrize("invalid_depth", [None, float("nan")])
def test_invalid_sensor_evidence_cannot_authorise_clearance(invalid_depth):
    samples = list(observations())
    temporal, provider = tracker_and_provider()
    temporal.reset(episode_id=samples[0][0].episode_id)
    for frame, batch in samples[:2]:
        temporal.update(frame, batch)
    frame, batch = samples[2]
    frame = replace(
        frame,
        depth_m=None if invalid_depth is None else np.full_like(frame.depth_m, invalid_depth),
        depth_frame_id=None if invalid_depth is None else frame.frame_id,
    )
    tracks = temporal.update(frame, batch)
    observation = provider(frame, batch, tracks)
    assert not observation.valid and not observation.clearance_valid


def test_simple_crop_confirmation_is_rejected_because_real_car_also_disappears():
    rows = json.loads((EVIDENCE / "crop-probe.json").read_text())["rows"]
    assert any(r["track_id"] == 1 and not r["predictions"] for r in rows)
    assert any(r["track_id"] == 2 and not r["predictions"] for r in rows)
