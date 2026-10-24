"""Bounded all-track surface observation used by first-stop integration.

This extracts the measured approach scripts' point-to-front-offset arithmetic.
It is not a full footprint/corridor coverage estimator. Every detected object
is treated as potentially blocking; empty/missing evidence never means clear.
The baseline admission factory must still admit the exact operating scope.
"""

import math

from autonomy.obstacle_policy import CorridorObservation
from obstacle_perception.box_depth import DepthPolicy, estimate_batch_depth


class TrackedSurfaceProvider:
    """Current confirmed aligned depths only; no tracker-history gap substitution.

    The longitudinal surface point is appropriate only to the independently
    reviewed bounded straight-approach scope. It does not establish a complete
    obstacle extent, arbitrary-bend distance, empty-road visibility or clearance.
    """

    def __init__(self, *, front_from_rear_m, depth_policy):
        if (
            isinstance(front_from_rear_m, bool)
            or not math.isfinite(front_from_rear_m)
            or front_from_rear_m <= 0
        ):
            raise ValueError("Front offset must be positive finite metres")
        if not isinstance(depth_policy, DepthPolicy):
            raise TypeError("An explicit DepthPolicy is required")
        self.front_from_rear_m = front_from_rear_m
        self.depth_policy = depth_policy
        self.last_reason = "not_observed"

    def __call__(self, frame, batch, tracks):
        metadata = batch.metadata
        if (metadata.episode_id, metadata.frame_id, metadata.sim_time_s) != (
            frame.episode_id, frame.frame_id, frame.sim_time_s
        ):
            raise ValueError("Surface observation source mismatch")

        def unknown(reason):
            self.last_reason = reason
            return CorridorObservation(metadata, False, None, None, False)

        if not batch.valid or frame.depth_m is None:
            return unknown("invalid_or_missing_sensor")
        if not batch.detections:
            return unknown("no_independent_clearance_evidence")
        if tracks.expired or tracks.untracked:
            return unknown("unknown_or_expired_track")
        if len(tracks.tracks) != len(batch.detections):
            return unknown("incomplete_track_association")
        by_id = {t.identity.track_id: t for t in tracks.tracks}
        if len(by_id) != len(tracks.tracks):
            return unknown("duplicate_track_association")
        for detection in batch.detections:
            track = by_id.get(detection.track_id)
            if track is None or track.metadata != metadata or track.detection != detection:
                return unknown("track_source_mismatch")
            if track.identity != metadata.track_identity(detection.track_id):
                return unknown("track_identity_mismatch")
            if not (track.confirmed and track.current and track.depth_valid):
                return unknown("unconfirmed_or_invalid_depth")
        estimates = estimate_batch_depth(frame, batch, self.depth_policy)
        if any(not estimate.valid for estimate in estimates):
            return unknown("invalid_current_depth")
        # Use the current image's depth, never a more distant robust history.
        gap = min(estimate.point_ego_m[0] for estimate in estimates) - self.front_from_rear_m
        self.last_reason = "bounded_surface_only"
        return CorridorObservation(metadata, True, gap, gap, False)
