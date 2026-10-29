"""Conservative RGB-D ray coverage; no ground extrapolation or simulator truth.

A supplied metric error bound and protected geometry are prerequisites, not
inferred from a median calibration error. No production default certifies them.
"""

import math
from dataclasses import dataclass
from itertools import product

import numpy as np

from autonomy.obstacle_policy import CorridorObservation
from geometry.camera import ego_point_to_pixel
from geometry.transforms import ego_to_world_matrix, inverse_rigid
from planning.restart_envelope import RestartEnvelope


@dataclass(frozen=True)
class CoverageResult:
    valid_clear: bool
    reason: str
    required_pixels: int = 0


@dataclass(frozen=True)
class RestartGeometry:
    """Measured vehicle/safety geometry, in metres; no assumed ground height.

    z bounds are a supported world-frame protected height interval. They must
    include all collision-relevant vehicle heights; terrain extrapolation is
    not an acceptable source. None means geometry unavailable.
    """

    front_from_rear_m: float
    half_width_m: float
    safety_expansion_m: float
    z_bounds_world_m: tuple[float, float] | None

    def __post_init__(self):
        for value in (self.front_from_rear_m, self.half_width_m, self.safety_expansion_m):
            if isinstance(value, bool) or not math.isfinite(value) or value < 0:
                raise ValueError("Geometry must be finite nonnegative metres")
        if self.front_from_rear_m == 0 or self.half_width_m == 0:
            raise ValueError("Vehicle dimensions must be positive")
        if self.z_bounds_world_m is not None:
            lo, hi = self.z_bounds_world_m
            if not all(math.isfinite(v) for v in (lo, hi)) or lo >= hi:
                raise ValueError("Invalid protected height interval")


def restart_boxes(route, frame, geometry, governor, dt_s, *, physical_acceleration_bound_mps2=None):
    """World AABBs conservatively enclosing the forward swept polyline.

    Full lateral expansion at BOTH segment ends covers outer bend joins.
    AABBs over-cover bends intentionally. Partial route/end coverage is unknown.
    Horizon includes physical acceleration during response, braking and margin.
    The governor target ramp is not a physical bound; absent a supported bound
    this older sufficient volume criterion cannot authorize release.
    """
    if geometry.z_bounds_world_m is None or physical_acceleration_bound_mps2 is None:
        return (), None
    state = frame.ego.state
    start = route.project(state.x_m, state.y_m).s_m + geometry.front_from_rear_m
    envelope = RestartEnvelope(
        stopped_speed_mps=max(.1, state.speed_mps), dt_s=dt_s,
        response_s=governor.config.response_budget_s,
        deceleration_mps2=governor.config.deceleration_mps2,
        margin_m=governor.config.stop_margin_m,
        physical_acceleration_bound_mps2=physical_acceleration_bound_mps2)
    distance = envelope.required_clearance_m
    end = start + distance
    if end > route.length_m:
        return (), None
    width = geometry.half_width_m + geometry.safety_expansion_m
    boxes = []
    for i, length in enumerate(route.lengths):
        lo, hi = max(start, route.arc[i]), min(end, route.arc[i] + length)
        if hi <= lo:
            continue
        a = route.points[i] + (lo - route.arc[i]) * route.tangents[i]
        b = route.points[i] + (hi - route.arc[i]) * route.tangents[i]
        # Reuse the existing corridor segment tangent/normal representation.
        corners = np.array([a + width * route.normals[i], a - width * route.normals[i],
                            b + width * route.normals[i], b - width * route.normals[i]])
        minimum, maximum = corners.min(axis=0), corners.max(axis=0)
        boxes.append(((*minimum, geometry.z_bounds_world_m[0]),
                      (*maximum, geometry.z_bounds_world_m[1])))
    # A square conservatively encloses each existing round corridor join.
    for vertex, arc in zip(route.points[1:-1], route.arc[1:-1]):
        if start <= arc <= end:
            boxes.append(((*(vertex - width), geometry.z_bounds_world_m[0]),
                          (*(vertex + width), geometry.z_bounds_world_m[1])))
    return tuple(boxes), distance


class DepthCoverage:
    """Observe a conservative superset of each protected volume.

    Every pixel in the full projected bounding rectangle must see beyond the
    FARTHEST corner plus a supplied axial error bound. This deliberately avoids
    labelling hidden ground/side parts free using sparse sample rays. Ground at
    nearer depth, occluders, partial FOV and unsupported depth all fail closed.
    This sufficient criterion is conservative, not a complete free-space model;
    ordinary road views may remain unknown. It is NOT live validated.
    """

    def __init__(self, *, axial_error_bound_m=None, max_depth_m=25.):
        if axial_error_bound_m is not None and (
            isinstance(axial_error_bound_m, bool) or not math.isfinite(axial_error_bound_m)
            or axial_error_bound_m < 0
        ):
            raise ValueError("Axial error bound must be finite nonnegative metres")
        if not math.isfinite(max_depth_m) or not 0 < max_depth_m <= 25:
            raise ValueError("Coverage cannot exceed the admitted 25 m depth")
        self.error = axial_error_bound_m
        self.max_depth = max_depth_m

    def evaluate(self, frame, metadata, boxes):
        if (metadata.episode_id, metadata.frame_id, metadata.sim_time_s) != (
            frame.episode_id, frame.frame_id, frame.sim_time_s
        ):
            return CoverageResult(False, "source_mismatch")
        if frame.depth_m is None:
            return CoverageResult(False, "missing_depth")
        if frame.depth_frame_id != frame.frame_id:
            return CoverageResult(False, "depth_frame_mismatch")
        if self.error is None:
            return CoverageResult(False, "unsupported_depth_uncertainty")
        if not boxes:
            return CoverageResult(False, "unsupported_geometry")
        depth = frame.depth_m
        if depth.shape != frame.rgb.shape[:2]:
            return CoverageResult(False, "depth_dimensions_mismatch")
        s = frame.ego.state
        world_to_ego = inverse_rigid(ego_to_world_matrix(s.x_m, s.y_m, s.yaw_rad, frame.ego.z_m))
        ego_to_optical = inverse_rigid(frame.calibration.camera_to_ego)
        required = 0
        for minimum, maximum in boxes:
            minimum, maximum = np.asarray(minimum), np.asarray(maximum)
            if (minimum.shape != (3,) or maximum.shape != (3,)
                    or not np.isfinite([minimum, maximum]).all()
                    or (minimum >= maximum).any()):
                return CoverageResult(False, "unsupported_geometry")
            corners = np.array(list(product(*zip(minimum, maximum))))
            ego = np.c_[corners, np.ones(8)] @ world_to_ego.T
            optical = ego @ ego_to_optical.T
            if (optical[:, 2] <= 0).any():
                return CoverageResult(False, "outside_fov")
            uv = np.array([ego_point_to_pixel(p[:3], frame.calibration) for p in ego])
            # Include the full pixel footprint intersecting the projection.
            x0, y0 = np.floor(uv.min(axis=0)).astype(int)
            x1, y1 = np.ceil(uv.max(axis=0)).astype(int)
            if x0 < 0 or y0 < 0 or x1 >= depth.shape[1] or y1 >= depth.shape[0]:
                return CoverageResult(False, "outside_fov")
            roi = depth[y0:y1+1, x0:x1+1]
            required += roi.size
            if roi.size == 0 or not np.isfinite(roi).all() or (roi <= 0).any():
                return CoverageResult(False, "invalid_depth", required)
            if (roi >= self.max_depth).any():
                return CoverageResult(False, "unsupported_depth", required)
            near, far = optical[:, 2].min(), optical[:, 2].max()
            if (roi + self.error < near).any():
                return CoverageResult(False, "occluded", required)
            if ((roi - self.error <= far) & (roi + self.error >= near)).any():
                return CoverageResult(False, "occupied_or_uncertain", required)
        return CoverageResult(True, "observed_free", required)


class ClearanceCoverageProvider:
    """Compose independent coverage with an existing supported obstacle provider.

    No-gap is clear only when coverage succeeds. All-track invalidity is checked
    here and again in TrackedGovernancePolicy. Freshness is enforced by the
    existing stack gate before AND after this call, not relabelled by coverage.
    """

    def __init__(self, obstacle_provider, route, geometry, governor, coverage, *, dt_s,
                 physical_acceleration_bound_mps2=None):
        if not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError("Timestep must be finite positive seconds")
        RestartEnvelope(physical_acceleration_bound_mps2=physical_acceleration_bound_mps2)
        self.physical_acceleration_bound_mps2 = physical_acceleration_bound_mps2
        self.obstacle_provider, self.route, self.geometry = obstacle_provider, route, geometry
        self.governor, self.coverage, self.dt_s = governor, coverage, dt_s
        self.last_coverage = CoverageResult(False, "not_observed")

    def __call__(self, frame, batch, tracks):
        observation = self.obstacle_provider(frame, batch, tracks)
        self.last_coverage = CoverageResult(False, "blocking_or_invalid_tracks")
        if observation.metadata != batch.metadata:
            raise ValueError("Corridor observation source mismatch")
        if observation.obstacle_gap_m is not None:
            return observation
        if (not batch.valid or tracks.expired or tracks.untracked
                or any(not (t.confirmed and t.current and t.depth_valid)
                       or t.metadata != batch.metadata for t in tracks.tracks)):
            return CorridorObservation(batch.metadata, False, None, None)
        if len(tracks.tracks) != len(batch.detections):
            return CorridorObservation(batch.metadata, False, None, None)
        for track in tracks.tracks:
            detection = track.detection
            if (detection not in batch.detections or detection.track_id is None
                    or track.identity != batch.metadata.track_identity(detection.track_id)):
                return CorridorObservation(batch.metadata, False, None, None)
        # A nonempty unsupported observation cannot become clear by this wrapper.
        if batch.detections and not observation.valid:
            return observation
        if self.physical_acceleration_bound_mps2 is None:
            self.last_coverage = CoverageResult(False, "unsupported_restart_envelope")
            return CorridorObservation(batch.metadata, False, None, None)
        boxes, horizon = restart_boxes(self.route, frame, self.geometry, self.governor, self.dt_s,
            physical_acceleration_bound_mps2=self.physical_acceleration_bound_mps2)
        self.last_coverage = self.coverage.evaluate(frame, batch.metadata, boxes)
        return CorridorObservation(batch.metadata, self.last_coverage.valid_clear, None,
                                   horizon if self.last_coverage.valid_clear else None,
                                   self.last_coverage.valid_clear)
