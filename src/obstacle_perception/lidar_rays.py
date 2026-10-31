"""CARLA first-blocking-return segments; sampled traversal is not voxel volume.

Zero-noise standard #115 ray_cast only. No missing ray is synthesized. All
segments are open at their measured terminal hit, clipped outside the ego mask.
CARLA traces pencil lines, not finite beams; traversing a voxel supplies a free
line witness, never a certificate for the voxel's surrounding unsampled volume.
"""

import math
from dataclasses import dataclass

import numpy as np

from obstacle_perception.lidar import LidarSweep, validate_rigid_transform
from obstacle_perception.lidar_obstacles import (
    CLASS_OBSTACLE,
    CLASS_RAISED,
    EgoBody,
    LidarObstaclePolicy,
    extract_obstacles,
    remove_ground,
)
from planning.corridor import RouteGeometry


def sampling(config, dt_s):
    """Exact 0.9.16 RoundHalfFromZero scan count and endpoint-inclusive lasers."""
    if not math.isfinite(dt_s) or dt_s <= 0:
        raise ValueError("Finite positive timestep required")
    n = math.floor(config.points_per_second * dt_s / config.channels + 0.5)
    if n < 1 or not config.full_sweep_per_tick(dt_s):
        raise ValueError("One complete nonempty scan per tick required")
    return dict(
        rays_per_channel=n,
        emitted_rays=n * config.channels,
        horizontal_step_deg=config.rotation_frequency_hz * config.horizontal_fov_deg * dt_s / n,
        vertical_step_deg=(config.upper_fov_deg - config.lower_fov_deg) / (config.channels - 1)
        if config.channels > 1
        else 0.0,
        beam_width_m=0.0,
        nonzero_volume_certified=False,
    )


def slab(origin, directions, low, high):
    """Vectorised segment/AABB intersection parameters, clipped to [0,1]."""
    t0 = np.zeros(len(directions))
    t1 = np.ones(len(directions))
    good = np.ones(len(directions), bool)
    for axis in range(3):
        d = directions[:, axis]
        parallel = abs(d) < 1e-15
        good &= ~(parallel & ((origin[axis] < low[axis]) | (origin[axis] > high[axis])))
        divisor = np.where(parallel, 1.0, d)
        a, b = (low[axis] - origin[axis]) / divisor, (high[axis] - origin[axis]) / divisor
        t0 = np.maximum(t0, np.where(parallel, -np.inf, np.minimum(a, b)))
        t1 = np.minimum(t1, np.where(parallel, np.inf, np.maximum(a, b)))
    return t0, t1, good & (t1 > t0)


@dataclass(frozen=True)
class FreeRaySegments:
    starts: np.ndarray
    ends: np.ndarray
    terminal_obstacles: np.ndarray
    valid: bool
    reason: str
    # This distinction is deliberately structural: no voxel CLEAR output exists.
    certifies_nonzero_volume: bool = False

    def supports_segment(self, start, end):
        """Positive line-segment evidence in measured coordinates, not a beam.

        Collinearity tolerance accounts only for float64 arithmetic; it is not
        a footprint/interpolation radius and cannot certify nearby obstacles.
        """
        a, b = np.asarray(start, float), np.asarray(end, float)
        if not self.valid or a.shape != (3,) or b.shape != (3,) or not np.isfinite([a, b]).all():
            return False
        d = self.ends - self.starts
        norm2 = (d * d).sum(1)
        usable = norm2 > 0
        divisor = np.where(usable, norm2, 1.0)
        ta = ((a - self.starts) * d).sum(1) / divisor
        tb = ((b - self.starts) * d).sum(1) / divisor
        error_a = np.linalg.norm(a - (self.starts + ta[:, None] * d), axis=1)
        error_b = np.linalg.norm(b - (self.starts + tb[:, None] * d), axis=1)
        tolerance = 32 * np.finfo(float).eps * max(1.0, np.linalg.norm(a), np.linalg.norm(b))
        return bool(
            (
                usable
                & (ta > 0)
                & (ta < 1)
                & (tb > 0)
                & (tb < 1)
                & (error_a <= tolerance)
                & (error_b <= tolerance)
            ).any()
        )


def first_return_segments(
    sweep,
    *,
    episode_id,
    frame_id,
    sim_time_s,
    roi_low,
    roi_high,
    body=None,
    noise_stddev_m=None,
    dropoff_general_rate=None,
    dropoff_zero_intensity=None,
    dt_s=0.05,
    acquisition_model=None,
):
    """No sensor/world API; origin and hits are already in rear-axle ego frame.

    Rig noise/dropoff settings must be explicitly supplied from trusted capture
    provenance. The standard point buffer alone cannot establish those settings.
    Missing/no-hit/dropped emission identities are not present in that buffer.
    """
    empty = np.empty((0, 3), float)

    def invalid(reason):
        return FreeRaySegments(empty, empty, empty, False, reason)

    if acquisition_model != "carla-0.9.16-ray_cast-first-blocking-hit":
        return invalid("unverified_acquisition_model")
    if not isinstance(sweep, LidarSweep):
        return invalid("invalid_sweep")
    if (sweep.episode_id, sweep.frame_id, sweep.sim_time_s) != (episode_id, frame_id, sim_time_s):
        return invalid("source_mismatch_or_stale")
    if (noise_stddev_m, dropoff_general_rate, dropoff_zero_intensity) != (0.0, 0.0, 0.0):
        return invalid("unsupported_sensor_semantics")
    try:
        matrix = validate_rigid_transform(sweep.sensor_to_ego)
        sampling(sweep.config, dt_s)
        if not np.isfinite(sweep.points_xyzi).all():
            return invalid("invalid_points")
        body = body or EgoBody()
        policy = LidarObstaclePolicy()
        if not extract_obstacles(
            sweep, RouteGeometry(((0, 0), (60, 0))), policy=policy, body=body
        ).valid:
            return invalid("invalid_or_sparse_sweep")
        low, high = np.asarray(roi_low, float), np.asarray(roi_high, float)
        if (
            low.shape != (3,)
            or high.shape != (3,)
            or not np.isfinite([low, high]).all()
            or (low >= high).any()
        ):
            return invalid("invalid_roi")
        origin = matrix[:3, 3]
        points = sweep.points_xyzi[:, :3].astype(float)
        direction = points - origin
        t0, t1, keep = slab(origin, direction, low, high)
        # Reject terminal hits in the inflated self box. Where the sensor starts
        # inside that padding, preserve only the segment AFTER its mask exit.
        margin = body.margin_m
        mask_low = np.array([body.rear_m - margin, -body.half_width_m - margin, -np.inf])
        mask_high = np.array(
            [body.front_m + margin, body.half_width_m + margin, body.height_m + 2 * margin]
        )
        terminal_mask = ((points >= mask_low) & (points <= mask_high)).all(1)
        _, mask_end, mask_cross = slab(origin, direction, mask_low, mask_high)
        keep &= ~terminal_mask
        t0 = np.where(mask_cross, np.maximum(t0, mask_end), t0)
        t1 = np.minimum(t1, np.nextafter(1.0, 0.0))
        keep &= t1 > t0
        starts = origin + direction[keep] * t0[keep, None]
        ends = origin + direction[keep] * t1[keep, None]
        ground = remove_ground(sweep, policy, body)
        hits = ground.points_xyz[np.isin(ground.classes, (CLASS_RAISED, CLASS_OBSTACLE))]
        return FreeRaySegments(starts, ends, hits, True, "first_blocking_return_segments")
    except (ValueError, TypeError, AttributeError):
        return invalid("invalid_geometry")


def traversal_grid(segments, low, high, cell_m):
    """Exact DDA through a declared diagnostic voxel grid, no ray-count CLEAR.

    Counts indicate positive free-line witnesses, not free voxel volumes.
    OCCUPIED terminal returns override that support. All other protected voxel
    states remain UNKNOWN: pencil lines have zero area/volume at every grid size.
    """
    low, high, cell = np.asarray(low, float), np.asarray(high, float), np.asarray(cell_m, float)
    if (
        low.shape != (3,)
        or high.shape != (3,)
        or cell.shape != (3,)
        or not np.isfinite([low, high, cell]).all()
        or (high <= low).any()
        or (cell <= 0).any()
    ):
        raise ValueError("Finite ordered grid and positive cell dimensions required")
    shape = tuple(np.ceil((high - low) / cell).astype(int))
    if np.prod(shape) > 2_000_000:
        raise ValueError("Bounded grid required")
    support = np.zeros(shape, np.int32)
    occupied = np.zeros(shape, bool)
    if segments.valid and len(segments.starts):
        a, b = segments.starts, segments.ends
        d = b - a
        # A midpoint of each exact plane-to-plane interval identifies its voxel;
        # every crossed grid plane advances at least one axis. Endpoints alone
        # cannot paint voxels past a terminal hit.
        t = np.zeros(len(a))
        end = np.ones(len(a))
        active = np.ones(len(a), bool)
        for _ in range(sum(shape) + 4):
            ids = np.flatnonzero(active)
            if not len(ids):
                break
            probe = np.nextafter(t[ids], np.inf)
            xyz = a[ids] + probe[:, None] * d[ids]
            index = np.floor((xyz - low) / cell).astype(int)
            # Floating boundary points are assigned in the direction of travel.
            boundary = (xyz - low) / cell
            on = np.isclose(boundary, np.round(boundary), rtol=0, atol=1e-11)
            index = np.where(on & (d[ids] < 0), np.round(boundary).astype(int) - 1, index)
            next_planes = low + (index + (d[ids] >= 0)) * cell
            divisor = np.where(abs(d[ids]) < 1e-15, 1.0, d[ids])
            crossings = (next_planes - a[ids]) / divisor
            crossings = np.where(abs(d[ids]) < 1e-15, np.inf, crossings)
            crossings = np.where(crossings > t[ids, None] + 1e-13, crossings, np.inf)
            nxt = np.minimum(crossings.min(1), end[ids])
            mid = a[ids] + ((t[ids] + nxt) / 2)[:, None] * d[ids]
            ijk = np.floor((mid - low) / cell).astype(int)
            inside = ((ijk >= 0) & (ijk < np.array(shape))).all(1) & (nxt > t[ids])
            np.add.at(support, tuple(ijk[inside].T), 1)
            t[ids] = nxt
            active[ids] = nxt < end[ids] - 1e-12
        else:
            raise RuntimeError("DDA bound exceeded")
    if segments.valid and len(segments.terminal_obstacles):
        hit = segments.terminal_obstacles
        inside = ((hit >= low) & (hit < high)).all(1)
        ijk = np.floor((hit[inside] - low) / cell).astype(int)
        occupied[tuple(ijk.T)] = True
    state = np.where(occupied, "OCCUPIED", "UNKNOWN")
    return dict(
        traversal_counts=support,
        states=state,
        occupied=occupied,
        certifies_nonzero_volume=False,
        positive_clear_prefix_m=0.0,
    )
