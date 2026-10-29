"""Regional evidence algebra and fail-closed canonical LiDAR assessment.

Road-return counts are diagnostic support, never a free-space certificate.
There is intentionally no LiDAR CLEAR producer until an occlusion/sampling
contract is supported. Composition can consume a validated regional producer
without demanding duplicate free-space evidence from every sensor.
"""

from dataclasses import dataclass
from enum import Enum

import numpy as np

from obstacle_perception.lidar import LidarSweep, validate_rigid_transform
from obstacle_perception.lidar_obstacles import (
    CLASS_OBSTACLE,
    CLASS_RAISED,
    CLASS_ROAD,
    EgoBody,
    LidarObstaclePolicy,
    extract_obstacles,
    remove_ground,
)
from planning.corridor import RouteGeometry


class RegionState(str, Enum):
    CLEAR = "CLEAR"
    OCCUPIED = "OCCUPIED"
    UNKNOWN = "UNKNOWN"


@dataclass(frozen=True)
class RegionReport:
    """One producer's complete, frame-bound report for the same region grid.

    CLEAR must originate in an independently supported positive-free producer.
    This data contract and its composition do not validate that producer.
    """

    source_id: str
    grid_id: str
    episode_id: str
    frame_id: int
    sim_time_s: float
    states: tuple[RegionState, ...]
    valid: bool = True


def compose_regions(
    reports, *, episode_id, frame_id, sim_time_s, region_count, grid_id, required_sources=()
):
    """Fresh OCCUPIED veto; one positive producer suffices for a region.

    Missing/stale required sensor health makes the result UNKNOWN. An UNKNOWN
    contributor cannot manufacture CLEAR; a genuinely CLEAR other producer can
    cover that region. Expired tracks and absent reports contribute nothing.
    """
    reports = tuple(reports)
    names = [r.source_id for r in reports]
    if region_count < 1 or len(names) != len(set(names)):
        raise ValueError("Positive region count and unique sources required")
    fresh = [
        r
        for r in reports
        if r.valid
        and r.grid_id == grid_id
        and len(r.states) == region_count
        and (r.episode_id, r.frame_id, r.sim_time_s) == (episode_id, frame_id, sim_time_s)
    ]
    if set(required_sources) - {r.source_id for r in fresh}:
        return (RegionState.UNKNOWN,) * region_count
    states = []
    for i in range(region_count):
        evidence = {r.states[i] for r in fresh}
        states.append(
            RegionState.OCCUPIED
            if RegionState.OCCUPIED in evidence
            else RegionState.CLEAR
            if RegionState.CLEAR in evidence
            else RegionState.UNKNOWN
        )
    return tuple(states)


def lidar_regions(
    sweep, *, episode_id, frame_id, sim_time_s, front_m, length_m=6.5, half_width_m=1.5, body=None
):
    """Assess the #115 straight ego-aligned grid without a new sensor path.

    Geometry is deliberately limited to the qualified 6.5 m / +/-1.5 m region.
    A bend needs route-swept regions rather than a silent straight approximation.
    Raw points remain unchanged. Any retained raised/obstacle point occupies its
    cell (no tracker expiry or cluster minimum can erase it). A shadow behind
    occupied evidence stays UNKNOWN. Unsupported/masked/empty/sparse cells never
    become CLEAR. Canonical ground thresholds and ego mask are unchanged.
    """
    if length_m != 6.5 or half_width_m != 1.5:
        raise ValueError("Only the qualified screening grid is supported")
    shape = (13, 3)
    states = np.full(shape, RegionState.UNKNOWN.value, dtype="U8")
    reasons = np.full(shape, "not_observed", dtype="U40")
    roads, occupied = np.zeros(shape, int), np.zeros(shape, int)

    def result(reason=None):
        if reason is not None:
            reasons[:] = reason
        return dict(
            states=states.tolist(),
            reasons=reasons.tolist(),
            road_counts=roads.tolist(),
            occupied_counts=occupied.tolist(),
            all_clear=bool((states == "CLEAR").all()),
            free_space_producer_supported=False,
        )

    if not isinstance(sweep, LidarSweep):
        return result("invalid_sweep")
    if (sweep.episode_id, sweep.frame_id, sweep.sim_time_s) != (episode_id, frame_id, sim_time_s):
        return result("source_mismatch_or_stale")
    try:
        validate_rigid_transform(sweep.sensor_to_ego)
        if not np.isfinite(sweep.points_xyzi).all():
            return result("invalid_points")
        policy = LidarObstaclePolicy()
        body = body or EgoBody(front_m=front_m)
        batch = extract_obstacles(
            sweep, RouteGeometry(((0.0, 0.0), (60.0, 0.0))), policy=policy, body=body
        )
        if not batch.valid:
            return result("invalid_or_sparse_sweep")
        ground = remove_ground(sweep, policy, body)
    except (ValueError, TypeError, AttributeError):
        return result("invalid_geometry")
    xyz = ground.points_xyz
    gap = xyz[:, 0] - front_m
    keep = (gap >= 0) & (gap < length_m) & (abs(xyz[:, 1]) < half_width_m)
    bins = np.floor(gap[keep] / 0.5).astype(int)
    strips = np.clip(np.floor(xyz[keep, 1] + half_width_m).astype(int), 0, 2)
    classes = ground.classes[keep]
    road = classes == CLASS_ROAD
    obj = np.isin(classes, (CLASS_RAISED, CLASS_OBSTACLE))
    np.add.at(roads, (bins[road], strips[road]), 1)
    np.add.at(occupied, (bins[obj], strips[obj]), 1)
    reasons[:] = "insufficient_positive_support"
    reasons[roads >= policy.clear_min_points] = "unsupported_free_space_contract"
    # Conservative full-width shadow: never extrapolate road behind an occluder.
    if occupied.any():
        first = np.where(occupied > 0)[0].min()
        reasons[first + 1 :] = "occluded_or_unproven"
    if body.margin_m > 0:
        reasons[0] = "partly_ego_masked"
    states[occupied > 0] = RegionState.OCCUPIED.value
    reasons[occupied > 0] = "occupied_return"
    return result()
