"""Synthetic regional composition assertions; these are not recorded CLEAR claims."""

from dataclasses import replace

import numpy as np
import pytest

from autonomy.regional_clearance import RegionReport, compose_regions, lidar_regions
from autonomy.regional_clearance import RegionState as S
from obstacle_perception.lidar_synthetic import Scene, SceneBox, synthetic_sweep


def report(source, states):
    return RegionReport(source, "synthetic-grid", "e", 2, 0.1, tuple(states))


def compose(*reports, **changes):
    arguments = dict(
        episode_id="e",
        frame_id=2,
        sim_time_s=0.1,
        region_count=2,
        grid_id="synthetic-grid",
        required_sources=("rgb", "lidar"),
    )
    arguments.update(changes)
    return compose_regions(reports, **arguments)


def test_regional_positive_support_does_not_require_duplicate_free_evidence():
    # Test doubles stand for independently validated free producers; LiDAR does
    # NOT currently emit these CLEAR reports from road counts.
    assert compose(report("lidar", [S.CLEAR, S.UNKNOWN]), report("rgb", [S.UNKNOWN, S.CLEAR])) == (
        S.CLEAR,
        S.CLEAR,
    )


def test_occupied_veto_and_missing_expired_evidence_never_clear():
    clear = report("lidar", [S.CLEAR, S.CLEAR])
    assert compose(clear, report("rgb", [S.OCCUPIED, S.UNKNOWN])) == (S.OCCUPIED, S.CLEAR)
    assert (
        compose(report("lidar", [S.UNKNOWN] * 2), report("rgb", [S.UNKNOWN] * 2))
        == (S.UNKNOWN,) * 2
    )
    assert compose(clear) == (S.UNKNOWN,) * 2
    with pytest.raises(ValueError):
        compose(clear, clear)


@pytest.mark.parametrize(
    "change",
    [
        dict(frame_id=1),
        dict(frame_id=3),
        dict(episode_id="other"),
        dict(sim_time_s=0.2),
        dict(valid=False),
        dict(grid_id="different"),
    ],
)
def test_mismatched_required_producer_invalidates_composition(change):
    assert (
        compose(report("rgb", [S.CLEAR] * 2), replace(report("lidar", [S.CLEAR] * 2), **change))
        == (S.UNKNOWN,) * 2
    )


def assessment(sweep, **changes):
    args = dict(episode_id="e", frame_id=2, sim_time_s=0.1, front_m=3.8)
    args.update(changes)
    return lidar_regions(sweep, **args)


def sweep(scene=None):
    return synthetic_sweep(scene or Scene(), episode_id="e", frame_id=2, sim_time_s=0.1)


def test_visible_synthetic_road_alone_is_not_a_free_space_contract():
    observed = assessment(sweep())
    assert np.asarray(observed["road_counts"]).sum() > 0
    assert not observed["all_clear"] and not observed["free_space_producer_supported"]
    assert "CLEAR" not in np.asarray(observed["states"])


def test_synthetic_occupied_returns_override_road_and_shadow_is_not_clear():
    result = assessment(sweep(Scene(boxes=(SceneBox(7.0, 0.0, 1.0, 1.0, 1.5),))))
    assert np.asarray(result["occupied_counts"]).sum() > 0
    assert "OCCUPIED" in np.asarray(result["states"])
    assert not result["all_clear"]
    assert "CLEAR" not in np.asarray(result["states"])


@pytest.mark.parametrize(
    "change", [dict(frame_id=1), dict(frame_id=3), dict(sim_time_s=0.15), dict(episode_id="other")]
)
def test_stale_future_and_mismatched_sweep_are_unknown(change):
    result = assessment(sweep(), **change)
    assert np.all(np.asarray(result["states"]) == "UNKNOWN")


def test_sparse_empty_bad_transform_and_masked_region_are_not_clear():
    original = sweep()
    for points in [np.empty((0, 4), np.float32), original.points_xyzi[:5]]:
        result = assessment(replace(original, points_xyzi=points))
        assert np.all(np.asarray(result["states"]) == "UNKNOWN")
    # Defensive consumer check on an adapter-corrupted object, bypassing dataclass validation.
    broken = sweep()
    object.__setattr__(broken, "sensor_to_ego", np.zeros((4, 4)))
    assert np.all(np.asarray(assessment(broken)["states"]) == "UNKNOWN")
    valid = assessment(original)
    assert valid["reasons"][0] == ["partly_ego_masked"] * 3


def test_explicit_synthetic_road_behind_occluder_cannot_clear(monkeypatch):
    from types import SimpleNamespace

    from autonomy import regional_clearance as module
    from obstacle_perception.lidar_obstacles import CLASS_OBSTACLE, CLASS_ROAD

    # Deliberately inconsistent ray/road observations exercise the conservative
    # shadow rule. These points are a synthetic unit test, never a recorded run.
    points = np.array([[4.55, 0., .7], [4.55, 0., 0.], [4.56, 0., 0.],
                       [7.05, 0., 0.], [7.06, 0., 0.]])
    ground = SimpleNamespace(points_xyz=points,
             classes=np.array([CLASS_OBSTACLE, CLASS_ROAD, CLASS_ROAD, CLASS_ROAD, CLASS_ROAD]))
    monkeypatch.setattr(module, "remove_ground", lambda *args: ground)
    result = assessment(sweep())
    assert result["road_counts"][1][1] == 2
    assert result["states"][1][1] == "OCCUPIED"
    assert result["road_counts"][6][1] == 2
    assert result["states"][6][1] == "UNKNOWN"
    assert result["reasons"][6][1] == "occluded_or_unproven"
