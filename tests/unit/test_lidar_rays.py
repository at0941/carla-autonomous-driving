"""First-return and synthetic hidden-object counterexamples, not live captures."""

from dataclasses import replace

import numpy as np
import pytest

from obstacle_perception.lidar import LidarConfig
from obstacle_perception.lidar_rays import (
    FreeRaySegments,
    first_return_segments,
    sampling,
    traversal_grid,
)
from obstacle_perception.lidar_synthetic import Scene, synthetic_sweep


def one_ray(start=(0.0, 0.5, 0.5), end=(2.0, 0.5, 0.5), hits=()):
    return FreeRaySegments(
        np.array([start]), np.array([end]), np.array(hits).reshape(-1, 3), True, "synthetic"
    )


def test_free_segment_stops_before_hit_and_does_not_widen_into_beam():
    ray = one_ray()
    assert ray.supports_segment((0.2, 0.5, 0.5), (1.9, 0.5, 0.5))
    assert not ray.supports_segment((0.2, 0.5, 0.5), (2.0, 0.5, 0.5))
    assert not ray.supports_segment((2.1, 0.5, 0.5), (2.5, 0.5, 0.5))
    assert not ray.supports_segment((0.2, 0.500001, 0.5), (1.9, 0.500001, 0.5))
    assert not ray.certifies_nonzero_volume


def test_dda_carves_only_sampled_pre_hit_cells_and_occupied_vetoes():
    g = traversal_grid(
        one_ray(end=(1.8, 0.5, 0.5), hits=[(1.8, 0.5, 0.5)]), [0, 0, 0], [4, 1, 1], [1, 1, 1]
    )
    assert g["traversal_counts"][:, 0, 0].tolist() == [1, 1, 0, 0]
    assert g["states"][:, 0, 0].tolist() == ["UNKNOWN", "OCCUPIED", "UNKNOWN", "UNKNOWN"]
    assert not g["certifies_nonzero_volume"]
    empty = replace(one_ray(), starts=np.empty((0, 3)), ends=np.empty((0, 3)))
    assert not traversal_grid(empty, [0, 0, 0], [4, 1, 1], [1, 1, 1])["traversal_counts"].any()


@pytest.mark.parametrize(
    "a,b",
    [
        ((3.9, 0.5, 0.5), (0.1, 0.5, 0.5)),
        ((0.1, 0.1, 0.1), (3.9, 0.9, 0.9)),
        ((0.5, 0.5, 0.5), (0.5, 0.5, 0.9)),
    ],
)
def test_dda_reverse_diagonal_and_parallel(a, b):
    grid = traversal_grid(one_ray(a, b), [0, 0, 0], [4, 1, 1], [1, 1, 1])
    assert grid["traversal_counts"].sum() >= 1
    assert not np.any(grid["states"] == "CLEAR")


def args(sweep):
    return dict(
        episode_id=sweep.episode_id,
        frame_id=sweep.frame_id,
        sim_time_s=sweep.sim_time_s,
        roi_low=[3.8, -1.5, 0.0],
        roi_high=[10.3, 1.5, 1.48],
        noise_stddev_m=0.0,
        dropoff_general_rate=0.0,
        dropoff_zero_intensity=0.0,
        acquisition_model="carla-0.9.16-ray_cast-first-blocking-hit",
    )


def test_valid_sweep_gives_free_rays_without_ego_masked_or_post_hit_space():
    sweep = synthetic_sweep(Scene(), episode_id="e", frame_id=2, sim_time_s=0.1)
    result = first_return_segments(sweep, **args(sweep))
    assert result.valid and len(result.starts) > 0
    # Central inflated-body prefix is never carved.
    assert not (
        (result.starts[:, 0] < 4.1 - 1e-12) & (abs(result.starts[:, 1]) < 1.35 - 1e-12)
    ).any()
    assert not result.certifies_nonzero_volume


@pytest.mark.parametrize(
    "change",
    [
        dict(frame_id=1),
        dict(frame_id=3),
        dict(sim_time_s=0.15),
        dict(episode_id="other"),
        dict(noise_stddev_m=0.01),
        dict(acquisition_model=None),
    ],
)
def test_stale_future_bad_noise_or_unverified_source_cannot_carve(change):
    sweep = synthetic_sweep(Scene(), episode_id="e", frame_id=2, sim_time_s=0.1)
    options = args(sweep)
    options.update(change)
    assert not first_return_segments(sweep, **options).valid


def test_sparse_bad_transform_and_no_return_do_not_carve():
    sweep = synthetic_sweep(Scene(), episode_id="e", frame_id=2, sim_time_s=0.1)
    for n in (0, 5):
        sparse = replace(sweep, points_xyzi=sweep.points_xyzi[:n])
        assert not first_return_segments(sparse, **args(sparse)).valid
    object.__setattr__(sweep, "sensor_to_ego", np.zeros((4, 4)))
    assert not first_return_segments(sweep, **args(sweep)).valid


def test_exact_sampling_and_constructive_unsampled_collision_volume():
    config = LidarConfig(channels=128, points_per_second=1280000, lower_fov_deg=-85.0)
    model = sampling(config, 0.05)
    assert model["rays_per_channel"] == 500
    assert model["horizontal_step_deg"] == pytest.approx(0.72)
    assert model["vertical_step_deg"] == pytest.approx(95 / 127)
    az = np.radians(np.arange(500) * 0.72 - 180)
    el = np.radians(np.linspace(10, -85, 128))
    directions = np.stack(
        np.broadcast_arrays(
            np.cos(el[:, None]) * np.cos(az),
            np.cos(el[:, None]) * np.sin(az),
            np.sin(el[:, None]) + np.zeros((128, 500)),
        ),
        axis=-1,
    ).reshape(-1, 3)
    # Explicit synthetic sphere centred between adjacent beams, within the
    # collision-relevant near region. Its radius follows from distance to EVERY
    # emitted line, not a chosen ray-count/obstacle-size threshold.
    elevation = np.radians((10 - 27 * 95 / 127 + 10 - 28 * 95 / 127) / 2)
    angle = np.radians(0.36)
    centre = 6.5 * np.array(
        [np.cos(elevation) * np.cos(angle), np.cos(elevation) * np.sin(angle), np.sin(elevation)]
    )
    nearest = np.linalg.norm(np.cross(directions, centre), axis=1).min()
    radius = nearest / 2
    assert radius > 0.01
    world = centre + np.array([3.886405669, 0, 1.5])
    assert 3.811514638 < world[0] < 3.811514638 + 6.5
    assert abs(world[1]) + radius < 1.5 and 0 < world[2] - radius < world[2] + radius < 1.48
    assert np.linalg.norm(np.cross(directions, centre), axis=1).min() > radius
    # Adding this blocking sphere changes no emitted ray's first hit. Coarsening
    # or refining the voxel labels cannot remove that observational ambiguity.


def test_batched_dda_multiple_rays_have_independent_crossing_parameters():
    rays = FreeRaySegments(
        np.array([[0.0, 0.1, 0.5], [0.0, 0.8, 0.5]]),
        np.array([[1.8, 0.1, 0.5], [3.8, 0.8, 0.5]]),
        np.empty((0, 3)),
        True,
        "synthetic",
    )
    grid = traversal_grid(rays, [0, 0, 0], [4, 1, 1], [1, 1, 1])
    assert grid["traversal_counts"][:, 0, 0].tolist() == [2, 2, 1, 1]
