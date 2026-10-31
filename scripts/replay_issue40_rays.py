"""Reconstruct #115 first-return line evidence; no simulator connection."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from obstacle_perception.lidar_obstacles import EgoBody
from obstacle_perception.lidar_rays import first_return_segments, sampling, traversal_grid
from obstacle_perception.lidar_synthetic import load_fixture_sweep


def replay(recordings, output):
    recordings, output = Path(recordings), Path(output)
    output.mkdir(parents=True, exist_ok=True)
    result = dict(
        origin="recorded #115 raw/NPY; no points removed or invented",
        datasets={},
        carla_connected=False,
    )
    for name in ("qualification-01", "nearfield-01"):
        folder = recordings / name
        doc = json.loads((folder / "sweeps.json").read_text())
        front = doc["front_bumper_from_rear_axle_m"]
        low = [front, -1.5, 0.0]
        high = [front + 40.0, 1.5, doc["ego_evaluation_bounds"][1][2]]
        rig = doc["rig"]
        body = EgoBody(front_m=front)
        rows = []
        for i, row in enumerate(doc["sweeps"]):
            path = folder / row["npy"]
            assert hashlib.sha256(path.read_bytes()).hexdigest() == row["sha256"]
            sweep = load_fixture_sweep(doc, row, folder)
            args = dict(
                episode_id=sweep.episode_id,
                frame_id=sweep.frame_id,
                sim_time_s=sweep.sim_time_s,
                roi_low=low,
                roi_high=high,
                body=body,
                noise_stddev_m=rig.get("noise_stddev_m"),
                dropoff_general_rate=rig.get("dropoff_general_rate"),
                dropoff_zero_intensity=rig.get("dropoff_zero_intensity"),
                acquisition_model="carla-0.9.16-ray_cast-first-blocking-hit",
            )
            segments = first_return_segments(sweep, **args)
            assert segments.valid, segments.reason
            grid = traversal_grid(segments, low, high, [0.5, 1.0, high[2]])
            witnesses = 0
            if len(segments.starts):
                index = np.linalg.norm(segments.ends - segments.starts, axis=1).argmax()
                a = 0.75 * segments.starts[index] + 0.25 * segments.ends[index]
                b = 0.25 * segments.starts[index] + 0.75 * segments.ends[index]
                witnesses = int(segments.supports_segment(a, b))
                assert witnesses == 1
            stale = dict(args, frame_id=sweep.frame_id + 1)
            future = dict(args, frame_id=sweep.frame_id - 1)
            assert not first_return_segments(sweep, **stale).valid
            assert not first_return_segments(sweep, **future).valid
            occ_bins = np.where(grid["occupied"].any(axis=(1, 2)))[0]
            if name == "nearfield-01":
                assert len(occ_bins) > 0
            rows.append(
                dict(
                    frame_id=sweep.frame_id,
                    point_sha256=row["sha256"],
                    valid=segments.valid,
                    evaluation_target_distance_m=row["target_distance_m"],
                    evaluation_target_lateral_m=row["target_lateral_m"],
                    retained_free_segments=len(segments.starts),
                    positive_sample_witness=witnesses,
                    traversed_voxels=int((grid["traversal_counts"] > 0).sum()),
                    occupied_voxels=int(grid["occupied"].sum()),
                    occupied_bumper_bins=occ_bins.tolist(),
                    max_sampled_forward_gap_m=float(segments.ends[:, 0].max() - front)
                    if len(segments.ends)
                    else None,
                    protected_clear_voxels=int((grid["states"] == "CLEAR").sum()),
                    protected_clear_prefix_m=0.0,
                )
            )
            if i % 10 == 0:
                np.savez_compressed(
                    output / f"{name}-{i:03}.npz",
                    traversal_counts=grid["traversal_counts"],
                    protected_state=grid["states"],
                    ray_starts=segments.starts,
                    ray_ends=segments.ends,
                    terminal_obstacles=segments.terminal_obstacles,
                )
        angular = sampling(sweep.config, 0.05)
        angular["spacing_m_by_range"] = [
            dict(
                range_m=r,
                horizontal_m=2 * r * np.tan(np.radians(angular["horizontal_step_deg"]) / 2),
                vertical_m=2 * r * np.tan(np.radians(angular["vertical_step_deg"]) / 2),
            )
            for r in (1.0, 6.5, 10.0, 20.0, 30.0, 40.0)
        ]
        result["datasets"][name] = dict(
            rows=rows,
            sampling=angular,
            grid_low=low,
            grid_high=high,
            cell_dimensions_m=[0.5, 1.0, high[2]],
            stale_rejections=len(rows),
            future_rejections=len(rows),
            protected_clear_prefix_m=0.0,
            occupied_frames=sum(r["occupied_voxels"] > 0 for r in rows),
        )
    (output / "ray-replay.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = replay(args.recordings, args.output)
    for name, data in result["datasets"].items():
        print(
            name,
            len(data["rows"]),
            "valid;",
            data["occupied_frames"],
            "occupied frames; protected CLEAR prefix",
            data["protected_clear_prefix_m"],
        )
