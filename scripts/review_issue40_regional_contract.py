"""Offline #115 regional/restart feasibility; no simulator import or connection."""

import argparse
import hashlib
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from autonomy.lidar_replay import replay_path
from autonomy.regional_clearance import lidar_regions
from obstacle_perception.lidar_synthetic import load_fixture_sweep
from planning.restart_envelope import RestartEnvelope


def review(root, recordings):
    root, recordings = Path(root), Path(recordings)
    baseline = json.loads((root / "configs/mission_baseline.json").read_text())
    freeze = baseline["baseline_threshold_freeze"]
    values = freeze["frozen_values"]
    envelope = RestartEnvelope(
        stopped_speed_mps=baseline["controller"]["stopped_speed_mps"],
        dt_s=freeze["fixed_delta_seconds"],
        response_s=values["response_budget_s"],
        deceleration_mps2=values["deceleration_mps2"],
        margin_m=values["stop_margin_m"],
    )
    hypothetical = replace(envelope, physical_acceleration_bound_mps2=1.0)
    lo, hi = 0.0, 10.0
    for _ in range(80):
        middle = (lo + hi) / 2
        trial = replace(envelope, physical_acceleration_bound_mps2=middle)
        if trial.required_clearance_m <= 6.5:
            lo = middle
        else:
            hi = middle
    datasets = {}
    for name in ("qualification-01", "nearfield-01"):
        folder = recordings / name
        document = json.loads((folder / "sweeps.json").read_text())
        records = []
        for row in document["sweeps"]:
            path = folder / row["npy"]
            assert hashlib.sha256(path.read_bytes()).hexdigest() == row["sha256"]
            sweep = load_fixture_sweep(document, row, folder)
            evidence = lidar_regions(
                sweep,
                episode_id=sweep.episode_id,
                frame_id=sweep.frame_id,
                sim_time_s=sweep.sim_time_s,
                front_m=document["front_bumper_from_rear_axle_m"],
            )
            records.append(
                dict(
                    frame_id=sweep.frame_id,
                    evaluation_target_distance_m=row["target_distance_m"],
                    evaluation_target_lateral_m=row["target_lateral_m"],
                    **evidence,
                )
            )
        for record in records:
            assert not record["all_clear"]
        if name == "nearfield-01":
            assert all("OCCUPIED" in np.asarray(r["states"]) for r in records)
        replay = replay_path(folder / "sweeps.json")["summary"]
        assert replay["target_classification_failures"] == 0
        assert replay["target_classification_checks"] == 90
        datasets[name] = dict(
            origin="recorded CARLA #115; unchanged sensor data",
            frames=records,
            frames_with_occupied_region=sum("OCCUPIED" in np.asarray(r["states"]) for r in records),
            complete_clear_frames=sum(r["all_clear"] for r in records),
            canonical_replay=replay,
        )
    return dict(
        status="BLOCKED_UNSUPPORTED_FREE_SPACE_AND_PHYSICAL_RESTART_CONTRACT",
        carla_started=False,
        carla_connected=False,
        synthetic_recordings_created=False,
        regional_clear_producer_supported=False,
        datasets=datasets,
        minimum_road_count=2,
        minimum_road_count_provenance="#103 diagnostic policy, #115 sampled support only",
        no_return_is_clear=False,
        footprint_fill_or_sampling_bound_supported=False,
        sensor_ego_mask_retained=True,
        envelope=dict(
            stopped_speed_mps=envelope.stopped_speed_mps,
            dt_s=envelope.dt_s,
            response_s=envelope.response_s,
            deceleration_mps2=envelope.deceleration_mps2,
            margin_m=envelope.margin_m,
            target_acceleration_policy_mps2=freeze["implementation_policy"]["acceleration_mps2"],
            physical_acceleration_bound_mps2=None,
            first_cycle_max_m=None,
            response_interval_max_m=None,
            required_clearance_m=None,
            conditional_if_A_equals_1=dict(
                first_cycle_m=hypothetical.movement(envelope.dt_s),
                response_interval_m=hypothetical.movement(envelope.response_s),
                required_clearance_m=hypothetical.required_clearance_m,
            ),
            largest_A_that_would_fit_6_5m=lo,
            largest_A_is_not_measured_or_admitted=True,
        ),
        unmet_acceptance=[
            "Recorded empty-road region cannot be labelled CLEAR from counts alone",
            "No supported actual throttle/vehicle acceleration or overshoot bound",
            "Integrated live removal/resume runner cannot be admitted on these premises",
        ],
        runner_executable=False,
        matrix_ready=False,
        issue40_pass=False,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--recordings", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = review(args.root, args.recordings)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(report["status"])
    print(json.dumps(report["envelope"], indent=2))
    for name, data in report["datasets"].items():
        print(
            name,
            data["frames_with_occupied_region"],
            "occupied frames;",
            data["complete_clear_frames"],
            "complete CLEAR",
        )
