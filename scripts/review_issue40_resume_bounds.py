"""Read-only issue40 staged-resume feasibility review; never authorizes motion."""

import argparse
import json
from pathlib import Path

from planning.speed_governor import speed_for_distance, stopping_distance


def supported_speed_cap(prefix_m, *, margin_m, deceleration_mps2, response_s):
    """Conditional planning envelope, not a target-to-physical-speed certificate.

    prefix_m must be positively supported FROM the bumper. A look-ahead ROI's
    far edge cannot substitute for an unobserved prefix. None is not free space.
    """
    if prefix_m is None:
        return 0.0
    return speed_for_distance(max(0.0, prefix_m - margin_m), deceleration_mps2, response_s)


def review(root):
    document = json.loads((Path(root) / "configs/mission_baseline.json").read_text())
    freeze = document["baseline_threshold_freeze"]
    v = freeze["frozen_values"]
    dt = freeze["fixed_delta_seconds"]
    acceleration = freeze["implementation_policy"]["acceleration_mps2"]
    gate = freeze["operational_gate"]
    target = min(v["cruise_speed_mps"], acceleration * dt)
    response = v["response_budget_s"]
    d = stopping_distance(target, v["deceleration_mps2"], response)
    stopped_limit = document["controller"]["stopped_speed_mps"]
    residual_stop = stopping_distance(stopped_limit, v["deceleration_mps2"], response)
    return dict(
        status="NO_POSITIVE_RESUME_CERTIFICATE_FROM_CURRENT_INPUTS",
        origin_of_full_volume_contract="branch implementation assumption, not issue40 or admitted requirement",
        frozen_values=v,
        timestep_s=dt,
        command_ttl_s=gate["command_ttl_s"],
        maximum_observation_age_s=gate["max_observation_age_s"],
        first_target_from_zero_mps=target,
        target_times_tick_m=target * dt,
        target_times_tick_is_physical_displacement_bound=False,
        conditional_response_and_braking_m=d,
        stopped_speed_definition_mps=stopped_limit,
        conditional_residual_stop_distance_at_stopped_threshold_m=residual_stop,
        conditional_required_prefix_with_margin_m=d + v["stop_margin_m"],
        known_supported_prefix_m=None,
        safe_cap_without_supported_prefix_mps=supported_speed_cap(
            None,
            margin_m=v["stop_margin_m"],
            deceleration_mps2=v["deceleration_mps2"],
            response_s=response,
        ),
        target_rate_is_hard_physical_acceleration_bound=False,
        issue40_requires_this_full_height_volume=False,
        different_sensor_arrangement_proven_necessary=False,
        missing_premises=[
            "Positive support for the portion actually traversed, not only a disconnected look-ahead ROI",
            "A validated inference/operating-domain rule connecting observable evidence to that prefix",
            "Physical response/displacement bound if a probing-speed certificate is claimed",
        ],
        prohibited_substitutions=[
            "Obstacle surface range is not a free-space prefix certificate",
            "Track disappearance is not clearance",
            "Stationary target does not prove no new near-field occupant",
            "Command target is not measured physical speed",
        ],
        conclusion="Reject blind staged motion from current evidence; do not infer that the issue itself mandates sensor relocation",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = review(Path(__file__).resolve().parents[1])
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x") as stream:
            json.dump(result, stream, indent=2)
            stream.write("\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
