"""Print the deterministic issue40 plan; no CARLA connection or motion authority."""

import json
from pathlib import Path

from evaluation.scenarios import load_scenario


def plan(root):
    rows = []
    for scenario in ("S1", "S3", "S4", "S5"):
        definition = load_scenario(Path(root) / "configs/scenarios" / f"{scenario}.json")
        if len(definition.seeds) != 5:
            raise ValueError("Issue40 plan requires the five committed scenario seeds")
        for index, seed in enumerate(definition.seeds, 1):
            rows.append(dict(scenario=scenario, trial=index, seed=seed,
                             scenario_sha256=definition.sha256,
                             output=f"runs/issue40/{scenario}/trial-{index:02d}"))
    return dict(status="PLAN_ONLY_NOT_AUTHORIZED_TO_EXECUTE", trials=rows,
                pedestrian="S2 deferred, no pedestrian operational admission",
                blockers=["#115 validates road sampling, not a regional positive-free producer",
                          "Physical actuator/vehicle acceleration bound is unsupported",
                          "No admitted executable removal/resume integration on these premises"],
                retain_failed_runs=True)


if __name__ == "__main__":
    print(json.dumps(plan(Path(__file__).resolve().parents[1]), indent=2))
