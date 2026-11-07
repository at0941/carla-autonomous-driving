"""Run the current-runtime suite with explicit historical and live exclusions."""

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# Run these unchanged against dbb892c. They assert the historical measured
# runtime, frozen inventory, or startup under the historical G1 admission.
HISTORICAL_ONLY = (
    "tests/unit/test_baseline_freeze_review.py::test_saved_review_reproduces_from_hashed_sources",
    "tests/unit/test_baseline_freeze_review.py::test_warm_freeze_covers_the_full_admitted_age_not_only_the_observed_maximum",
    "tests/unit/test_baseline_freeze_review.py::test_current_review_does_not_promote_historical_bl_c_screen",
    "tests/unit/test_baseline_freeze_review.py::test_distinct_operational_capture_resolves_the_old_bl_c_admission_blocker",
    "tests/unit/test_baseline_freeze_review.py::test_documented_repository_root_review_command",
    "tests/unit/test_g1_admission.py::test_admitted_exact_values_load",
    "tests/unit/test_g1_admission.py::test_formatting_and_object_order_do_not_change_config_identity",
    "tests/unit/test_g1_admission.py::test_current_record_pins_source_and_stationary_scope",
    "tests/unit/test_g1_admission.py::test_pr98_rebind_preserves_pr104_values_scope_and_runner",
    "tests/unit/test_operational_freshness.py::test_frozen_baseline_entry_point_uses_the_same_startup_gate",
)


def main():
    command = [
        sys.executable,
        "-m",
        "pytest",
        "-m",
        "not carla",
        *(f"--deselect={node}" for node in HISTORICAL_ONLY),
        *sys.argv[1:],
    ]
    return subprocess.call(command, cwd=ROOT)


if __name__ == "__main__":
    raise SystemExit(main())
