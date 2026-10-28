# PR #101 requested-change corrections

AI-assisted with OpenAI Codex, 28 October 2026. No human review or live CARLA
result is claimed. Original contributor history is preserved by merging main.

All three requested defects from review 5642514084 are addressed:

- Missing/nonfinite stopped gaps invalidate both stopped-margin evidence rows.
- Recording gaps above 0.15 s, invalid timestamps and nonmonotonic timestamps
  break continuous HOLD windows.
- Resume requires the immediately preceding stopped obstacle HOLD, rather than
  an arbitrary historical zero-speed sample.

Fourteen scenario-metric tests pass, including eight new parametrized regression
cases. Live recorded-curve overlays, S3/S4/S5 acceptance, final timing comparison
and G1 source admission remain outstanding. The 0.15 s recording bound is
documented in `docs/live_trial_plan.md`; no frozen acceptance limit was changed.

Full canonical integration regression result (retained in adjacent log):

```text
=========================== short test summary info ============================
FAILED tests/unit/test_baseline_freeze_review.py::test_warm_freeze_covers_the_full_admitted_age_not_only_the_observed_maximum
FAILED tests/unit/test_g1_admission.py::test_admitted_exact_values_load - Val...
FAILED tests/unit/test_g1_admission.py::test_formatting_and_object_order_do_not_change_config_identity
FAILED tests/unit/test_g1_admission.py::test_current_record_pins_source_and_stationary_scope
FAILED tests/unit/test_g1_admission.py::test_pr98_rebind_preserves_pr104_values_scope_and_runner
FAILED tests/unit/test_operational_freshness.py::test_frozen_baseline_entry_point_uses_the_same_startup_gate
6 failed, 949 passed, 1 deselected, 3 subtests passed in 18.20s

```
