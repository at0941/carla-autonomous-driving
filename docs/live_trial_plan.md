# PR101 remaining acceptance — 1 November 2026

The old October live plan is superseded by the [shared post-freeze queue](release_live_queue.md).
Use the already validated Low/DX12 profile and actual current source/admission.
The immutable presentation fallback remains unchanged.

Completed offline: explicit frame-ID mismatch now invalidates recent-but-foreign
lane diagnostics; regression tests cover matching/mismatching and invalid IDs.
Pristine held-out mask scoring reuses the canonical dataset leakage/hash checks
and confusion metrics. Existing acknowledged timing, capture-relative joins,
bounded optional observers and source/session/expiry safeguards are preserved.

## Shared data collection and scoring

Use the single paired stationary capture from the shared queue for #43/#49/#50
and pristine lane labels. On this candidate:

    python scripts/evaluate_lane_dataset.py --dataset runs/postfreeze/paired --weights lane_unet_best.pth --weights-sha256 PINNED_LANE_SHA_FROM_CONFIGS_REPRODUCTION_JSON --output runs/postfreeze/lane-masks.json

The shared queue includes the exact pinned hash. Pixel-level binary marking
quality is not lane-centre/divider-selection accuracy. Evaluate recorded curves,
both sign conventions and the preserved outer-divider disagreement separately.
Never tune on the held-out test roads/runs/images.

## Remaining actual technical criteria

- RV-06: correct lane-centre/divider selection and recorded-curve sign/overlay evidence.
- TEST-07: five genuine S5 target-induced stops, collision/margin/speed-envelope criteria.
- TEST-10: relevant complete-stack baseline rerun or explicitly blocked gate.
- TEST-05: real S3 negative and repeated S4 physical 60-second HOLD; route completion N/A for S4.
- TEST-17/22: actual final workload timing/cadence. Frozen parked acknowledgement
  data remains valid for its exact profile; live optional HUD stays cut.

These are not blocked wholesale by #40. Pristine labelling/diagnostics can
proceed independently. Moving stop criteria still need #41; positive-clearance/
RESUME and complete S1–S5 admission still need #40. No new speculative research
is authorised by this record.

Existing scripts/evaluate_scenario_runs.py, scripts/profile_loop_timing.py
and the attempt register remain the evaluators. There is no admitted complete
S1–S5 runner; do not call navigation-only S0 or parked full-brake data that result.
PR101 stays OPEN and technically incomplete; no merge or issue closure is claimed.

```{toctree}
:hidden:

evidence/phase-j-101/README
```
