# Conditional sensor-coverage implementation — 27 October 2026

**BLOCKED: calibrated dense-depth uncertainty/coverage support is unavailable.**
This supersedes the earlier statement that this branch contains no coverage
implementation. It does not claim that the new algorithm is live validated or
that the current G1 first-stop scope admits removal/resume. CARLA remained OFF.

## Region and sufficient coverage test

`autonomy.clearance.restart_boxes` derives the forward region from the next
possible governed target (current speed/previous target plus existing acceleration
limit times dt, capped at 4.0), the existing response/braking equation, and the
unchanged 6.0 m margin. It starts at the rear-axle route projection plus measured
front-bumper offset. No second bumper subtraction is performed. Lateral extent
is measured ego half-width plus an explicit supported safety expansion; there
is no invented default width or clearance. Vertical bounds are an explicit
supported world-height interval containing collision-relevant vehicle volume;
missing height support is geometrically unsupported, not an assumed ground plane.

Existing `RouteGeometry` tangents/normals supply swept segment rectangles.
World-axis bounding boxes enclose them conservatively; squares enclose round
interior joins, including outer turns. An unsupported route endpoint is unknown.
The approach over-covers bends rather than leaving a gap. Inputs must be measured
and supported; synthetic test geometry is not an admitted vehicle profile.

`DepthCoverage` reuses existing rigid/pinhole projection. All eight volume corners
must be in front of the camera and their complete projected rectangle inside the
image. Every pixel in that rectangle must have finite positive current aligned
axial depth below 25 m. All those measured surfaces, reduced by an explicitly
supplied axial error bound, must be beyond the farthest protected corner.
Thus the observed-free cone is a conservative superset, not a handful of points
or an absence of detector boxes. A nearer occluder invalidates the entire result.
Surface intervals overlapping the volume are occupied/uncertain; hidden space is
never filled as clear. Missing, invalid, unsupported and outside-FOV results
carry separate reasons. This sufficient criterion can reject ordinary road views;
a nearer road surface is not silently removed using a ground-plane assumption.
It is not a complete terrain/free-space model, nor proof of subpixel visibility.

A usable clear observation is conditional on supported protected geometry,
validated pixel/depth coverage domain and an applicable error bound. The
constructor deliberately has **no numerical uncertainty default**: absent support
returns `unsupported_depth_uncertainty`. The 0.1/0.01 m constants in mathematical
unit examples are test inputs only, not measured runtime settings.

## Composition and failure semantics

`ClearanceCoverageProvider` wraps an existing supported obstacle/corridor provider.
A blocking observation remains blocking. Nonempty unsupported observations,
unknown IDs, incomplete source association, stale/current-invalid/unconfirmed
tracks or newly expired tracks cannot be converted to clear. Only independently
successful coverage can make an otherwise empty no-gap observation valid clear.
`TrackedGovernancePolicy` retains all-track checks; the existing operational stack
performs freshness/age/processing checks before and after perception/policy.
No source timestamp is replaced with inference completion time.

HOLD release remains five valid clear observations AND 0.4 seconds, with invalid
or blocking evidence restarting the interval. Actual-filter integration covers
misses/expiry, subsequent independent depth coverage, stale interruption, RESUME
and CRUISE. No ground fallback result, simulator object ID, removal event or actor
truth is an input to the production evaluator. The separate #41 detector error
is not suppressed or repaired by these changes.

## Scenario integration prepared

`carla_adapter.stop_resume_trial.StopResumeTrial` is a per-trial observer for the
existing shared sensor/stack/packet/acknowledged-actuator cycle. It generates no
control commands and grants no execution authority. It reuses #39 `RemovalSchedule`
and `ScenarioObstacle.remove`, qualifies removal using matching valid blocking
policy evidence, completed obstacle HOLD, acknowledged braking and prior physical
motion, and never arms on startup/fault/unrelated standstill. Lost qualification
or a missing tick restarts #39's timer. Failed destruction is retained as a failed
attempt while the actor remains present; it does not generate clearance.

Every supplied cycle is written to `policy.jsonl`; evaluation truth goes only to
`evaluation.jsonl`. State, speed/target, validity, coverage reasons/pixel counts,
clear-count/duration including the successful release sample, removal and presence
are retained. There is no truth argument to the policy/provider call.
This is a tested integration component, **not a complete executable CARLA runner**.
Wiring a live runner and admitting its exact scope remain deferred until positive
coverage is supported; no executable 20-run motion command is advertised.

The preparation command (does not import/connect to CARLA) is:

```bash
PYTHONPATH=src .venv/bin/python scripts/prepare_issue40_matrix.py
```

It prints S1/S3/S4/S5, five original committed seeds each, scenario hashes and new
per-trial output paths. S2 remains deferred under pedestrian operational scope.
The earlier behaviour-document measurement plan specifies steady-HOLD margin,
removal-to-command/motion delay, clearance-to-RESUME, re-entry, missing ticks,
unsafe events and all-run retention. No trial ran and no tuning value changed.

## Exact unsupported prerequisite

TEST-13 `depth_calibration.json` records axial convention and **median** error on
107 off-axis samples. `depth_analysis.json` reports target-geometry/target-box
range accuracy, median errors and zero invalid plain target boxes through 25 m.
Neither supplies a validated dense per-pixel free-space error bound or proves
coverage/occlusion support over the protected swept volume. A median or observed
sample maximum cannot become a guaranteed bound for all required pixels.
A supported numerical error/coverage model for this domain, together with
observable measured protected geometry, must be established before this evaluator
can authorize runtime release. If the camera cannot observe the complete required
region, it must remain HOLD; an alternative supported sensor/region design would
be needed. No unsupported constant or ground fallback is introduced to force PASS.

Because that prerequisite is external to the offline evidence available, the
implementation is **not final for operational admission**. Do not relabel the
current first-stop-only binding or the old BL-D-06 runtime provenance as supporting
this changed path. Proposed inventory diagnostics are not admission. No G1 record,
mission configuration, model or frozen numerical value was changed.

AI assisted the implementation, synthetic fixtures and this record. Synthetic
positive cases test the conditional math; they are explicitly not physical sensor
calibration or stop/resume acceptance evidence.
