# Baseline behaviour guards

This document defines the conservative obstacle-clearance rules introduced by
BL-D-05. The issue-40 offline state-policy work below extends the existing guard.
Live stop/hold/resume acceptance is not established.

## Route-corridor boundaries

`planning.corridor.RouteGeometry` intersects obstacle footprints with swept
route segments and round joins at interior vertices. The joins include the
outside of left and right turns, including footprints whose edges intersect a
join even when all their corners lie outside it. A join contributes its vertex's
arc coordinate and obeys the requested arc interval.

The route goal is a rear-axle position. `gap()` therefore extends the final
segment along its tangent by `front_bumper_from_rear_axle_m` to cover the nose
at the goal. It then subtracts that offset exactly once to obtain the bumper
gap. An obstacle beyond the last waypoint can consequently have a negative gap
when it overlaps the nose.

Direct `footprint_interval()` calls keep the original route-length boundary by
default. Callers may request a finite nonnegative `end_extension_m`; returned arc
coordinates can then exceed `length_m`. An explicit `maximum_s` still clips the
extension.

## Clearance semantics

A route that has previously been blocked remains blocked until fresh perception
evidence confirms that the corridor is clear.

The following conditions are therefore not sufficient to authorize motion:

- an obstacle track expiring;
- an obstacle identifier disappearing;
- a stale observation;
- an invalid or unavailable perception frame;
- sensor or processing failure.

In particular:

> Track expiry is not evidence of clearance.

Once a blocker has been observed, clearance requires both:

1. a configured number of consecutive fresh, valid observations reporting no
   obstacle in the route corridor; and
2. a configured minimum clear duration.

If either condition is interrupted by a new obstacle or an invalid observation,
the accumulated clearance evidence is reset.

## Initial clear route

Before any blocker has been observed in the current episode, a fresh valid
observation reporting no obstacle may be treated as clear immediately.

This avoids imposing unnecessary hysteresis on normal cruising while preserving
conservative behaviour after a genuine blockage has been observed.

## Separation of responsibilities

`planning.behaviour.ClearanceGuard` answers only whether sufficient fresh
evidence exists to consider a previously blocked corridor clear.

It does not decide vehicle behaviour states such as:

- CRUISE;
- STOPPING;
- HOLD;
- RESUME;
- FINISHED; or
- FAULT_STOP.

Those transitions are implemented separately by BL-D-08.

Emergency-brake precedence and speed limiting are also handled separately by
the BL-D-07 speed governor.


## BL-D-08/09 offline policy review — 27 October 2026

Work branch: `codex/issue40-stop-hold-resume`, based on canonical
`ae6a83d6ba54cbc09121a326bb5e95f6740970d4`. No CARLA connection was attempted.

The production composition remains `SkeletonStack` freshness/packet validation
→ `TrackedGovernancePolicy` → `TrackDepthFilter` → provider-owned
`CorridorObservation` → `ClearanceGuard` → `SpeedGovernor` → existing controller.
`depth_valid` on a track requires current, confirmed, matching aligned depth;
missing IDs, expired tracks, stale tracks and invalid depth still invalidate the
whole observation. Metadata mismatch raises and the stack fails closed.
The controller and actuator continue to own physical braking; state labels do
not prove a physical stop.

The existing policy had guard hysteresis and full-brake invalid handling, but no
explicit state trace and no latch for a completed normal obstacle stop. The
small change adds `behaviour` and a completed-obstacle-HOLD latch in that policy,
plus optional injection of the existing `ClearanceGuardConfig` for offline
parameter evaluation. No new parallel state machine or control path is added.

| Input/state | Result and command |
|---|---|
| Reset/startup | HOLD, zero target; existing warm/fresh gate remains mandatory |
| Fresh valid initial clear coverage | CRUISE through normal rate-limited governor/controller |
| Valid in-corridor obstacle gap | STOP (includes governed approach); never derived from target truth |
| STOP, governed target zero and speed <=0.1 m/s | HOLD with full brake and persistent obstacle latch |
| HOLD and blocker remains | Full brake even if gap later increases; no renewed approach |
| Missing/invalid/stale/depthless/not-ready evidence | HOLD, full brake, clear accumulation discarded |
| HOLD with positive validated clear coverage | Accumulate existing clear count and duration; remain braked |
| Both clear requirements satisfied | RESUME through normal governor acceleration and controller |
| Following valid clear cycle | CRUISE |
| Blocker reappears during RESUME | Immediate HOLD/full brake; require clearance again |
| Valid emergency gap from any state | EMERGENCY_STOP/full brake in that cycle |

STOP denotes a validated obstacle-governed approach, not a demand for maximum
braking at every range. A valid out-of-corridor obstacle has no blocking gap;
only independently validated corridor coverage permits it to count as clear.
A no-gap observation without such coverage is invalid and remains HOLD.

The governor's existing emergency-distance rule remains authoritative.
`SkeletonStack` still latches independent frame, exception and watchdog faults
and overrides policy output with full brake. Policy emergency labels do not
replace that stack latch or the command-expiry checks.

Default release requires **at least five consecutive valid clear observations
AND at least 0.4 s since the first such observation**. At a 0.05 s tick this is
nine uninterrupted samples. A blocker or invalid sample restarts accumulation;
reset clears all episode-local history. These are existing guard defaults,
not newly tuned or accepted resume-delay values.

### Remaining implementation blockers

Canonical main defines the `clearance_valid` contract but supplies no production
sensor provider that positively establishes corridor-wide clearance after
removal. Empty detections and target disappearance must not supply it. The new
unit tests inject explicit provider observations to exercise this boundary;
they do not establish real sensor coverage or measured clearance performance.

The canonical scenario tooling places/removes actors and records evaluation
truth, but `scripts/run_scenario.py` runs S0 navigation only. The issue-41 runner
is not canonical here, and its admitted scope explicitly excludes removal and
resume. Consequently there is no complete admitted S1/S4/S5 perception-driven
stop/removal/resume runner on this branch. A one-session live command cannot
honestly be supplied yet. Implement/review sensor clearance coverage, integrate
it with the existing scenario adapter and shared policy, and then bind that
exact new source/scope before live execution. Do not bypass G1 to exercise this
change on a vehicle.

### Repeated-run and tuning plan

Retain the 6.0 m stop-margin parameter, 4.0 m/s stationary-vehicle ceiling,
1.497566177392398 m/s² deceleration, 0.9500000052154064 s response, depth25,
2-of-3, all-track validity and timing limits. Neither 4.9 nor 5.7 m/s is admitted.
There is no repeated target-induced stop/removal/resume evidence to justify
changing the margin or tuning release delay in this task.

Use committed scenario definitions/seeds and authoritative
`tests/fixtures/acceptance_definitions.json` (five trials for applicable metrics):

| Scenario | Runs | Purpose / current limitation |
|---|---:|---|
| S1 | 5 | Stationary car, qualified HOLD then removal and resumed route |
| S3 | 5 | Adjacent driving-lane car; no normal obstacle STOP |
| S4 | 5 | Persistent blocker; required 60 s HOLD, no completion requirement |
| S5 | 5 | After-bend blocker/removal; assess supported visibility before execution |
| S2 | Deferred | Pedestrian operational admission remains unestablished; do not broaden G1 |

This stationary-vehicle matrix is not all-scenario #40 acceptance. The sheet's
S2 requirement remains outstanding until pedestrian operation is separately
supported/admitted. The detector defect in #41 is independent of the offline
state tests; it can block live trials if encountered and must never be hidden.

For each trial retain manifest/source/config/model/seed identities, every
attempted frame, policy state, provider metadata/validity/visibility/clearance,
all-track diagnostics, target speed, packet validity, actuator acknowledgement,
collision/lane callbacks and evaluation-only truth in a separate stream. Reuse
`ScenarioObstacle`, `ScenarioEventSensors`, `ego_truth`, `ClearanceGuard` and the
existing acceptance/event definitions. Removal requires qualifying valid
obstacle HOLD; startup/fault standstill must not trigger it, and failed destroy
must retain obstacle presence. Keep missing ticks and every failed/unsafe trial.

Measure min/max bumper-to-surface gap over steady qualified HOLD (speed <=0.1,
at least the existing 1 s stopped interval), max HOLD speed, removal-to-first
positive accepted packet, removal-to-motion and first-positive-clearance-to-
RESUME separately. Reset continuous intervals on motion, missing ticks or lost
qualifying evidence. Reuse evaluation timing helpers; never feed these truth
measurements to policy. Report each run and worst run, not success-only averages.
Do not select new stop-margin/release values without those measured outcomes.

### Admission and disclosure

Only `src/autonomy/obstacle_policy.py` changes the bound source. G1's strict
inventory must reject this work until an exact revised scope is reviewed and
bound; no admission/configuration records have been rewritten. The old scope is
first-stop-only and cannot authorize resume by a hash update alone. A proposed
inventory fingerprint is recorded in the offline evidence for review only.

AI assisted the source inspection, policy changes, tests and this documentation.
Initial tests exposed an incorrect startup RESUME label in the draft; corrected
so an initially clear route enters CRUISE and RESUME refers to actual blocker
release. No test or simulator result was fabricated. Offline test success does
not satisfy missing clearance-provider, runner or repeated-live requirements.

Offline validation and proposed inventory diagnostics: [machine-readable review](evidence/BL-D-08-09/offline-review.json).
Raw unedited command logs are retained in `evidence/BL-D-08-09/offline-validation.zip`;
the review records archive/member SHA256 values. Full pytest is not green:
five historical runtime-provenance checks, four source/admission checks and one
frozen entry-point check reject the changed source. No failing check was weakened.

Detailed positive-clearance design gap: [follow-up review](evidence/BL-D-08-09/clearance-design-review.md).

```{toctree}
:hidden:

evidence/BL-D-08-09/clearance-design-review
```


## Coverage implementation follow-up

The branch now contains a conditional conservative depth-coverage evaluator,
provider composition and tested #39 removal/evidence observer. Numerical
uncertainty/visibility support is still absent, so default coverage remains
unknown and this is not a live-ready or admitted resume path. See the
[implementation and exact external prerequisite](evidence/BL-D-08-09/coverage-implementation.md).

```{toctree}
:hidden:

evidence/BL-D-08-09/coverage-implementation
```


## Retained-depth audit and camera observability

The [quantified follow-up audit](evidence/BL-D-08-09/depth-audit-20261027/README.md)
finds a structural near-bumper FOV gap in the measured rig, independently of
missing dense-depth uncertainty support. A same-rig depth calibration alone
cannot make the required full-height bumper-origin region observable.

```{toctree}
:hidden:

evidence/BL-D-08-09/depth-audit-20261027/README
```


## Correction: issue requirements versus the branch's full-volume design

The [staged-resume/provenance review](evidence/BL-D-08-09/staged-resume-review/README.md)
confirms that full-height bumper-origin dense coverage was a branch assumption,
not an issue-40 acceptance requirement. Failure of that design does not prove
that issue #40 requires different sensors. A smaller observable/staged rule must
still justify the space actually traversed; a disconnected look-ahead ROI and
a small target alone do not supply that certificate. No unsafe release rule is
installed and no current admission is broadened.

```{toctree}
:hidden:

evidence/BL-D-08-09/staged-resume-review/README
```
