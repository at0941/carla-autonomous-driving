# Issue #41: bounded CARLA first-stop runner

This composes `RouteController`, `TrackedSurfaceProvider`, the gated baseline
stack, exact-frame RGB/depth loop, acknowledged actuator and thread watchdog.
It does not replace S0. No live execution of this runner has been verified.
Issue #41 remains open.

## Offline admission check

From the repository root in PowerShell:

```powershell
$env:PYTHONPATH = "$PWD\src"
.\.venv\Scripts\python.exe -m pytest -q tests/unit/test_first_stop_runner.py
.\.venv\Scripts\python.exe -m carla_adapter.first_stop_runner --output ..\issue41-preflight-01
```

Every output directory must be new. The current candidate returns `BLOCKED`
and exit code **2**, writes `report.json`, and never imports CARLA, loads a model,
connects, spawns or drives. This is expected, not acceptance or a failed unit test.
There is no force/override option.

Live startup requires the existing `FROZEN_GATED_OPERATIONAL` profile and exact
model/tracker/rig/depth/confirmation/timing checks. G1 must additionally bind
this runner's source and bounded scope: the reviewed freeze records the
preflight report's `required_issue41_runner_scope_sha256` as
`baseline_threshold_freeze.issue41_runner_scope_sha256`.

The G1 owner/team must review and publish this binding with the configuration.
Do **not** copy it into the candidate to make a run start. Source, scope,
auxiliary configuration or depth-calibration changes invalidate the binding.
Source line endings are normalized across Windows/Linux. The baseline itself
is excluded to avoid a circular hash; its byte hash/snapshot are recorded separately.

## Bounded scope

The source-declared `SCOPE` fixes client/server 0.9.16, the measured Town10HD_Opt
OpenDRIVE identity, spawn 22, a straight 50 m approach, and a stationary Tesla
placed 40 m along that road. Setup checks every metre for junctions, ambiguity,
heading changes and lateral bends. Ego physics stays enabled. The target has
physics disabled and is **never removed**. Ego lateral/heading departure causes
fault braking during capture. Routes use the existing rear-axle/right-handed
coordinate convention.

This is a separate bounded first-stop trial, **not** PR #98's S1–S5 suite. It
does not use its disputed removal timer or verify its fixes. PR #98 still needs
review before that suite is used. Full corridor coverage, pedestrians, bends,
removal/resumption and five-run acceptance are not established here.

Only frame observations, admitted configuration and ego navigation geometry
reach the policy. Target geometry is used by setup and post-dispatch evaluation,
never by detector/provider/governor/controller. The projected box gap is a
straight-scene diagnostic, not the complete swept-corridor acceptance metric.
There is no collision/lane-event scorer or automatic acceptance verdict. Review
with the corrected scenario metrics/event sensors remains necessary.

## Live collection after admission

Use a working GPU machine, an otherwise empty measured Town10HD_Opt world,
validated Python/dependency versions, CARLA client/server 0.9.16 and the local
model asset from `configs/models.yaml`. No weights are downloaded. No other
client may tick or change settings. RPC timeout is 10 s; sensor join timeout
is 0.5 s. The existing shorter admitted step/watchdog budgets are unchanged.

```powershell
$env:PYTHONPATH = "$PWD\src"
.\.venv\Scripts\python.exe -m carla_adapter.first_stop_runner --execute --host 127.0.0.1 --output ..\issue41-stop-01
.\.venv\Scripts\python.exe -m carla_adapter.first_stop_runner --execute --fault capture_timeout --host 127.0.0.1 --output ..\issue41-timeout-01
.\.venv\Scripts\python.exe -m carla_adapter.first_stop_runner --execute --fault missing_depth --host 127.0.0.1 --output ..\issue41-missing-depth-01
.\.venv\Scripts\python.exe -m carla_adapter.first_stop_runner --execute --fault invalid_depth --host 127.0.0.1 --output ..\issue41-invalid-depth-01
```

Each invocation owns a new episode and at most 30 simulation seconds. Injection
starts on control cycle 40 and remains active. Timeout injection withholds input
**after a real joined read**: it exercises a reachable-server control-path fault,
not a disconnected server or actual missing sensor callback. Missing depth removes
depth from the control bundle; invalid depth replaces it with NaN. Real source
arrays are retained separately.

Timeout/missing depth terminate the cycle and normally return **1** with
`INCOMPLETE` and a recorded fault, even when braking was requested as designed.
Invalid depth uses normal stack HOLD and may finish collection. Exit **0** means
preflight succeeded or collection finished, never acceptance passed. Exit **130**
means interruption. Do not treat an unrelated exception as a successful injection.
Confirm injection was reached; cold-model processing can abort earlier under
the unchanged wall-time gate. Do not widen budgets to accommodate it.

## Evidence and limitations

- `report.json`: configuration identity, actual route/geometry, environment,
  cycle/motion counts, requested/reached injection, watchdog, errors, cleanup,
  and measured post-run braking samples.
- `cycles.jsonl`: capture clocks/source IDs, acknowledged command packets,
  perceived detections/tracks/surface observations and separate evaluation rows.
- `frames/`: real RGB/decoded-depth arrays with hashes. Reconstruct the control
  input using the recorded axial convention/calibration and labelled injection.
- `source/` and `mission_baseline.json`: source/configuration snapshots.

Recordings happen after acknowledged dispatch or fault braking. The watchdog
remains armed during writing: slow I/O can brake and terminate the next cycle.
Writer failure aborts the run. Flush does not ensure power-loss durability.
Allow approximately 1 GiB per full run with the measured 640×360 rig.

After closing/faulting the loop, the runner repeatedly requests full braking
and samples 20 more owned ticks with actual ego speed, clocks and evaluation
gap. Requests are not proof of delivery; review the measured samples. Sensors,
actors/backend are closed and world restoration/inventory checked. A same-process
thread cannot cover process/OS freezes or guarantee in-flight RPC ordering.
`physical_stop_verified` and `live_acceptance` remain false. The runner never
emits acceptance PASS, even if the ego never moves.

Closing #41 still requires admitted runs showing motion before a sensor-driven
obstacle stop, valid stop margin/HOLD, required fault responses/timing, corrected
scenario event/metric verification, a reproducible acceptance decision and
screenshots/video. Archive raw evidence outside git with team-accessible links.
Resolve corridor/resume scope or record focused follow-ups according to the
issue's acceptance criteria.

## Offline validation

Tests cover admission rejection before the live function, exclusive outputs,
source/scope/config identity, source-preserving injections, terminal fault braking
without a later tick/dispatch, mid-route bend rejection, navigation bounds and
evaluation gap arithmetic. Fakes do not exercise the live CARLA lifecycle or
certify a physical stop.
