# Issue #41: bounded CARLA first-stop runner

This composes `RouteController`, `TrackedSurfaceProvider`, the gated baseline
stack, exact-frame RGB/depth loop, acknowledged actuator and thread watchdog.
It does not replace S0. Fresh recovery runs demonstrate motion and moving-fault
braking; normal target-induced stop acceptance remains blocked. Issue #41 remains open.

The [25 October validation](evidence/issue41-20261025/README.md) records a passed
offline contract and admission-blocked live commands, not a physical-stop PASS.
Canonical G1 admission has since been published. The reconstructed runner remains
blocked on its exact new source binding; do not override admission. The
[26 October recovery](evidence/issue41-recovery-20261026/README.md) records the
durable checkout, source proposal and outstanding fresh live acceptance.

## Offline admission check

From the repository root in PowerShell:

```powershell
$env:PYTHONPATH = "$PWD\src"
.\.venv\Scripts\python.exe -m pytest -q tests/unit/test_first_stop_runner.py
.\.venv\Scripts\python.exe -m carla_adapter.first_stop_runner --output ..\issue41-preflight-01
```

Every output directory must be new. The locally authorized reconstructed binding
now permits the offline admission check (exit **0**); it does not itself connect
or drive. Candidate, stale source or altered configuration still return `BLOCKED`
and exit **2** before live imports. There is no force/override option. This local
follow-up remains uncommitted and does not claim normal-stop acceptance.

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
OpenDRIVE identity and a 25 m straight setup at s=79 m of the unchanged frozen
route. The entire frozen route remains installed in the controller. The stationary Tesla
uses the **first metre-spaced route point, at most 25 m ahead**, whose actual
bounding box leaves the full 4.0 m/s candidate stopping gap and lies wholly inside
the unchanged positive axial-depth support. Setup computes the required gap from
the existing governor inputs (15.142001 m), not a new threshold. If no placement
satisfies both bounds, setup fails braked. The exact selected actor offset, bumper
gap and near/far axial bounds are recorded as evaluation-only setup metadata.
The former fixed 40 m start is superseded. A test with 5 m combined vehicle
lengths selects 21 m (16 m bumper gap); this is a fixture result, not a measured
CARLA actor position. Setup checks every metre for junctions, ambiguity,
heading changes and lateral bends. Ego physics stays enabled. The target has
physics disabled and is **never removed**. Ego lateral/heading departure causes
fault braking during capture. Routes use the existing rear-axle/right-handed
coordinate convention.

This is a separate bounded first-stop trial, **not** PR #98's S1–S5 suite. It
does not use scenario removal logic. Canonical main now contains the accepted
#39 scenario/evaluation work; this runner does not claim its verification as
#41 physical acceptance. Full corridor coverage, pedestrians, bends,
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
Confirm injection was reached. The explicit braked warm-up below handles cold
model/tracker setup before operational timing starts. Operational calls exceeding
the unchanged budget still latch the watchdog and abort; no budget is widened.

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

## Repository-root commands on WSL/Linux

Activate a Python environment with this checkout's project/test/CARLA dependencies
installed (`python -m pip install -e '.[test,docs,carla]'` where the CARLA wheel is
available), provide the hash-verified local `yolo26n.pt` declared in
`configs/models.yaml`, and start the compatible server. Installing dependencies
is not G1 approval. Run from the repository root; each output directory must be new.

Stationary-car evidence collection (not an automatic acceptance verdict):

```bash
PYTHONPATH=src python -m carla_adapter.first_stop_runner --execute --host 172.28.176.1 --output runs/issue41/stop-01
```

Injected timeout evidence collection:

```bash
PYTHONPATH=src python -m carla_adapter.first_stop_runner --execute --fault capture_timeout --host 172.28.176.1 --output runs/issue41/timeout-01
```

Both exact commands were executed on 25 October and returned **2 / BLOCKED**
because G1 is not frozen and this exact runner source/scope has no approved
binding. Neither reached capture or injection. They remain gated reproducible
collection commands, **not completed live acceptance/fault evidence**. Use the
actual reachable server address when admitted; localhost in WSL is not necessarily
the Windows CARLA host. The supplied address also timed out in the independent
read-only probe. Do not rerun into these existing output paths.

Prerequisites to a legitimate physical run: G1 owner/team publishes the exact
admitted stationary-car baseline and reviewed source/scope fingerprint, required
scenario/behaviour dependencies are resolved or an explicit bounded provisional
scope is legitimately authorized without bypassing the existing admission path,
and CARLA is reachable with exclusive ownership. No provisional actuation bypass
was introduced here. Retain subsequent failed runs and score a genuine physical
stop before claiming issue #41 acceptance. Missing depth and invalid depth use
existing `--fault missing_depth` and `--fault invalid_depth` mechanisms.

## Startup corrections awaiting source/scope admission review

The runner now requests `pre_operational_warmup=True` from the existing baseline
factory. Admission still runs before simulator/model construction. After the last
stack/detector reset, and before any operational cycle, it performs **two real
RGB-D tracking calls while physically braked**. The brake uses acknowledged
adapter dispatch with zero throttle/full brake; actual control and ego speed are
checked before and after each call. The stationary bound is read from unchanged
`configs/acceptance.json` (`stopped_speed_mps=0.1`). The synchronous owner does not
tick while inference is executing; no positive packet exists during this phase.

Warm-up capture clocks, source IDs, tracking duration, brake/speed checks and raw
arrays are retained with phase `warmup`. These calls do not enter FrameDetector,
the temporal filter, freshness-result counter, governor, controller or packet
dispatch. Their outputs are discarded. Their time is startup time, never reported
as operational latency. Source frames and simulation timestamps used operationally
must be strictly newer than the last discarded warm-up source.

The operational watchdog remains unarmed during this braked pre-operational phase.
It starts normally at the first operational cycle and retains all existing 0.1 s
processing/command-expiry and 0.5 s capture-age limits. Warm-up completion is **not**
motion eligibility: new operational frames must still satisfy the original fresh
result count, 2-of-3 track confirmation and all-track current valid depth/provider
checks. Empty, unsupported, expired or invalid observations remain HOLD. No labels
are used to hide unrelated detections.

Warm-up readiness is tied to the reset detector generation. A reset invalidates
readiness and its remembered source boundary; stepping then fails closed. Recovery
requires a fresh loop/episode and warm-up, not clearing a tripped watchdog in place.
Backend/capture/journal/brake/archive failures abort braked. Existing process/OS
freeze, RPC ordering and asynchronous fault-stop limitations still apply; this
phase does not claim a hard-real-time external brake guarantee.

Warm-up frames neither increment the operational cycle counter nor trigger the
injection. Timeout/missing/invalid-depth injection remains at **operational cycle
40**, using exactly the existing mechanism. No stationary-car stop was run during
this source-fix task. The corrected fingerprint must be reviewed and formally
bound before live execution; the previous `ea860...` fingerprint is obsolete for
these corrected source bytes. No binding or freeze status was changed here.

### Corrected source identity and offline validation

Current **uncommitted review input**, not an approved binding:

```text
e49901d1a096434e90b7b2dfb1ec5539df42cb0c906d1138a2f53a2d822e77f4
```

It covers the corrected source/SCOPE and the same 115 fingerprint inputs.
Independently re-hashing every LF-normalized input plus SCOPE reproduced it.
Do not copy the prior fingerprint or populate the baseline binding without review.
The baseline remains `TECHNICALLY_VALIDATED_CANDIDATE` and admission stays BLOCKED.

Startup/capture/runner tests: **58 passed**. Focused #41/freshness/freeze tests:
**160 passed**. Full pytest: **962 passed, 1 skipped, 3 subtests passed**.
Ruff, AST CARLA boundary, strict Sphinx `-W`, `git diff --check` and exact fingerprint
reproduction passed. Tests exercise the actual shared policy/filter/controller
with fake sensors/backend/actuator; no physical warm-up/stop or new CARLA
performance result is claimed. The eight original source additions were re-audited;
only the two adapter files changed. No CARLA import entered the core, and setup
placement geometry remains separate from sensor-derived decision inputs.

These two startup fixes are ready for **G1 source/scope review**, not automatic
admission. No physical-stop experiment is required to review the source fixes;
real scene/depth support, warm-up/brake delivery, fault response and physical
stopping still need the subsequent admitted live run. Any unsupported unrelated
track still forces HOLD; no successful live motion is promised by offline tests.

```{toctree}
:hidden:

evidence/issue41-recovery-20261026/README
evidence/issue41-recovery-20261026/ai-journal
```

```{toctree}
:hidden:

evidence/issue41-recovery-20261026/approach-qualification
```

```{toctree}
:hidden:

evidence/issue41-recovery-20261026/approach-live-update
```
