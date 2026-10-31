# Issue #41: shared control-cycle groundwork

## Current source-fix status — 25 October 2026

The two startup gaps are corrected in the uncommitted source: supported minimum
start placement (at most 25 m) replaces the fixed 40 m target, and an explicit
braked model/tracker warm-up discards all outputs before fresh operational
confirmation. See [startup behavior and limits](issue41_first_stop_runner.md).
These are source changes for admission review, not a G1 approval or physical-stop
claim. The earlier validation below describes the original pre-fix source and
retained failed attempts; its fingerprint and test counts are historical.

## Current live-validation status — 25 October 2026

[Verified validation and admission results](evidence/issue41-20261025/README.md)
retain the existing runner commands and their actual outputs. PR #99 contains all
nine of Saviour Kwofie's commits and all canonical main through `d1edba6`; no
merge/rebase or replacement implementation was needed. The existing shared cycle,
RGB-D adapter, controller/provider, watchdog, JSONL journal and offline fault
contracts are reused unchanged.

**Still BLOCKED for physical-stop acceptance.** Issue #38 is closed and PR #90
merged, but canonical `docs/gates/G1.md` explicitly records BLOCKED;
`configs/mission_baseline.json` is `TECHNICALLY_VALIDATED_CANDIDATE`, with no
approved runner source/scope binding. Issue closure is not G1 PASS. The guarded
stop/timeout/missing-depth/invalid-depth commands all exited 2 before any CARLA
connection or actuator dispatch. This is correct rejection, not physical braking
acceptance. PR #98 / #39 remains open with CHANGES_REQUESTED; #40 is also open.
Do not substitute this bounded runner for disputed S1–S5 scenario acceptance.

The seven-case offline contract passed, all 111 focused integration tests passed,
and full pytest passed 943 tests (1 skipped, 3 subtests). Read-only CARLA RPC probes
at `172.28.176.1:2000` and WSL `127.0.0.1:2000` both timed out after 3 seconds.
No new physical run, stationary stop, stop margin, screenshot or live fault response
is claimed. No gates, source bindings, timing/validity/all-track guards or
thresholds were overridden. The earlier sections below remain historical
preparation records, not the current dependency/admission assessment.


The bounded live composition and commands are documented in
[the first-stop runner guide](issue41_first_stop_runner.md). It remains unverified
in live CARLA and retains admission checks; it does not complete issue #41.

Prepared 22 October 2026 against the uploaded main snapshot (8dee7b1).
This patch is partial integration infrastructure. It does not complete #41,
admit a G1 configuration, or demonstrate a CARLA obstacle stop.

## Contents and behavior

`autonomy.control_cycle.ControlCycle` composes a reset autonomy stack with a
packet actuator. It requires aligned depth and the original capture-start host
clock; rejects wrong episodes and non-increasing frames/timestamps; verifies
that each returned command belongs to the input observation; requires host
expiry; and checks simulation and host expiry before dispatch. An invalid
observation can dispatch only zero throttle with full brake.

The actuator must recheck expiry immediately at dispatch. The CARLA binding
`carla_adapter.control_cycle.AcknowledgedPacketActuator` supplies the client to
the existing `FixedVehicleAdapter.apply_packet` acknowledged batch path. It
does not tick the world or alter the existing S0 navigation runner.

Capture, inference, packet-validation, and dispatch exceptions request a stop,
propagate the error, and latch the boundary until explicit reset. Reset requests
a stop before resetting the stack. Close requests a stop and closes the stack,
including when stop raises. Sensor/world restoration remains the owner's job.
`fault` records the latest boundary fault; it is not a persistent event log.

## Intended live composition (not a runnable acceptance command)

The live owner must build the stack through the repository's applicable
baseline admission path. This helper must not bypass
`baseline_operational_stack` or change frozen configuration status.

```python
from autonomy.control_cycle import ControlCycle
from carla_adapter.control_cycle import AcknowledgedPacketActuator

# stack: admitted, configured operational perception/governance stack
# adapter: FixedVehicleAdapter; client: live CARLA client
# current_sim_time: reads the current simulation snapshot, not capture time
cycle = ControlCycle(
    stack,
    AcknowledgedPacketActuator(adapter, client),
    simulation_clock=current_sim_time,
)
cycle.reset(episode_id=episode_id, graph=lane_graph)
try:
    # bounded_capture owns ticks and returns aligned RGB/depth/ego in FrameBundle.
    # Record capture_started_monotonic_s BEFORE that capture's tick.
    result = cycle.capture_and_step(bounded_capture)
    # The owner persists result's packet, source IDs, diagnostics, both expiry
    # values, dispatch clocks and acknowledged-return clock with run provenance.
finally:
    cycle.close()
    # The owner also closes sensors/world in its own independent finally block.
```

All clocks must refer to the same host monotonic clock where required. The owner
must ensure only one tick/control source and dispatch immediately in the owned
synchronous cycle. CycleResult records the time after apply_packet returns;
only an actuator with acknowledged dispatch gives that time acknowledgment
meaning. It is not measured capture-to-physical-braking latency.

## Limits and work still needed

- Calls are synchronous. A raised capture timeout requests a stop; a call that
  hangs forever cannot be interrupted by this helper. Bound sensor calls and
  implement/validate an independent actuator watchdog before live use.
- Existing adapter.stop is asynchronous/best effort. Stop requests do not prove
  braking acknowledgment, deceleration, stopping distance or a stationary car.
  Stop failures propagate, and can supersede the original raised error; inspect
  `fault` and exception chaining. Never record these failures as a successful stop.
- The injected operational stack remains responsible for observation-age
  budgets, tracking warmup, depth validity, corridor selection and governance.
  The generic boundary alone cannot certify an arbitrary injected policy.
- Scenario-level composition, a validated corridor/clearance provider,
  controller bridge and acceptance entry point remain outstanding. The follow-up
  capture-loop connection below does not modify s0_runner.py.
- Integrate with the scenario/events work (#98, subject to current team status),
  then validate stationary-car stopping, recovery and fault cases on a working
  CARLA machine under the admitted G1 configuration. Local graphics startup
  failure prevents that evidence on the user's current machine.
- Offline tests use synthetic detections and fake actuators. No YOLO inference,
  real sensor streams, CARLA server, scenario acceptance or live stop is claimed.

## Apply and validate on Windows

Extract the six new files at the repository root on
`feat/41-perception-control-integration`. Preserve existing files if extraction
reports a collision; do not force an overwrite. No existing source is replaced.

In the repository's PowerShell terminal:

```powershell
$env:PYTHONPATH = "$PWD\src"
.\.venv\Scripts\python.exe -m pytest -q tests/unit/test_control_cycle.py tests/unit/test_control_cycle_operational.py tests/unit/test_acknowledged_control_cycle.py
```

Expected for the new tests: **25 passed**. The existing Ultralytics-dependent
baseline entry-point test remains part of the user's previously passing suite.

Local preparation validation: the three new test files plus existing freshness,
stack and speed-governor tests produced **80 passed, 1 deselected**. The deselected
test was `test_frozen_baseline_entry_point_uses_the_same_startup_gate`, because
this preparation environment lacks Ultralytics. No local pass for that test is
claimed. Ruff passed for the five new Python files. G1 remains unmodified.


## Follow-up: owned RGB/depth loop and JSONL journal

`carla_adapter.rgbd_control_loop.create_baseline_rgbd_loop` now composes the
existing `RGBDCapture`, the shared `ControlCycle`, and acknowledged packet
actuator. It calls `baseline_operational_stack` and checks capture/world/ego
ownership, episode, complete camera-rig fields and fixed timestep before reset.
A candidate/unfrozen baseline is rejected before any loop tick; no gate status
is overridden. Calibration uses the existing optical-to-rear-axle transform.

Each `loop.step()` records the capture-start clock before one owned tick,
joins the exact RGB/depth/ego frame, checks callback errors and dispatches via
the shared cycle. Tick and join calls use the existing owner's and capture's
bounded timeouts. Those individual timeouts do not constitute a hard total
cycle deadline or an independent actuator watchdog.

`CycleJournal(path, provenance=...)` exclusively creates a JSONL file and
flushes each event. Events include run start, cycle start, joined capture,
acknowledged command result (including both expiry values and clocks), and
cycle failure when the journal remains writable. It stores no raw images.
A logging failure closes the cycle and requests a stop; no later tick is
allowed on that loop, including after a post-dispatch logging failure.
A stop failure propagates, so a final failure event may be absent. An incomplete
journal is never evidence of a successful stop or completed run.

The scenario owner supplies provenance: source commit and dirty state, effective
configuration identity, model/map/route/vehicle identities, server/client build,
installed depth-convention evidence and environment. JSONL creation and flush
are not an immutable archive, a power-loss durability guarantee, or admission
verification for those caller-supplied facts. Verify the installed depth
convention independently; the argument does not establish it experimentally.

The intended composition is:

```python
from carla_adapter.rgbd_control_loop import CycleJournal, create_baseline_rgbd_loop

# owner and RGBDCapture are already open, and all other inputs belong to the
# scenario owner. The factory constructs and resets the admitted stack.
journal = CycleJournal(new_run_path, provenance=run_provenance)
loop = None
try:
    loop = create_baseline_rgbd_loop(
        owner, capture, adapter, backend, policy,
        baseline_path=baseline_path,
        source_id=source_id,
        model_version=model_sha256,
        established_depth_convention=verified_convention,
        capture_timeout_s=capture_timeout_s,
        episode_id=episode_id,
        graph=lane_graph,
        journal=journal,
    )
    # The scenario owner defines termination and persists raw/video evidence.
    result = loop.step()
finally:
    if loop is not None:
        loop.close()
    else:
        journal.close()
    # Sensor/world context managers must still independently attempt cleanup.
```

This follow-up is still composable infrastructure rather than a complete
scenario command. It does not implement an independent watchdog, corridor
clearance semantics, route-controller integration, raw capture archival or
stationary-car acceptance. Live actuation remains unvalidated. Keep #41 open
and the PR draft while these obligations remain.

Validation during follow-up preparation: **111 passed, 1 deselected** across
new loop tests, existing RGB/depth tests and the earlier six-file focused test
set. The same Ultralytics-dependent frozen-baseline entry-point test was
excluded locally; no local pass for it is claimed. The new loop file contains
**21 tests**, all offline with fake world/actuator/backend components. Ruff
passed for the two new Python files. No live CARLA test was run.

Windows focused validation:

```powershell
$env:PYTHONPATH = "$PWD\src"
.\.venv\Scripts\python.exe -m pytest -q tests/unit/test_rgbd_control_loop.py tests/unit/test_rgbd_capture.py tests/unit/test_control_cycle.py tests/unit/test_control_cycle_operational.py tests/unit/test_acknowledged_control_cycle.py tests/unit/test_operational_freshness.py tests/unit/test_stack_skeleton.py tests/unit/test_speed_governor.py
```

With the user's installed dependencies, the expected combined count is
**112 passed**; this is an expectation to verify, not a recorded Windows result.


## Follow-up: host deadline watchdog (23 October 2026)

The baseline factory now attaches `autonomy.watchdog.WatchdogPacketActuator`
after the initial braked stack reset. Its per-cycle budget comes from the
existing admitted `operational_gate.max_step_wall_s`; no baseline status or
threshold is widened. Each cycle arms the budget before logging/capture.
Between cycles the previous acknowledged packet's host expiry stays armed.
Beginning another cycle cannot extend that expiry without a timely dispatch.

A monitor thread watches the host deadline independently of the control-loop
thread. On expiry it latches a fault and repeatedly requests braking. Subsequent
cycle starts and dispatches are rejected. A late in-flight dispatch return is
checked again, rejected and followed by another brake request. Reset requires
an explicitly reconstructed monitor/loop and stack episode; there is no automatic
resume after a watchdog timeout. Cold inference that exceeds the admitted budget
also trips the watchdog; any pre-loop warmup must remain braked and must not
relabel a cold result as fresh.

The `RGBDControlLoop` baseline factory enables this wrapper automatically.
Direct test-only construction can omit it. A pre-tick check prevents a later
tick when timeout is already known. A tick/RPC already in flight cannot be
recalled. The wrapper never ticks the simulator itself or holds its state lock
across actuator network calls.

### Scope of the protection

This is a **same-process Python thread**, not an external watchdog process or a
server-enforced command lease. It cannot guarantee action while the interpreter
or operating system is frozen, or if native inference holds the GIL indefinitely.
The stop path may block or fail when CARLA is unreachable. Remote ordering can
allow an in-flight positive command to reach the server after an earlier brake
request; repeated brakes and post-return rejection are best-effort compensation,
not proof that no transient actuation can occur. Live concurrency/order/latency
validation remains mandatory before operational acceptance.

`status()` records the latched reason, armed deadline, brake request count and
stop-call failures. The loop includes status snapshots in command/fault journal
events when logging is available. A thread that has timed out cannot persist a
record through a permanently stalled control thread/journal; these snapshots are
not an independent persistent watchdog event stream. Physical stop is never
marked verified by this monitor.

`close()` signals a final stop request and bounds its monitor join. It reports a
blocked monitor or stop-call failure. The underlying stop call made by the control
cycle can itself block, so complete loop teardown is not guaranteed bounded.
The scenario owner must always attempt sensor/world cleanup independently.

Earlier sections describe the two preparatory patches. The watchdog obligation
is now partly implemented by this thread monitor; external/process-wide failure
coverage, live latency validation, corridor/controller/scenario composition and
stationary-car acceptance evidence remain outstanding. Keep PR #99 Draft and
issue #41 open. No live CARLA run or stopping-distance evidence is claimed.

### Verification of this follow-up

- New standalone watchdog tests: **18 passed**.
- Existing capture-loop test file now has **24 tests**, including stalled capture,
  inference and logging composed with the monitor and actual shared control cycle.
- Combined nine-file focused suite during preparation: **132 passed, 1 deselected**.
  The same Ultralytics-dependent frozen-baseline entry-point test was excluded.
- Ruff: passed for the four new/updated Python files.
- Full repository suite and Sphinx build: not run during watchdog preparation.

In the user's environment, run the prior combined command with
`tests/unit/test_watchdog.py` added. Expected: **133 passed**, to be verified on
Windows. Test brake calls use fake actuators; wall-clock timing assertions are
bounded coordination checks, not measured live braking deadlines.

## Follow-up: fixed-route controller bridge (24 October 2026)

`autonomy.route_controller.RouteController` adapts `MissionEpisode` to the
`TrackedGovernancePolicy` controller callable and its `reset`/`hold` hooks.
Construct it from the validated mission's `ControllerConfig`, copied waypoints,
route SHA-256 and exact fixed timestep, then pass it as the policy's controller.
The policy's explicit episode reset starts the mission. HOLD/resume preserves
the same mission and its single route installation. Zero governed speed means
temporary HOLD and suppresses new goal completion; releasing HOLD permits the
existing endpoint controller to finish and retain its completion latch.

```python
from autonomy.route_controller import RouteController
from navigation_control.types import ControllerConfig

controller = RouteController(
    ControllerConfig(**mission.config["controller"]),
    mission.waypoints,
    mission.route_sha256,
    dt_s=mission.config["runtime"]["fixed_delta_seconds"],
)
# Supply controller to TrackedGovernancePolicy. Its reset calls controller.reset().
# Keep the existing admitted baseline factory and shared dispatch boundary.
```

The bridge rejects changed episodes, repeated/backward observations and changed
timesteps before advancing mission state. A late fault may still request HOLD
on the exact input object just evaluated; repeated HOLD for that input is
idempotent. `last_result` exposes controller diagnostics for the future runner.
The HOLD hook returns full brake, and the existing stack/cycle remains responsible
for enforcing and dispatching its fault brake command.

Tests cover route preservation, endpoint HOLD/release, explicit reset, invalid
inputs and late-fault HOLD. A composed test uses the actual tracking/governance
stack, bridge and ControlCycle with a fake backend/actuator: warmup brakes,
governed motion reaches dispatch, and stale capture triggers HOLD and a stop
request without reinstalling the route. No simulator truth enters the bridge.

This remains partial integration. It supplies neither perceived corridor coverage
nor curvature preview to governance, raw capture archival, scenario execution or
live acceptance. No G1 setting is changed and the S0 runner is untouched. Keep
issue #41 open and PR #99 Draft until the remaining requirements are verified.

## Follow-up: bounded surface provider and offline command (25 October 2026)

`autonomy.surface_provider.TrackedSurfaceProvider` extracts the current aligned
depth-to-front-offset calculation used in the measured approach scripts into a
reusable policy provider. It requires every detection to have a matching current,
confirmed, depth-valid track with the same episode/frame/source/model. It uses
the current frame's depth estimate rather than historical median distance and
subtracts the supplied rear-axle-to-front offset once. Every object is considered
potentially blocking; no lateral exclusion is made from a surface point.

**This is not the missing full-corridor coverage estimator.** Its point-based
longitudinal gap has only the bounded straight-approach interpretation; it cannot
establish full extent, arbitrary-bend clearance or empty-road visibility. It
always returns `clearance_valid=False`. An empty batch, missing ID, expired track,
invalid depth or incomplete association produces an invalid observation and HOLD.
The exact live scope still requires G1 admission through the existing factory.
Do not substitute this provider for validated clearance/resume evidence.

Run the reproducible offline integration/fault checks from a clean checkout with
the project and test dependencies installed:

```powershell
$env:PYTHONPATH = "$PWD\src"
.\.venv\Scripts\python.exe scripts/check_issue41_integration.py --output "$HOME\Downloads\issue41-offline-01.json"
```

Use a new output filename each run; existing files are not overwritten. Exit 0
requires `OFFLINE_CONTRACT_PASS` across seven cases: near-surface normal braking,
empty detections, missing IDs, invalid depth, missing depth, stale capture and
detector failure. Every case first observes startup full brake followed by a
positive command, then checks that later packets cannot authorize throttle.
Normal governed stopping requires a positive brake; invalid observations require
full brake or a boundary stop request. No physical stopping claim follows from
those command checks.

The runner composes the actual `operational_stack`, `TrackDepthFilter`, surface
provider, `TrackedGovernancePolicy`, `SpeedGovernor`, `RouteController` and
`ControlCycle`. Only arrays/detections, a fixed ego pose, clock and actuator are
fixtures. The JSON report contains packet diagnostics, clock validity intervals,
stop requests, explicit fixture parameters and line-ending-normalized source
hashes. It records `g1_admission=False`, `live_acceptance=False` and
`physical_stop_verified=False`. This offline path does not load or alter the
candidate baseline and provides no option to bypass live baseline admission.

Preparation validation: 187 passed, one Ultralytics-dependent baseline entry-point
test deselected; Ruff and the AST simulator-boundary check passed. The command
produced `OFFLINE_CONTRACT_PASS` for all seven cases. The 13 new unit tests cover
provider evidence association and the composed offline command. The earlier
Windows controller-focused command passed 45 tests separately.

The issue #41 live acceptance/fault command, harness/CARLA path equivalence,
validated full-corridor coverage, raw sensor archival and first measured car stop
remain outstanding. Neither this report nor CI closes those acceptance boxes.

```{toctree}
:maxdepth: 1

evidence/issue41-20261025/README
```
