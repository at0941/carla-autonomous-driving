# Issue #41: shared control-cycle groundwork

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
