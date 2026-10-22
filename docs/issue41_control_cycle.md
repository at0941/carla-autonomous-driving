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
- A production RGB/depth capture loop, validated corridor/clearance provider,
  controller bridge, structured run/fault logging and scenario entry point
  remain to be implemented/composed. This patch does not modify s0_runner.py.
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
