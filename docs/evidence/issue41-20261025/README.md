# Issue #41 live-validation handoff — 25 October 2026

This archive records the original pre-startup-fix source. The subsequent
[source corrections and new fingerprint](../../issue41_first_stop_runner.md)
supersede its source-readiness assessment, not these retained historical results.

**BLOCKED: no physical-stop or live-fault acceptance claim.** Existing integration
is retained unchanged at PR #99 head `b1c2871f741ba3ab71c4afefb0efbee4c5646cb0`.
All nine original commits retain Saviour Kwofie's authorship and history. Canonical
main `d1edba6` is already an ancestor; no normal merge was required. The original
checkout was clean and is untouched. This isolated feature checkout only adds
documentation and evidence.

## Actual dependency and admission state

- Issue #38 is CLOSED and PR #90 merged, but canonical G1 explicitly records
  **BLOCKED**. Do not infer G1 PASS from an issue being closed.
- `baseline_threshold_freeze.status=TECHNICALLY_VALIDATED_CANDIDATE`; frozen
  cruise/response are null. The admitted loader rejects it.
- PR #98 / issue #39 remains OPEN, with CHANGES_REQUESTED on #98. Issue #40 is
  OPEN. Their scenario/behaviour acceptance is not replaced by this bounded runner.
- The exact runner source/scope fingerprint required by the current preflight is
  `ea860b29f4d8f0378c798d140ea6127f795028ad69111948aa8d6194e4de5c6e`.
  This is a **review input**, not approval; it was not written into configuration.
  Source/scope changes require recomputation and owner/team review.

## What was already implemented and what was exercised

Existing code supplies the shared `ControlCycle`, operational perception/filter/
all-track policy/governor, `TrackedSurfaceProvider`, `RouteController`, exact-frame
RGB-D adapter, acknowledged dispatch, deadline watchdog, raw frame recording and
JSONL provenance. The offline contract exercises that same core composition with
synthetic input/actuators, rather than a separate acceptance-only controller.

Seven offline cases passed: near-surface normal braking, empty detection,
missing ID, invalid depth, missing depth, stale capture and detector failure.
The unit suite covers the real boundary with fake world/actuator components;
it does not prove physical braking or server acknowledgment latency.
The AST simulator-boundary check passed; core modules remain CARLA-independent.

Both documented commands in [the runner guide](../../issue41_first_stop_runner.md)
were actually executed from the repository root. The stop and injected-timeout
commands returned **2 / BLOCKED**, before model loading, simulator connection,
sensor capture or actuation. Additional missing-depth and invalid-depth commands
also returned 2. Their two rejection reasons are: unfrozen operational baseline
and absent G1-approved exact runner source/scope binding. All reports and logs
are retained. A correctly rejected command is **not** a passed fault injection.

## CARLA and physical-stop outcome

A separate read-only probe imported the installed CARLA client and attempted
`get_world()` with a 3-second timeout at `172.28.176.1:2000` and WSL
`127.0.0.1:2000`. Both timed out. No spawn, sensor, tick, world-setting or control
call was made. This is infrastructure/setup evidence, not BL-C/#41 failure timing.
Server version/map/rig cannot be verified from this probe; Town10HD_Opt / CARLA
0.9.16 / configured rig remain **requirements**, not observed live provenance.
Installed client/module and dependency identities are in the probe record.

**Physical stationary stop: not run. Stop margin: unavailable.** No screenshot,
video, live RGB-D target confirmation, real actuator fault response or physical
sensor-driven braking is fabricated. The prior braked-ego BL-D capture is not
counted as this issue's physical stop. Evaluation-only target gap code remains
outside the shared control decision input; live separation is still unverified.

## Retained evidence and reproduction

[Compressed validation evidence](validation-evidence.zip),
[checksum](validation-evidence.sha256) and [member manifest](validation-evidence.manifest.json)
retain exact baseline, branch/dependency context, command arguments/exit codes,
blocked reports, offline packet diagnostics, read-only probe, focused/full pytest
and Ruff logs. Files are byte-verified before packaging; no failed attempt is
selected away. No raw live arrays exist because admission stopped execution.

From this directory:

```bash
sha256sum -c validation-evidence.sha256
python -m zipfile -t validation-evidence.zip
```

After installing project/test/CARLA dependencies, run the repository-root commands
in the runner guide with new output directories and the actual reachable host.
Retain existing strict admission checks. Offline tests can run before G1 approval;
physical runs require legitimately admitted source/configuration/scope, resolved
applicable dependencies and an available exclusively owned CARLA server.

## Validation and readiness

- Focused integration suite: **111 passed**.
- Full pytest: **943 passed, 1 skipped, 3 subtests passed**.
- Ruff and AST simulator boundary: passed.
- Strict Sphinx, normal `git diff --check`, local links, archive/member hashes and
  original commit ancestry were checked after documentation packaging.
- Acceptance and timeout commands: reproducible **BLOCKED / exit 2**, not live PASS.
- No implementation bug was established by these checks; none was filed or fixed
  by weakening policy. Missing admission/reachability are prerequisites, not a new
  safety defect requiring an invented follow-up issue.

PR #99 is **not technically ready to leave Draft**; issue #41 is **not technically
closable**. Remaining work is an admitted real RGB-D stationary-car stop with
motion before braking, positive measured stop margin and visual evidence, live
fault/timeout actuator validation, and reviewed acceptance scoring/event evidence.
The runner intentionally has no automatic acceptance verdict; tests cannot replace
those missing measurements. No commit, push, PR-ready action or GitHub change was made.

```{toctree}
:maxdepth: 1

ai-journal
```
