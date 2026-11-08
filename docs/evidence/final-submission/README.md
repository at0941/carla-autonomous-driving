# Final submission evidence index

**BLOCKED_BY_CARLA_RENDERER_FOR_FULL_LIVE_QUALIFICATION.** The final
controlled recovery reached four completed scenarios before the Town03
shader crash. The completed scenarios also exposed qualification failures. The integrated candidate's
[admission record](admission.json) binds 274 files for offline identity.
Its source-bearing revision is `85f83ad56d03ab1d3891cb1a851c213a04a8fcc1`.
Subsequent documentation and evidence commits leave the bound inventory
unchanged. Text hashes normalise CRLF to LF. The binary model hashes use raw bytes.

## Final controlled recovery, 8 November 2026

The one fresh DX12/Low/port-3000 launch passed
[TCP/RPC and empty-world preflight](live/final-recovery-20261108/world-preflight.log).
All scenarios ran sequentially using revision
`57c72a354a4cb966d86ac3b5cd31d0c41eb9c62c` and seed 5308. The run
manifests record the exact inputs. No offline tests ran during timing qualification.

| Case | Result |
| --- | --- |
| [Traffic light](live/final-recovery-20261108/traffic-light/drive_report.json) | **MEASURED_FAIL**. The verified checkpoint loaded. At junction 468 it read 51 `none` and one `green` while the governing light was red. The ego entered on red and never stood on red. Goal reached with zero collisions. Control-step p95 **71.237 ms**. |
| [Pedestrian HOLD and clearance](live/final-recovery-20261108/pedestrian/drive_report.json) | **MEASURED_FAIL**. The pedestrian entered the scored corridor at **22.90 s** and the vehicle braked. At **24.00 s** it was stationary with `hold_state=blocked`. It stayed stationary with zero throttle during unknown evidence and stale-LiDAR faults. Fresh data showed `clear` by **28.50 s**, the walker cleared at **29.55 s**, and the vehicle resumed at **29.95 s**. Goal reached with zero collisions. The injected outage recorded **38 fault ticks** and the fault gate failed. Control-step p95 **53.242 ms**. |
| [Normal runtime timing](live/final-recovery-20261108/basic/drive_report.json) | **MEASURED_PASS_OVER_BUDGET**. Goal reached, zero collisions, lane-centre p95 **0.074 m**. Control-step p95 **53.612 ms**. **11.4%** exceeded **50 ms**, against the allowed **5%**. |
| [Moderate rain](live/final-recovery-20261108/rain/drive_report.json) | **MEASURED_FAIL**. Perception and control ran to goal with zero collisions and lane-centre p95 **0.118 m**. All 52 red-light reads were `none` and the ego entered on red. Control-step p95 **67.049 ms**. |
| [Town03 turn](live/final-recovery-20261108/turn/result.json) | **BLOCKED_BY_CARLA_RENDERER**. Town03 load was interrupted by the confirmed Windows [shader compilation fatal error](live/final-recovery-20261108/renderer-crash.json) for the recovered process. Port 3000 stopped responding and no drive report or turn telemetry was produced. |

Live work stopped after the confirmed crash. The completed red-light
failures and timing overrun independently block full qualification.
The pedestrian telemetry establishes the observed hold-and-release
sequence for that injected-outage attempt. The scored fault and timing
failures remain part of the result.

## Earlier integrated live attempts

See [live-summary.json](live-summary.json) for statuses, checks, and raw
telemetry hashes. Each attempt directory under `live/` contains its
manifest and result, plus the console, report, route and compressed
per-tick log when produced. Decompress `drive_log.jsonl.gz` to recover the
original JSONL bytes.

The initial attempts used revision `a7d8445d0d8efe7944d7fa252e6af29f6a95a334`,
seed 5308, Python 3.12.11, and CARLA 0.9.16 where connected. The Windows
server launch profile was DX12, windowed 640×360, Low quality, no sound,
normal rendering, RPC port 3000. The first basic attempt overlapped the
offline suite. Subsequent driving attempts used `OMP_NUM_THREADS=1`,
`OPENBLAS_NUM_THREADS=1`, and `MKL_NUM_THREADS=1`. Each retry's manifest gives its exact checkout
revision and the inventory in effect for that attempt.

| Case | Result and scope |
| --- | --- |
| [Town10HD_Opt basic S0](live/basic-attempt01/drive_report.json) | Goal reached, lane-centre p95 **0.089 m** on 1,618 scored ticks, no collisions, settings restored. **MEASURED_PASS_OVER_BUDGET**, control-step p95 **221.003 ms**. [Retry](live/basic-attempt02/result.json) blocked at CARLA preflight after the Town03 load failure. |
| [Crossing pedestrian](live/pedestrian-attempt01/drive_report.json) | Walker entered the scored band at **16.05 s**, **22 brake ticks**, clear and resumed at **19.15 s**, zero collisions. No `hold` mode ticks appear in the per-tick log. Live stale/unknown hold and fresh-clearance release remain unverified. **MEASURED_PASS_OVER_BUDGET**, step p95 **52.996 ms**. |
| [Red-light showcase](live/traffic-light-attempt01/result.json) | **BLOCKED_MISSING_MODEL**. This earlier attempt predates checkpoint inclusion. Live red stop, release, and delay remain unverified. |
| [Stopped-car overtake](live/overtake-attempt01/drive_report.json) | **One completed pass**, return to route and goal reached, zero collisions, peak **2.342 m/s**. **MEASURED_PASS_OVER_BUDGET**, step p95 **59.915 ms**. |
| [Parallel parking](live/parking-attempt01/drive_report.json) | **MEASURED_PASS**, 10 m configured gap, 9.25 m detected slot, final front/rear clearance **2.71/2.45 m**, lateral error magnitude **0.11 m**, heading error **0.1°**, zero collisions and settings restored. |
| [RL cruise advisor](live/rl-attempt01/drive_report.json) | **319** decisions (22 at 3 m/s and 297 at 4 m/s), peak **3.998 m/s**, goal reached. At **36.25 s**, the 2.822 m/s target matched the 2.82 m/s sight cap and was below the advisor actions used. **MEASURED_PASS_OVER_BUDGET**, step p95 **58.763 ms**. |
| [Moderate rain showcase](live/rain-attempt01/result.json) | **BLOCKED_MISSING_MODEL**. The live rain run was not started. |
| Town03 left turn | The [first attempt](live/turn-attempt01/console.log) timed out during map load after 300 s. The [second](live/turn-attempt02/result.json) was interrupted by an operator-reported fatal crash. After a full restart on the stable profile, the [world preflight](live/turn-attempt03/world-preflight.txt) passed. The [third attempt](live/turn-attempt03/result.json) then stopped during Town03 map load after an [operator-reported shader compilation fatal error](live/turn-attempt03/operator-error.txt). None produced a drive report. |

Further live validation stopped after the shader crash. The unfinished
Town03 turn, baseline timing retry, and further pedestrian HOLD and
timing qualification are **BLOCKED BY CARLA SHADER/RENDERER INSTABILITY**.
These earlier attempts predate the final recovery above.
Interrupted attempts are failure records.

The default timing gate allows at most 5% of steps above 50 ms. The
over-budget outcomes above retain that classification. The current
candidate has no verified ambient-traffic lap, 10/10 showcase result,
nine-second red delay, 50 km/h lane change, or right turn after red.
The earlier [mapless narrative](../../mapless_autonomy.md) describes other
revisions. [Batch 35 historical acceptance](../TEST-08-acceptance/README.md)
and the [historical G1 admission](../../gates/G1-admission.json) retain their
original scope.

## Offline results

- The final [current-runtime recheck](offline/final-recovery-pytest.txt)
  reported **2349 passed, 1 skipped, 1 xfailed** with no failures. It used
  `python scripts/run_submission_tests.py -q -n 10 --dist worksteal --tb=short`
  after live validation stopped. Compileall, Ruff, the simulator boundary
  check, offline identity and Sphinx warning-as-error build passed.

- [Traffic-light model verification](offline/traffic-light-model.json) passed
  58 focused tests, including CPU inference at the trained scale and
  the showcase scale. The user-supplied `models/light_v1.pt` is tracked
  and bound by its raw SHA-256 in the current admission.

- Compileall, Ruff, simulator boundary and Sphinx warning-as-error build
  passed. The simulator boundary imported 181 core modules with simulator
  imports blocked. Collection found 2,360 tests. The current suite selected
  2,349 after one live and ten named historical exclusions.
- The [current suite](offline/pytest.txt) reported **2,346 passed,
  1 failed, 1 skipped, 1 xfailed**, plus 5 passed subtests, with ten
  xdist workers. The failed watchdog test measured 100.063 ms against a
  strict 100 ms p95 bound. It [passed in isolation](offline/watchdog-rerun.txt)
  with the assertion unchanged. The skipped optional RL training smoke
  passed separately in the prior integration audit. The current suite
  exercised mapless, Batch 35, parking, traffic-light and RL cases.
- [S0](offline/s0-aggregate.json), [P1](offline/p1-summary.json) and
  [fault replay](offline/faults.json) passed. The
  [Batch 35 harness](offline/batch35-harness.json) collected all six
  attempts and returned `NOT_ACCEPTED` for one simulated repeat.
- The four historical-affected test files passed 60 tests on `dbb892c`
  in the integration audit. Its
  [historical admission audit](offline/historical-admission-audit.json)
  passed 19 negative probes.
- A fresh local clone reproduced the offline identity using the existing
  Python dependencies. Probes independently rejected source mutation, an
  added config and changed policy bytes. Remote LFS download and a full
  Windows install were outside that check.

See the [marker setup and validation guide](../../final_submission.md)
for the commands and exact model requirements.
