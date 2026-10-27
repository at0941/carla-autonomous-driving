# Issue #41 recovery — 26 October 2026

Status: **BLOCKED — normal target-induced stop remains unproven**. Exact reconstructed-source authorization was received and fresh live runs were retained.

The lost `/tmp/issue41-live` raw runs, uncommitted source and validation logs
are not reconstructed evidence. Previously discussed physical motion, fault
stopping and scene observations remain unverified historical observations.
There is no current normal-stop or moving-fault PASS.

## Durable recovery

The clean checkout at committed HEAD `897bd126cb098ccc29a9a16f9b06c1052ca13d73`
was copied to `/home/alan/issue41-live`; its Git worktree registration was repaired.
The pending merge was no longer present. Latest fetched canonical main
`ae6a83d6ba54cbc09121a326bb5e95f6740970d4` was merged with
`git merge --no-commit --no-ff upstream/main`. It applied cleanly and remains
uncommitted. No existing commit was amended or recreated.

All new evidence belongs here or in `/home/alan/issue41-live/runs/issue41/`;
neither location is ephemeral `/tmp`. Raw runs must use new directory names.

## Reconstructed changes

The runner selects rear-axle frozen-route progress **s=79 m**, derives the actor
origin offset from the frozen route's original spawn, checks native Driving
membership and the unchanged bounded straight geometry, and passes the entire
unchanged frozen route to the controller. This scene has **not yet been live
reverified**. No class/target filtering or world-object deletion was introduced.

Braked warm-up is followed by a separate all-track sensor/depth preflight:
three confirmation-window samples plus the existing one-second stopped-duration
coverage at 0.05 s. Every observation from the third sample onward must be valid.
All preflight outputs are discarded. Backend reset invalidates warm-up eligibility;
a second braked warm-up and fresh operational confirmation are required. No
preflight result enters the operational temporal filter or authorizes motion.

On operational failure, the existing watchdog still requests braking. An
owner-thread full-brake RPC additionally records explicit acknowledgement/failure
using a separate client's unchanged 0.1 s delivery-reserve timeout, before disk
archival. It does not alter command expiry or the watchdog.

## Reconstructed identities and explicit authorization

See [proposal.json](proposal.json), [proposed admission](proposed-admission.json)
and [proposed mission config](proposed-mission-baseline.json). These preserve the **initial evidence-only proposals** before authorization. All admitted
values and stationary-vehicle-only scope are unchanged. These initial proposals were subsequently explicitly authorized by the user and
applied locally. The prior production record is preserved byte-for-byte at
`docs/gates/history/G1-admission-pr98.json`. No GitHub publication occurred.

The exact proposed runner fingerprint is:

`c3ac22dfa47432e9d3407acde548f7c3577ecf68ba6a0de2dd4f524019ad668c`

The 125 source/config/calibration inputs are bound in the proposal. The mission
full-JSON semantic identity and file SHA256 are in `proposal.json`. Changing any
bound source requires recomputation and fresh review; previous authorizations
for lost-source fingerprints did not authorize this identity. The user then
explicitly authorized this exact reconstructed fingerprint and fresh live runs.

## Reproduction and verification

From the durable checkout, using the existing shared virtual environment:

```bash
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python docs/evidence/issue41-recovery-20261026/verify-proposal.py.txt
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python scripts/check_g1_admission.py
```

The first command exercises the production loader against an isolated exact
proposal and 14 negative probes; every mutation is rejected. It never changes
production admission. Before authorization the second rejected the reconstructed source inventory as
designed. After applying the authorized exact proposal it reports
`IDENTITY_AND_LOADER_PASS`. Fresh CARLA runs are described below.

The full initial suite reports **1,052 passed, 4 failed, 1 skipped, 3 subtests
passed**. Four failures concern current production admission or its historical
canonical-loader inventory assertion while the proposed rebind is unapplied.
This is retained as the initial, pre-authorization result. After exact binding
and reconciliation of historical PR98 tests, the full suite reports
**1,056 passed, 1 skipped, 3 subtests passed**.
Runner/RGB-D tests: **58 passed**. New recovery tests: **4 passed**. Existing G1
negative/admission suite: **25 passed, 2 failed** (the same unapplied-binding
and historical-inventory assertions). Ruff and AST simulator boundary passed.

## Fresh live evidence and remaining acceptance

Acceptance requires fresh s=79 m braked preflight, normal stationary-car stop,
and moving fault acceptance. The authorized attempts below retain visible
tracks, source/decision/actuator clocks, genuine motion, target-induced braking,
zero-speed/HOLD, physical stop/gap and sustained HOLD. A guard-induced stop or
initial at-rest gap cannot count as normal target-stop acceptance. Preserve every
failed run. Do not raise the 25 m depth or any freshness/processing/TTL limit.


All four runs verified CARLA client/server **0.9.16**, **Town10HD_Opt**, OpenDRIVE
`5d883b799f634030af92be1e9d79d107845540ba04338e8c60e095be1aef7be7`.
Frozen-route s=79 m is road **21**, lane **−1**. The local yolo26n hash, BoT-SORT,
640 inference, confidence 0.25, 640×360/90-degree rig, axial depth and all policy
inputs are captured in each exact config/source snapshot. Startup target actor
offset was 20 m, gap 15.208226 m versus required envelope 15.142001 m, target
axial box 16.133334–20.925116 m. Setup truth never entered runtime decisions.

Every run passed a **23-frame braked preflight**, containing only car detections.
This is evidence for that stationary prefix, not the moving trajectory.

| Fresh run | Actual result |
| --- | --- |
| `recovery-stop-01` | Genuine motion to 2.107883 m/s. First raw frame 362103 at 2000.432036 s; first confirmed/admitted frame 362104 at 2000.482036 s. At cycle 52/frame 362153 a second car entered the right edge of RGB and was unconfirmed, correctly forcing zero-speed/HOLD at gap 12.978822 m. Physical speed fell below 0.1 m/s at frame 362158, gap 12.614799 m; settled gap 12.616156 m. Later watchdog expiry ended the run. **Not target-induced stop acceptance**. |
| `recovery-timeout-01` | Cycle-40 deterministic timeout, prefault speed 1.584435 m/s; acknowledged terminal full brake in **4.097956 ms**. Physical samples 1.402361 → 0.166804 → 0.000085 → 0 m/s; stopped gap 13.944415 m. |
| `recovery-missing-depth-01` | Cycle-40 missing aligned depth, prefault speed 1.584435 m/s; acknowledged terminal full brake in **3.763191 ms**; same measured physical stop sequence/gap. |
| `recovery-invalid-depth-01` | Cycle-40 NaN depth, prefault speed 1.584435 m/s. **493 acknowledged postfault full-brake packets**, no positive throttle; first fault packet acknowledgement took 1.072233 ms after dispatch. Physical speed below 0.1 m/s at frame 387076, gap 13.944415 m. A later watchdog termination acknowledged terminal braking in 6.575816 ms; that later RPC is not the initial fault-response latency. |

All raw reports keep `INCOMPLETE` and `physical_stop_verified=false`: the runner
never silently promotes a partial/fault run into normal acceptance. The posthoc
[review](live-review.json) records the moving fault responses separately. All
four runs restored settings and left no actor leaks. Timeout/missing-depth have
20 postfault samples (under one second between first and last); do not infer a
longer physical HOLD observation from them.

The decisive normal failure is a **scene/all-track limitation**, not an ID switch:
target car 1 remained current/confirmed/depth-valid, while new car 2 first appeared
with confidence 0.571656 and no confirmation history. It gained valid supported
depth on the next frame; the existing conservative HOLD latch correctly did not
resume motion. Later misses/expiry of that additional track were retained. See
[diagnostic RGB](guard-stop-frame.png), with boxes drawn only on a derived image.
No unrelated detection was suppressed and no clearance was fabricated. The
subsequent watchdog expiry is an additional timing failure; its failed cycle has
no completed detector-stage timing, so it cannot be attributed to inference alone.

**Remaining blocker:** establish a legitimate target-induced stop and sustained
HOLD on a moving approach that remains supported by the unchanged all-track
policy and timing limits. This s=79 m stationary preflight does not establish
that. No change to scope, scene binding, safety policy or thresholds was made in
response to the failed normal run. #41 remains open and PR99 is not ready to
leave Draft on this evidence.

## Durable evidence packaging

Raw arrays and exact snapshots remain at
`/home/alan/issue41-live/runs/issue41/recovery-*` (1,392,337,204 bytes over 2,230
files). [raw-manifest.json](raw-manifest.json) records every size/hash.
[run-metadata.zip](run-metadata.zip) is a 1,462,156-byte compact copy of reports,
all JSONL records, exact source/config snapshots and authorized admission record;
raw arrays are retained locally outside Git. Failed attempts were not overwritten.
[hash-verification.json](hash-verification.json) confirms source, config, every
archived RGB/depth checksum, ZIP CRC and metadata-member hashes.

```bash
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python docs/evidence/issue41-recovery-20261026/review-runs.py.txt
```

This posthoc script never imports CARLA, calls an actuator, or feeds evaluation
truth into a decision. It reproduces the compact metadata archive and review.
The exact commands were, from the durable repository root:

```bash
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python -m carla_adapter.first_stop_runner --execute --host 172.28.176.1 --output runs/issue41/recovery-stop-01
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python -m carla_adapter.first_stop_runner --execute --fault capture_timeout --host 172.28.176.1 --output runs/issue41/recovery-timeout-01
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python -m carla_adapter.first_stop_runner --execute --fault missing_depth --host 172.28.176.1 --output runs/issue41/recovery-missing-depth-01
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python -m carla_adapter.first_stop_runner --execute --fault invalid_depth --host 172.28.176.1 --output runs/issue41/recovery-invalid-depth-01
```


## Subsequent approach-qualification investigation

[Approach qualification](approach-qualification.md) corrects the earlier claim
that the second “car” entered FOV at cycle 52: it is already visible in the
first retained RGB, but only enters **detector output** then. Its exact map-object
identity is unresolved while CARLA is unreachable. The new braked-only survey
procedure and its infrastructure-blocked attempt are documented separately;
prior physical/fault evidence and source binding are unchanged.


## Latest live qualification result

CARLA was restored. [Live approach update](approach-live-update.md) records
145 candidate sites, the static trash-can identity, nominal s=79 sampled
qualification and the one completed 600-cycle normal retry. That run had no
watchdog fault but still stopped due to new unconfirmed trash-can ID2, so
normal target-stop acceptance remains BLOCKED. Original moving-fault evidence
and exact runtime/configuration binding are unchanged.


## Archived raw validation logs

[raw-validation-logs.zip](raw-validation-logs.zip) preserves six raw generated
logs byte-for-byte, including their original whitespace. Their contents were
not edited or normalized. The standalone working-tree copies were removed;
references to these outputs now mean **archive members**, not standalone files:

- `approach-sphinx.log`
- `approach-survey-03.log`
- `live-followup-sphinx.log`
- `pytest.log`
- `sphinx-final.log`
- `sphinx.log`

Archive SHA256: `5e0829681322da41aeeba562736d49ae695f860f70287e0b39730e21f541fd4f`.
[raw-validation-logs-manifest.json](raw-validation-logs-manifest.json) records the
archive size/hash and each member's uncompressed size/SHA256. This packaging
change does not change any recorded validation or acceptance result.


## 27 October sensor-only correction investigation

[False-positive investigation](perception-fp-20261027/README.md) reproduces the
learned detector error directly and records rejected correction candidates.
No safe production correction was validated; normal #41 acceptance remains
BLOCKED. Existing source/configuration binding and moving-fault evidence are
unchanged.

```{toctree}
:hidden:

perception-fp-20261027/README
```


## Deep detector/model follow-up

[Deep detector review](detector-deep-20261027/README.md) records raw class logits,
actual NMS/head behavior, image-scale/border probes, the broader retained
confidence census and a focused model/data follow-up scope. No tested option
removes the error while preserving required genuine-car evidence. Production
source, model, confidence and admission are unchanged; #41 remains BLOCKED.

```{toctree}
:hidden:

detector-deep-20261027/README
```
