# Sensor-only false-positive investigation — 27 October 2026

**BLOCKED — no defensible production correction validated.** No runtime source,
model, detector settings, admission configuration or safety threshold was changed.
The learned false positive remains; green guard tests do not establish its removal.

This task started on clean PR99 branch HEAD
`257014caac021793c04cc8c317c76703e2281275` (the user had committed the previous
recovery work and canonical merge). No pending merge was recreated or modified.
All old failed runs, compact archives and historical validation logs are preserved.

## Reproduced origin, without simulator truth

The [replay](replay.json) uses original RGB from `recovery-stop-02` with the actual
local yolo26n hash
`9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`, confidence
0.25, inference 640 and existing allowed classes/BoT-SORT. Plain prediction and
tracking use separate backend instances; tracker replay includes the last two
discarded warm-up frames, then every actual operational detector frame in order.
It neither imports CARLA nor supplies environment identity to inference.

At **27146**, plain detection itself emits **car, 0.555281**, box
(569.108521,199.284637)–(629.426636,239.275604). All-class prediction emits the
same result, so allowed-class masking does not explain it. BoT-SORT assigns
**ID2** with the same class/score; its smoothed box is
(569.084473,199.382950)–(629.305542,239.427826). It is not a class propagation or
ID-switch error. [Exact RGB crop](false-positive-crop.png) is diagnostic only.

Actual aligned depth at the recorded detection is **10.121943 m**, valid fraction
1.0, 551 pixels and spread 0.944436 m. It passes the unchanged depth policy.
The first ID2 observation is **unconfirmed**, so the real all-track provider
returns unknown and the policy commands full brake/zero target. At **27147**,
ID2 is confirmed/current/depth-valid with current depth **10.019035 m**. Target
ID1 stays separately supported. Later confirmation cannot undo the guard latch.
The compact [sensor fixture](sensor-case.json) preserves exact RGB/depth arrays,
batches, source clocks, calibration and original file hashes for frames
27144–27148. The NPZ is a compressed five-frame fixture, not replacement live data.

The previous matching-map projection identifies the region as static trash-can
mesh `SM_TrashCan25_2674_SM_0`, ID 4511138292185797514. That is **post-hoc evaluation
identity only**, not a production blacklist or inference input. The root cause
is a learned semantic false positive. No source conversion, tracking or depth
association defect was reproduced.

```bash
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python docs/evidence/issue41-recovery-20261026/perception-fp-20261027/reproduce.py.txt
```

## Candidate corrections evaluated and rejected

- **Class stabilisation:** both plain/all-class detection and tracking already
  say car. No alternate observed class exists to stabilise toward. Delaying the
  new-track HOLD or reusing earlier “not detected” frames would weaken the policy.
- **Tight RGB crop confirmation:** [probe](crop-probe.json) produced no detections
  for the real target as well as for the false positive. Requiring a crop hit
  would suppress genuine vehicle evidence, so that candidate was rejected.
- **Reflection agreement:** [probe](reflection-probe.json) still emits the false
  car at **0.412443**, above unchanged confidence 0.25. It does not eliminate
  the error; no ensemble rejection rule was deployed.
- **Simple size/depth rejection:** [measurements](size-analysis.json) show true
  target width proxies **1.790737–1.952420 m** versus false positive
  **1.850193–1.959574 m**. They overlap. A width-only cutoff cannot remove the
  false sequence while preserving the observed vehicle range. Height proxies
  (true 1.408843–1.595553 versus false 1.236461–1.318411 m) and depth spread happen
  to separate these clips, but the code/evidence provides no reviewed minimum
  vehicle height or proof that a box contains the complete unoccluded vehicle.
  Selecting a cut between one trash can and one Tesla would be an example-specific
  heuristic. Cropped/occluded genuine cars cannot be certified nonvehicles from
  an undersized visible box. Marking uncertain geometry invalid would correctly
  retain HOLD; silently deleting it would not be a justified correction.

These probes do not prove that no learned/geometric correction is possible.
They establish that **none tested here meets the requested generality and recall
conditions**. The 599 target observations are repeated views of one real target,
not 599 independent vehicles. A semantic correction needs validated discriminating
sensor evidence, with independent nonvehicle and genuine/partially visible car
coverage; a learned-model change would also require its affected range/timing
and admission provenance to be re-established. Neither a trash-can blacklist,
confidence increase nor invented size threshold is justified.

## Regression coverage and acceptance status

Five new lightweight regressions use the exact recorded sensor fixture and
production temporal filter/provider/policy:

1. The real target remains confirmed and depth-valid when separate ID2 appears.
2. ID2 starts current/unconfirmed, correctly causes HOLD, and later confirms.
3. The real policy cannot resume simply from that later confirmation.
4. Missing/NaN depth cannot produce clearance (two parameter cases).
5. The proposed crop confirmation is rejected because actual target crops also
   have no detections.

The guard/recall-preservation tests pass. **The required false-positive-elimination
criterion does not pass and is not hidden behind an xfail or a rewritten label.**
The current false track still becomes confirmed on the next frame. No production
fix or new binding was written. Runtime fingerprint remains
`c3ac22dfa47432e9d3407acde548f7c3577ecf68ba6a0de2dd4f524019ad668c`; config/admission
identities are unchanged and strict production admission remains active.

There is no fresh CARLA normal acceptance: a validated correction is a prerequisite
and was not achieved. The last normal run remains the 600-cycle guard-induced
stop in `recovery-stop-02` (peak 2.107883 m/s, minimum/final gap
12.614799/12.616156 m, 27.15 s guard HOLD). None of those is relabelled target-stop
acceptance. The original moving faults retain their original exact source/path
and physical evidence; they are not needlessly rerun. #41 remains incomplete;
PR99 must remain Draft/not merge-ready/not closable.

Raw validation output for this phase is retained durably under
`runs/issue41/perception-fp-20261027-validation/` and packaged in
`validation-logs.zip` with member hashes. No generated raw log is edited to
remove whitespace. Compact fixture/replay checksums are recorded separately.
No commit, push, merge, approval or GitHub mutation occurred.


## Validation

Five new recorded-sensor guard/recall regressions passed; focused #41/admission
checks: **100 passed**. Full suite: **1,066 passed, 1 skipped, 3 subtests passed**.
Ruff, simulator-boundary AST/89 blocked imports, strict Sphinx, ordinary working
and staged `git diff --check`, production G1 checker and all 14 independent
negative probes passed. [Validation commands/results](validation.json) and
[raw output archive](validation-logs.zip) preserve the exact output and hashes.
[Identity inventory](identities.json) and [evidence verification](verification.json)
confirm unchanged bindings and original evidence. None of these passing checks
changes the unresolved false-positive-elimination acceptance result.
