# PR101 live session,29 October2026 — partial evidence,NOT ACCEPTED

CARLA0.9.16 Town10HD_Opt stayed running; no restart. Existing S0,A1 recorder,
operational-governance and timing-profile tools used. All limitations retained.

## Recorded lane/model overlays

Prescribed120s A1 clip:573 indexed frames/control samples,zero collisions,clean
cleanup. Historicalc6fb4bc checkout matches all62 pinned source files; no pin
rewritten to accept current code. Recorder endpoint172.28.176.1 reaches native
CARLA from WSL. Added host/port and optional no-display while retaining video/
poses; no-display/SMOKE_ONLY explicitly recorded. No full-HUD/final acceptance.

Actual800x600/90degree camera at actorx1.5,z2.4m and measured Audi rear offset
1.256668m used for replay; old guessed2.0m/Model3 rig not substituted.
115 overlay PNGs and573 monitor rows retained. Processed A1 display frames with
approximate command poses are not pristine/exact acquisition-aligned accuracy.

Valid nonjunction |CTE|>0.1m samples262. Sign agreement29/57 left,69/152 right,
40/53 straight. Mean|difference|1.152m left,1.109m right,0.574m straight.
Do not label lane agreement PASS. Inspected model masks sometimes miss the
internal divider and select outer road markings: road centre differs from ego
lane centre. HUD retains DISAGREE; no confidence/width/sign cut tuned to hide it.
Convention unit tests pass. Further pristine-image/label validation needed.

## S0 navigation/timing components

Frozen obstacle-free RGB S0:5/5 PASS. Worst:completion1,collisions0,lane events0,
false stops0,mean|CTE|0.020446m,cruise RMS0.111257m/s,capture-to-apply
p9513.648009ms. Each run1016 samples,cleanup/route-install/provenance retained.
Navigation truth is authorized; this is not41 sensor-driven/complete-stack S0.
Source hashes and dirty state recorded honestly; current source/evidence was
uncommitted during measurement. No final clean selected-release claim.

Parked2×120-frame warm-model shadow:COMPLETE,234 warm samples/positive shadow
outputs,zero cold/stale positive outputs,p95 capture-to-decision34.234413ms,
receipt-to-decision20.094915ms,max capture-to-decision45.135729ms.
Ego physically braked; no target-induced normal stop. Settings restored/no leaks.

Navigation profile passes component100ms gate. Warm shadow correctly BLOCKED:
decision timing ends before command application. Workloads/windows differ; no
improvement ratio or final full-HUD PASS. No server restart/rendering relabel.

## Remaining criteria

S3/S4/S5 NOT_RUN: no admitted final obstacle/HOLD runner or supported40 clearance
bounds. Five clear observations AND0.4s,track-expiry prohibition,margins and
all-track fail-closed contracts unchanged.41 trash-can semantic defect has no
validated LiDAR correction; no normal41 run or blind resume made.

PR101/issues42/45 remain OPEN: S5 5/5 target-induced stops,S3/S4 and final
complete-workload/headless-versus-HUD capture-to-apply/candidate gate missing.
Recorded model disagreement remains visible. All currently runnable independent
queue components were exercised; no ordinary setup failure ended the session.

## Validation/integrity

50 focused and1463 full tests pass,1 CARLA deselected,3 subtests,one dependency
deprecation warning. Admission/19 negative probes,Ruff,boundary114 modules,
generated notes,strict Sphinx,diff/archive/member hashes pass. Supported rebind
records optional recorder integration,not operating acceptance. Baseline mission,
scope,model/sensor/historical runner unchanged; prior records preserved.

Six verified archives retain clip/poses/source snapshots,all overlays/monitor
rows,five S0 trials,warm shadow and profiles including blocked outputs.
AI-assisted OpenAI Codex; delegated review,no new human approval claimed.

## Representative diagnostic frame115

![Recovered mask/path selects outer markings](model-mask115.png)

![Monitor preserves disagreement](monitor-frame115.png)

These are reprocessed actual recorded display frames,not pristine sensor data.
Map truth was used only for independent comparison,never to repair the mask or
change control. The model path diagnostic explains why an agreement PASS was
not asserted.
