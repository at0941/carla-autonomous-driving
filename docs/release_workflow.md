> **31 October supported freeze:** Five consecutive parked runs pass 600/600 acknowledgements with zero deadline expiry on the explicitly selected Low/DX12 server profile. See [final evidence](evidence/release-20261031/deadline-freeze/README.md). Current live LiDAR fusion remains unavailable (0/600 ready), and therefore mandatory-source HOLD is demonstrated. No normal stop, RESUME, live HUD or full-stack driving admission is asserted. Human review is recorded per the user's 31 October statement; earlier PENDING/failure statements below are historical.

# Selected live freeze profile — 31 October 2026

This section supersedes the earlier proposed workflow below. The supported live
profile is full-brake-only RGB-D/local YOLO/tracking plus mandatory-source LiDAR,
route/governor state, wayfinder and logging. A separate navigation component mode
executes the unchanged frozen S0 route. It is not full-perception moving S0.

```bash
# Supported full-stack parked collection (already running empty CARLA 0.9.16):
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python scripts/run_release.py observe --execute --host 172.28.176.1 --output runs/release/parked-final
# Explicit optional-unavailable fallback; HUD computation remains disabled:
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python scripts/run_release.py observe --execute --hud --host 172.28.176.1 --output runs/release/fallback-final
# Optional explicit parked target for sensor/track evidence; no moving-stop claim:
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python scripts/run_release.py observe --execute --target --host 172.28.176.1 --output runs/release/target-final
# Separate frozen navigation component; omit --execute for offline preflight:
PYTHONPATH=src python scripts/run_release.py navigation --execute --host 172.28.176.1 --output runs/release/navigation-final
```

Use a new output directory each time. Current exact source/config identities and
results are recorded by each run and in the official PR117 live handoff. Native
host endpoint is environment-specific; no map/rig/model is silently substituted.
Observe uses the measured 640x360 RGB-D rig and validated #115 LiDAR; navigation
uses the existing mission's RGB 320x180 navigation profile, explicitly separate.

The verified local detector uses the existing exact-frame asynchronous worker,
submitted before other sensor work, with at most a 25 ms local availability poll and 10 ms LiDAR poll, sharing a
capture-relative 80 ms join cutoff that leaves 20 ms inside the original 100 ms
watchdog for policy and acknowledged dispatch and
no stale/earlier-frame substitution. Pending/failed/late work is UNKNOWN/HOLD.
Startup worker outputs are discarded while physically braked.

LiDAR CPU work runs in one spawned CPU-only worker. Only a completed result from
the exact current frame can enter fusion; pending/busy work after the bounded availability poll gives
UNKNOWN/HOLD, with no backlog, stale reuse or deadline extension. Same-frame
readiness/drop counts are logged. Exact global projection semantics and corridor
clipping are retained, with conservative allocation/bounding-box optimizations.
Raw NPZ capture is uncompressed on the control path; evidence compression happens
after collection. Startup primes then discards LiDAR outputs while physically
braked; operational tracking requires fresh source confirmation.

Live diagnostic HUD is explicitly **disabled** in the selected release config:
serial, threaded and isolated diagnostic workloads produced retained 100 ms
watchdog failures on this host. --hud logs that limitation and continues the
supported baseline. Offline/recorded lane and semantic snapshots remain callable;
partial live PNGs are diagnostic evidence only. No full-HUD timing PASS is claimed.
The bounded experimental snapshot code is retained for traceability, not admitted
by silently changing a flag (the config is part of source admission inventory).

Stationarity is checked on the fresh owned-tick pose before processing. Every
applied packet is acknowledged full brake; duplicate post-ack apply/get RPCs are
removed. The original watchdog, both clock checks, TTL and sensor/clearance rules
remain unchanged. No target-induced stopping, autonomous RESUME, live P1 parking,
weather robustness or cloud performance acceptance follows from parked collection.

All new live-session fixes are AI-assisted and **human review PENDING**. The prior
human review of #99 does not approve these fixes or #41 completion/merge.

## Earlier offline/proposed workflow (historical context)

# Release workflow — candidate, human review pending

Owner: #41 / PR #99 runtime; #64 reproduction; #73 presentation.
CARLA stays OFF for this offline workflow. No release tag or new live admission.

From a checkout with the reproduction dependencies and LFS model assets installed:

```bash
PYTHONPATH=src python scripts/run_release.py --output runs/release/demo-01
PYTHONPATH=src python scripts/run_release.py hud --output runs/release/hud-01
PYTHONPATH=src python scripts/run_release.py lidar --output runs/release/lidar-01
PYTHONPATH=src python scripts/run_release.py wayfinder --output runs/release/wayfinder-01
PYTHONPATH=src python scripts/run_release.py parking --output runs/release/parking-01
PYTHONPATH=src python scripts/run_release.py weather --output runs/release/weather-01
PYTHONPATH=src python scripts/run_release.py faults --output runs/release/faults-01
```

Every output directory must be new. The default demonstration composes scripted
RGB-D and detections, real temporal depth tracking, LiDAR clustering/tracking,
required-source fusion, a route controller, governor, kinematic actuation,
wayfinder guidance and JSONL logging in one episode. Synthetic host time and
scripted ranges are explicit; this is neither detector accuracy nor physical
stopping/latency evidence. Expect positive commands, STOP, then indefinite HOLD
when the obstacle disappears. Route installation count remains one.

`configs/release_demo.json` names the frozen baseline, exact sensor profile,
validated LiDAR geometry, model manifest, governor, admission record, output
root, enabled components and deferred behaviours. The offline fixture uses a
separate illustrative straight route and kinematic geometry, never CARLA truth.
P1 parking is a separate mission mode sharing control/governor infrastructure;
its synthetic downward sensor must not be passed off as the live front camera.
Weather mode prepares the 27-cell plan with all live rows NOT_RUN.

The optional inference service is tested with `run_release.py service` after an
operator starts the authenticated service. Failure returns nonzero; normal local
perception has no dependency on that service. See `inference_service.md` for the
network-disabled Docker smoke and authentication. No secret is written to logs.

## Shared live composition boundary

`create_baseline_rgbd_loop` retains frozen-baseline admission, exact-frame RGB-D
joining, warm-up, independent watchdog and actuator acknowledgement. Its new
`frame_inputs` hook runs before policy inside the original capture budget;
`LidarFrameInput` reads that exact owned frame and invalidates the source on loss.
Use it with `FusedObservationProvider`; source absence never certifies clearance.
`observers` run before the final dispatch expiry check; optional failures disable
the failed observer and remain recorded in `ControlCycle.observer_errors`. A slow
observer cannot extend TTL. No live scenario acceptance is conferred by these APIs.

`ReleaseApplication` composes the same core boundary for offline/supplied sensor
inputs and logs guidance and acknowledged control. A required journal failure
stops and latches the cycle. Caller owns and closes world/sensor resources.

The known YOLO trash-can false positive remains conservative HOLD. No detector
retuning, LiDAR semantic correction or autonomous RESUME is enabled. Full-stack
empty-road motion is unsupported; S0 navigation-only results remain diagnostic.
The historical first-stop runner scope remains pinned and rejects changed
production source. It must not be described as admitted for this candidate.

## Evidence and review

The release pass restores canonical mission bytes (the PR branch had an older
runner fingerprint), preserves the prior G1 record in history, inventories all
production source/config bytes, and updates only the loader-only variant.
The historical PR98 test now checks its original PR104 invariants separately from
the active full inventory and fingerprint rather than requiring all future
production bytes to equal a historical branch. Negative drift probes remain.
New AI-assisted work is proposed, not accepted: human review is PENDING.

## Lane/semantic diagnostics in the composed candidate

`hud` loads both pinned local LaneUNet and BiSeNet weights and attaches
`ReleaseHudObserver` to the same 80-cycle application. Every tenth tick runs
both diagnostic models; intervening results carry age, source episode/frame
and validity. Semantic overlays appear only on their computed frame. Neither
model supplies control targets, depth masks or semantic obstacle corrections.
Startup failure leaves a logged unavailable optional feature and continues the
safe baseline. Runtime failure is disabled and logged by the shared boundary.
Missing/low-confidence lane paths remain INVALID; disagreements remain visible.

The real-model HUD run uses synthetic input images and controlled host time.
Its model wall costs are profiling data only. This cannot establish the final
full-workload capture-to-actuation p95: that interval includes actual sensor
capture, CARLA tick/transport and brake acknowledgement, which require CARLA.
The recorded 573-frame lane result is still partial, including the known outer
road-marking selection defect. No independent pristine lane labels or validated
model correction appeared in the refresh. The observer exposes the defect and
never steers from it; #42/#45 and PR101 remain open for their actual criteria.

## Canonical parked live entry point — NOT RUN in this pass

```bash
PYTHONPATH=src python -m carla_adapter.release_runner --output runs/release/preflight-01
# Only in the later authorized live session, with an already running empty server:
PYTHONPATH=src python -m carla_adapter.release_runner --execute --hud --host 172.28.176.1 --output runs/release/parked-01
```

The default performs offline identity preflight and never connects. Explicit
execution requires matching 0.9.16 client/server, measured Town10HD_Opt OpenDRIVE,
empty world/exclusive tick owner, frozen RGB-D calibration and validated LiDAR.
It builds the admitted baseline stack, joins both sensors, runs the actual local
YOLO/tracker, fused policy, route controller, wayfinder and optional lane/semantic
HUD. `ParkedStack` forces zero steering/throttle and full brake on every packet
without extending expiry. Watchdog and acknowledged application remain active.
Every tick verifies the ego is stopped; failures brake and terminate with retained
failure evidence. Raw RGB-D, LiDAR bytes/metadata, diagnostic images and cycle
journals are retained. It restores owned resources/settings on exit.

This is a parked composition smoke/measurement profile, not a driving mission or
new first-stop admission. It cannot demonstrate target-induced stopping, route
completion, positive clearance or RESUME. HUD map-CTE comparison uses the exported lane reference and authorized ego pose
for diagnostics only; junction-ambiguous reference remains unavailable. Actual live execution,
transport timing and cleanup observation remain NOT_RUN until the later session.
