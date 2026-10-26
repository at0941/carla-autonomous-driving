# Braked approach qualification — 26 October 2026

Initial infrastructure-blocked attempt is retained below. **Latest result:**
CARLA was restored; nominal s=79 qualification passed, but the moving normal
retry still failed due to the trash-can misclassification. See the
[live update](approach-live-update.md).
This record supplements the retained recovery runs; it does not replace their
raw data, identity or moving-fault measurements.

## Corrected second-object diagnosis

The previous phrase “second car entered view at cycle 52” was too strong.
[Original RGB timeline](second-car-timeline.png) shows the dark roadside object
already visible in **362075**, the earliest retained RGB frame. It appears on
the right roadside and shifts toward the right image edge as ego advances.
This establishes presence within the recorded prefix, not its appearance time
before recording. Its physical identity cannot be established from the detector
class label. Visually it resembles roadside street furniture; it must not be
asserted to be a parked vehicle or assigned a map-object ID without verification.

The detector first reports it at **362153**, sim **2002.932035811 s**, car ID **2**,
confidence **0.571656**, box **(569.109741, 199.416824)–(629.326904, 239.453186)**.
The central-ROI axial depth is **10.121943 m**, valid fraction 1.0, 551 pixels,
spread 0.944436 m: depth is supportable. The first temporal observation is
correctly **unconfirmed**. ID 2 becomes confirmed/current/depth-valid at
**362154** (current depth **10.019035 m**). Target ID 1 remains independently
confirmed/current/depth-valid. This is not an ID switch or matching failure.
Later detection misses and expiry are preserved in
[second-object-diagnosis.json](second-object-diagnosis.json).

Thus delayed model detection of an already visible object caused the correct
new-track HOLD. Later confirmation does not authorize resume after that latch.
No change to association, confirmation or all-track policy is justified by this
observation. Exact static-map/parked/scenario-object classification remains
**unresolved** because the matching CARLA map query timed out. Pixel (600,218)
projects diagnostically to world (71.392949,33.650644,0.805055) m; those values
are evaluation-only and are never inputs to control.

```bash
PYTHONPATH=src /home/alan/26-S2-Assignment2-Group7/.venv/bin/python docs/evidence/issue41-recovery-20261026/diagnose-second-object.py.txt
```

## Qualification procedure

`scripts/qualify_issue41_approach.py` is a separate **braked-only diagnostic**.
It cannot construct a control packet or authorize motion. Production G1 loading
must pass before any CARLA connection; no admission override is provided.
It reuses the existing RGB-D joiner, camera calibration, detector/tracker,
TrackDepthFilter, TrackedSurfaceProvider, target-setup arithmetic and owned-world
cleanup. Full model classes, FOV, depth and confirmation policy are unchanged.
Only the runner's existing full-brake function is used as an actuator operation.
Ego physics remains enabled; deterministic pose resets zero velocity and retain
full brake. Each sampled state must satisfy the existing stopped-speed check.

For each candidate it checks native Driving membership and straight-prefix
agreement with the unchanged frozen route, places one supported stationary target
with the original full stopping-envelope gap, then:

1. Discards two braked warm-up calls and explicitly resets tracker state.
2. Requires the initial 23-frame qualification prefix (the existing three-frame
   confirmation window plus one-second stopped-duration sampling).
3. Samples the approach through the **2.5 m lower stop-margin region** at intervals
   no larger than **4.0 m/s × 0.05 s = 0.2 m**; the exact endpoint is included.
   For the old 15.208226 m setup gap this is 12.708226 m of approach.
4. Preserves temporal history across subsequent braked poses. Pose changes have
   two synchronization ticks, below the unchanged 0.5 s expiry. A later pose gets
   **no renewed confirmation grace**. A new unconfirmed object, invalid depth,
   missing detection, association failure or expiry rejects the candidate.
5. Retains every sampled RGB/depth pair, batch/track/provider state, source timing,
   actual ego pose/brake/speed, target setup and rejection reason.
6. Closes the independent backend and sensors and restores settings/actors.
   Qualification outputs are never passed into the runtime policy. A later live
   acceptance must construct/reset its own runtime stack and fresh confirmation.

This sampled qualification is a scene-screening procedure, not a continuous
visibility guarantee, operational timing certificate or physical-stop acceptance.
It strengthens the required **external prerequisite** to live acceptance. The
runner's existing stationary preflight is not claimed to provide this coverage.
No source-bound runtime change is made before a candidate can actually qualify.

Five offline tests cover spacing/endpoint, a newly unconfirmed later track with
valid depth, an unsupported later track beyond 25 m, one-time-only confirmation
grace, and admission rejection before any connection. The new-object tests use
the **real** temporal filter and all-track provider and preserve a valid target.

## Survey and current infrastructure blocker

Attempted command:

```bash
PYTHONPATH=src:. /home/alan/26-S2-Assignment2-Group7/.venv/bin/python scripts/qualify_issue41_approach.py --route-s 79 --output runs/issue41/approach-survey-01
```

`client.get_world()` timed out after five seconds. **Zero live poses** were sampled;
no scene geometry, target transform, visible-track or qualification result is
fabricated. The original raw report says REJECTED; this is classified here as
an **infrastructure-blocked attempt, not evidence that the site failed**.
[Probe record](approach-survey-01.json) preserves it. The executed script snapshot
and failed probe remain under the durable raw directory; small subsequent tool
changes distinguish infrastructure blockage and retain input fingerprints.

Once CARLA is available, use a new output directory. Start with s=79 to check the
known issue, then survey the deterministic integer-metre candidate grid in
ascending route order with no `--route-s` argument. The first qualifying sampled
site is the nearest on that grid, not a mathematical optimum over all real s.
Do not run normal acceptance unless an entire approach has qualified. A changed
runtime site/source will require an exact new binding proposal and authorization.

## Binding and preserved evidence

No runtime source or production configuration changed in this follow-up. The
source/runner fingerprint remains
`c3ac22dfa47432e9d3407acde548f7c3577ecf68ba6a0de2dd4f524019ad668c`.
The diagnostic script is outside the existing src/config inventory, cannot drive,
and is not implicitly admitted as an operational entry point. Config semantic,
file and admission identities remain those in the previous verified recovery.
All moving-fault evidence therefore retains its original exact source binding;
it has not been unnecessarily rerun. No qualified replacement site, new normal
acceptance or new production rebind exists yet. #41 remains incomplete and PR99
must remain Draft.

The later matching-map query resolves the object as static trash-can mesh
`SM_TrashCan25_2674_SM_0`, ID 4511138292185797514. Earlier unresolved status
above describes the preserved unavailable-server phase, not the latest result.
