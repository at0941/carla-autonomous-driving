# #40 first-return ray investigation — 31 October 2026

**BLOCKED — LiDAR ray traversal cannot provide defensible positive free-space evidence**

This verdict concerns the required **nonzero protected region** under the stated
contract. First-return rays DO supply positive free **line-segment** evidence.
The new implementation reconstructs it; it does not equate a voxel touched by a
line with a fully cleared voxel. CARLA remained OFF and was not contacted.
Draft PR 116 remains Draft; neither #40 acceptance nor runner readiness is claimed.

## Exact acquisition semantics

The inspected source is CARLA tag 0.9.16, not UE 5 or a generic physical LiDAR.
The retained MIT-licensed source files, blob hashes and URLs are in
[the source provenance](evidence/issue 40-ray-20261031/carla-source-provenance.json).
The standard `ray_cast` class inherits `SimulateLidar`/`ShootLaser` from the
semantic implementation. That function issues one complex collision-channel 2
single-line trace and records a blocking result. Standard detection transforms
its impact point into sensor coordinates, then applies noise and dropout.
Semantic output adds labels/IDs; it does not make a wider beam. No semantic
actor truth is consumed by this implementation.

References: [CARLA 0.9.16 ray tracing](https://github.com/carla-simulator/carla/blob/0.9.16/Unreal/CarlaUE 4/Plugins/Carla/Source/Carla/Sensor/RayCastSemanticLidar.cpp),
[standard detection/postprocessing](https://github.com/carla-simulator/carla/blob/0.9.16/Unreal/CarlaUE 4/Plugins/Carla/Source/Carla/Sensor/RayCastLidar.cpp),
[Unreal single blocking-hit API](https://dev.epicgames.com/documentation/unreal-engine/API/Runtime/Engine/Engine/UWorld/LineTraceSingleByChannel?application_version=5.5).
The last reference describes the API semantics; the release-tag CARLA source
establishes which query the actual 0.9.16 sensor calls.

#115 selected standard LiDAR with zero noise and zero general/intensity dropout.
Its raw buffers retain float 32 XYZ/intensity. Combined with the measured
sensor-to-ego matrix, they reconstruct origin→hit in the same rear-axle frame.
No per-emission miss/drop flag is retained: lost/no-hit rays cannot be recovered
as free rays from missing points. Expected emission count does not change that.
The guarantee is restricted to this query's blocking geometry; arbitrary visual
or physical collision geometry equivalence is not established by these records.

## Algorithm actually implemented

`obstacle_perception.lidar_rays.first_return_segments` requires matching
source/frame/time, valid rigid transform, valid canonical sweep density, an
explicit first-blocking-hit acquisition profile and trusted zero-noise/dropout
provenance. It reuses the canonical #103/#115 cloud and ground classification.
No simulator import, world query, target box or actor identity enters the core.

For each observed hit, reconstruct its line from the sensor origin. Clip to the
requested ego-aligned region; terminate strictly before the measured hit.
Discard self-terminal rays. Subtract the inflated ego-mask interval, including
when the sensor origin lies inside its padding; never restore removed self
space by extrapolation. Keep only the unmasked segment. No point beyond the hit
is carved. There is no made-up ray to maximum range when a return is absent.

The DDA routine records every intersected voxel as having a **free-line witness**.
A retained RAISED/OBSTACLE terminal point makes its protected voxel OCCUPIED,
even when a free line or road return also passes through that voxel. Other
protected voxels remain UNKNOWN unless an independent complete-region producer
exists. The returned type explicitly says `certifies_nonzero_volume=False`.
A line-membership query can return positive support only for an interior,
collinear subsegment; its floating tolerance is numerical, not a beam radius.

The diagnostic grid extends the existing 0.5 m ×1 m footprint cells to the measured
ego top 1.479690611 m. It audits up to 40 m, not an assumed 6.5 m maximum. This is
not a new protected-resolution contract: no diagnostic voxel is promoted to
CLEAR. The 40 m bumper ROI is a ray-only audit; canonical obstacle classification
retains its 40 m rear-axle planar processing limit. Beyond that classification
limit terminal semantics remain unsupported, not clear. The current regional composition/5-observation AND 0.4 s state guard is
unchanged; no unsupported positive producer is connected to release HOLD.

## Sampling derivation and a constructive counterexample

The exact 0.9.16 code computes:

`rays_per_channel = RoundHalfFromZero(1,280,000 ×0.05 /128) =500`

`horizontal step =20 ×360 ×0.05 /500 =0.72 degrees`

`vertical step =(10 -(-85))/(128 -1) =0.748031496 degrees`

There are 64000 nominal pencil rays per complete scan. Vertical endpoints are
included. Transverse chord spacings are `2*r*sin(step/2)` (the retained report
also gives the slightly larger tangent-plane spacing `2*r*tan(step/2)`). At 6.5 m,
tangent spacings are **0.08168 m horizontal /0.08486 m vertical**; at 30 m,
**0.37700 /0.39167 m**; at 40 m,**0.50266 /0.52223 m**. Horizontal spacing at elevation phi includes cos(phi). Ground-ring spacing
also depends on elevation and sensor height: rho=h/tan(-elevation). The retained
sampling-derivation.json evaluates adjacent rings at each range using nominal
h=1.5 m over a flat plane, explicitly for diagnostic comparison only. These
angular/ring spacings are not a road or free-space certificate.

A geometrically sufficient complete-region rule would require the region to be
contained in the union of observed free beam footprints. These CARLA beams have
**zero width**. A finite union of their segments has zero area/volume. No finite
ray-count threshold and no positive voxel size can certify every point in a
nonzero footprint/volume without an extra supported object/observability model.
Making voxels smaller does not fill the gaps; the exact supported representation
is a discrete channel/azimuth index with a one-dimensional open free interval.
This is the smallest defensible representation derived from the acquisition
alone. It is not a claim that practical occupancy-grid methods are useless.

The synthetic unit test constructs a blocking sphere centred between all 64000
nominal beam lines. At nominal range 6.5 m its centre is approximately
(10.27597,0.04015,0.30757) rear-frame metres, radius 0.02920 m. Minimum distance
to every emitted line is 0.05840 m, so adding this object changes no ray hit.
It lies inside the relevant protected volume. This is an explicit synthetic
indistinguishability example, not a fabricated recorded obstacle.

A second synthetic example lies only 1.13589 m beyond the bumper at height 0.43970 m,
unmasked, radius 0.00592 m. It also lies below the frozen 640×360 RGB-D FOV
(projected row 422.26>360). Thus a farther RGB-D certificate would not automatically
cover this near-field ambiguity. No new minimum obstacle size or shape limit was
silently added to the stationary-vehicle profile. If a narrower object family,
minimum observable cross-section or collision-mesh relationship can be supported,
it may enable a finite-resolution inference; this task does not establish it.
[Exact counterexample data](evidence/issue 40-ray-20261031/sampling-counterexample.json).

## Retained replay

All 180 original #115 transformed-array hashes were checked; their data was not
edited. The final 90 normal and 90 close-object sweeps were replayed through the
new line reconstruction and DDA. Representative ray starts/ends, terminal points,
voxel counts and protected states are retained as NPZ, with per-frame JSON.
Evaluation target distance/lateral fields are separate from the producer inputs.

* **180/180 valid segment reconstructions and positive line witnesses**.
* **180/180 stale and 180/180 future-frame rejections**.
* **90/90 close-object frames have protected occupied voxels**.
* **30/30 centred 10/20/30 m object frames have occupied voxels** in the 40 m audit.
* Standard #103/#115 classification regressions remain independently tested.
* Observed unmasked segments number 19171..23761 per frame in the protected ROI.
* Some sampled lines reach the 40 m audit boundary. This is **not** a 40 m free
  corridor. Actual certified nonzero-volume CLEAR prefix remains **0 m**.

No-return/sparse/invalid/occluded/masked space remains UNKNOWN. There are recorded
line witnesses even in the ostensibly unobstructed roadside-target cases; the
problem is not simply lack of an empty-looking recording. Another empty capture
alone cannot supply the missing between-ray inference. We did not discard the
ray model or substitute simulator truth for that inference.

## Positive-acceleration audit and software enforcement

The audit scans 107 speed-trace CSV sources across committed BL-E/controller/
route archives and retained original/#99 run directories, retaining every source
hash, largest positive finite difference and its exact row/time/preceding pedal.
Duplicates and synthetic P1 sources remain identified by provenance, not promoted
to physical calibration. PR 69's original scope explicitly left live calibration
pending; the later BL-E records provide braking and other command profiles.
#103/#115 qualification held the ego parked and cannot identify RESUME dynamics.

Raw interval maxima include **14.69482 m/s²** in BL-E-03 with preceding throttle 0.6,
and **17.01158 m/s²** in both BL-E-02 captures with preceding throttle 1.0.
These extrema were retained. They are interval-mean speed derivatives, not a
calibrated instantaneous upper bound; their command profiles are not the exact
#40 release ramp. They refute assuming that all throttle profiles satisfy 1 m/s²,
but do not prove that the small first RESUME pedal produces those extrema.
No valid exact-RESUME physical bound was found.

The frozen governor limits target increase; `SpeedPID` maps speed error/integral
to effort. A first target 0.05 m/s from rest gives pedal 0.0252 with frozen gains.
Neither target increments nor bounded pedal provide a physical acceleration
bound without a supported plant relationship. Feedback and command expiry act
at discrete observations and cannot retroactively prevent an unbounded intersample
overshoot. No linear throttle/acceleration relationship was assumed, and no
kinematic velocity clamp or physics bypass was substituted for normal actuation.

A minimal runnable **isolated calibration** is prepared in
`carla_adapter.restart_calibration`: canonical vehicle, frozen governor/PID,
acknowledged adapter apply,2 s rest/HOLD,1 s normal release,2 s braking,
five existing scenario seeds/repeats, paired 0.01 s sampling and 0.05 s production
world ticks, normal control held at 0.05 s. It records actual longitudinal
acceleration API samples, speed, target, pedals, displacement, failures and
cleanup for every trial. The high-rate world tick is explicitly a dynamics
variant requiring the paired production-tick comparison. A fake-world test
exercises all 10 trials offline; no live values are inferred from that test.
No empirical maximum is automatically adopted as a bound or tuned to 6.5 m.

Dry-run command (safe now, no simulator import/connection):

    PYTHONPATH=src:. /home/alan/issue 40-runtime 312/bin/python -m carla_adapter.restart_calibration

Deferred measurement command, only when the regional prerequisite is resolved
and physical calibration is the remaining live prerequisite:

    PYTHONPATH=src:. /home/alan/issue 40-runtime 312/bin/python -m carla_adapter.restart_calibration --execute --host 172.28.176.1 --site 22 --output runs/issue 40-resume-calibration-01

**It was not executed.** CARLA was not started because physical calibration is
not the only unresolved prerequisite. The experiment measures the missing plant
response, not sensor clearance or #40 acceptance; a finite-sample maximum still
needs scoped engineering review before binding a production envelope.

## Restart and runner disposition

The existing equation is retained:

`L =6 +v0*R +0.5*A*R² +(v0+A*R)²/(2*b)`

with v0≤0.1 m/s, R=0.9500000052154064 s, b=1.497566177392398 m/s² anddt=0.05 s.
A remains unsupported. The conditionalA=1 result is 6.91435 m; it is not a
calibrated bound. Sampled rays reaching 40 m cannot be inserted asL=40 m.
There is no supported positive-clear regional extent with which to authorize
physical release. No arbitrary 0.58206 m/s² cap or crawl target was introduced.

The normal #39/#40 removal/state infrastructure remains preserved. There is no
new parallel obstacle runner, no completed integrated release runner and no final
live acceptance. OCCUPIED/UNKNOWN/invalid/stale/expiry still prevent release;
five CLEAR observations AND 0.4 s,6 m margin and emergency precedence are unchanged.
The 20-trial S 1/S 3/S 4/S 5 matrix remains NOT_READY/NOT_RUN. #41/#99 remain open and
no false-positive special case was added. #116 stays Draft and unmerged.

Final source/admission review covers the new core ray helper and isolated adapter
calibration tool; all frozen mission/model/#115 sensor values remain unchanged.
See the [current evidence](evidence/issue 40-ray-20261031/README.md) for exact final
fingerprints, tests and hashes. Older regional-review fingerprints remain history.

The synthetic spheres do not assert that a known Model3 is missed or that one
was present in a recording. They show that full-region clearance cannot follow
from acquisition geometry alone. A vehicle-family inference would additionally
need supported collision cross-section, pose/occlusion and mesh/query bounds;
outer bounding boxes and the existing object checks do not by themselves supply
those premises. No operational scope was silently narrowed to make this pass.

Validation: 1528 passed, 1 skipped, 3 subtests; 214 focused tests passed. Loader
admission and all 19 negative probes pass. Ruff, boundary/113 blocked-import
smoke imports, strict Sphinx, diff and evidence checks pass. The initial batched
DDA broadcast failure is retained; it was repaired and covered by a multi-ray
regression test. No test failure or missing source identity is the final blocker.
