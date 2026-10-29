# Positive-clearance design review — 27 October 2026

Status: **BLOCKED — production clearance/runner implementation incomplete**.
CARLA intentionally remained off. This is a design inspection, not new sensor
validation or an admission proposal. Existing issue-40 uncommitted work remains.

## Exact unsupported inference

`TrackDepthFilter` states that no output authorizes clearance. Its
`TrackBatch.usable_for_clearance` is false. `estimate_box_depth` supports a
current object surface point; `DepthEstimate.usable_for_clearance` is false.
A valid central ROI fraction does not establish visibility across the vehicle's
swept route corridor. `ground_fallback` returns invalid with
`assumed_ground_not_validated`; the camera ground intersection explicitly
excludes arbitrary slopes and junctions. The existing first-stop
`TrackedSurfaceProvider` in the separate issue-41 worktree rejects empty batches
with `no_independent_clearance_evidence` and documents that it supplies neither
complete footprints nor empty-road visibility. It is not copied here.

A background depth larger than the previous box median is insufficient: a
partly occluded remaining obstacle can lie outside that central ROI, the camera
can move, and an unmodelled bend/ground surface can invalidate the queried
region. A finite depth array alone is not a corridor-clear proof. A confidence
or depth threshold selected to make the synthetic example pass would not cure
these coverage omissions.

## Required provider contract

One valid-clear observation must establish, in the same episode/source/model,
frame and timestamp, all of the following:

1. Current aligned RGB-D, accepted calibration and operational freshness/processing
   checks, including command age at output. No previous-frame substitution.
2. A specified swept corridor region covering the previous blocker and the path
   needed for governed release, with bumper offset applied once and conservative
   bend coverage. Its geometry must be independent of obstacle actor truth.
3. Positive sensor visibility of that region, including an explicit occlusion,
   image-boundary and invalid-pixel policy. The ground/surface geometry and depth
   uncertainty used to infer free space must have a stated supported domain.
4. No supported blocking observation in the region and no unknown current,
   missing-ID, stale, unconfirmed, invalid-depth or newly expired track under the
   existing all-track guard.
5. A per-frame coverage/validity result with a reason, checked against the source
   metadata. Only then may no-gap plus `clearance_valid=True` reach the existing
   guard. Missing coverage remains invalid even when detections are empty.

The guard then requires both five consecutive valid clear observations and
0.4 s from the first. A newly expired track invalidates that sample; subsequent
fresh samples may contribute only if independent coverage is actually valid.
An invalid sample or blocker resets accumulation. No timeout grants clearance.

Items 2–3 do not have an implemented, validated coverage model in the inspected
source/evidence. This review does not invent a ground plane, obstacle minimum
height, pixel sampling density, depth error bound or acceptable coverage fraction.
The existing 25 m axial accuracy scope does not establish those quantities.
Before implementation can be called production-quality, specify and test that
coverage model and its supported geometry; retain unsupported geometry as HOLD.
Offline ray/occlusion counterexamples and recorded RGB-D coverage validation are
needed in addition to transition tests. This is a technical design/evidence gap,
not a requirement for unanimous team sign-off.

## Runner and admission consequence

Reuse the existing `ScenarioObstacle`, scenario definitions/seeds,
`ScenarioEventSensors` and evaluation-only `ego_truth`. Connect an actual
validated sensor provider through `TrackedGovernancePolicy` and the shared
freshness/packet/controller path. Do not use removal success, obstacle presence
or truth gap as provider inputs. They belong only to setup/removal/evaluation.
Retain unsuccessful destroy attempts and every failed/unsafe trial. Qualifying
valid obstacle HOLD must arm removal; startup or fault stops must not.

Until the provider contract is implemented and tested, supplying an executable
20-trial command would imply a runnable path that does not exist. The S1/S3/S4/S5
five-trial plan in `docs/behaviour.md` remains preparation only. No repeated
physical results, margin tuning or resume delay are claimed. S2 remains deferred.

Do not rebind now: the source is not final, and the admitted scope is explicitly
first-stop-only. The intermediate inventory diagnostic
`bc31e2b1819ce31f5f23519957aae4a32431dd3b276129e8c02a7e04e7f302eb`
is unchanged by this documentation. It is not an authorized resume fingerprint.
All frozen numeric values/configuration/admission records remain untouched.
The #41 detector false positive is an additional independent future live risk;
it does not justify weakening this design contract.

AI assisted this read-only source/design inspection and authored this record.
No new production clearance provider, runner, protected binding, model change or
live evidence is claimed by this follow-up.
