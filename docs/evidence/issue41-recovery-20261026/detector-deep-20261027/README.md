# Deep detector review — 27 October 2026

**BLOCKED — detector/model defect requires focused follow-up.** This is an offline
investigation, not a new perception fix or live acceptance. Production source,
weights, confidence, route, all-track guard, frozen values and strict admission
remain unchanged. Previous rejected tight-crop/reflection/size heuristics were
not repeated; their earlier evidence remains intact.

## Raw model decision and NMS

[Head analysis](head-analysis.json) hooks the *actual initialized predictor head*
after internal warm-up and matches each postprocessed output to its exact raw
query (zero box/score match cost). No simulator truth enters this probe. The
installed Ultralytics 8.4.177 path resolves `nms=None` to the conventional
one-to-many head, `end2end=false`, class-aware external NMS with IoU **0.7**.
The checkpoint architecture also contains an existing one-to-one branch.
[Model/source provenance](model-provenance.json) fingerprints installed code,
weights and declared checkpoint metadata. The class vocabulary has no trash-can
class. Declared training metadata is not independently audited training data.

For frame **27146**, actual input is **384×640** after letterboxing original
360×640 RGB (12 pixels vertical padding per side), with **5,040 queries**:

| Region | Car score | Raw car logit | Runner-up | Score | Margin |
| --- | ---: | ---: | --- | ---: | ---: |
| Genuine target | 0.699790 | 0.846296 | truck | 0.014910 | 0.684880 |
| Trash-can region | 0.555281 | 0.222032 | truck | 0.014850 | 0.540431 |

The next nonvehicle class at the false region is bench, only **0.001375**.
These are independent sigmoid class scores, not a calibrated normalized class
posterior. The model is semantically wrong without being near a class tie.
A margin threshold high enough to reject this example also excludes low-score
real cars; no reviewed margin calibration is available.

NMS does not manufacture the label: the raw query already scores car at exactly
the emitted 0.555281. Class masking was previously excluded as the cause by
unrestricted prediction. [Native-head probe](native-head-probe.json), explicitly
using `nms=False` and the checkpoint's existing NMS-free one-to-one head, still
produces **car 0.598710** for that region and assigns ID2 during exact-prefix
tracking. Thus neither head selection nor removing NMS fixes the semantic error.
No backend option was changed in production.

The prior exact crop, depth 10.121943 m and two-of-three transition are in the
[recorded-sensor investigation](../perception-fp-20261027/README.md). The model
label first creates unconfirmed ID2, then it confirms; the all-track HOLD is the
correct consequence. The static trash-can identity is post-hoc evaluation only.

## Scale/letterbox and repeated-frame behavior

[Scale probe](scale-probe.json) uses a fixed diagnostic grid on 17 adjacent recovery
frames, plus 12 already-admitted real-car inputs (first, minimum-score and
maximum-score examples from each accepted approach/occlusion/continuity/failure
sequence). IoU 0.5 is evaluation matching only, never a production filter.

| Image size | Symmetric border crop | False car outputs / 17 inputs | Positive matches / 12 |
| ---: | ---: | ---: | ---: |
| 512 | 0 px | 10 | 11 |
| 640 | 0 px | 12 | 12 |
| 768 | 0 px | 3 | 12 |
| 640 | 4 px | 14 | 12 |
| 640 | 8 px | 14 | 12 |

False outputs persist under adjacent views, both head choices and modest scale
or image-border perturbations. The smaller scale loses an already-admitted real
car. The larger scale reduces but **does not eliminate** false outputs; even one
new unsupported track can trigger HOLD. Border changes can increase the false
score (to 0.626582), so this is not a removable single-padding-pixel artifact.
No size/crop policy is selected from these probes. Prior temporal/class-only
strategies cannot turn a consistently wrong vehicle label into evidence of a
nonvehicle without weakening the new-track safety rule.

## Confidence calibration census

[Confidence census](confidence-census.json) inventories nine retained source files:
three BL-C captures, the accepted BL-D same-frame capture, and five recovery
normal/fault episodes. It uses **explicit evaluation target labels** and the
separately verified recovery target, not an assumption that every non-target
object is a false positive. Historical capture *timing* remains withdrawn; only
its recorded classification scores are used here. Full samples are compressed in
`confidence-samples.json.gz` with its checksum in the census.

| Cohort | Observations | Minimum | Maximum |
| --- | ---: | ---: | ---: |
| Genuine target, all retained labelled sources | 3,009 | 0.250182 | 0.873209 |
| Entire target within the 25 m support envelope | 2,055 | 0.306752 | 0.873209 |
| Strictly admitted targets in accepted BL-D capture | 260 | 0.306752 | 0.814651 |
| Identified trash-can false positives, two episodes | 40 | 0.256225 | 0.571656 |

A cutoff above **0.571656** to remove all observed false positives loses:
**861/3,009** recorded genuine detections, **117/2,055** within-envelope examples,
and **72/260** strictly admitted real-car observations. Global threshold
calibration is therefore rejected, not silently applied. The combined
admitted/recovery-valid cohort is also retained separately in JSON; a recovery
policy-valid HOLD is not relabelled positive-motion admission.

![Recorded confidence trajectories and conditional distributions](confidence-analysis.png)

These are correlated frames, not independent objects or calibrated probability
estimates. Scores are conditional on the original 0.25 cutoff; missing detections
have no invented zero score. Forty negatives from one physical asset cannot
establish general hard-negative coverage, even if a clip-specific threshold
appears convenient.

## Available correction and focused follow-up

No tested strategy satisfies both elimination and recall conditions. The only
registered object detector is yolo26n; available `.pth` assets and the training
script implement **two-class lane segmentation**, not an independent vehicle
verifier. Both heads of the available vehicle checkpoint retain the false car.
There is no existing reviewed detection-training dataset/export/driver.

[Focused follow-up](focused-followup.md) defines the minimum reproducible data,
training/verifier and held-out validation change. It preserves the original
weights and requires independently annotated positives/hard negatives and
site/object/episode-separated holdouts before training. Model selection,
range/timing and strict admission must then be re-established. This exceeds a
small #41 integration repair under unchanged admitted weights/runtime. No large
training project, weight download, new model/configuration or GitHub issue was
started. It is not claimed that retraining is mathematically the only possible
solution; no available validated sensor-only correction has been established.

## Acceptance and validation

The existing recorded-sensor regression fixture is reused unchanged. The genuine
car/guard regressions do not claim removal of the learned false label. No fresh
CARLA acceptance is justified before a validated fix and exact admission. Prior
normal measurements remain a guard stop, not a target-induced stop; existing
moving-fault source/path and evidence remain valid and are not rerun. PR99 must
remain Draft/not merge-ready; #41 cannot close on this evidence.

All experiment scripts are offline diagnostic artifacts. No inference code reads
map/environment identity. No production source/config/model bytes changed, so
runner fingerprint remains
`c3ac22dfa47432e9d3407acde548f7c3577ecf68ba6a0de2dd4f524019ad668c` and no new
binding is proposed. Raw validation output is retained durably in the runs tree
and packaged unedited in `validation-logs.zip`, with checksums in validation metadata.

```{toctree}
:hidden:

focused-followup
ai-journal
```
