# Proposed focused perception defect — not a GitHub mutation

**Vehicle false-positive remediation with held-out hard-negative validation**

The #41 integration path correctly fails closed on a detector error. Repairing
its learned semantic decision needs a focused perception change; it is not a
tracker/guard correction. No training, new model download or issue creation was
performed in this task.

## Existing scope and data

The repository registers one object detector, local yolo26n SHA
`9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`.
The other available weights/training driver are lane-segmentation assets
(`LaneUNet`, two classes); they are not an independent vehicle classifier.
There is no reviewed vehicle bounding-box dataset/export/fine-tuning recipe.
Existing target labels support replay evaluation, not automatically complete
training annotations of all other cars/road classes. The known hard negative is
one physical trash-can asset across two nearly identical episodes. Randomly
splitting adjacent frames would leak the scene across training and evaluation.

## Minimum reproducible follow-up

1. Preserve the current weights and baseline detector outputs unchanged. Curate
   the existing trash-can negative and real-car sensor data into a hashed dataset
   manifest, including occlusion/scale cases. Independently annotate *all* visible
   relevant objects in selected images; do not treat unlabelled genuine background
   cars as negative. No environment IDs may enter inference.
2. Add independently reviewed hard negatives from other objects/sites/episodes and
   genuine vehicle/partial-visibility examples. Split by physical object/site and
   episode; keep held-out negatives and vehicles out of training. Existing data
   cannot establish held-out hard-negative generality for this single asset.
3. Add only a small deterministic detector-data export/training driver using the
   existing architecture and pinned local Ultralytics version. Pin seed, class
   vocabulary, data split hashes, optimizer/schedule/epochs and dependency versions
   in a reviewed experiment config *before running*. The repository currently has
   no validated values for that config; this task does not invent a successful
   training recipe or start an unrelated large training project.
4. Fine-tune a copy of the current model, retaining the original file/hash. Save a
   distinct candidate weight filename and SHA256. Evaluate the same inference
   head selection explicitly; do not accidentally switch branches via defaults.
5. Compare candidate and baseline on held-out recorded RGB-D: reject the known
   trash-can sequence without losing supported genuine-car detection/confirmation;
   report misses and new false positives, including partially visible cars.
   Keep confidence 0.25, inference 640, tracker/2-of-3/depth25 and all guards unless
   a separately reviewed change is supported. No map-object blacklist.
6. Re-establish affected BL-C range/timing and BL-D operational evidence for the
   new model/hash; old-model measurements are not a certificate for new weights.
   Recompute strict source/config/model identities, run all negative probes and
   obtain exact binding authorization before any new live #41 run. Preserve the
   frozen physical values and stationary-vehicle-only scope.
7. After admission, run normal target-induced stop acceptance. Preserve existing
   fault evidence by path analysis if applicable; rerun faults only if the changed
   model/runtime materially affects their control/timing behavior.

No sample-count or performance threshold is weakened or invented here. Dataset
adequacy and a training config require focused review before a reproducible
candidate can be claimed. This is beyond the present integration repair with
unchanged admitted weights/runtime; #41 stays blocked pending that validated
perception input. No assertion is made that fine-tuning is the only possible
future solution—an independently validated sensor-only verifier could also be
reviewed, but none tested here met the required conditions.
