# AI disclosure — deep detector investigation, 27 October 2026

Codex inspected the installed model/head/predictor/NMS implementation and extracted
raw class logits using a diagnostic hook on the initialized predictor, after
internal warmup. An initial prototype incorrectly assumed a NMS-free head and
halted; no result from that prototype was claimed. The corrected probe handles
the actual one-to-many path and matches postprocessed outputs to raw queries.
No production source or weight file was edited.

Codex evaluated the checkpoint's existing alternative NMS-free head, fixed
image-size/border perturbations, and already-admitted positive images. The earlier
rejected tight-crop/reflection/width strategies were not repeated. A census uses
explicit evaluation labels and previously verified recovery identities only as
post-hoc labels; unlabelled non-target detections were not called negatives.
Old withdrawn timing evidence was not reinstated. Plots show absent outputs as
gaps rather than invented zero scores.

The findings reject simple calibration/head/scale options and define a focused
hard-negative data/model follow-up. No training, asset download, production
filter, admission rebind, live CARLA acceptance or fault rerun was performed.
Existing runtime binding and all prior raw/failed evidence are preserved.
Passing regression checks do not claim that the learned false positive is fixed.
No commit, push, merge, review-state or issue mutation was made.
