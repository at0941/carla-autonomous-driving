---
orphan: true
---

# #40 ray investigation evidence,31 October 2026

[Report](../../issue 40_ray_contract.md). Verdict: BLOCKED — LiDAR ray traversal
cannot provide the required complete protected-region free-space certificate.
It does provide measured free line segments, retained here without widening them.

CARLA was never started/contacted. Source CPP/header files are from release 0.9.16,
with MIT licence/provenance hashes. replay/ uses only unmodified #115 recordings;
its protected CLEAR prefix is 0 m although some sampled rays reach 40 m. The
sampling counterexample is explicitly synthetic. acceleration-audit.json retains
raw interval extrema and does not adopt a physical bound. calibration-plan.json
is a dry-run recipe, not live calibration or runner admission.

All current validation/evidence manifests distinguish this offline work from
#40 acceptance. No new recorded sensor scene or live outcome was fabricated.
