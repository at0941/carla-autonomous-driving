# Exhaustive retained-depth and observability audit — 27 October 2026

**BLOCKED — external sensor-coverage prerequisite, not a calibration-only gap.**
CARLA remained OFF. No uncertainty parameter, runtime source, model, G1 binding
or admitted value changed in this follow-up. This qualifies the prior conclusion
that obtaining a numerical depth bound was the principal next step.

## Reproduction

From the repository root, using a new output filename:

```bash
PYTHONPATH=src .venv/bin/python scripts/audit_issue40_depth.py \
  --raw-root runs \
  --raw-root /home/alan/issue41-live/runs \
  --live-report /home/alan/issue41-live/runs/issue41/recovery-stop-02/report.json \
  --output /tmp/issue40-depth-audit-recheck.json
```

This is an executable OFFLINE command, not a CARLA capture or motion command.
The complete report `audit.json` enumerates 43 matching evidence/index files,
content hashes and duplicates, 717 distinct measurement rows including invalid
references/outliers, all applicable raw/expected values and source row locations.
Identical measurement rows are deduplicated by complete row content, not counted
as independent repeated trials. Derived analyses are inventoried rather than
pooled with their original measurements. All 240 available indexed depth arrays
were hash-verified and their saved reference pixels checked; no failures occurred.
There were 50,112,489 finite stored pixels, but these are not independent dense
physical-reference residuals.

Inspected sources include TEST-13 final/smoke/smoke-v2 raw indexes and arrays,
BL-B-04 calibration, retained TEST-13 analysis variants, committed copies in
TEST-13 and BL-D-06, other matching files below repository evidence/runs and the
durable issue-41 runs, current decoding/conversion/rig code and the live measured
ego/camera calibration. No additional depth/calibration CSV was found in those
raw roots. BL-C/BL-D approach depth arrays without independent per-pixel physical
references cannot supply new residual ground truth. Source hashing records what
was actually inspected, without claiming every file is independent evidence.

## Residuals: preserve truth definitions and failed observations

Both reference and observed depth eligibility are reported separately; an
out-of-range observation is retained and fails production depth support.

| Reference kind, reference in (0,25] m | Rows | Median abs residual | p95 | p99 | Maximum |
|---|---:|---:|---:|---:|---:|
| Same-ray geometry references, all observations | 278 | 0.166353 | 57.713998 | 110.695219 | 119.778499 |
| Same-ray, observed depth also in (0,25) | 234 | 0.110266 | 10.251371 | 19.609345 | 23.428974 |
| Target bounding-box references, all observations | 270 | 0.127266 | 0.590282 | 1.379047 | 16.156023 |
| Target box, observed depth also in (0,25) | 266 | 0.126116 | 0.587525 | 0.961042 | 1.554980 |

These are **raw-versus-reference disagreements**, not demonstrated sensor-noise
bounds. Ray labels include `NONE`; collision/render surfaces differ. Target
bounding-box nearest surfaces are not the exact rendered surface at every pixel.
The worst target disagreement is a saved 37.759308 m pixel versus a 21.603285 m
box reference. It is not dropped because it spoils a bound; it is separately
ineligible under the current depth policy. All raw rows remain in the report.

No same-ray or target reference covers 0–1 m. Target references begin at
4.449311 m and are concentrated near the image centre. All nine image thirds and
six range-bin counts are reported, including empty bins. The earlier median
accuracy acceptance is not contradicted or silently replaced by a dense clearance
claim. Sparse spatial/range support, mismatched truth geometry and absent dense
occlusion-edge validation prevent promoting any maximum/percentile to a valid
free-space uncertainty envelope.

## Deterministic encoding basis and its limit

The [CARLA 0.9.16 sensor specification](https://raw.githubusercontent.com/carla-simulator/carla/0.9.16/Docs/ref_sensors.md)
defines depth decoding as 1000 times the 24-bit code divided by 16777215, with R
least significant. The production BGRA decoder implements that ordering.
The code spacing is **0.000059604648328104514 m**. Exhaustive checks of all
419,430 positive encoded values through 25 m find a maximum float32 decoder
rounding difference of **0.000000953672326887 m**.

Assuming at most one-code encoder rounding, spacing plus half a float32 ULP at
25 m is **0.000060558322644510764 m**. This is a conditional encoding arithmetic
budget, not a verified bound on the engine depth buffer, physical geometry,
projection/edge correspondence, transparency or unseen space. The exact installed
render shader/asset mapping is not independently certified by the decoder test.
No such scalar is installed as the runtime uncertainty value.

## Structural visibility counterexample

The retained normal-run report independently records:

- front bumper: rear axle + **3.811515752129033 m**;
- camera optical centre: rear axle + **2.8864071312320974 m**, ego z **2.0 m**;
- focal lengths **320 px**, image **640x360**, principal point **(320,180)**.

At the front-bumper plane, axial camera distance is only
**0.9251086208969355 m**. Projecting the lower image border v=359 gives height
**1.4825173651857768 m** in the recorded ego frame. Any required volume below
that height at the bumper is outside the image. For example, ego z=0 at the
bumper projects to v=**871.8106539527116**, far below row 359. This is a coordinate
counterexample, not an assumed ground-plane clearance rule or a selected obstacle
minimum height. A collision-relevant full-height forward vehicle corridor cannot
be certified by ignoring its lower portions.

A regression passes even with synthetic zero depth error and valid 20 m values:
the recorded rig still returns `outside_fov` for the protected bumper-origin box.
No number of repeated same-rig captures can make those rays appear in the image.
This also precedes any question about the over-conservative projected-rectangle
coverage algorithm rejecting ordinary road surfaces.

## Consequence for the requested calibration session

There is **no defensible same-rig, calibration-only command** that can establish
complete visibility of this required region. Advertising one as the last step
would be false. The necessary next decision is a supported sensor-coverage design
that actually observes the blind region, or a separately justified clearance
contract that does not require fresh observation of it. This audit does not
silently move the region beyond the blind spot, raise a protected height floor,
trust old free-space history, or add/reposition sensors outside the admitted rig.

After such a design is fixed, its calibration session must retain exact raw BGRA,
RGB, timestamps/transforms and independent same-pixel geometry across 0–25 m,
image edges, flat/bent route regions, foreground occluders and discontinuities.
Use physical/render correspondence checks, retain invalid labels/outliers, and
separate fit/held-out sites. Full required-region observability is a prerequisite
PASS criterion; absent pixels or outside-FOV geometry must fail. A candidate
numerical envelope must cover all supported held-out residuals with explicitly
justified encoding/projection terms, not a margin chosen to achieve resume.
Its exact capture setup cannot be fixed until the observable sensor domain is
chosen; this is why no fictitious one-session-completion promise is made.

#40's conditional implementation, 20-trial plan and tested removal observer are
preserved. A complete executable/admitted resume runner is still not claimed.
The current inventory diagnostic remains
`0b85c04b1f21ae140fad30a655a0f24f4f059e97de6cc76f84028be201796b3c`;
it is not a resume authorization. Existing negative admission tests remain active.

AI assisted the reproducible evidence/decoder/FOV audit and regressions. No live
measurement or physical bound was fabricated.
