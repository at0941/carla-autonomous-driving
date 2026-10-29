# #40 regional clearance and physical restart review — 30 October 2026

**BLOCKED — #40 still lacks a defensible free-space/restart contract**

CARLA remained OFF. No simulator client was constructed, no live trial was run,
and no synthetic sensor data was presented as recorded evidence.

## Canonical merge and preservation

PR115 was reviewed against main8d9a797. Its scope is geometry/configuration,
qualification and associated tests/evidence/admission. No comments/reviews were
outstanding; no automatic #40 closure or #40 PASS statement existed. Fresh79
focused tests, loader admission and all five archive/member checks passed.
It merged using a **merge commit**, preserving parents/history:
`cf970f9e3192c5f77c17db8c4e66b5f1d562bc5a` (parents8d9a797 and3f8a348).
Issue40 remains open. The four previous CI failures were payment/spending
failures before any runner/step; they were not relabelled as CI passes.

The original checkout `/home/alan/26-S2-Assignment2-Group7`, branch
`codex/issue40-stop-hold-resume`, HEADae6a83d and all32 changed/untracked files
remain unchanged. A byte-hashed archive/manifest preserves that exact dirty
state. The refreshed copy is `/home/alan/issue40-regional`, branch
`codex/40-regional-clearance`. Snapshot commit4805116 preserves the old work;
normal merge1db84d9 integrates canonical main. Only pyproject Ruff exemptions
conflicted; both sets were retained. No reset, squash, rebase or private sensor
implementation was used. The #115 LiDAR source/config blobs are unchanged.
Older BL-D-08-09 evidence and fingerprints are historical, not current admission.

## Regional rule and its unresolved producer

The grid examined is the qualified straight ego-aligned prefix:13 ×3 cells,
0.5 m longitudinal ×1 m lateral, through6.5 m from the measured bumper,
±1.5 m lateral. It does not silently approximate S3/S4/S5 bend sweeps.

`autonomy.regional_clearance` distinguishes:

* **OCCUPIED:** at least one retained canonical RAISED or OBSTACLE point in the
  protected cell of a valid same-episode/frame/time sweep. An occupied return
  vetoes road support, independent of cluster size, track confirmation/expiry
  or detector absence. Existing classification thresholds remain unchanged.
* **UNKNOWN:** no supported positive-free producer, missing/insufficient returns,
  invalid/sparse sweep, stale/future/mismatched source, invalid transform, partly
  ego-masked cell or unproven shadow. Road behind an occupied cell is never
  promoted to CLEAR. The full-width downstream shadow is conservative.
* **CLEAR:** regional composition accepts it only from an independently supported
  positive-free producer on the same grid and frame, with no valid OCCUPIED veto
  and all required sensor health present. Different sensors may supply different
  cells; duplicate free evidence is unnecessary. Unknown contributors alone
  add no support. **No current LiDAR producer emits CLEAR.**

The composition's synthetic CLEAR test doubles validate its algebra, not a
free-space producer or actual road traversability. Region/grid identifiers and
source/frame metadata must match. This component is not wired to release HOLD.

Two returns/strip,0.5 m bins and three strips come from canonical #103/#115
road-support diagnostics. #115 proves the sampled support and genuine-object
regressions, not a maximum undetected footprint or validated free-ray volume.
We did not reinterpret those thresholds as a clearance calibration. In
particular, the preserved0.3 m ego mask overlaps the central first0.3 m of the
required prefix; points in the remaining part of a0.5 m cell cannot certify
that masked part. Raw coverage may be denser, but deleting the mask still does
not supply a supported inference between sampled rays and relevant occupants.

This is a limitation of the **current evidence/contract**, not a claim that LiDAR
free-space inference is impossible. A defensible rule could use supported
object/occlusion and sampling bounds in the admitted operating domain, or another
positive regional producer. No arbitrary minimum obstacle size, beam footprint,
depth error bound or ground-plane assumption was invented here. No irrelevant
full-height volume or duplicate whole-sensor certificate is required.

## Recorded replay and acceptance gaps

The unmodified #115 archives were hash-verified and the final two matrices
replayed offline. Every transformed NPY hash is checked again by the review.
Evaluation target distance/lateral fields remain evaluation output only.
Production regional assessment receives only sweep/frame/ego geometry.

* All90 close-object sweeps have OCCUPIED cells; zero complete CLEAR.
* Existing10/20/30 m matrix:90/90 classifications still pass;10 centre10 m
  sweeps occupy the6.5 m prefix. Farther/outside-prefix objects retain canonical
  detection/classification, without being mislabelled inside this near grid.
* All180 classifications pass; RGB-D loss still causes180 HOLD, zero loss-clear.
* No recorded empty-looking prefix is claimed CLEAR. No replay scene was invented
  by deleting object points or using target truth to construct free evidence.
* Synthetic tests cover positive regional union, occupied veto, empty/sparse,
  stale/future/episode/grid mismatch, invalid transform, mask conservatism, road
  coexistence and an explicit occluder/road-behind counterexample.

The requested acceptance cases1 and12 (an actually supported recorded positive
free corridor) remain **UNESTABLISHED**. Passing synthetic composition alone does
not satisfy them. This is why the runner cannot be declared ready.

## Physical restart envelope

Existing values: stopped speedv0≤0.1 m/s; tickdt=0.05 s; responseR=
0.9500000052154064 s (0.5 s age+0.1 s delivery+0.3500000052154064 s vehicle lag);
braking decelerationb=1.497566177392398 m/s²; marginM=6 m. The governor target
increase is1 m/s²×dt=0.05 m/s per command. The speed PID maps speed error to
pedal effort; it does not enforce a physical acceleration or overshoot bound.
The first zero-speed command's target0.05 m/s is therefore not a measured
physical speed limit or a0.0025 m displacement bound.

For a **supported actual positive acceleration upper bound A** lasting until
braking takes effect, conservative motion is:

`d(t) = v0*t + 0.5*A*t²`

`v_response = v0 + A*R`

`required_prefix = M + d(R) + v_response²/(2*b)`

The next-cycle movement uses t=dt; the worst admitted response uses t=R. R
already contains the age/delivery/lag composition; these are not added twice.
Bends would also need the corresponding swept route/body geometry.

**There is no supported A in the existing configuration or retained #115 parked
captures.** Braking calibration supplies b and response lag, not a propulsion
upper bound. Observed acceleration samples or the1 m/s² target policy cannot
be substituted for such a bound. A new arbitrary crawl target would not fix the
missing target-to-plant relationship.

A conditional counterexample, explicitly not a CARLA measurement: ifA=1 m/s²,
d(dt)=0.00625 m; d(R)=0.546250005 m; required_prefix=**6.914347265 m**.
A hypothetical A≤**0.582056347 m/s²** would fit6.5 m under these premises.
That number is neither measured nor imposed as tuning. The unconditional
maximum movement and required clearance remain **unsupported**, not zero.
The earlier6.150012 m target-based screening length is not a physical proof.

`planning.restart_envelope` implements these conditional equations with **no
default physical A**. Missing bounds never permit release. The preserved RGB-D
sufficient-volume wrapper is hardened too: even a positive depth criterion
cannot release without a supplied supported physical envelope. Its boxes now
include acceleration during response, rather than treating the next target as
physical velocity. Existing successful volume tests explicitly declare synthetic
physical premises; no calibration is claimed.

## State policy, runner and matrix

STOP/HOLD/RESUME bookkeeping, emergency precedence and the removal recorder are
preserved. Only complete valid CLEAR may accumulate. Five observations **AND**
0.4 s remain unchanged; intervening invalid/stale/UNKNOWN/reblocking resets or
invalidates accumulation. Missing tracks, expiry, detector absence and unsupported
road support cannot release HOLD. CRUISE follows existing successful release
semantics, never a truth-triggered transition.

A qualifying removal recorder exists, but there is **no executable admitted
positive-clear integrated runner**. Building an entry point that drives through
this unsupported predicate would fabricate readiness. No stop-margin or resume
measurements are claimed; no margin/hysteresis tuning occurred.
The exact20 scenario/seed rows are retained in matrix-plan.json as
**PLAN_ONLY_NOT_AUTHORIZED_TO_EXECUTE**. S2 remains deferred. S1/S3/S4/S5 ×5 are
NOT_RUN/NOT_READY. #101's full workload remains gated. #99/#41 remain open and
unchanged; no trash-can special case or detector-class relaxation was added.

## Admission and validation

Final source review is loader-only, not live removal/resume admission. It covers
the full source inventory, including preserved code and the new helpers; the
old record is archived. All frozen mission/model values, camera geometry,
#115 LiDAR source/config and historical runner binding remain unchanged.
[Current evidence](evidence/issue40-regional-20261030/README.md) gives exact
old/new fingerprints, model/config/sensor hashes, replay outcomes and logs.
The previous32-file snapshot is preserved independently of these new changes.

The refreshed policy initially caused five historical source-identity reproduction
failures. The measured runtime bytes are now retained and hash-verified for that
historical review; a differing current runtime must additionally pass full G1
admission. No original evidence hashes or acceptance assertions were changed.
Tampered historical bytes and unreviewed current source remain rejected by new
regression tests. This preserves reproduction without claiming new runtime timing.

Final offline validation:1509 tests passed,1 skipped,3 subtests;204 focused
LiDAR/#40/scenario tests passed. Admission plus all19 negative probes pass.
Ruff, boundary AST/112 blocked-import smoke imports, strict Sphinx, diff checks,
original-file/status preservation, archive hashes/member checks and historical
archive CRC checks pass. Initial five historical-review failures are retained
beside the final passing log; no admission tests were weakened.
