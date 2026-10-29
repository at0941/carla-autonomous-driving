# Clearance-contract provenance and staged RESUME review

27 October 2026. CARLA OFF. **No positive staged-resume certificate established.**
**A different physical sensor arrangement is NOT proven necessary by issue #40.**
This corrects the earlier implication that failure of the branch's full-volume
model establishes a physical sensor requirement for the issue itself.

## Provenance audit

Authoritative issue requirements are the issue text supplied by the user:
validated in-corridor STOP, conservative HOLD on invalid visibility/depth,
positive hysteretic clearance, expiry not being clearance, and repeated scenario
metrics. None specifies a full-height volume beginning at the bumper.
The inspected committed base is `ae6a83d6ba54cbc09121a326bb5e95f6740970d4`.
It has no `src/autonomy/clearance.py`. That untracked module was introduced in
this working tree during the preceding implementation tasks.

| Geometric rule | Origin/classification | Consequence |
|---|---|---|
| Bumper-origin clearance start | Category 4: branch assumption; existing bumper-gap reference is not a mandated ROI start | Do not present as issue acceptance criterion |
| Full-height protected volume | Category 4: branch assumption | Its impossible FOV test does not prove the issue impossible |
| Complete dense observation of that volume | Category 4; positive valid visibility is category 1, but dense full-volume proof is stronger | A supported alternative observation contract is allowed |
| Required height interval | Category 4 API input, deliberately no assumed default; no admitted height-coverage model | Do not silently choose a floor to bypass occlusion |
| Response/braking extent plus 6 m margin | Equations/values inherited from admitted governor and measured braking (categories 2/3); applying them to this particular ROI is category 4 | Re-evaluate region definition for restart |

The five-frame/0.4 s guard is existing production policy; the 4.0 m/s cruise,
1.497566177392398 m/s² deceleration, 0.9500000052154064 s response, 6.0 m margin,
0.05 s timestep and freshness/TTL contracts remain unchanged. No withdrawn speed
is used. `configs/mission_baseline.json` explicitly limits the range evidence to
supported surfaces with **no empty-corridor clearance/general visibility
certificate**. `G1-admission.json` labels the runner first-stop-only and records
`clearance_or_resume_established=false`. These are limits on currently established
support, not a permanent prohibition on implementing #40.

## Actual restart question and conditional bound

Release needs positive current evidence that the previous relevant blocker no
longer prevents the proposed action, plus a supported basis for the space that
will actually be traversed before effective braking. This need not mean dense
observation of every point to a full-speed stopping horizon.

The existing governor limits target increase to 1.0 m/s² * 0.05 s, so its first
positive target from a zero target is at most **0.05 m/s**. This is a target, not
an experimentally established hard bound on physical speed/acceleration. The
controller maps speed error to throttle/brake; a target-rate limiter is not an
actuator acceleration limiter.

Using the admitted stopping equation, conditionally at speed v:

`d(v) = v * 0.9500000052154064 + v² / (2 * 1.497566177392398)`.

At v=0.05, d=**0.048334687915226125 m**; retaining the 6 m margin requires
**6.048334687915226 m** of supported front gap. This is much smaller than the
full-speed envelope. The tempting 0.05 * 0.05 = **0.0025 m** estimate ignores the
admitted age/delivery/vehicle response model and is not a physical displacement
certificate. Stopped is also defined as speed <=0.1, not exact zero: at the upper
stopped threshold the same equation yields **0.09833875113936384 m**.
A new capture every nominal tick is not a replacement for those bounds.

If L is a positively supported prefix FROM the bumper, the conditional governor
cap is `speed_for_distance(max(0, L - 6), a, response)`. A supported L=6.0483346879
would permit a 0.05 m/s planning target under that model. Therefore no general
mathematical impossibility of #40 has been proved. But a disconnected look-ahead
ROI whose near edge leaves an unverified gap does not establish any positive L
for the traversed prefix. Missing support is not a positive clearance measurement;
with no certificate, the conservative proposed cap remains zero.

## Why simply inching forward does not supply the missing evidence

For a static point below camera height, projection during forward displacement δ
has `v(δ)=cy+fy*(camera_z-point_z)/(point_x-camera_x-δ)`.
Its derivative is positive while the point remains ahead of the camera. A lower
point already beneath the image moves farther down as the ego advances. It does
not necessarily reappear before bumper contact. A deterministic regression uses
the recorded rig and this projection, not any simulator obstacle identity.

This is a counterexample to the proposed *general blind probing argument*, not
proof that an entire admitted Tesla can hide there. Inferring every relevant
vehicle must intersect an observable upper/look-ahead ROI would require a
supported size/shape/visibility prior. Such a prior is not established by a
bounding-box maximum extent or the current surface-depth tests.

Likewise, a previous obstacle's measured 6 m surface gap does not by itself
certify all nearer space free. The type explicitly does not promise full coverage.
The stationary-vehicle profile is not a recorded production invariant that no
new occupant can enter unseen space. Relabelling those facts as such invariants
would invent evidence. A persistent free-space model could be an alternative,
but would need actual sensor-derived coverage history, pose transport and a
justified persistence/invalidation rule; the current track history is not that
certificate. Track expiry or five empty detector frames cannot substitute for it.

## Result and implementation disposition

No new unvalidated look-ahead ROI, protected-height cutoff, assumed free prefix,
arbitrary crawl speed or world-immutability rule is installed. The earlier
full-volume evaluator remains an unadmitted conditional experiment, not an issue
requirement. The existing safe HOLD policy is preserved. Rebinding its source
cannot supply the missing premise or authorize an unsupported release rule.

The runnable matrix/runner is not declared complete. The #39 removal observer,
20-seed plan and state tests remain available. The next legitimate technical
step is to establish a sensor-derived prefix/vehicle-visibility/persistence
contract with applicability evidence; that may or may not require a rig change.
Neither this review nor issue wording mathematically mandates different sensors.
No protected operation or unanimous-team-signoff requirement is invoked.

A user-facing verdict claiming “issue #40 mathematically requires a different
sensor arrangement” would overstate these findings. “Offline implementation and
admission complete” would also be false. These distinctions are retained rather
than forcing either conclusion to fit a requested verdict label.

## Reproduction and disclosure

```bash
PYTHONPATH=src .venv/bin/python scripts/review_issue40_resume_bounds.py
```

`review.json` preserves all numerical inputs/results. Five added regressions cover
the existing target-rate computation, residual stopped speed, conditional cap,
missing-prefix zero cap and forward-projection counterexample. They are synthetic
mathematical checks, not live driving evidence. All four earlier depth-audit
regressions are retained. No CARLA, configuration/admission change, commit or push.
AI assisted this provenance/math review and the correction of the earlier overly
strong interpretation.
