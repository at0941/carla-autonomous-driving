---
orphan: true
---

# Timing diagnosis and experiments

The previous isolated normal S0 report measured 53.612 ms p95. The
per-tick stage p95s were 21.56 ms for tracking, 18.40 ms for driver work,
7.96 ms for detection and 5.32 ms for planning. These percentiles cover
individual stages and should not be added. The harness records the step
before rendering the view or writing telemetry, with sensor wait and
actuator latency reported separately.

The retained changes share prediction matrices and radar models within
a tick, remove an unused post-update Mahalanobis calculation, batch radar
coordinate transforms and use the scalar median for short extent histories.
The same synthetic 40-object LiDAR/radar trace ran for 130 ticks before
and after each change in one process. Track IDs, states, covariances and
sensor support matched exactly. Three repetitions per change, with the
first ten ticks excluded:

| Change | Before p95 (ms) | After p95 (ms) |
| --- | --- | --- |
| Prediction and radar model reuse | 21.412 / 20.715 / 21.706 | 18.567 / 18.856 / 18.114 |
| Batched transforms and median | 14.629 / 15.083 / 15.033 | 12.215 / 12.290 / 14.871 |

In the final threaded Epic run, tracking p95 was 19.3 ms and the whole
step was 52.319 ms. The instrumented control path alone measured 49.9 ms
p95. The governing deadline still uses the whole step. The separately
measured geometric profile disables shadow diagnostics and passes the
unchanged whole-step gate. The controlled profile also records
`OMP_NUM_THREADS=1`, `OPENBLAS_NUM_THREADS=1`, and `MKL_NUM_THREADS=1`.

For the light experiments, CPU-to-GPU input, resize, network and output
were timed together on resized diagnostic-video frames. Channels-last
was slower. FP16 reduced isolated p95 from 36.72 to 24.96 ms on 83 sampled
frames, with unchanged class choices and maximum probability delta
0.001066. This is a diagnostic replay, separate from live evidence.
The live FP16 attempts still exceeded budget, at 61.343 ms clear and
57.194 ms rain. The option was reverted. The submitted checkpoint and
FP32 inference path are unchanged.
