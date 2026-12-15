# Mapless autonomous driving in CARLA

An autonomous driving stack for CARLA 0.9.16 that operates without a prior HD map. The vehicle receives a route for junction intent only. Everything else is estimated from onboard sensors: the drivable corridor, obstacles and traffic-light state. The stack uses an RGB camera, LiDAR and front radar for perception, and GNSS, IMU and wheel speed for local motion estimation.

Built for ELEC5308 at the University of Sydney, 2026, by Group 7 (six members). It extends the group's Assignment 1 perception library, which is preserved at commit `754aedd`.

![Front camera, chase camera, perception overlay and LiDAR view during a drive in Town10HD](docs/media/mapless-drive.gif)

## Capabilities

- Lane following from an estimated local road corridor
- Tracking of vehicles and pedestrians, with stop, hold and resume behaviour
- Traffic-light classification and stopping at red lights
- Junction traversal from route intent
- Overtaking a stopped vehicle, and parallel parking (separate scenarios)
- An optional reinforcement-learning cruise advisor, bounded by fixed safety limits
- Runtime monitoring of sensor freshness, collisions, lane position and control-loop timing

## Architecture

The CARLA adapter converts simulator sensor data into simulator-independent interfaces, and rejects stale or out-of-order readings. Perception modules estimate lanes, objects and traffic-light state from those interfaces. The mapless layer fuses them into a local corridor and a set of obstacle tracks, then selects a behaviour. A Pure Pursuit lateral controller and a PID longitudinal controller produce the vehicle commands. Because the simulator boundary is isolated, most of the stack can be tested offline against recorded or synthetic data.

| Package | Responsibility |
| --- | --- |
| `carla_adapter` | Simulator integration, scenarios, runtime and evaluation |
| `mapless` | Local motion, corridor estimation, tracking, junctions, behaviour |
| `perception`, `segmentation`, `traffic_perception` | Object detection, lane processing, segmentation, traffic lights |
| `planning`, `navigation_control` | Route and speed planning, parking, path following |
| `sim_harness`, `evaluation` | Offline simulation, scoring and logging |

**Stack:** Python 3.12, CARLA 0.9.16, PyTorch, OpenCV, NumPy, pytest, Ruff, Sphinx and GitHub Actions.

## Results

Recorded runs from the final submission:

| Scenario | Result |
| --- | --- |
| Town03 left turn | Correct exit, no collisions, 95th-percentile lane-centre error 0.049 m |
| Pedestrian hold with 0.5 s LiDAR dropout | Held through stale data and resumed only after fresh clearance |
| Control-loop timing, geometric profile | 95th-percentile step time 49.8 ms against a 50 ms budget |
| Clear and moderate-rain showcases | Stopped at red lights and reached the goal with no collisions |

The offline suite contains 2,349 passing tests and runs in CI.

Known limitations:
- The full showcase profiles exceeded the timing budget.
- A 2 s LiDAR outage failed the fault-tolerance gate.
- Green-light classification was not independently verified.
- All results come from controlled scenarios on specific maps, routes and seeds.

Details are in `docs/final_submission.md` and `docs/evidence/final-submission/`.

## Getting started

```bash
python -m venv .venv && source .venv/bin/activate
pip install -e ".[test,docs]" && pip install -e ".[carla]"
python scripts/run_submission_tests.py -q      # offline tests, no simulator needed

# With a CARLA 0.9.16 server running on port 3000:
python scripts/run_mapless_stack.py --host 127.0.0.1 --port 3000 --map Town10HD_Opt --scenario mission \
  --acceptance S3 --seed 5308 --suite configs/sensor_suites/mapless_v2.json --admission B --speed 3 \
  --semantic off --mission-actor crossing_pedestrian --actor-param brake_at_m=70 --lights scripted \
  --red-junctions 468 --light-classifier models/light_v1.pt --light-scale 2.2 --weather clear_noon \
  --view --view-overlays --follow --view-video --snapshot-every 0 --record-frames none --output runs/final-demo
```

Other scenarios (rain, overtake, parking, RL advisor): [docs/final_submission.md](docs/final_submission.md).

## My contributions

- Acted as integration and release lead: merged most pull requests, maintained CI, and set up the package structure, the test harness and the Sphinx documentation build. Also ran the final offline and live qualification and recorded run provenance.
- Implemented the traffic perception core and the integrated perception demo for Assignment 1.
- Implemented route corridor geometry, conservative behaviour guards and a speed governor based on obstacle distance and road curvature for the baseline stack.
- Stabilised obstacle tracks using validated depth, and kept tracks propagating through sensor failures. Added LiDAR freshness validation that rejects future-stamped or stale sweeps.
- Built a bounded, isolated remote inference service with per-run sessions and response identity checks. Results that are missing or come from the wrong source cause a fail-closed fallback to local control.
- Reduced tracker cost in the mapless runtime by reusing per-tick predictions and batching radar transforms. Also evaluated FP16 inference for the traffic-light classifier and reverted it after it failed to close the live timing gap.

## Team

Saviour Kwofie, Alan Tran, Mohammad Judeh, Zhaolin Huang, Abdullah Almutairi and Ricky Purani.
