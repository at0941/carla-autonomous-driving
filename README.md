# ELEC5308 Assignment 2: Mapless autonomous driving

Group 7 extends the Assignment 1 perception and navigation library into an
integrated mapless autonomous-driving stack for **CARLA 0.9.16**. The vehicle
uses an assigned route for junction intent and local sensor observations to
estimate its road corridor, track obstacles and choose controls. The repository
also contains the RGB and aligned-depth perception pipeline used in the baseline
work. The main mapless showcase uses RGB, LiDAR and front radar for perception,
with GNSS, IMU and wheel speed supporting local motion and route localisation.

Assignment 2 integrates lane following, obstacle and pedestrian response,
stop/HOLD/resume behaviour, traffic-light stopping and junction navigation.
Separate scenarios exercise a stopped-vehicle overtake with return to lane and
parallel parking. An optional RL cruise advisor proposes speeds under the
existing safety caps. Sensor freshness checks, collision and lane checks, and
per-step timing reports make the tested operating limits explicit.

- [Final submission guide](docs/final_submission.md) — setup, runtime profiles and scenario commands
- [Final evidence and limitations](docs/evidence/final-submission/README.md) — reports, run manifests, telemetry and offline results
- [Reproduction guide](docs/reproduction.md) — runtime and model identities and verification procedures
- [Decision log](docs/decisions.md) — engineering choices and scope

The final submission evidence and its limitations are indexed under
`docs/evidence/final-submission/`.

## Final submission: 15-minute setup

Start from a clean clone of the submission on **Python 3.12** with **CARLA
0.9.16** installed separately. Run the commands from the repository root.
Allow about 15 minutes to set up and start the demo once the packages are
available. First-time dependency downloads and map loading can add time.

**Linux / WSL**

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e ".[test,docs]"
python -m pip install -e ".[carla]"
```

**Windows PowerShell**

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -e ".[test,docs]"
python -m pip install -e ".[carla]"
```

The `carla` extra installs the matching Python client in the environment that
runs the demo. If your CARLA distribution provides a compatible 0.9.16 wheel,
you can install that wheel in the environment instead.

### Models

The required showcase checkpoint is committed as `models/light_v1.pt`.

```text
SHA-256  faee3f39042030774ee776067cb90cdbac625c59036674a14b3397d178caffab
```

The committed `models/cruise_rl_final45_5308.npz` is used only when the RL
advisor is selected. The showcase below runs with semantic shadow diagnostics
off and the object detector disabled. It does not require the older
`lane_unet_best.pth`, `segmentation_model.pth`, or `yolo26n.pt` weights.
Retrieve the Git LFS weights if you plan to run the older demos that use them.

### Check the submission

```bash
python scripts/check_final_submission.py
python scripts/run_submission_tests.py -q
```

The identity check verifies the final runtime inventory and model hashes
against the committed admission record. The submission test command runs the
current-runtime offline suite. Its latest verified run had **2,349 passed,
1 skipped, 1 expected failure, 0 failures, and 5 passing subtests**. The
full suite runs separately from the 15-minute demo setup.
[Committed test log](docs/evidence/final-submission/offline/iteration-pytest.txt)

## Run the final integrated CARLA showcase

Start a fresh, isolated CARLA server. For Windows PowerShell, replace
`<CARLA_INSTALL>` with the directory containing the executable.

```powershell
& '<CARLA_INSTALL>\CarlaUE4.exe' -carla-rpc-port=3000 -dx12 -quality-level=Epic -nosound
```

The successful final showcase used **DX12 Epic**. Renderer availability and
map loading depend on the machine. Wait for CARLA to finish starting. The
runtime loads **Town10HD_Opt** if needed. Set `--host` to the CARLA server
address and `--port` to its RPC port. Use `127.0.0.1` for a same-host client.
From WSL, use the reachable Windows host address if CARLA is running on
Windows. The harness scripts lights and sets weather, so use a simulator
instance reserved for the demo.

The same command works on Windows PowerShell and Linux / WSL. Use a fresh
`--output` directory on every attempt.

```text
python scripts/run_mapless_stack.py --host 127.0.0.1 --port 3000 --map Town10HD_Opt --scenario mission --acceptance S3 --seed 5308 --suite configs/sensor_suites/mapless_v2.json --admission B --speed 3 --semantic off --mission-actor crossing_pedestrian --actor-param brake_at_m=70 --lights scripted --red-junctions 468 --light-classifier models/light_v1.pt --light-scale 2.2 --weather clear_noon --view --view-overlays --follow --view-video --snapshot-every 0 --record-frames none --output runs/final-demo
```

The **Group 7: the car's view** window shows the front camera, lane,
traffic-light decision, speed and control state. CARLA's spectator follows
the car. The output folder contains `car_view.mp4`, `drive_report.json`,
`drive_log.jsonl` and `route.json`. Add `--quad-video --chase-video` for a
recorded four-panel layout with the front camera, chase view, overlays and
overhead LiDAR. Visual recording adds work and is a presentation profile.
For the separate pedestrian HOLD, timing, rain, overtake, parking and RL
scenarios, see the [final submission guide](docs/final_submission.md).

## Verified final evidence

| Scenario                          | Recorded result                                                                                                                    |
| --------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| Town03 left turn                  | Passed on DX12 Epic. Correct exit, zero collisions, and 0.049 m exit lane-centre p95.                                              |
| Pedestrian HOLD and clearance     | Passed in the geometric profile with a **0.5 s** LiDAR dropout. The car held through stale data and resumed after fresh clearance. |
| Geometric S0 timing               | Passed with `--semantic off`. Control-step p95 was 49.784 ms, with 4.7% of steps over 50 ms against a 5% allowance.                |
| Clear and moderate-rain showcases | Both passed the red-stop behaviour gate on DX12 Epic and reached the goal with zero collisions. Both exceeded the timing budget.   |

The final integrated four-panel presentation capture also reached the goal
with zero collisions, showing pedestrian slowdown and resume, a red-light
stop, and junction traversal. Its videos and telemetry were saved locally
under `runs/`. The committed reports and exact qualification metrics are in
the [final evidence index](docs/evidence/final-submission/README.md).

## Known limitations

- Full live timing qualification remains incomplete. Threaded S0 and the
  clear and rain showcases exceeded the unchanged step deadline allowance.
  The geometric S0 pass applies to its recorded shadow-off profile.
- The showcase released via the existing no-detection timer while the
  governing signal was green. Positive green classification remains unverified.
- The earlier **2 s** LiDAR outage exceeded the fault gate. The supported
  **0.5 s** dropout result does not extend to that longer outage.
- CARLA shader and renderer failures occurred on the qualification machine.
  The successful DX12 Epic profile is the recorded recovery configuration.
- The recorded trials cover controlled CARLA scenarios on specific routes,
  maps and seeds.

## From Assignment 1 to Assignment 2

The repository preserves the Assignment 1 baseline at tag `a1-final`
(`a1f3112`). Assignment 2 builds on the existing object and lane perception,
semantic segmentation, traffic perception, and `navigation_control.PathFollower`
components. The CARLA adapter translates simulator data into shared Python
interfaces. Mapless modules extend that architecture with sensor freshness,
local corridor estimation, tracking, route intent, and behaviour decisions.
The older demos and their model files remain available for comparison.

## Repository layout

| Path                                                        | Role                                                                                                                   |
| ----------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `src/mapless/`                                              | Local motion and corridor estimation, tracking, junction and traffic-light handling, behaviour and control integration |
| `src/mapless_training/`                                     | Traffic-light and segmentation training tools and RL cruise policy tooling                                             |
| `src/carla_adapter/mapless_*`                               | Live mapless sensor integration, CARLA scenarios, route handling, runtime and evaluation                               |
| `src/perception/`, `src/segmentation/`                      | Inherited object detection/tracking, lane processing and BiSeNetV2 segmentation                                        |
| `src/traffic_perception/`, `src/navigation_control/`        | Inherited traffic perception, distance estimation and Pure Pursuit/PID path following                                  |
| `src/autonomy/`, `src/geometry/`                            | Shared interfaces, camera geometry, transforms and ground projection                                                   |
| `src/obstacle_perception/`, `src/planning/`                 | Depth and obstacle handling, corridor and route planning, speed control and parking                                    |
| `src/sim_harness/`, `src/evaluation/`, `src/visualisation/` | Offline simulation, scoring and logging, and display helpers                                                           |
| `configs/`, `models/`                                       | Runtime configs, sensor suites and committed mapless model artifacts                                                   |
| `scripts/`, `tests/`                                        | Runtime entry points, setup and verification tools, and automated tests                                                |
| `docs/evidence/final-submission/`, `runs/`                  | Committed submission evidence and Git-ignored local run output                                                         |

Further references cover [lane topology](docs/lane-topology.md),
[forward parking](docs/parking.md), [Wayfinder](docs/wayfinder.md) and
[optional remote inference](docs/remote_inference.md). The
[Assignment 1 setup record](docs/repository_setup.md) and
[report outline](docs/report_outline.md) provide historical context.

For development, use `ruff check .` and `sphinx-build -W docs docs/_build/html`.
The build entry point is `docs/_build/html/index.html`. See the
[CI workflow](.github/workflows/ci.yml) for automated checks.

## Team members - Group 7

- Saviour Kwofie — [redacted]
- Alan Tran — [redacted]
- Mohammad Judeh — [redacted]
- Zhaolin Huang — [redacted]
- Abdullah Almutairi — [redacted]
- Ricky Purani — [redacted]
