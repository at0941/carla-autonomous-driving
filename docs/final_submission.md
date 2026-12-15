# Assignment 2 final submission candidate

**Full live qualification blocked by timing.** A fresh CARLA 0.9.16
DX12 Epic server recovered the Town03 turn and red-light behavior in
clear and moderate rain. The clear and rain showcases still exceed the
50 ms step deadline allowance, and the threaded S0 profile is over
budget. The geometric S0 profile and the 0.5 s pedestrian dropout profile
passed their measured gates. The earlier 2 s outage remains a fault-gate
failure. See the [evidence index](evidence/final-submission/README.md) for
the exact scope and recorded failures. The
[historical G1 admission](gates/G1-admission.json) belongs to the frozen
baseline checkout at `4c11849`. The scripts in `scripts/presentation_demo/`
are presentation helpers with older machine-specific inputs.

## First run

Allow about 15 minutes after installing CARLA and obtaining the Python wheels.
The initial package downloads and map load may take longer. From a fresh
checkout of the submission branch, use Python 3.12. Substitute your
submission repository URL for `SUBMISSION_REPOSITORY_URL` in the clone
command.

```bash
git clone --branch integration/pr-128-mapless-autonomy SUBMISSION_REPOSITORY_URL assignment2
cd assignment2
python -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[test,docs,carla]'
python scripts/check_final_submission.py
```

On Windows, activate with `./.venv/Scripts/Activate.ps1`. If the CARLA client
wheel is supplied locally, install `.[test,docs]` and then the matching
CARLA 0.9.16 wheel instead. The Windows setup helper operates on the current
checkout. Legacy LFS weights require `git lfs pull` for the older demos
that use them. The geometric main run has no external checkpoint.

Start a fresh CARLA 0.9.16 server for this run. Set the RPC host and port
to match your installation. The commands below show a same-host default.
In WSL, substitute the Windows host address and the configured RPC port.
Use normal rendering with `-dx12 -quality-level=Epic -nosound`.
The successful local profile used RPC port 3000. Low-quality launches
failed to qualify the same light scenario and crashed during Town03 loading. Keep this server isolated because
the harness changes weather and can freeze or script lights.

```bash
python scripts/run_mapless_stack.py --host 127.0.0.1 --port 2000 --map Town10HD_Opt --scenario mission --acceptance S0 --admission B --max-s 180 --output runs/final-main
```

The separately measured geometric timing profile adds `--semantic off`
to that command. This disables shadow semantic diagnostics. The default
threaded profile remains over budget.

## Validation and demos

The capture wrapper runs the same harness, records argv, versions, input
hashes, seed and weather before starting, and retains the console, result,
and generated drive report and log. Use a new output directory every time.
A nonzero result includes blocked preflight and non-passing measured outcomes.

```bash
python scripts/run_final_carla.py basic --host 127.0.0.1 --port 2000 --output runs/final-basic
python scripts/run_final_carla.py pedestrian --host 127.0.0.1 --port 2000 --output runs/final-pedestrian
python scripts/run_final_carla.py traffic-light --host 127.0.0.1 --port 2000 --output runs/final-lights
python scripts/run_final_carla.py overtake --host 127.0.0.1 --port 2000 --output runs/final-overtake
python scripts/run_final_carla.py parking --host 127.0.0.1 --port 2000 --output runs/final-parking
python scripts/run_final_carla.py rl --host 127.0.0.1 --port 2000 --output runs/final-rl
python scripts/run_final_carla.py rain --host 127.0.0.1 --port 2000 --output runs/final-rain
python scripts/run_final_carla.py turn --host 127.0.0.1 --port 2000 --output runs/final-turn
```

Parking uses the standalone drive harness. RL uses the committed
`models/cruise_rl_final45_5308.npz`, with its hash in the admission record.
The traffic-light and rain cases use the tracked `models/light_v1.pt`.
Its raw SHA-256 and embedded training metadata are in the
[admission record](evidence/final-submission/admission.json).
CPU loading and inference passed offline. The completed clear and rain
showcase runs passed the red-light gate on DX12 Epic and remained over
budget. Release occurred via the existing none timer while the governing
light was green.
The optional learned road segmenter is outside this submission profile.
The rain preset exercises camera conditions with unchanged grip.

## Offline checks

```bash
python -m compileall -q src
ruff check .
python scripts/run_submission_tests.py --collect-only -q
python scripts/run_submission_tests.py -q
python scripts/check_simulator_boundary.py --smoke
sphinx-build -W docs docs/_build/html
```

The current suite excludes one live-CARLA test and ten named historical
assertions listed in `scripts/run_submission_tests.py`. Those assertions
remain unchanged. Run the four affected test files and
`python scripts/check_g1_admission.py` from an editable install in the
matching historical checkout for frozen replay. The optional training test
uses `python -m pip install -e '.[test,rl-training]'`.
