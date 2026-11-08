"""Capture one final-submission CARLA attempt in a fresh evidence directory."""

import argparse
import hashlib
import json
import platform
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path

from check_final_submission import ROOT, runtime_inventory, verify

CASES = {
    "basic": ("stack", "--scenario mission --acceptance S0 --admission B --max-s 180"),
    "pedestrian": ("stack", "--scenario crossing_pedestrian --admission B"),
    "traffic-light": (
        "stack",
        "--scenario mission --acceptance S3 --admission B --speed 3 "
        "--semantic off --mission-actor crossing_pedestrian --actor-param brake_at_m=70 "
        "--lights scripted --red-junctions 468 --light-classifier models/light_v1.pt --light-scale 2.2",
    ),
    "overtake": ("stack", "--scenario mission --acceptance S4 --admission B --overtake"),
    "parking": ("drive", "--scenario parallel_park --park-gap-m 10"),
    "rl": (
        "stack",
        "--scenario mission --admission B --speed 4 --cruise-policy models/cruise_rl_final45_5308.npz",
    ),
    "turn": ("drive", "--scenario turn_left --approach-m 30 --exit-m 20"),
}
CASES["rain"] = ("stack", CASES["traffic-light"][1])


def save(path, document):
    path.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES)
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    identity = verify(ROOT)
    rev = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    if subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT, text=True):
        parser.error("Use a clean checkout and an ignored runs/ or external output path.")

    kind, options = CASES[args.case]
    map_name = "Town03" if args.case == "turn" else "Town10HD_Opt"
    weather = "moderate_rain" if args.case == "rain" else "clear_noon"
    output = args.output.resolve()
    drive_dir = output / "drive"
    argv = [
        "scripts/run_mapless_" + kind + ".py",
        *options.split(),
        "--map",
        map_name,
        "--weather",
        weather,
        "--seed",
        "5308",
        "--suite",
        "configs/sensor_suites/mapless_v2.json",
        "--host",
        args.host,
        "--port",
        str(args.port),
        "--output",
        str(drive_dir),
        "--snapshot-every",
        "0",
        "--record-frames",
        "none",
    ]
    hashes = runtime_inventory(ROOT)
    models = {}
    missing = []
    for flag in ("--light-classifier", "--cruise-policy"):
        if flag in argv:
            name = argv[argv.index(flag) + 1]
            path = ROOT / name
            if path.is_file():
                models[name] = hashlib.sha256(path.read_bytes()).hexdigest()
            else:
                missing.append(name)
    config_paths = ["configs/sensor_suites/mapless_v2.json"]
    if "mission" in argv or args.case == "parking":
        config_paths.append("configs/missions/a1_test01.json")
    if "mission" in argv:
        scenario = argv[argv.index("--acceptance") + 1] if "--acceptance" in argv else "S0"
        config_paths.append(f"configs/scenarios/{scenario}.yaml")
    output.mkdir(parents=True, exist_ok=False)
    manifest = {
        "case": args.case,
        "attempt_started_utc": datetime.now(UTC).isoformat(),
        "revision": rev,
        "identity": identity,
        "python_version": platform.python_version(),
        "argv": ["python", *argv],
        "map": map_name,
        "weather": weather,
        "seed": 5308,
        "config_sha256_lf": {name: hashes[name] for name in config_paths},
        "model_sha256": models,
        "missing_models": missing,
        "carla_required": "0.9.16",
    }
    save(output / "manifest.json", manifest)
    if missing:
        save(output / "result.json", {"status": "BLOCKED_MISSING_MODEL", "missing": missing})
        return 2
    try:
        import carla

        client = carla.Client(args.host, args.port)
        client.set_timeout(10)
        manifest["carla_client"] = client.get_client_version()
        manifest["carla_server"] = client.get_server_version()
        save(output / "manifest.json", manifest)
        if manifest["carla_client"] != "0.9.16" or manifest["carla_server"] != "0.9.16":
            raise ValueError("CARLA 0.9.16 client and server are required")
    except (ImportError, RuntimeError, ValueError) as error:
        save(output / "result.json", {"status": "BLOCKED_CARLA_PREFLIGHT", "error": str(error)})
        return 2
    with (output / "console.log").open("x", encoding="utf-8") as log:
        proc = subprocess.run(
            [sys.executable, *argv], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT
        )
    report_path = drive_dir / "drive_report.json"
    report = json.loads(report_path.read_text(encoding="utf-8")) if report_path.is_file() else {}
    result = {
        "status": report.get("status", "NO_REPORT"),
        "runner_exit": proc.returncode,
        "settings_restored": report.get("settings_restored"),
        "error": report.get("error"),
    }
    save(output / "result.json", result)
    print(json.dumps(result))
    return (
        0
        if proc.returncode == 0
        and result["status"] == "MEASURED_PASS"
        and result["settings_restored"]
        else 1
    )


if __name__ == "__main__":
    raise SystemExit(main())
