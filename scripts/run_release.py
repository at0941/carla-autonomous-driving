"""Canonical offline release workflow. Never starts CARLA or grants live admission."""

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", nargs="?", default="demo",
                        choices=("demo", "parking", "lidar", "wayfinder", "weather",
                                 "faults", "service", "hud", "observe", "navigation"))
    parser.add_argument("--output", type=Path, default=ROOT / "runs/release")
    parser.add_argument("--endpoint", default="http://127.0.0.1:8000/detect")
    parser.add_argument("--execute", action="store_true", help="live modes only: connect to an already running server")
    parser.add_argument("--hud", action="store_true", help="observe only: optional diagnostics")
    parser.add_argument("--target", action="store_true", help="observe only: parked stationary sensor target")
    parser.add_argument("--host", default="127.0.0.1")
    args = parser.parse_args(argv)
    if args.execute and args.mode not in ("observe", "navigation"):
        parser.error("--execute is only supported by observe/navigation modes")
    if args.target and args.mode != "observe":
        parser.error("--target is only supported by parked observe mode")
    config = json.loads((ROOT / "configs/release_demo.json").read_text())
    if config["live_motion_admission"] != "NOT_GRANTED_BY_THIS_CONFIGURATION":
        parser.error("Release workflow cannot grant live motion admission")
    output = args.output.resolve()
    if output.exists():
        parser.error("Choose a new output directory to preserve previous evidence")
    if args.mode == "navigation":
        if args.hud:
            parser.error("Navigation mode does not supply the unadmitted live HUD workload")
        if not args.execute:
            from planning.baseline_mission import load_frozen_mission
            mission = load_frozen_mission(ROOT / config["baseline"])
            output.mkdir(parents=True)
            (output / "preflight.json").write_text(json.dumps(dict(
                status="NAVIGATION_PREFLIGHT_ONLY", motion_authorized=False,
                scope="existing frozen navigation component; no obstacle perception",
                mission=mission.config), indent=2) + "\n")
            return 0
        return subprocess.call([sys.executable, str(ROOT / "scripts/run_scenario.py"),
            "--runs", "1", "--host", args.host, "--output", str(output)], cwd=ROOT)
    if args.mode == "observe":
        command = [sys.executable, "-m", "carla_adapter.release_runner", "--output", str(output),
                   "--host", args.host]
        if args.execute:
            command.append("--execute")
        if args.hud:
            command.append("--hud")
        if args.target:
            command.append("--target")
        return subprocess.call(command, cwd=ROOT)
    if args.mode in ("demo", "hud"):
        observers = []
        hud_records = []
        optional_errors = []
        if args.mode == "hud":
            try:
                import cv2

                from autonomy.paths import model_path
                from perception.lane_inference import LaneSegmenter
                from perception.recorded_detector import verify_local_asset
                from segmentation.segmentation import SemanticSegmenter
                from visualisation.release_observer import ReleaseHudObserver
                def sink(image, record):
                    hud_records.append(record)
                    if record["frame_id"] % 10 == 0:
                        cv2.imwrite(str(output / f"hud-{record['frame_id']:04d}.png"),
                                    cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
                for asset in json.loads((ROOT / config["models"]).read_text())["assets"]:
                    if asset["name"] in ("lane", "segmentation"):
                        verify_local_asset(model_path(asset["name"]), asset["sha256"])
                observers.append(ReleaseHudObserver(
                    LaneSegmenter(model_path("lane"), device=config["diagnostic_device"]),
                    SemanticSegmenter(str(model_path("segmentation")), device=config["diagnostic_device"]),
                    map_cte=lambda frame: frame.ego.state.y_m, sink=sink,
                    period_ticks=config["diagnostic_cadence_ticks"]))
            except Exception as error:
                optional_errors.append(f"{type(error).__name__}: {error}")

        from sim_harness.release_demo import run_demo
        summary = run_demo(output, observers=observers)
        if args.mode == "hud":
            (output / "hud.json").write_text(json.dumps(dict(
                records=hud_records, startup_errors=optional_errors,
                status="AVAILABLE" if hud_records else "UNAVAILABLE_SAFE_BASELINE_CONTINUES",
                scope="synthetic images; no lane accuracy or live workload claim"), indent=2) + "\n")
        from autonomy.admission import source_inventory
        manifest = dict(profile=config, source_hashes=source_inventory(ROOT),
                        git_commit=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                        git_status=subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT, text=True))
        (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        print(json.dumps({k: v for k, v in summary.items() if k != "rows"}, indent=2))
        return 0 if summary["passed"] else 1
    output.mkdir(parents=True)
    commands = {
        "parking": ["run_p1_acceptance.py", "--output", str(output), "--plots"],
        "lidar": ["replay_lidar_obstacles.py", "--output", str(output / "summary.json")],
        "wayfinder": ["wayfinder_replay.py", "--origin", "baseline_start",
                      "--destination", "baseline_goal", "--output", str(output), "--frames", "4"],
        "weather": ["prepare_weather_matrix.py", "--output", str(output / "matrix")],
        "faults": ["run_all_flags_faults.py", "--check-fixtures", "--output", str(output / "faults")],
        "service": ["smoke_inference_service.py", "--endpoint", args.endpoint,
                    "--model-version", json.loads((ROOT / "configs/reproduction.json").read_text())["assets"][0]["sha256"],
                    "--output", str(output / "summary.json")],
    }
    command = commands[args.mode]
    (output / "invocation.json").write_text(json.dumps(dict(profile=config, mode=args.mode,
                                                          command=command), indent=2) + "\n")
    return subprocess.call([sys.executable, str(ROOT / "scripts" / command[0]), *command[1:]], cwd=ROOT)


if __name__ == "__main__":
    raise SystemExit(main())
