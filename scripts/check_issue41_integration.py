"""Run offline issue #41 contracts; never enables live actuation or changes G1."""

import argparse
import hashlib
import json
from pathlib import Path

from sim_harness.issue41_contracts import run_checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New JSON report path")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    report = run_checks()
    report["source_sha256"] = {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
        for package in ("autonomy", "planning", "obstacle_perception", "navigation_control", "sim_harness", "geometry", "perception")
        for path in sorted((root / "src" / package).rglob("*.py"))
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write("\n")
    print(f"{report['status']}: {len(report['cases'])} cases; {args.output}")
    return 0 if report["status"] == "OFFLINE_CONTRACT_PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
