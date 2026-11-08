"""Verify the separate Assignment 2 offline runtime identity without CARLA."""

import argparse
import hashlib
import json
import re
from pathlib import Path

from autonomy.admission import read_json, source_inventory

ROOT = Path(__file__).resolve().parents[1]
RECORD = Path("docs/evidence/final-submission/admission.json")
BOUND_FILES = (
    "configs/mission_baseline.json",
    "models/cruise_rl_final45_5308.npz",
    "models/light_v1.pt",
    "pyproject.toml",
    "scripts/check_final_submission.py",
    "scripts/run_final_carla.py",
    "scripts/run_submission_tests.py",
    "scripts/run_mapless_drive.py",
    "scripts/run_mapless_stack.py",
)


def runtime_inventory(root):
    hashes = source_inventory(root)
    for name in BOUND_FILES:
        data = (root / name).read_bytes()
        if not name.endswith((".npz", ".pt")):
            data = data.replace(b"\r\n", b"\n")
        hashes[name] = hashlib.sha256(data).hexdigest()
    return hashes


def inventory_digest(hashes):
    data = json.dumps(hashes, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(data).hexdigest()


def verify(root):
    record = read_json(root / RECORD)
    if (
        record["schema_version"] != 1
        or record["profile"] != "final-submission"
        or record["qualification"] != "OFFLINE_IDENTITY_ONLY"
        or record["live_carla"] != "NOT_RUN"
        or record["carla_version_required"] != "0.9.16"
        or not re.fullmatch(r"[0-9a-f]{40}", record["runtime_revision"])
    ):
        raise ValueError("Expected the offline-only final submission profile")
    expected = record["file_sha256"]
    if inventory_digest(expected) != record["inventory_sha256"]:
        raise ValueError("Recorded inventory digest differs from its file hashes")
    actual = runtime_inventory(root)
    drift = sorted(
        name for name in expected.keys() | actual.keys() if expected.get(name) != actual.get(name)
    )
    if drift:
        raise ValueError("Final submission inventory differs: " + ", ".join(drift))
    return {
        "status": "OFFLINE_IDENTITY_PASS",
        "runtime_revision": record["runtime_revision"],
        "inventory_sha256": record["inventory_sha256"],
        "files_verified": len(actual),
        "live_carla": "NOT_RUN",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    try:
        report = verify(ROOT)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
