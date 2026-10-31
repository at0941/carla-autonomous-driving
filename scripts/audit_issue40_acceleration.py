"""Audit measured speed/throttle traces; finite differences are not peak bounds."""

import argparse
import csv
import hashlib
import io
import json
import math
import tarfile
import zipfile
from pathlib import Path


def analyse_csv(payload, origin):
    rows = list(csv.DictReader(io.StringIO(payload.decode("utf-8-sig"))))
    if not rows or "speed_mps" not in rows[0]:
        return None
    timekey = next((k for k in ("sim_time_s", "simulation_time_s", "time_s") if k in rows[0]), None)
    if timekey is None:
        return None
    previous = {}
    maximum = None
    intervals = 0
    excluded = 0
    for row in rows:
        key = tuple(row.get(k, "") for k in ("trial", "episode_id", "run_id"))
        try:
            now, speed = float(row[timekey]), float(row["speed_mps"])
        except (ValueError, TypeError):
            excluded += 1
            continue
        if not math.isfinite(now) or not math.isfinite(speed):
            excluded += 1
            continue
        old = previous.get(key)
        previous[key] = (now, speed, row)
        if old is None:
            continue
        dt = now - old[0]
        if not dt > 0:
            excluded += 1
            continue
        acceleration = (speed - old[1]) / dt
        intervals += 1
        if maximum is None or acceleration > maximum["interval_mean_acceleration_mps2"]:
            maximum = dict(
                interval_mean_acceleration_mps2=acceleration,
                dt_s=dt,
                start_time_s=old[0],
                end_time_s=now,
                start_speed_mps=old[1],
                end_speed_mps=speed,
                preceding_throttle=old[2].get("throttle"),
                preceding_brake=old[2].get("brake"),
                target=row.get(
                    "target_speed_mps", row.get("target_mps", row.get("controller_target_mps"))
                ),
                group=list(key),
            )
    return dict(
        path=origin,
        sha256=hashlib.sha256(payload).hexdigest(),
        rows=len(rows),
        intervals=intervals,
        excluded_or_discontinuous=excluded,
        maximum=maximum,
        exact_resume_envelope_validated=False,
        instantaneous_upper_bound_established=False,
    )


def audit(root, extra_roots=()):
    root = Path(root)
    records = []
    for path in sorted((root / "docs/evidence").rglob("*.csv")):
        record = analyse_csv(path.read_bytes(), path.relative_to(root).as_posix())
        if record:
            records.append(record)
    for extra in extra_roots:
        extra = Path(extra)
        if not extra.is_dir():
            continue
        for path in sorted(extra.rglob("*.csv")):
            record = analyse_csv(path.read_bytes(), str(path))
            if record:
                records.append(record)
    archives = []
    for path in sorted((root / "docs/evidence").rglob("*")):
        if not path.is_file():
            continue
        if path.suffix == ".zip":
            with zipfile.ZipFile(path) as archive:
                for n in archive.namelist():
                    if n.endswith(".csv"):
                        record = analyse_csv(
                            archive.read(n), path.relative_to(root).as_posix() + "!" + n
                        )
                        if record:
                            records.append(record)
            archives.append(path.relative_to(root).as_posix())
        elif path.name.endswith((".tar.xz", ".tar.gz")):
            with tarfile.open(path) as archive:
                for member in archive:
                    if member.isfile() and member.name.endswith(".csv"):
                        record = analyse_csv(
                            archive.extractfile(member).read(),
                            path.relative_to(root).as_posix() + "!" + member.name,
                        )
                        if record:
                            records.append(record)
            archives.append(path.relative_to(root).as_posix())
    # Synthetic P1 fixtures are retained in the inventory but never promoted to
    # measured CARLA acceleration. Scope/command compatibility must be reviewed.
    return dict(
        records=records,
        archives_scanned=archives,
        status="NO_VALIDATED_EXACT_RESUME_PHYSICAL_UPPER_BOUND",
        physical_acceleration_bound_mps2=None,
        carla_connected=False,
        finite_difference_is_interval_average_not_instantaneous_peak=True,
        production_actuation="SpeedPID pedal effort + target governor; no measured plant-gain/overshoot enforcement",
        calibration_needed_for_positive_acceleration_binding=True,
        calibration_can_start_now=False,
        reason="Regional positive-clear prerequisite remains unestablished",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--extra-root", type=Path, action="append", default=[])
    args = parser.parse_args()
    result = audit(args.root, args.extra_root)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(result["status"], len(result["records"]), "speed-trace CSV sources")
    for r in result["records"]:
        if "BL-E-0" in r["path"]:
            print(r["path"], r["maximum"])
