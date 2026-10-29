"""Offline residual/encoding/FOV audit. Never connects to CARLA or admits a bound."""

import argparse
import hashlib
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

from autonomy.interfaces import CameraCalibration
from carla_adapter.conversions import decode_depth
from geometry.camera import ego_point_to_pixel, pixel_ray


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def residual_stats(rows):
    """Keep signed errors, maxima and every outlier; no clipping or pass tuning."""
    if not rows:
        return dict(count=0)
    errors = np.array([r["error_m"] for r in rows])
    absolute = np.abs(errors)
    return dict(
        count=len(rows),
        reference_range_m=[
            min(r["reference_m"] for r in rows),
            max(r["reference_m"] for r in rows),
        ],
        absolute_quantiles_m={
            str(q): float(np.quantile(absolute, q)) for q in (0.5, 0.95, 0.99, 1.0)
        },
        signed_range_m=[float(errors.min()), float(errors.max())],
        worst=max(rows, key=lambda r: abs(r["error_m"])),
    )


def encoding_check():
    step = 1000.0 / (2**24 - 1)
    codes = np.arange(1, math.floor(25 / step) + 1, dtype=np.uint32)
    bgra = np.zeros((1, len(codes), 4), np.uint8)
    bgra[0, :, 2], bgra[0, :, 1], bgra[0, :, 0] = codes % 256, (codes // 256) % 256, codes // 65536
    expected = codes.astype(np.float64) * step
    actual = decode_depth(bgra.tobytes(), len(codes), 1)[0]
    return dict(
        checked_codes=len(codes),
        code_spacing_m=step,
        max_float32_decode_error_m=float(np.max(abs(actual - expected))),
        conditional_one_code_plus_float32_m=step + float(np.spacing(np.float32(25))) / 2,
        conclusion="Encoding spacing/decoder rounding only; NOT a render-to-collision, projection or visibility bound",
        specification="https://raw.githubusercontent.com/carla-simulator/carla/0.9.16/Docs/ref_sensors.md#depth-camera",
    )


def visibility(report):
    c = CameraCalibration(**report["calibration"])
    front = report["front_from_rear_m"]
    matrix = np.asarray(c.camera_to_ego)
    # Production rig: 640x360; check against its intrinsics before interpreting border.
    if (c.cx_px, c.cy_px) != (320.0, 180.0):
        raise ValueError("Audit requires the recorded 640x360 rig")
    direction = matrix[:3, :3] @ pixel_ray(c.cx_px, 359, c)
    t = (front - matrix[0, 3]) / direction[0]
    border = matrix[:3, 3] + t * direction
    uv = ego_point_to_pixel((front, 0, 0), c)
    return dict(
        front_from_rear_m=front,
        camera_x_from_rear_m=float(matrix[0, 3]),
        bumper_ahead_of_camera_m=float(front - matrix[0, 3]),
        lower_image_border_height_at_bumper_ego_m=float(border[2]),
        bumper_plane_ego_z_zero_pixel=uv,
        full_height_bumper_volume_observable=(
            False if uv is None or not (0 <= uv[0] < 640 and 0 <= uv[1] < 360) else None
        ),
        conclusion="Required bumper-region portions below the border are outside FOV; depth calibration cannot restore visibility",
    )


def audit(root, raw_roots, live_report):
    roots = [Path(root) / "docs/evidence", *map(Path, raw_roots)]
    evidence, seen_files, seen_rows, groups, all_rows = [], set(), set(), defaultdict(list), []
    raw_arrays = dict(checked=0, failures=[], finite_pixels=0, supported_pixels=0)
    for base in roots:
        if not base.exists():
            evidence.append(dict(path=str(base), missing=True))
            continue
        candidates = (
            set(base.rglob("*depth*calibrat*.json"))
            | set(base.rglob("*depth*analysis*.json"))
            | set(base.rglob("samples.jsonl"))
        )
        for path in sorted(candidates):
            sha = digest(path)
            entry = dict(path=str(path), sha256=sha, duplicate=sha in seen_files)
            evidence.append(entry)
            if sha in seen_files:
                continue
            seen_files.add(sha)
            documents = (
                [json.loads(x) for x in path.read_text().splitlines() if x.strip()]
                if path.suffix == ".jsonl"
                else [json.loads(path.read_text())]
            )
            for doc_index, d in enumerate(documents):
                refs = (
                    d.get("rows", []) if path.suffix == ".json" else d.get("surface_references", [])
                )
                if path.suffix == ".jsonl" and "depth" in d:
                    array_path = path.parent / d["depth"]
                    if not array_path.is_file():
                        raw_arrays["failures"].append(dict(path=str(array_path), reason="missing"))
                    elif digest(array_path) != d["sha256"]["depth"]:
                        raw_arrays["failures"].append(
                            dict(path=str(array_path), reason="hash_mismatch")
                        )
                    else:
                        array = np.load(array_path, allow_pickle=False)
                        raw_arrays["checked"] += 1
                        raw_arrays["finite_pixels"] += int(np.isfinite(array).sum())
                        raw_arrays["supported_pixels"] += int(
                            (np.isfinite(array) & (array > 0) & (array <= 25)).sum()
                        )
                        for ref in refs:
                            value = ref.get("raw_depth_m")
                            if value is not None and not np.isclose(
                                array[ref["v"], ref["u"]], value, rtol=0, atol=0, equal_nan=True
                            ):
                                raw_arrays["failures"].append(
                                    dict(
                                        path=str(array_path),
                                        reason="saved_pixel_disagrees_with_reference_row",
                                    )
                                )
                for i, r in enumerate(refs):
                    key = json.dumps(r, sort_keys=True)
                    if key in seen_rows:
                        continue
                    seen_rows.add(key)
                    reference = r.get("reference") or {}
                    observed, expected = r.get("raw_depth_m"), reference.get("axial_m")
                    if (
                        observed is None
                        or expected is None
                        or not all(math.isfinite(v) for v in (observed, expected))
                    ):
                        all_rows.append(
                            dict(
                                source=str(path), document=doc_index, row=i, valid=False, original=r
                            )
                        )
                        continue
                    kind = (
                        "target_bounding_box"
                        if reference.get("semantic") == "TARGET_BOUNDING_BOX"
                        else "world_ray"
                    )
                    row = dict(
                        source=str(path),
                        document=doc_index,
                        row=i,
                        valid=True,
                        kind=kind,
                        frame_id=r.get("frame_id", d.get("frame_id")),
                        reference_m=expected,
                        observed_m=observed,
                        error_m=observed - expected,
                        pixel=[r["u"], r["v"]],
                        semantic=reference.get("semantic"),
                        original=r,
                    )
                    all_rows.append(row)
                    if 0 < expected <= 25:
                        groups[kind].append(row)
    summary = {kind: residual_stats(rows) for kind, rows in groups.items()}
    for kind, rows in groups.items():
        summary[kind]["production_depth_eligible"] = residual_stats(
            [r for r in rows if 0 < r["observed_m"] < 25]
        )
        summary[kind]["noneligible_observed_depth_count"] = sum(
            not 0 < r["observed_m"] < 25 for r in rows
        )
        summary[kind]["reference_semantics"] = {
            str(k): sum(r["semantic"] == k for r in rows) for k in {r["semantic"] for r in rows}
        }
        summary[kind]["range_bin_counts"] = {
            f"{lo}-{hi}": sum(lo < r["reference_m"] <= hi for r in rows)
            for lo, hi in [(0, 1), (1, 5), (5, 10), (10, 15), (15, 20), (20, 25)]
        }
        summary[kind]["image_thirds"] = {
            f"{x},{y}": sum(
                min(2, int(r["pixel"][0] * 3 / 640)) == x
                and min(2, int(r["pixel"][1] * 3 / 360)) == y
                for r in rows
            )
            for x in range(3)
            for y in range(3)
        }
    report = json.loads(Path(live_report).read_text())
    return dict(
        status="NO_DENSE_CLEARANCE_BOUND_ESTABLISHED",
        sources=evidence,
        unique_measurement_rows=len(all_rows),
        residuals_0_to_25_m=summary,
        raw_array_verification=raw_arrays,
        encoding=encoding_check(),
        live_report_source=dict(path=str(live_report), sha256=digest(live_report)),
        visibility=visibility(report),
        rows=all_rows,
        limitations=[
            "Sparse ray references and target AABB references are different truth definitions",
            "Target AABB surface is not the exact rendered surface at each pixel",
            "Dense depth arrays do not provide dense independent physical residuals",
            "No observed maximum or quantile is promoted to an unvalidated universal bound",
            "Near-bumper full-height volume is outside the current rig FOV",
        ],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-root", action="append", type=Path)
    parser.add_argument("--live-report", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    result = audit(root, args.raw_root or [root / "runs"], args.live_report)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({k: v for k, v in result.items() if k not in ("rows", "sources")}, indent=2))


if __name__ == "__main__":
    main()
