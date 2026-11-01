"""Score pristine held-out lane labels using existing dataset/metric contracts.

Binary marking quality does not certify lane-centre selection or divider
agreement. Display/video recordings cannot supply pristine ground truth.
"""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from PIL import Image

from evaluation.dataset import confusion, local_file, metrics, read_dataset, sha256


def evaluate(folder, segmenter):
    _, rows = read_dataset(folder)
    rows = [row for row in rows if row["split"] == "test"]
    if not rows:
        raise ValueError("No pristine held-out test scenes")
    totals = np.zeros(4, dtype=np.int64)
    scenes = defaultdict(lambda: np.zeros(4, dtype=np.int64))
    records = []
    for row in rows:
        with Image.open(local_file(folder, row["rgb"])) as image:
            prediction = segmenter.predict(np.asarray(image).copy())
        with Image.open(local_file(folder, row["lane"])) as image:
            counts = confusion(prediction, np.asarray(image))
        totals += counts
        scenes[row["run_id"]] += counts
        records.append(dict(sample_id=row["sample_id"], run_id=row["run_id"], **metrics(counts)))
    return dict(
        status="SCORED_NOT_LANE_CENTRE_ACCEPTANCE",
        evaluated_split="test",
        dataset_manifest_sha256=sha256(folder / "manifest.json"),
        samples=len(rows),
        aggregate=metrics(totals),
        scenes={key: metrics(value) for key, value in scenes.items()},
        records=records,
        limitations=[
            "Adjacent frames are correlated within scenes.",
            "Binary marking quality does not establish correct lane/divider selection.",
            "Recorded curves and target-induced S5 stops remain separate acceptance.",
        ],
    )


def main():
    from perception.lane_inference import LaneSegmenter
    from perception.recorded_detector import verify_local_asset

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", required=True, type=Path)
    parser.add_argument("--weights", required=True, type=Path)
    parser.add_argument("--weights-sha256", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    weights = verify_local_asset(args.weights, args.weights_sha256)
    report = evaluate(args.dataset, LaneSegmenter(weights))
    report["weights_sha256"] = args.weights_sha256
    with args.output.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
