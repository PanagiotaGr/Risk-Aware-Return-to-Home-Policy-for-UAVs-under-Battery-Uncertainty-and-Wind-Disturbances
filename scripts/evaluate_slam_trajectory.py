"""Evaluate synchronized reference/SLAM pose pairs using a held-out time interval."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from risk_rth.estimation.pose_alignment import fit_alignment, heldout_metrics


def evaluate(path: Path, fit_count: int) -> dict:
    """Input rows must already be independently synchronized and extrinsic-corrected."""
    raw = path.read_bytes()
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if fit_count < 3 or len(rows) - fit_count < 3:
        raise ValueError("at least three fit and three held-out pose pairs required")
    columns = ("t_s", "slam_x", "slam_y", "slam_z", "ref_x", "ref_y", "ref_z")
    data = np.array([[float(row[key]) for key in columns] for row in rows])
    if not np.all(np.isfinite(data)) or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("pose pairs must be finite and strictly time-ordered")
    source, reference = data[:, 1:4], data[:, 4:7]
    alignment = fit_alignment(source[:fit_count], reference[:fit_count])
    metrics = heldout_metrics(alignment, source[fit_count:], reference[fit_count:])
    return {
        "scope": "translation accuracy of supplied synchronized pose pairs; not flight safety",
        "source_sha256": hashlib.sha256(raw).hexdigest(),
        "fit_count": fit_count,
        "heldout_count": len(rows) - fit_count,
        "fit_end_s": float(data[fit_count - 1, 0]),
        "heldout_start_s": float(data[fit_count, 0]),
        "fit_rmse_m": alignment.fit_rmse_m,
        "rotation": alignment.rotation.tolist(),
        "translation": alignment.translation.tolist(),
        **metrics,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pairs", type=Path)
    parser.add_argument("--fit-count", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = evaluate(args.pairs, args.fit_count)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
