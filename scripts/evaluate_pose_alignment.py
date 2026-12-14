"""Evaluate explicitly synchronized, same-physical-point trajectory pairs."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from risk_rth.estimation.pose_alignment import fit_alignment, heldout_metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=Path, required=True)
    parser.add_argument("--fit-count", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    raw = args.pairs.read_bytes()
    data = json.loads(raw)
    if not data.get("same_physical_point_confirmed") or not data.get("common_clock_confirmed"):
        raise ValueError("Document and confirm clock synchronization and sensor extrinsics first")
    source = np.asarray(data["slam_xyz_m"], dtype=float)
    truth = np.asarray(data["reference_xyz_m"], dtype=float)
    stamps = np.asarray(data["timestamps_s"], dtype=float)
    if (
        stamps.ndim != 1
        or len(stamps) != len(source)
        or not np.all(np.isfinite(stamps))
        or np.any(np.diff(stamps) <= 0)
        or len(source) != len(truth)
        or not 3 <= args.fit_count <= len(source) - 3
    ):
        raise ValueError("Need ordered unique synchronized samples and disjoint fit/holdout")
    n = args.fit_count
    alignment = fit_alignment(source[:n], truth[:n])
    report = {
        "input_sha256": hashlib.sha256(raw).hexdigest(),
        "fit_count": n,
        "heldout_count": len(source) - n,
        "rotation": alignment.rotation.tolist(),
        "translation_m": alignment.translation.tolist(),
        "fit_rmse_m": alignment.fit_rmse_m,
        "heldout": heldout_metrics(alignment, source[n:], truth[n:]),
        "scope": "Offline translation-only evaluation; not a flight-control calibration",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
