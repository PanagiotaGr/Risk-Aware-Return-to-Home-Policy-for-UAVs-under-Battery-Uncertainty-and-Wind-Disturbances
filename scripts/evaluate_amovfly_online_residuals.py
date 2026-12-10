"""Evaluate causal within-flight adaptation of EWMA residual intervals."""

import argparse
import csv
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path

from scripts.evaluate_amovfly_chronological_uncertainty import CUTOFF, METADATA_BLOB
from scripts.evaluate_amovfly_multihorizon import forecasts, segment

HORIZON = 10
MIN_HISTORY = 20
MAX_HISTORY = 30


def bounds(errors):
    ordered = sorted(errors)
    if not ordered or not all(math.isfinite(e) for e in ordered):
        raise ValueError("Invalid residual history")
    return (
        ordered[math.ceil(0.05 * len(ordered)) - 1],
        ordered[math.ceil(0.95 * len(ordered)) - 1],
    )


def interval_sequence(errors, fixed, adaptive):
    """Residuals are revealed after scoring each nonoverlapping target window."""
    history = []
    for error in errors:
        if not math.isfinite(error):
            raise ValueError("Nonfinite residual")
        updated = adaptive and len(history) >= MIN_HISTORY
        lo, hi = bounds(history) if updated else fixed
        yield lo, hi, updated
        history.append(error)
        history = history[-MAX_HISTORY:]


def summarize(errors, fixed, adaptive):
    if not errors:
        raise ValueError("No windows")
    covered = above = below = updates = 0
    width = 0.0
    for error, (lo, hi, updated) in zip(errors, interval_sequence(errors, fixed, adaptive)):
        covered += int(lo <= error <= hi)
        above += int(error > hi)
        below += int(error < lo)
        updates += int(updated)
        width += hi - lo
    return dict(
        n=len(errors),
        covered=covered,
        above=above,
        below=below,
        mean_width_wh=width / len(errors),
        updated_windows=updates,
    )


def evaluate_records(records):
    if len({r["path"] for r in records}) != len(records):
        raise ValueError("Duplicate flight")
    calibration = [e for r in records if r["date"] < CUTOFF for e in r["errors"]]
    fixed = bounds(calibration)
    test = []
    for r in records:
        if r["date"] >= CUTOFF:
            test.append(
                dict(
                    path=r["path"],
                    date=r["date"],
                    fixed=summarize(r["errors"], fixed, False),
                    adaptive=summarize(r["errors"], fixed, True),
                )
            )
    if not test:
        raise ValueError("No later flights")
    overall = {}
    for model in ("fixed", "adaptive"):
        n = sum(r[model]["n"] for r in test)
        covered = sum(r[model]["covered"] for r in test)
        overall[model] = dict(
            n=n,
            covered=covered,
            above=sum(r[model]["above"] for r in test),
            below=sum(r[model]["below"] for r in test),
            coverage=covered / n,
            mean_width_wh=sum(r[model]["n"] * r[model]["mean_width_wh"] for r in test) / n,
            updated_windows=sum(r[model]["updated_windows"] for r in test),
        )
    return {
        "cutoff": CUTOFF,
        "horizon_s": HORIZON,
        "nominal_coverage": 0.9,
        "min_completed_windows": MIN_HISTORY,
        "max_history_windows": MAX_HISTORY,
        "calibration_n": len(calibration),
        "fixed_bounds_wh": list(fixed),
        "test": test,
        "overall": overall,
        "scope": (
            "Exploratory prequential within-flight residual adaptation; "
            "not calibrated operational safety."
        ),
    }


def evaluate(root, manifest):
    metadata = root / "Flight_info.csv"
    raw = metadata.read_bytes()
    blob = hashlib.sha1(f"blob {len(raw)}\0".encode() + raw).hexdigest()
    if blob != METADATA_BLOB:
        raise ValueError("Metadata Git blob mismatch")
    with metadata.open(newline="", encoding="utf-8-sig") as source:
        info = list(csv.DictReader(source))
    records = []
    for row in manifest["records"]:
        if row["status"] != "accepted":
            continue
        path = row["path"]
        matches = [r for r in info if r["FlightName"] == Path(path).stem]
        if len(matches) != 1:
            raise ValueError(f"Ambiguous flight metadata: {path}")
        date = datetime.strptime(matches[0]["Date time"], "%Y/%m/%d %H:%M").date().isoformat()
        t, p = segment(root / path, row)
        errors = [actual - predicted["ewma"] for _, actual, predicted in forecasts(t, p, HORIZON)]
        records.append(dict(path=path, date=date, errors=errors))
    return {
        "source": manifest["source"],
        "source_ref": manifest["source_ref"],
        "metadata_blob_sha": blob,
        **evaluate_records(records),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    print(json.dumps(evaluate(args.dataset_root, manifest), indent=2))
