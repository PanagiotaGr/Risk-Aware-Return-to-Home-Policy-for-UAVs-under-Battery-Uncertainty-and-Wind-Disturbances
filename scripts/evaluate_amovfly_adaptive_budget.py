"""Offline prequential energy-budget decisions from AMOVFLY residuals."""

import argparse
import csv
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path

from scripts.evaluate_amovfly_chronological_uncertainty import CUTOFF, METADATA_BLOB
from scripts.evaluate_amovfly_multihorizon import forecasts, segment

MARGINS = (0.0, 0.025, 0.05, 0.1, 0.15)
MODELS = ("point", "fixed", "adaptive")
TAU = 0.95
MIN_HISTORY = 20
MAX_HISTORY = 30


def probability(errors, margin):
    return sum(e <= margin for e in errors) / len(errors)


def empty():
    return dict(
        n=0, brier=0.0, triggers=0, continue_with_shortfall=0, trigger_with_sufficient_energy=0
    )


def update(counts, p, sufficient):
    trigger = p < TAU
    counts["n"] += 1
    counts["brier"] += (p - int(sufficient)) ** 2
    counts["triggers"] += int(trigger)
    counts["continue_with_shortfall"] += int(not trigger and not sufficient)
    counts["trigger_with_sufficient_energy"] += int(trigger and sufficient)


def evaluate_records(records):
    if len({r["path"] for r in records}) != len(records):
        raise ValueError("Duplicate flight")
    cal = [e for r in records if r["date"] < CUTOFF for e in r["errors"]]
    if not cal or not all(math.isfinite(e) for r in records for e in r["errors"]):
        raise ValueError("Invalid residuals")
    by_margin = [dict(margin_wh=m, **{k: empty() for k in MODELS}) for m in MARGINS]
    for row in records:
        if row["date"] < CUTOFF:
            continue
        history = []
        for error in row["errors"]:
            local = history if len(history) >= MIN_HISTORY else cal
            for entry in by_margin:
                margin = entry["margin_wh"]
                sufficient = error <= margin
                probs = {
                    "point": 1.0,
                    "fixed": probability(cal, margin),
                    "adaptive": probability(local, margin),
                }
                for name, p in probs.items():
                    update(entry[name], p, sufficient)
            history.append(error)
            history = history[-MAX_HISTORY:]
    overall = {}
    for model in MODELS:
        counts = {key: sum(r[model][key] for r in by_margin) for key in empty()}
        if not counts["n"]:
            raise ValueError("No test windows")
        counts["brier"] /= counts["n"]
        overall[model] = counts
        for row in by_margin:
            row[model]["brier"] /= row[model]["n"]
    return {
        "cutoff": CUTOFF,
        "horizon_s": 10,
        "calibration_n": len(cal),
        "test_windows": by_margin[0]["point"]["n"],
        "tau": TAU,
        "min_completed_windows": MIN_HISTORY,
        "max_history_windows": MAX_HISTORY,
        "overall": overall,
        "by_margin": by_margin,
        "scope": (
            "Exploratory prequential energy-budget decision replay; "
            "not actual RTH outcomes or validated safe-return probabilities."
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
        errors = [actual - pred["ewma"] for _, actual, pred in forecasts(t, p, 10)]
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
