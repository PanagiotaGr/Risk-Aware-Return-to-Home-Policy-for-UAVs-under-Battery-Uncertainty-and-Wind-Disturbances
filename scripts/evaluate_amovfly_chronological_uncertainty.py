"""Chronological evaluation of additive EWMA energy forecast residual quantiles."""

import argparse
import csv
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path

from scripts.evaluate_amovfly_multihorizon import forecasts, segment

CUTOFF = "2024-11-22"
HORIZON = 10
METADATA_BLOB = "489a8166e7f375d96a971951478e03e15c7d7844"


def evaluate_residuals(records):
    calibration = [r for r in records if r["date"] < CUTOFF]
    test = [r for r in records if r["date"] >= CUTOFF]
    if not calibration or not test:
        raise ValueError("Both chronological partitions are required")
    if len({r["path"] for r in records}) != len(records):
        raise ValueError("Duplicate flight")
    errors = sorted(e for r in calibration for e in r["errors"])
    if not errors or not all(math.isfinite(e) for r in records for e in r["errors"]):
        raise ValueError("Invalid residuals")
    lo = errors[math.ceil(0.05 * len(errors)) - 1]
    hi = errors[math.ceil(0.95 * len(errors)) - 1]

    def summary(r):
        return dict(path=r["path"], date=r["date"], platform=r["platform"], n=len(r["errors"]))

    test_rows = []
    for r in test:
        values = r["errors"]
        test_rows.append(
            dict(
                **summary(r),
                covered=sum(lo <= e <= hi for e in values),
                above=sum(e > hi for e in values),
                below=sum(e < lo for e in values),
            )
        )
    n = sum(r["n"] for r in test_rows)
    if not n:
        raise ValueError("No test windows")
    covered = sum(r["covered"] for r in test_rows)
    return {
        "cutoff": CUTOFF,
        "horizon_s": HORIZON,
        "history_s": 10,
        "ewma_half_life_s": 5,
        "nominal_coverage": 0.9,
        "calibration_flights": [summary(r) for r in calibration],
        "calibration_n": len(errors),
        "lower_error_wh": lo,
        "upper_error_wh": hi,
        "test_flights": test_rows,
        "test_n": n,
        "covered": covered,
        "above": sum(r["above"] for r in test_rows),
        "below": sum(r["below"] for r in test_rows),
        "coverage": covered / n,
        "scope": (
            "Exploratory chronological transfer of additive EWMA forecast residual "
            "quantiles; not RTH safety calibration."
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
        meta = matches[0]
        date = datetime.strptime(meta["Date time"], "%Y/%m/%d %H:%M").date().isoformat()
        t, p = segment(root / path, row)
        errors = [actual - predicted["ewma"] for _, actual, predicted in forecasts(t, p, HORIZON)]
        records.append(dict(path=path, date=date, platform=meta["Uav"], errors=errors))
    return {
        "source": manifest["source"],
        "source_ref": manifest["source_ref"],
        "metadata_blob_sha": blob,
        **evaluate_residuals(records),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    print(json.dumps(evaluate(args.dataset_root, manifest), indent=2))
