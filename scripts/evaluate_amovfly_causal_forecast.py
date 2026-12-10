"""Evaluate causal persistence forecasts on screened AMOVFLY segments."""

import argparse
import bisect
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

HORIZON = 10.0


def forecast_errors(t, p):
    if len(t) != len(p) or len(t) < 2:
        raise ValueError("Invalid time/power arrays")
    if not all(math.isfinite(v) for v in [*t, *p]):
        raise ValueError("Nonfinite time/power")
    if any(b <= a for a, b in zip(t, t[1:])):
        raise ValueError("Time must strictly increase")
    cumulative = [0.0]
    for i in range(1, len(t)):
        area = (t[i] - t[i - 1]) * (p[i] + p[i - 1]) / 7200
        cumulative.append(cumulative[-1] + area)

    def integral(x):
        if not t[0] <= x <= t[-1]:
            raise ValueError("Integration outside observations")
        lo = min(bisect.bisect_right(t, x) - 1, len(t) - 2)
        hi = lo + 1
        dt = x - t[lo]
        v = p[lo] + (p[hi] - p[lo]) * dt / (t[hi] - t[lo])
        return cumulative[lo] + dt * (p[lo] + v) / 7200

    next_time = t[0] + HORIZON
    instant = []
    trailing = []
    for i, current in enumerate(t):
        if current < next_time or current + HORIZON > t[-1]:
            continue
        actual = integral(current + HORIZON) - cumulative[i]
        last = p[i] * HORIZON / 3600
        history = cumulative[i] - integral(current - HORIZON)
        instant.append(last - actual)
        trailing.append(history - actual)
        next_time = current + HORIZON
    return instant, trailing


def segment(path, expected):
    raw = path.read_bytes()
    blob = hashlib.sha1(f"blob {len(raw)}\0".encode() + raw).hexdigest()
    if blob != expected["blob_sha"]:
        raise ValueError(f"Git blob mismatch: {path}")
    with path.open(newline="", encoding="utf-8-sig") as source:
        rows = list(csv.DictReader(source))
    t = [float(r["time"]) for r in rows]
    z = [float(r["gps_z"] or "nan") for r in rows]
    baseline = statistics.median(v for s, v in zip(t, z) if s <= t[0] + 5 and math.isfinite(v))
    selected = [i for i, v in enumerate(z) if v - baseline >= 10]
    lo, hi = selected[0], selected[-1] + 1
    if hi - lo != expected["segment_rows"]:
        raise ValueError("Selected segment differs from screening manifest")
    p = [float(r["battery_voltage"]) * float(r["battery_current"]) for r in rows[lo:hi]]
    return t[lo:hi], p


def metrics(errors):
    n = len(errors)
    return {
        "n": n,
        "mae_wh": sum(abs(e) for e in errors) / n,
        "rmse_wh": math.sqrt(sum(e * e for e in errors) / n),
        "bias_wh": sum(errors) / n,
    }


def evaluate(root, manifest):
    instant = []
    trailing = []
    records = []
    for row in manifest["records"]:
        if row["status"] != "accepted":
            continue
        a, b = forecast_errors(*segment(root / row["path"], row))
        instant.extend(a)
        trailing.extend(b)
        records.append(
            dict(
                path=row["path"],
                blob_sha=row["blob_sha"],
                n=len(a),
                instant_mae_wh=metrics(a)["mae_wh"],
                trailing_mae_wh=metrics(b)["mae_wh"],
            )
        )
    return {
        "records": records,
        "overall": {"instant": metrics(instant), "trailing": metrics(trailing)},
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    print(json.dumps(evaluate(args.dataset_root, manifest), indent=2))
