"""Offline multi-horizon causal power persistence on screened real flights."""

import argparse
import bisect
import csv
import hashlib
import json
import math
import statistics
from pathlib import Path

HORIZONS = (5, 10, 20, 30)
HISTORY = 10.0
HALF_LIFE = 5.0
MODELS = ("instant", "trailing", "ewma")


def forecasts(t, p, horizon):
    if len(t) != len(p) or len(t) < 2 or horizon <= 0:
        raise ValueError("Invalid input")
    if not all(math.isfinite(v) for v in [*t, *p]):
        raise ValueError("Nonfinite input")
    if any(b <= a for a, b in zip(t, t[1:])):
        raise ValueError("Time must strictly increase")
    cumulative = [0.0]
    ema = [p[0]]
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        cumulative.append(cumulative[-1] + dt * (p[i] + p[i - 1]) / 7200)
        alpha = 1 - math.exp(-math.log(2) * dt / HALF_LIFE)
        ema.append(ema[-1] + alpha * (p[i] - ema[-1]))

    def integral(x):
        lo = min(bisect.bisect_right(t, x) - 1, len(t) - 2)
        hi = lo + 1
        dt = x - t[lo]
        v = p[lo] + (p[hi] - p[lo]) * dt / (t[hi] - t[lo])
        return cumulative[lo] + dt * (p[lo] + v) / 7200

    next_time = t[0] + HISTORY
    for i, current in enumerate(t):
        if current < next_time or current + horizon > t[-1]:
            continue
        actual = integral(current + horizon) - cumulative[i]
        trailing = (cumulative[i] - integral(current - HISTORY)) * horizon / HISTORY
        yield current, actual, {
            "instant": p[i] * horizon / 3600,
            "trailing": trailing,
            "ewma": ema[i] * horizon / 3600,
        }
        next_time = current + horizon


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
        raise ValueError("Segment length mismatch")
    p = [float(r["battery_voltage"]) * float(r["battery_current"]) for r in rows[lo:hi]]
    t = t[lo:hi]
    energy = sum((b - a) * (u + v) / 7200 for a, b, u, v in zip(t, t[1:], p, p[1:]))
    if not math.isclose(energy, expected["energy_wh"], rel_tol=1e-8, abs_tol=1e-8):
        raise ValueError("Energy differs from screening manifest")
    return t, p


def metrics(errors):
    n = len(errors)
    return {
        "n": n,
        "mae_wh": sum(abs(e) for e in errors) / n,
        "rmse_wh": math.sqrt(sum(e * e for e in errors) / n),
        "bias_wh": sum(errors) / n,
    }


def evaluate(root, manifest):
    errors = {h: {k: [] for k in MODELS} for h in HORIZONS}
    selected = [r for r in manifest["records"] if r["status"] == "accepted"]
    for row in selected:
        t, p = segment(root / row["path"], row)
        for h in HORIZONS:
            for _, actual, estimates in forecasts(t, p, h):
                for k, estimate in estimates.items():
                    errors[h][k].append(estimate - actual)
    return {
        "source": manifest["source"],
        "source_ref": manifest["source_ref"],
        "history_s": HISTORY,
        "ewma_half_life_s": HALF_LIFE,
        "selected_segments": len(selected),
        "overall": [
            dict(horizon_s=h, **{k: metrics(errors[h][k]) for k in MODELS}) for h in HORIZONS
        ],
        "scope": (
            "Exploratory multi-horizon causal power persistence benchmark; "
            "not frozen CMU model transfer or RTH safety validation."
        ),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    print(json.dumps(evaluate(args.dataset_root, manifest), indent=2))
