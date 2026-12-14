"""Causal 30-second prediction of the logged battery indicator, not true SoC."""

import argparse
import bisect
import json
import math
import statistics
from pathlib import Path

from scripts.evaluate_amovfly_battery_indicator import (
    FIELDS,
    REF,
    read_pinned,
    summarize,
)

HORIZON = 30
WARMUP = 10
HALF_LIFE = 5
MODES = ("persistence", "current", "smoothed")


def clip(value):
    return min(1.0, max(0.0, value))


def predict(indicator, current, smooth_indicator, smooth_current, slope):
    scale = slope * HORIZON / 3600
    return dict(
        persistence=indicator,
        current=clip(indicator - scale * current),
        smoothed=clip(smooth_indicator - scale * smooth_current),
    )


def forecast(rows, slope):
    # Reuse the validated retrospective segment selection; no future samples in predictions.
    summarize(rows)
    ground = statistics.median(row[4] for row in rows if row[0] <= rows[0][0] + 5)
    eligible = [i for i, row in enumerate(rows) if row[4] - ground >= 5]
    a = rows[eligible[0] : eligible[-1] + 1]
    times = [r[0] for r in a]
    si, ss = a[0][2], a[0][3]
    next_time = times[0] + WARMUP
    errors = {mode: [] for mode in MODES}
    for i, (t, _, current, indicator, _) in enumerate(a[1:], 1):
        alpha = 1 - math.exp(-math.log(2) * (t - times[i - 1]) / HALF_LIFE)
        si += alpha * (current - si)
        ss += alpha * (indicator - ss)
        if t < next_time or t + HORIZON > times[-1]:
            continue
        estimates = predict(indicator, current, ss, si, slope)
        # Interpolation uses future samples only for scoring the forecast.
        j = bisect.bisect_left(times, t + HORIZON)
        x, y = a[j - 1], a[j]
        truth = x[3] + (y[3] - x[3]) * (t + HORIZON - x[0]) / (y[0] - x[0])
        for mode in MODES:
            errors[mode].append(estimates[mode] - truth)
        next_time = t + HORIZON
    if not errors["persistence"]:
        raise ValueError("No complete forecast windows")
    return errors


def metrics(errors):
    return {
        mode: dict(mae=statistics.mean(map(abs, values)), bias=statistics.mean(values))
        for mode, values in errors.items()
    }


def evaluate(root, manifest, download=False):
    if manifest["source_ref"] != REF:
        raise ValueError("Unexpected data revision")
    slope = float(manifest["fit_fraction_per_ah"])
    if not math.isfinite(slope) or slope <= 0:
        raise ValueError("Invalid training slope")
    per, pooled = [], {mode: [] for mode in MODES}
    for flight in manifest["flights"]:
        if flight["split"] != "test":
            continue
        path = flight["path"]
        data = read_pinned(root, path, flight["sha"], download)
        rows = [tuple(float(r[k]) for k in FIELDS) for r in data]
        errors = forecast(rows, slope)
        per.append(dict(path=path, n=len(errors["persistence"]), metrics=metrics(errors)))
        for mode in MODES:
            pooled[mode].extend(errors[mode])
    return dict(
        horizon_s=HORIZON,
        warmup_s=WARMUP,
        half_life_s=HALF_LIFE,
        slope_fraction_per_ah=slope,
        per=per,
        overall=metrics(pooled),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw/amovfly_battery"))
    parser.add_argument(
        "--manifest",
        type=Path,
        default=Path("evidence/real_flight/amovfly/battery_indicator.json"),
    )
    parser.add_argument("--output", type=Path, default=Path("results/battery_forecast.json"))
    parser.add_argument("--download", action="store_true")
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    report = evaluate(args.data_dir, manifest, args.download)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
