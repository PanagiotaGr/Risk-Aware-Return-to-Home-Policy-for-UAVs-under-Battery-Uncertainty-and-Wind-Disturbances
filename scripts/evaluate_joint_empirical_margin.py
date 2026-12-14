"""Research-only cross-platform stress replay; not a calibrated flight risk model."""

import argparse
import bisect
import json
import math
from pathlib import Path

from scripts.evaluate_amovfly_battery_forecast import forecast
from scripts.evaluate_amovfly_battery_indicator import FIELDS, REF, read_pinned
from scripts.replay_measured_wind import FILES, load_trace, power

MODES = ("threshold", "wind_point", "wind_empirical_margin")
REFERENCE_WH = 18.0
RESERVE_WH = 1.0


def empirical_margin(errors):
    if not errors or not all(math.isfinite(e) for e in errors):
        raise ValueError("Invalid error sample")
    return max(0.0, sorted(errors)[math.ceil(0.95 * len(errors)) - 1])


def trial(wind, orientation, initial, bias, margin, mode):
    if len(wind) != 120 or orientation not in (1, -1) or mode not in MODES:
        raise ValueError("Invalid scenario")
    if initial <= 0 or margin < 0:
        raise ValueError("Invalid energy or margin")
    pos, peak, remain, turn = 0, 0, initial, False
    reason = "timeout"
    for speed in wind:
        w = orientation * speed
        observed = remain + bias
        if not turn:
            next_leg = power(abs(8 - w)) + (pos + 1) * power(abs(8 + w))
            required = next_leg / 3600 + RESERVE_WH
            if mode == "threshold":
                stop = observed <= 0.3 * (initial + bias)
            else:
                buffer = margin if mode == "wind_empirical_margin" else 0
                stop = observed - buffer < required
            turn = pos >= 60 or stop
        if turn and pos == 0:
            reason = "returned_with_reserve" if remain >= RESERVE_WH else "reserve_violation"
            break
        direction = -1 if turn else 1
        energy = power(abs(8 - direction * w)) / 3600
        if remain < energy:
            reason = "depleted"
            break
        remain -= energy
        pos += direction
        peak = max(pos, peak)
        if turn and pos == 0:
            reason = "returned_with_reserve" if remain >= RESERVE_WH else "reserve_violation"
            break
    return reason, peak * 8


def load_scenarios(root, manifest, download=False):
    if manifest["source_ref"] != REF:
        raise ValueError("Unexpected data revision")
    errors = {"train": [], "test": []}
    for flight in manifest["flights"]:
        data = read_pinned(root, flight["path"], flight["sha"], download)
        rows = [tuple(float(r[k]) for k in FIELDS) for r in data]
        residuals = forecast(rows, manifest["fit_fraction_per_ah"])["smoothed"]
        errors[flight["split"]].extend(residuals)
    margin = empirical_margin(errors["train"])
    windows = []
    for name, sha in FILES.items():
        relative = f"wind/{name}"
        read_pinned(root, relative, sha, download)
        _, times, speeds = load_trace(root / relative, sha)
        for start in range(0, math.floor(times[-1]) - 119, 120):
            windows.append([speeds[bisect.bisect_right(times, start + s) - 1] for s in range(120)])
    return errors, margin, windows


def evaluate(root, manifest, download=False):
    errors, margin, windows = load_scenarios(root, manifest, download)
    overall = {
        mode: dict(
            n=0,
            returned_with_reserve=0,
            reserve_violation=0,
            depleted=0,
            timeout=0,
            mean_outbound_m=0,
        )
        for mode in MODES
    }
    for wind in windows:
        for orientation in (1, -1):
            for initial in (10, 14, 18):
                for error in errors["test"]:
                    for mode in MODES:
                        reason, distance = trial(
                            wind,
                            orientation,
                            initial,
                            error * REFERENCE_WH,
                            margin * REFERENCE_WH,
                            mode,
                        )
                        result = overall[mode]
                        result["n"] += 1
                        result[reason] += 1
                        result["mean_outbound_m"] += distance
    for result in overall.values():
        result["mean_outbound_m"] /= result["n"]
    return dict(
        train_n=len(errors["train"]),
        test_n=len(errors["test"]),
        margin_fraction=margin,
        margin_wh=margin * REFERENCE_WH,
        windows=len(windows),
        overall=overall,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw/amovfly_battery"))
    parser.add_argument(
        "--manifest",
        type=Path,
        default=Path("evidence/real_flight/amovfly/battery_indicator.json"),
    )
    parser.add_argument("--output", type=Path, default=Path("results/joint_empirical.json"))
    parser.add_argument("--download", action="store_true")
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    report = evaluate(args.data_dir, manifest, args.download)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
