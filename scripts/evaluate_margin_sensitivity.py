"""Sensitivity of the research-only empirical energy margin."""

import argparse
import json
from pathlib import Path

from scripts.evaluate_joint_empirical_margin import REFERENCE_WH, load_scenarios, trial

MULTIPLIERS = (0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 2)


def sweep(windows, errors, base_margin_wh):
    results = []
    for multiplier in MULTIPLIERS:
        margin = multiplier * base_margin_wh
        result = dict(
            multiplier=multiplier,
            margin_wh=margin,
            n=0,
            returned_with_reserve=0,
            reserve_violation=0,
            depleted=0,
            timeout=0,
            mean_outbound_m=0,
        )
        for wind in windows:
            for orientation in (1, -1):
                for initial in (10, 14, 18):
                    for error in errors:
                        reason, distance = trial(
                            wind,
                            orientation,
                            initial,
                            error * REFERENCE_WH,
                            margin,
                            "wind_empirical_margin",
                        )
                        result["n"] += 1
                        result[reason] += 1
                        result["mean_outbound_m"] += distance
        if not result["n"]:
            raise ValueError("No paired scenarios")
        result["mean_outbound_m"] /= result["n"]
        results.append(result)
    return results


def evaluate(root, manifest, download=False):
    errors, margin, windows = load_scenarios(root, manifest, download)
    base = margin * REFERENCE_WH
    return dict(
        train_n=len(errors["train"]),
        test_n=len(errors["test"]),
        base_margin_wh=base,
        results=sweep(windows, errors["test"], base),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw/amovfly_battery"))
    parser.add_argument(
        "--manifest",
        type=Path,
        default=Path("evidence/real_flight/amovfly/battery_indicator.json"),
    )
    parser.add_argument("--output", type=Path, default=Path("results/margin_sensitivity.json"))
    parser.add_argument("--download", action="store_true")
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    report = evaluate(args.data_dir, manifest, args.download)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
