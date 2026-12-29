"""Fly a scenario x policy x seed grid in Gazebo and summarise the outcomes.

Source the ROS 2 workspace first. Every row comes from one simulated flight;
a flight without a summary is reported as RUN_FAILED and never dropped.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
from collections import defaultdict
from pathlib import Path


def fly(scenario: str, policy: str, seed: int, options: argparse.Namespace) -> dict:
    """Run one flight and return its summary."""
    directory = options.output / scenario / f"{policy}_seed{seed}"
    directory.mkdir(parents=True, exist_ok=True)
    summary_path = directory / "summary.json"
    if options.resume and summary_path.is_file():
        return json.loads(summary_path.read_text())
    summary_path.unlink(missing_ok=True)
    environment = {**os.environ, "GZ_PARTITION": f"rth_{os.getpid()}_{scenario}_{policy}_{seed}"}
    command = [
        "ros2",
        "launch",
        "uav_gazebo",
        "rth.launch.py",
        f"scenario:={scenario}",
        f"policy:={policy}",
        f"seed:={seed}",
        f"rtf:={options.rtf}",
        f"output_dir:={directory.resolve()}",
    ]
    with (directory / "launch.log").open("w") as log:
        try:
            subprocess.run(
                command, stdout=log, stderr=log, env=environment, timeout=options.timeout
            )
        except subprocess.TimeoutExpired:
            pass
    if summary_path.is_file():
        return json.loads(summary_path.read_text())
    return {"scenario": scenario, "policy": policy, "seed": seed, "outcome": "RUN_FAILED"}


def aggregate(flights: list[dict]) -> list[dict]:
    """Group flights by scenario and policy."""
    groups = defaultdict(list)
    for flight in flights:
        groups[(flight["scenario"], flight["policy"])].append(flight)
    rows = []
    for (scenario, policy), items in groups.items():
        outcomes = defaultdict(int)
        for item in items:
            outcomes[item["outcome"]] += 1
        flown = [item for item in items if item["outcome"] != "RUN_FAILED"]

        def mean(key: str, source: list[dict] = flown) -> float | None:
            values = [item[key] for item in source if item.get(key) is not None]
            return round(sum(values) / len(values), 4) if values else None

        rows.append(
            {
                "scenario": scenario,
                "policy": policy,
                "flights": len(items),
                "safe_landings": sum(bool(item.get("safe_landing")) for item in items),
                "missions_completed": sum(
                    bool(item.get("mission_completed") and item.get("safe_landing"))
                    for item in items
                ),
                "battery_depleted": outcomes["BATTERY_DEPLETED"],
                "outcomes": dict(outcomes),
                "mean_mission_progress": mean("mission_progress"),
                "mean_final_soc": mean("final_true_soc"),
                "mean_max_distance_m": mean("max_distance_m"),
            }
        )
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenarios", nargs="+", default=["nominal", "headwind_return"])
    parser.add_argument("--policies", nargs="+", default=["risk_aware", "fixed_battery"])
    parser.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3])
    parser.add_argument("--rtf", type=float, default=5.0, help="target real-time factor")
    parser.add_argument("--timeout", type=float, default=400.0, help="wall seconds per flight")
    parser.add_argument("--output", type=Path, default=Path("results/gazebo/experiments"))
    parser.add_argument("--resume", action="store_true", help="keep flights already recorded")
    options = parser.parse_args()

    flights = []
    for scenario in options.scenarios:
        for seed in options.seeds:
            for policy in options.policies:
                flight = fly(scenario, policy, seed, options)
                flights.append(flight)
                print(
                    f"{scenario:16s} {policy:21s} seed={seed:<3d} {flight['outcome']:18s} "
                    f"soc={flight.get('final_true_soc')}",
                    flush=True,
                )

    rows = aggregate(flights)
    options.output.mkdir(parents=True, exist_ok=True)
    report = {"simulator": "gazebo", "rtf": options.rtf, "summary": rows, "flights": flights}
    (options.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    with (options.output / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"\n{'scenario':16s} {'policy':21s} safe  depleted  completed  progress")
    for row in rows:
        print(
            f"{row['scenario']:16s} {row['policy']:21s} "
            f"{row['safe_landings']}/{row['flights']}   {row['battery_depleted']:<8d}  "
            f"{row['missions_completed']:<9d}  {row['mean_mission_progress']}"
        )


if __name__ == "__main__":
    main()
