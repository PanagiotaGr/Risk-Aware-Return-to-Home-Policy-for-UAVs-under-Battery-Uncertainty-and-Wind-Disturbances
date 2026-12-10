"""Screen three pinned AMOVFLY flight files without modifying or repairing telemetry."""

import argparse
import csv
import json
import math
import statistics
from pathlib import Path

FIELDS = ("time", "gps_z", "battery_voltage", "battery_current", "wind_speed", "battery_remain")


def screen(path):
    with path.open(newline="", encoding="utf-8-sig") as source:
        rows = [
            {key: float(row[key]) if row[key].strip() else math.nan for key in FIELDS}
            for row in csv.DictReader(source)
        ]
    initial = [
        r["gps_z"]
        for r in rows
        if r["time"] <= rows[0]["time"] + 5 and math.isfinite(r["gps_z"])
    ]
    baseline = statistics.median(initial)
    eligible = [i for i, r in enumerate(rows) if r["gps_z"] - baseline >= 10]
    result = {
        "rows": len(rows),
        "baseline_altitude_m": baseline,
        "max_relative_altitude_m": max(
            r["gps_z"] - baseline for r in rows if math.isfinite(r["gps_z"])
        ),
    }
    if not eligible:
        return dict(result, status="no eligible segment")
    segment = rows[eligible[0] : eligible[-1] + 1]
    steps = [b["time"] - a["time"] for a, b in zip(segment, segment[1:])]
    duration = segment[-1]["time"] - segment[0]["time"]
    invalid = sum(
        not all(math.isfinite(r[k]) for k in FIELDS[:4]) or r["battery_voltage"] <= 0
        for r in segment
    )
    negative = sum(r["battery_current"] < 0 for r in segment)
    missing = sum(not math.isfinite(r["wind_speed"]) or r["wind_speed"] < 0 for r in segment)
    duplicate = sum(dt == 0 for dt in steps)
    reversed_steps = sum(dt < 0 for dt in steps)
    gap = max(steps, default=0.0)
    accepted = (
        invalid + negative + missing + duplicate + reversed_steps == 0
        and gap <= 2
        and duration > 0
    )
    result.update(
        segment_rows=len(segment),
        duration_s=duration,
        max_gap_s=gap,
        duplicate_steps=duplicate,
        reversed_steps=reversed_steps,
        invalid_rows=invalid,
        negative_current_rows=negative,
        invalid_airflow_rows=missing,
        status="accepted" if accepted else "rejected",
    )
    if accepted:
        energy = charge = airflow = 0.0
        for a, b, dt in zip(segment, segment[1:], steps):
            p1 = a["battery_voltage"] * a["battery_current"]
            p2 = b["battery_voltage"] * b["battery_current"]
            energy += dt * (p1 + p2) / 7200
            charge += dt * (a["battery_current"] + b["battery_current"]) / 7200
            airflow += dt * (a["wind_speed"] + b["wind_speed"]) / 2
        result.update(
            energy_wh=energy,
            charge_ah=charge,
            mean_power_w=energy * 3600 / duration,
            mean_relative_airflow_m_s=airflow / duration,
            reported_battery_start=segment[0]["battery_remain"],
            reported_battery_end=segment[-1]["battery_remain"],
        )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    results = []
    for record in manifest["records"]:
        path = record["path"]
        results.append(dict(path=path, **screen(args.dataset_root / path)))
    print(json.dumps(results, indent=2, allow_nan=False))
