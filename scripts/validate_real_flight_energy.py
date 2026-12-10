"""Offline energy-model validation against Rodrigues et al. (2021) CSV logs.

No flight-control commands, SoC ground truth, or RTH safety claims.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import math
import random
import statistics
import zipfile
from pathlib import Path

from risk_rth.energy.multirotor_power import MultirotorPowerModel

DATASET_DOI = "10.1184/R1/12683453"
FIELDS = {"flight", "route", "time", "wind_speed", "battery_voltage", "battery_current", "payload"}


def integrate_wh(times: list[float], powers: list[float]) -> float:
    if len(times) != len(powers) or len(times) < 2:
        raise ValueError("at least two paired samples required")
    if not all(math.isfinite(x) for x in times + powers):
        raise ValueError("nonfinite samples")
    if any(p < 0 for p in powers):
        raise ValueError("negative power")
    intervals = [b - a for a, b in zip(times[:-1], times[1:])]
    if any(dt <= 0 for dt in intervals):
        raise ValueError("timestamps must strictly increase")
    return sum(dt * (a + b) / 7200.0 for dt, a, b in zip(intervals, powers[:-1], powers[1:]))


def summarize_csv(content: str, model: MultirotorPowerModel, max_gap_s: float) -> dict:
    reader = csv.DictReader(io.StringIO(content))
    if not FIELDS.issubset(reader.fieldnames or []):
        raise ValueError(
            "missing required columns: " + ", ".join(sorted(FIELDS - set(reader.fieldnames or [])))
        )
    rows = list(reader)
    if len(rows) < 2:
        raise ValueError("too few samples")
    ids = {row["flight"].strip() for row in rows}
    routes = {row["route"].strip() for row in rows}
    if len(ids) != 1 or "" in ids or len(routes) != 1:
        raise ValueError("expected one flight and one route per CSV")
    route = next(iter(routes))
    if route not in {f"R{i}" for i in range(1, 8)}:
        raise ValueError(f"excluded non-cruise protocol route: {route}")
    times, actual, predicted, airspeeds = [], [], [], []
    payloads = {float(row["payload"]) for row in rows}
    if len(payloads) != 1:
        raise ValueError("inconsistent payload")
    payload_kg = next(iter(payloads)) / 1000.0
    if not math.isfinite(payload_kg) or payload_kg < 0:
        raise ValueError("invalid payload")
    for row in rows:
        t, airspeed, voltage, current = (
            float(row[key])
            for key in ("time", "wind_speed", "battery_voltage", "battery_current")
        )
        if not all(map(math.isfinite, (t, airspeed, voltage, current))):
            raise ValueError("nonfinite telemetry")
        if airspeed < 0 or voltage <= 0 or current < 0:
            raise ValueError("invalid telemetry or unsupported current sign convention")
        times.append(t)
        airspeeds.append(airspeed)
        actual.append(voltage * current)
        predicted.append(
            model.estimate(
                airspeed_m_s=airspeed,
                payload_multiplier=1 + payload_kg / model.mass_kg,
            ).total_w
        )
    if any(b - a > max_gap_s for a, b in zip(times[:-1], times[1:])):
        raise ValueError("timestamp gap exceeds limit")
    measured_wh = integrate_wh(times, actual)
    baseline_wh = integrate_wh(times, predicted)
    if min(measured_wh, baseline_wh) <= 0:
        raise ValueError("nonpositive flight energy")
    return {
        "flight": next(iter(ids)),
        "route": route,
        "samples": len(rows),
        "duration_s": times[-1] - times[0],
        "payload_kg": payload_kg,
        "mean_sensor_airspeed_m_s": statistics.mean(airspeeds),
        "measured_wh": measured_wh,
        "baseline_wh": baseline_wh,
    }


def evaluate(flights: list[dict], seed: int) -> dict:
    if len(flights) < 5:
        raise ValueError("at least five eligible flights required")
    ids = [row["flight"] for row in flights]
    if len(set(ids)) != len(ids):
        raise ValueError("duplicate flight IDs; refusing potential split leakage")
    ordered = sorted(flights, key=lambda row: row["flight"])
    random.Random(seed).shuffle(ordered)
    split = max(1, min(len(ordered) - 1, int(0.8 * len(ordered))))
    train, test = ordered[:split], ordered[split:]
    scale = sum(r["measured_wh"] for r in train) / sum(r["baseline_wh"] for r in train)
    results = [{**r, "calibrated_wh": scale * r["baseline_wh"]} for r in test]

    def metrics(key: str) -> dict:
        errors = [r[key] - r["measured_wh"] for r in results]
        return {
            "mae_wh": statistics.mean(abs(e) for e in errors),
            "rmse_wh": math.sqrt(statistics.mean(e**2 for e in errors)),
            "bias_wh": statistics.mean(errors),
        }

    return {
        "scale_fit_on_training_only": scale,
        "train_flight_ids": [r["flight"] for r in train],
        "test_flight_ids": [r["flight"] for r in test],
        "baseline_metrics": metrics("baseline_wh"),
        "calibrated_metrics": metrics("calibrated_wh"),
        "test_flights": results,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", required=True, type=Path, help="Official flights.zip")
    parser.add_argument(
        "--mass-kg", type=float, required=True, help="Measured unloaded aircraft mass"
    )
    parser.add_argument(
        "--rotor-area-m2", type=float, required=True, help="Total rotor disk area"
    )
    parser.add_argument("--max-gap-s", type=float, default=2.0)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not all(
        math.isfinite(x) and x > 0
        for x in (args.mass_kg, args.rotor_area_m2, args.max_gap_s)
    ):
        parser.error("mass, area and max gap must be finite and positive")
    model = MultirotorPowerModel(args.mass_kg, args.rotor_area_m2)
    flights, exclusions = [], []
    digest = hashlib.sha256()
    with args.archive.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    with zipfile.ZipFile(args.archive) as archive:
        for name in sorted(archive.namelist()):
            if not name.lower().endswith(".csv") or "__MACOSX" in name:
                continue
            try:
                content = archive.read(name).decode("utf-8-sig")
                flights.append(summarize_csv(content, model, args.max_gap_s))
            except (ValueError, KeyError, TypeError) as exc:
                exclusions.append({"file": name, "reason": str(exc)})
    report = {
        "dataset_doi": DATASET_DOI,
        "archive_sha256": digest.hexdigest(),
        "seed": args.seed,
        "mass_kg": args.mass_kg,
        "rotor_area_m2": args.rotor_area_m2,
        "max_gap_s": args.max_gap_s,
        "eligible_flights": len(flights),
        "excluded_files": exclusions,
        "flights": flights,
        "scope": "Offline energy comparison; no operational or RTH safety validation.",
    }
    try:
        report.update(evaluate(flights, args.seed))
    except ValueError as exc:
        report["evaluation_error"] = str(exc)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Report: {args.output}")
    if "evaluation_error" in report:
        raise SystemExit(report["evaluation_error"])


if __name__ == "__main__":
    main()
