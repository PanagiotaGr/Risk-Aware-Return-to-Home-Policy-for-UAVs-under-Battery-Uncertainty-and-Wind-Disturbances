"""Offline date-held-out energy validation for CMU dataset 12683453."""

import argparse
import csv
import hashlib
import io
import json
import math
import zipfile
from collections import defaultdict
from pathlib import Path

import numpy as np


def integrate(t, power):
    return float(np.sum(np.diff(t) * (power[1:] + power[:-1]) / 7200))


def metrics(rows, key):
    errors = np.array([r[key] - r["measured_wh"] for r in rows])
    return {
        "mae_wh": float(np.mean(abs(errors))),
        "rmse_wh": float(np.sqrt(np.mean(errors**2))),
        "bias_wh": float(np.mean(errors)),
        "n": len(errors),
    }


def run(archive, output):
    output.mkdir(parents=True, exist_ok=True)
    groups = defaultdict(list)
    with zipfile.ZipFile(archive) as z, z.open("flights.csv") as f:
        for row in csv.DictReader(io.TextIOWrapper(f, encoding="utf-8-sig")):
            groups[int(row["flight"])].append(row)
    flights, excluded = [], []
    mass = 3.68
    area = math.pi * (13 * 0.0254) ** 2  # Four assumed 13-inch rotors.
    for fid, rows in sorted(groups.items()):
        r = rows[0]
        if r["route"] not in {f"R{i}" for i in range(1, 8)}:
            excluded.append({"flight": fid, "reason": "ground/hover protocol"})
            continue
        keys = ["time", "wind_speed", "battery_voltage", "battery_current", "position_z"]
        a = np.array([[float(x[k]) for k in keys] for x in rows])
        if not np.isfinite(a).all() or np.any(np.diff(a[:, 0]) <= 0):
            excluded.append({"flight": fid, "reason": "invalid or unordered data"})
            continue
        z0 = np.median(a[a[:, 0] <= a[0, 0] + 5, 4])
        ix = np.flatnonzero(a[:, 4] - z0 >= 10)
        if len(ix) < 2:
            excluded.append({"flight": fid, "reason": "no eligible altitude segment"})
            continue
        t, v, voltage, current, _ = a[ix[0] : ix[-1] + 1].T
        dt = np.diff(t)
        if np.max(dt) > 2 or np.any(voltage <= 0) or np.any(v < 0):
            excluded.append({"flight": fid, "reason": "gap or invalid voltage/airspeed"})
            continue
        payload = float(r["payload"]) / 1000
        # Algebraic equivalent of MultirotorPowerModel.estimate, climb rate=0.
        induced = ((mass + payload) * 9.80665) ** 1.5 / math.sqrt(2 * 1.225 * area) / 0.85
        power = induced + 35 * (1 + 0.015 * v**2) + 0.5 * 1.225 * 0.08 * 0.12 * v**3 + 12
        measured = integrate(t, voltage * np.maximum(current, 0))
        if measured <= 0:
            excluded.append({"flight": fid, "reason": "nonpositive measured energy"})
            continue
        flights.append(
            dict(
                flight=fid,
                date=r["date"],
                route=r["route"],
                payload_kg=payload,
                samples=len(t),
                duration_s=float(t[-1] - t[0]),
                mean_airspeed_m_s=float(v.mean()),
                negative_current_samples=int(np.sum(current < 0)),
                signed_wh=integrate(t, voltage * current),
                measured_wh=measured,
                baseline_wh=integrate(t, power),
            )
        )
    dates = sorted({r["date"] for r in flights})
    if len(dates) < 5:
        raise ValueError("at least five eligible dates are required")
    train = [r for r in flights if r["date"] in dates[:-4]]
    test = [r for r in flights if r["date"] in dates[-4:]]
    scale = sum(r["measured_wh"] for r in train) / sum(r["baseline_wh"] for r in train)
    for r in flights:
        r["split"] = "train" if r["date"] in dates[:-4] else "test"
        r["calibrated_wh"] = scale * r["baseline_wh"]
    residual = np.array([r["measured_wh"] - r["calibrated_wh"] for r in train])
    digest = hashlib.sha256()
    with archive.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    report = dict(
        dataset_doi="10.1184/R1/12683453",
        archive_sha256=digest.hexdigest(),
        records=len(groups),
        samples=sum(map(len, groups.values())),
        eligible=len(flights),
        excluded=excluded,
        train_dates=dates[:-4],
        test_dates=dates[-4:],
        train_n=len(train),
        test_n=len(test),
        mass_kg=mass,
        assumed_rotor_diameter_in=13,
        area_m2=area,
        scale=scale,
        train_residual_std_wh=float(np.std(residual, ddof=1)),
        baseline=metrics(test, "baseline_wh"),
        calibrated=metrics(test, "calibrated_wh"),
        measured_total_wh=sum(r["measured_wh"] for r in flights),
        negative_current_samples=sum(r["negative_current_samples"] for r in flights),
        clipping_delta_wh=sum(r["measured_wh"] - r["signed_wh"] for r in flights),
        scope="Offline segment-energy comparison, not RTH probability validation.",
    )
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    with (output / "flight_metrics.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(flights[0]))
        writer.writeheader()
        writer.writerows(flights)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(run(args.archive, args.output), indent=2))
