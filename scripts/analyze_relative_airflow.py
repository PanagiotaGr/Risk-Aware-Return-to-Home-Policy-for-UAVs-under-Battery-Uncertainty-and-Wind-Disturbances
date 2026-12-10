"""Offline relative-airflow persistence errors; not ambient wind estimation."""

import argparse
import csv
import io
import json
import zipfile
from collections import defaultdict
from pathlib import Path

import numpy as np


def run(archive, metrics, output):
    with metrics.open(newline="", encoding="utf-8") as source:
        flights = {int(r["flight"]): r for r in csv.DictReader(source)}
    groups = defaultdict(list)
    with zipfile.ZipFile(archive) as z, z.open("flights.csv") as f:
        for r in csv.DictReader(io.TextIOWrapper(f, encoding="utf-8-sig")):
            fid = int(r["flight"])
            if fid in flights:
                groups[fid].append([float(r[k]) for k in ("time", "position_z", "wind_speed")])
    errors = []
    for fid, meta in sorted(flights.items()):
        a = np.array(groups[fid])
        if not np.isfinite(a).all() or np.any(np.diff(a[:, 0]) <= 0):
            raise ValueError(f"Invalid telemetry: {fid}")
        z0 = np.median(a[a[:, 0] <= a[0, 0] + 5, 1])
        ix = np.flatnonzero(a[:, 1] - z0 >= 10)
        t, _, speed = a[ix[0] : ix[-1] + 1].T
        if np.max(np.diff(t)) > 2 or np.any(speed < 0):
            raise ValueError(f"Invalid selected segment: {fid}")
        grid = t[0] + 5 * np.arange(int((t[-1] - t[0]) // 5) + 1)
        v = np.interp(grid, t, speed)
        for e in np.diff(v):
            errors.append((fid, meta["date"], meta["split"], float(e)))
    train = np.array([e for _, _, split, e in errors if split == "train"])
    lo, hi = np.quantile(train, [0.05, 0.95], method="inverted_cdf")

    def summary(split, date=None):
        rs = [r for r in errors if r[2] == split and (date is None or r[1] == date)]
        e = np.array([r[3] for r in rs])
        return {
            "flights": len({r[0] for r in rs}),
            "intervals": len(e),
            "mae_m_s": float(np.mean(abs(e))),
            "rmse_m_s": float(np.sqrt(np.mean(e**2))),
            "bias_m_s": float(np.mean(e)),
            "covered": int(np.sum((e >= lo) & (e <= hi))),
            "coverage": float(np.mean((e >= lo) & (e <= hi))),
        }

    report = {
        "dataset_doi": "10.1184/R1/12683453",
        "horizon_s": 5,
        "lower_error_m_s": float(lo),
        "upper_error_m_s": float(hi),
        "train": summary("train"),
        "test": summary("test"),
        "by_test_date": [
            {"date": date, **summary("test", date)}
            for date in sorted({r[1] for r in errors if r[2] == "test"})
        ],
        "scope": "Relative-airflow magnitude persistence, not ambient wind or RTH safety.",
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("metrics", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(run(args.archive, args.metrics, args.output), indent=2))
