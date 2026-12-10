"""Summarize measured battery discharge on previously selected flight segments."""

import argparse
import csv
import hashlib
import io
import json
import zipfile
from collections import defaultdict
from pathlib import Path

import numpy as np


def run(archive, metrics, output):
    with metrics.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    meta = {int(r["flight"]): r for r in rows}
    if len(meta) != len(rows):
        raise ValueError("Duplicate flight IDs")
    groups = defaultdict(list)
    with zipfile.ZipFile(archive) as z, z.open("flights.csv") as f:
        for r in csv.DictReader(io.TextIOWrapper(f, encoding="utf-8-sig")):
            fid = int(r["flight"])
            if fid in meta:
                keys = ("time", "position_z", "battery_voltage", "battery_current")
                groups[fid].append([float(r[k]) for k in keys])
    records = []
    for fid, group in sorted(groups.items()):
        t, z, v, i = np.array(group).T
        if not np.isfinite([t, z, v, i]).all() or np.any(np.diff(t) <= 0):
            raise ValueError(f"Invalid telemetry: {fid}")
        ix = np.flatnonzero(z - np.median(z[t <= t[0] + 5]) >= 10)
        t, v, i = (a[ix[0] : ix[-1] + 1] for a in (t, v, i))
        if np.max(np.diff(t)) > 2 or np.any(v <= 0) or np.any(i < 0):
            raise ValueError(f"Invalid selected battery segment: {fid}")
        dt = np.diff(t)
        charge = float(np.sum(dt * (i[1:] + i[:-1]) / 7200))
        p = v * i
        energy = float(np.sum(dt * (p[1:] + p[:-1]) / 7200))
        m = meta[fid]
        if not np.isclose(energy, float(m["measured_wh"]), rtol=1e-8, atol=1e-8):
            raise ValueError(f"Energy disagrees with prior evidence: {fid}")
        records.append(
            dict(
                flight=int(fid),
                date=m["date"],
                split=m["split"],
                charge_ah=charge,
                energy_wh=energy,
                mean_power_w=3600 * energy / (t[-1] - t[0]),
                start_voltage_v=float(np.median(v[t <= t[0] + 5])),
                end_voltage_v=float(np.median(v[t >= t[-1] - 5])),
                min_voltage_v=float(v.min()),
                max_current_a=float(i.max()),
            )
        )
    if len(records) != len(meta):
        raise ValueError("Not all reference flights were recovered")
    for r in records:
        r["voltage_drop_v"] = r["start_voltage_v"] - r["end_voltage_v"]

    def summary(rows):
        result = {"flights": len(rows)}
        for k in (
            "charge_ah",
            "energy_wh",
            "mean_power_w",
            "voltage_drop_v",
            "min_voltage_v",
            "max_current_a",
        ):
            a = np.array([r[k] for r in rows])
            result[k] = dict(min=float(a.min()), median=float(np.median(a)), max=float(a.max()))
        return result

    h = hashlib.sha256()
    with archive.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    report = dict(
        dataset_doi="10.1184/R1/12683453",
        archive_sha256=h.hexdigest(),
        all=summary(records),
        train=summary([r for r in records if r["split"] == "train"]),
        test=summary([r for r in records if r["split"] == "test"]),
        total_charge_ah=sum(r["charge_ah"] for r in records),
        total_energy_wh=sum(r["energy_wh"] for r in records),
        scope="Measured discharge over selected segments, not remaining capacity, absolute SoC or SoH.",
    )
    output.mkdir(parents=True, exist_ok=True)
    with (output / "battery_segments.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("metrics", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(run(args.archive, args.metrics, args.output), indent=2))
