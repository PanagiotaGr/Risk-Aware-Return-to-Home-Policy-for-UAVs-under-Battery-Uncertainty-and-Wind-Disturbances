"""Research-only retrospective battery-indicator consistency check."""

import argparse
import csv
import hashlib
import json
import math
import statistics
from datetime import datetime
from pathlib import Path
from urllib.request import urlopen

REF = "67069ed00ddbebd62b71aa9bb1272415e9b15ff8"
SOURCE = "https://github.com/YujiaoHu/AMOVFLY-Dataset"
RAW = "https://raw.githubusercontent.com/YujiaoHu/AMOVFLY-Dataset"
META_SHA = "489a8166e7f375d96a971951478e03e15c7d7844"
FILES = {
    "UavG_P200A10VarS4_1.csv": "865f6f402b584915c625c5f0c79f789fcabf5583",
    "UavG_P200A10VarS4_2.csv": "363fc3e111d531e3765248f32ddcfd9239a21f28",
    "UavG_P200A10VarS4_3.csv": "519c684cdaa760888e3a2839d8a7c94447b5b45d",
    "UavG_P200A40VarS6_2.csv": "dcff219f79b2d3f8968bbbacc277b9d4ac148a6f",
    "UavG_P200A40VarS6_3.csv": "f635edff2b39d86ea83e65e751b84445ca824192",
    "UavG_P200A40VarS6_4.csv": "4c2b0e2c68612b1ee24daa0e5ab00e7590643745",
}
FIELDS = ("time", "battery_voltage", "battery_current", "battery_remain", "gps_z")


def read_pinned(root, relative, sha, download=False):
    path = root / relative
    if download and not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        with urlopen(f"{RAW}/{REF}/{relative}", timeout=60) as response:
            path.write_bytes(response.read())
    raw = path.read_bytes()
    blob = hashlib.sha1(f"blob {len(raw)}\0".encode() + raw).hexdigest()
    if blob != sha:
        raise ValueError(f"Git blob mismatch: {relative}")
    return list(csv.DictReader(raw.decode("utf-8-sig").splitlines()))


def summarize(rows):
    if len(rows) < 2:
        raise ValueError("Too few rows")
    if any(not all(math.isfinite(v) for v in row) for row in rows):
        raise ValueError("Nonfinite telemetry")
    ground = statistics.median(row[4] for row in rows if row[0] <= rows[0][0] + 5)
    eligible = [i for i, row in enumerate(rows) if row[4] - ground >= 5]
    if len(eligible) < 2:
        raise ValueError("No eligible altitude segment")
    a = rows[eligible[0] : eligible[-1] + 1]
    if any(v <= 0 or i < 0 or not 0 <= s <= 1 for _, v, i, s, _ in a):
        raise ValueError("Invalid voltage/current/indicator")
    charge, energy, upward = 0.0, 0.0, 0
    for x, y in zip(a, a[1:]):
        dt = y[0] - x[0]
        if not 0 < dt <= 2:
            raise ValueError("Invalid time step")
        charge += dt * (x[2] + y[2]) / 7200
        energy += dt * (x[1] * x[2] + y[1] * y[2]) / 7200
        upward += y[3] > x[3]
    return dict(
        samples=len(a),
        duration_s=a[-1][0] - a[0][0],
        charge_ah=charge,
        energy_wh=energy,
        start_fraction=a[0][3],
        end_fraction=a[-1][3],
        upward_steps=upward,
        observed_drop=a[0][3] - a[-1][3],
    )


def fit(rows):
    denominator = sum(r["charge_ah"] ** 2 for r in rows)
    if denominator <= 0:
        raise ValueError("No positive charge for fit")
    return sum(r["charge_ah"] * r["observed_drop"] for r in rows) / denominator


def evaluate(root, download=False):
    metadata = read_pinned(root, "Flight_info.csv", META_SHA, download)
    flights = []
    for name, sha in FILES.items():
        relative = f"FAVS/FAVS/{name}"
        matches = [r for r in metadata if r["FlightName"] == Path(name).stem]
        if len(matches) != 1:
            raise ValueError("Ambiguous flight metadata")
        m = matches[0]
        date = datetime.strptime(m["Date time"], "%Y/%m/%d %H:%M").date().isoformat()
        if date not in ("2024-11-01", "2024-11-04"):
            raise ValueError("Unexpected date")
        data = read_pinned(root, relative, sha, download)
        rows = [tuple(float(r[k]) for k in FIELDS) for r in data]
        flights.append(
            dict(
                path=relative,
                sha=sha,
                battery_id=int(m["BatteryName"]),
                date=date,
                split="train" if date == "2024-11-01" else "test",
                **summarize(rows),
            )
        )
    train = [r for r in flights if r["split"] == "train"]
    test = [r for r in flights if r["split"] == "test"]
    if len({r["battery_id"] for r in flights}) != len(flights):
        raise ValueError("Repeated battery identifier")
    slope = fit(train)
    for r in flights:
        r["predicted_drop"] = slope * r["charge_ah"]
        r["error"] = r["predicted_drop"] - r["observed_drop"]
    return dict(
        source=SOURCE,
        source_ref=REF,
        metadata_sha=META_SHA,
        fit_fraction_per_ah=slope,
        heldout_mae_fraction=statistics.mean(abs(r["error"]) for r in test),
        heldout_persistence_mae_fraction=statistics.mean(abs(r["observed_drop"]) for r in test),
        flights=flights,
        scope="Retrospective charge integration against logged battery indicator; not actual capacity or SoH.",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw/amovfly_battery"))
    parser.add_argument("--output", type=Path, default=Path("results/battery_indicator.json"))
    parser.add_argument("--download", action="store_true")
    args = parser.parse_args()
    report = evaluate(args.data_dir, args.download)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
