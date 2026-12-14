"""Research-only trace-driven closed-loop simulation using measured energy blocks."""

import argparse
import bisect
import csv
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path

from risk_rth.models.battery import BatteryModel
from risk_rth.models.wind import WindModel
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from scripts.evaluate_amovfly_chronological_uncertainty import CUTOFF, METADATA_BLOB
from scripts.evaluate_amovfly_multihorizon import segment

DT = 10
SPEED = 8
TARGET = 800
CAPACITIES = (8, 12, 16)
MODES = ("point", "fixed", "adaptive")
ALPHA = 0.75


def energy_blocks(t, p):
    cumulative = [0.0]
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if dt <= 0:
            raise ValueError("Nonincreasing time")
        cumulative.append(cumulative[-1] + dt * (p[i] + p[i - 1]) / 7200)

    def integral(x):
        lo = min(bisect.bisect_right(t, x) - 1, len(t) - 2)
        hi = lo + 1
        dt = x - t[lo]
        v = p[lo] + (p[hi] - p[lo]) * dt / (t[hi] - t[lo])
        return cumulative[lo] + dt * (p[lo] + v) / 7200

    result = []
    i = 1
    while t[0] + DT * i <= t[-1]:
        result.append(integral(t[0] + DT * i) - integral(t[0] + DT * (i - 1)))
        i += 1
    return result


def residuals(blocks):
    predicted = blocks[0]
    errors = []
    for actual in blocks[1:]:
        errors.append(actual - predicted)
        predicted += ALPHA * (actual - predicted)
    return errors


def upper(errors):
    ordered = sorted(errors)
    if not ordered:
        raise ValueError("Empty residuals")
    return ordered[math.ceil(0.95 * len(ordered)) - 1]


class TraceEnergy:
    """Duck-typed simulator energy source; intentionally ignores direction and wind."""

    def __init__(self, blocks):
        if len(blocks) < 21 or not all(math.isfinite(v) and v >= 0 for v in blocks):
            raise ValueError("Need at least 21 nonnegative finite blocks")
        self.blocks = blocks
        self.cursor = 1

    def step_energy_wh(self, velocity_xy_mps, wind_xy_mps, dt_s):
        if dt_s != DT:
            raise ValueError("Unexpected step duration")
        actual = self.blocks[self.cursor]
        self.cursor += 1
        return actual


class TracePolicy:
    """Continue only if next outward block plus return fits the simulated budget."""

    def __init__(self, mode, fixed_margin, initial_prediction):
        if mode not in MODES:
            raise ValueError("Unknown mode")
        self.name = mode
        self.fixed_margin = fixed_margin
        self.predicted = initial_prediction
        self.history = []
        self.seen = 1

    def observe(self, actual):
        self.history.append(actual - self.predicted)
        self.history = self.history[-10:]
        self.predicted += ALPHA * (actual - self.predicted)

    def should_return(self, position, home, estimated_soc, battery, wind, energy, rng, time_s):
        while self.seen < energy.cursor:
            self.observe(energy.blocks[self.seen])
            self.seen += 1
        margin = 0.0 if self.name == "point" else self.fixed_margin
        if self.name == "adaptive" and len(self.history) >= 5:
            margin = max(margin, upper(self.history))
        # The experiment is restricted to the configured straight 80 m grid.
        distance = math.hypot(*(position - home))
        blocks_needed = round(distance / (SPEED * DT)) + 2
        required = blocks_needed * max(0.0, self.predicted + margin)
        trigger = battery.available_energy_wh(estimated_soc) < required
        return trigger, None


def run_trial(blocks, capacity, mode, margin):
    energy = TraceEnergy(blocks)
    policy = TracePolicy(mode, margin, blocks[0])
    cfg = SimulatorConfig(
        dt_s=DT,
        cruise_speed_mps=SPEED,
        max_time_s=210,
        target_xy_m=(TARGET, 0.0),
        landing_radius_m=0.1,
    )
    battery = BatteryModel(capacity_wh=capacity, reserve_soc=0.0, soc_noise_std=0.0)
    # This fixture never triggers at home. The legacy simulator consumes a step
    # on an immediate home trigger, so reject such a scenario explicitly.
    if capacity < 2 * max(0.0, blocks[0] + (0.0 if mode == "point" else margin)):
        raise ValueError("Initial budget too small for this trace experiment")
    result = MissionSimulator2D(cfg, battery, WindModel(), energy).run(policy)
    return dict(
        capacity_wh=capacity,
        mode=mode,
        reason=result.termination_reason,
        outbound_m=result.distance_completed_m,
        remaining_soc=result.remaining_soc,
        trigger_s=result.rth_trigger_time_s,
    )


def evaluate_records(records):
    calibration = [e for r in records if r["date"] < CUTOFF for e in residuals(r["blocks"])]
    margin = upper(calibration)
    test = [r for r in records if r["date"] >= CUTOFF and len(r["blocks"]) >= 21]
    trials = [
        dict(path=r["path"], **run_trial(r["blocks"], capacity, mode, margin))
        for r in test
        for capacity in CAPACITIES
        for mode in MODES
    ]
    overall = {}
    for mode in MODES:
        subset = [r for r in trials if r["mode"] == mode]
        overall[mode] = dict(
            n=len(subset),
            completed=sum(r["reason"] == "completed" for r in subset),
            depleted=sum(r["reason"] == "energy_depleted" for r in subset),
            full_target=sum(r["outbound_m"] == TARGET for r in subset),
            mean_outbound_m=sum(r["outbound_m"] for r in subset) / len(subset),
        )
    return {
        "calibration_n": len(calibration),
        "upper_error_wh": margin,
        "test_flights": [r["path"] for r in test],
        "overall": overall,
        "trials": trials,
    }


def evaluate(root, manifest, evaluator=evaluate_records):
    metadata = root / "Flight_info.csv"
    raw = metadata.read_bytes()
    blob = hashlib.sha1(f"blob {len(raw)}\0".encode() + raw).hexdigest()
    if blob != METADATA_BLOB:
        raise ValueError("Metadata Git blob mismatch")
    with metadata.open(newline="", encoding="utf-8-sig") as source:
        info = list(csv.DictReader(source))
    records = []
    for row in manifest["records"]:
        if row["status"] != "accepted":
            continue
        path = row["path"]
        matches = [r for r in info if r["FlightName"] == Path(path).stem]
        if len(matches) != 1:
            raise ValueError(f"Ambiguous flight metadata: {path}")
        date = datetime.strptime(matches[0]["Date time"], "%Y/%m/%d %H:%M").date().isoformat()
        t, p = segment(root / path, row)
        records.append(dict(path=path, date=date, blocks=energy_blocks(t, p)))
    return {
        "source": manifest["source"],
        "source_ref": manifest["source_ref"],
        "metadata_blob_sha": blob,
        **evaluator(records),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    print(json.dumps(evaluate(args.dataset_root, manifest), indent=2))
