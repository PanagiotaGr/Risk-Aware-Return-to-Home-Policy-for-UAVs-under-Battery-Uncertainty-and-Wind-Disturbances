"""Research-only directional measured-wind replay (not an aircraft controller)."""

import argparse
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
from urllib.request import urlopen

REF = "67069ed00ddbebd62b71aa9bb1272415e9b15ff8"
FILES = {
    "UavG_wind_10161428_20.csv": "358f4ab96b75024f7981fb19b57a5f18d5211b52",
    "UavG_wind_1029_102040.csv": "b02202fefa77294a26194ffe3b34ed79195b0e0c",
}
MODES = ("threshold", "calm_margin", "wind_margin")


def load_trace(path, sha):
    raw = path.read_bytes()
    blob = hashlib.sha1(f"blob {len(raw)}\0".encode() + raw).hexdigest()
    if blob != sha:
        raise ValueError(f"Git blob mismatch: {path}")
    rows = list(csv.DictReader(raw.decode("utf-8-sig").splitlines()))
    times, speeds, seen = [], [], set()
    last = None
    for row in rows:
        sample = int(row["num"])
        if sample == last:
            continue
        if sample in seen:
            raise ValueError("Noncontiguous repeated sample ID")
        seen.add(sample)
        last = sample
        t, w = float(row["time"]), float(row["w_s"])
        if not math.isfinite(t) or not math.isfinite(w) or w < 0:
            raise ValueError("Invalid sample")
        if times and t <= times[-1]:
            raise ValueError("Nonincreasing time")
        times.append(t)
        speeds.append(w)
    if len(times) < 2:
        raise ValueError("Too few samples")
    return len(rows), [t - times[0] for t in times], speeds


def power(v):
    # CMU training-only scalar and assumed geometry; zero payload and climb.
    area = math.pi * (13 * 0.0254) ** 2
    induced = (3.68 * 9.80665) ** 1.5 / math.sqrt(2 * 1.225 * area) / 0.85
    profile = 35 * (1 + 0.015 * v**2)
    parasitic = 0.5 * 1.225 * 0.08 * 0.12 * v**3
    return 1.371795150316837 * (induced + profile + parasitic + 12)


def trial(wind, orientation, initial, mode, history=None):
    if len(wind) != 120 or orientation not in (1, -1) or mode not in MODES:
        raise ValueError("Invalid scenario")
    if initial <= 0 or any(not math.isfinite(w) or w < 0 for w in wind):
        raise ValueError("Invalid energy or wind")
    pos, peak, remain, turn = 0, 0, initial, None
    if history is not None:
        history.append((0, 0, initial))
    reason = "timeout"
    for s, speed in enumerate(wind):
        w = orientation * speed
        if turn is None:
            # Causal persistence: only the current wind observation is available.
            fw = w if mode == "wind_margin" else 0
            req = (power(abs(8 - fw)) + (pos + 1) * power(abs(8 + fw))) / 3600 + 1
            stop = remain <= 0.3 * initial if mode == "threshold" else remain < req
            if pos >= 60 or stop:
                turn = s
        if turn is not None and pos == 0:
            reason = "returned_with_reserve" if remain >= 1 else "reserve_violation"
            break
        direction = 1 if turn is None else -1
        e = power(abs(8 - direction * w)) / 3600
        if remain < e:
            reason = "depleted"
            break
        remain -= e
        pos += direction
        peak = max(peak, pos)
        if history is not None:
            history.append((s + 1, pos * 8, remain))
        if turn is not None and pos == 0:
            reason = "returned_with_reserve" if remain >= 1 else "reserve_violation"
            break
    return dict(
        orientation=orientation,
        initial_wh=initial,
        mode=mode,
        reason=reason,
        outbound_m=peak * 8,
        remaining_wh=remain,
        trigger_s=turn,
    )


def evaluate(root):
    traces, trials = [], []
    for name, sha in FILES.items():
        count, times, speeds = load_trace(root / name, sha)
        traces.append(
            dict(
                name=name,
                blob_sha=sha,
                raw_rows=count,
                samples=len(times),
                duration_s=times[-1],
            )
        )
        for start in range(0, math.floor(times[-1]) - 119, 120):
            wind = [speeds[bisect.bisect_right(times, start + s) - 1] for s in range(120)]
            for orientation in (1, -1):
                for initial in (10, 14, 18):
                    for mode in MODES:
                        result = trial(wind, orientation, initial, mode)
                        trials.append(dict(name=name, start_s=start, **result))
    overall = {}
    for mode in MODES:
        selected = [r for r in trials if r["mode"] == mode]
        overall[mode] = dict(
            n=len(selected),
            returned_with_reserve=sum(r["reason"] == "returned_with_reserve" for r in selected),
            reserve_violation=sum(r["reason"] == "reserve_violation" for r in selected),
            depleted=sum(r["reason"] == "depleted" for r in selected),
            timeout=sum(r["reason"] == "timeout" for r in selected),
            mean_outbound_m=sum(r["outbound_m"] for r in selected) / len(selected),
        )
    return dict(
        source="https://github.com/YujiaoHu/AMOVFLY-Dataset",
        source_ref=REF,
        traces=traces,
        overall=overall,
        trials=trials,
        scope="Hybrid exploratory replay; no calibrated RTH probability or flight validation.",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw/amovfly_wind"))
    parser.add_argument("--output", type=Path, default=Path("results/directional_wind.json"))
    parser.add_argument("--download", action="store_true")
    args = parser.parse_args()
    if args.download:
        args.data_dir.mkdir(parents=True, exist_ok=True)
        for name in FILES:
            path = args.data_dir / name
            if not path.exists():
                url = (
                    f"https://raw.githubusercontent.com/YujiaoHu/AMOVFLY-Dataset/{REF}/wind/{name}"
                )
                with urlopen(url, timeout=60) as response:
                    path.write_bytes(response.read())
    report = evaluate(args.data_dir)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
