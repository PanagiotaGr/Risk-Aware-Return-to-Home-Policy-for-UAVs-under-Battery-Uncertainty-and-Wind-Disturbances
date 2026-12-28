"""Analyze paired closed-loop endpoints without treating timeouts as depletion."""

import json
from pathlib import Path

import numpy as np


def analyze(report, bootstrap=10000, seed=43000):
    pairs = {}
    for row in report["trials"]:
        key = (row["health"], row["wind_bias"], row["energy_scale"], row["risk"], row["seed"])
        pair = pairs.setdefault(key, {})
        if row["policy"] in pair:
            raise ValueError("duplicate policy in pair")
        pair[row["policy"]] = row
    if not pairs:
        raise ValueError("no pairs")
    for pair in pairs.values():
        if set(pair) != {"static", "joint"}:
            raise ValueError("incomplete pair")
        if pair["static"]["wind_sha256"] != pair["joint"]["wind_sha256"]:
            raise ValueError("wind mismatch within pair")
    endpoints = {
        "depletion": lambda r: r["termination"] == "energy_depleted",
        "timeout": lambda r: r["termination"] == "timeout",
        "emergency_landing": lambda r: r["termination"] == "emergency_landing",
        "safe_recovery": lambda r: r["termination"] == "completed"
        and r["reserve_preserved"] is True,
        "mission_completion": lambda r: r["target_reached"]
        and r["destination"] == "home"
        and r["reserve_preserved"] is True,
    }
    rng = np.random.default_rng(seed)
    cells = {}
    for key, pair in pairs.items():
        cells.setdefault(key[:-1], []).append(pair)
    metrics = {}
    for name, endpoint in endpoints.items():
        static, joint = [], []
        draws = np.zeros(bootstrap)
        for group in cells.values():
            a = np.array([int(endpoint(p["static"])) for p in group])
            b = np.array([int(endpoint(p["joint"])) for p in group])
            static.extend(a.tolist())
            joint.extend(b.tolist())
            indices = rng.integers(0, len(group), size=(bootstrap, len(group)))
            draws += (b - a)[indices].sum(axis=1)
        delta = np.asarray(joint) - np.asarray(static)
        metrics[name] = {
            "static_rate": float(np.mean(static)),
            "joint_rate": float(np.mean(joint)),
            "difference": float(delta.mean()),
            "pointwise_ci95": np.quantile(draws / len(pairs), [0.025, 0.975]).tolist(),
            "static_only": int(np.sum(delta == -1)),
            "joint_only": int(np.sum(delta == 1)),
        }
    return {"pairs": len(pairs), "cells": len(cells), "metrics": metrics}


if __name__ == "__main__":
    root = Path("results/adaptive-closed-loop")
    report = json.loads((root / "report.json").read_text())
    result = analyze(report)
    (root / "analysis.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps(result, indent=2))
