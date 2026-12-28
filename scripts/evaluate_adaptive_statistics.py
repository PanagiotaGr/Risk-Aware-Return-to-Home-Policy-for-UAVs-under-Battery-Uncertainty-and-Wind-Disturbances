"""Statistical analysis of the synthetic adaptive risk experiment."""

import json
from pathlib import Path

import numpy as np

from scripts.evaluate_adaptive_risk import experiment


def report(repeats=1000, samples=1024, seed=41000, bootstrap=10000, noise=False):
    data = experiment(repeats, seed, samples, detailed=True, noise=noise)
    y = np.array([row["event"] for row in data["trials"]])
    rng = np.random.default_rng(seed + 1000000)
    indices = rng.integers(0, repeats, size=(bootstrap, repeats))
    baseline = np.array([row["probabilities"]["baseline"] for row in data["trials"]])
    metrics = {}
    for name in data["brier"]:
        p = np.array([row["probabilities"][name] for row in data["trials"]])
        delta = (p - y) ** 2 - (baseline - y) ** 2
        interval = np.quantile(delta[indices].mean(axis=1), [0.025, 0.975])
        bins = []
        ece = 0.0
        for k in range(10):
            mask = np.minimum((p * 10).astype(int), 9) == k
            n = int(mask.sum())
            if n:
                forecast = float(p[mask].mean())
                observed = float(y[mask].mean())
                ece += n / repeats * abs(forecast - observed)
                bins.append({"bin": k, "n": n, "forecast": forecast, "observed": observed})
        metrics[name] = {
            "brier": data["brier"][name],
            "ece": ece,
            "delta_brier": float(delta.mean()),
            "pointwise_ci95": interval.tolist(),
            "bins": bins,
        }
    return {
        "scope": "synthetic telemetry; pointwise paired bootstrap",
        "noise": noise,
        "seed": seed,
        "repeats": repeats,
        "samples": samples,
        "bootstrap": bootstrap,
        "event_frequency": float(y.mean()),
        "metrics": metrics,
        "trials": data["trials"],
    }


if __name__ == "__main__":
    ideal = report()
    noisy = report(noise=True)
    assert [r["event"] for r in ideal["trials"]] == [r["event"] for r in noisy["trials"]]
    result = {"ideal": ideal, "noisy": noisy}
    path = Path("results/adaptive-risk/statistics.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps({name: value["metrics"] for name, value in result.items()}, indent=2))
