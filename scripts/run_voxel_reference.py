#!/usr/bin/env python3
"""Write a reproducible offline 3D navigation comparison and plot."""

import argparse
import json
import subprocess
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.voxel_lab import lab_map
from risk_rth.planning.voxel_reference import compare_routes, select_route


def main():
    matplotlib.use("Agg")
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    grid, start, goal = lab_map()
    cases = []
    for soc in (0.08, 0.15, 0.5):
        for north, east in ((0, 0), (0, -5), (0, 5)):
            for seed in range(10):
                routes = compare_routes(
                    grid,
                    start,
                    goal,
                    soc=soc,
                    battery=BatteryModel(capacity_wh=10, soc_noise_std=0.03),
                    wind=WindModel(mean_xy_mps=(north, east), std_mps=0.5),
                    energy=EnergyModel(),
                    vertical_wh_per_m=0.06,
                    seed=seed,
                    extra_reserve_wh=0.1,
                )
                selected = select_route(routes)
                cases.append(
                    dict(
                        soc=soc,
                        wind_ne=[north, east],
                        seed=seed,
                        selected=selected.name if selected else None,
                        candidates=[
                            dict(
                                name=p.name,
                                length_m=p.length_m,
                                mean_wh=p.mean_energy_wh,
                                p_safe=p.risk.p_safe,
                                ci_low=p.risk.ci_low,
                                ci_high=p.risk.ci_high,
                                voxels=p.voxels,
                            )
                            for p in routes
                        ],
                    )
                )
    report = dict(
        scope="offline synthetic known-free map; not flight or SLAM",
        revision=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        resolution_m=grid.resolution_m,
        threshold=0.95,
        mc_samples=512,
        battery_capacity_wh=10,
        soc_std=0.03,
        wind_std_mps=0.5,
        vertical_wh_per_m=0.06,
        extra_reserve_wh=0.1,
        cases=cases,
    )
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    fig = plt.figure(figsize=(9, 6))
    ax = fig.add_subplot(projection="3d")
    points = grid.points(sorted(grid.free))
    ax.scatter(*points.T, s=1, alpha=0.08, label="Known free with clearance")
    for route in cases[-1]["candidates"]:
        path = grid.points(route["voxels"])
        ax.plot(*path.T, marker=".", label=route["name"])
    ax.set(
        xlabel="East (m)",
        ylabel="North (m)",
        zlabel="Up (m)",
        title="Synthetic 3D reference navigation (not flight)",
    )
    ax.legend()
    fig.savefig(args.output_dir / "routes.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
