"""Render an illustrative 3-D airborne view of the risk-aware RTH simulator.

This is a presentation artifact generated from the repository's 2-D simulator.
Altitude, the drone symbol and the scene are visualization layers; the GIF is
not a recorded flight, a Gazebo run, or experimental evidence.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.policies import RiskAwareMonteCarloPolicy
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


TAU = 0.80
HOME = np.array([0.0, 0.0])
TARGET = np.array([1000.0, 200.0])
CRUISE_ALTITUDE_M = 24.0


def _altitude(time_s: float, duration_s: float, returning: bool) -> float:
    """Use a smooth take-off/cruise/landing profile for the visual layer."""
    if time_s < 10.0:
        return CRUISE_ALTITUDE_M * min(1.0, time_s / 10.0)
    if returning and time_s > duration_s - 14.0:
        return CRUISE_ALTITUDE_M * max(0.0, (duration_s - time_s) / 14.0)
    return CRUISE_ALTITUDE_M


def _cube(ax, x: float, y: float, z: float, width: float, depth: float, height: float) -> None:
    vertices = [
        (x, y, z),
        (x + width, y, z),
        (x + width, y + depth, z),
        (x, y + depth, z),
        (x, y, z + height),
        (x + width, y, z + height),
        (x + width, y + depth, z + height),
        (x, y + depth, z + height),
    ]
    faces = [
        [vertices[i] for i in (0, 1, 2, 3)],
        [vertices[i] for i in (4, 5, 6, 7)],
        [vertices[i] for i in (0, 1, 5, 4)],
        [vertices[i] for i in (1, 2, 6, 5)],
        [vertices[i] for i in (2, 3, 7, 6)],
        [vertices[i] for i in (3, 0, 4, 7)],
    ]
    ax.add_collection3d(
        Poly3DCollection(faces, facecolors="#93a4b8", edgecolors="#64748b", alpha=0.16)
    )


def _simulate() -> tuple[list[dict[str, float | str]], bool, float | None]:
    simulator = MissionSimulator2D(
        SimulatorConfig(
            dt_s=1.0,
            cruise_speed_mps=8.0,
            max_time_s=190.0,
            home_xy_m=tuple(HOME),
            target_xy_m=tuple(TARGET),
        ),
        BatteryModel(capacity_wh=25.0, soc_noise_std=0.04, reserve_soc=0.08),
        WindModel(mean_xy_mps=(-2.0, 0.5), std_mps=0.8, gust_amplitude_mps=0.8),
        EnergyModel(),
        seed=7,
    )
    result = simulator.run(
        RiskAwareMonteCarloPolicy(
            tau=TAU,
            # A small deterministic sample count keeps the README asset quick to rebuild.
            estimator=MonteCarloRiskEstimator(n_samples=128),
        )
    )
    if not result.history:
        raise RuntimeError("The simulator produced no history")
    return result.history, result.success, result.rth_trigger_time_s


def render(output: Path, mp4: bool = False) -> None:
    history, success, trigger_time = _simulate()
    duration = float(history[-1]["time_s"])
    frame_indices = np.linspace(0, len(history) - 1, min(96, len(history)), dtype=int)

    xs = np.asarray([float(row["x_m"]) for row in history])
    ys = np.asarray([float(row["y_m"]) for row in history])
    zs = np.asarray(
        [
            _altitude(float(row["time_s"]), duration, bool(row["returning_home"]))
            for row in history
        ]
    )
    times = np.asarray([float(row["time_s"]) for row in history])
    soc = np.asarray([float(row["soc"]) for row in history])
    p_safe = np.asarray([float(row["p_safe"]) for row in history])
    # The binary simulator stops evaluating risk once it is in recovery. Carry
    # forward the last estimate so the animation shows the trigger clearly.
    p_safe_visual = p_safe.copy()
    last_probability = 1.0
    for index, value in enumerate(p_safe_visual):
        if np.isfinite(value):
            last_probability = value
        else:
            p_safe_visual[index] = last_probability
    returning = np.asarray([bool(row["returning_home"]) for row in history])

    output.parent.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(10.5, 6.2), facecolor="#0b1220")
    grid = fig.add_gridspec(1, 3, width_ratios=(2.25, 0.9, 0.9), wspace=0.08)
    ax = fig.add_subplot(grid[0, 0], projection="3d", facecolor="#0f1b2d")
    ax_soc = fig.add_subplot(grid[0, 1], facecolor="#0f1b2d")
    ax_risk = fig.add_subplot(grid[0, 2], facecolor="#0f1b2d")

    for axis in (ax_soc, ax_risk):
        axis.tick_params(colors="#b9c7df", labelsize=8)
        for spine in axis.spines.values():
            spine.set_color("#30445f")
        axis.grid(color="#6680a0", alpha=0.18)

    ax.set_xlabel("east [m]", color="#b9c7df", labelpad=7)
    ax.set_ylabel("north [m]", color="#b9c7df", labelpad=7)
    ax.set_zlabel("altitude [m]", color="#b9c7df", labelpad=5)
    ax.set_xlim(-80, 680)
    ax.set_ylim(-180, 240)
    ax.set_zlim(0, 48)
    ax.set_box_aspect((1.7, 1.0, 0.62))
    ax.view_init(elev=27, azim=-61)
    ax.tick_params(colors="#9fb1c8", labelsize=8)
    ax.xaxis.pane.set_facecolor("#0f1b2d")
    ax.yaxis.pane.set_facecolor("#0f1b2d")
    ax.zaxis.pane.set_facecolor("#0f1b2d")
    ax.grid(color="#6680a0", alpha=0.22)

    # Low-detail scene elements provide depth without implying a real map.
    _cube(ax, 230, 85, 0, 48, 34, 13)
    _cube(ax, 390, -80, 0, 62, 42, 18)
    _cube(ax, 75, -100, 0, 35, 40, 9)
    ax.plot([HOME[0]], [HOME[1]], [0], marker="*", markersize=13, color="#55e39a")
    ax.plot([TARGET[0]], [TARGET[1]], [0], marker="X", markersize=10, color="#c5a6ff")
    ax.text(HOME[0], HOME[1], 3, "HOME", color="#9bf5c4", ha="center", fontsize=8)
    ax.text(TARGET[0], TARGET[1], 3, "MISSION TARGET", color="#ddcfff", ha="center", fontsize=8)
    ax.plot([HOME[0], TARGET[0]], [HOME[1], TARGET[1]], [0, 0], "--", color="#55e39a", alpha=0.35)

    (path_line,) = ax.plot([], [], [], color="#42d9ff", linewidth=2.8, alpha=0.95)
    (rth_line,) = ax.plot([], [], [], color="#ff6685", linewidth=3.0, alpha=0.98)
    (drone,) = ax.plot([], [], [], marker="o", markersize=8, color="#42d9ff", mec="white", mew=0.8)
    (shadow,) = ax.plot([], [], [], marker="o", markersize=4, color="#42d9ff", alpha=0.45)
    wind = ax.quiver(0, 0, 30, -2, 0.5, 0, color="#f6c453", arrow_length_ratio=0.25, linewidth=1.5)
    wind_text = ax.text2D(0.04, 0.05, "", transform=ax.transAxes, color="#f6c453", fontsize=9)
    hud = ax.text2D(
        0.98,
        0.98,
        "",
        transform=ax.transAxes,
        ha="right",
        va="top",
        color="white",
        fontsize=9,
        family="monospace",
        bbox={"boxstyle": "round,pad=0.5", "fc": "#07101e", "ec": "#315071", "alpha": 0.92},
    )
    ax.text2D(
        0.04,
        0.98,
        "ILLUSTRATIVE 3D VIEW\nSIMULATION-ONLY",
        transform=ax.transAxes,
        va="top",
        color="#fbbf24",
        fontsize=8,
        weight="bold",
    )

    ax_soc.set_title("battery SoC", color="white", fontsize=10, loc="left")
    ax_soc.set_xlim(0, duration)
    ax_soc.set_ylim(0, 1.05)
    ax_soc.set_xlabel("time [s]", color="#b9c7df", fontsize=8)
    ax_soc.set_ylabel("SoC", color="#b9c7df", fontsize=8)
    ax_soc.axhline(0.08, color="#fbbf24", linestyle="--", linewidth=1, label="reserve")
    (soc_line,) = ax_soc.plot([], [], color="#55e39a", linewidth=2.2)
    soc_cursor = ax_soc.axvline(0, color="#9fb1c8", alpha=0.5, linewidth=1)
    ax_soc.legend(loc="lower left", frameon=False, fontsize=8, labelcolor="#b9c7df")

    ax_risk.set_title("safe-return risk", color="white", fontsize=10, loc="left")
    ax_risk.set_xlim(0, duration)
    ax_risk.set_ylim(0, 1.05)
    ax_risk.set_xlabel("time [s]", color="#b9c7df", fontsize=8)
    ax_risk.set_ylabel("P(safe)", color="#b9c7df", fontsize=8)
    ax_risk.axhline(TAU, color="#fbbf24", linestyle="--", linewidth=1, label=f"τ={TAU:.2f}")
    (risk_line,) = ax_risk.plot([], [], color="#42d9ff", linewidth=2.2)
    risk_cursor = ax_risk.axvline(0, color="#9fb1c8", alpha=0.5, linewidth=1)
    ax_risk.legend(loc="lower left", frameon=False, fontsize=8, labelcolor="#b9c7df")

    legend = [
        Line2D([0], [0], color="#42d9ff", lw=3, label="mission path"),
        Line2D([0], [0], color="#ff6685", lw=3, label="RTH path"),
        Line2D([0], [0], marker="*", color="none", markerfacecolor="#55e39a", markersize=10, label="home"),
    ]
    ax.legend(handles=legend, loc="upper left", bbox_to_anchor=(0.0, -0.02), ncol=3, frameon=False, fontsize=8, labelcolor="#b9c7df")

    def update(frame_index: int):
        nonlocal wind
        i = int(frame_indices[frame_index])
        row = history[i]
        t = times[i]
        mission = ~returning[: i + 1]
        rth = returning[: i + 1]
        path_line.set_data_3d(xs[: i + 1][mission], ys[: i + 1][mission], zs[: i + 1][mission])
        rth_line.set_data_3d(xs[: i + 1][rth], ys[: i + 1][rth], zs[: i + 1][rth])
        drone.set_data_3d([xs[i]], [ys[i]], [zs[i]])
        shadow.set_data_3d([xs[i]], [ys[i]], [0])
        wind.remove()
        wx, wy = float(row["wind_x_mps"]), float(row["wind_y_mps"])
        wind = ax.quiver(xs[i], ys[i], zs[i], 20 * wx, 20 * wy, 0, color="#f6c453", arrow_length_ratio=0.22, linewidth=1.5)
        wind_text.set_text(f"wind  {np.hypot(wx, wy):.1f} m/s")
        soc_line.set_data(times[: i + 1], soc[: i + 1])
        risk_line.set_data(times[: i + 1], p_safe_visual[: i + 1])
        soc_cursor.set_xdata([t, t])
        risk_cursor.set_xdata([t, t])
        mode = "RETURN-TO-HOME" if bool(row["returning_home"]) else "MISSION"
        mode_color = "#ff6685" if mode == "RETURN-TO-HOME" else "#42d9ff"
        drone.set_color(mode_color)
        hud.set_text(
            f"mode  {mode}\n"
            f"t     {t:5.0f} s\n"
            f"alt   {zs[i]:5.1f} m\n"
            f"SoC   {soc[i]:5.2f}\n"
            f"Psafe {p_safe_visual[i]:5.2f}\n"
            f"tau   {TAU:5.2f}"
        )
        hud.get_bbox_patch().set_edgecolor(mode_color)
        return path_line, rth_line, drone, shadow, wind, wind_text, hud, soc_line, risk_line, soc_cursor, risk_cursor

    fig.suptitle(
        "RiskAwareUAV-RTH  ·  3-D return-to-home demonstration",
        color="white",
        fontsize=14,
        weight="bold",
        x=0.04,
        ha="left",
        y=0.99,
    )
    fig.text(0.04, 0.015, "Illustrative altitude layer over the repository's 2-D simulator; no flight or Gazebo evidence.", color="#91a4bd", fontsize=8)
    fig.subplots_adjust(left=0.02, right=0.98, top=0.92, bottom=0.08)

    ani = animation.FuncAnimation(fig, update, frames=len(frame_indices), interval=70, blit=False)
    ani.save(output, writer=animation.PillowWriter(fps=14))
    if mp4:
        try:
            ani.save(output.with_suffix(".mp4"), writer=animation.FFMpegWriter(fps=14, bitrate=1800))
        except (FileNotFoundError, RuntimeError):
            pass
    plt.close(fig)

    if trigger_time is None:
        raise RuntimeError("The configured demo did not trigger RTH")
    print(f"wrote {output} ({len(frame_indices)} frames, success={success}, trigger={trigger_time:.0f}s)")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("assets/readme/airborne_rth_demo.gif"))
    parser.add_argument("--mp4", action="store_true", help="also attempt an MP4 render when ffmpeg is available")
    args = parser.parse_args()
    render(args.output, mp4=args.mp4)


if __name__ == "__main__":
    main()
