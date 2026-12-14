"""Generate the selected measured-wind demo, not a PX4/Gazebo flight."""

import argparse
import bisect
import json
import math
from pathlib import Path

from scripts.replay_measured_wind import FILES, MODES, REF, load_trace, trial

TRACE = "UavG_wind_10161428_20.csv"
NAMES = ("Fixed 30% threshold", "Calm energy margin", "Wind-aware energy margin")
COLORS = ("#bc4337", "#ac741b", "#147d6d")


def make_report(wind, reference):
    """Trace the original algorithm and verify every published outcome."""
    if reference["source_ref"] != REF:
        raise ValueError("Unexpected source revision")
    records = []
    for mode in MODES:
        history = []
        result = trial(wind, 1, 14, mode, history=history)
        expected = next(
            row
            for row in reference["trials"]
            if row["name"] == TRACE
            and row["start_s"] == 0
            and row["orientation"] == 1
            and row["initial_wh"] == 14
            and row["mode"] == mode
        )
        for key, value in result.items():
            matches = (
                math.isclose(value, expected[key], abs_tol=1e-10)
                if isinstance(value, float)
                else value == expected[key]
            )
            if not matches:
                raise ValueError(f"Reference mismatch: {mode}/{key}")
        records.append(dict(result=result, history=history))
    return dict(
        scope="Offline measured-wind energy replay; NOT ROS 2/PX4/Gazebo flight.",
        selection="Post-hoc illustrative case (not a representative or independent trial).",
        source_ref=REF,
        source_trace=TRACE,
        source_blob_sha=FILES[TRACE],
        start_s=0,
        simulated_ground_speed_mps=8,
        simulated_reserve_wh=1,
        records=records,
    )


def render(report, output, video=False):
    """Plot simulated distance and energy; no fictitious altitude or scene."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, FuncAnimation

    output.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    fig.patch.set_facecolor("#f5f7fa")
    fig.subplots_adjust(left=0.11, right=0.97, top=0.80, bottom=0.15, hspace=0.16)
    fig.suptitle(
        "Return-to-home | Measured-wind replay",
        x=0.11,
        y=0.97,
        ha="left",
        fontsize=20,
        fontweight="bold",
        color="#172b42",
    )
    fig.text(
        0.11,
        0.90,
        "OFFLINE MODEL / NOT PX4 OR GAZEBO FLIGHT",
        fontsize=11,
        fontweight="bold",
        color="#9e442a",
    )
    fig.text(
        0.11,
        0.865,
        "AMOVFLY wind measurements · 14 Wh simulated budget · 1 Wh reserve",
        fontsize=11,
        color="#43566d",
    )
    lines, dots, cursors = [], [], []
    for ax, label, lim in zip(
        axes,
        ("Distance from home (m)", "Remaining energy (Wh)"),
        ((-15, 510), (-0.4, 14.7)),
    ):
        ax.set(xlim=(0, 120), ylim=lim, ylabel=label)
        ax.set_facecolor("white")
        ax.grid(alpha=0.20)
        ax.spines[["right", "top"]].set_visible(False)
        cursors.append(ax.axvline(0, color="#52697e", alpha=0.4, lw=1))
        for name, color in zip(NAMES, COLORS):
            (line,) = ax.plot([], [], lw=2.6, color=color, label=name)
            (dot,) = ax.plot([], [], "o", ms=5, color=color)
            lines.append(line)
            dots.append(dot)
    axes[1].axhline(1, ls="--", color="#64748b", lw=1.1)
    axes[1].text(119, 1.3, "1 Wh reserve", ha="right", fontsize=9, color="#64748b")
    axes[1].set_xlabel("Simulation time (s)")
    axes[0].legend(loc="upper right", frameon=False, fontsize=9)
    status = fig.text(0.11, 0.055, "", fontsize=10, color="#334155")
    fig.text(
        0.11,
        0.022,
        "Selected illustrative case; hypothetical wind direction, cross-platform power model.",
        fontsize=9,
        color="#52697e",
    )

    def frame(t):
        for i, record in enumerate(report["records"]):
            h = [row for row in record["history"] if row[0] <= t]
            for panel in range(2):
                k = panel * 3 + i
                lines[k].set_data([row[0] for row in h], [row[panel + 1] for row in h])
                dots[k].set_data([h[-1][0]], [h[-1][panel + 1]])
        for cursor in cursors:
            cursor.set_xdata([t, t])
        status.set_text(f"Simulation time: {t:03d} s / 120 s · Lines stop at terminal outcomes")
        if t >= 120:
            status.set_text(
                "Final: threshold depleted | calm margin depleted | wind-aware returned with reserve"
            )
        return [*lines, *dots, *cursors, status]

    frame(120)
    fig.savefig(output / "measured_wind_replay.png", dpi=140)
    if video:
        movie = FuncAnimation(
            fig, frame, frames=list(range(0, 121, 2)) + [120] * 8, interval=100, blit=False
        )
        movie.save(output / "measured_wind_replay.mp4", writer=FFMpegWriter(fps=10), dpi=100)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw/amovfly_wind"))
    parser.add_argument(
        "--reference",
        type=Path,
        default=Path("evidence/real_flight/amovfly/directional_wind_replay.json"),
    )
    parser.add_argument("--output", type=Path, default=Path("results/measured_wind_demo"))
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    _, times, speeds = load_trace(args.data_dir / TRACE, FILES[TRACE])
    wind = [speeds[bisect.bisect_right(times, s) - 1] for s in range(120)]
    report = make_report(wind, json.loads(args.reference.read_text()))
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "replay.json").write_text(json.dumps(report, indent=2) + "\n")
    render(report, args.output, args.video)


if __name__ == "__main__":
    main()
