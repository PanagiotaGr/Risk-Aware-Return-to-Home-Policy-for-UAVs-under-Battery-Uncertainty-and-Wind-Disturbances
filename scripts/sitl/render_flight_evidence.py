"""Render recorded SITL telemetry; never generate a substitute trajectory."""

import argparse
import json
import math
from collections import Counter
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D


def read_events(path):
    events = []
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            event = json.loads(line)
            if not math.isfinite(event["receipt_s"]):
                raise ValueError("Invalid receipt time")
            events.append(event)
    if not events:
        raise ValueError("No recorded telemetry")
    return events


def render(directory):
    events = read_events(directory / "telemetry.jsonl")
    states = [
        e
        for e in events
        if e["topic"] == "state"
        and e["source"] == "px4_sitl"
        and all(isinstance(e[k], (int, float)) and math.isfinite(e[k]) for k in ("x", "y", "z"))
    ]
    if not states:
        raise ValueError("No actual PX4 SITL position samples")
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(axes_class=Axes3D)
    ax.plot([e["y"] for e in states], [e["x"] for e in states], [e["z"] for e in states])
    ax.scatter([0], [0], [0], label="Integration origin")
    ax.set(xlabel="East (m)", ylabel="North (m)", zlabel="Up (m)")
    ax.set_title("Recorded PX4 SITL trajectory")
    ax.legend()
    fig.savefig(directory / "trajectory.png", dpi=150, bbox_inches="tight")
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    channels = (
        ("battery", "soc", "Reported battery fraction"),
        ("wind", "north_mps", "North wind (m/s)"),
        ("decision", "probability_safe_return", "Model safe-return estimate"),
    )
    for ax, (topic, field, label) in zip(axes, channels):
        points = [
            (e["receipt_s"], e[field])
            for e in events
            if e["topic"] == topic and e[field] is not None
        ]
        if points:
            ax.plot(*zip(*points), marker="." if topic == "battery" else None)
            if topic == "battery" and points[-1][0] < events[-1]["receipt_s"] - 3.0:
                ax.axvspan(points[-1][0] + 3.0, events[-1]["receipt_s"], alpha=0.15)
                ax.text(0.98, 0.1, "No fresh battery telemetry", transform=ax.transAxes, ha="right")
        else:
            ax.text(0.5, 0.5, "No recorded samples", transform=ax.transAxes, ha="center")
        ax.set_ylabel(label)
    axes[-1].set_xlabel("Recorder receipt time (s)")
    fig.suptitle("Recorded SITL telemetry (not calibrated flight risk)")
    fig.tight_layout()
    fig.savefig(directory / "telemetry.png", dpi=150, bbox_inches="tight")
    plt.close(fig)

    summary = dict(
        event_counts=dict(Counter(e["topic"] for e in events)),
        position_samples=len(states),
        max_horizontal_m=max(math.hypot(e["x"], e["y"]) for e in states),
        max_altitude_m=max(e["z"] for e in states),
        last_state=states[-1],
        scope="Recorded telemetry only; inspect probe log for verification result.",
    )
    (directory / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    print(json.dumps(render(parser.parse_args().directory), indent=2))
