"""Expose bounded diagnostic excerpts without changing flight acceptance."""

from __future__ import annotations

import argparse
from collections import deque
from pathlib import Path

NAMES = {
    "ros2.log",
    "px4_gazebo.log",
    "gcs.log",
    "probe.log",
    "perception.log",
    "perception-ready.log",
    "flight-verifier.log",
    "slam.log",
    "experiment.log",
    "status.txt",
    "perception.json",
}
MARKERS = (
    "startup",
    "battery validity",
    "preflight",
    "pre-flight",
    "arming",
    "armed",
    "denied",
    "ack:",
    "error",
    "warn",
    "failsafe",
    "tracking",
    "timed out",
    "recovery",
    "decision trace",
)


def excerpts(path: Path, limit: int = 35) -> list[str]:
    """Retain the most recent matching lines, or a short tail if none match."""
    matches: deque[str] = deque(maxlen=limit)
    tail: deque[str] = deque(maxlen=min(limit, 10))
    with path.open(encoding="utf-8", errors="replace") as stream:
        for line in stream:
            # Cap individual lines to keep CI log volume bounded.
            line = line.rstrip()[:1200]
            tail.append(line)
            if any(marker in line.lower() for marker in MARKERS):
                matches.append(line)
    if path.suffix == ".json":
        return path.read_text(encoding="utf-8", errors="replace").splitlines()[:limit]
    if path.suffix == ".txt":
        return list(tail)
    return list(matches or tail)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    if not args.directory.is_dir():
        print(f"No diagnostic directory: {args.directory}")
        return
    for path in sorted(args.directory.rglob("*")):
        if path.is_file() and path.name in NAMES:
            print(f"--- {path.relative_to(args.directory)} ---")
            for line in excerpts(path):
                print(line)


if __name__ == "__main__":
    main()
