"""Record the Gazebo chase camera with live telemetry to an MP4.

Start this first, then launch the simulation with camera:=true. Frames and
telemetry come from the same run; nothing is drawn into the scene itself.
"""

from __future__ import annotations

import argparse
import math
import subprocess

import numpy as np
import rclpy
from PIL import Image as PilImage
from PIL import ImageDraw, ImageFont
from rclpy.node import Node
from sensor_msgs.msg import Image

from uav_interfaces.msg import (
    BatteryState,
    MissionStatus,
    MissionSupervisorDecision,
    UavState,
    WindState,
)

PANEL = (12, 18, 28, 190)
WHITE = (240, 244, 250)
BLUE, ORANGE, GREEN = (70, 160, 255), (255, 140, 50), (70, 200, 110)


class VideoRecorder(Node):
    def __init__(self, options: argparse.Namespace) -> None:
        super().__init__("video_recorder")
        self.options = options
        self.encoder = None
        self.frames = 0
        self.trail: list[tuple[float, float, bool]] = []
        self.latest: dict[str, object] = {}
        self.font = ImageFont.load_default(size=19)
        self.small = ImageFont.load_default(size=15)
        for name, kind, topic in (
            ("state", UavState, "/uav/state"),
            ("battery", BatteryState, "/uav/battery"),
            ("wind", WindState, "/uav/wind"),
            ("status", MissionStatus, "/uav/mission/status"),
            ("decision", MissionSupervisorDecision, "/uav/mission_supervisor/decision"),
        ):
            self.create_subscription(
                kind, topic, lambda msg, key=name: self.latest.__setitem__(key, msg), 10
            )
        self.create_subscription(Image, options.topic, self.on_frame, 100)

    def on_frame(self, msg: Image) -> None:
        if msg.encoding != "rgb8":
            raise ValueError(f"unexpected image encoding {msg.encoding}")
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        frame = PilImage.fromarray(pixels[:, : msg.width * 3].reshape(msg.height, msg.width, 3))
        frame = self.overlay(frame.convert("RGBA"), msg.header.stamp.sec).convert("RGB")
        if self.encoder is None:
            self.encoder = subprocess.Popen(
                f"ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s {msg.width}x{msg.height} "
                f"-r {self.options.fps} -i - -c:v libx264 -crf 24 -pix_fmt yuv420p "
                "-movflags +faststart".split() + [self.options.output],
                stdin=subprocess.PIPE,
            )
        self.encoder.stdin.write(frame.tobytes())
        self.frames += 1
        status = self.latest.get("status")
        if status is not None and status.finished:
            raise SystemExit

    def overlay(self, frame, seconds: int):
        layer = PilImage.new("RGBA", frame.size)
        draw = ImageDraw.Draw(layer)
        state, battery = self.latest.get("state"), self.latest.get("battery")
        wind, decision = self.latest.get("wind"), self.latest.get("decision")
        status = self.latest.get("status")
        if state is None or battery is None or wind is None or status is None:
            return frame
        recovering = bool(status.recovery_reason)
        lines = [
            f"{status.phase}   t = {seconds} s",
            f"Home {state.distance_to_home:5.0f} m    Altitude {state.z:4.1f} m",
            f"Ground speed {math.hypot(state.vx, state.vy):4.1f} m/s    Wind {wind.speed:3.1f} m/s",
            f"Battery {100 * battery.soc:3.0f} % ({battery.estimated_remaining_energy:4.1f} Wh)",
        ]
        if decision is not None:
            # A recovery is latched, so later supervisor output no longer steers.
            text = "Return latched" if recovering else decision.action.replace("_", " ").title()
            if math.isfinite(decision.probability_safe_return):
                text += f"    P(safe) {decision.probability_safe_return:.2f}"
            lines.append(text)
        draw.rounded_rectangle((14, 14, 420, 30 + 25 * len(lines)), 10, fill=PANEL)
        for i, line in enumerate(lines):
            colour = (ORANGE if recovering else BLUE) if i == 0 else WHITE
            draw.text((28, 22 + 25 * i), line, font=self.font, fill=colour)
        self.draw_map(draw, frame.size, state, recovering)
        return PilImage.alpha_composite(frame, layer)

    def draw_map(self, draw, size, state, recovering) -> None:
        """Draw a north-up profile of the flight on the right edge."""
        span = self.options.map_span_m
        left, top, right, bottom = size[0] - 124, 14, size[0] - 14, size[1] - 14
        draw.rounded_rectangle((left, top, right, bottom), 10, fill=PANEL)
        scale = (bottom - top - 50) / span
        centre = (left + right) / 2

        def point(north, east):
            return centre + east * scale, bottom - 28 - north * scale

        if not self.trail or math.dist(self.trail[-1][:2], (state.x, state.y)) > 2.0:
            self.trail.append((state.x, state.y, recovering))
        for a, b in zip(self.trail[:-1], self.trail[1:]):
            offset = 5 if b[2] else 0  # Keep the way back visible beside the way out.
            (x0, y0), (x1, y1) = point(*a[:2]), point(*b[:2])
            draw.line((x0 + offset, y0, x1 + offset, y1), ORANGE if b[2] else BLUE, 3)
        home, here = point(0, 0), point(state.x, state.y)
        draw.ellipse((home[0] - 5, home[1] - 5, home[0] + 5, home[1] + 5), fill=GREEN)
        draw.ellipse((here[0] - 6, here[1] - 6, here[0] + 6, here[1] + 6), fill=WHITE)
        draw.text((left + 34, bottom - 22), "Home", font=self.small, fill=WHITE)
        draw.text((left + 22, top + 5), f"N {span:.0f} m", font=self.small, fill=WHITE)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", help="MP4 file to write")
    parser.add_argument("--fps", type=int, default=40, help="the camera runs at 10 Hz: 40 is 4x")
    parser.add_argument("--topic", default="/uav/chase_camera", help="camera image topic")
    parser.add_argument("--map-span-m", type=float, default=450.0)
    options = parser.parse_args()
    rclpy.init()
    node = VideoRecorder(options)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node.encoder is not None:
            node.encoder.stdin.close()
            node.encoder.wait()
        print(f"Wrote {node.frames} frames to {options.output}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
