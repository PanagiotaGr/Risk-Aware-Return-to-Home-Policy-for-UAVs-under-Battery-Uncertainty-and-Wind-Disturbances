"""Generate wind for the Gazebo plant and a noisy onboard estimate of it."""

from __future__ import annotations

from collections import deque
import math

from geometry_msgs.msg import Vector3
import numpy as np
from rclpy.node import Node

from uav_interfaces.msg import WindState
from uav_sim.runtime import run


class GustProcess:
    """Mean wind plus Ornstein-Uhlenbeck gusts and one optional mean shift."""

    def __init__(self, mean, gust_std, gust_time_s, rng, shift_time_s=-1.0, shifted_mean=None):
        """Store the wind statistics; vectors are (north, east) in m/s."""
        if gust_std < 0.0 or gust_time_s <= 0.0:
            raise ValueError('gust_std must be non-negative and gust_time_s positive')
        self.mean = np.asarray(mean, dtype=float)
        self.shifted_mean = self.mean if shifted_mean is None else np.asarray(shifted_mean, float)
        self.shift_time_s = shift_time_s
        self.gust_std = gust_std
        self.gust_time_s = gust_time_s
        self.rng = rng
        self.gust = rng.normal(0.0, gust_std, 2)

    def step(self, time_s, dt) -> np.ndarray:
        """Advance the exact discrete OU process and return the wind vector."""
        decay = math.exp(-dt / self.gust_time_s)
        spread = self.gust_std * math.sqrt(1.0 - decay**2)
        self.gust = decay * self.gust + self.rng.normal(0.0, 1.0, 2) * spread
        shifted = self.shift_time_s >= 0.0 and time_s >= self.shift_time_s
        return (self.shifted_mean if shifted else self.mean) + self.gust


class WindField(Node):
    """Publish true wind to Gazebo and a filtered noisy estimate to the planner."""

    def __init__(self) -> None:
        """Declare the wind parameters and start the 10 Hz process."""
        super().__init__('wind_field')
        self.declare_parameter('mean_north_mps', 0.0)
        self.declare_parameter('mean_east_mps', 0.0)
        self.declare_parameter('gust_std_mps', 0.5)
        self.declare_parameter('gust_time_s', 6.0)
        self.declare_parameter('shift_time_s', -1.0)
        self.declare_parameter('shift_north_mps', 0.0)
        self.declare_parameter('shift_east_mps', 0.0)
        self.declare_parameter('measurement_std_mps', 0.4)
        self.declare_parameter('estimate_window_s', 8.0)
        self.declare_parameter('seed', 7)

        def value(name):
            return self.get_parameter(name).value

        self.period = 0.1
        self.rng = np.random.default_rng([int(value('seed')), 1])
        self.process = GustProcess(
            (value('mean_north_mps'), value('mean_east_mps')),
            float(value('gust_std_mps')),
            float(value('gust_time_s')),
            self.rng,
            float(value('shift_time_s')),
            (value('shift_north_mps'), value('shift_east_mps')),
        )
        self.measurement_std = float(value('measurement_std_mps'))
        window = max(2, int(float(value('estimate_window_s')) / self.period))
        self.samples = deque(maxlen=window)
        self.start = None

        self.truth_pub = self.create_publisher(Vector3, '/uav/wind_truth', 10)
        self.estimate_pub = self.create_publisher(WindState, '/uav/wind', 10)
        self.create_timer(self.period, self._tick)

    def _tick(self) -> None:
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        if self.start is None:
            self.start = now
        elapsed = (now - self.start).nanoseconds * 1e-9
        wind = self.process.step(elapsed, self.period)
        self.truth_pub.publish(Vector3(x=float(wind[1]), y=float(wind[0]), z=0.0))

        self.samples.append(wind + self.rng.normal(0.0, self.measurement_std, 2))
        data = np.asarray(self.samples)
        mean = data.mean(axis=0)
        spread = float(np.sqrt(np.mean(data.var(axis=0)))) if len(data) > 1 else 0.0

        msg = WindState()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'rth_research_ned_xy'
        msg.north_mps = float(mean[0])
        msg.east_mps = float(mean[1])
        msg.std_mps = max(spread, self.measurement_std)
        msg.speed = float(np.hypot(*mean))
        msg.direction = math.degrees(math.atan2(mean[1], mean[0])) % 360.0
        msg.gust_factor = 1.0 + spread / max(msg.speed, 1.0)
        msg.vector_valid = True
        msg.source = 'gazebo_wind_estimate'
        self.estimate_pub.publish(msg)


def main(args=None) -> None:
    """Run the wind field."""
    run(WindField, args)


if __name__ == '__main__':
    main()
