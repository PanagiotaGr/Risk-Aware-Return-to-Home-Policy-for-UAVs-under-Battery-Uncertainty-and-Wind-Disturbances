"""Estimate the battery state from noisy gauge readings and measured power."""

from __future__ import annotations

import math

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from risk_rth.estimation.battery_state import BayesianBatteryEstimator
from sensor_msgs.msg import BatteryState as RawBattery

from uav_interfaces.msg import BatteryState
from uav_sim.runtime import run


class BatteryEstimator(Node):
    """
    Run the repository's Bayesian estimator on the Gazebo battery.

    The gauge is corrupted with Gaussian noise first. The planner only sees this
    estimate and never the true state of charge. ``capacity_wh`` is the capacity
    the estimator *believes*; the plant may be aged and hold less.
    """

    def __init__(self) -> None:
        """Declare the estimator parameters and connect the topics."""
        super().__init__('battery_estimator')
        self.declare_parameter('capacity_wh', 10.0)
        self.declare_parameter('gauge_noise_std', 0.02)
        self.declare_parameter('gauge_period_s', 1.0)
        self.declare_parameter('health_std', 0.04)
        self.declare_parameter('seed', 7)

        self.capacity_wh = float(self.get_parameter('capacity_wh').value)
        noise = float(self.get_parameter('gauge_noise_std').value)
        self.gauge_period = float(self.get_parameter('gauge_period_s').value)
        self.health_variance = float(self.get_parameter('health_std').value) ** 2
        self.measurement_variance = max(noise**2, 1e-9)
        self.seed = int(self.get_parameter('seed').value)
        self.estimator = None
        self.last_time = None
        self.last_gauge = None

        self.pub = self.create_publisher(BatteryState, '/uav/battery', 10)
        self.create_subscription(
            RawBattery, '/uav/battery_raw', self._battery, qos_profile_sensor_data
        )

    def _battery(self, msg: RawBattery) -> None:
        soc = float(msg.percentage)
        if not math.isfinite(soc):
            return
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.estimator is None:
            self.estimator = BayesianBatteryEstimator(
                initial_soc_mean=soc,
                initial_soc_variance=self.measurement_variance,
                capacity_wh_mean=self.capacity_wh,
                health_variance=self.health_variance,
                measurement_variance=self.measurement_variance,
                seed=self.seed,
            )
            self.last_time = self.last_gauge = now
        dt = now - self.last_time
        if dt < 0.0:
            return
        self.last_time = now
        used_wh = max(0.0, -msg.current) * msg.voltage * dt / 3600.0
        belief = self.estimator.predict(used_wh, dt)
        if now - self.last_gauge >= self.gauge_period:
            self.last_gauge = now
            belief = self.estimator.update(self.estimator.observe(soc))

        out = BatteryState()
        out.header = msg.header
        out.soc = belief.mean_soc
        # Capacity uncertainty is folded in, so the planner's SoC spread covers
        # the uncertainty of the usable energy, not of the gauge alone.
        out.soc_uncertainty = math.sqrt(belief.usable_energy_variance_wh2) / self.capacity_wh
        out.estimated_remaining_energy = belief.usable_energy_mean_wh
        out.voltage_v = float(msg.voltage)
        out.current_a = float(msg.current)
        out.source = 'gazebo_battery_estimate'
        self.pub.publish(out)


def main(args=None) -> None:
    """Run the battery estimator."""
    run(BatteryEstimator, args)


if __name__ == '__main__':
    main()
