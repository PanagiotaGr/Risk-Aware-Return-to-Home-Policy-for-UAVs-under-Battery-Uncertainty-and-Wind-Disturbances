"""Estimate lidar range noise and slow the vehicle down when it grows."""

from __future__ import annotations

import math

import numpy as np
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64


def range_noise_std(ranges, max_range=30.0, window=12, minimum_windows=4):
    """
    Return the range noise standard deviation (m), or None without enough beams.

    The third difference of neighbouring beams cancels smooth surfaces; for
    independent noise it has variance 1 + 9 + 9 + 1 = 20. Curved or cluttered
    surfaces still leave a residue, but they can only add to the noise. So the
    scan is split into windows and a low percentile of their medians is used.
    Distant returns are skipped: they are mostly ground seen at a grazing angle.
    """
    values = np.asarray(ranges, dtype=float)
    values = np.where(np.isfinite(values) & (values < max_range), values, np.nan)
    if values.size < 4:
        return None
    difference = values[3:] - 3.0 * values[2:-1] + 3.0 * values[1:-2] - values[:-3]
    count = difference.size // window
    windows = np.abs(difference[:count * window].reshape(count, window))
    windows = windows[np.all(np.isfinite(windows), axis=1)]
    if len(windows) < minimum_windows:
        return None
    medians = np.median(windows, axis=1)
    return float(1.4826 * np.percentile(medians, 30) / math.sqrt(20.0))


def speed_for_noise(noise, low, high, nominal, minimum):
    """Interpolate linearly between the nominal and the minimum speed."""
    if high <= low:
        raise ValueError('high_noise_std_m must exceed low_noise_std_m')
    fraction = min(1.0, max(0.0, (noise - low) / (high - low)))
    return nominal + fraction * (minimum - nominal)


class LidarNoiseAdaptivePlanner(Node):
    """
    Publish ``/uav/speed_limit`` from the measured lidar noise.

    If ``target_node_name`` is set (for example ``controller_server``), the same
    limit is also written to that Nav2 controller's ``target_parameter``.
    """

    def __init__(self) -> None:
        """Declare the thresholds and connect the scan."""
        super().__init__('lidar_noise_adaptive_planner')
        self.declare_parameter('low_noise_std_m', 0.03)
        self.declare_parameter('high_noise_std_m', 0.15)
        self.declare_parameter('nominal_speed_mps', 8.0)
        self.declare_parameter('minimum_speed_mps', 4.0)
        self.declare_parameter('smoothing', 0.2)
        self.declare_parameter('target_node_name', '')
        self.declare_parameter('target_parameter', 'FollowPath.max_vel_x')

        def number(name):
            return float(self.get_parameter(name).value)

        self.low, self.high = number('low_noise_std_m'), number('high_noise_std_m')
        self.nominal, self.minimum = number('nominal_speed_mps'), number('minimum_speed_mps')
        self.smoothing = min(1.0, max(0.01, number('smoothing')))
        speed_for_noise(0.0, self.low, self.high, self.nominal, self.minimum)

        self.noise = None
        self.announced = None
        self.speed_pub = self.create_publisher(Float64, '/uav/speed_limit', 10)
        self.noise_pub = self.create_publisher(Float64, '/uav/lidar_noise_std', 10)
        self.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)

        self.target_parameter = str(self.get_parameter('target_parameter').value)
        target = str(self.get_parameter('target_node_name').value)
        self.client = (
            self.create_client(SetParameters, f'/{target}/set_parameters') if target else None
        )

    def _scan(self, msg: LaserScan) -> None:
        measured = range_noise_std(msg.ranges)
        if measured is None:
            return
        if self.noise is None:
            self.noise = measured
        self.noise += self.smoothing * (measured - self.noise)
        speed = speed_for_noise(self.noise, self.low, self.high, self.nominal, self.minimum)
        self.noise_pub.publish(Float64(data=self.noise))
        self.speed_pub.publish(Float64(data=speed))
        if self.announced is None or abs(speed - self.announced) > 0.5:
            self.announced = speed
            self.get_logger().info(
                f'Lidar noise {self.noise:.3f} m -> speed limit {speed:.1f} m/s'
            )
            self._set_controller_speed(speed)

    def _set_controller_speed(self, speed) -> None:
        if self.client is None:
            return
        if not self.client.service_is_ready():
            self.get_logger().warning('Target controller is not available.')
            return
        request = SetParameters.Request()
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=speed)
        request.parameters = [Parameter(name=self.target_parameter, value=value)]
        self.client.call_async(request).add_done_callback(self._parameters_set)

    def _parameters_set(self, future) -> None:
        results = future.result().results if future.exception() is None else []
        if not results or not all(result.successful for result in results):
            self.get_logger().warning('The target controller rejected the speed limit.')


def main(args=None) -> None:
    """Run the adaptive speed node."""
    rclpy.init(args=args)
    node = LidarNoiseAdaptivePlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
