"""QoS profiles compatible with PX4's uXRCE-DDS bridge."""

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def px4_qos_profile() -> QoSProfile:
    """Return the low-latency QoS used for PX4 uORB/DDS topics."""
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
