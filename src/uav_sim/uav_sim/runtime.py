"""Shared entry point for the simulation nodes."""

import rclpy
from rclpy.executors import ExternalShutdownException


def run(node_type, args=None) -> None:
    """Create ``node_type``, spin it until shutdown and clean up."""
    rclpy.init(args=args)
    node = node_type()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    except RuntimeError:
        # rclpy may fail to take a message while the context is shutting down.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
