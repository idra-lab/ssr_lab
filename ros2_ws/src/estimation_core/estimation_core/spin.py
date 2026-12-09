"""Run a node until Ctrl+C, then shut ROS down cleanly (Humble and Jazzy)."""
import signal
import rclpy
from rclpy.executors import ExternalShutdownException


def spin_node(node_class, args=None):
    """Start ROS, create node_class(), run it until Ctrl+C, clean up.

    Returns the node, so the data it collected can still be used afterwards.
    """
    rclpy.init(args=args)
    node = node_class()
    try:
        # Run the callbacks (subscriptions, timers) until shutdown.
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Normal exit: Ctrl+C in a terminal, or shutdown requested by `ros2 launch`.
        pass
    except RuntimeError:
        # Humble: Ctrl+C while reading a message may raise RuntimeError. Real error only if ROS still runs.
        if rclpy.ok():
            raise
    finally:
        # `ros2 launch` sends Ctrl+C twice: ignore the second one while cleaning up.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        # Like shutdown(), but no error if ROS is already shut down.
        rclpy.try_shutdown()
    return node
