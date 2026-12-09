"""Open-loop straight line for the LIMO: back and forth, no turning, then stop.

Position along the line s(t) = A sin(w t), speed command v(t) = A w cos(w t).
The robot stops after `cycles` cycles, and on Ctrl+C.
"""
import math
import signal
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist


class StraightLine(Node):
    def __init__(self):
        super().__init__('straight_line')
        # Half-length of the segment [m]: the robot moves between -A and +A.
        self.amplitude = self.declare_parameter('amplitude', 0.5).value
        # Duration of one back-and-forth cycle [s].
        self.period = self.declare_parameter('period', 10.0).value
        # Number of cycles before stopping.
        self.cycles = self.declare_parameter('cycles', 3).value
        # Angular frequency [rad/s].
        self.w = 2 * math.pi / self.period
        # Time of the first command, set by the first timer call.
        self.start_time = None
        # Velocity commands for the LIMO base.
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        # Send a command every 0.02 s (50 Hz).
        self.timer = self.create_timer(0.02, self.on_timer)
        self.get_logger().info(f'Straight line: +-{self.amplitude:.2f} m, period {self.period:.1f} s, '
                               f'max speed {self.amplitude * self.w:.2f} m/s, {self.cycles} cycles')

    def on_timer(self):
        # Wait until the robot base listens: earlier commands would be lost.
        if self.start_time is None and self.publisher.get_subscription_count() == 0:
            return
        # Time since the first command [s].
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
        t = now - self.start_time
        # All cycles done: stop the robot and the timer.
        if t > self.cycles * self.period:
            self.stop()
            self.timer.cancel()
            self.get_logger().info('Done: robot stopped')
            return
        cmd = Twist()
        # Derivative of A sin(w t). Negative speed = drive backwards.
        cmd.linear.x = self.amplitude * self.w * math.cos(self.w * t)
        # Never turn.
        cmd.angular.z = 0.0
        self.publisher.publish(cmd)

    def stop(self):
        # A zero command: a real robot must not keep its last speed.
        for _ in range(5):
            self.publisher.publish(Twist())


# Entry point: `ros2 run limo_estimation straight_line`.
def main(args=None):
    # No ROS signal handler: Ctrl+C raises KeyboardInterrupt, and ROS is still
    # running, so the node can still send the stop command.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Ctrl+C (SIGINT) and `kill` (SIGTERM) both raise KeyboardInterrupt.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = StraightLine()
    try:
        # Wake up every 0.1 s even without callbacks, so Ctrl+C is noticed quickly.
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # `ros2 launch` sends Ctrl+C twice: ignore further signals, the stop must go out.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
