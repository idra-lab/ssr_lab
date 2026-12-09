"""Open-loop straight line: the turtle goes back and forth without turning.

Position along the line s(t) = A sin(w t), so the speed command is v(t) = A w cos(w t).
Commands depend only on time, never on the turtle pose.
"""
import math
from rclpy.node import Node
from geometry_msgs.msg import Twist
from estimation_core.spin import spin_node


class StraightLine(Node):
    def __init__(self):
        super().__init__('straight_line')
        # Half-length of the segment [units]: the turtle moves between -A and +A.
        self.amplitude = self.declare_parameter('amplitude', 4.0).value
        # Duration of one back-and-forth cycle [s].
        period = self.declare_parameter('period', 20.0).value
        # Angular frequency of the oscillation [rad/s].
        self.w = 2 * math.pi / period
        # Time of the first command, set by the first timer call.
        self.start_time = None
        # Velocity commands for turtlesim.
        self.publisher = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        # Send a command every 0.02 s (50 Hz).
        self.create_timer(0.02, self.on_timer)
        self.get_logger().info(f'Straight line: +-{self.amplitude:.1f} units, period {period:.1f} s')

    def on_timer(self):
        # Time since the first command [s].
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
        t = now - self.start_time
        cmd = Twist()
        # Derivative of A sin(w t). Negative speed = drive backwards.
        cmd.linear.x = self.amplitude * self.w * math.cos(self.w * t)
        # Never turn.
        cmd.angular.z = 0.0
        self.publisher.publish(cmd)


# Entry point: `ros2 run turtle_estimation straight_line`.
def main(args=None):
    spin_node(StraightLine, args)
