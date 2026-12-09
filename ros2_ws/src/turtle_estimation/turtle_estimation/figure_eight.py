"""Open-loop figure eight: one circle to the left, then one to the right, forever.

Commands depend only on time, never on the turtle pose.
"""
import math
from rclpy.node import Node
from geometry_msgs.msg import Twist
from estimation_core.spin import spin_node


class FigureEight(Node):
    def __init__(self):
        super().__init__('figure_eight')
        # Forward speed [units/s] and turn rate [rad/s]: circle radius = v / omega.
        self.v = self.declare_parameter('linear_speed', 1.0).value
        self.omega = self.declare_parameter('angular_speed', 0.6).value
        # Time to drive one full circle (turn by 2 pi) [s].
        self.lap_time = 2 * math.pi / self.omega
        # Time of the first command, set by the first timer call.
        self.start_time = None
        # Velocity commands for turtlesim.
        self.publisher = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        # Send a command every 0.02 s (50 Hz).
        self.create_timer(0.02, self.on_timer)
        self.get_logger().info(f'Figure eight: radius {self.v / self.omega:.2f}, '
                               f'switch every {self.lap_time:.2f} s')

    def on_timer(self):
        # Current time [s].
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
        # Number of circles completed so far.
        lap = int((now - self.start_time) / self.lap_time)
        cmd = Twist()
        cmd.linear.x = self.v
        # Even lap: turn left (+omega). Odd lap: turn right (-omega).
        if lap % 2 == 0:
            cmd.angular.z = self.omega
        else:
            cmd.angular.z = -self.omega
        self.publisher.publish(cmd)


# Entry point: `ros2 run turtle_estimation figure_eight`.
def main(args=None):
    spin_node(FigureEight, args)
