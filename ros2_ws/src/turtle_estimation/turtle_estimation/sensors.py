"""Virtual sensors computed from the true turtlesim pose.

/sensors/velocity  noisy (v, omega) from the wheel encoders, every turtlesim step
/sensors/odometry  dead reckoning: the noisy velocity integrated (drifts)
/sensors/pose      noisy GPS pose, at pose_rate Hz
"""
import math
import numpy as np
from rclpy.node import Node
from rclpy.time import Time
from turtlesim.msg import Pose
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from estimation_core.filters import UnicycleEKF
from estimation_core.ros_utils import POSE_2D, TWIST_2D, covariance_6x6, odometry_message, set_yaw
from estimation_core.spin import spin_node
from turtle_estimation.gps import GPS


class Sensors(Node):
    def __init__(self):
        super().__init__('sensors')
        # Parameters (values in config/params.yaml).
        seed = self.declare_parameter('seed', 7).value
        pose_rate = self.declare_parameter('pose_rate', 5.0).value
        position_std = self.declare_parameter('position_std', 0.15).value
        heading_std = self.declare_parameter('heading_std', 0.08).value
        self.r = self.declare_parameter('wheel_radius', 0.1).value
        self.L = self.declare_parameter('wheel_base', 0.5).value
        self.wheel_std = self.declare_parameter('wheel_speed_std', 1.0).value
        self.sim_dt = self.declare_parameter('sim_dt', 0.016).value
        # Random numbers: the same seed gives the same noise every run.
        self.rng = np.random.default_rng(seed)
        self.gps = GPS(pose_rate, position_std, heading_std, self.rng)
        # Wheel speeds (right, left) -> (v, omega):
        #   v = r (wR + wL) / 2,   omega = r (wR - wL) / L
        self.J = self.r * np.array([[0.5, 0.5],
                                    [1 / self.L, -1 / self.L]])
        # Covariance of the noisy (v, omega): wheel noise mapped through J.
        self.velocity_cov = self.wheel_std**2 * self.J @ self.J.T
        # Dead reckoning: an EKF that only predicts, created at the first pose.
        self.odometry = None
        # Previous true pose, to know if the turtle drives backwards.
        self.previous = None
        # Time of the first pose [s] and number of poses received.
        self.start_time = None
        self.steps = 0
        self.velocity_pub = self.create_publisher(TwistWithCovarianceStamped, '/sensors/velocity', 10)
        self.odometry_pub = self.create_publisher(Odometry, '/sensors/odometry', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/sensors/pose', 10)
        # turtlesim publishes the true pose every 16 ms.
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)

    def on_pose(self, truth):
        """For every true pose: publish encoders, odometry and (sometimes) GPS."""
        # Simulation time: turtlesim moves exactly sim_dt per pose, even when it runs
        # slower than real time, so time = start + steps * sim_dt.
        if self.start_time is None:
            self.start_time = self.get_clock().now().nanoseconds * 1e-9
        time = self.start_time + self.steps * self.sim_dt
        self.steps += 1
        stamp = Time(seconds=time).to_msg()
        # Encoders.
        velocity = self.read_encoders(truth)
        self.publish_velocity(stamp, velocity)
        # Dead reckoning.
        if self.odometry is None:
            # Start exactly at the true pose, with zero uncertainty.
            self.odometry = UnicycleEKF([truth.x, truth.y, truth.theta], process_std=0.0)
            self.odometry.P = np.zeros((3, 3))
        else:
            self.odometry.predict(self.sim_dt, velocity, self.velocity_cov)
        self.odometry_pub.publish(odometry_message(stamp, 'odom_base_link', self.odometry.x,
                                                   self.odometry.P, velocity, self.velocity_cov))
        # GPS: None when no reading is due.
        z = self.gps.read(time, truth.x, truth.y, truth.theta)
        if z is not None:
            self.publish_gps(stamp, z)

    def read_encoders(self, truth):
        """True (v, omega) -> noisy wheel speeds -> noisy (v, omega)."""
        # turtlesim gives the speed without sign: make it negative when moving backwards.
        v = truth.linear_velocity
        if self.previous is not None:
            dx = truth.x - self.previous.x
            dy = truth.y - self.previous.y
            if dx * math.cos(truth.theta) + dy * math.sin(truth.theta) < 0:
                v = -v
        self.previous = truth
        omega = truth.angular_velocity
        # Standing still: the encoders read exactly zero.
        if v == 0 and omega == 0:
            return np.zeros(2)
        # Wheel speeds that produce (v, omega) (inverse of J).
        wheels = np.array([v + omega * self.L / 2, v - omega * self.L / 2]) / self.r
        # Encoder noise on each wheel.
        wheels = wheels + self.rng.normal(0, self.wheel_std, 2)
        # Back to (v, omega), now noisy.
        return self.J @ wheels

    def publish_velocity(self, stamp, velocity):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        msg.twist.twist.linear.x = float(velocity[0])
        msg.twist.twist.angular.z = float(velocity[1])
        msg.twist.covariance = covariance_6x6(self.velocity_cov, TWIST_2D)
        self.velocity_pub.publish(msg)

    def publish_gps(self, stamp, z):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'world'
        msg.pose.pose.position.x = float(z[0])
        msg.pose.pose.position.y = float(z[1])
        set_yaw(msg.pose.pose.orientation, float(z[2]))
        msg.pose.covariance = covariance_6x6(self.gps.covariance, POSE_2D)
        self.pose_pub.publish(msg)


# Entry point: `ros2 run turtle_estimation sensors`.
def main(args=None):
    spin_node(Sensors, args)
