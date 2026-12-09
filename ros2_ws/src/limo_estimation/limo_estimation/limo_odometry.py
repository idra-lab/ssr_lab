"""Wheel odometry adapter for the AgileX LIMO: the real-robot counterpart of `sensors`.

The LIMO driver (limo_base) publishes nav_msgs/Odometry on /odom. Its twist holds
the forward speed and yaw rate measured by the wheel encoders, but the driver
leaves the twist covariance empty. This node:

1. republishes (v, omega) on /sensors/velocity with a configurable covariance,
   so the estimators get the same input they get in simulation;
2. integrates those velocities (dead reckoning) and publishes the result on
   /sensors/odometry, to compare drifting odometry against the EKF.

The pose in the driver's /odom is ignored: it lives in the driver's own `odom`
frame, which starts wherever the robot was switched on. Our dead reckoning starts
instead at the first absolute fix on /sensors/pose (the ArUco "GPS"), so that all
trajectories share the same `world` frame defined by the marker map.
"""
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from estimation_core.filters import UnicycleEKF
from estimation_core.ros_utils import (
    TWIST_2D, POSE_2D, covariance_6x6,
    odometry_message, stamp_seconds, yaw_from_quaternion)
from estimation_core.spin import spin_node


class LimoOdometry(Node):
    def __init__(self):
        super().__init__('limo_odometry')
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        # Noise std of the driver's velocity readings, per message. The driver does
        # not report them: tune by driving straight / turning in place and looking
        # at how the odometry drifts against the ArUco fixes.
        speed_std = float(self.declare_parameter('speed_std', 0.05).value)        # [m/s]
        yaw_rate_std = float(self.declare_parameter('yaw_rate_std', 0.05).value)  # [rad/s]
        if speed_std <= 0 or yaw_rate_std <= 0:
            raise ValueError('speed_std and yaw_rate_std must be positive')
        # Input covariance Sigma_u, diagonal: the driver gives no correlation information.
        self.velocity_cov = np.diag([speed_std**2, yaw_rate_std**2])
        self.odometry = None  # dead-reckoning integrator, created at the first fix
        self.last_time = None
        self.velocity_pub = self.create_publisher(TwistWithCovarianceStamped, '/sensors/velocity', 10)
        self.odometry_pub = self.create_publisher(Odometry, '/sensors/odometry', 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 50)
        self.create_subscription(PoseWithCovarianceStamped, '/sensors/pose', self.on_fix, 10)

    def on_fix(self, msg):
        """First absolute fix: start dead reckoning there. Later fixes are ignored here."""
        if self.odometry is not None:
            return
        p = msg.pose.pose
        start = [p.position.x, p.position.y, yaw_from_quaternion(p.orientation)]
        self.odometry = UnicycleEKF(start, process_std=0.0)
        # Initial uncertainty = uncertainty of that fix; from here on it only grows.
        R = np.array(msg.pose.covariance).reshape(6, 6)
        self.odometry.P = R[np.ix_(POSE_2D, POSE_2D)].copy()
        self.last_time = stamp_seconds(msg.header.stamp)
        self.get_logger().info(f'Dead reckoning started at x={start[0]:.2f} y={start[1]:.2f} '
                               f'yaw={start[2]:.2f} (first ArUco fix)')

    def on_odom(self, msg):
        velocity = np.array([msg.twist.twist.linear.x, msg.twist.twist.angular.z])
        # 1. Forward the encoder reading to the estimators, now with a covariance.
        out = TwistWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.twist.twist.linear.x, out.twist.twist.angular.z = float(velocity[0]), float(velocity[1])
        out.twist.covariance = covariance_6x6(self.velocity_cov, TWIST_2D)
        self.velocity_pub.publish(out)
        # 2. Dead reckoning, once the start pose is known.
        if self.odometry is None:
            return
        time = stamp_seconds(msg.header.stamp)
        dt = time - self.last_time
        if dt <= 0:
            return
        self.odometry.predict(dt, velocity, self.velocity_cov)
        self.last_time = time
        self.odometry_pub.publish(odometry_message(msg.header.stamp, 'odom_base_link',
                                                   self.odometry.x, self.odometry.P,
                                                   velocity, self.velocity_cov))


# Entry point declared in setup.py: `ros2 run limo_estimation limo_odometry`.
def main(args=None):
    spin_node(LimoOdometry, args)
