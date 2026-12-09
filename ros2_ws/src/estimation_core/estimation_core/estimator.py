"""KF / EKF node: predict with /sensors/velocity, correct with /sensors/pose.

Publishes the estimate on /kf/odometry or /ekf/odometry. Never reads the true pose.
"""
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from .filters import LinearKF, UnicycleEKF
from .ros_utils import POSE_2D, covariance_6x6, pose_2d, set_yaw, stamp_seconds, twist_2d
from .spin import spin_node


class Estimator(Node):
    def __init__(self, mode):
        # mode = 'kf' or 'ekf': also the node name, so it reads that section of params.yaml.
        super().__init__(mode)
        self.mode = mode
        # Process noise: acceleration std (KF), additive state noise (EKF).
        self.process_std = self.declare_parameter('process_std', 0.02).value
        # Sensors used: 'both', 'gps' or 'encoders'.
        sensors = self.declare_parameter('sensors', 'both').value
        self.use_gps = sensors in ('both', 'gps')
        self.use_encoders = sensors in ('both', 'encoders')
        # KF with encoders: direction of the straight line [rad] and position noise.
        self.heading = self.declare_parameter('heading', 0.0).value
        self.encoder_process_std = self.declare_parameter('encoder_process_std', 0.02).value
        # EKF without encoders: std of the unknown (v, omega).
        unknown_std = self.declare_parameter('unknown_input_std', [1.0, 1.0]).value
        self.unknown_input_cov = np.diag(np.square(unknown_std))
        # Outlier gate on the GPS (chi-square value, 0 = off).
        gate = self.declare_parameter('gate_threshold', 0.0).value
        self.gate = gate if gate > 0 else None
        self.get_logger().info(f'{mode.upper()} using: {sensors}')
        # The filter is created from the start pose (first /sensors/odometry message).
        self.filter = None
        # Time of the current estimate [s].
        self.last_time = None
        self.publisher = self.create_publisher(Odometry, f'/{mode}/odometry', 10)
        self.init_sub = self.create_subscription(Odometry, '/sensors/odometry', self.on_start_pose, 10)
        self.create_subscription(TwistWithCovarianceStamped, '/sensors/velocity', self.on_velocity, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/sensors/pose', self.on_pose, 10)

    def on_start_pose(self, msg):
        """Create the filter at the start pose, then stop listening to this topic."""
        if self.filter is not None:
            return
        z, cov = pose_2d(msg.pose)
        # Small floor: the turtlesim start pose is exact (zero covariance).
        cov = cov + np.eye(3) * 1e-4
        if self.mode == 'kf':
            heading = self.heading if self.use_encoders else None
            self.filter = LinearKF(z, self.process_std, heading, self.encoder_process_std)
            # Known position uncertainty (the velocity keeps its default).
            self.filter.P[:2, :2] = cov[:2, :2]
        else:
            self.filter = UnicycleEKF(z, self.process_std)
            self.filter.P = cov
        self.last_time = stamp_seconds(msg.header.stamp)
        self.destroy_subscription(self.init_sub)
        self.publish(msg.header.stamp)

    def on_velocity(self, msg):
        """Encoder reading: prediction step."""
        if self.filter is None:
            return
        # Time elapsed since the current estimate.
        time = stamp_seconds(msg.header.stamp)
        dt = time - self.last_time
        if dt <= 0:
            return
        self.last_time = time
        # Measured (v, omega) and its covariance.
        velocity, velocity_cov = twist_2d(msg.twist)
        if self.mode == 'ekf' and not self.use_encoders:
            # No encoders: best guess is zero velocity, with large uncertainty.
            velocity = np.zeros(2)
            velocity_cov = self.unknown_input_cov
        self.filter.predict(dt, velocity, velocity_cov)
        self.publish(msg.header.stamp)

    def on_pose(self, msg):
        """GPS reading: correction step."""
        if self.filter is None or not self.use_gps:
            return
        # The sensors node publishes the velocity first, with the same time stamp:
        # the prediction has already reached the time of this measurement.
        z, R = pose_2d(msg.pose)
        if not self.filter.update(z, R, self.gate):
            self.get_logger().warning('GPS reading rejected by the gate', throttle_duration_sec=2.0)
        self.publish(msg.header.stamp)

    def publish(self, stamp):
        """Publish the estimate and its covariance."""
        x = self.filter.x
        P = self.filter.P
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'world'
        msg.child_frame_id = f'{self.mode}_base_link'
        msg.pose.pose.position.x = float(x[0])
        msg.pose.pose.position.y = float(x[1])
        if self.mode == 'ekf':
            # State [x, y, theta]: full planar pose.
            set_yaw(msg.pose.pose.orientation, float(x[2]))
            msg.pose.covariance = covariance_6x6(P, POSE_2D)
        else:
            # State [x, y, vx, vy]: no heading; velocity in the twist.
            msg.pose.pose.orientation.w = 1.0
            msg.pose.covariance = covariance_6x6(P[:2, :2], [0, 1])
            msg.twist.twist.linear.x = float(x[2])
            msg.twist.twist.linear.y = float(x[3])
            msg.twist.covariance = covariance_6x6(P[2:, 2:], [0, 1])
        self.publisher.publish(msg)


def make_kf():
    return Estimator('kf')


def make_ekf():
    return Estimator('ekf')


# Entry points: `ros2 run estimation_core kf` and `ros2 run estimation_core ekf`.
def main_kf(args=None):
    spin_node(make_kf, args)


def main_ekf(args=None):
    spin_node(make_ekf, args)
