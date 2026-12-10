"""LIMO sensors -> the same /sensors/* topics as turtlesim, in the wall frame.

Wall frame: x along the wall (forward), y to the left, origin at the robot start position.
    /sensors/velocity  (v, omega) from the wheel odometry twist      -> EKF prediction
    /sensors/pose      y and theta from a line fitted to the wall    -> EKF correction
                       (the wall EKF ignores the placeholder x field)
    /sensors/odometry  raw wheel odometry; its first message is the EKF start pose
The EKF itself is the shared `ekf` node of estimation_core, as in turtlesim.
"""
import math
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from estimation_core.filters import wrap
from estimation_core.ros_utils import (POSE_2D, TWIST_2D, covariance_6x6, odometry_message,
                                       set_yaw, stamp_seconds, yaw_from_quaternion)
from estimation_core.spin import spin_node


def rotate(angle, p):
    """Rotate the 2-D vector p by angle."""
    c = math.cos(angle)
    s = math.sin(angle)
    return np.array([c * p[0] - s * p[1], s * p[0] + c * p[1]])


class LimoSensors(Node):
    def __init__(self):
        super().__init__('limo_sensors')
        # Side of the wall: +1 left, -1 right; chosen at the first wall found.
        self.side = None
        # True if the LiDAR scan is clockwise (mirrored) instead of the ROS standard.
        self.scan_mirrored = self.declare_parameter('scan_mirrored', False).value
        self.scan_yaw_offset = self.declare_parameter('scan_yaw_offset', 0.0).value
        # LiDAR points used for the wall: farther ones are ignored [m].
        self.max_range = self.declare_parameter('max_range', 3.0).value
        # Minimum number of points for a wall fit.
        self.min_points = self.declare_parameter('min_points', 20).value
        # Noise std of the LiDAR wall distance [m] and wall angle [rad].
        lidar_distance_std = self.declare_parameter('lidar_distance_std', 0.02).value
        lidar_angle_std = self.declare_parameter('lidar_angle_std', 0.02).value
        # Noise std of the odometry speed [m/s] and yaw rate [rad/s].
        speed_std = self.declare_parameter('speed_std', 0.05).value
        yaw_rate_std = self.declare_parameter('yaw_rate_std', 0.05).value
        # Covariances sent with the messages: LiDAR (y, theta) and input (v, omega).
        self.lidar_cov = np.diag([lidar_distance_std**2, lidar_angle_std**2])
        self.velocity_cov = np.diag([speed_std**2, yaw_rate_std**2])
        # Wall frame, defined at the first wall fit: distance from the wall at start [m],
        # start position in the odometry frame, angle of the wall frame in it.
        self.d0 = None
        self.p0 = None
        self.frame_angle = None
        # Last odometry message.
        self.last_odom = None
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/sensors/pose', 10)
        self.velocity_pub = self.create_publisher(TwistWithCovarianceStamped, '/sensors/velocity', 10)
        self.odometry_pub = self.create_publisher(Odometry, '/sensors/odometry', 10)
        # Sensor QoS: works with both reliable and best-effort publishers.
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info('Waiting for a straight wall on the left or on the right')

    def fit_wall(self, scan, side):
        """Fit a line to the LiDAR points on one side (side = +1 left, -1 right).

        Returns (distance to the wall, angle of the wall in the robot frame) or None.
        The LiDAR is a few cm ahead of the robot centre: ignored here.
        """
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        if self.scan_mirrored:
            angles = -angles
        angles = wrap(angles + self.scan_yaw_offset)
        # Valid points in the side sector: 45..135 deg (left) or -135..-45 deg (right).
        side_angles = side * angles
        keep = (np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < self.max_range)
                & (side_angles > math.radians(45)) & (side_angles < math.radians(135)))
        if np.count_nonzero(keep) < self.min_points:
            return None
        # Points with the LiDAR origin and robot-aligned axes.
        points = np.column_stack([ranges[keep] * np.cos(angles[keep]),
                                  ranges[keep] * np.sin(angles[keep])])
        # Best-fit line through the points: centre + main direction (SVD).
        centre = points.mean(axis=0)
        _, _, axes = np.linalg.svd(points - centre)
        direction = axes[0]
        normal = axes[1]
        # Points too far from the line: not a straight wall.
        if np.std((points - centre) @ normal) > 0.05:
            return None
        # Perpendicular distance from the LiDAR to the line.
        distance = abs(normal @ centre)
        # Wall direction pointing forward (angle in [-90, 90] deg).
        if direction[0] < 0:
            direction = -direction
        angle = math.atan2(direction[1], direction[0])
        return distance, angle

    def on_odom(self, msg):
        """Wheel odometry: publish the velocity and the odometry pose in the wall frame."""
        self.last_odom = msg
        if self.d0 is None:
            return
        velocity = [msg.twist.twist.linear.x, msg.twist.twist.angular.z]
        # Measured (v, omega): the EKF prediction input.
        twist = TwistWithCovarianceStamped()
        twist.header.stamp = msg.header.stamp
        twist.header.frame_id = 'base_link'
        twist.twist.twist.linear.x = float(velocity[0])
        twist.twist.twist.angular.z = float(velocity[1])
        twist.twist.covariance = covariance_6x6(self.velocity_cov, TWIST_2D)
        self.velocity_pub.publish(twist)
        # Odometry pose in the wall frame: shift to the start, rotate by -frame_angle.
        p = msg.pose.pose
        position = rotate(-self.frame_angle, [p.position.x - self.p0[0], p.position.y - self.p0[1]])
        theta = wrap(yaw_from_quaternion(p.orientation) - self.frame_angle)
        odometry = odometry_message(
            msg.header.stamp, 'base_link', [position[0], position[1], theta],
            np.diag([0.0, 0.0, self.lidar_cov[1, 1]]), velocity, self.velocity_cov)
        odometry.header.frame_id = 'wall'
        self.odometry_pub.publish(odometry)

    def on_scan(self, scan):
        """LiDAR scan: publish the measured y and theta."""
        if self.last_odom is None:
            return
        if self.side is None:
            self.start(scan)
            return
        wall = self.fit_wall(scan, self.side)
        if wall is None:
            self.get_logger().warning('No straight wall found', throttle_duration_sec=2.0)
            return
        distance, angle = wall
        msg = PoseWithCovarianceStamped()
        # Stamped with the latest odometry time, not the (older) scan time: the EKF
        # applies it to the current estimate, ignoring the LiDAR latency.
        msg.header.stamp = self.last_odom.header.stamp
        msg.header.frame_id = 'wall'
        # Lateral position (the wall is at y = side * d0); x not measured.
        msg.pose.pose.position.y = self.side * (self.d0 - distance)
        # The wall is seen at `angle` from the robot, so the robot heading is -angle.
        set_yaw(msg.pose.pose.orientation, -angle)
        # Covariance of (y, yaw). The wall EKF uses only these two components.
        msg.pose.covariance = covariance_6x6(self.lidar_cov, [POSE_2D[1], POSE_2D[2]])
        self.pose_pub.publish(msg)

    def start(self, scan):
        """First wall found (left or right; the nearest if both): define the wall frame."""
        walls = []
        for side in (1.0, -1.0):
            wall = self.fit_wall(scan, side)
            if wall is not None:
                walls.append((wall[0], wall[1], side))
        if not walls:
            self.get_logger().warning('No straight wall found', throttle_duration_sec=2.0)
            return
        # Nearest wall: smallest distance.
        distance, angle, self.side = min(walls)
        p = self.last_odom.pose.pose
        # Robot heading with respect to the wall.
        heading = -angle
        self.d0 = distance
        self.p0 = [p.position.x, p.position.y]
        # Odometry yaw = wall-frame heading + angle of the wall frame.
        self.frame_angle = yaw_from_quaternion(p.orientation) - heading
        latency = stamp_seconds(self.last_odom.header.stamp) - stamp_seconds(scan.header.stamp)
        name = 'left' if self.side > 0 else 'right'
        self.get_logger().info(f'Wall on the {name} at {distance:.2f} m, robot heading w.r.t. the wall '
                               f'{math.degrees(heading):+.1f} deg; LiDAR scan {latency * 1000:.0f} ms '
                               'older than the odometry')


# Entry point: `ros2 run limo_estimation limo_sensors`.
def main(args=None):
    spin_node(LimoSensors, args)
