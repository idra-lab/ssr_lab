#!/usr/bin/env python3
"""Correct planar wheel odometry using a fixed wall observed by a 2D lidar."""

from bisect import bisect_left
from collections import Counter, deque
from copy import deepcopy
from dataclasses import dataclass
from math import atan2, cos, degrees, sin

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker


def rotation(yaw):
    c, s = cos(yaw), sin(yaw)
    return np.array([[c, -s], [s, c]])


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def yaw_of(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec


def fit_wall(points, rng, threshold, min_inliers, min_length):
    """Fit n · p = d and return the endpoints spanned by the inliers."""
    if len(points) < min_inliers:
        return None

    best = None
    best_count = min_inliers - 1
    for _ in range(100):
        a, b = points[rng.choice(len(points), 2, replace=False)]
        direction = b - a
        length = np.linalg.norm(direction)
        if length < min_length / 2:
            continue
        normal = np.array([-direction[1], direction[0]]) / length
        mask = np.abs((points - a) @ normal) <= threshold
        count = np.count_nonzero(mask)
        if count > best_count:
            best, best_count = points[mask], count

    if best is None:
        return None

    center = best.mean(axis=0)
    _, _, axes = np.linalg.svd(best - center, full_matrices=False)
    direction, normal = axes
    along_wall = (best - center) @ direction
    start, end = along_wall.min(), along_wall.max()
    if end - start < min_length:
        return None
    endpoints = center + np.array([start, end])[:, None] * direction
    return normal, float(normal @ center), endpoints


PLANAR = np.ix_([0, 1, 5], [0, 1, 5])
OTHER_AXES = np.ix_([2, 3, 4], [2, 3, 4])


@dataclass
class PoseEstimate:
    stamp: int
    raw: np.ndarray
    pose: np.ndarray
    covariance: np.ndarray

    def predict(self, stamp, raw, process_noise):
        """Compose the odometry increment with the last estimated pose."""
        delta = raw - self.raw
        displacement = rotation(wrap(self.pose[2] - self.raw[2])) @ delta[:2]
        pose = self.pose + [*displacement, wrap(delta[2])]
        pose[2] = wrap(pose[2])
        jacobian = np.eye(3)
        jacobian[:2, 2] = [-displacement[1], displacement[0]]
        dt = (stamp - self.stamp) * 1e-9
        covariance = jacobian @ self.covariance @ jacobian.T + dt * process_noise
        return PoseEstimate(stamp, raw, pose, covariance)


class LidarWallOdometry(Node):
    def __init__(self):
        super().__init__('lidar_wall_odometry')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('output_topic', '/odom_corrected')
        marker_topic = self.declare_parameter('marker_topic', '/lidar_wall_marker').value
        self.marker_extension = self.declare_parameter('marker_extension', 1.0).value
        if not np.isfinite(self.marker_extension) or self.marker_extension < 0:
            raise ValueError('marker_extension must be finite and nonnegative')
        self.threshold = self.declare_parameter('fit_threshold', 0.03).value
        self.min_inliers = self.declare_parameter('min_inliers', 20).value
        self.min_length = self.declare_parameter('min_wall_length', 0.5).value
        self.distance_gate = self.declare_parameter('distance_gate', 0.30).value
        self.yaw_gate = self.declare_parameter('yaw_gate', 0.20).value
        odom_xy_noise = self.declare_parameter('odom_xy_noise', 0.05).value
        odom_yaw_noise = self.declare_parameter('odom_yaw_noise', 0.10).value
        lidar_distance_std = self.declare_parameter('lidar_distance_std', 0.04).value
        lidar_yaw_std = self.declare_parameter('lidar_yaw_std', 0.04).value
        noise = np.array([odom_xy_noise, odom_yaw_noise, lidar_distance_std, lidar_yaw_std])
        if not np.all(np.isfinite(noise) & (noise > 0)):
            raise ValueError('Odometry and lidar noise parameters must be finite and positive')
        self.process_noise = np.diag([odom_xy_noise**2, odom_xy_noise**2, odom_yaw_noise**2])
        self.measurement_noise = np.diag([lidar_distance_std**2, lidar_yaw_std**2])
        max_gap = self.declare_parameter('max_sync_gap', 0.25).value
        status_period = self.declare_parameter('status_period', 5.0).value
        if not (0 < self.threshold < self.distance_gate
                and self.min_inliers >= 3 and self.min_length > 0
                and 0 < self.yaw_gate < np.pi / 2
                and 0 < max_gap <= 1
                and np.isfinite(status_period) and status_period >= 0):
            raise ValueError('Invalid wall fitting, correction or synchronization parameters')
        self.max_gap_ns = int(max_gap * 1e9)

        input_topic = self.get_parameter('odom_topic').value
        output_topic = self.get_parameter('output_topic').value

        self.rng = np.random.default_rng()
        self.history = deque()
        self.frames = None
        self.pending_scan = None
        self.last_scan_ns = -1
        self.wall = None
        self.stats = Counter()
        self.last_correction = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(Odometry, output_topic, 10)
        self.marker_pub = self.create_publisher(Marker, marker_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry, input_topic, self.on_odom, qos_profile_sensor_data)
        if self.publisher.topic_name == self.odom_sub.topic_name:
            self.destroy_node()
            raise ValueError('Input and output odometry topics must be distinct')
        self.scan_sub = self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value,
            self.on_scan, qos_profile_sensor_data)
        if status_period > 0:
            self.status_timer = self.create_timer(status_period, self.log_status)
        self.get_logger().info(
            f'Listening on {self.scan_sub.topic_name} and {self.odom_sub.topic_name}, '
            f'publishing on {self.publisher.topic_name}')

    def log_status(self):
        stats = self.stats
        message = (
            f'Since last report: scans={stats["scans"]}, '
            f'{self.publisher.topic_name} messages={stats["published"]}, '
            f'wall updates={stats["updates"]}, '
            f'no wall fit={stats["no_fit"]}, rejected by gates={stats["gated"]}, '
            f'unsynchronized scans={stats["unsynced"]}, TF lookup failures={stats["tf"]}'
        )
        if self.last_correction is not None:
            distance, angle = self.last_correction
            message += f', last wall update: normal shift={distance:+.3f} m, yaw={angle:+.2f} deg'
        self.get_logger().info(message)
        stats.clear()
        self.last_correction = None

    def on_scan(self, msg):
        self.stats["scans"] += 1
        stamp = stamp_ns(msg)
        if stamp <= self.last_scan_ns:
            self.stats["unsynced"] += 1
            return
        if self.pending_scan is None or stamp >= stamp_ns(self.pending_scan):
            self.pending_scan = msg
            self.update_from_scan()

    def on_odom(self, msg):
        stamp = stamp_ns(msg)
        frames = (msg.header.frame_id, msg.child_frame_id)
        if not all(frames):
            return
        if frames != self.frames:
            self.frames = frames
            self.history.clear()
            self.last_scan_ns = -1
            self.wall = None
        if self.history and stamp <= self.history[-1].stamp:
            return
        pose = msg.pose.pose
        raw = np.array([pose.position.x, pose.position.y, yaw_of(pose.orientation)])
        if not np.all(np.isfinite(raw)):
            return
        raw_covariance = np.asarray(msg.pose.covariance).reshape(6, 6)
        if self.history:
            estimate = self.history[-1].predict(stamp, raw, self.process_noise)
        else:
            covariance = raw_covariance[PLANAR]
            covariance = (covariance + covariance.T) / 2
            if (not np.all(np.isfinite(covariance)) or not np.any(covariance)
                    or np.linalg.eigvalsh(covariance)[0] < 0):
                covariance = self.process_noise.copy()
            estimate = PoseEstimate(stamp, raw, raw.copy(), covariance)
        self.history.append(estimate)
        while self.history[0].stamp < stamp - 2 * self.max_gap_ns:
            self.history.popleft()
        self.update_from_scan()
        estimate = self.history[-1]

        result = deepcopy(msg)
        corrected = result.pose.pose
        corrected.position.x, corrected.position.y = estimate.pose[:2]
        yaw_offset = wrap(estimate.pose[2] - raw[2])
        q = pose.orientation
        c, s = cos(yaw_offset / 2), sin(yaw_offset / 2)
        corrected.orientation.x = c * q.x - s * q.y
        corrected.orientation.y = c * q.y + s * q.x
        corrected.orientation.z = c * q.z + s * q.w
        corrected.orientation.w = c * q.w - s * q.z
        covariance = np.zeros((6, 6))
        covariance[PLANAR] = estimate.covariance
        rot = np.eye(3)
        rot[1:, 1:] = rotation(yaw_offset)
        covariance[OTHER_AXES] = rot @ raw_covariance[OTHER_AXES] @ rot.T
        result.pose.covariance = covariance.ravel().tolist()
        self.publisher.publish(result)
        self.stats["published"] += 1

    def update_from_scan(self):
        scan = self.pending_scan
        if scan is None or not self.history:
            return
        stamp = stamp_ns(scan)
        if stamp > self.history[-1].stamp:
            return
        index = bisect_left([sample.stamp for sample in self.history], stamp)
        estimate = self.history[index]
        interpolated = estimate.stamp != stamp
        if interpolated:
            if index == 0:
                self.stats["unsynced"] += 1
                self.pending_scan = None
                return
            previous = self.history[index - 1]
            gap = estimate.stamp - previous.stamp
            if gap > self.max_gap_ns:
                self.stats["unsynced"] += 1
                self.pending_scan = None
                return
            fraction = (stamp - previous.stamp) / gap
            delta = estimate.raw - previous.raw
            delta[2] = wrap(delta[2])
            raw = previous.raw + fraction * delta
            estimate = previous.predict(stamp, raw, self.process_noise)

        try:
            points = self.scan_points_in_base(scan)
        except TransformException as exc:
            self.stats["tf"] += 1
            self.get_logger().warning(
                f'TF unavailable for odometry and scan frames: {exc}',
                throttle_duration_sec=5.0)
            return
        self.pending_scan = None
        self.last_scan_ns = stamp
        posterior = self.correct_wall(points, estimate, scan.header.stamp)
        if posterior is None:
            return
        # Apply the scan at its own timestamp, then replay newer odometry increments.
        if interpolated:
            self.history.insert(index, posterior)
        else:
            self.history[index] = posterior
        for newer_index in range(index + 1, len(self.history)):
            newer = self.history[newer_index]
            self.history[newer_index] = self.history[newer_index - 1].predict(
                newer.stamp, newer.raw, self.process_noise)

    def scan_points_in_base(self, scan):
        ranges = np.asarray(scan.ranges, dtype=float)
        indices = np.flatnonzero(
            np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max))
        angles = scan.angle_min + indices * scan.angle_increment
        points = ranges[indices, None] * np.column_stack((np.cos(angles), np.sin(angles)))
        base_frame = self.frames[1]
        if scan.header.frame_id == base_frame:
            return points
        tf = self.tf_buffer.lookup_transform(
            base_frame, scan.header.frame_id, Time.from_msg(scan.header.stamp)).transform
        q = tf.rotation
        # The upper-left block projects lidar-plane points into the base XY plane.
        projected_rotation = np.array([
            [1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2)],
        ])
        return points @ projected_rotation.T + [tf.translation.x, tf.translation.y]

    def publish_wall_marker(self, endpoints, stamp):
        marker = Marker()
        marker.header.frame_id = self.frames[1]
        marker.header.stamp = stamp
        marker.ns = 'lidar_wall'
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.035
        marker.color.r = 0.1
        marker.color.g = 1.0
        marker.color.b = 0.3
        marker.color.a = 1.0
        marker.lifetime.nanosec = 500_000_000

        start, end = endpoints
        direction = (end - start) / np.linalg.norm(end - start)
        extension = self.marker_extension * direction
        marker.points = [
            Point(x=float(x), y=float(y), z=0.03)
            for x, y in (start - extension, end + extension)
        ]
        self.marker_pub.publish(marker)

    def correct_wall(self, points, estimate, stamp):
        xy = estimate.pose[:2]
        base_to_odom = rotation(estimate.pose[2])
        if self.wall is not None:
            wall_normal, wall_distance = self.wall
            signed_distances = (points @ base_to_odom.T + xy) @ wall_normal - wall_distance
            points = points[np.abs(signed_distances) <= self.distance_gate]

        fit = fit_wall(points, self.rng, self.threshold, self.min_inliers, self.min_length)
        if fit is None:
            self.stats["no_fit"] += 1
            return
        normal, distance, endpoints = fit
        self.publish_wall_marker(endpoints, stamp)
        normal = base_to_odom @ normal
        if self.wall is None:
            self.wall = (normal, distance + normal @ xy)
            self.get_logger().info('Reference wall acquired')
            return

        if normal @ wall_normal < 0:
            normal, distance = -normal, -distance
        yaw_error = wrap(atan2(wall_normal[1], wall_normal[0])
                         - atan2(normal[1], normal[0]))
        distance_error = wall_distance - (distance + wall_normal @ xy)
        if abs(yaw_error) > self.yaw_gate or abs(distance_error) > self.distance_gate:
            self.stats["gated"] += 1
            return

        # The wall measures position along its normal and the robot heading.
        observation = np.array([[*wall_normal, 0.0], [0.0, 0.0, 1.0]])
        prior = estimate.covariance
        projected = prior @ observation.T
        innovation_noise = observation @ projected + self.measurement_noise
        gain = np.linalg.solve(innovation_noise, projected.T).T
        correction = gain @ np.array([distance_error, yaw_error])
        pose = estimate.pose + correction
        pose[2] = wrap(pose[2])

        # Joseph form preserves the covariance under finite-precision arithmetic.
        residual = np.eye(3) - gain @ observation
        covariance = residual @ prior @ residual.T + gain @ self.measurement_noise @ gain.T
        covariance = (covariance + covariance.T) / 2
        self.stats["updates"] += 1
        self.last_correction = wall_normal @ correction[:2], degrees(correction[2])
        return PoseEstimate(estimate.stamp, estimate.raw, pose, covariance)


def main():
    rclpy.init()
    try:
        try:
            node = LidarWallOdometry()
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
