"""Helpers to convert between ROS messages and numpy arrays for a planar robot."""
import math
import numpy as np
from nav_msgs.msg import Odometry

# ROS covariances are 6x6 matrices, ordered (x, y, z, roll, pitch, yaw) for poses
# and (vx, vy, vz, wx, wy, wz) for velocities. Indices of the planar components:
POSE_2D = [0, 1, 5]   # x, y, yaw
TWIST_2D = [0, 5]     # forward speed vx, yaw rate wz
# ROS convention: a huge variance means "not estimated".
UNKNOWN = 1e6


def stamp_seconds(stamp):
    """ROS time stamp (sec + nanosec) -> seconds (float)."""
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quaternion(q):
    """Heading angle (rotation about z) of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def set_yaw(orientation, theta):
    """Write a rotation of theta about z into a quaternion message."""
    orientation.x = 0.0
    orientation.y = 0.0
    orientation.z = math.sin(theta / 2)
    orientation.w = math.cos(theta / 2)


def covariance_6x6(block, indices):
    """Put a small covariance block into a flattened 6x6 ROS covariance.

    Components not in indices get UNKNOWN variance.
    """
    cov = np.eye(6) * UNKNOWN
    cov[np.ix_(indices, indices)] = block
    return cov.ravel().tolist()


def block_from_6x6(covariance, indices):
    """Inverse of covariance_6x6: extract the rows/columns in indices."""
    cov = np.array(covariance).reshape(6, 6)
    return cov[np.ix_(indices, indices)]


def pose_2d(pose_with_covariance):
    """PoseWithCovariance -> (z, R): pose [x, y, theta] and its 3x3 covariance."""
    p = pose_with_covariance.pose
    z = np.array([p.position.x, p.position.y, yaw_from_quaternion(p.orientation)])
    R = block_from_6x6(pose_with_covariance.covariance, POSE_2D)
    return z, R


def twist_2d(twist_with_covariance):
    """TwistWithCovariance -> (u, U): input [v, omega] and its 2x2 covariance."""
    t = twist_with_covariance.twist
    u = np.array([t.linear.x, t.angular.z])
    U = block_from_6x6(twist_with_covariance.covariance, TWIST_2D)
    return u, U


def odometry_message(stamp, child_frame, x, P, velocity, velocity_cov):
    """Odometry message in frame 'world' for pose x = [x, y, theta] and input (v, omega)."""
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = 'world'
    msg.child_frame_id = child_frame
    msg.pose.pose.position.x = float(x[0])
    msg.pose.pose.position.y = float(x[1])
    set_yaw(msg.pose.pose.orientation, float(x[2]))
    msg.pose.covariance = covariance_6x6(P, POSE_2D)
    msg.twist.twist.linear.x = float(velocity[0])
    msg.twist.twist.angular.z = float(velocity[1])
    msg.twist.covariance = covariance_6x6(velocity_cov, TWIST_2D)
    return msg


def quaternion_from_matrix(R):
    """Unit quaternion (x, y, z, w) of a 3x3 rotation matrix (used by the LIMO ArUco node)."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 2 * math.sqrt(trace + 1)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4)
    # Otherwise start from the largest diagonal element (numerically stable).
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = s / 4
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)
