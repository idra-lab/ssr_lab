"""ArUco "GPS" for the LIMO: absolute robot pose from markers seen by the on-board camera.

ArUco markers are fixed in the room at known poses (the marker map, in the
parameter file). When the camera sees a marker, the robot pose in the world
follows from the chain of transforms

    T_world_base = T_world_marker * inv(T_camera_marker) * inv(T_base_camera)

where T_camera_marker comes from the image, and the other two are known.

The robot moves on a flat floor and the camera is rigidly mounted, so only three
quantities are unknown: x, y and yaw. The node therefore solves a *constrained*
PnP problem: it looks for the planar pose (x, y, yaw) whose predicted marker
corners best match the detected ones (Gauss-Newton on the reprojection error).
The unconstrained OpenCV solutions (IPPE) are only used as starting points. This
removes the classic pose ambiguity of a small square marker seen almost head-on,
and it gives the measurement covariance from the geometry:

    R = pixel_std^2 * (J^T J)^-1,   J = d(corner pixels) / d(x, y, yaw)

Each detected marker produces one geometry_msgs/PoseWithCovarianceStamped on
/sensors/pose, stamped with the image time, exactly like the simulated GPS. The
node also publishes the marker map as static TF frames (world -> aruco_<id>) and
an annotated debug image on /aruco/debug_image.

Frames (all right-handed):
    world           defined by the marker map, z up
    base_link       robot: x forward, y left, z up, origin on the floor
    camera link     camera body: x forward, y left, z up (pose given by parameters)
    camera optical  OpenCV convention: z forward (out of the lens), x right, y down
    marker          OpenCV ArUco convention: origin at the centre, x right, y up,
                    z out of the marker towards the viewer
"""
import array
import math
import cv2
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from estimation_core.ros_utils import POSE_2D, covariance_6x6, quaternion_from_matrix, set_yaw
from estimation_core.spin import spin_node

# Rotation from camera link (x forward, y left, z up) to camera optical frame
# (z forward, x right, y down). Columns = optical axes expressed in the link frame.
R_LINK_OPTICAL = np.array([[0., 0., 1.],
                           [-1., 0., 0.],
                           [0., -1., 0.]])
# Rotation of a wall marker whose normal points along world +x: marker x (right, as
# seen by the viewer) = world +y, marker y (up) = world +z, marker z (normal) = world +x.
R_WALL_MARKER = np.array([[0., 0., 1.],
                          [1., 0., 0.],
                          [0., 1., 0.]])


# ---------------------------------------------------------------- geometry (no ROS)

def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def transform(R, t):
    """4x4 homogeneous transform from rotation R and translation t."""
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def inverse(T):
    """Inverse of a rigid transform: (R, t)^-1 = (R^T, -R^T t)."""
    R, t = T[:3, :3], T[:3, 3]
    return transform(R.T, -R.T @ t)


def base_to_optical(x, y, z, roll, pitch, yaw):
    """T_base_optical from the camera link pose on the robot (URDF-style x y z roll pitch yaw)."""
    R_base_link = rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)
    return transform(R_base_link, [x, y, z]) @ transform(R_LINK_OPTICAL, [0, 0, 0])


def world_to_marker(x, y, z, yaw):
    """T_world_marker for a marker on a vertical wall, centre at (x, y, z), normal heading yaw."""
    return transform(rot_z(yaw) @ R_WALL_MARKER, [x, y, z])


def marker_corners(length):
    """3-D corners of a square marker in its own frame, in ArUco order (TL, TR, BR, BL)."""
    h = length / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def planar_base(pose):
    """T_world_base of a robot standing on the floor at planar pose (x, y, yaw)."""
    return transform(rot_z(pose[2]), [pose[0], pose[1], 0.0])


def planar_pose(T_world_base):
    """Planar robot pose (x, y, yaw): drop height, roll and pitch."""
    R, t = T_world_base[:3, :3], T_world_base[:3, 3]
    # Yaw of the robot x axis projected on the floor plane.
    return np.array([t[0], t[1], math.atan2(R[1, 0], R[0, 0])])


def corners_in_optical(pose, T_world_marker, T_base_optical, corners_3d):
    """Marker corners expressed in the camera optical frame, for a robot at planar pose."""
    T_optical_marker = inverse(planar_base(pose) @ T_base_optical) @ T_world_marker
    return corners_3d @ T_optical_marker[:3, :3].T + T_optical_marker[:3, 3]


def reprojection_residuals(pose, T_world_marker, T_base_optical, corners_3d, image_points, K, D):
    """Predicted minus detected corner pixels (8 values), or None if behind the camera."""
    points = corners_in_optical(pose, T_world_marker, T_base_optical, corners_3d)
    if np.any(points[:, 2] < 0.05):
        return None
    # Points are already in the optical frame: zero rotation and translation.
    projected, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), K, D)
    return (projected.reshape(4, 2) - image_points).ravel()


def refine_planar_pose(pose, T_world_marker, T_base_optical, corners_3d, image_points, K, D,
                       iterations=15):
    """Constrained PnP: Gauss-Newton on (x, y, yaw) minimising the reprojection error.

    Returns (pose, rms reprojection error [px], J^T J) or None if it fails.
    The Jacobian J (8x3) is computed by finite differences.
    """
    args = (T_world_marker, T_base_optical, corners_3d, image_points, K, D)
    pose = np.array(pose, dtype=np.float64)
    eps = np.array([1e-6, 1e-6, 1e-6])

    def jacobian(p, r0):
        J = np.zeros((8, 3))
        for i in range(3):
            step = np.zeros(3)
            step[i] = eps[i]
            r = reprojection_residuals(p + step, *args)
            if r is None:
                return None
            J[:, i] = (r - r0) / eps[i]
        return J

    for _ in range(iterations):
        r = reprojection_residuals(pose, *args)
        J = None if r is None else jacobian(pose, r)
        if J is None:
            return None
        # Gauss-Newton step: least-squares solution of J * delta = -r.
        delta = np.linalg.lstsq(J, -r, rcond=None)[0]
        pose += delta
        pose[2] = math.atan2(math.sin(pose[2]), math.cos(pose[2]))
        if np.linalg.norm(delta) < 1e-8:
            break
    r = reprojection_residuals(pose, *args)
    J = None if r is None else jacobian(pose, r)
    if J is None:
        return None
    rms = float(np.sqrt(np.mean(np.sum(r.reshape(4, 2)**2, axis=1))))
    return pose, rms, J.T @ J


def make_detector(dictionary_name):
    """Return detect(gray) -> (corners, ids) for both OpenCV ArUco APIs.

    OpenCV >= 4.7 uses the ArucoDetector class; 4.2-4.6 use module functions.
    Sub-pixel corner refinement is switched on: recent OpenCV versions default to
    none, and integer corners on a 40-pixel marker make the pose much worse.
    """
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, dictionary_name))
    if hasattr(aruco, 'ArucoDetector'):
        parameters = aruco.DetectorParameters()
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        detector = aruco.ArucoDetector(dictionary, parameters)
        return lambda gray: detector.detectMarkers(gray)[:2]
    parameters = aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=parameters)[:2]


# Number of bytes per pixel and conversion to grayscale for common ROS encodings.
ENCODINGS = {
    'mono8': (1, None), '8uc1': (1, None),
    'bgr8': (3, cv2.COLOR_BGR2GRAY), 'rgb8': (3, cv2.COLOR_RGB2GRAY),
    'bgra8': (4, cv2.COLOR_BGRA2GRAY), 'rgba8': (4, cv2.COLOR_RGBA2GRAY),
    'yuv422': (2, cv2.COLOR_YUV2GRAY_UYVY), 'uyvy': (2, cv2.COLOR_YUV2GRAY_UYVY),
    'yuyv': (2, cv2.COLOR_YUV2GRAY_YUY2), 'yuv422_yuy2': (2, cv2.COLOR_YUV2GRAY_YUY2),
}


def image_to_gray(msg):
    """sensor_msgs/Image -> grayscale numpy array, without cv_bridge."""
    encoding = msg.encoding.lower()
    if encoding not in ENCODINGS:
        raise ValueError(f'unsupported image encoding {msg.encoding!r}')
    channels, conversion = ENCODINGS[encoding]
    # Rows may be padded: msg.step is the row length in bytes, keep only width * channels.
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    pixels = rows[:, :msg.width * channels]
    if channels == 1:
        return np.ascontiguousarray(pixels)
    pixels = pixels.reshape(msg.height, msg.width, channels)
    return cv2.cvtColor(pixels, conversion)


# ---------------------------------------------------------------------- ROS node

class ArucoLocalizer(Node):
    def __init__(self):
        super().__init__('aruco_localizer')
        image_topic = self.declare_parameter('image_topic', '/camera/color/image_raw').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/color/camera_info').value
        self.detect = make_detector(self.declare_parameter('dictionary', 'DICT_4X4_50').value)
        # Side length of the black square of the printed markers [m].
        self.corners_3d = marker_corners(float(self.declare_parameter('marker_length', 0.15).value))
        # Marker map: parallel lists, one entry per marker. Yaw is the direction the
        # marker faces (its normal), e.g. pi for a marker on a wall facing world -x.
        ids = list(self.declare_parameter('marker_ids', [0]).value)
        columns = [list(self.declare_parameter(f'marker_{k}', [v]).value)
                   for k, v in (('x', 2.0), ('y', 0.0), ('z', 0.30), ('yaw', math.pi))]
        if any(len(c) != len(ids) for c in columns):
            raise ValueError('marker_ids, marker_x, marker_y, marker_z, marker_yaw must have equal length')
        self.markers = {int(i): world_to_marker(*pose) for i, *pose in zip(ids, *columns)}
        # Camera mounting on the robot (camera link frame, URDF convention).
        mount = [float(self.declare_parameter(f'camera_{k}', v).value) for k, v in
                 (('x', 0.084), ('y', 0.0), ('z', 0.30), ('roll', 0.0), ('pitch', 0.0), ('yaw', 0.0))]
        self.T_base_optical = base_to_optical(*mount)
        # Measurement noise: std of the detected corner positions [px]. The covariance
        # of (x, y, yaw) follows from it through the reprojection Jacobian.
        self.pixel_std = float(self.declare_parameter('pixel_std', 1.0).value)
        # Errors the Jacobian does not see (calibration, marker map, camera mounting),
        # added in quadrature to the diagonal.
        self.min_std_xy = float(self.declare_parameter('min_std_xy', 0.01).value)    # [m]
        self.min_std_yaw = float(self.declare_parameter('min_std_yaw', 0.01).value)  # [rad]
        self.max_distance = float(self.declare_parameter('max_distance', 2.5).value)
        self.max_reprojection = float(self.declare_parameter('max_reprojection_error', 2.0).value)
        self.debug = bool(self.declare_parameter('publish_debug_image', True).value)
        self.K = self.D = None  # camera intrinsics, from camera_info
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/sensors/pose', 10)
        self.debug_pub = self.create_publisher(Image, '/aruco/debug_image', 1)
        self.create_subscription(CameraInfo, info_topic, self.on_info, 10)
        # Queue of 1: if processing is slower than the camera, skip frames instead of lagging.
        self.create_subscription(Image, image_topic, self.on_image, 1)
        self.publish_marker_tf()
        self.get_logger().info(f'Watching {image_topic} for markers {sorted(self.markers)}')

    def publish_marker_tf(self):
        """Static TF world -> aruco_<id>, so RViz can show the marker map."""
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        transforms = []
        for marker_id, T in self.markers.items():
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = 'world'
            tf.child_frame_id = f'aruco_{marker_id}'
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = \
                (float(v) for v in T[:3, 3])
            q = tf.transform.rotation
            q.x, q.y, q.z, q.w = (float(v) for v in quaternion_from_matrix(T[:3, :3]))
            transforms.append(tf)
        self.tf_broadcaster.sendTransform(transforms)

    def on_info(self, msg):
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if K[0, 0] <= 0:
            self.get_logger().warning('camera_info has no calibration (fx = 0)', throttle_duration_sec=5.0)
            return
        D = np.array(msg.d, dtype=np.float64)
        self.K, self.D = K, (D if D.size else None)  # no distortion model: pass None to OpenCV

    def on_image(self, msg):
        if self.K is None:
            self.get_logger().warning('Waiting for camera_info ...', throttle_duration_sec=5.0)
            return
        try:
            gray = image_to_gray(msg)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        corners, ids = self.detect(gray)
        debug = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR) if self.debug else None
        for marker_corners_2d, marker_id in zip(corners, [] if ids is None else ids.ravel()):
            self.process_marker(msg.header.stamp, int(marker_id), marker_corners_2d.reshape(4, 2), debug)
        if debug is not None:
            self.publish_debug(msg.header, debug)

    def estimate(self, marker_id, image_points):
        """Planar robot pose, its covariance and the marker distance from one detection."""
        T_world_marker = self.markers[marker_id]
        image_points = image_points.astype(np.float64)
        # Starting points: the two unconstrained IPPE solutions, flattened to the floor.
        count, rvecs, tvecs, _ = cv2.solvePnPGeneric(self.corners_3d, image_points, self.K, self.D,
                                                     flags=cv2.SOLVEPNP_IPPE_SQUARE)
        starts = []
        for rvec, tvec in zip(rvecs[:count], tvecs[:count]):
            T_optical_marker = transform(cv2.Rodrigues(rvec)[0], tvec.ravel())
            starts.append(planar_pose(T_world_marker @ inverse(T_optical_marker) @ inverse(self.T_base_optical)))
        if count:
            # Extra start that ignores the IPPE rotation (unreliable for a marker seen exactly
            # head-on): robot facing the marker, marker centre where IPPE put it.
            yaw = math.atan2(T_world_marker[1, 2], T_world_marker[0, 2]) + math.pi
            centre_in_base = (self.T_base_optical @ np.append(tvecs[0].ravel(), 1.0))[:2]
            starts.append(np.array([*(T_world_marker[:2, 3] - rot_z(yaw)[:2, :2] @ centre_in_base), yaw]))
        best = None
        for start in starts:
            result = refine_planar_pose(start, T_world_marker, self.T_base_optical, self.corners_3d,
                                        image_points, self.K, self.D)
            if result is not None and (best is None or result[1] < best[1]):
                best = result
        if best is None or best[1] > self.max_reprojection:
            return None  # no pose explains the detected corners well enough
        pose, _, JtJ = best
        distance = float(np.linalg.norm(corners_in_optical(
            pose, T_world_marker, self.T_base_optical, self.corners_3d).mean(axis=0)))
        if distance > self.max_distance:
            return None
        # Linearised least squares: covariance of the estimate = sigma_px^2 (J^T J)^-1.
        R = self.pixel_std**2 * np.linalg.inv(JtJ)
        R += np.diag([self.min_std_xy**2, self.min_std_xy**2, self.min_std_yaw**2])
        return pose, R, distance

    def process_marker(self, stamp, marker_id, image_points, debug):
        known = marker_id in self.markers
        color = (0, 200, 0) if known else (0, 0, 255)  # green: in the map, red: unknown
        if debug is not None:
            cv2.polylines(debug, [image_points.astype(np.int32)], True, color, 2)
            cv2.putText(debug, str(marker_id), tuple(int(v) for v in image_points[0]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        if not known:
            return
        result = self.estimate(marker_id, image_points)
        if result is None:
            return
        pose, R, distance = result
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'world'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(pose[0]), float(pose[1])
        set_yaw(msg.pose.pose.orientation, float(pose[2]))
        msg.pose.covariance = covariance_6x6(R, POSE_2D)
        self.pose_pub.publish(msg)
        if debug is not None:
            cv2.putText(debug, f'id {marker_id}: d={distance:.2f}m x={pose[0]:.2f} y={pose[1]:.2f} '
                        f'yaw={pose[2]:.2f} sx={math.sqrt(R[0, 0]):.3f}',
                        (10, 25 + 25 * (marker_id % 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

    def publish_debug(self, header, image):
        msg = Image()
        msg.header = header
        msg.height, msg.width = image.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        # array('B') is the fast path for uint8[] fields; plain bytes are checked element by element.
        msg.data = array.array('B', image.tobytes())
        self.debug_pub.publish(msg)


# Entry point declared in setup.py: `ros2 run limo_estimation aruco_localizer`.
def main(args=None):
    spin_node(ArucoLocalizer, args)
