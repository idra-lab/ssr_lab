"""Collect raw and wall-corrected odometry trajectories for RViz."""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Paths(Node):
    def __init__(self):
        super().__init__('paths')
        self.max_poses = self.declare_parameter('max_poses', 3000).value
        self.min_step = self.declare_parameter('min_step', 0.01).value
        self.paths = {}
        sources = {
            'odometry': self.declare_parameter('odom_topic', '/odom').value,
            'corrected': self.declare_parameter('output_topic', '/odom_corrected').value,
        }
        for name, topic in sources.items():
            publisher = self.create_publisher(Path, f'/paths/{name}', 1)
            self.paths[name] = (Path(), publisher)
            self.create_subscription(
                Odometry, topic, lambda msg, n=name: self.on_pose(n, msg),
                qos_profile_sensor_data,
            )

    def on_pose(self, name, msg):
        path, publisher = self.paths[name]
        if path.header.frame_id != msg.header.frame_id:
            path.poses.clear()
        pose = msg.pose.pose
        if path.poses:
            last = path.poses[-1].pose.position
            if (pose.position.x - last.x)**2 + (pose.position.y - last.y)**2 < self.min_step**2:
                return

        path.header = msg.header
        path.poses.append(PoseStamped(header=msg.header, pose=pose))
        if len(path.poses) > self.max_poses:
            del path.poses[0]
        publisher.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = Paths()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
