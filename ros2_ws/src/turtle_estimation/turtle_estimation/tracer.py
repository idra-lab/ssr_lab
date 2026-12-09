"""Live matplotlib window: true path, GPS readings, wheel odometry and filter estimate."""
import signal
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import matplotlib.pyplot as plt
from turtle_estimation.plotter import STYLE, LABELS

# turtlesim world size [units].
WORLD = 11.09
# Number of GPS readings drawn (only the latest, older ones would hide the paths).
SHOWN_FIXES = 40


class Tracer(Node):
    def __init__(self):
        super().__init__('tracer')
        # Which estimate to draw: 'kf' or 'ekf'.
        self.estimator = self.declare_parameter('estimator', 'ekf').value
        # Recorded points: name -> list of x and list of y.
        self.xs = {'reference': [], 'measured': [], 'odometry': [], 'estimate': []}
        self.ys = {'reference': [], 'measured': [], 'odometry': [], 'estimate': []}
        self.create_subscription(Pose, '/turtle1/pose', self.on_truth, 100)
        self.create_subscription(PoseWithCovarianceStamped, '/sensors/pose', self.on_gps, 100)
        self.create_subscription(Odometry, '/sensors/odometry', self.on_odometry, 100)
        self.create_subscription(Odometry, f'/{self.estimator}/odometry', self.on_estimate, 100)

    def add(self, name, x, y):
        self.xs[name].append(x)
        self.ys[name].append(y)

    def on_truth(self, msg):
        self.add('reference', msg.x, msg.y)

    def on_gps(self, msg):
        self.add('measured', msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_odometry(self, msg):
        self.add('odometry', msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_estimate(self, msg):
        self.add('estimate', msg.pose.pose.position.x, msg.pose.pose.position.y)


def make_window(estimator):
    """Create the figure with one line per series and a current-position marker."""
    fig, ax = plt.subplots(num=f'{estimator.upper()}: live trajectory', figsize=(7, 7),
                           constrained_layout=True)
    lines = {}
    for name in ['reference', 'measured', 'odometry', 'estimate']:
        label = LABELS[name].replace('ESTIMATOR', estimator.upper())
        lines[name], = ax.plot([], [], label=label, **STYLE[name])
    current_pose, = ax.plot([], [], linestyle='none', marker='o', markersize=9,
                            color=lines['reference'].get_color(), markeredgecolor='white',
                            markeredgewidth=1.5, zorder=10)
    ax.set_xlim(0, WORLD)
    ax.set_ylim(0, WORLD)
    ax.set_aspect('equal')
    ax.grid(True, color='#e4e4e4')
    ax.set_xlabel('x [units]')
    ax.set_ylabel('y [units]')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=2, fontsize=9)
    return fig, lines, current_pose


# Entry point: `ros2 run turtle_estimation tracer`.
def main(args=None):
    rclpy.init(args=args)
    node = Tracer()
    fig, lines, current_pose = make_window(node.estimator)
    plt.show(block=False)
    try:
        # Loop until Ctrl+C or until the window is closed.
        while rclpy.ok() and plt.fignum_exists(fig.number):
            # Handle the incoming messages for 0.05 s.
            end = time.time() + 0.05
            while time.time() < end and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.01)
            # Update the drawn lines with all the points received.
            for name in lines:
                xs = node.xs[name]
                ys = node.ys[name]
                if name == 'measured':
                    xs = xs[-SHOWN_FIXES:]
                    ys = ys[-SHOWN_FIXES:]
                lines[name].set_data(xs, ys)
            current_pose.set_data(node.xs['reference'][-1:], node.ys['reference'][-1:])
            # Redraw the window and process its events (resize, close...).
            fig.canvas.draw_idle()
            fig.canvas.flush_events()
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C: leave the loop.
        pass
    except RuntimeError:
        # Ctrl+C while waiting for messages may raise RuntimeError. Real error only if ROS still runs.
        if rclpy.ok():
            raise
    finally:
        # `ros2 launch` sends Ctrl+C twice: ignore the second one while cleaning up.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        plt.close('all')
        node.destroy_node()
        rclpy.try_shutdown()
