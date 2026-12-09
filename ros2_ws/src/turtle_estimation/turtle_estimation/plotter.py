"""Record the run; on Ctrl+C plot trajectory and position error with matplotlib."""
import math
import numpy as np
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from estimation_core.spin import spin_node

# Style of each series (shared with the tracer): colour, line, marker, drawing order.
STYLE = {
    'reference': dict(color='#257de0', linestyle='-', linewidth=2.0, zorder=4),
    'measured': dict(color='#f47230', linestyle='none', marker='o', markersize=3.5, zorder=2),
    'odometry': dict(color='#f2a600', linestyle='--', linewidth=2.0, zorder=3),
    'estimate': dict(color='#00b894', linestyle='-', linewidth=2.0, zorder=3),
}
# Legend text of each series (ESTIMATOR is replaced by KF or EKF).
LABELS = {
    'reference': 'reference (true pose)',
    'measured': 'GPS (/sensors/pose)',
    'odometry': 'wheel odometry (/sensors/odometry)',
    'estimate': 'ESTIMATOR estimate',
}


class Recorder(Node):
    def __init__(self):
        super().__init__('plotter')
        # Which estimate to record: 'kf' or 'ekf'.
        self.estimator = self.declare_parameter('estimator', 'ekf').value
        # If not empty, also save the figures as <plot_file>_trajectory.png / _error.png.
        self.plot_file = self.declare_parameter('plot_file', '').value
        # Time of the first true pose [s].
        self.t0 = None
        # Last true pose (x, y).
        self.truth = None
        # Recorded rows. reference: [t, x, y]. Others: [t, x, y, error, sigma].
        self.data = {'reference': [], 'measured': [], 'odometry': [], 'estimate': []}
        self.create_subscription(Pose, '/turtle1/pose', self.on_truth, 100)
        self.create_subscription(PoseWithCovarianceStamped, '/sensors/pose', self.on_gps, 100)
        self.create_subscription(Odometry, '/sensors/odometry', self.on_odometry, 100)
        self.create_subscription(Odometry, f'/{self.estimator}/odometry', self.on_estimate, 100)
        self.get_logger().info('Recording: press Ctrl+C to stop and show the plots')

    def now(self):
        """Seconds since the first true pose."""
        return self.get_clock().now().nanoseconds * 1e-9 - self.t0

    def on_truth(self, msg):
        if self.t0 is None:
            self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.truth = (msg.x, msg.y)
        self.data['reference'].append([self.now(), msg.x, msg.y])

    def on_gps(self, msg):
        self.record('measured', msg.pose)

    def on_odometry(self, msg):
        self.record('odometry', msg.pose)

    def on_estimate(self, msg):
        self.record('estimate', msg.pose)

    def record(self, name, pose):
        """Store a pose with its distance from the current true pose."""
        if self.truth is None:
            return
        x = pose.pose.position.x
        y = pose.pose.position.y
        error = math.hypot(x - self.truth[0], y - self.truth[1])
        # Position std reported by the sender: sqrt(Pxx + Pyy).
        sigma = math.sqrt(pose.covariance[0] + pose.covariance[7])
        self.data[name].append([self.now(), x, y, error, sigma])

    def show_plots(self):
        """Draw the figures; returns when their windows are closed."""
        if len(self.data['estimate']) < 2:
            print('plotter: nothing recorded, no plots')
            return
        import matplotlib.pyplot as plt
        name = self.estimator.upper()
        # Lists of rows -> numpy arrays (one row per message).
        d = {}
        for key in self.data:
            if self.data[key]:
                d[key] = np.array(self.data[key])

        # Figure 1: trajectory in the plane, and x(t), y(t).
        fig1, axes = plt.subplot_mosaic([['xy', 'x'], ['xy', 'y']], figsize=(13, 6.5),
                                        num=f'{name}: trajectory', constrained_layout=True)
        for key in d:
            label = LABELS[key].replace('ESTIMATOR', name)
            axes['xy'].plot(d[key][:, 1], d[key][:, 2], label=label, **STYLE[key])
            axes['x'].plot(d[key][:, 0], d[key][:, 1], **STYLE[key])
            axes['y'].plot(d[key][:, 0], d[key][:, 2], **STYLE[key])
        axes['xy'].set_aspect('equal', adjustable='datalim')
        axes['xy'].set_xlabel('x [units]')
        axes['xy'].set_ylabel('y [units]')
        axes['xy'].legend(fontsize=9)
        axes['x'].set_ylabel('x [units]')
        axes['y'].set_ylabel('y [units]')
        axes['y'].set_xlabel('time [s]')

        # Figure 2: position error over time.
        fig2, ax = plt.subplots(figsize=(12, 4.5), num=f'{name}: position error',
                                constrained_layout=True)
        print('\nRMS position error:')
        for key in ['measured', 'odometry', 'estimate']:
            if key not in d:
                continue
            label = LABELS[key].replace('ESTIMATOR', name)
            rms = np.sqrt(np.mean(d[key][:, 3]**2))
            ax.plot(d[key][:, 0], d[key][:, 3], label=f'{label}  RMS {rms:.3f}', **STYLE[key])
            print(f'  {label:<38} {rms:.3f}')
        # The filter's own 2-sigma bound: a consistent filter stays mostly below it.
        est = d['estimate']
        ax.fill_between(est[:, 0], 0, 2 * est[:, 4], color=STYLE['estimate']['color'],
                        alpha=0.15, linewidth=0, label=f'{name} 2σ bound')
        ax.set_ylim(bottom=0)
        ax.set_xlabel('time [s]')
        ax.set_ylabel('position error [units]')
        ax.legend(fontsize=9)

        if self.plot_file:
            fig1.savefig(f'{self.plot_file}_trajectory.png', dpi=120)
            fig2.savefig(f'{self.plot_file}_error.png', dpi=120)
        print('Close the plot windows to exit.')
        plt.show()


# Entry point: `ros2 run turtle_estimation plotter`.
def main(args=None):
    # spin_node returns after Ctrl+C; the recorded data is still there to plot.
    recorder = spin_node(Recorder, args)
    recorder.show_plots()
