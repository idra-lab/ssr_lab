"""Record the LIMO wall run (topics of limo_sensors and ekf); on Ctrl+C plot y and theta over time.

Reference: y and theta measured by the LiDAR (there is no ground truth).
"""
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from estimation_core.filters import wrap
from estimation_core.plot_style import STYLE
from estimation_core.ros_utils import stamp_seconds, yaw_from_quaternion
from estimation_core.spin import spin_node

class WallPlotter(Node):
    def __init__(self):
        super().__init__('wall_plotter')
        # If not empty, also save the figure as <plot_file>.png.
        self.plot_file = self.declare_parameter('plot_file', '').value
        # Time stamp of the first message [s].
        self.t0 = None
        # Latest (y, theta) of the estimate and of the odometry, compared with each LiDAR reading.
        self.estimate_now = None
        self.odometry_now = None
        # Recorded rows.
        self.estimate = []   # [t, x, y, theta, sigma_x, sigma_y, sigma_theta]
        self.odometry = []   # [t, x, y, theta]
        self.lidar = []      # [t, y, theta, y est, theta est, y odom, theta odom]
        self.create_subscription(Odometry, '/ekf/odometry', self.on_estimate, 100)
        self.create_subscription(Odometry, '/sensors/odometry', self.on_odometry, 100)
        self.create_subscription(PoseWithCovarianceStamped, '/sensors/pose', self.on_lidar, 100)
        self.get_logger().info('Recording: press Ctrl+C to stop and show the plots')

    def time(self, stamp):
        """Seconds since the first message."""
        t = stamp_seconds(stamp)
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def on_estimate(self, msg):
        p = msg.pose.pose
        theta = yaw_from_quaternion(p.orientation)
        cov = msg.pose.covariance
        # Standard deviations: square roots of the diagonal of P (x: 0, y: 7, yaw: 35).
        sigmas = [np.sqrt(cov[0]), np.sqrt(cov[7]), np.sqrt(cov[35])]
        self.estimate.append([self.time(msg.header.stamp), p.position.x, p.position.y, theta]
                             + sigmas)
        self.estimate_now = [p.position.y, theta]

    def on_odometry(self, msg):
        p = msg.pose.pose
        theta = yaw_from_quaternion(p.orientation)
        self.odometry.append([self.time(msg.header.stamp), p.position.x, p.position.y, theta])
        self.odometry_now = [p.position.y, theta]

    def on_lidar(self, msg):
        if self.estimate_now is None or self.odometry_now is None:
            return
        p = msg.pose.pose
        theta = yaw_from_quaternion(p.orientation)
        self.lidar.append([self.time(msg.header.stamp), p.position.y, theta]
                          + self.estimate_now + self.odometry_now)

    def show_plots(self):
        """One figure, two panels sharing the time axis: y and theta. Returns when closed."""
        if len(self.lidar) < 2:
            print('wall_plotter: nothing recorded, no plots')
            return
        import matplotlib.pyplot as plt
        est = np.array(self.estimate)
        odo = np.array(self.odometry)
        lid = np.array(self.lidar)
        # Thin reference line, drawn below the estimate so the estimate stays visible.
        reference = dict(color=STYLE['reference']['color'], linewidth=1.2, zorder=2)
        estimate = dict(STYLE['estimate'], zorder=4)
        # Units for reading: centimetres and degrees.
        cm = 100.0
        deg = 180.0 / np.pi

        # RMS errors with respect to the LiDAR, at the LiDAR times.
        y_rms_odo = np.sqrt(np.mean((lid[:, 5] - lid[:, 1])**2)) * cm
        y_rms_est = np.sqrt(np.mean((lid[:, 3] - lid[:, 1])**2)) * cm
        t_rms_odo = np.sqrt(np.mean(wrap(lid[:, 6] - lid[:, 2])**2)) * deg
        t_rms_est = np.sqrt(np.mean(wrap(lid[:, 4] - lid[:, 2])**2)) * deg
        print('\nRMS error w.r.t. the LiDAR:')
        print(f'  wheel odometry  y {y_rms_odo:.1f} cm   θ {t_rms_odo:.1f} deg')
        print(f'  EKF estimate    y {y_rms_est:.1f} cm   θ {t_rms_est:.1f} deg')

        fig, (ax_y, ax_t) = plt.subplots(2, 1, sharex=True, figsize=(11, 6.5),
                                               num='LIMO: wall EKF', constrained_layout=True)

        # Panel 1: lateral position y, measured by the LiDAR.
        ax_y.plot(lid[:, 0], lid[:, 1] * cm, label='LiDAR', **reference)
        ax_y.plot(odo[:, 0], odo[:, 2] * cm, label=f'wheel odometry (RMS error {y_rms_odo:.1f} cm)',
                  **STYLE['odometry'])
        ax_y.plot(est[:, 0], est[:, 2] * cm, label=f'EKF (RMS error {y_rms_est:.1f} cm)', **estimate)
        ax_y.set_ylabel('y [cm]')
        ax_y.set_title('Lateral offset from the start (y, towards the wall): measured by the LiDAR')
        ax_y.legend(fontsize=9, loc='upper left')

        # Panel 2: heading theta, measured by the LiDAR.
        ax_t.plot(lid[:, 0], lid[:, 2] * deg, label='LiDAR', **reference)
        ax_t.plot(odo[:, 0], odo[:, 3] * deg, label=f'wheel odometry (RMS error {t_rms_odo:.1f} deg)',
                  **STYLE['odometry'])
        ax_t.plot(est[:, 0], est[:, 3] * deg, label=f'EKF (RMS error {t_rms_est:.1f} deg)', **estimate)
        ax_t.set_ylabel('θ [deg]')
        ax_t.set_title('Heading with respect to the wall (θ): measured by the LiDAR')
        ax_t.legend(fontsize=9, loc='upper left')

        ax_t.set_xlabel('time [s]')

        if self.plot_file:
            fig.savefig(f'{self.plot_file}.png', dpi=120)
        print('Close the plot window to exit.')
        plt.show()


# Entry point: `ros2 run limo_estimation wall_plotter`.
def main(args=None):
    # spin_node returns after Ctrl+C; the recorded data is still there to plot.
    plotter = spin_node(WallPlotter, args)
    plotter.show_plots()
