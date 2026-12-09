"""Lecture 2: extended Kalman filter on turtlesim.

Motion (figure_eight, open loop): constant v, omega = +-omega_0, switched every circle.
Unicycle model, state [x, y, theta], input (v, omega) from the wheel encoders:
    x_k = x + v cos(theta) dt,   y_k = y + v sin(theta) dt,   theta_k = theta + omega dt
Jacobians: F = [[1, 0, -v sin(theta) dt], [0, 1, v cos(theta) dt], [0, 0, 1]]
           G = [[cos(theta) dt, 0], [sin(theta) dt, 0], [0, dt]]
Measurement z = [x, y, theta] from GPS + compass, H = I.

Run: ros2 launch turtle_estimation nonlinear_dynamics.launch.py [pilot:=false] [plots:=false]
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Parameter file: every node reads the section with its own name.
    config = str(Path(get_package_share_directory("turtle_estimation")) / "config" / "params.yaml")
    # Print the node output in this terminal, unbuffered.
    common = dict(output="screen", emulate_tty=True)
    return LaunchDescription([
        # pilot:=false -> drive the turtle yourself (e.g. turtle_teleop_key).
        DeclareLaunchArgument("pilot", default_value="true"),
        # plots:=false -> no matplotlib plots on Ctrl+C.
        DeclareLaunchArgument("plots", default_value="true"),
        # Simulator, window scaled 2x (1000x1000 pixels).
        Node(package="turtlesim", executable="turtlesim_node", name="turtlesim",
             additional_env={"QT_SCALE_FACTOR": "2"}),
        # Noisy encoders, wheel odometry and GPS from the true pose.
        Node(package="turtle_estimation", executable="sensors", name="sensors",
             parameters=[config], **common),
        # Extended Kalman filter.
        Node(package="estimation_core", executable="ekf", name="ekf",
             parameters=[config], **common),
        # Live matplotlib view.
        Node(package="turtle_estimation", executable="tracer", name="tracer",
             parameters=[{"estimator": "ekf"}], **common),
        # Plots on Ctrl+C; sigterm_timeout keeps it alive while the plot windows are open.
        Node(package="turtle_estimation", executable="plotter", name="plotter",
             parameters=[{"estimator": "ekf"}], sigterm_timeout="3600",
             condition=IfCondition(LaunchConfiguration("plots")), **common),
        # Pilot, started after 3 s so the windows are open before the turtle moves.
        TimerAction(period=3.0, actions=[
            Node(package="turtle_estimation", executable="figure_eight", name="figure_eight",
                 parameters=[config], condition=IfCondition(LaunchConfiguration("pilot")), **common),
        ]),
    ])
