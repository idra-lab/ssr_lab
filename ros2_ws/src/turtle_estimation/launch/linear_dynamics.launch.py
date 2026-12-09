"""Lecture 1: linear Kalman filter on turtlesim.

Motion (straight_line, open loop): no turning, s(t) = A sin(2 pi t / T).
KF state [x, y, vx, vy], measurement z = [x, y] from the GPS. Model by kf.sensors:
    gps:            p_k = p + v dt + a dt^2/2,   v_k = v + a dt,   a ~ N(0, sigma_a^2)
    encoders, both: p_k = p + d v_enc dt,        d = [cos(theta0), sin(theta0)]

Run: ros2 launch turtle_estimation linear_dynamics.launch.py [pilot:=false] [plots:=false]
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
        # Linear Kalman filter.
        Node(package="estimation_core", executable="kf", name="kf",
             parameters=[config], **common),
        # Live matplotlib view.
        Node(package="turtle_estimation", executable="tracer", name="tracer",
             parameters=[{"estimator": "kf"}], **common),
        # Plots on Ctrl+C; sigterm_timeout keeps it alive while the plot windows are open.
        Node(package="turtle_estimation", executable="plotter", name="plotter",
             parameters=[{"estimator": "kf"}], sigterm_timeout="3600",
             condition=IfCondition(LaunchConfiguration("plots")), **common),
        # Pilot, started after 3 s so the windows are open before the turtle moves.
        TimerAction(period=3.0, actions=[
            Node(package="turtle_estimation", executable="straight_line", name="straight_line",
                 parameters=[config], condition=IfCondition(LaunchConfiguration("pilot")), **common),
        ]),
    ])
