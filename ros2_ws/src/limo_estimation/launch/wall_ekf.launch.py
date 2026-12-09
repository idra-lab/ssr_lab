"""LIMO: EKF with wheel odometry as input and a side wall seen by the LiDAR as measurement.

Motion (straight_line, open loop): parallel to the wall, s(t) = A sin(2 pi t / T), then stop.
EKF state [x, y, theta] in the wall frame (x along the wall), unicycle with input (v, omega):
    x_k = x + v cos(theta) dt,   y_k = y + v sin(theta) dt,   theta_k = theta + omega dt
Measurement from the LiDAR wall fit: z = [y, theta] (x sent with variance 1e6: not measured).
Nodes: limo_sensors (LIMO -> /sensors/* topics) + the shared ekf node of estimation_core.
x is not observable: its uncertainty grows.

Run (robot parallel to a wall, 0.3-1.5 m away, free space +-A ahead and behind):
    ros2 launch limo_estimation wall_ekf.launch.py [pilot:=false] [plots:=false]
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
    config = str(Path(get_package_share_directory("limo_estimation")) / "config" / "wall_ekf.yaml")
    # Print the node output in this terminal, unbuffered.
    common = dict(output="screen", emulate_tty=True)
    return LaunchDescription([
        # pilot:=false -> drive the robot yourself (keep it parallel to the wall).
        DeclareLaunchArgument("pilot", default_value="true"),
        # plots:=false -> no matplotlib plots on Ctrl+C (e.g. on the robot, without a display).
        DeclareLaunchArgument("plots", default_value="true"),
        # LIMO /odom and /scan -> /sensors/velocity, /sensors/pose, /sensors/odometry (wall frame).
        Node(package="limo_estimation", executable="limo_sensors", name="limo_sensors",
             parameters=[config], **common),
        # The same EKF node used with turtlesim.
        Node(package="estimation_core", executable="ekf", name="ekf",
             parameters=[config], **common),
        # Plots on Ctrl+C; sigterm_timeout keeps it alive while the plot windows are open.
        Node(package="limo_estimation", executable="wall_plotter", name="wall_plotter",
             parameters=[config], sigterm_timeout="3600",
             condition=IfCondition(LaunchConfiguration("plots")), **common),
        # Pilot, started after 5 s: the filter has found the wall before the robot moves.
        TimerAction(period=5.0, actions=[
            Node(package="limo_estimation", executable="straight_line", name="straight_line",
                 parameters=[config], condition=IfCondition(LaunchConfiguration("pilot")), **common),
        ]),
    ])
