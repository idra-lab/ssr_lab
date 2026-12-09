"""Compare wheel odometry and LiDAR wall-corrected odometry on the AgileX LIMO."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share = Path(get_package_share_directory("limo_estimation"))
    params = LaunchConfiguration("params")
    return LaunchDescription(
        [
            # Parameter file: wall fitting, filter noise, and trajectory display.
            DeclareLaunchArgument("params", default_value=str(share / "config" / "limo_params.yaml")),
            # Set to false when running on a computer without a display.
            DeclareLaunchArgument("rviz", default_value="true"),
            *[
                Node(
                    package="limo_estimation",
                    executable=name,
                    name=name,
                    parameters=[params],
                    output="screen",
                    # Unbuffered output and ANSI colours under ros2 launch.
                    emulate_tty=True,
                )
                for name in ("lidar_wall_odometry", "paths")
            ],
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", str(share / "rviz" / "limo.rviz")],
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
        ]
    )
