from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='turtlesim', executable='turtlesim_node', output='screen'),
        # The keyboard node needs a terminal with interactive input.
        Node(package='turtlesim', executable='turtle_teleop_key', prefix='xterm -e'),
    ])
