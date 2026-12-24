from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="obstacle_avoider",
            executable="avoider",
            name="obstacle_avoider",
            output="screen",
            parameters=[{"stop_distance": 0.5, "slow_distance": 1.0}],
        )
    ])
