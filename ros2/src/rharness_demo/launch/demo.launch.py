from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(package="rharness_demo", executable="virtual_scene", output="screen"),
        ]
    )
