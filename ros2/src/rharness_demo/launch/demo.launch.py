from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = {"speed": ("1.0", float), "seed": ("-1", int), "fleet": ("", str)}


def generate_launch_description():
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(name, default_value=d) for name, (d, _) in ARGUMENTS.items()),
            Node(
                package="rharness_demo",
                executable="virtual_site",
                output="screen",
                parameters=[
                    {
                        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                        for name, (_, kind) in ARGUMENTS.items()
                    }
                ],
            ),
        ]
    )
