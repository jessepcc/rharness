"""A simulated Panda arm under the real MoveIt, without a display.

ros2 launch examples/panda.launch.py
python -m rharness --arm examples/panda_arm.json
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

CONTROLLERS = ("joint_state_broadcaster", "panda_arm_controller", "panda_hand_controller")


def generate_launch_description():
    share = Path(get_package_share_directory("moveit_resources_panda_moveit_config"))
    moveit = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/panda.srdf")
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )
    # This package's straight-line planner does not check its paths for collisions. MoveIt's own
    # defaults do, and rharness refuses a planner that does not.
    moveit.planning_pipelines["pilz_industrial_motion_planner"]["response_adapters"] = [
        "default_planning_response_adapters/ValidateSolution"
    ]
    return LaunchDescription(
        [
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--frame-id", "world", "--child-frame-id", "panda_link0"],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[moveit.robot_description],
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[moveit.to_dict()],
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[str(share / "config" / "ros2_controllers.yaml")],
                remappings=[("/controller_manager/robot_description", "/robot_description")],
            ),
            *(
                Node(package="controller_manager", executable="spawner", arguments=[name])
                for name in CONTROLLERS
            ),
        ]
    )
