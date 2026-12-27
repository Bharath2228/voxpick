import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    is_sim_arg = DeclareLaunchArgument(
        "is_sim",
        default_value="True"
    )
    is_sim = LaunchConfiguration("is_sim")

    moveit_config = (
        MoveItConfigsBuilder("voxpick", package_name="voxpick_moveit")
        .robot_description(file_path=os.path.join(
            get_package_share_directory("voxpick_description"),
            "urdf",
            "voxpick.urdf.xacro"
            )
        )
        .robot_description_semantic(file_path="config/voxpick.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    mtc_demo_node = Node(
        package="voxpick_remote",
        executable="mtc_demo",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": is_sim}
        ],
    )

    return LaunchDescription([
        is_sim_arg,
        mtc_demo_node,
    ])
