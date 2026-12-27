import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    is_sim_arg = DeclareLaunchArgument(
        "is_sim",
        default_value="True"
    )
    is_sim = LaunchConfiguration("is_sim")

    # The table differs between the two Gazebo worlds
    scene_arg = DeclareLaunchArgument(
        "scene",
        default_value="blocks",
        choices=["blocks", "order"],
        description="blocks for the block world, order for order_world.sdf"
    )
    scene_params = [
        get_package_share_directory("arduinobot_remote"),
        "/config/scene_", LaunchConfiguration("scene"), ".yaml"
    ]

    moveit_config = (
        MoveItConfigsBuilder("arduinobot", package_name="arduinobot_moveit")
        .robot_description(file_path=os.path.join(
            get_package_share_directory("arduinobot_description"),
            "urdf",
            "arduinobot.urdf.xacro"
            )
        )
        .robot_description_semantic(file_path="config/arduinobot.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    task_server_params = os.path.join(
        get_package_share_directory("arduinobot_remote"),
        "config",
        "task_server_params.yaml"
    )

    task_server_node = Node(
        package="arduinobot_remote",
        executable="task_server_node",
        parameters=[
            moveit_config.to_dict(),
            task_server_params,
            ParameterFile(scene_params),
            {"use_sim_time": is_sim}
        ],
    )

    alexa_interface_node = Node(
        package="arduinobot_remote",
        executable="alexa_interface.py",
        parameters=[{"use_sim_time": is_sim}],

    )

    color_detector_params = os.path.join(
        get_package_share_directory("arduinobot_vision"),
        "config",
        "color_detector_params.yaml"
    )

    # Blocks are found by color, products by the trained network
    order_scene = EqualsSubstitution(LaunchConfiguration("scene"), "order")

    color_detector_node = Node(
        package="arduinobot_vision",
        executable="color_detector",
        parameters=[color_detector_params, ParameterFile(scene_params), {"use_sim_time": is_sim}],
        # cv_bridge is built against the system NumPy 1.x, so ignore any newer
        # NumPy/OpenCV installed with pip in ~/.local
        additional_env={"PYTHONNOUSERSITE": "1"},
        condition=UnlessCondition(order_scene),
    )

    product_detector_node = Node(
        package="arduinobot_vision",
        executable="product_detector",
        parameters=[ParameterFile(scene_params), {"use_sim_time": is_sim}],
        additional_env={"PYTHONNOUSERSITE": "1"},
        condition=IfCondition(order_scene),
    )

    sort_server_node = Node(
        package="arduinobot_remote",
        executable="sort_server",
        parameters=[ParameterFile(scene_params), {"use_sim_time": is_sim}],
    )

    command_interpreter_node = Node(
        package="arduinobot_remote",
        executable="command_interpreter.py",
        parameters=[ParameterFile(scene_params), {"use_sim_time": is_sim}],
    )

    return LaunchDescription([
        is_sim_arg,
        scene_arg,
        task_server_node,
        alexa_interface_node,
        color_detector_node,
        product_detector_node,
        sort_server_node,
        command_interpreter_node,
    ])
