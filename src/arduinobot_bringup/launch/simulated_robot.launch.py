import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

# scene: (Gazebo world, robot settings)
SCENES = {
    "blocks": ("arduinobot_world.sdf", "blocks"),
    "blocks_small": ("blocks_small_world.sdf", "blocks"),
    "order": ("order_world.sdf", "order"),
    "order_mixed": ("order_mixed_world.sdf", "order"),
}


def include(package, launch_file, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), "launch", launch_file)),
        launch_arguments=arguments.items()
    )


def launch_scene(context):
    world, settings = SCENES[LaunchConfiguration("scene").perform(context)]
    return [
        include("arduinobot_description", "gazebo.launch.py", world=world),
        include("arduinobot_controller", "controller.launch.py"),
        include("arduinobot_moveit", "moveit.launch.py", is_sim="True"),
        include("arduinobot_remote", "remote_interface.launch.py", is_sim="True", scene=settings),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "scene",
            default_value="blocks",
            choices=list(SCENES),
            description="blocks: 28 blocks, some stacked; blocks_small: 16 blocks; "
                        "order: 12 standing products; order_mixed: 12 products, some lying"
        ),
        OpaqueFunction(function=launch_scene),
    ])
