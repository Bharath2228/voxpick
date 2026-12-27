import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from arduinobot_vision.training_world import BOXES_TOPIC, camera_view, make_training_world
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def start(context):
    description = get_package_share_directory('arduinobot_description')
    robot = xacro.process_file(
        os.path.join(description, 'urdf', 'arduinobot.urdf.xacro'),
        mappings={'is_ignition': 'False'}).toxml()
    world = Path(tempfile.mkdtemp(prefix='training_world_')) / 'world.sdf'
    world.write_text(make_training_world(
        os.path.join(description, 'worlds', 'order_world.sdf'), robot))

    # Without a window
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '--headless-rendering', '-r', str(world),
             '--physics-engine', 'gz-physics-bullet-featherstone-plugin'], output='screen')
    spawn_robot = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'arduinobot'])
    controllers = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('arduinobot_controller'), 'launch', 'controller.launch.py')))
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/arduinobot/top_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'/{BOXES_TOPIC}@vision_msgs/msg/Detection2DArray'
            '[gz.msgs.AnnotatedAxisAligned2DBox_V'])
    pictures = Node(
        package='arduinobot_vision', executable='training_pictures', output='screen',
        parameters=[{
            'count': ParameterValue(LaunchConfiguration('count'), value_type=int),
            'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
            'camera': camera_view(robot),
            'output': os.path.abspath(
                os.path.expanduser(LaunchConfiguration('output').perform(context)))}])

    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(Path(description).parent)),
        gazebo, controllers, spawn_robot, bridge, pictures,
        RegisterEventHandler(OnProcessExit(target_action=pictures, on_exit=[Shutdown()])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('count', default_value='100', description='Number of pictures'),
        DeclareLaunchArgument('seed', default_value='1', description=(
            'Use another seed for other tables; it is also part of the file names')),
        DeclareLaunchArgument('output', default_value='datasets/products'),
        OpaqueFunction(function=start),
    ])
