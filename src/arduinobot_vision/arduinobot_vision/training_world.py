"""Turns order_world.sdf into a world for taking labeled training pictures."""
import math
import xml.etree.ElementTree as ET

from arduinobot_vision.products import PRODUCTS

COPIES = 5  # of each product; the unused ones wait under the floor
WORLD_NAME = 'training_world'
BOXES_TOPIC = 'training/boxes'


def make_training_world(order_world, robot_description):
    """
    Return the world as text.

    order_world is the path of order_world.sdf. robot_description is the robot's URDF, which
    holds the settings of the overhead camera.
    """
    tree = ET.parse(order_world)
    world = tree.getroot().find('world')
    world.set('name', WORLD_NAME)
    for include in world.findall('include'):
        world.remove(include)
    # The arm moves at random here and must not get stuck on anything
    for model in world.findall('model'):
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                link.remove(collision)

    for number, product in enumerate(PRODUCTS, start=1):
        for copy in range(COPIES):
            world.append(ET.fromstring(f"""
                <model name="{product}_{copy}">
                    <static>true</static>
                    <pose>0 0 -5 0 0 0</pose>
                    <link name="link"><visual name="visual"><geometry><mesh>
                        <uri>model://arduinobot_description/models/{product}/meshes/model.obj</uri>
                    </mesh></geometry></visual></link>
                    <plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">
                        <label>{number}</label>
                    </plugin>
                </model>"""))

    world.append(labeling_camera(robot_description))
    return ET.tostring(tree.getroot(), encoding='unicode')


def camera_view(robot_description):
    """Return where the overhead camera is (x, y, z) and its focal length in pixels."""
    robot = ET.fromstring(robot_description)
    camera = robot.find('.//sensor[@name="top_camera_sensor"]/camera')
    origin = robot.find('joint[@name="top_camera_joint"]/origin')
    roll, pitch, yaw = (float(angle) for angle in origin.get('rpy').split())
    if max(abs(roll), abs(pitch - math.pi / 2), abs(yaw)) > 1e-3:
        raise ValueError('The labels only work for a camera that looks straight down')
    fov = float(camera.find('horizontal_fov').text)
    focal = int(camera.find('image/width').text) / 2 / math.tan(fov / 2)
    return [float(value) for value in origin.get('xyz').split()] + [focal]


def labeling_camera(robot_description):
    """Return a camera that sees the same as the robot's and reports a box per product."""
    robot = ET.fromstring(robot_description)
    camera = robot.find('.//sensor[@name="top_camera_sensor"]/camera')
    origin = robot.find('joint[@name="top_camera_joint"]/origin')
    return ET.fromstring(f"""
        <model name="labeling_camera">
            <static>true</static>
            <pose>{origin.get("xyz")} {origin.get("rpy")}</pose>
            <link name="link">
                <sensor name="boxes" type="boundingbox_camera">
                    <always_on>true</always_on>
                    <update_rate>10</update_rate>
                    <topic>{BOXES_TOPIC}</topic>
                    <camera>
                        <box_type>visible_2d</box_type>
                        <horizontal_fov>{camera.find("horizontal_fov").text}</horizontal_fov>
                        <image>
                            <width>{camera.find("image/width").text}</width>
                            <height>{camera.find("image/height").text}</height>
                        </image>
                        <clip><near>0.1</near><far>10</far></clip>
                    </camera>
                </sensor>
            </link>
        </model>""")
