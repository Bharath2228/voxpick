import json
import math
import os
from pathlib import Path
import subprocess
import threading

from arduinobot_vision import product_network
from arduinobot_vision.color_detector import camera_axes
from arduinobot_vision.products import measure_product, PRODUCTS
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from message_filters import Subscriber, TimeSynchronizer
import rclpy
from rclpy.node import Node
import rclpy.time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


class ProductDetector(Node):
    """
    Finds the products on the table with the trained network and the depth camera.

    Publishes the middle of each product's top in base_link. The orientation is a turn about
    z: the direction in which the gripper has to close its fingers.
    """

    def __init__(self):
        super().__init__('product_detector')
        # Relative paths start at the folder that the launch command was given in
        self.declare_parameter('network', 'runs/products_640/weights/best.pt')
        self.declare_parameter('python', '.venv/bin/python')
        self.declare_parameter('table_top', 0.4)
        self.declare_parameter('table_x_bounds', [-0.75, 0.75])
        self.declare_parameter('table_y_bounds', [0.5, 1.7])
        self.table_top = self.get_parameter('table_top').value
        self.x_bounds = self.get_parameter('table_x_bounds').value
        self.y_bounds = self.get_parameter('table_y_bounds').value

        self.network = self.start_network()
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.create_subscription(
            CameraInfo, '/arduinobot/top_camera/camera_info', self.camera_info_callback, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publishers_by_product = {
            product: self.create_publisher(PoseStamped, f'/detected_objects/{product}', 10)
            for product in PRODUCTS}

        self.newest = None  # the network is slower than the camera, so it skips pictures
        self.picture_ready = threading.Event()
        self.pictures = TimeSynchronizer([
            Subscriber(self, Image, '/arduinobot/top_camera/image'),
            Subscriber(self, Image, '/arduinobot/top_camera/depth_image'),
        ], 5)
        self.pictures.registerCallback(self.picture_callback)
        threading.Thread(target=self.work, daemon=True).start()

    def start_network(self):
        network = Path(self.get_parameter('network').value).expanduser().absolute()
        # Not resolve(): that would follow the link in .venv to the system's Python
        python = Path(self.get_parameter('python').value).expanduser().absolute()
        for path in (network, python):
            if not path.exists():
                raise FileNotFoundError(
                    f'{path} is missing. Start the launch in the workspace folder, and see '
                    '"Order packing" in the README for how to train the network')
        environment = {name: value for name, value in os.environ.items() if name != 'PYTHONPATH'}
        environment.update(PYTHONNOUSERSITE='1', YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false',
                           YOLO_CONFIG_DIR=str(python.parent.parent))
        return subprocess.Popen([python, product_network.__file__, network], env=environment,
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def camera_info_callback(self, msg):
        self.camera_matrix = msg.k

    def picture_callback(self, image_msg, depth_msg):
        self.newest = image_msg, depth_msg
        self.picture_ready.set()

    def work(self):
        while True:
            self.picture_ready.wait()
            self.picture_ready.clear()
            try:
                self.find_products(*self.newest)
            except (BrokenPipeError, json.JSONDecodeError):
                self.get_logger().fatal('The network has stopped, see the error above')
                os._exit(1)  # sort_server then reports that the detector is missing

    def find_products(self, image_msg, depth_msg):
        if self.camera_matrix is None:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link', image_msg.header.frame_id, rclpy.time.Time())
        except TransformException as error:
            self.get_logger().warn(f'No camera position yet: {error}', throttle_duration_sec=5.0)
            return
        rotation, position = camera_axes(transform)
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')

        for product, corners in self.ask_network(image_msg):
            measured = measure_product(product, corners, depth, self.camera_matrix, rotation,
                                       position, self.table_top)
            if measured is None:
                continue
            (x, y, z), angle = measured
            if not (self.x_bounds[0] <= x <= self.x_bounds[1]
                    and self.y_bounds[0] <= y <= self.y_bounds[1]):
                continue
            pose = PoseStamped()
            pose.header.stamp = image_msg.header.stamp
            pose.header.frame_id = 'base_link'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            pose.pose.orientation.z = math.sin(angle / 2)
            pose.pose.orientation.w = math.cos(angle / 2)
            self.publishers_by_product[product].publish(pose)

    def ask_network(self, image_msg):
        picture = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
        self.network.stdin.write(f'{image_msg.width} {image_msg.height}\n'.encode())
        self.network.stdin.write(picture.tobytes())
        self.network.stdin.flush()
        return [(product, corners)
                for product, _, corners in json.loads(self.network.stdout.readline())]


def main(args=None):
    rclpy.init(args=args)
    node = ProductDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.network.terminate()


if __name__ == '__main__':
    main()
