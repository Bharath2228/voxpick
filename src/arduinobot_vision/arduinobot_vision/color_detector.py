from arduinobot_vision.block_detector import BlockDetector
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from message_filters import Subscriber, TimeSynchronizer
import numpy as np
import rclpy
from rclpy.node import Node
import rclpy.time
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


def camera_axes(transform):
    """Return the camera's axes (as a rotation matrix) and position in base_link."""
    def move(*point_in_camera):
        point = PointStamped()
        point.point.x, point.point.y, point.point.z = point_in_camera
        moved = do_transform_point(point, transform).point
        return np.array([moved.x, moved.y, moved.z])
    position = move(0.0, 0.0, 0.0)
    axes = [move(*axis) - position
            for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))]
    return np.stack(axes, axis=1), position


class ColorDetector(Node):
    """Publishes the middle of the top face of every block the camera sees, in base_link."""

    def __init__(self):
        super().__init__('color_detector')

        self.camera_matrix = None
        self.create_subscription(
            CameraInfo, '/arduinobot/top_camera/camera_info', self.camera_info_callback, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.bridge = CvBridge()

        self.red_pub = self.create_publisher(PoseStamped, '/detected_objects/red', 10)
        self.blue_pub = self.create_publisher(PoseStamped, '/detected_objects/blue', 10)
        self.green_pub = self.create_publisher(PoseStamped, '/detected_objects/green', 10)
        self.yellow_pub = self.create_publisher(PoseStamped, '/detected_objects/yellow', 10)

        self.declare_parameter('red_range1_low', [0, 100, 100])
        self.declare_parameter('red_range1_high', [10, 255, 255])
        self.declare_parameter('red_range2_low', [170, 100, 100])
        self.declare_parameter('red_range2_high', [180, 255, 255])
        self.declare_parameter('blue_range_low', [100, 100, 100])
        self.declare_parameter('blue_range_high', [130, 255, 255])
        self.declare_parameter('green_range_low', [40, 100, 100])
        self.declare_parameter('green_range_high', [80, 255, 255])
        self.declare_parameter('yellow_range_low', [20, 100, 100])
        self.declare_parameter('yellow_range_high', [35, 255, 255])
        self.declare_parameter('min_contour_area', 800)
        self.declare_parameter('max_contour_area', 10000)
        self.declare_parameter('table_x_bounds', [-0.75, 0.75])
        self.declare_parameter('table_y_bounds', [0.8, 2.2])

        self.table_x_bounds = self.get_parameter('table_x_bounds').value
        self.table_y_bounds = self.get_parameter('table_y_bounds').value

        self.detector = BlockDetector(
            red_ranges=(
                (np.array(self.get_parameter('red_range1_low').value),
                 np.array(self.get_parameter('red_range1_high').value)),
                (np.array(self.get_parameter('red_range2_low').value),
                 np.array(self.get_parameter('red_range2_high').value)),
            ),
            blue_range=(
                np.array(self.get_parameter('blue_range_low').value),
                np.array(self.get_parameter('blue_range_high').value)
            ),
            green_range=(
                np.array(self.get_parameter('green_range_low').value),
                np.array(self.get_parameter('green_range_high').value)),
            yellow_range=(
                np.array(self.get_parameter('yellow_range_low').value),
                np.array(self.get_parameter('yellow_range_high').value)
            ),
            min_contour_area=self.get_parameter('min_contour_area').value,
            max_contour_area=self.get_parameter('max_contour_area').value,
        )

        self.publishers_by_color = {
            'red': self.red_pub,
            'blue': self.blue_pub,
            'green': self.green_pub,
            'yellow': self.yellow_pub,
        }

        self.depth_sync = TimeSynchronizer([
            Subscriber(self, Image, '/arduinobot/top_camera/image'),
            Subscriber(self, Image, '/arduinobot/top_camera/depth_image'),
        ], 5)
        self.depth_sync.registerCallback(self.picture_callback)

    def camera_info_callback(self, msg):
        self.camera_matrix = msg.k

    def camera_to_base(self, frame_id):
        """Transform from the camera to base_link, or None if the camera isn't ready."""
        if self.camera_matrix is None:
            self.get_logger().warn('No camera_info yet', throttle_duration_sec=5.0)
            return None
        try:
            return self.tf_buffer.lookup_transform('base_link', frame_id, rclpy.time.Time())
        except TransformException as error:
            self.get_logger().warn(f'No camera position yet: {error}', throttle_duration_sec=5.0)
            return None

    def picture_callback(self, image_msg, depth_msg):
        camera_to_base = self.camera_to_base(image_msg.header.frame_id)
        if camera_to_base is None:
            return
        hsv = cv2.cvtColor(
            self.bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8'), cv2.COLOR_BGR2HSV)
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')
        rotation, position = camera_axes(camera_to_base)

        blocks = []
        for color, contours in self.detector.detect_contours(hsv).items():
            for contour in contours:
                top = self.detector.measure_top(
                    contour, depth, self.camera_matrix, rotation, position)
                if top is not None and self.on_table(top[0], top[1]):
                    blocks.append((color, top))

        for color, top in self.detector.uncovered(blocks):
            block = PoseStamped()
            block.header.stamp = image_msg.header.stamp
            block.header.frame_id = 'base_link'
            block.pose.position.x, block.pose.position.y, block.pose.position.z = top
            self.publishers_by_color[color].publish(block)

    def on_table(self, x, y):
        x_min, x_max = self.table_x_bounds
        y_min, y_max = self.table_y_bounds
        return x_min <= x <= x_max and y_min <= y <= y_max


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
