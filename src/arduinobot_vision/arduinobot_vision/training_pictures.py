"""Takes labeled pictures of random tables, for training the product detector."""
import math
from pathlib import Path
import random
import subprocess

from arduinobot_vision.products import footprint_radius, PRODUCTS, resting_pose, top_corners
from arduinobot_vision.training_world import BOXES_TOPIC, COPIES, WORLD_NAME
from builtin_interfaces.msg import Duration
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from vision_msgs.msg import Detection2DArray

TABLE_TOP = 0.4
GAP = 0.01              # at least this much between two products
LYING_SHARE = 0.5       # of the products; the others stand
MIN_BOX_SIDE = 12       # pixels; less than that is only a sliver behind the arm
MIN_VISIBLE = 0.25      # share of a product that must show, or it gets no label
SETTLE_TIME = 1.5       # simulated seconds for the arm to reach its pose
SERVICE_ATTEMPTS = 5
ARM_JOINTS = ['joint_1', 'joint_2', 'joint_3', 'wrist_joint',
              'gripper_roll_joint']
VALIDATION_SHARE = 0.15  # pictures kept apart to check the detector with


class TrainingPictures(Node):

    def __init__(self):
        super().__init__('training_pictures')
        self.declare_parameter('count', 100)
        self.declare_parameter('seed', 1)
        self.declare_parameter('output', 'datasets/products')
        self.declare_parameter('camera', [0.0, 1.3, 2.2, 935.0])  # x, y, z, focal length
        self.camera = self.get_parameter('camera').value
        self.count = self.get_parameter('count').value
        self.seed = self.get_parameter('seed').value
        self.output = Path(self.get_parameter('output').value).expanduser()
        self.random = random.Random(self.seed)

        self.image = None
        self.boxes = None
        self.on_table = []      # (product, corners of its top, box in the picture)
        self.create_subscription(Image, '/arduinobot/top_camera/image', self.on_image, 1)
        self.create_subscription(Detection2DArray, f'/{BOXES_TOPIC}', self.on_boxes, 1)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)

    def on_image(self, msg):
        self.image = msg

    def on_boxes(self, msg):
        self.boxes = msg

    @staticmethod
    def seconds(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def run(self):
        for folder in ('images', 'labels'):
            for part in ('train', 'val'):
                (self.output / folder / part).mkdir(parents=True, exist_ok=True)
        names = ''.join(f'  {number}: {name}\n' for number, name in enumerate(PRODUCTS))
        (self.output / 'data.yaml').write_text(  # tells YOLO what is where
            f'path: {self.output.resolve()}\ntrain: images/train\nval: images/val\n'
            f'names:\n{names}')
        self.get_logger().info('Waiting for the cameras and the arm')
        while rclpy.ok() and (self.image is None or self.boxes is None
                              or self.arm.get_subscription_count() == 0):
            rclpy.spin_once(self, timeout_sec=0.5)

        for number in range(self.count):
            self.arrange_table()
            self.change_light()
            self.move_arm()
            image, boxes = self.take_picture()
            self.save(number, image, boxes)
            if (number + 1) % 20 == 0:
                self.get_logger().info(f'{number + 1} of {self.count} pictures')
        self.get_logger().info(f'Done, saved in {self.output.resolve()}')

    def call_gazebo(self, service, request_type, request):
        # On a busy computer Gazebo sometimes misses a request, so ask again
        for _ in range(SERVICE_ATTEMPTS):
            result = subprocess.run(
                ['gz', 'service', '-s', f'/world/{WORLD_NAME}/{service}', '--reqtype',
                 f'gz.msgs.{request_type}', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                 '--req', request], capture_output=True, text=True)
            if 'true' in result.stdout:
                return
            self.get_logger().warn(f'No answer from {service}, asking again')
        raise RuntimeError(f'Gazebo refused {service}: {result.stdout} {result.stderr}')

    def arrange_table(self):
        names = [f'{product}_{copy}' for product in PRODUCTS for copy in range(COPIES)]
        self.random.shuffle(names)
        on_table = self.random.randint(0, 16)
        taken = []
        self.on_table = []
        poses = []
        for name in names:
            position, quaternion = (0.0, 0.0, -5.0), (0.0, 0.0, 0.0, 1.0)
            product = name.rsplit('_', 1)[0]
            lying = self.random.random() < LYING_SHARE
            radius = footprint_radius(product, lying)
            for _ in range(200 if len(taken) < on_table else 0):
                spot = self.random.uniform(-0.65, 0.65), self.random.uniform(0.6, 1.6)
                if all(math.dist(spot, other) > radius + other_radius + GAP
                       for other, other_radius in taken):
                    taken.append((spot, radius))
                    placed = (product, *spot, TABLE_TOP, self.random.uniform(-math.pi, math.pi),
                              self.random_side(product) if lying else None)
                    position, quaternion = resting_pose(*placed)
                    self.on_table.append((product, *self.in_picture(top_corners(*placed))))
                    break
            poses.append(
                'pose {{name: "{}", position: {{x: {}, y: {}, z: {}}}, '
                'orientation: {{x: {}, y: {}, z: {}, w: {}}}}}'.format(
                    name, *position, *quaternion))
        self.call_gazebo('set_pose_vector', 'Pose_V', ' '.join(poses))

    def in_picture(self, top):
        """Return the pixels of a product's top corners, and the box around the whole product."""
        def pixel(x, y, z):
            # The camera looks straight down, with the robot on the right of the picture
            scale = self.camera[3] / (self.camera[2] - z)
            return (-(y - self.camera[1]) * scale, -(x - self.camera[0]) * scale)
        corners = np.array([pixel(*corner) for corner in top])
        everything = np.vstack([corners, [pixel(x, y, TABLE_TOP) for x, y, _ in top]])
        return corners, (everything.min(axis=0), everything.max(axis=0))

    def random_side(self, product):
        if product == 'coffee_can':  # it can roll
            return self.random.uniform(-math.pi, math.pi)
        return self.random.randrange(4) * math.pi / 2

    def change_light(self):
        # A color above 1 would wrap around to 0 in Gazebo
        brightness = self.random.uniform(0.35, 0.92)
        warmth = self.random.uniform(-0.08, 0.08)
        red, green, blue = (brightness * (1 + warmth), brightness, brightness * (1 - warmth))
        self.call_gazebo('light_config', 'Light', (
            f'name: "window", type: DIRECTIONAL, cast_shadows: true, intensity: 1.0, '
            f'diffuse: {{r: {red}, g: {green}, b: {blue}, a: 1}}, '
            f'specular: {{r: 0.15, g: 0.15, b: 0.15, a: 1}}, '
            f'direction: {{x: {self.random.uniform(-0.8, 0.8)}, '
            f'y: {self.random.uniform(-0.8, 0.8)}, z: -0.85}}'))

    def move_arm(self):
        if self.random.random() < 0.4:  # out of the picture
            pose = [self.random.choice([-1.4, 1.4]), 0.0, 0.0, 0.0, 0.0]
        else:
            pose = [self.random.uniform(-0.8, 0.8), self.random.uniform(-0.6, 0.3),
                    self.random.uniform(-0.8, 0.3), self.random.uniform(-0.8, 0.0),
                    self.random.uniform(-1.0, 2.0)]
        message = JointTrajectory(joint_names=ARM_JOINTS)
        message.points = [JointTrajectoryPoint(
            positions=pose, time_from_start=Duration(sec=1))]
        self.arm.publish(message)

    def take_picture(self):
        start = max(self.seconds(self.image), self.seconds(self.boxes)) + SETTLE_TIME
        while rclpy.ok() and min(self.seconds(self.image), self.seconds(self.boxes)) < start:
            rclpy.spin_once(self, timeout_sec=0.5)
        return self.image, self.boxes

    def visible_products(self, boxes_msg, middle):
        """Return (class number, top corners) of the products that show behind the arm."""
        names = list(PRODUCTS)
        left = list(self.on_table)
        found = []
        for detection in boxes_msg.detections:
            box = detection.bbox
            half = np.array([box.size_x, box.size_y]) / 2
            center = np.array([box.center.position.x, box.center.position.y]) - middle
            product = int(detection.results[0].hypothesis.class_id) - 1
            best = None
            for candidate in left:
                name, _, (low, high) = candidate
                if name == names[product]:
                    overlap = np.clip(np.minimum(high, center + half)
                                      - np.maximum(low, center - half), 0, None).prod()
                    share = overlap / (4 * half.prod() + 1e-9)
                    if best is None or share > best[0]:
                        best = share, candidate
            if best is None or best[0] < 0.7:
                self.get_logger().warn(f'A {names[product]} is not where it was put')
                continue
            left = [candidate for candidate in left if candidate is not best[1]]
            _, corners, (low, high) = best[1]
            shown = 4 * half.prod() / (high - low).prod()
            if min(2 * half) >= MIN_BOX_SIDE and shown >= MIN_VISIBLE:
                found.append((product, corners))
        return found

    def save(self, number, image_msg, boxes_msg):
        height, width = image_msg.height, image_msg.width
        picture = np.frombuffer(image_msg.data, np.uint8).reshape(height, width, 3)
        size = np.array([width, height])
        lines = []
        for product, corners in self.visible_products(boxes_msg, size / 2):
            numbers = ((corners + size / 2) / size).ravel()
            lines.append(' '.join([str(product), *(f'{number:.6f}' for number in numbers)]))
        part = 'val' if self.random.random() < VALIDATION_SHARE else 'train'
        name = f'{self.seed:03d}_{number:04d}'
        cv2.imwrite(str(self.output / 'images' / part / f'{name}.jpg'),
                    cv2.cvtColor(picture, cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
        (self.output / 'labels' / part / f'{name}.txt').write_text(
            ''.join(line + '\n' for line in lines))


def main(args=None):
    rclpy.init(args=args)
    node = TrainingPictures()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
