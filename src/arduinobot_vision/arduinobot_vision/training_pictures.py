"""Takes labeled pictures of random tables, for training the product detector."""
import math
from pathlib import Path
import random
import subprocess

from arduinobot_vision.products import footprint_radius, PRODUCTS, resting_pose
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
        self.count = self.get_parameter('count').value
        self.seed = self.get_parameter('seed').value
        self.output = Path(self.get_parameter('output').value).expanduser()
        self.random = random.Random(self.seed)

        self.image = None
        self.boxes = None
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
                    position, quaternion = resting_pose(
                        product, *spot, TABLE_TOP, self.random.uniform(-math.pi, math.pi),
                        self.random_side(product) if lying else None)
                    break
            poses.append(
                'pose {{name: "{}", position: {{x: {}, y: {}, z: {}}}, '
                'orientation: {{x: {}, y: {}, z: {}, w: {}}}}}'.format(
                    name, *position, *quaternion))
        self.call_gazebo('set_pose_vector', 'Pose_V', ' '.join(poses))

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

    def save(self, number, image_msg, boxes_msg):
        height, width = image_msg.height, image_msg.width
        picture = np.frombuffer(image_msg.data, np.uint8).reshape(height, width, 3)
        lines = []
        for detection in boxes_msg.detections:
            box = detection.bbox
            if min(box.size_x, box.size_y) < MIN_BOX_SIDE:
                continue
            product = int(detection.results[0].hypothesis.class_id) - 1
            lines.append(f'{product} {box.center.position.x / width:.6f} '
                         f'{box.center.position.y / height:.6f} '
                         f'{box.size_x / width:.6f} {box.size_y / height:.6f}')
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
