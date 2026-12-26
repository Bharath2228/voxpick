#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
from arduinobot_msgs.action import ArduinobotTask, SortTable


class CommandInterpreter(Node):
    def __init__(self):
        super().__init__('command_interpreter')

        self.latest_positions = {}
        self.last_color = None

        self.create_subscription(
            PointStamped, '/detected_objects/red', self.make_position_callback('red'), 10)
        self.create_subscription(
            PointStamped, '/detected_objects/blue', self.make_position_callback('blue'), 10)
        self.create_subscription(
            PointStamped, '/detected_objects/green', self.make_position_callback('green'), 10)
        self.create_subscription(
            PointStamped, '/detected_objects/yellow', self.make_position_callback('yellow'), 10)
        self.create_subscription(String, '/voice_command', self.command_callback, 10)

        self.action_client = ActionClient(self, ArduinobotTask, 'task_server')
        self.action_client.wait_for_server()

        self.sort_client = ActionClient(self, SortTable, 'sort_table')
        self.sort_goal = None

    def make_position_callback(self, color):
        def callback(msg):
            new_point = (msg.point.x, msg.point.y, msg.point.z)
            now = time.time()
            candidates = self.latest_positions.setdefault(color, [])
            merge_threshold = 0.03
            stale_timeout = 0.5

            candidates[:] = [(p, t) for p, t in candidates if now - t < stale_timeout]

            for i, (existing, _) in enumerate(candidates):
                dx = new_point[0] - existing[0]
                dy = new_point[1] - existing[1]
                dz = new_point[2] - existing[2]
                if (dx * dx + dy * dy + dz * dz) ** 0.5 < merge_threshold:
                    candidates[i] = (new_point, now)
                    return

            candidates.append((new_point, now))
        return callback

    def extract_target_color(self, text):
        text = text.lower()

        color_keywords = {
            'red': ['red', 'crimson'],
            'blue': ['blue', 'navy', 'azure'],
            'green': ['green', 'emerald'],
            'yellow': ['yellow', 'gold']
        }

        for color, keywords in color_keywords.items():
            for keyword in keywords:
                if keyword in text:
                    return color

        if 'it' in text.split() or 'that one' in text:
            return self.last_color

        return None

    def command_callback(self, msg):
        text = msg.data.lower()

        if 'stop' in text.split():
            if self.sort_goal is None:
                self.get_logger().info('No sort to stop')
            else:
                self.get_logger().info('Stopping the sort')
                self.sort_goal.cancel_goal_async()
            return

        if any(keyword in text for keyword in ['sort', 'sort out', 'clean up']):
            color = self.extract_target_color(text)
            self.start_sort(color)
            return

        if self.sort_goal is not None:
            self.get_logger().info('Busy sorting, say "stop" first')
            return

        target_color = self.extract_target_color(msg.data)

        if target_color is None:
            self.get_logger().info('No known color found in command')
            return

        self.last_color = target_color

        if target_color not in self.latest_positions:
            self.get_logger().info(f'No detection yet for {target_color}')
            return

        candidates = self.latest_positions[target_color]
        candidates[:] = [(p, t) for p, t in candidates if time.time() - t < 0.5]

        if not candidates:
            self.get_logger().info(f'No recent detection for {target_color}')
            return

        goal = ArduinobotTask.Goal()
        goal.task_number = 3
        goal.target_x = [p[0] for p, t in candidates]
        goal.target_y = [p[1] for p, t in candidates]
        goal.target_z = [p[2] for p, t in candidates]
        goal.target_color = [target_color] * len(candidates)

        self.action_client.send_goal_async(goal)
        self.get_logger().info(f'Sent pick goal for {target_color} with {len(candidates)} candidate(s)')

    def start_sort(self, color=None):
        if not self.sort_client.server_is_ready():
            self.get_logger().info('sort_server is not running')
            return
        send_future = self.sort_client.send_goal_async(SortTable.Goal(color=color or ''))
        send_future.add_done_callback(self.on_sort_goal_sent)

    def on_sort_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Sort rejected, see sort_server for the reason')
            return
        self.sort_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(self.on_sort_done)

    def on_sort_done(self, future):
        self.sort_goal = None
        response = future.result()
        outcome = {
            GoalStatus.STATUS_SUCCEEDED: 'complete',
            GoalStatus.STATUS_CANCELED: 'stopped',
        }.get(response.status, 'failed')
        result = response.result
        self.get_logger().info(
            f'Sort {outcome}: {result.sorted} sorted, {result.missed} missed picks, '
            f'{result.skipped} skipped')


def main(args=None):
    rclpy.init(args=args)
    node = CommandInterpreter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
