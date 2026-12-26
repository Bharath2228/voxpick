#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
from arduinobot_msgs.action import SortTable


class CommandInterpreter(Node):
    def __init__(self):
        super().__init__('command_interpreter')

        self.last_color = None
        self.current_goal = None  # the sort or pick being carried out

        self.create_subscription(String, '/voice_command', self.command_callback, 10)
        self.sort_client = ActionClient(self, SortTable, 'sort_table')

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
            if self.current_goal is None:
                self.get_logger().info('Nothing to stop')
            else:
                self.get_logger().info('Stopping')
                self.current_goal.cancel_goal_async()
            return

        if self.current_goal is not None:
            self.get_logger().info('Busy, say "stop" first')
            return

        color = self.extract_target_color(text)

        if any(keyword in text for keyword in ['sort', 'clean up']):
            self.send_goal(color, limit=0)
            return

        if color is None:
            self.get_logger().info('No known color found in command')
            return

        self.last_color = color
        self.send_goal(color, limit=1)

    def send_goal(self, color, limit):
        if not self.sort_client.server_is_ready():
            self.get_logger().info('sort_server is not running')
            return
        goal = SortTable.Goal(color=color or '', limit=limit)
        self.sort_client.send_goal_async(goal).add_done_callback(
            lambda future: self.on_goal_sent(future, goal))

    def on_goal_sent(self, future, goal):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Rejected, see sort_server for the reason')
            return
        self.current_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(
            lambda future: self.on_done(future, goal))

    def on_done(self, future, goal):
        self.current_goal = None
        response = future.result()
        result = response.result
        name = 'Pick' if goal.limit == 1 else 'Sort'
        counts = f'{result.sorted} sorted, {result.missed} missed picks, {result.skipped} skipped'

        if response.status == GoalStatus.STATUS_CANCELED:
            message = f'{name} stopped: {counts}'
        elif response.status != GoalStatus.STATUS_SUCCEEDED:
            message = f'{name} failed, see sort_server for the reason: {counts}'
        elif goal.limit != 1:
            message = f'Sort complete: {counts}'
        elif result.sorted:
            message = f'Picked the {goal.color} block'
        elif result.skipped:
            message = f'Gave up on the {goal.color} block'
        else:
            message = f'No {goal.color} block on the table'
        self.get_logger().info(message)


def main(args=None):
    rclpy.init(args=args)
    node = CommandInterpreter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
