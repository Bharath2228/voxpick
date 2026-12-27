#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
from voxpick_msgs.action import SortTable
from order_parser import ALL, parse_order, spoken


class CommandInterpreter(Node):
    def __init__(self):
        super().__init__('command_interpreter')

        self.last_color = None
        self.busy = False         # from the command until the last pick is done
        self.stopping = False
        self.current_goal = None  # the sort or pick being carried out, once it is accepted
        self.order = []           # (product, count) still to do
        self.packed, self.missing = [], []

        # Products are ordered by name and number, blocks are asked for by color
        self.declare_parameter('takes_orders', False)
        self.takes_orders = self.get_parameter('takes_orders').value

        # Alexa reads the first answer to a command aloud
        self.answer_publisher = self.create_publisher(String, '/robot_says', 10)
        self.create_subscription(String, '/voice_command', self.command_callback, 10)
        self.sort_client = ActionClient(self, SortTable, 'sort_table')

    def say(self, text):
        self.get_logger().info(text)
        self.answer_publisher.publish(String(data=text))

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
            if not self.busy:
                self.say('Nothing to stop')
            else:
                self.say('Stopping')
                self.order.clear()
                self.stopping = True
                if self.current_goal is not None:
                    self.current_goal.cancel_goal_async()
            return

        if self.busy:
            self.say('I am still busy. Say stop first.')
            return

        if self.takes_orders:
            order, question = parse_order(text)
            if order is None:
                self.say(f'{question} Nothing was picked.')
                return
            if not self.sort_client.server_is_ready():
                self.say('The robot is not ready')
                return
            self.say('Packing ' + ' and '.join(
                spoken(product, count) if product else 'everything' for product, count in order))
            self.order, self.packed, self.missing = order, [], []
            self.pack_next()
            return

        color = self.extract_target_color(text)

        if not self.sort_client.server_is_ready():
            self.say('The robot is not ready')
            return

        if any(keyword in text for keyword in ['sort', 'clean up']):
            self.say(f'Sorting the {color} blocks' if color else 'Sorting the blocks')
            self.send_goal(color, limit=0)
            return

        if color is None:
            self.say('I can only pick red, blue, green or yellow blocks')
            return

        self.last_color = color
        self.say(f'Picking up the {color} one')
        self.send_goal(color, limit=1)

    def pack_next(self):
        product, count = self.order.pop(0)
        self.send_goal(product, limit=count)

    def on_packed(self, goal, status, result):
        """Go on with the order, or report how it went."""
        if goal.color == '':
            self.packed.append(f'{result.sorted} products')
            if result.skipped:
                self.missing.append(f'{result.skipped} that could not be picked')
            if result.lost:
                self.missing.append(f'{result.lost} that fell off the table')
        else:
            if result.sorted:
                self.packed.append(spoken(goal.color, result.sorted))
            missing = result.skipped + result.lost if goal.limit == ALL else goal.limit - result.sorted
            if missing > 0:
                self.missing.append(spoken(goal.color, missing))
            elif not result.sorted:
                self.missing.append(spoken(goal.color, ALL))
        if status == GoalStatus.STATUS_SUCCEEDED and self.order:
            self.pack_next()
            return

        packed = ', '.join(self.packed) or 'nothing'
        if status == GoalStatus.STATUS_CANCELED:
            message = f'Order stopped, packed {packed}'
        elif status != GoalStatus.STATUS_SUCCEEDED:
            message = f'Order failed, see sort_server for the reason. Packed {packed}'
        elif self.missing:
            message = f'Order not complete: packed {packed}; missing {", ".join(self.missing)}'
        else:
            message = f'Order complete: packed {packed}'
        self.say(message)

    def send_goal(self, color, limit):
        if not self.sort_client.server_is_ready():
            self.get_logger().info('sort_server is not running')
            return
        self.busy, self.stopping = True, False
        goal = SortTable.Goal(color=color or '', limit=limit)
        self.sort_client.send_goal_async(goal).add_done_callback(
            lambda future: self.on_goal_sent(future, goal))

    def on_goal_sent(self, future, goal):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.busy = False
            self.get_logger().info('Rejected, see sort_server for the reason')
            return
        self.current_goal = goal_handle
        if self.stopping:  # it came before the goal was accepted
            goal_handle.cancel_goal_async()
        goal_handle.get_result_async().add_done_callback(
            lambda future: self.on_done(future, goal))

    def on_done(self, future, goal):
        self.current_goal = None
        self.busy = False
        response = future.result()
        result = response.result
        if self.takes_orders:
            self.on_packed(goal, response.status, result)
            return
        name = 'Pick' if goal.limit == 1 else 'Sort'
        counts = f'{result.sorted} sorted, {result.missed} missed picks, {result.skipped} skipped'
        if result.lost:
            counts += f', {result.lost} fell off the table'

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
        elif result.lost:
            message = f'Dropped the {goal.color} block off the table'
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
