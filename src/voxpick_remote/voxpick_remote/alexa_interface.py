#!/usr/bin/env python3
import os
from dotenv import load_dotenv
from flask import Flask
from ask_sdk_core.skill_builder import SkillBuilder
from flask_ask_sdk.skill_adapter import SkillAdapter
from ask_sdk_core.utils import is_request_type, is_intent_name
from ask_sdk_core.handler_input import HandlerInput  # noqa: F401 (used in type comments)
from ask_sdk_model import Response  # noqa: F401 (used in type comments)
from ask_sdk_model.ui import SimpleCard
from ask_sdk_core.dispatch_components import AbstractRequestHandler, AbstractExceptionHandler
from voxpick_msgs.action import VoxpickTask
from std_msgs.msg import String
import rclpy
from rclpy.node import Node
import queue
import threading
from rclpy.action import ActionClient

load_dotenv()
ALEXA_SKILL_ID = os.environ["ALEXA_SKILL_ID"]

init_thread = threading.Thread(target=lambda: rclpy.init())
init_thread.start()
init_thread.join()
ros_node = Node('alexa_interface')
action_client = ActionClient(ros_node, VoxpickTask, "task_server")
voice_command_pub = ros_node.create_publisher(String, '/voice_command', 10)

# What the robot answers to a command
answers = queue.Queue()
ros_node.create_subscription(String, '/robot_says', lambda msg: answers.put(msg.data), 10)


def spin():
    try:
        rclpy.spin(ros_node)
    except rclpy.executors.ExternalShutdownException:
        pass


threading.Thread(target=spin, daemon=True).start()

ANSWER_TIME = 3.0  # Alexa itself gives up after 8 seconds
NO_ANSWER = "The robot isn't answering. Is it running?"


def tell_robot(text):
    """Pass a command on and return the robot's answer."""
    while not answers.empty():
        answers.get()
    voice_command_pub.publish(String(data=text))
    try:
        return answers.get(timeout=ANSWER_TIME)
    except queue.Empty:
        return NO_ANSWER


def move_to_pose(task_number):
    """Start a fixed move. Returns why the robot won't do it, or None if it does."""
    if not action_client.server_is_ready():
        return NO_ANSWER
    answered = threading.Event()
    future = action_client.send_goal_async(VoxpickTask.Goal(task_number=task_number))
    future.add_done_callback(lambda _: answered.set())
    if not answered.wait(ANSWER_TIME):
        return NO_ANSWER
    return None if future.result().accepted else "I am still busy. Say stop first."

app = Flask(__name__)


class LaunchRequestHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_request_type("LaunchRequest")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        speech_text = "Hi, how can we help?"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Online", speech_text)).set_should_end_session(
            False)

        return handler_input.response_builder.response


class SleepIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("SleepIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        problem = move_to_pose(2)
        speech_text = problem or "Ok, see you later"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Sleep", speech_text)).set_should_end_session(
            problem is None)

        return handler_input.response_builder.response


class WakeIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("WakeIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        speech_text = move_to_pose(0) or "Hi, I am ready"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Wake", speech_text)).set_should_end_session(
            False)

        return handler_input.response_builder.response


class PickColorIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("PickColorIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        slots = handler_input.request_envelope.request.intent.slots
        color = slots["color"].value if "color" in slots and slots["color"].value else None

        if color is None:
            speech_text = "Sorry, I didn't catch which color."
        else:
            speech_text = tell_robot(f"pick up the {color} one")

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Pick Color", speech_text)).set_should_end_session(
            False)

        return handler_input.response_builder.response


class SortIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("SortIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        slots = handler_input.request_envelope.request.intent.slots
        color = slots["color"].value if "color" in slots and slots["color"].value else None

        speech_text = tell_robot(f"sort out the {color} blocks" if color else "sort the blocks")

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Sort", speech_text)).set_should_end_session(
            False)

        return handler_input.response_builder.response


class OrderIntentHandler(AbstractRequestHandler):
    """Passes on an order like "two coffee cans and a tea box" and says the robot's answer."""

    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("OrderIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        slots = handler_input.request_envelope.request.intent.slots or {}
        order = slots["order"].value if "order" in slots else None

        if not order:
            speech_text = "Sorry, I didn't catch your order."
        else:
            speech_text = tell_robot(order)

        # Listens for a few more seconds, for a corrected order or "stop"
        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Order", speech_text)).ask("You can give an order, or say stop.")
        return handler_input.response_builder.response


class StopIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return (is_intent_name("AMAZON.StopIntent")(handler_input)
                or is_intent_name("StopIntent")(handler_input)
                or is_intent_name("AMAZON.CancelIntent")(handler_input))

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        speech_text = "Ok, stopping"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Stop", speech_text)).set_should_end_session(
            True)

        msg = String()
        msg.data = "stop"
        voice_command_pub.publish(msg)

        return handler_input.response_builder.response


class AllExceptionHandler(AbstractExceptionHandler):

    def can_handle(self, handler_input, exception):
        # type: (HandlerInput, Exception) -> bool
        return True

    def handle(self, handler_input, exception):
        # type: (HandlerInput, Exception) -> Response

        speech = "Hmm, I don't know that. Can you please say it again?"
        handler_input.response_builder.speak(speech).ask(speech)
        return handler_input.response_builder.response


skill_builder = SkillBuilder()
skill_builder.add_request_handler(LaunchRequestHandler())
skill_builder.add_request_handler(SleepIntentHandler())
skill_builder.add_request_handler(WakeIntentHandler())
skill_builder.add_request_handler(PickColorIntentHandler())
skill_builder.add_exception_handler(AllExceptionHandler())
skill_builder.add_request_handler(SortIntentHandler())
skill_builder.add_request_handler(OrderIntentHandler())
skill_builder.add_request_handler(StopIntentHandler())

skill_adapter = SkillAdapter(
    skill=skill_builder.create(), skill_id=ALEXA_SKILL_ID, app=app)


@app.route("/")
def invoke_skill():
    return skill_adapter.dispatch_request()


skill_adapter.register(app=app, route="/")

if __name__ == "__main__":
    app.run()
