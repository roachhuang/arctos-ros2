#!/usr/bin/env python3
"""Alexa skill endpoint that forwards voice commands to the task_server action server.

A Flask app (port 5000) receives Alexa skill requests through the ask-sdk Flask adapter.
"Go home" and "standby" intents send an arctos_interfaces/action/Alexa goal to
/task_server, which plans and executes the matching arm pose with MoveIt.

The ROS node spins in a background thread so action client futures resolve, and a
missing action server is not fatal: goals are only sent once /task_server is available.
"""
import threading

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from ask_sdk_core.dispatch_components import AbstractExceptionHandler, AbstractRequestHandler
from ask_sdk_core.skill_builder import SkillBuilder
from ask_sdk_core.utils import is_intent_name, is_request_type
from ask_sdk_model.ui import SimpleCard
from flask import Flask
from flask_ask_sdk.skill_adapter import SkillAdapter

from arctos_interfaces.action import Alexa

SKILL_ID = 'amzn1.ask.skill.5ca425f2-b353-40da-9616-c6f013688a23'
TASK_GO_HOME = 0
TASK_STANDBY = 1
SERVER_WAIT_SEC = 2.0


class AlexaBridge(Node):
    """ROS node holding the action client for /task_server."""

    def __init__(self):
        """Create the node and its action client."""
        super().__init__('alexa_interface')
        self.action_client = ActionClient(self, Alexa, 'task_server')

    def send_task(self, task_number):
        """Send a task goal without blocking; return False if /task_server is not available."""
        if not self.action_client.wait_for_server(timeout_sec=SERVER_WAIT_SEC):
            self.get_logger().error('task_server action server not available; goal not sent')
            return False
        goal = Alexa.Goal()
        goal.task_number = task_number
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)
        return True

    def _on_goal_response(self, future):
        """Log whether the goal was accepted and track its result."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('task_server rejected the goal')
            return
        goal_handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        """Log the final result of a goal."""
        success = future.result().result.success
        log = self.get_logger().info if success else self.get_logger().error
        log(f'task finished: success={success}')


class TaskIntentHandler(AbstractRequestHandler):
    """Handle an intent that sends one task to the arm."""

    def __init__(self, bridge, intent, task_number, card, speech):
        """Store the intent name, task number and the reply to speak."""
        self.bridge = bridge
        self.intent = intent
        self.task_number = task_number
        self.card = card
        self.speech = speech

    def can_handle(self, handler_input):
        """Return True for this handler's intent."""
        return is_intent_name(self.intent)(handler_input)

    def handle(self, handler_input):
        """Send the task goal and tell the user whether the arm is moving."""
        if self.bridge.send_task(self.task_number):
            speech = self.speech
        else:
            speech = "Sorry, the robot arm isn't ready."
        return (handler_input.response_builder.speak(speech)
                .set_card(SimpleCard(self.card, speech))
                .set_should_end_session(True).response)


class SessionEndedRequestHandler(AbstractRequestHandler):
    """Handle the end of an Alexa session."""

    def can_handle(self, handler_input):
        """Return True for SessionEndedRequest."""
        return is_request_type('SessionEndedRequest')(handler_input)

    def handle(self, handler_input):
        """Log why the session ended and return an empty response."""
        print(f'Session ended: {handler_input.request_envelope.request.reason}')
        return handler_input.response_builder.response


class LaunchRequestHandler(AbstractRequestHandler):
    """Greet the user when the skill is opened."""

    def can_handle(self, handler_input):
        """Return True for LaunchRequest."""
        return is_request_type('LaunchRequest')(handler_input)

    def handle(self, handler_input):
        """Greet the user and keep the session open for a command."""
        speech_text = 'Hi Zer Zhang, how can i help you?'
        return (handler_input.response_builder.speak(speech_text)
                .set_card(SimpleCard('Hello World', speech_text))
                .set_should_end_session(False).response)


class CatchAllIntentHandler(AbstractRequestHandler):
    """Answer any intent no other handler took."""

    def can_handle(self, handler_input):
        """Return True for every request."""
        return True

    def handle(self, handler_input):
        """Ask the user to try again."""
        speech_text = "Sorry, I didn't understand that. Can you try again?"
        return (handler_input.response_builder.speak(speech_text)
                .set_should_end_session(False).response)


class CatchAllExceptionHandler(AbstractExceptionHandler):
    """Turn any handler exception into a spoken apology."""

    def can_handle(self, handler_input, exception):
        """Return True for every exception."""
        return True

    def handle(self, handler_input, exception):
        """Log the exception and ask the user to try again."""
        print(exception)
        speech = 'Sorry, I had trouble doing what you asked. Please try again.'
        return handler_input.response_builder.speak(speech).ask(speech).response


def create_app(bridge):
    """Build the Flask app with the Alexa skill handlers registered on route '/'."""
    skill_builder = SkillBuilder()
    skill_builder.add_request_handler(SessionEndedRequestHandler())
    skill_builder.add_exception_handler(CatchAllExceptionHandler())
    skill_builder.add_request_handler(LaunchRequestHandler())
    skill_builder.add_request_handler(TaskIntentHandler(
        bridge, 'GoHomeIntent', TASK_GO_HOME, 'GoHome', "Ok. I'm moving to home position."))
    skill_builder.add_request_handler(TaskIntentHandler(
        bridge, 'StandbyIntent', TASK_STANDBY, 'Standby', "Ok. I'm moving to initial position."))
    skill_builder.add_request_handler(CatchAllIntentHandler())

    app = Flask(__name__)
    skill_adapter = SkillAdapter(skill=skill_builder.create(), skill_id=SKILL_ID, app=app)
    skill_adapter.register(app=app, route='/')
    return app


def main():
    """Start ROS on the main thread, spin it in the background and serve the skill."""
    rclpy.init()
    bridge = AlexaBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(bridge)
    threading.Thread(target=executor.spin, daemon=True).start()
    if not bridge.action_client.wait_for_server(timeout_sec=5.0):
        bridge.get_logger().warn('task_server not available yet; goals are sent once it is up')
    try:
        create_app(bridge).run()
    finally:
        executor.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
