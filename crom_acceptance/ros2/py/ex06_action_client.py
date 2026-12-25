#!/usr/bin/env python3
from example_interfaces.action import Fibonacci
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class FibonacciClient(Node):

    def __init__(self):
        super().__init__('fibonacci_client')
        self.client = ActionClient(self, Fibonacci, 'fibonacci')
        self.done = False

    def send_goal(self, order):
        self.client.wait_for_server()
        self.get_logger().info(f'Sending goal: order {order}')
        sent = self.client.send_goal_async(
            Fibonacci.Goal(order=order), feedback_callback=self.on_feedback)
        sent.add_done_callback(self.on_accepted)

    def on_feedback(self, message):
        self.get_logger().info(f'Feedback: {list(message.feedback.sequence)}')

    def on_accepted(self, future):
        future.result().get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        self.get_logger().info(f'Result: {list(future.result().result.sequence)}')
        self.done = True


def main():
    try:
        with rclpy.init():
            node = FibonacciClient()
            node.send_goal(8)
            while not node.done:
                rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
