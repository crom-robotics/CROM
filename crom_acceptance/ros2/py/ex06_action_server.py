#!/usr/bin/env python3
import time

from example_interfaces.action import Fibonacci
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class FibonacciServer(Node):

    def __init__(self):
        super().__init__('fibonacci_server')
        self.server = ActionServer(self, Fibonacci, 'fibonacci', self.execute)

    def execute(self, goal_handle):
        self.get_logger().info(f'Goal: order {goal_handle.request.order}')
        feedback = Fibonacci.Feedback(sequence=[0, 1])
        for _ in range(1, goal_handle.request.order):
            s = feedback.sequence
            s.append(s[-1] + s[-2])
            goal_handle.publish_feedback(feedback)
            time.sleep(0.5)  # one number every half second
        goal_handle.succeed()
        self.get_logger().info('Goal succeeded')
        return Fibonacci.Result(sequence=feedback.sequence)


def main():
    try:
        with rclpy.init():
            rclpy.spin(FibonacciServer())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
