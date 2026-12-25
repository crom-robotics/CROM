#!/usr/bin/env python3
from example_interfaces.srv import AddTwoInts
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class Asker(Node):

    def __init__(self):
        super().__init__('asker')
        self.client = self.create_client(AddTwoInts, 'add_two_ints')
        self.timer = self.create_timer(1.0, self.ask)
        self.count = 0

    # Once per second: ask, and take the answer in a callback.
    def ask(self):
        if not self.client.service_is_ready():
            self.get_logger().info('Waiting for the server')
            return
        self.count += 1
        future = self.client.call_async(AddTwoInts.Request(a=self.count, b=10))
        future.add_done_callback(self.on_answer)

    def on_answer(self, future):
        self.get_logger().info(f'The sum is {future.result().sum}')


def main():
    try:
        with rclpy.init():
            rclpy.spin(Asker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
