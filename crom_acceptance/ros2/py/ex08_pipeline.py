#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32


class Producer(Node):
    """10 Hz: publishes a count on /numbers."""

    def __init__(self):
        super().__init__('producer')
        self.publisher = self.create_publisher(Int32, 'numbers', 10)
        self.timer = self.create_timer(0.1, self.produce)
        self.count = 0

    def produce(self):
        self.count += 1
        self.publisher.publish(Int32(data=self.count))


class Doubler(Node):
    """Takes /numbers, publishes the double on /doubled."""

    def __init__(self):
        super().__init__('doubler')
        self.publisher = self.create_publisher(Int32, 'doubled', 10)
        self.subscription = self.create_subscription(Int32, 'numbers', self.on_number, 10)

    def on_number(self, number):
        self.publisher.publish(Int32(data=2 * number.data))


class Printer(Node):
    """Takes /doubled and prints it."""

    def __init__(self):
        super().__init__('printer')
        self.subscription = self.create_subscription(Int32, 'doubled', self.on_doubled, 10)

    def on_doubled(self, doubled):
        self.get_logger().info(f'Got {doubled.data}')


def main():
    try:
        with rclpy.init():
            executor = MultiThreadedExecutor()
            executor.add_node(Producer())
            executor.add_node(Doubler())
            executor.add_node(Printer())
            executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
