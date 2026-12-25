#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node


class Ticker(Node):
    """A node that says hello at its own rate."""

    def __init__(self, name, period):
        super().__init__(name)
        self.timer = self.create_timer(period, self.tick)
        self.count = 0

    def tick(self):
        self.count += 1
        self.get_logger().info(f'Tick {self.count}')


def main():
    try:
        with rclpy.init():
            executor = SingleThreadedExecutor()
            executor.add_node(Ticker('slow', 1.0))    # 1 Hz
            executor.add_node(Ticker('medium', 0.5))  # 2 Hz
            executor.add_node(Ticker('fast', 0.2))    # 5 Hz
            executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
