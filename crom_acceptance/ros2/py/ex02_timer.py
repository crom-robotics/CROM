#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException


def main():
    try:
        with rclpy.init():
            node = rclpy.create_node('hello')
            count = 0

            def say_hello():
                nonlocal count
                count += 1
                node.get_logger().info(f'Hello {count}')

            node.create_timer(0.5, say_hello)
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
