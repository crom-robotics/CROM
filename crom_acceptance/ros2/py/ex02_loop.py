#!/usr/bin/env python3
import time

import rclpy
from rclpy.executors import ExternalShutdownException


def main():
    try:
        with rclpy.init():
            node = rclpy.create_node('hello')
            count = 0
            while rclpy.ok():
                count += 1
                node.get_logger().info(f'Hello {count}')
                time.sleep(0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
