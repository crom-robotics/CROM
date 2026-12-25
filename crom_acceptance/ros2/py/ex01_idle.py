#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException


def main():
    try:
        with rclpy.init():
            node = rclpy.create_node('idle')
            rclpy.spin(node)  # until Ctrl-C
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
