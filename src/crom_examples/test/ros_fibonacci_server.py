# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""A ROS 2 action server written with rclpy, for the tests: Fibonacci on /fibonacci."""

import time

from example_interfaces.action import Fibonacci
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


def execute(goal_handle):
    print(f'Executing a goal: order {goal_handle.request.order}', flush=True)
    sequence = [0, 1]
    for _ in range(goal_handle.request.order):
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            print('Goal canceled', flush=True)
            return Fibonacci.Result(sequence=sequence)
        sequence.append(sequence[-1] + sequence[-2])
        goal_handle.publish_feedback(Fibonacci.Feedback(sequence=sequence))
        time.sleep(0.05)
    goal_handle.succeed()
    print('Goal succeeded', flush=True)
    return Fibonacci.Result(sequence=sequence)


def main():
    rclpy.init()
    node = Node('ros_fibonacci')
    ActionServer(
        node, Fibonacci, '/fibonacci', execute,
        cancel_callback=lambda _goal: CancelResponse.ACCEPT)
    print('Ready', flush=True)
    rclpy.spin(node, MultiThreadedExecutor())


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
