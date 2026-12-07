#!/usr/bin/env python3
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
"""The action of the ROS 2 tutorials, served by a CROM component.

``ros2 run crom_examples fibonacci_action_server_py``

Serves example_interfaces/action/Fibonacci on /fibonacci: asked for an order, it computes
that many numbers of the sequence, one per cycle, and tells each as news. There is no
callback and no thread: five times per second the step asks for the goal to work on,
moves it one number forward, and says how it is going or how it ended.
"""

import sys

import crom


def main():
    Fibonacci = crom.action('example_interfaces/action/Fibonacci')
    component = crom.Component('fibonacci_action_server')
    # The orders whose numbers fit in the message: the others never reach the step.
    fibonacci = component.serve_action(
        Fibonacci, '/fibonacci', accept=lambda goal: 0 <= goal.order <= 45)
    component.info('Ready to compute Fibonacci sequences')
    sequence = []

    def step(_cycle):
        nonlocal sequence
        goal = fibonacci.goal()
        if goal is None:
            return
        if fibonacci.started:
            component.info(f'Working on a goal: order {goal.order}')
            sequence = [0, 1]
        if fibonacci.stop_requested():
            component.info(f'Stopped after {len(sequence)} numbers')
            fibonacci.canceled(Fibonacci.Result(sequence=sequence))
        elif len(sequence) >= goal.order + 2:
            component.info('Goal reached')
            fibonacci.succeed(Fibonacci.Result(sequence=sequence))
        else:
            sequence.append(sequence[-1] + sequence[-2])
            fibonacci.feedback(Fibonacci.Feedback(sequence=sequence))

    component.run(step, hz=5.0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'fibonacci_action_server: {error}', file=sys.stderr)
        sys.exit(1)
