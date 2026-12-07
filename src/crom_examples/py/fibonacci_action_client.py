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
"""The action client of the ROS 2 tutorials, as a CROM component.

``ros2 run crom_examples fibonacci_action_client_py 10``

Asks /fibonacci for the first numbers of the sequence (order 10 if none is given), prints
the news while they are computed, and the result. With a second number, it asks the
server to stop after that many news: ``fibonacci_action_client_py 30 3``.
"""

import sys
import time

import crom


def text(sequence):
    return ' '.join(str(number) for number in sequence)


def main():
    Fibonacci = crom.action('example_interfaces/action/Fibonacci')
    numbers = [int(argument) for argument in sys.argv[1:3]]
    goal = Fibonacci.Goal(order=numbers[0] if numbers else 10)
    stop_after = numbers[1] if len(numbers) > 1 else None

    component = crom.Component('fibonacci_action_client')
    fibonacci = component.action_client(Fibonacci, '/fibonacci')
    print(f'Sending goal: order {goal.order}', flush=True)
    if stop_after is None:
        # One call: wait for the server, send the goal, hear the news, get the result.
        outcome = fibonacci.ask(
            goal, news=lambda news: print(f'Feedback: {text(news.sequence)}', flush=True))
    else:
        # Or send it and look now and then, as the step of a component would.
        while not fibonacci.server_ready():
            time.sleep(0.02)
        fibonacci.send(goal)
        heard, outcome = 0, None
        while outcome is None:
            time.sleep(0.05)
            news = fibonacci.feedback()
            if news is not None:
                print(f'Feedback: {text(news.sequence)}', flush=True)
                heard += 1
                if heard == stop_after:
                    print('Asking the server to stop', flush=True)
                    fibonacci.stop()
            outcome = fibonacci.result()
    how = {'succeeded': 'Result', 'canceled': 'Canceled, with'}.get(outcome.status, 'Aborted, with')
    print(f'{how}: {text(outcome.result.sequence)}', flush=True)
    return 1 if outcome.status == 'aborted' else 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'fibonacci_action_client: {error}', file=sys.stderr)
        sys.exit(1)
