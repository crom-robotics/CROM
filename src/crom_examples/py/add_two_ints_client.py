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
"""The ROS 2 demo client, as a CROM component.

``ros2 run crom_examples add_two_ints_client_py 2 3``

Asks /add_two_ints for the sum of two numbers (2 and 3 if none are given) and prints the
answer.
"""

import sys
import time

import crom


def main():
    AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')
    numbers = [int(argument) for argument in sys.argv[1:3]]
    request = AddTwoInts.Request(
        a=numbers[0] if numbers else 2, b=numbers[1] if len(numbers) > 1 else 3)

    component = crom.Component('add_two_ints_client')
    service = component.client(AddTwoInts, '/add_two_ints')
    # A request made while nobody serves is asked to nobody: wait for the server first.
    deadline = time.monotonic() + 10.0
    while not service.server_ready():
        if time.monotonic() >= deadline:
            print('add_two_ints_client: no server of /add_two_ints after 10 s', file=sys.stderr)
            return 1
        time.sleep(0.02)
    response = service.call_wait(request, 5.0)
    if response is None:
        print('add_two_ints_client: no answer after 5 s', file=sys.stderr)
        return 1
    print(f'Result of add_two_ints: {response.sum}', flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'add_two_ints_client: {error}', file=sys.stderr)
        sys.exit(1)
