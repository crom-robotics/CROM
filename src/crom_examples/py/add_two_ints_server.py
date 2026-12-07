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
"""The ROS 2 demo service, served by a CROM component.

``ros2 run crom_examples add_two_ints_server_py``

Serves example_interfaces/srv/AddTwoInts on /add_two_ints. There is no callback: a
hundred times per second the step looks at the requests that arrived and answers them.
"""

import sys

import crom


def wrapped(value):
    """The sum of two 64-bit numbers, as it is everywhere else."""
    return (value + 2**63) % 2**64 - 2**63


def main():
    AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')
    component = crom.Component('add_two_ints_server')
    service = component.serve(AddTwoInts, '/add_two_ints')
    component.info('Ready to add two ints')

    def answer(request):
        component.info(f'Incoming request a: {request.a} b: {request.b}')
        return AddTwoInts.Response(sum=wrapped(request.a + request.b))

    component.run(lambda _cycle: service.serve(answer), hz=100.0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'add_two_ints_server: {error}', file=sys.stderr)
        sys.exit(1)
