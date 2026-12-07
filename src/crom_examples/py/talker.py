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

"""The ROS 2 demo talker, as a CROM component in Python.

Writes example_interfaces/msg/String on /chatter once per second. CROM components read
it through shared memory; ROS 2 nodes, through cromd.
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    component = crom.Component('talker')
    chatter = component.connect_out(String, '/chatter')
    rate = crom.Rate(1.0)
    count = 0
    while True:
        count += 1
        message = String(data=f'Hello World: {count}')
        print(f"Publishing: '{message.data}'", flush=True)
        chatter.set(message)
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        sys.exit(f'talker: {error}')
