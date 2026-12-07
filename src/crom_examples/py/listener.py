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

"""The ROS 2 demo listener, as a CROM component in Python.

Reads example_interfaces/msg/String from /chatter, whoever writes it: another CROM
component through shared memory, or a ROS 2 node through cromd.
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    component = crom.Component('listener')
    chatter = component.connect(String, '/chatter')
    rate = crom.Rate(100.0)
    while True:
        # Every writer of the topic is heard, even when several publish between two looks.
        for message, _info in chatter.drain():
            print(f'I heard: [{message.data}]', flush=True)
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        sys.exit(f'listener: {error}')
