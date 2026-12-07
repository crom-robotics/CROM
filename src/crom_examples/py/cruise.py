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
"""A component with parameters: ``ros2 run crom_examples cruise_py``.

Twice per second it says how fast it is going, on the console and on /cruise. How fast is
a parameter, max_speed, declared with its limits: between 0 and 2 m/s. It can be given
when the component starts and changed while it runs:

    ros2 run crom_examples cruise_py --ros-args -p max_speed:=0.5
    ros2 param set /cruise max_speed 1.5

There is no callback: the step reads the parameter like it reads an input, a change is
applied between two steps, and one that breaks what was declared (max_speed 9) is refused
before it reaches the component.
"""

import sys

import crom


def number(value):
    """Return a number as the other languages print it: 2, 0.5, 1.25."""
    return f'{value:g}'


def main():
    String = crom.message('example_interfaces/msg/String')
    component = crom.Component('cruise')
    max_speed = component.param(
        'max_speed', 1.0, description='How fast to go, in m/s', range=(0.0, 2.0))
    label = component.param('label', 'Cruising')
    # Said once, when it starts: nobody changes it afterwards.
    wheels = component.param('wheels', 4, read_only=True)
    cruise = component.connect_out(String, '/cruise')
    component.info(f'{wheels.get()} wheels, at most {number(max_speed.get())} m/s')

    def step(cycle):
        if max_speed.updated():
            component.info(f'max_speed is now {number(max_speed.get())} m/s')
        # The same value from the start of the step to its end, whatever is asked meanwhile.
        text = f'{label.get()} at {number(max_speed.get())} m/s'
        print(f'Cycle {cycle.number}: {text}', flush=True)
        cruise.set(String(data=text))

    report = component.run(step, hz=2.0)
    print(f'Stopped: {report.steps} steps', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'cruise: {error}', file=sys.stderr)
        sys.exit(1)
