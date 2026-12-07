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

"""A component with a life cycle of its own: ``ros2 run crom_examples heater_py``.

It starts unconfigured and does nothing until it is told from outside:

    crom lifecycle list
    crom lifecycle set /heater configure
    crom lifecycle set /heater activate
    crom lifecycle set /heater deactivate
    crom lifecycle set /heater shutdown

While it is active it heats, twice per second. It refuses to be cleaned up while it is
still hot: the code of a transition can say no.
"""

import sys

import crom


def main():
    component = crom.Component('heater')
    state = {'temperature': 20.0, 'target': 0.0}

    def on_transition(transition):
        if transition == 'configure':
            state['target'] = 23.0
            print('Configured: the target is 23.0 degrees', flush=True)
        elif transition == 'activate':
            print('Activated: heating', flush=True)
        elif transition == 'deactivate':
            print('Deactivated: not heating', flush=True)
        elif transition == 'cleanup':
            if state['temperature'] > 21.0:
                print(f"Refusing to clean up: still at {state['temperature']:.1f} degrees", flush=True)
                return False
            state['target'] = 0.0
            print('Cleaned up', flush=True)
        elif transition == 'shutdown':
            print('Shutting down', flush=True)
        return True

    def step(cycle):
        state['temperature'] += (state['target'] - state['temperature']) * 0.25
        print(f"Cycle {cycle.number}: {state['temperature']:.1f} degrees", flush=True)

    print('Waiting to be configured (crom lifecycle set /heater configure)', flush=True)
    report = component.run(step, hz=2.0, on_transition=on_transition, start='unconfigured')
    print(f'Stopped: {report.steps} steps', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'heater: {error}', file=sys.stderr)
        sys.exit(1)
