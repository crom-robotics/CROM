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

"""A component with a fast loop and a slow one: ``ros2 run crom_examples two_rates_py``.

A controller that plans five times per second, and commands fifty times per second on what
a sensor reads a hundred times per second. Two sequences, each in its thread::

    fast, 100 Hz:   sensor, controller (its cycles "fast", at 50 Hz)
    slow, 5 Hz:     controller (its main cycles)

The controller is one component with two kinds of cycles. Its main ones take it through
its life cycle; the others follow, each at its own rate.

    two_rates_py          until Ctrl-C
    two_rates_py 10       stop after 10 plans

``crom ps`` shows ``/sensor``, ``/controller`` and ``/controller:fast``, each with its rate.
"""

import sys
import threading

import crom


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    plans = numbers[0] if numbers else None
    sensor = crom.Component('sensor')
    controller = crom.Component('controller')
    counts = {'readings': 0, 'commands': 0}
    done = threading.Event()
    result = {}

    def read(cycle):
        counts['readings'] += 1
        if done.is_set():
            cycle.stop()

    def command(_cycle):
        counts['commands'] += 1

    def fast():
        try:
            sequence = crom.Sequence()
            sequence.add(sensor, read)
            # The same controller as below, in other cycles: half as often as the sensor.
            sequence.add(controller, command, cycle='fast', hz=50.0)
            result['fast'] = sequence.run(hz=100.0)
        except Exception as error:  # noqa: BLE001 - told by the thread that started it
            result['error'] = error

    def plan(cycle):
        print(
            f'Plan {cycle.number}: {counts["commands"]} commands on {counts["readings"]} '
            'readings so far', flush=True)
        if plans is not None and cycle.number >= plans:
            cycle.stop()

    thread = threading.Thread(target=fast)
    thread.start()
    try:
        sequence = crom.Sequence()
        sequence.add(controller, plan)
        whole, _stages = sequence.run(hz=5.0)
    finally:
        # Whatever ended the slow loop ends the fast one.
        done.set()
        thread.join()
    if 'error' in result:
        raise result['error']
    _whole, stages = result['fast']
    print(
        f'Stopped: {whole.steps} plans, {stages[1].steps} commands on {stages[0].steps} readings',
        flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'two_rates: {error}', file=sys.stderr)
        sys.exit(1)
