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

"""Three components in one process, run in a fixed order: ``ros2 run crom_examples pipeline_py``.

A sensor publishes a reading, a filter passes it on and a controller works on it, ten
times per second. In that order, what the sensor reads in a cycle reaches the controller
in that same cycle. With ``reverse`` they run the other way round, and each one works on
what the next one left the cycle before: the reading is two cycles old.

    pipeline_py              sensor, filter, controller
    pipeline_py reverse      controller, filter, sensor
    pipeline_py 20           stop after 20 cycles

``crom ps`` shows the three components, and ``crom trace gantt`` their steps in order.
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    reverse = 'reverse' in sys.argv[1:]
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]

    sensor = crom.Component('sensor')
    filter_ = crom.Component('filter')
    controller = crom.Component('controller')
    raw = sensor.connect_out(String, '/raw')
    raw_in = filter_.connect(String, '/raw')
    filtered = filter_.connect_out(String, '/filtered')
    filtered_in = controller.connect(String, '/filtered')

    # The steps. Each reading is the number of its cycle.
    def read(cycle):
        raw.set(String(data=str(cycle.number)))

    def pass_on(_cycle):
        reading = raw_in.get()
        if reading is not None:
            filtered.set(reading)

    def decide(cycle):
        reading = filtered_in.get()
        if reading is not None:
            read_in = int(reading.data)
            print(
                f'Cycle {cycle.number}: the controller works on reading {read_in} '
                f'({cycle.number - read_in} cycles old)', flush=True)

    stages = [(sensor, read, []), (filter_, pass_on, [raw_in]), (controller, decide, [filtered_in])]
    sequence = crom.Sequence()
    for component, step, inputs in (reversed(stages) if reverse else stages):
        sequence.add(component, step, inputs=inputs)
    whole, _stages = sequence.run(hz=10.0, max_cycles=numbers[0] if numbers else None)
    print(f'Stopped: {whole.steps} cycles, longest {whole.max_step * 1e6:.0f} us', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'pipeline: {error}', file=sys.stderr)
        sys.exit(1)
