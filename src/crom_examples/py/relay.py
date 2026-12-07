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

"""A component that hands its loop to CROM: ``ros2 run crom_examples relay_py``.

Twice per second it reads /chatter and writes what it heard on /relay. It asks for data
at most 2.5 s old: start it with a talker, stop the talker, and the step stops running
(the cycles are held) until a talker is back. Ctrl-C ends it in order.

``crom ps`` shows what its cycles are doing while it runs. With a number of milliseconds
as argument, every step takes that long: ``relay_py 700`` is always late.
"""

import sys
import time

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    # Pretended work per step, to see what a step that takes too long looks like.
    work = float(sys.argv[1]) / 1000.0 if len(sys.argv) > 1 else 0.0
    component = crom.Component('relay')
    chatter = component.connect(String, '/chatter')
    relay = component.connect_out(String, '/relay')
    # The contract: the step only runs on data this recent.
    chatter.max_age = 2.5
    previous = 0

    def step(cycle):
        nonlocal previous
        held = cycle.number - previous - 1
        previous = cycle.number
        if held > 0:
            print(f'Cycle {cycle.number}: fresh data after {held} held cycles', flush=True)
        news = chatter.updated()
        # Whatever is published from here on is for the next cycle.
        message = chatter.get()
        if message is not None:
            kind = 'new' if news else 'again'
            print(f"Cycle {cycle.number}: heard '{message.data}' ({kind})", flush=True)
            relay.set(String(data=f'Relayed: {message.data}'))
        if work > 0:
            # A stretch with a name: `crom trace` shows it under `/relay:work`.
            with cycle.span('work'):
                time.sleep(work)

    report = component.run(step, hz=2.0, inputs=[chatter])
    print(
        f'Stopped: {report.steps} steps, {report.held} held cycles, '
        f'{report.deadline_misses} late', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'relay: {error}', file=sys.stderr)
        sys.exit(1)
