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

"""How steady a cycle is in Python: ``ros2 run crom_examples metronome_py``.

A step that does nothing, a thousand times per second for five seconds (or the number of
seconds given), and then how late the cycles started. Python is never real time: compare
its figures with the ones of ``metronome`` and ``metronome rt``.
"""

import sys

import crom


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    seconds = numbers[0] if numbers else 5
    component = crom.Component('metronome')
    print(f'1000 Hz for {seconds} s...', flush=True)
    report = component.run(lambda cycle: None, hz=1000.0, max_cycles=seconds * 1000)
    if 'rt' in sys.argv[1:]:
        print('Real time is not offered in Python: ordinary scheduling', flush=True)
    else:
        print('Ordinary scheduling', flush=True)
    print(
        f'{report.steps} cycles: latest start {report.max_late * 1e6:.0f} us, '
        f'longest step {report.max_step * 1e6:.0f} us, {report.deadline_misses} late, '
        f'{report.skipped} skipped', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'metronome: {error}', file=sys.stderr)
        sys.exit(1)
