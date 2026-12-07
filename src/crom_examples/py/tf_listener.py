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
"""A component that asks where a frame is: ``ros2 run crom_examples tf_listener_py``.

Twice per second it says where ``moon`` is in ``world`` right now (two other frames can be
given: ``tf_listener_py map base_link``). "Right now" is always a little ahead of the last
transform that was told: the answer is then where the frame would be by going on at the
speed it had, and it is said so. A lookup never waits: when the transform is not there,
the step says why and asks again in its next cycle.
"""

import sys

import crom


def main():
    frames = [argument for argument in sys.argv[1:] if not argument.startswith('-')]
    target = frames[0] if len(frames) > 0 else 'world'
    source = frames[1] if len(frames) > 1 else 'moon'
    component = crom.Component('tf_listener')
    tf = component.tf()

    def step(cycle):
        found = tf.at(target, source, cycle.now_ns)
        if found is None:
            print(f'Cycle {cycle.number}: not known yet: {tf.why}', flush=True)
            return
        x, y, z = found.transform.translation
        how = ' (a little ahead of what was told)' if found.extrapolated else ''
        print(
            f'Cycle {cycle.number}: {source} is at ({x:.2f}, {y:.2f}, {z:.2f}) in {target}, '
            f'turned {found.transform.yaw:.2f} rad{how}', flush=True)

    component.run(step, hz=2.0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'tf_listener: {error}', file=sys.stderr)
        sys.exit(1)
