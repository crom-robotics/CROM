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
"""A component that tells where frames are: ``ros2 run crom_examples tf_broadcaster_py``.

A planet goes round the origin of ``world``, once every twelve seconds or so, and a moon
hangs half a metre from it. Twenty times per second the step tells where the planet is,
on /tf; where the moon is with respect to the planet never changes, and is told once, on
/tf_static. ``tf_listener_py`` asks where the moon is, and so can
``ros2 run tf2_ros tf2_echo world moon``.
"""

import math
import sys
import time

import crom


def main():
    component = crom.Component('tf_broadcaster')
    tf = component.tf_broadcaster()
    tf.send_static('planet', 'moon', crom.Transform.from_translation(0.5, 0.0, 0.0))
    component.info('Telling where the planet and its moon are')
    start = time.monotonic()

    def step(cycle):
        # Half a radian per second, two metres from the origin, looking where it goes.
        angle = 0.5 * (time.monotonic() - start)
        tf.send('world', 'planet', cycle.now_ns, crom.Transform.from_xy_yaw(
            2.0 * math.cos(angle), 2.0 * math.sin(angle), angle + math.pi / 2))

    component.run(step, hz=20.0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'tf_broadcaster: {error}', file=sys.stderr)
        sys.exit(1)
