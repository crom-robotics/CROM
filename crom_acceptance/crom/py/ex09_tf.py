#!/usr/bin/env python3
import math

import crom


class TfPublisher(crom.Component):
    """100 Hz: the robot goes round the origin of world."""

    def __init__(self):
        super().__init__('tf_publisher')
        self.broadcaster = self.tf_broadcaster()
        self.start = None
        self.schedule(hz=100.0)

    def step(self, cycle):
        if self.start is None:
            self.start = cycle.now
        angle = 0.5 * (cycle.now - self.start).seconds
        self.broadcaster.send('world', 'robot', cycle.now, crom.Transform.from_xy_yaw(
            2.0 * math.cos(angle), 2.0 * math.sin(angle), angle))


class TfReader(crom.Component):
    """1 Hz: where is the robot in world?"""

    def __init__(self):
        super().__init__('tf_reader')
        self.buffer = self.tf()
        self.schedule(hz=1.0)

    def step(self, cycle):
        found = self.buffer.latest('world', 'robot')
        if found is None:
            self.info(f'Not yet: {self.buffer.why}')  # a lookup never waits
            return
        x, y, _ = found.transform.translation
        ax, ay, _ = found.transform * (1.0, 0.0, 0.0)  # one metre ahead of the robot, as in tf2
        self.info(f'robot at ({x:.2f}, {y:.2f}) in world, looking at ({ax:.2f}, {ay:.2f})')


if __name__ == '__main__':
    crom.init()
    crom.run(TfPublisher(), TfReader())
