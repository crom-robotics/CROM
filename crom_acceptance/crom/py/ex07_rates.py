#!/usr/bin/env python3
import crom


class Ticker(crom.Component):
    """A component that says hello at its own rate."""

    def __init__(self, name, hz):
        super().__init__(name)
        self.count = 0
        self.schedule(hz=hz)

    def step(self, cycle):
        self.count += 1
        self.info(f'Tick {self.count}')


if __name__ == '__main__':
    crom.init()
    # Each at its rate, in its own thread.
    crom.run(Ticker('slow', 1.0), Ticker('medium', 2.0), Ticker('fast', 5.0))
