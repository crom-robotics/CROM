#!/usr/bin/env python3
import crom


class Hello(crom.Component):

    def __init__(self):
        super().__init__('hello')
        self.count = 0

    def step(self, cycle):
        """What it does in each cycle of run()."""
        self.count += 1
        self.info(f'Hello {self.count}')


if __name__ == '__main__':
    crom.init()
    Hello().run(hz=2.0)  # until Ctrl-C
