#!/usr/bin/env python3
import crom

Int32 = crom.message('std_msgs/msg/Int32')


class Producer(crom.Component):
    """10 Hz: publishes a count on /numbers."""

    def __init__(self):
        super().__init__('producer')
        self.numbers = self.connect_out(Int32, '/numbers')
        self.count = 0
        self.schedule(hz=10.0)

    def step(self, cycle):
        self.count += 1
        self.numbers.set(Int32(data=self.count))


class Doubler(crom.Component):
    """Runs when /numbers has data: publishes the double on /doubled."""

    def __init__(self):
        super().__init__('doubler')
        self.numbers = self.connect_in(Int32, '/numbers')
        self.doubled = self.connect_out(Int32, '/doubled')
        self.schedule(on_new_data=self.numbers)

    def step(self, cycle):
        for number, _info in self.numbers.drain():
            self.doubled.set(Int32(data=2 * number.data))


class Printer(crom.Component):
    """Runs when /doubled has data: prints it."""

    def __init__(self):
        super().__init__('printer')
        self.doubled = self.connect_in(Int32, '/doubled')
        self.schedule(on_new_data=self.doubled)

    def step(self, cycle):
        for doubled, _info in self.doubled.drain():
            self.info(f'Got {doubled.data}')


if __name__ == '__main__':
    crom.init()
    crom.run(Producer(), Doubler(), Printer())
