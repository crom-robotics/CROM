#!/usr/bin/env python3
import crom

AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')


class Asker(crom.Component):

    def __init__(self):
        super().__init__('asker')
        self.service = self.client(AddTwoInts, '/add_two_ints')
        self.count = 0

    # Each cycle (once per second): take the answer to the last request, and ask again.
    def step(self, cycle):
        response = self.service.answer()
        if response is not None:
            self.info(f'The sum is {response.sum}')
        if not self.service.server_ready():
            self.info('Waiting for the server')
            return
        self.count += 1
        self.service.call(AddTwoInts.Request(a=self.count, b=10))  # never waits


if __name__ == '__main__':
    crom.init()
    Asker().run(hz=1.0)  # until Ctrl-C
