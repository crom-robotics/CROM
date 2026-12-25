#!/usr/bin/env python3
import crom

AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')


class Adder(crom.Component):

    def __init__(self):
        super().__init__('adder')
        self.service = self.serve(AddTwoInts, '/add_two_ints')
        self.schedule(on_request=self.service)  # no clock: it runs when a request comes

    def step(self, cycle):
        self.service.serve(self.add)

    def add(self, request):
        total = request.a + request.b
        self.info(f'{request.a} + {request.b} = {total}')
        return AddTwoInts.Response(sum=total)


if __name__ == '__main__':
    crom.init()
    Adder().run()  # until Ctrl-C
