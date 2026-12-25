#!/usr/bin/env python3
import crom

Fibonacci = crom.action('example_interfaces/action/Fibonacci')


class FibonacciClient(crom.Component):

    def __init__(self, order):
        super().__init__('fibonacci_client')
        self.fibonacci = self.action_client(Fibonacci, '/fibonacci')
        self.order = order
        self.sent = False

    # Send the goal once the server is there, then look at how it goes: never waits.
    def step(self, cycle):
        if not self.sent:
            if self.fibonacci.server_ready():
                self.info(f'Sending goal: order {self.order}')
                self.fibonacci.send(Fibonacci.Goal(order=self.order))
                self.sent = True
            return
        feedback = self.fibonacci.feedback()
        if feedback is not None:
            self.info(f'Feedback: {list(feedback.sequence)}')
        outcome = self.fibonacci.result()
        if outcome is not None:
            self.info(f'Result: {list(outcome.result.sequence)}')
            cycle.stop()  # done: the run ends


if __name__ == '__main__':
    crom.init()
    FibonacciClient(8).run(hz=10.0)  # until the result comes
