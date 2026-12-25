#!/usr/bin/env python3
import crom

Fibonacci = crom.action('example_interfaces/action/Fibonacci')


class FibonacciServer(crom.Component):

    def __init__(self):
        super().__init__('fibonacci_server')
        self.fibonacci = self.serve_action(Fibonacci, '/fibonacci')
        self.sequence = []

    # No thread and no callbacks: each step moves the goal one number forward.
    def step(self, cycle):
        goal = self.fibonacci.goal()
        if goal is None:
            return
        if self.fibonacci.started:
            self.info(f'Goal: order {goal.order}')
            self.sequence = [0, 1]
        if self.fibonacci.stop_requested():
            self.fibonacci.canceled(Fibonacci.Result(sequence=self.sequence))
        elif len(self.sequence) > goal.order:
            self.fibonacci.succeed(Fibonacci.Result(sequence=self.sequence))
            self.info('Goal succeeded')
        else:
            self.sequence.append(self.sequence[-1] + self.sequence[-2])
            self.fibonacci.feedback(Fibonacci.Feedback(sequence=self.sequence))


if __name__ == '__main__':
    crom.init()
    FibonacciServer().run(hz=2.0)  # one number every half second, until Ctrl-C
