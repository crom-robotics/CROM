#!/usr/bin/env python3
import crom


class Blinker(crom.Component):

    def __init__(self):
        super().__init__('blinker')
        self.start_in('unconfigured')

    def step(self, cycle):
        """Runs only while active."""
        self.info('Active')

    def on_transition(self, name):
        """Its code for each transition: transition() and the run call it."""
        self.info(f'on_{name}')
        return True


if __name__ == '__main__':
    crom.init()
    node = Blinker()
    node.transition('configure')
    node.transition('activate')
    node.run(hz=1.0)  # goes on from active, until Ctrl-C
    node.transition('deactivate')
    node.transition('shutdown')
    node.info(f'State: {node.state}')
