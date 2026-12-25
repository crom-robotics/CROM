#!/usr/bin/env python3
import crom

String = crom.message('std_msgs/msg/String')


class Talker(crom.Component):

    def __init__(self):
        super().__init__('talker')
        self.chatter = self.connect_out(String, '/chatter')
        self.count = 0

    def step(self, cycle):
        """What it does in each cycle of run()."""
        self.count += 1
        message = String(data=f'Hello World: {self.count}')
        self.info(f"Publishing: '{message.data}'")
        self.chatter.set(message)


if __name__ == '__main__':
    crom.init()
    Talker().run(hz=2.0)  # until Ctrl-C
