#!/usr/bin/env python3
import crom

String = crom.message('std_msgs/msg/String')


class Listener(crom.Component):

    def __init__(self):
        super().__init__('listener')
        self.chatter = self.connect_in(String, '/chatter')
        self.schedule(on_new_data=self.chatter)  # no clock: it runs when /chatter has new data

    def step(self, cycle):
        for message, _info in self.chatter.drain():
            self.info(f"I heard: '{message.data}'")


if __name__ == '__main__':
    crom.init()
    Listener().run()  # until Ctrl-C
