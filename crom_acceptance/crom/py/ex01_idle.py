#!/usr/bin/env python3
import crom

if __name__ == '__main__':
    crom.init()
    crom.run(crom.Component('idle'))  # no activity: alive until Ctrl-C
