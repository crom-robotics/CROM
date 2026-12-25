#!/usr/bin/env python3
import crom


def main():
    node = crom.Component('hello')
    rate = crom.Rate(2.0)  # 2 Hz: every half second, without drift
    count = 0
    while crom.ok():
        count += 1
        node.info(f'Hello {count}')
        rate.sleep()


if __name__ == '__main__':
    crom.init()
    main()
