#!/usr/bin/env python3
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Writes the seed corpora of the fuzz targets (D-164) next to this script: valid inputs for
the fuzzer to start from. The text seeds are the fixtures of the tests of crom-cli."""

import os
import struct

HERE = os.path.dirname(os.path.abspath(__file__))
CLI = os.path.join(HERE, '..', '..', 'crates', 'crom-cli', 'tests')


def put(target, name, data):
    os.makedirs(os.path.join(HERE, target), exist_ok=True)
    with open(os.path.join(HERE, target, name), 'wb') as f:
        f.write(data if isinstance(data, bytes) else data.encode())


def crc32c(crc, data):
    crc = ~crc & 0xFFFFFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F63B78 if crc & 1 else 0)
    return ~crc & 0xFFFFFFFF


def string(s):
    b = s.encode()
    return struct.pack('<I', len(b)) + b


def record(op, body):
    return bytes([op]) + struct.pack('<Q', len(body)) + body


def mcap(chunked):
    magic = b'\x89MCAP0\r\n'
    schema = record(0x03, struct.pack('<H', 1) + string('std_msgs/msg/String') + string('ros2msg')
                    + struct.pack('<I', 12) + b'string data\n')
    meta = string('offered_qos_profiles') + string('- history: 3\n  depth: 0\n')
    channel = record(0x04, struct.pack('<HH', 1, 1) + string('/chatter') + string('cdr')
                     + struct.pack('<I', len(meta)) + meta)
    hello = bytes([0, 1, 0, 0]) + struct.pack('<I', 6) + b'hello\x00'
    messages = b''.join(record(0x05, struct.pack('<HIQQ', 1, seq, 10 * seq, 10 * seq - 1) + hello)
                        for seq in (1, 2))
    body = schema + channel + messages
    if chunked:
        body = record(0x06, struct.pack('<QQQI', 10, 20, len(body), 0) + string('')
                      + struct.pack('<Q', len(body)) + body)
    head = record(0x01, string('ros2') + string('seed'))
    return magic + head + body + record(0x0F, struct.pack('<I', 0)) \
        + record(0x02, struct.pack('<QQI', 0, 0, 0)) + magic


def blackbox(kind, level, pid, text):
    data = text.encode()
    head = struct.pack('<IHBBIQqq', len(data), kind, level, 0, pid, 5, 6, -1)
    crc = crc32c(crc32c(0, head), data)
    return struct.pack('<I', 0x58425243) + head + struct.pack('<I', crc) + data


def fixture(path, name):
    text = open(os.path.join(CLI, path)).read()
    start = text.index(f'const {name}: &str = "') + len(f'const {name}: &str = "')
    raw = text[start:text.index('";\n', start)]
    if raw.startswith('\\\n'):
        raw = raw[2:]
    return raw.replace('\\n', '\n').replace('\\"', '"')


def main():
    base = fixture('modes.rs', 'BASE')
    put('system', 'kobuki.system.yaml', fixture('deploy.rs', 'KOBUKI'))
    put('system', 'modes.system.yaml', base + fixture('modes.rs', 'MODES'))
    put('system', 'described.yaml', fixture('check.rs', 'DESCRIBED'))
    for v in ('v1', 'v2'):
        put('system', f'describe-{v}.yaml', open(os.path.join(CLI, 'formats', 'describe', f'{v}.yaml')).read())
    put('system', 'modes.table', 'mode\ta\nactive\ta\t/talker\nmode\tb\n')
    put('recording', 'two-messages.mcap', mcap(False))
    put('recording', 'chunked.mcap', mcap(True))
    put('recording', 'blackbox.bin', blackbox(3, 30, 77, '/talker\tsaid') + blackbox(9, 50, 78, ''))
    put('recording', 'qos.yaml', '- history: 1\n  depth: 10\n  reliability: 1\n  durability: 2\n')
    put('recording', 'trace.txt', 'begin /talker 100 200\nend /talker 300\n')
    # The first byte picks the type (see cdr.rs); a CDR header and zeroes after it.
    for which in range(5):
        put('cdr', f'zeroes-{which}', bytes([which, 0, 1, 0, 0]) + bytes(64))
    put('abi', 'make-and-use', bytes([0, 1, 0, 1, 2, 0, 3, 4, 0, 4, 5, 0, 6, 7]))
    put('abi', 'shared-and-mailbox', bytes([9, 0, 0, 10, 1, 10, 0, 11, 3, 1, 2, 3, 12, 0, 4, 64, 13, 1, 14, 2, 9, 9, 15]))
    put('abi', 'alone', bytes([17]) + bytes(range(64)))


if __name__ == '__main__':
    main()
