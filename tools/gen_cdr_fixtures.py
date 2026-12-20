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

"""Generates CDR ground truth with ROS 2 itself (rclpy), for the crom-idl tests.

One line per case: <type> TAB <cdr hex> TAB <leaves>
Leaves are the values in declaration order, comma separated:
  primitives as the hex of their little-endian bytes, strings as 's' + hex of
  the UTF-8 text, and 'n<count>' before the elements of every sequence.

Usage (inside the Pixi env): python3 tools/gen_cdr_fixtures.py > .../cdr_fixtures.txt
With type names (`example_interfaces/msg/WString`), only those: to add the cases of new
types to the file without changing the rest (which depends on what is installed).

The hash of each type where the fixtures are made goes with them, in
`cdr_fixture_hashes.txt` (type TAB RIHS01 hash, from `crom.message(type).TYPE_HASH`): a
distribution that defines a type otherwise is not compared with these bytes. Write it again
whenever cases are added; the tests fail if a type of the fixtures has no hash.
"""

import random
import struct
import sys

from rclpy.serialization import serialize_message
from rosidl_parser.definition import (
    AbstractSequence, AbstractWString, Array, BasicType, BoundedSequence,
    BoundedString, NamespacedType, UnboundedString)
from rosidl_runtime_py import get_interfaces
from rosidl_runtime_py.utilities import get_message, get_service

FMT = {
    'boolean': '<?', 'octet': '<B', 'char': '<B', 'uint8': '<B', 'int8': '<b',
    'uint16': '<H', 'int16': '<h', 'uint32': '<I', 'int32': '<i',
    'uint64': '<Q', 'int64': '<q', 'float': '<f', 'double': '<d',
}
INT_RANGE = {
    'octet': (0, 255), 'char': (0, 255), 'uint8': (0, 255), 'int8': (-128, 127),
    'uint16': (0, 65535), 'int16': (-32768, 32767),
    'uint32': (0, 2**32 - 1), 'int32': (-2**31, 2**31 - 1),
    'uint64': (0, 2**64 - 1), 'int64': (-2**63, 2**63 - 1),
}
TEXTS = ['', 'a', 'frame', 'base_link', 'ñandú €', 'x' * 7, 'with space', 'odom_1234567']


def basic(rng, name, mode):
    """Returns (python value, leaf text)."""
    if name == 'boolean':
        v = False if mode == 0 else rng.random() < 0.5
    elif name in ('float', 'double'):
        v = 0.0 if mode == 0 else rng.choice([0.0, -0.0, 1.5, -2.25, 1e-3, 3.14159, 1e30, -7.0])
        if name == 'float':
            v = struct.unpack('<f', struct.pack('<f', v))[0]
    else:
        lo, hi = INT_RANGE[name]
        v = 0 if mode == 0 else rng.choice([lo, hi, 0, 1, rng.randint(lo, hi)])
    leaf = struct.pack(FMT[name], v).hex()
    if name == 'octet':
        v = bytes([v])
    return v, leaf


def fill(rng, msg, mode, depth, leaves):
    """Sets every field of msg through its public setter and appends its leaves."""
    names = list(msg.get_fields_and_field_types().keys())
    for name, st in zip(names, msg.SLOT_TYPES):
        v, sub = gen(rng, st, mode, depth)
        setattr(msg, name, v)
        leaves += sub
    if not names:
        leaves.append('00')  # placeholder member of an empty structure


def gen(rng, t, mode, depth=0):
    """Returns (python value, list of leaves) for a rosidl type."""
    if isinstance(t, BasicType):
        v, leaf = basic(rng, t.typename, mode)
        return v, [leaf]
    if isinstance(t, AbstractWString):
        # Text as any string (UTF-8 in the leaves), UTF-16 on the wire; one beyond the
        # basic plane too.
        s = '' if mode == 0 else rng.choice(TEXTS + ['😀 ok'])
        if t.has_maximum_size():
            s = s[:t.maximum_size]
        return s, ['s' + s.encode('utf-8').hex()]
    if isinstance(t, (UnboundedString, BoundedString)):
        s = '' if mode == 0 else rng.choice(TEXTS)
        if isinstance(t, BoundedString):
            s = s[:t.maximum_size]
        return s, ['s' + s.encode('utf-8').hex()]
    if isinstance(t, NamespacedType):
        cls = get_message('/'.join(t.namespaced_name()))
        msg = cls()
        leaves = []
        fill(rng, msg, mode, depth + 1, leaves)
        return msg, leaves
    if isinstance(t, Array):
        n, leaves = t.size, []
    elif isinstance(t, AbstractSequence):
        top = 0 if mode == 0 else (rng.choice([1, 2]) if depth > 1 else rng.choice([0, 1, 2, 3, 9]))
        if isinstance(t, BoundedSequence):
            top = min(top, t.maximum_size)
        n, leaves = top, [f'n{top}']
    else:
        raise TypeError(f'unsupported type {t!r}')
    values = []
    for _ in range(n):
        v, sub = gen(rng, t.value_type, mode, depth + 1)
        values.append(v)
        leaves += sub
    return values, leaves


def has_wstring(t):
    """Whether a rosidl type holds a wstring, itself or in what it contains."""
    if isinstance(t, AbstractWString):
        return True
    if isinstance(t, (Array, AbstractSequence)):
        return has_wstring(t.value_type)
    if isinstance(t, NamespacedType):
        cls = get_message('/'.join(t.namespaced_name()))
        return any(has_wstring(st) for st in cls.SLOT_TYPES)
    return False


def emit(rng, name, cls, modes):
    # Types with a wstring came later: a generator of their own, so that the cases of every
    # other type stay as they were.
    if any(has_wstring(st) for st in cls.SLOT_TYPES):
        rng = random.Random(name)
    for mode in modes:
        msg = cls()
        leaves = []
        fill(rng, msg, mode, 0, leaves)
        data = serialize_message(msg)
        print(f'{name}\t{bytes(data).hex()}\t{",".join(leaves)}')
    return len(modes)


def only(names):
    cases = 0
    for full in names:
        # Their own generator, as in the whole run: the same lines either way.
        cases += emit(random.Random(full), full, get_message(full), [0, 1, 2])
    print(f'{cases} cases', file=sys.stderr)


def main():
    if len(sys.argv) > 1:
        only(sys.argv[1:])
        return
    rng = random.Random(20261206)
    cases = 0
    for pkg, names in sorted(get_interfaces().items()):
        for n in sorted(names):
            kind, base = n.split('/')
            full = f'{pkg}/{kind}/{base}'
            if kind == 'msg':
                cases += emit(rng, full, get_message(full), [0, 1, 2])
            elif kind == 'srv':
                srv = get_service(full)
                cases += emit(rng, full + '_Request', srv.Request, [0, 1])
                cases += emit(rng, full + '_Response', srv.Response, [0, 1])
    print(f'{cases} cases', file=sys.stderr)


if __name__ == '__main__':
    main()
