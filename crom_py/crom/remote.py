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

"""Rewiring the components of the domain while they run, from outside.

    import crom.remote

    for component in crom.remote.ports():
        print(component.node, [(p.declared, p.current) for p in component.ports])
    crom.remote.remap('/listener', {'/chatter': '/chatter2'})
    crom.remote.reset('/listener')

What `crom remap` does. A port does what it is asked the next time it is read or
written, between cycles in a component that runs them. A remapping is all or nothing:
if a rule cannot be done, nothing changed, and the ``crom.Error`` says why.
"""

import ctypes
import dataclasses

from . import _lib
from ._lib import Error, Status

__all__ = ['Component', 'Port', 'Remapped', 'ports', 'remap', 'reset']


@dataclasses.dataclass(frozen=True)
class Port:
    """A port of a component, as seen from outside."""

    output: bool
    """Whether this port is a topic output."""

    declared: str
    """Declared name, used to identify the port in a remapping rule."""

    current: str
    """Name to which the port is currently bound."""

    ros_type: str
    """ROS type name of the topic, service or action."""

    kind: str = 'in'
    """What it is: 'in', 'out' (a topic it reads or writes), 'server', 'client' (a service),
    'action_server' or 'action_client' (an action, moved with all its parts).
    """


@dataclasses.dataclass(frozen=True)
class Component:
    """A component that can be rewired, and its ports; `machine:/node` names it on its machine."""

    node: str
    """Fully qualified component name."""

    pid: int
    """Process ID of the component."""

    ports: tuple
    """Remote ports exposed by the component, as `Port` instances."""

    machine: str
    """Machine on which the component runs."""


@dataclasses.dataclass(frozen=True)
class Remapped:
    """What a rule did: the port (by the name it was declared with), where it pointed and where it points now."""

    output: bool
    """Whether the changed port is a topic output."""

    port: str
    """Declared name of the remapped port."""

    before: str
    """Name to which the port was bound before the change."""

    now: str
    """Name to which the port is bound after the change."""

    kind: str = 'in'
    """What it is, as :attr:`Port.kind` says."""


class _Port(ctypes.Structure):
    _fields_ = [('size', ctypes.c_size_t), ('kind', ctypes.c_char_p), ('declared', ctypes.c_char_p), ('current', ctypes.c_char_p),
                ('ros_type', ctypes.c_char_p)]


class _Component(ctypes.Structure):
    _fields_ = [('size', ctypes.c_size_t), ('node', ctypes.c_char_p), ('pid', ctypes.c_uint32), ('machine', ctypes.c_char_p),
                ('ports', ctypes.POINTER(_Port)), ('port_count', ctypes.c_size_t)]


class _Change(ctypes.Structure):
    _fields_ = [('size', ctypes.c_size_t), ('kind', ctypes.c_char_p), ('port', ctypes.c_char_p), ('before', ctypes.c_char_p),
                ('now', ctypes.c_char_p)]


class _Rule(ctypes.Structure):
    _fields_ = [('port', ctypes.c_char_p), ('topic', ctypes.c_char_p)]


def _text(raw):
    return raw.decode('utf-8')


def _answer(call, item):
    # The core's answer, copied into Python and freed.
    answer, items, count = ctypes.c_void_p(), ctypes.POINTER(item)(), ctypes.c_size_t()
    _lib.check(call(ctypes.byref(answer), ctypes.byref(items), ctypes.byref(count)))
    try:
        return [_lib.at(items, i) for i in range(count.value)], answer
    except BaseException:
        _lib.lib.crom_remote_free(answer)
        raise


def _remapped(call):
    changes, answer = _answer(call, _Change)
    try:
        return [Remapped(_text(c.kind) == 'out', _text(c.port), _text(c.before), _text(c.now), _text(c.kind))
                for c in changes]
    finally:
        _lib.lib.crom_remote_free(answer)


def ports():
    """The components of the domain that can be rewired, and their ports: of every machine if this one has a daemon."""
    found, answer = _answer(_lib.lib.crom_remote_ports, _Component)
    try:
        return [Component(_text(c.node), c.pid,
                          tuple(Port(_text(p.kind) == 'out', _text(p.declared), _text(p.current), _text(p.ros_type),
                                     _text(p.kind)) for p in (_lib.at(c.ports, j) for j in range(c.port_count))),
                          _text(c.machine)) for c in found]
    finally:
        _lib.lib.crom_remote_free(answer)


def _ruled(call, node, rules, when_ready, timeout):
    # The rules, waits and name as the C interface takes them, for remap and check.
    pairs = list(rules.items()) if isinstance(rules, dict) else list(rules)
    given = (_Rule * max(len(pairs), 1))()
    for i, pair in enumerate(pairs):
        if not (isinstance(pair, (tuple, list)) and len(pair) == 2):
            raise Error(Status.ARGUMENT, f'a rule is a port and a topic, not {pair!r}')
        given[i] = _Rule(_lib.text(pair[0], 'the port of a rule'), _lib.text(pair[1], 'the topic of a rule'))
    wait = 0 if when_ready is None else _lib.ns(when_ready, 'when_ready')
    limit = _lib.ns(timeout, 'timeout')
    node = _lib.text(node, 'the component')
    return _remapped(lambda *out: call(node, given, len(pairs), wait, limit, *out))


def remap(node, rules, when_ready=None, timeout=5.0):
    """Point ports of `node` elsewhere.

    `rules` maps each port (by the name it was declared with) to its new topic: a dict, or
    pairs. With `when_ready`, inputs switch only once their new topic has data within that
    many seconds. Waits `timeout` seconds at most. Returns what changed.
    """
    return _ruled(_lib.lib.crom_remote_remap, node, rules, when_ready, timeout)


def check(node, rules, when_ready=None, timeout=5.0):
    """What remap would do with these rules, without doing it (D-149).

    The same checks, where the component runs, and nothing changed: returns what would
    change, or raises with why for each rule. A remap checks again.
    """
    return _ruled(_lib.lib.crom_remote_check, node, rules, when_ready, timeout)


def reset(node, timeout=5.0):
    """Point every port of `node` back where it was declared. Returns what changed."""
    node = _lib.text(node, 'the component')
    limit = _lib.ns(timeout, 'timeout')
    return _remapped(lambda *out: _lib.lib.crom_remote_reset(node, limit, *out))
