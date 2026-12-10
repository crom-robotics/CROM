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
    declared: str
    current: str
    ros_type: str
    #: What it is: 'in', 'out' (a topic it reads or writes), 'server', 'client' (a service),
    #: 'action_server' or 'action_client' (an action, moved with all its parts).
    kind: str = 'in'


@dataclasses.dataclass(frozen=True)
class Component:
    """A component that can be rewired, and its ports; `machine:/node` names it on its machine."""

    node: str
    pid: int
    ports: tuple
    machine: str


@dataclasses.dataclass(frozen=True)
class Remapped:
    """What a rule did: the port (by the name it was declared with), where it pointed and where it points now."""

    output: bool
    port: str
    before: str
    now: str
    #: What it is, as :attr:`Port.kind` says.
    kind: str = 'in'


def _taken(call):
    pointer = ctypes.c_void_p()
    _lib.check(call(ctypes.byref(pointer)))
    try:
        return ctypes.string_at(pointer).decode('utf-8') if pointer.value else ''
    finally:
        _lib.lib.crom_string_free(pointer)


def _seconds(value, what):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or value != value or value < 0:
        raise Error(Status.ARGUMENT, f'{what} must be a number of seconds, not {value!r}')
    return int(min(value, 86400.0) * 1e9)


def _remapped(text):
    out = []
    for line in text.splitlines():
        fields = line.split('\t')
        if len(fields) == 4:
            out.append(Remapped(fields[0] == 'out', fields[1], fields[2], fields[3], fields[0]))
    return out


def ports():
    """The components of the domain that can be rewired, and their ports: of every machine if this one has a daemon."""
    found = []
    for line in _taken(_lib.lib.crom_remote_ports).splitlines():
        fields = line.split('\t')
        if len(fields) == 3:
            found.append((fields[0], int(fields[1]), [], fields[2]))
        elif len(fields) == 5 and found:
            found[-1][2].append(Port(fields[1] == 'out', fields[2], fields[3], fields[4], fields[1]))
    return [Component(node, pid, tuple(p), machine) for node, pid, p, machine in found]


def remap(node, rules, when_ready=None, timeout=5.0):
    """Point ports of `node` elsewhere.

    `rules` maps each port (by the name it was declared with) to its new topic: a dict, or
    pairs. With `when_ready`, inputs switch only once their new topic has data within that
    many seconds. Waits `timeout` seconds at most. Returns what changed.
    """
    pairs = list(rules.items()) if isinstance(rules, dict) else list(rules)
    words = []
    for pair in pairs:
        if not (isinstance(pair, (tuple, list)) and len(pair) == 2):
            raise Error(Status.ARGUMENT, f'a rule is a port and a topic, not {pair!r}')
        port, topic = (_lib.text(p, 'a rule').decode('utf-8') for p in pair)
        if not port or not topic or any(c.isspace() for c in port + topic):
            raise Error(Status.ARGUMENT, f'{port!r}:={topic!r} is not a port and a topic')
        words.append(f'{port}:={topic}')
    wait = 0 if when_ready is None else max(_seconds(when_ready, 'when_ready'), 1)
    node = _lib.text(node, 'the component')
    joined = ' '.join(words).encode('utf-8')
    limit = _seconds(timeout, 'timeout')
    return _remapped(_taken(lambda out: _lib.lib.crom_remote_remap(node, joined, wait, limit, out)))


def reset(node, timeout=5.0):
    """Point every port of `node` back where it was declared. Returns what changed."""
    node = _lib.text(node, 'the component')
    limit = _seconds(timeout, 'timeout')
    return _remapped(_taken(lambda out: _lib.lib.crom_remote_reset(node, limit, out)))
