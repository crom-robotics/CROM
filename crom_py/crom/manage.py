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

"""Other components and topics, seen from a program, and asked things without waiting
(D-123): what ``crom ps`` and ``crom top`` read, and what ``crom lifecycle set`` and ``crom
param set`` ask.

    seen = component.observe('/pilot')        # its life cycle and its cycles (outside a step)
    watch = component.topic_watch('/scan')     # a topic, without subscribing
    watch.look().hz                            # publications per second since the last look
    manager = component.manager()              # before the component runs
    asked = manager.set_parameters('/pilot', {'max_speed': 0.3})   # never waits
    asked.outcome()                            # None while it is made; then an AskedOutcome
"""

import ctypes
import dataclasses
import json

from . import _lib
from ._lib import Error, Status

_STATES = {n: _lib.lib.crom_state_name(n).decode() for n in range(1, 5)}
_HOWS = {1: 'failed', 2: 'withdrawn', 3: 'in_progress', 4: 'superseded'}
_CODES = {'configure': 1, 'cleanup': 2, 'activate': 3, 'deactivate': 4, 'shutdown': 5}
PENDING, DONE, NOT_DONE = 0, 1, 2


class _CycleView(ctypes.Structure):
    _fields_ = [('size', ctypes.c_size_t), ('name', ctypes.c_char_p), ('role', ctypes.c_char_p), ('period_ns', ctypes.c_int64),
                ('deadline_ns', ctypes.c_int64), ('cycle', ctypes.c_uint64), ('steps', ctypes.c_uint64),
                ('held', ctypes.c_uint64), ('deadline_misses', ctypes.c_uint64), ('skipped', ctypes.c_uint64),
                ('last_step_ns', ctypes.c_int64), ('max_step_ns', ctypes.c_int64), ('max_late_ns', ctypes.c_int64),
                ('rt_priority', ctypes.c_int32), ('lock_waits', ctypes.c_uint64),
                ('lock_max_wait_ns', ctypes.c_int64), ('lock_max_hold_ns', ctypes.c_int64),
                ('withheld', ctypes.c_uint64)]


class _ComponentView(ctypes.Structure):
    _fields_ = [('size', ctypes.c_size_t), ('node', ctypes.c_char_p), ('state', ctypes.c_int32), ('cause', ctypes.c_char_p),
                ('stuck_ns', ctypes.c_int64), ('pid', ctypes.c_uint32),
                ('cycles', ctypes.POINTER(_CycleView)), ('cycle_count', ctypes.c_size_t)]


class _TopicView(_lib.Sized):
    _fields_ = [('size', ctypes.c_size_t), ('writers', ctypes.c_uint32), ('hz', ctypes.c_double),
                ('age_ns', ctypes.c_int64), ('message_size', ctypes.c_int64), ('memory', ctypes.c_uint64), ('lag', ctypes.c_int64)]


@dataclasses.dataclass(frozen=True)
class CycleView:
    """One cycle of a component: its page in ``crom ps``. Times in seconds."""

    name: str
    """The component name or its component-and-activity name."""

    role: str
    """Runtime role, or an empty string when the runtime reports none."""

    period: float
    """Interval between consecutive cycles in seconds."""

    deadline: float
    """Time allowed to finish a cycle, in seconds."""

    cycle: int
    """Number of the most recently reported cycle."""

    steps: int
    """Number of cycles in which the step actually ran."""

    held: int
    """Number of cycles held by a contract that broke (an input's freshness, a mandatory input)."""

    deadline_misses: int
    """Number of cycles that ended after their deadline."""

    skipped: int
    """Number of cycles that never started."""

    last_step: float
    """Duration of the most recent step in seconds."""

    max_step: float
    """Longest observed step duration in seconds."""

    max_late: float
    """Largest observed delay before a cycle started, in seconds."""

    rt_priority: int
    """Real-time scheduling priority, or zero under ordinary scheduling."""

    lock_waits: int
    """Number of times the cycle waited for guarded state."""

    lock_max_wait: float
    """Longest observed wait for guarded state, in seconds."""

    lock_max_hold: float
    """Longest observed hold of guarded state, in seconds."""

    withheld: int = 0
    """Number of cycles given to the life cycle: a transition, a change of parameters, work in
    quiet (D-182)."""


@dataclasses.dataclass(frozen=True)
class ComponentView:
    """A component as its pages say it: its life cycle (``None`` if it says none), why a
    reaction took it out of work, how long its stuck step had run (``None``), its process
    and its cycles."""

    node: str
    """Fully qualified component name."""

    state: object
    """Lifecycle state name, or `None` if no state was reported."""

    cause: str
    """Reason the component is out of work or stuck, or an empty string."""

    stuck: object
    """Time spent in the stuck step, in seconds, or `None` when it is running normally."""

    pid: int
    """Process ID of the observed component."""

    cycles: list
    """Observed main and activity cycles, as `CycleView` instances."""


@dataclasses.dataclass(frozen=True)
class TopicView:
    """A topic as its slots say it here: live writers, rate since the look before (``None``
    at the first), age of its newest message (``None``), its size (``None``), memory and the
    lag of its slowest reader (``None``)."""

    writers: int
    """Number of live local writers."""

    hz: object
    """Publications per second since the previous look, or `None` for the first look."""

    age: object
    """Age of the latest message in seconds, or `None` when no message is available."""

    size: object
    """Size of the latest message in bytes, or `None` when no message is available."""

    memory: int
    """Bytes of shared memory occupied by the topic."""

    lag: object
    """How far behind the slowest reader is, in messages, or `None` when there is no reader."""


@dataclasses.dataclass(frozen=True)
class AskedOutcome:
    """How a request to another component went: done, or not, with how (``'failed'``,
    ``'withdrawn'``: it will never be made, ``'in_progress'``) and why; and what was asked
    to be told (:meth:`Manager.system_view`)."""

    done: bool
    """Whether the request completed successfully."""

    how: str = ''
    """How an unsuccessful request ended, or an empty string on success."""

    why: str = ''
    """Diagnostic returned by an unsuccessful request, or an empty string when absent."""

    told: object = None
    """Decoded response from a successful request, or `None` when it returned no data."""


def _text(value):
    return value.decode('utf-8') if value else ''


def observe(component, node):
    """The live component ``node`` of the domain of ``component``: a :class:`ComponentView`."""
    answer, view = ctypes.c_void_p(), ctypes.POINTER(_ComponentView)()
    _lib.check(_lib.lib.crom_observe_component(component, _lib.text(node, 'node'), ctypes.byref(answer),
                                               ctypes.byref(view)))
    try:
        v = view.contents
        cycles = [CycleView(_text(c.name), _text(c.role), c.period_ns / 1e9, c.deadline_ns / 1e9, c.cycle, c.steps,
                            c.held, c.deadline_misses, c.skipped, c.last_step_ns / 1e9, c.max_step_ns / 1e9,
                            c.max_late_ns / 1e9, c.rt_priority, c.lock_waits, c.lock_max_wait_ns / 1e9,
                            c.lock_max_hold_ns / 1e9, c.withheld)
                  for c in (_lib.at(v.cycles, i) for i in range(v.cycle_count))]
        return ComponentView(_text(v.node), _STATES.get(v.state), _text(v.cause),
                             None if v.stuck_ns < 0 else v.stuck_ns / 1e9, v.pid, cycles)
    finally:
        _lib.lib.crom_observed_free(answer)


class TopicWatch:
    """A topic looked at again and again without subscribing."""

    def __init__(self, pointer):
        self._pointer = pointer

    def __del__(self):
        if getattr(self, '_pointer', None):
            _lib.lib.crom_topic_watch_destroy(self._pointer)
            self._pointer = None

    def look(self):
        """The topic now: a :class:`TopicView`; its rate is since the look before."""
        v = _TopicView()
        _lib.check(_lib.lib.crom_topic_watch_look(self._pointer, ctypes.byref(v)))
        return TopicView(v.writers, None if v.hz < 0 else v.hz, None if v.age_ns < 0 else v.age_ns / 1e9,
                         None if v.message_size < 0 else v.message_size, v.memory, None if v.lag < 0 else v.lag)


class SystemWatch:
    """``crom top --json``, look after look (D-125)."""

    def __init__(self, pointer):
        self._pointer = pointer

    def __del__(self):
        if getattr(self, '_pointer', None):
            _lib.lib.crom_system_watch_destroy(self._pointer)
            self._pointer = None

    def look(self):
        """What changed in the domain since the look before, as ``crom top --json`` says it."""
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_system_watch_look(self._pointer, ctypes.byref(pointer)))
        return json.loads(_lib.taken_text(pointer))

    def graph(self, all=False):
        """The map since the look before, as ``crom graph --json`` says it, with its rates (D-149).

        ``all`` keeps the topics and services every node has. A watch looks at one thing: one
        for top, another for the map.
        """
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_system_watch_graph(self._pointer, bool(all), ctypes.byref(pointer)))
        return json.loads(_lib.taken_text(pointer))

    def usage(self):
        """What each machine, process and cycle costs, as ``crom usage --json`` says it (D-154).

        Rates are since the look of usage before, ``None`` on the first.
        """
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_system_watch_usage(self._pointer, ctypes.byref(pointer)))
        return json.loads(_lib.taken_text(pointer))


class Manager:
    """Asks other components without waiting: a transition, parameters."""

    def __init__(self, pointer):
        self._pointer = pointer

    def __del__(self):
        if getattr(self, '_pointer', None):
            _lib.lib.crom_manager_destroy(self._pointer)
            self._pointer = None

    def transition(self, node, transition):
        """Take ``node`` through ``transition`` ('configure', 'activate', 'deactivate',
        'cleanup', 'shutdown'), never waiting: an :class:`AskedRequest`."""
        if transition not in _CODES:
            raise Error(Status.ARGUMENT, f'{transition!r} is not a transition')
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_manager_transition(self._pointer, _lib.text(node, 'node'), _CODES[transition],
                                                    ctypes.byref(pointer)))
        return AskedRequest(pointer)

    def system_view(self, what, argument=None):
        """Ask what :func:`crom.system_view` gives, never waiting: an :class:`AskedRequest`
        whose outcome has it in ``told``. A step asks in one cycle and looks in another."""
        pointer = ctypes.c_void_p()
        c_argument = None if argument is None else _lib.text(argument, 'argument')
        _lib.check(_lib.lib.crom_manager_system_view(self._pointer, _lib.text(what, 'what'), c_argument,
                                                     ctypes.byref(pointer)))
        return AskedRequest(pointer)

    def set_parameters(self, node, values):
        """Give ``node`` the parameters ``values`` (a dict) in one request, never waiting:
        judged by it as when given any other way. An :class:`AskedRequest`."""
        from . import _param_to_c, _param_type
        if not isinstance(values, dict) or not values:
            raise Error(Status.ARGUMENT, 'values: a dict of names and values, not empty')
        names, keep, c_values = [], [], (_lib.CParamValue * len(values))()
        for i, (name, value) in enumerate(values.items()):
            kind = _param_type(value)
            if kind is None:
                raise Error(Status.ARGUMENT, f'{name}: {value!r} is not a value a parameter can have')
            c_values[i], kept = _param_to_c(value, kind, name)
            names.append(_lib.text(name, 'name'))
            keep.append(kept)
        c_names = (ctypes.c_char_p * len(names))(*names)
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_manager_set_parameters(self._pointer, _lib.text(node, 'node'), c_names, c_values,
                                                        len(names), ctypes.byref(pointer)))
        return AskedRequest(pointer)


class AskedRequest:
    """A request to another component, to follow."""

    def __init__(self, pointer):
        self._pointer = pointer

    def __del__(self):
        if getattr(self, '_pointer', None):
            _lib.lib.crom_asked_destroy(self._pointer)
            self._pointer = None

    def _said(self, ask, *before, after=()):
        phase, how, why = ctypes.c_int32(), ctypes.c_int32(), ctypes.c_void_p()
        _lib.check(ask(self._pointer, *before, ctypes.byref(phase), ctypes.byref(how), ctypes.byref(why), *after))
        try:
            if phase.value == PENDING:
                return None
            text = ctypes.string_at(why.value).decode('utf-8') if why.value else ''
            if phase.value == DONE:
                return AskedOutcome(True, told=json.loads(text) if text else None)
            return AskedOutcome(False, _HOWS.get(how.value, 'failed'), text)
        finally:
            if why.value:
                _lib.lib.crom_string_free(why)

    def outcome(self):
        """How it went (an :class:`AskedOutcome`), or None while it is made; never waits."""
        return self._said(_lib.lib.crom_asked_outcome)

    def wait(self, timeout):
        """Wait at most ``timeout`` seconds for how it went: outside a step."""
        # The failure is read in this thread (crom_last_error): no `error` asked.
        return self._said(_lib.lib.crom_asked_wait, _lib.ns(timeout, 'timeout'), after=(None,))
