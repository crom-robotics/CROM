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


"""The modes of the system, for a program that manages them (D-105).

    modes = component.modes()             # before the component runs
    modes.names()                         # ['nominal', 'degraded', 'safe_stop']
    modes.current()                       # 'nominal'
    request = modes.set('degraded')       # never waits, also inside a step
    request.outcome()                     # None while it changes; then a ModeOutcome
    request.wait(2.0)                     # outside a step

``component.modes(machine='robot')`` for those of another machine. The daemon makes each
change whole; a failure goes to the safe mode, and the outcome says where it is and why.
"""

import ctypes
import dataclasses

from . import _lib
from ._lib import Error, Status

__all__ = ['ModeEvent', 'ModeRequest', 'Modes', 'ModeStatus', 'ModeOutcome']

CHANGING, REACHED, FAILED = 0, 1, 2
# Why a change failed (D-121), as the library numbers it.
_HOWS = {1: 'failed', 2: 'withdrawn', 3: 'in_progress', 4: 'superseded'}
_PHASES = {CHANGING: 'changing', REACHED: 'reached', FAILED: 'failed'}


@dataclasses.dataclass(frozen=True)
class ModeStatus:
    """What the daemon says: the mode asked for, the one reached, how the change stands."""

    number: int
    """Sequence number of the last mode request."""

    asked: str
    """Name of the requested mode."""

    reached: object
    """The last mode reached whole, or None."""

    phase: str
    """'changing', 'reached' or 'failed'."""

    cause: str
    """Reason recorded for the outcome."""

    missing: tuple
    """Items reported as missing for the requested change."""


@dataclasses.dataclass(frozen=True)
class ModeEvent:
    """A change in the history."""

    wall_ns: int
    """Event timestamp on the wall clock, in nanoseconds."""

    domain_ns: int
    """Event timestamp on the domain clock, in nanoseconds."""

    from_mode: object
    """The mode it came from, or None."""

    to: str
    """Name of the target mode."""

    cause: str
    """Reason recorded for the change."""

    phase: str
    """Phase recorded for the change: `'changing'`, `'reached'` or `'failed'`."""

    took: float
    """Duration of the change in seconds."""

    detail: tuple
    """Additional messages recorded during the change."""


@dataclasses.dataclass(frozen=True)
class ModeOutcome:
    """How a change ended: reached, or not, with the mode it is in (or None), why, and how:
    ``'failed'``, ``'withdrawn'`` (a transition not taken in time: it will never be made),
    ``'in_progress'`` (taken, not finished in time) or ``'superseded'`` (another change)."""

    reached: bool
    """Whether the requested mode was reached."""

    now: object = None
    """Mode reported on failure, or `None` if unavailable or the request succeeded."""

    why: str = ''
    """Reason reported for the failure, or an empty string."""

    how: str = ''
    """Kind of unsuccessful outcome, or an empty string on success."""


class _Status(ctypes.Structure):
    _fields_ = [('size', ctypes.c_size_t), ('number', ctypes.c_uint64), ('asked', ctypes.c_char_p), ('reached', ctypes.c_char_p),
                ('phase', ctypes.c_int32), ('cause', ctypes.c_char_p),
                ('missing', ctypes.POINTER(ctypes.c_char_p)), ('missing_count', ctypes.c_size_t),
                ('names', ctypes.POINTER(ctypes.c_char_p)), ('name_count', ctypes.c_size_t)]


class _Event(ctypes.Structure):
    _fields_ = [('size', ctypes.c_size_t), ('wall_ns', ctypes.c_int64), ('domain_ns', ctypes.c_int64), ('from_mode', ctypes.c_char_p),
                ('to', ctypes.c_char_p), ('cause', ctypes.c_char_p), ('phase', ctypes.c_int32),
                ('took_ns', ctypes.c_int64), ('detail', ctypes.POINTER(ctypes.c_char_p)),
                ('detail_count', ctypes.c_size_t)]


def _text(raw):
    return None if raw is None else raw.decode('utf-8')


def _list(items, count):
    return tuple(items[i].decode('utf-8') for i in range(count))


class Modes:
    """The modes of the system: made by :meth:`crom.Component.modes`."""

    def __init__(self, pointer):
        self._pointer = pointer

    def __del__(self):
        self.close()

    def close(self):
        """Let go of the handle (its thread goes with the last request)."""
        if getattr(self, '_pointer', None):
            _lib.lib.crom_modes_destroy(self._pointer)
            self._pointer = None

    def _get(self):
        if not self._pointer:
            raise Error(Status.ARGUMENT, 'the modes were closed')
        return self._pointer

    def _status(self):
        answer, status = ctypes.c_void_p(), ctypes.POINTER(_Status)()
        _lib.check(_lib.lib.crom_modes_status(self._get(), ctypes.byref(answer), ctypes.byref(status)))
        try:
            s = status.contents
            names = _list(s.names, s.name_count)
            said = None if s.number == 0 and not s.asked else ModeStatus(
                s.number, _text(s.asked), _text(s.reached), _PHASES[s.phase], _text(s.cause),
                _list(s.missing, s.missing_count))
            return names, said
        finally:
            _lib.lib.crom_modes_answer_free(answer)

    def names(self):
        """The modes, from the most capable to the safest."""
        return list(self._status()[0])

    def current(self):
        """The mode reached last, or None."""
        said = self._status()[1]
        return None if said is None else said.reached

    def status(self):
        """What the daemon says (a :class:`ModeStatus`), or None while it said nothing."""
        return self._status()[1]

    def history(self, last=20):
        """The last changes, oldest first: :class:`ModeEvent` each."""
        answer, events, count = ctypes.c_void_p(), ctypes.POINTER(_Event)(), ctypes.c_size_t()
        _lib.check(_lib.lib.crom_modes_history(
            self._get(), int(last), ctypes.byref(answer), ctypes.byref(events), ctypes.byref(count)))
        try:
            return [ModeEvent(e.wall_ns, e.domain_ns, _text(e.from_mode), _text(e.to), _text(e.cause),
                          _PHASES[e.phase], e.took_ns / 1e9, _list(e.detail, e.detail_count))
                    for e in (_lib.at(events, i) for i in range(count.value))]
        finally:
            _lib.lib.crom_modes_answer_free(answer)

    def set(self, mode, reason=''):
        """Ask for ``mode``, never waiting: a :class:`ModeRequest` to follow. ``reason``
        (at most 256 bytes) goes into the cause of the change and ``crom mode log``."""
        pointer = ctypes.c_void_p()
        why = _lib.text(reason, 'reason') if reason else None
        _lib.check(_lib.lib.crom_modes_set(self._get(), _lib.text(mode, 'mode'), why, ctypes.byref(pointer)))
        return ModeRequest(pointer)


class ModeRequest:
    """A change of mode asked, to follow."""

    def __init__(self, pointer):
        self._pointer = pointer

    def __del__(self):
        if getattr(self, '_pointer', None):
            _lib.lib.crom_mode_request_destroy(self._pointer)
            self._pointer = None

    def outcome(self):
        """How it ended (a :class:`ModeOutcome`), or None while it changes; never waits."""
        return self._said(_lib.lib.crom_mode_request_outcome)

    def _said(self, ask, *before, after=()):
        # Asks the library (outcome, or wait) and reads what it says.
        phase, now, why, how = ctypes.c_int32(), ctypes.c_void_p(), ctypes.c_void_p(), ctypes.c_int32()
        _lib.check(ask(self._pointer, *before, ctypes.byref(phase), ctypes.byref(now), ctypes.byref(why),
                       ctypes.byref(how), *after))
        try:
            if phase.value == CHANGING:
                return None
            if phase.value == REACHED:
                return ModeOutcome(True)
            take = lambda p: None if not p.value else ctypes.string_at(p.value).decode('utf-8')  # noqa: E731
            return ModeOutcome(False, take(now), take(why) or '', _HOWS.get(how.value, 'failed'))
        finally:
            for p in (now, why):
                if p.value:
                    _lib.lib.crom_string_free(p)

    def wait(self, timeout):
        """Wait at most ``timeout`` seconds for how it ended: outside a step."""
        # The failure is read in this thread (crom_last_error): no `error` asked.
        return self._said(_lib.lib.crom_mode_request_wait, _lib.ns(timeout, 'timeout'), after=(None,))
