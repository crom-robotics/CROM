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

"""CROM for Python: components that read and write topics.

    import crom

    String = crom.message('example_interfaces/msg/String')
    component = crom.Component('talker')
    chatter = component.connect_out(String, '/chatter')
    chatter.set(String(data='Hello World'))

    reader = component.connect_in(String, '/chatter')
    message = reader.get()          # None until someone writes

Every failure is a ``crom.Error``. An object is used by one thread at a time; different
objects may be used from different threads.
"""

import contextlib
import copy
import ctypes
import dataclasses
import enum
import functools
import gc
import itertools
import json
import math
import os
import signal
import sys
import threading
import weakref

from . import _lib
from ._lib import Error, Status
from ._messages import BytesView, decode as _decode, encode as _encode, encode_parts as _encode_parts, message, Message

# crom_in_remap(): switch at once (CROM_REMAP_AT_ONCE in crom.h).
_REMAP_AT_ONCE = -1
# What crom_schedule_set() sets (CROM_SCHEDULE_* in crom.h).
_SCHEDULE_DEADLINE, _SCHEDULE_BUDGET, _SCHEDULE_MAX_CYCLES = 1, 2, 3
_SCHEDULE_STUCK_WARN, _SCHEDULE_STUCK_EXIT = 4, 5
# The defaults of a connection are the core's, read once (D-118): never written here again.
_DEFAULTS = _lib.COptions()
_lib.check(_lib.lib.crom_options_default(ctypes.byref(_DEFAULTS)))

__all__ = [
    'BytesView',
    'Action', 'ActionClient', 'ActionServer', 'Activity', 'Client', 'Component',
    'Duration', 'Time',
    'GenericIn', 'GenericOut', 'GoalsServer', 'Outcome', 'Cycle', 'Error', 'In', 'Chain', 'Mailbox', 'MailboxReceiver',
    'MailboxSender', 'Message', 'Options', 'Out', 'Param', 'Rate', 'run', 'Why',
    'RunReport', 'RunReports', 'SampleInfo', 'Server', 'Service', 'Shared',
    'SharedReader', 'SharedWriter',
    'StampedTransform', 'Status', 'Stop', 'Tf', 'TfBroadcaster', 'Ticket', 'Velocity',
    'Transform', 'Trigger', 'DataTrigger',
    'action', 'action_timeout', 'activity', 'debug', 'error', 'fatal', 'info', 'init', 'installed_types', 'log',
    'message', 'now', 'ok', 'service', 'set_log_level', 'warn',
    'set_on_transition', 'start_in',
    'service_timeout', 'shutdown',
    'system_manager', 'system_modes', 'system_view', 'system_watch', 'type_definition', 'why',
]


@dataclasses.dataclass
class Options:
    """Settings of one connection."""

    capacity: int = _DEFAULTS.capacity
    """Largest message in bytes. Zero (the default): what its type says if it has a
    largest size, and otherwise a small start that grows when a message does not fit.
    Declared, it is where an elastic topic starts, and all there is in a fixed one.
    """

    max_readers: int = _DEFAULTS.max_readers
    """Maximum simultaneous readers per writer. Defaults to 64."""

    depth: int = _DEFAULTS.depth
    """History depth announced on the ROS graph. Defaults to 10."""

    reliable: bool = _DEFAULTS.reliable
    """Reliable (default) or best effort, as announced on the ROS graph."""

    transient_local: bool = _DEFAULTS.transient_local
    """Transient local or volatile (default), as announced on the ROS graph."""

    history: int = _DEFAULTS.history
    """For an output: how many of its last messages are kept besides the latest one, so
    that a reader that drains the topic misses none. Zero, the default, keeps only the latest value.
    """

    local: bool = _DEFAULTS.local
    """Never leaves this machine: an output is not sent outside, an input is not fed from
    outside, even when a node outside publishes the topic. Defaults to False.
    """

    wait_free_readers: int = _DEFAULTS.wait_free_readers
    """How many readers reading at once the writer never waits for. Zero (the default): a
    few to start with, more if they are needed; in a fixed topic, eight.
    """

    fixed: bool = _DEFAULTS.fixed
    """The memory of a written topic is reserved whole from the start and never made
    again: what does not fit is an error. Defaults to False, allowing growth.
    """

    integrity: bool = _DEFAULTS.integrity
    """Its messages are checked: an output adds a check to each one, an input refuses what
    does not match (damaged, of another topic, without a check) as if it had not come. Every
    writer of the topic must add it: declare it where it is written too, or in the system.
    Defaults to False.
    """

    valid_for: float | None = None
    """For an output: how long each message is good for after it is published, in seconds.
    Older, the readers of CROM take it as none: ``get`` gives nothing, and a cycle that
    reads it is held, as with a stale input. ``None`` (the default): for ever.
    """

    wait_free: bool = _DEFAULTS.wait_free
    """For an input of a real-time cycle: it reads only writers that help it, every read in a
    counted number of steps. A writer that gives no help (an elastic one) is then refused
    when the cycle starts. False (the default): such a writer is read in a bounded number
    of tries, and a read overtaken at every try is busy (``busy``).
    """

    def _to_c(self):
        for name, limit in (
                ('capacity', 2**63), ('max_readers', 2**32), ('depth', 2**32), ('history', 2**32),
                ('wait_free_readers', 2**32)):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value < limit:
                raise Error(Status.ARGUMENT, f'options: {name} must be a non-negative integer')
        return _lib.COptions(
            capacity=self.capacity, max_readers=self.max_readers, depth=self.depth,
            reliable=bool(self.reliable), transient_local=bool(self.transient_local),
            local=bool(self.local), history=self.history,
            wait_free_readers=self.wait_free_readers, fixed=bool(self.fixed),
            integrity=bool(self.integrity), valid_for_ns=self._valid_for_ns(),
            wait_free=bool(self.wait_free))

    def _valid_for_ns(self):
        if self.valid_for is None:
            return 0
        return _lib.duration(self.valid_for, 'options: valid_for')


@dataclasses.dataclass(frozen=True)
class SampleInfo:
    """Where a value comes from."""

    seq: int
    """Sequence number given by its writer, starting at 1. Each writer counts on its own."""

    stamp: 'Time'
    """Source timestamp, on the clock of the domain: a :class:`Time`."""

    writer: int
    """Which writer of the topic it comes from, among those this input has seen."""

    lost: int = 0
    """How many messages of the same writer were lost just before this one: overwritten in
    its history before this input read them (D-171). Only a drain says it.
    """


def _sample_info(c):
    """The SampleInfo of a crom_sample_info_t."""
    return SampleInfo(c.seq, Time(c.stamp_ns), c.writer, c.lost)


def _message_class(message_type):
    if isinstance(message_type, str):
        return message(message_type)
    if isinstance(message_type, type) and issubclass(message_type, Message) and message_type.TYPE:
        return message_type
    raise Error(
        Status.ARGUMENT, 'the message type must be a class from crom.message() or a type name')


class _Handle:
    """A handle of the C interface, destroyed once."""

    _destroy = None
    # While the core runs Python code inside a call on it (serve, accept): not to be used.
    _in_use = False

    def __init__(self, pointer):
        self._pointer = pointer

    def _get(self):
        if self._pointer is None:
            raise Error(Status.ARGUMENT, f'this {type(self).__name__} was closed')
        if self._in_use:
            raise Error(Status.WOULD_BLOCK, f'this {type(self).__name__} is used by the code its own call runs')
        return self._pointer

    @contextlib.contextmanager
    def _lend(self):
        # Around a call of the core that runs Python code: that code cannot use or close it.
        pointer = self._get()
        self._in_use = True
        try:
            yield pointer
        finally:
            self._in_use = False

    def close(self):
        """Release it now. Closing twice is harmless; using it afterwards is an error."""
        if self._in_use:
            raise Error(Status.WOULD_BLOCK, f'this {type(self).__name__} is used by the code its own call runs')
        pointer, self._pointer = self._pointer, None
        if pointer is not None:
            type(self)._destroy(pointer)

    def __del__(self):
        try:
            self.close()
        except Exception:  # noqa: B902 - nothing useful can be done while collecting
            pass

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def _release_all(views):
    """Releases the memoryviews ``views``, last first: those that something still uses."""
    kept = []
    for view in reversed(views):
        try:
            view.release()
        except BufferError:
            kept.append(view)
    return kept[::-1]


class In(_Handle):
    """A topic open for reading.

    A value is accepted whole, or not at all (D-166): the core keeps what the input holds (its
    information, its expiry, what it is bound to); this keeps only the decoded copy of it.
    """

    _destroy = _lib.lib.crom_in_destroy
    _PORT = _lib.PORT_IN

    def __init__(self, pointer, cls):
        super().__init__(pointer)
        self._cls = cls
        # The decoded copy of what the core accepted, and which sample of which binding it is.
        self._value = None
        self._key = None
        # The memoryviews of the last view(), over shared memory: released at the next call.
        self._lent = []

    def _release(self):
        """Ends the last view: its buffers raise if used. A buffer still in use (a numpy array
        made from it) cannot end: then nothing more is read, rather than leave it pointing at
        memory that is no longer its own."""
        kept = _release_all(self._lent)
        if kept:
            # What CPython makes to lend a buffer of ours (PEP 688) lives in a cycle until the
            # collector passes: once more after it, before saying anything is in use.
            gc.collect()
            kept = _release_all(kept)
        self._lent = kept
        if kept:
            raise Error(
                Status.ARGUMENT,
                f'{self.topic}: a view read before is still in use (something made from one of its '
                'buffers, like a numpy array): copy what you keep (bytes(...), numpy.array(...)) '
                'and drop the rest before using the input again')

    def close(self):
        """Release it now. Closing twice is harmless; using it afterwards is an error. Not while
        something made from a view of it is in use (see :meth:`view`)."""
        if self._pointer is not None:
            self._release()
        super().close()

    @property
    def topic(self):
        """Fully qualified topic name, as it is now (also after a remap from outside)."""
        return _lib.lib.crom_in_topic(self._get()).decode()

    @property
    def max_age(self):
        """The freshness contract of this input, in seconds; ``None`` for none.

        A cycle of :meth:`Component.run` only runs its step if the input has a value at
        most this old by its source timestamp. As the core keeps it (D-166).
        """
        ns = _lib.lib.crom_in_max_age(self._get())
        return None if ns < 0 else ns / 1e9

    @max_age.setter
    def max_age(self, seconds):
        if seconds is None:
            _lib.check(_lib.lib.crom_in_set_max_age(self._get(), -1))
            return
        _lib.check(_lib.lib.crom_in_set_max_age(self._get(), _lib.duration(seconds, 'max_age')))

    def _held(self, refuse=False):
        """What the core holds: (info, key), info None if nothing; refusing what was handed out."""
        info, available = _lib.CSampleInfo(), ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_settle(self._get(), refuse, ctypes.byref(info), ctypes.byref(available)))
        if not available.value:
            return None, (info.generation, None)
        return _sample_info(info), (info.generation, info.writer, info.seq)

    def _candidate(self, function, lent=None):
        """Takes a candidate (crom_in_take or crom_in_latest) and decodes it: refused through the
        core if it cannot be (and the error raised), the value otherwise; ``None`` if none."""
        self._release()
        data, size = ctypes.c_void_p(), ctypes.c_size_t()
        info, available = _lib.CSampleInfo(), ctypes.c_bool()
        _lib.check(function(
            self._get(), ctypes.byref(data), ctypes.byref(size), ctypes.byref(info),
            ctypes.byref(available)))
        if not available.value:
            return None
        # Decoded straight from shared memory, which stays untouched until the next call.
        view = (ctypes.c_ubyte * size.value).from_address(data.value) if size.value else b''
        try:
            value = _decode(self._cls, view, lent)
        except BaseException:
            self._held(refuse=True)
            raise
        if lent is not None:
            self._lent = lent
        return value

    def _usable(self):
        """Whether the core says the value may be used: not past what its writer said."""
        expired = ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_expired(self._get(), ctypes.byref(expired)))
        return not expired.value

    def view(self):
        """The latest value read in place, or ``None`` if nothing was ever written (D-128).

        Its byte fields (the data of an image, of a point cloud) are :class:`BytesView` objects over
        the shared memory of the topic, read only: nothing is copied. They are valid until the next call
        on this input; used afterwards they raise. Keep what you need by copying it
        (``bytes(...)``, ``numpy.array(...)``); a numpy array made with ``numpy.frombuffer``
        must be gone before the next call. Inside a step it is the value the topic held when
        the cycle began. It is a reading, as :meth:`get` is: read an input with one of the two.
        """
        value = self._candidate(_lib.lib.crom_in_latest, [])
        if value is None or not self._usable():
            return None
        return value

    def get(self):
        """Return the latest value, or ``None`` if nothing was ever written.

        The value stays available after its writer is gone. With several writers it is the
        value published last, whoever wrote it; see :meth:`drain` to get one from each. A
        message that cannot be decoded raises, and the input keeps the value it had (D-166).
        """
        taken = self._candidate(_lib.lib.crom_in_take)
        held, key = self._held()
        if taken is not None:
            self._value, self._key = taken, key
        elif held is None or key != self._key:
            # Nothing, or a value this did not decode (another binding): none.
            self._value = self._key = None
        if self._value is None or not self._usable():
            return None
        return self._value

    def get_fresh(self, max_age):
        """Like :meth:`get`, but only if the value is at most ``max_age`` seconds old (see
        :meth:`age`)."""
        limit = _lib.duration(max_age, 'max_age')
        value = self.get()
        fresh = ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_fresh(self._get(), limit, ctypes.byref(fresh)))
        return value if fresh.value else None

    def age(self):
        """Seconds the value the input holds is old, by its source timestamp and the clock of the
        domain (a simulator's or a recording's when they drive it). ``None`` before any value,
        for one stamped ahead of the clock (its time is invalid) and for one of before the clock
        started again."""
        age_ns = ctypes.c_int64()
        available = ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_age(self._get(), ctypes.byref(age_ns), ctypes.byref(available)))
        return age_ns.value / 1e9 if available.value else None

    def updated(self):
        """Tell whether a value newer than the one last returned by get() is available."""
        updated = ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_updated(self._get(), ctypes.byref(updated)))
        return updated.value

    def wait(self, timeout):
        """Block until updated() would be true, for at most ``timeout`` seconds."""
        return _wait(_lib.lib.crom_in_wait, self._get(), timeout)

    def drain(self, receive=None):
        """Take the new value of every writer of the topic: those of one writer in the order it
        wrote them, writers merged by when they wrote.

        Returns them as a list of ``(message, info)``; with ``receive``, calls
        ``receive(message, info)`` for each and returns how many there were. Each is accepted
        before ``receive`` sees it; one that cannot be decoded is refused and the input keeps the
        one before (D-166). The others are still delivered and the first exception is raised at
        the end.
        """
        self._release()
        taken, failures = [], []

        def decode(data, size, info, _user):
            # Nothing may be raised through the C interface.
            try:
                view = (ctypes.c_ubyte * size).from_address(data) if size else b''
                value = _decode(self._cls, view)
            except BaseException as error:  # noqa: B902 - re-raised below
                failures.append(error)
                return int(Status.MESSAGE)
            sample = _sample_info(info.contents)
            taken.append((value, sample))
            # Accepted by what decoding says: what receive does does not change it.
            try:
                if receive is not None:
                    receive(value, sample)
            except BaseException as error:  # noqa: B902 - re-raised below
                failures.append(error)
            return 0

        count = ctypes.c_size_t()
        _lib.check(_lib.lib.crom_in_drain_each(
            self._get(), _lib.DECODE_FN(decode), None, ctypes.byref(count)))
        if taken:
            self._value = taken[-1][0]
            self._key = self._held()[1]
        if failures:
            raise failures[0]
        return count.value if receive is not None else taken

    @property
    def info(self):
        """Sequence, timestamp and writer of the value the input holds (what the core accepted)."""
        return self._held()[0]

    @property
    def has_writer(self):
        """Whether the topic currently has a live writer."""
        return bool(_lib.lib.crom_in_has_writer(self._get()))

    @property
    def writers(self):
        """How many live writers the topic has, as of the last read."""
        return _lib.lib.crom_in_writers(self._get())

    @property
    def refused(self):
        """How many messages of its topic it refused: a check that did not match, a damaged
        header, or bytes that could not be decoded (D-166). They were as if they had not come."""
        return _lib.lib.crom_in_refused(self._get())

    @property
    def invalid_times(self):
        """How many values it accepted stamped ahead of the clock of the domain (D-166): kept,
        never fresh, and holding a cycle whose input asks for freshness."""
        return _lib.lib.crom_in_invalid_times(self._get())

    @property
    def lost(self):
        """How many messages of its topic were lost: overwritten in their writer's history
        before a drain read them (D-171). A drain says them too, in the ``lost`` of the info
        of the next message of the same writer."""
        return _lib.lib.crom_in_lost(self._get())

    @property
    def busy(self):
        """How many of its reads in a real-time cycle found nothing because a writer that gives
        it no help (an elastic one) overtook every try (D-177): the input kept what it held,
        and the cycle judged freshness as for a sample that did not come."""
        return _lib.lib.crom_in_busy(self._get())

    def remap(self, topic):
        """Point this input at another topic of the same type, while running."""
        self._remap(topic, _REMAP_AT_ONCE)

    def remap_when_ready(self, topic, timeout):
        """Like remap(), but only once the new topic has data. Returns whether it switched."""
        return self._remap(topic, _lib.ns(timeout, 'timeout'))

    def _remap(self, topic, wait_ns):
        self._release()
        switched = ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_remap(
            self._get(), _lib.text(topic, 'the topic'), wait_ns, ctypes.byref(switched)))
        # What it is bound to now says whether the decoded copy is still its value (get).
        return switched.value


@_lib.FILL_FN
def _fill(buffer, capacity, user):
    """Writes the pieces of a message into the buffer the library lends: its size, or -1."""
    try:
        pieces = ctypes.cast(user, ctypes.POINTER(ctypes.py_object)).contents.value
        size = sum(len(piece) for piece in pieces)
        if size <= capacity:
            into = memoryview((ctypes.c_char * size).from_address(buffer)).cast('B')
            at = 0
            for piece in pieces:
                into[at:at + len(piece)] = piece
                at += len(piece)
            into.release()
        # Larger than the buffer: an elastic topic grows and calls again.
        return size
    except Exception:  # noqa: BLE001 - nothing may cross the C interface
        return -1


class GenericIn(_Handle):
    """A topic open for reading by the name of its type: its messages as CDR bytes."""

    _destroy = _lib.lib.crom_in_destroy
    _PORT = _lib.PORT_IN

    def __init__(self, pointer, type_name):
        super().__init__(pointer)
        self.type = type_name

    @property
    def topic(self):
        """Fully qualified topic name."""
        return _lib.lib.crom_in_topic(self._get()).decode()

    def drain(self, receive=None):
        """The new message of every writer, oldest first, as ``(bytes, info)``; with
        ``receive``, calls ``receive(data, info)`` for each and returns how many there were.
        What ``receive`` raises is raised at the end; the others are still delivered."""
        taken, failures = [], []

        def collect(data, size, info, _user):
            # Nothing may be raised through the C interface.
            try:
                raw = ctypes.string_at(data, size) if size else b''
                sample = _sample_info(info.contents)
                if receive is not None:
                    receive(raw, sample)
                taken.append((raw, sample))
            except BaseException as error:  # noqa: B902 - re-raised below
                failures.append(error)

        count = ctypes.c_size_t()
        _lib.check(_lib.lib.crom_in_drain(self._get(), _lib.SAMPLE_FN(collect), None, ctypes.byref(count)))
        if failures:
            raise failures[0]
        return count.value if receive is not None else taken

    def wait(self, timeout):
        """Sleep until a writer publishes something not drained yet, for at most ``timeout``
        seconds; whether there is. Outside a step."""
        return _wait(_lib.lib.crom_in_wait, self._get(), timeout)

    @property
    def has_writer(self):
        """Whether the topic currently has a live writer."""
        return bool(_lib.lib.crom_in_has_writer(self._get()))

    @property
    def writers(self):
        """How many live writers the topic has, as of the last read."""
        return _lib.lib.crom_in_writers(self._get())

    @property
    def refused(self):
        """How many messages of its topic it refused: a check that did not match, a damaged
        header, or bytes that could not be decoded (D-166). They were as if they had not come."""
        return _lib.lib.crom_in_refused(self._get())

    @property
    def invalid_times(self):
        """How many values it accepted stamped ahead of the clock of the domain (D-166): kept,
        never fresh, and holding a cycle whose input asks for freshness."""
        return _lib.lib.crom_in_invalid_times(self._get())

    @property
    def lost(self):
        """How many messages of its topic were lost: overwritten in their writer's history
        before a drain read them (D-171). A drain says them too, in the ``lost`` of the info
        of the next message of the same writer."""
        return _lib.lib.crom_in_lost(self._get())

    @property
    def busy(self):
        """How many of its reads in a real-time cycle found nothing because a writer that gives
        it no help (an elastic one) overtook every try (D-177): the input kept what it held,
        and the cycle judged freshness as for a sample that did not come."""
        return _lib.lib.crom_in_busy(self._get())


class GenericOut(_Handle):
    """A topic open for writing by the name of its type: it publishes CDR bytes."""

    _destroy = _lib.lib.crom_out_destroy
    _PORT = _lib.PORT_OUT

    def __init__(self, pointer, type_name):
        super().__init__(pointer)
        self.type = type_name

    @property
    def topic(self):
        """Fully qualified topic name."""
        return _lib.lib.crom_out_topic(self._get()).decode()

    @property
    def readers(self):
        """How many inputs read it right now."""
        return _lib.lib.crom_out_readers(self._get())

    def set(self, data):  # noqa: A003 - the name of the operation in every language
        """Publish ``data``, a CDR message of the type with its header, and return its sequence
        number. Bytes that do not start with a little-endian CDR header are refused by the core
        (``Status.ARGUMENT``), and nothing is published."""
        raw = bytes(data)
        seq = ctypes.c_uint64()
        _lib.check(_lib.lib.crom_out_set(self._get(), raw, len(raw), ctypes.byref(seq)))
        return seq.value


class Out(_Handle):
    """A topic open for writing."""

    _destroy = _lib.lib.crom_out_destroy
    _PORT = _lib.PORT_OUT

    def __init__(self, pointer, cls):
        super().__init__(pointer)
        self._cls = cls

    @property
    def topic(self):
        """Fully qualified topic name."""
        return _lib.lib.crom_out_topic(self._get()).decode()

    @property
    def capacity(self):
        """Largest encoded message this topic accepts."""
        return _lib.lib.crom_out_capacity(self._get())

    @property
    def readers(self):
        """How many inputs read this output right now.

        Those of this machine, and one for the gateway while somebody outside (a ROS 2
        node, another machine) asks for the topic. For work that is only worth doing when
        somebody looks.
        """
        return _lib.lib.crom_out_readers(self._get())

    def set(self, value):  # noqa: A003 - the name of the operation in every language
        """Publish a value and return its sequence number.

        If it does not fit in the topic, or cannot be encoded, nothing is published.
        """
        if not isinstance(value, self._cls):
            raise Error(
                Status.MESSAGE, f'expected {self._cls.TYPE}, got {type(value).__name__}')
        parts, last = _encode_parts(value)
        seq = ctypes.c_uint64()
        if parts is None:
            # Small: one buffer, copied into the topic.
            _lib.check(_lib.lib.crom_out_set(self._get(), bytes(last), len(last), ctypes.byref(seq)))
            return seq.value
        # Big fields are copied once, straight into the memory of the topic (D-128).
        pieces = ctypes.py_object((*parts, last))
        _lib.check(_lib.lib.crom_out_set_with(
            self._get(), _fill, ctypes.cast(ctypes.pointer(pieces), ctypes.c_void_p), ctypes.byref(seq)))
        return seq.value

    def remap(self, topic):
        """Move this output to another topic name, while running."""
        _lib.check(_lib.lib.crom_out_remap(self._get(), _lib.text(topic, 'the topic')))


@dataclasses.dataclass(frozen=True)
class Action:
    """An action type: what ``package/action/Name`` describes. See :func:`action`."""

    TYPE: str
    """ROS type name, ``package/action/Name``."""

    Goal: type
    """The class of what is asked for."""

    Result: type
    """The class of what comes at the end."""

    Feedback: type
    """The class of the news while a goal is pursued."""


_actions = {}


def action(ros_type):
    """Return the goal, result and feedback classes of an action (``'package/action/Name'``).

        Fibonacci = crom.action('example_interfaces/action/Fibonacci')
        goal = Fibonacci.Goal(order=10)
    """
    parts = _lib.text(ros_type, 'the action type').decode().split('/')
    if len(parts) != 3 or parts[1] != 'action' or '_' in parts[2] or not all(parts):
        raise Error(Status.TYPE, f"'{ros_type}' is not an action type (package/action/Name)")
    with _services_lock:
        found = _actions.get(ros_type)
        if found is None:
            found = Action(
                ros_type, message(ros_type + '_Goal'), message(ros_type + '_Result'),
                message(ros_type + '_Feedback'))
            _actions[ros_type] = found
        return found


def _action_type(action_type):
    if isinstance(action_type, str):
        return action(action_type)
    if isinstance(action_type, Action):
        return action_type
    raise Error(Status.ARGUMENT, 'the action type must come from crom.action() or be a type name')


#: What a server does with a goal that arrives while it pursues another.
_BUSY = {'replace': 0, 'queue': 1, 'reject': 2}
#: How a goal ends, with the numbers of action_msgs/msg/GoalStatus.
_ENDS = {'succeeded': 4, 'canceled': 5, 'aborted': 6}
#: Where a goal is, by the number the library gives it.
_GOAL_STATUS = {
    0: 'unknown', 1: 'accepted', 2: 'executing', 3: 'canceling', 4: 'succeeded',
    5: 'canceled', 6: 'aborted'}


@dataclasses.dataclass(frozen=True)
class Outcome:
    """How a goal ended, and what it left."""

    status: str
    """``'succeeded'``, ``'canceled'`` or ``'aborted'``."""

    result: object
    """The result."""


def _told(code, error, kept):
    """After a call of the core that ran Python code (D-163): the first exception of that
    code, else the failure the core said, with its reason (``error``, freed here)."""
    reason = _lib.taken_text(error) if error.value else None
    if kept:
        raise kept[0]
    if code != 0:
        raise Error(code, reason or _lib.lib.crom_last_error().decode('utf-8', 'replace'))


def _lent(function, pointer, *before):
    """Call a function of the library that lends bytes; return a view of them, or None."""
    data, size, available = ctypes.c_void_p(), ctypes.c_size_t(), ctypes.c_bool()
    _lib.check(function(
        pointer, *before, ctypes.byref(data), ctypes.byref(size), ctypes.byref(available)))
    if not available.value:
        return None
    return (ctypes.c_ubyte * size.value).from_address(data.value) if size.value else b''


def _goal_id(goal_id):
    if not isinstance(goal_id, (bytes, bytearray)) or len(goal_id) != 16:
        raise Error(Status.ARGUMENT, 'a goal is named by the 16 bytes take_goal() gave')
    c_id = _lib.CGoalId()
    ctypes.memmove(c_id.bytes, bytes(goal_id), 16)
    return c_id


class GoalsServer(_Handle):
    """The server of an action that pursues several goals at once.

    Each goal is named by 16 bytes. In each step the server decides on the goals asked
    for, learns which ones were asked to stop, and says how each one it pursues is going
    or how it ended::

        fibonacci = component.serve_action_goals(Fibonacci, '/fibonacci')

        def step(cycle):
            while (asked := fibonacci.take_goal()) is not None:
                goal_id, goal = asked
                fibonacci.accept(goal_id) if goal.order >= 0 else fibonacci.reject(goal_id)
            for goal_id in fibonacci.pursued():
                fibonacci.feedback(goal_id, news)
    """

    # A port of an activity on requests (D-161).
    _PORT = _lib.PORT_GOALS_SERVER


    _destroy = _lib.lib.crom_goals_server_destroy

    def __init__(self, pointer, action_type):
        super().__init__(pointer)
        self._action = action_type

    @property
    def action(self):
        """The type of the action."""
        return self._action

    def poll(self):
        """Look at what arrived; every other call does it too."""
        _lib.check(_lib.lib.crom_goals_server_poll(self._get()))

    def take_goal(self):
        """Return the next goal asked for, as ``(goal_id, goal)``, or ``None``.

        It must be accepted or rejected. One that cannot be decoded is rejected here, and
        raised.
        """
        c_id = _lib.CGoalId()
        offered = _lent(_lib.lib.crom_goals_server_take_goal, self._get(), ctypes.byref(c_id))
        if offered is None:
            return None
        goal_id = bytes(c_id.bytes)
        try:
            return goal_id, _decode(self._action.Goal, offered)
        except Exception:
            self.reject(goal_id)
            raise

    def _decide(self, goal_id, accept):
        _lib.check(_lib.lib.crom_goals_server_decide(self._get(), ctypes.byref(_goal_id(goal_id)), accept))

    def accept(self, goal_id):
        """Accept a goal: the server pursues it until it says how it ended."""
        self._decide(goal_id, True)

    def reject(self, goal_id):
        """Reject a goal: whoever asked is told."""
        self._decide(goal_id, False)

    def status(self, goal_id):
        """Where a goal is: ``'unknown'``, ``'accepted'``, ``'executing'``, ``'canceling'``,
        ``'succeeded'``, ``'canceled'`` or ``'aborted'``."""
        status = ctypes.c_int32()
        _lib.check(_lib.lib.crom_goals_server_status(
            self._get(), ctypes.byref(_goal_id(goal_id)), ctypes.byref(status)))
        return _GOAL_STATUS.get(status.value, 'unknown')

    def take_cancel(self):
        """Return the next goal asked to stop that the step was not told about, or ``None``.

        The server keeps pursuing it until the step says how it ended.
        """
        c_id, available = _lib.CGoalId(), ctypes.c_bool()
        _lib.check(_lib.lib.crom_goals_server_take_cancel(
            self._get(), ctypes.byref(c_id), ctypes.byref(available)))
        return bytes(c_id.bytes) if available.value else None

    def pursued(self):
        """Return the goals being pursued right now."""
        count = ctypes.c_size_t()
        _lib.check(_lib.lib.crom_goals_server_pursued(self._get(), None, 0, ctypes.byref(count)))
        ids = (_lib.CGoalId * count.value)()
        _lib.check(_lib.lib.crom_goals_server_pursued(self._get(), ids, count.value, ctypes.byref(count)))
        return [bytes(ids[i].bytes) for i in range(min(count.value, len(ids)))]

    def _encoded(self, value, cls):
        if not isinstance(value, cls):
            raise Error(Status.MESSAGE, f'expected {cls.TYPE}, got {type(value).__name__}')
        return _encode(value)

    def feedback(self, goal_id, feedback):
        """Say how a goal is going."""
        data = self._encoded(feedback, self._action.Feedback)
        _lib.check(_lib.lib.crom_goals_server_feedback(
            self._get(), ctypes.byref(_goal_id(goal_id)), data, len(data)))

    def _finish(self, goal_id, how, result):
        data = self._encoded(result, self._action.Result)
        _lib.check(_lib.lib.crom_goals_server_finish(
            self._get(), ctypes.byref(_goal_id(goal_id)), _ENDS[how], data, len(data)))

    def succeed(self, goal_id, result):
        """The goal was reached."""
        self._finish(goal_id, 'succeeded', result)

    def abort(self, goal_id, result):
        """The server gives the goal up."""
        self._finish(goal_id, 'aborted', result)

    def canceled(self, goal_id, result):
        """The goal was given up because it was asked to stop."""
        self._finish(goal_id, 'canceled', result)


class ActionServer(_Handle):
    """The server of an action, one goal at a time.

    There is no callback, no thread, and nothing to keep track of: the step asks for the
    goal to work on, and says how it is going or how it ended.

        fibonacci = component.serve_action(Fibonacci, '/fibonacci')

        def step(cycle):
            goal = fibonacci.goal()
            if goal is None:
                return
            if fibonacci.started:
                ...                         # a new goal: start from scratch
            if fibonacci.stop_requested():
                fibonacci.canceled(so_far)
            elif done:
                fibonacci.succeed(result)
            else:
                fibonacci.feedback(news)
    """

    # A port of an activity on requests (D-161).
    _PORT = _lib.PORT_ACTION_SERVER


    _destroy = _lib.lib.crom_action_server_destroy

    def __init__(self, pointer, action_type, accept):
        super().__init__(pointer)
        self._action = action_type
        self._accept = accept
        self._goal = None
        self._started = False
        self._unseen = False

    @property
    def action(self):
        """The type of the action."""
        return self._action

    def goal(self):
        """Return the goal to work on, or ``None``.

        It is the goal being pursued, or the next one that was asked for, which is taken
        here. Call it in every step: it is also what attends whoever asks for results or
        asks to stop. A goal ``accept`` raised on is refused, and its exception raised here
        once the others are judged (a goal it cannot read is refused, and said with a
        ``crom.Error``, ``Status.MESSAGE``); a goal taken meanwhile is given by the next
        call, as started.
        """
        pointer = self._get()
        _lib.check(_lib.lib.crom_action_server_poll(pointer))
        failure = None
        try:
            self._take()
        except BaseException as error:  # noqa: B902 - raised once the goal is known
            failure = error
        data, size = ctypes.c_void_p(), ctypes.c_size_t()
        available, started = ctypes.c_bool(), ctypes.c_bool()
        _lib.check(_lib.lib.crom_action_server_goal(
            pointer, ctypes.byref(data), ctypes.byref(size), ctypes.byref(available),
            ctypes.byref(started)))
        # A goal taken in a call that raised is new for the step that sees it.
        self._started = started.value or (self._unseen and available.value)
        self._unseen = failure is not None and self._started
        if not available.value:
            self._goal = None
        elif self._started or self._goal is None:
            self._goal = _decode(self._action.Goal, _view(data, size))
        if failure is not None:
            raise failure
        return self._goal

    def _take(self):
        # While no goal is pursued the core offers the goals asked for until one is taken
        # (D-163): `accept` judges each here. What it cannot read is refused; what it raises
        # is refused too, and the first exception is raised once the core is done.
        kept = []
        decide = _lib.DECIDE_FN()  # NULL: the first goal is taken without being read
        if self._accept is not None:
            accept, goal_type = self._accept, self._action.Goal

            def judge(_user, data, size, take):
                try:
                    try:
                        goal = _decode(goal_type, ctypes.string_at(data, size))
                    except Exception:  # noqa: B902 - a goal that cannot be read is refused
                        return int(Status.MESSAGE)
                    take[0] = bool(accept(goal))
                    return 0
                except BaseException as error:  # noqa: B902 - raised once the core is done
                    kept.append(error)
                    return int(Status.ARGUMENT)
            decide = _lib.DECIDE_FN(judge)
        taken, error = ctypes.c_bool(), ctypes.c_void_p()
        with self._lend() as pointer:
            code = _lib.lib.crom_action_server_accept(
                pointer, decide, None, ctypes.byref(taken), ctypes.byref(error))
        _told(code, error, kept[:1])

    @property
    def started(self):
        """Whether the goal :meth:`goal` just gave is a new one: time to start from scratch."""
        return self._started

    def stop_requested(self):
        """Tell whether the goal being pursued was asked to stop.

        By whoever asked for it, or by a newer goal (``when_busy='replace'``).
        """
        requested = ctypes.c_bool()
        _lib.check(_lib.lib.crom_action_server_stop_requested(self._get(), ctypes.byref(requested)))
        return requested.value

    def _encoded(self, value, cls):
        if not isinstance(value, cls):
            raise Error(Status.MESSAGE, f'expected {cls.TYPE}, got {type(value).__name__}')
        return _encode(value)

    def feedback(self, feedback):
        """Say how the goal is going."""
        data = self._encoded(feedback, self._action.Feedback)
        _lib.check(_lib.lib.crom_action_server_feedback(self._get(), data, len(data)))

    def _finish(self, how, result):
        data = self._encoded(result, self._action.Result)
        _lib.check(_lib.lib.crom_action_server_finish(self._get(), _ENDS[how], data, len(data)))
        self._goal = None

    def succeed(self, result):
        """The goal was reached: the server is free for the next one."""
        self._finish('succeeded', result)

    def abort(self, result):
        """The server gives the goal up."""
        self._finish('aborted', result)

    def canceled(self, result):
        """The goal was given up because it was asked to stop."""
        self._finish('canceled', result)


class ActionClient(_Handle):
    """A client of an action.

        fibonacci = component.action_client(Fibonacci, '/fibonacci')
        # One call, in a program without a cycle:
        outcome = fibonacci.ask(Fibonacci.Goal(order=10), news=print)
        # In a step, which must not wait:
        fibonacci.send(Fibonacci.Goal(order=10))
        news = fibonacci.feedback()        # the latest news, or None
        outcome = fibonacci.result()       # how it ended, or None until it has
    """

    _destroy = _lib.lib.crom_action_client_destroy

    def __init__(self, pointer, action_type, name):
        super().__init__(pointer)
        self._action = action_type
        self._name = name

    @property
    def action(self):
        """The type of the action."""
        return self._action

    @property
    def name(self):
        """The name of the action."""
        return self._name

    def server_ready(self):
        """Whether a server is there. A goal sent while there is none is asked of nobody."""
        ready = ctypes.c_bool()
        _lib.check(_lib.lib.crom_action_client_ready(self._get(), ctypes.byref(ready)))
        return ready.value

    def send(self, goal):
        """Send a goal, which becomes the one this client follows. It does not wait."""
        data = self._encode_goal(goal)
        _lib.check(_lib.lib.crom_action_client_send(self._get(), data, len(data)))

    def _encode_goal(self, goal):
        if not isinstance(goal, self._action.Goal):
            raise Error(
                Status.MESSAGE, f'expected {self._action.Goal.TYPE}, got {type(goal).__name__}')
        return _encode(goal)

    def _news(self, latest):
        heard = _lent(_lib.lib.crom_action_client_feedback, self._get(), latest)
        return None if heard is None else _decode(self._action.Feedback, heard)

    def feedback(self):
        """Return the latest news of the goal this client follows, once; else ``None``."""
        return self._news(True)

    def result(self):
        """Return how the goal this client follows ended, once, when it has.

        An :class:`Outcome`; ``None`` until then, and afterwards. A goal the server did
        not take raises a ``crom.Error`` (``Status.UNANSWERED``).
        """
        status = ctypes.c_int32()
        ended = _lent(_lib.lib.crom_action_client_result, self._get(), ctypes.byref(status))
        if ended is None:
            return None
        how = {code: name for name, code in _ENDS.items()}.get(status.value, 'aborted')
        return Outcome(how, _decode(self._action.Result, ended))

    @property
    def busy(self):
        """Whether this client follows a goal that has not ended yet."""
        busy = ctypes.c_bool()
        _lib.check(_lib.lib.crom_action_client_busy(self._get(), ctypes.byref(busy)))
        return busy.value

    def stop(self):
        """Ask the server to stop pursuing the goal this client follows."""
        _lib.check(_lib.lib.crom_action_client_stop(self._get()))

    def wait(self, timeout):
        """Block until something may have happened to the goal this client follows (news, or
        its end), for at most ``timeout`` seconds; ``False`` on timeout. For a program without
        a cycle; a step looks with :meth:`feedback` and :meth:`result` instead::

            fibonacci.send(Fibonacci.Goal(order=10))
            while (outcome := fibonacci.result()) is None:
                fibonacci.wait(1.0)
        """
        return _wait(_lib.lib.crom_action_client_wait, self._get(), timeout)

    def ask(self, goal, timeout=None, news=None):
        """Ask for a goal and wait until it ends, all in one.

            outcome = fibonacci.ask(Fibonacci.Goal(order=10), news=print)

        Waits for a server if there is none yet, sends the goal, calls ``news(feedback)``
        with each piece of news, and returns the :class:`Outcome`. Within ``timeout``
        seconds in all; past it the server is asked to stop and a ``crom.Error``
        (``Status.UNANSWERED``) is raised, as it is if nobody serves or the goal is not
        taken.

        For a program without a cycle. Inside a step it is refused
        (``Status.WOULD_BLOCK``): a step must not wait, or it loses its pace. There,
        :meth:`send`, :meth:`feedback` and :meth:`result`.
        """
        if news is not None and not callable(news):
            raise Error(Status.ARGUMENT, 'news must be callable')
        data = self._encode_goal(goal)
        thrown = []

        # What the library hands over: decoded and given to `news`. An exception of `news`
        # does not cross the library: it is raised once the goal has ended.
        def hand_over(pointer, size, _user):
            if thrown or news is None:
                return
            try:
                news(_decode(self._action.Feedback, ctypes.string_at(pointer, size)))
            except BaseException as error:  # noqa: B902 - given back below, whatever it is
                thrown.append(error)

        callback = _lib.BytesFn(hand_over)
        status = ctypes.c_int32()
        result = ctypes.c_void_p()
        size = ctypes.c_size_t()
        with _WaitInTheCore():
            nanoseconds = (_lib.lib.crom_action_timeout() if timeout is None
                           else _lib.ns(timeout, 'timeout'))
            code = _lib.lib.crom_action_client_ask(
                self._get(), data, len(data), nanoseconds, callback, None,
                ctypes.byref(status), ctypes.byref(result), ctypes.byref(size), None)
        if thrown:
            raise thrown[0]
        _lib.check(code)
        how = {code: name for name, code in _ENDS.items()}.get(status.value, 'aborted')
        return Outcome(how, _decode(self._action.Result, ctypes.string_at(result.value or 0, size.value)))


#: The types a parameter can have, with the numbers of rcl_interfaces/msg/ParameterType.
_PARAM_TYPES = {
    'bool': 1, 'integer': 2, 'double': 3, 'string': 4, 'byte_array': 5, 'bool_array': 6,
    'integer_array': 7, 'double_array': 8, 'string_array': 9}


def _is_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


def _param_type(value):
    """Return the type a Python value has as a parameter; ``None`` if it cannot tell."""
    if isinstance(value, bool):
        return 1
    if _is_int(value):
        return 2
    if isinstance(value, float):
        return 3
    if isinstance(value, str):
        return 4
    if isinstance(value, (bytes, bytearray)):
        return 5
    if isinstance(value, (list, tuple)) and value:
        if all(isinstance(item, bool) for item in value):
            return 6
        if all(_is_int(item) for item in value):
            return 7
        if all(_is_int(item) or isinstance(item, float) for item in value):
            return 8
        if all(isinstance(item, str) for item in value):
            return 9
    return None


def _param_to_c(value, kind, what):
    """Build the crom_param_value_t of ``value`` as a parameter of type ``kind``.

    Returns it with what it points to, which must outlive the call it is passed to.
    """
    c_value, keep = _lib.CParamValue(type=kind), None
    wrong = Error(Status.ARGUMENT, f'{what}: {value!r} is not a value of that type')
    try:
        if kind == 1:
            if not isinstance(value, bool):
                raise wrong
            c_value.bool_value = int(value)
        elif kind == 2:
            if not _is_int(value) or not -2**63 <= value < 2**63:
                raise wrong
            c_value.integer_value = value
        elif kind == 3:
            if not (_is_int(value) or isinstance(value, float)):
                raise wrong
            c_value.double_value = float(value)
        elif kind == 4:
            keep = _lib.text(value, what)
            c_value.string_value = keep
        elif kind == 5:
            if not isinstance(value, (bytes, bytearray)):
                raise wrong
            keep = (ctypes.c_uint8 * len(value))(*value)
        elif kind not in (6, 7, 8, 9) or not isinstance(value, (list, tuple)):
            raise wrong
        elif kind == 6:
            if not all(isinstance(item, bool) for item in value):
                raise wrong
            keep = (ctypes.c_uint8 * len(value))(*(int(item) for item in value))
        elif kind == 7:
            if not all(_is_int(item) and -2**63 <= item < 2**63 for item in value):
                raise wrong
            keep = (ctypes.c_int64 * len(value))(*value)
        elif kind == 8:
            if not all(_is_int(item) or isinstance(item, float) for item in value):
                raise wrong
            keep = (ctypes.c_double * len(value))(*(float(item) for item in value))
        else:
            texts = [_lib.text(item, what) for item in value]
            keep = ((ctypes.c_char_p * len(texts))(*texts), texts)
    except OverflowError:
        raise wrong from None
    if kind >= 5:
        array = keep[0] if isinstance(keep, tuple) else keep
        c_value.array = ctypes.cast(array, ctypes.c_void_p)
        c_value.count = len(value)
    return c_value, keep


def _param_from_c(c_value):
    kind, count = c_value.type, c_value.count

    def items(c_type):
        return list((c_type * count).from_address(c_value.array)) if count else []

    if kind == 1:
        return bool(c_value.bool_value)
    if kind == 2:
        return c_value.integer_value
    if kind == 3:
        return c_value.double_value
    if kind == 4:
        return (c_value.string_value or b'').decode('utf-8', 'replace')
    if kind == 5:
        return bytes(items(ctypes.c_uint8))
    if kind == 6:
        return [bool(item) for item in items(ctypes.c_uint8)]
    if kind == 7:
        return items(ctypes.c_int64)
    if kind == 8:
        return items(ctypes.c_double)
    return [(item or b'').decode('utf-8', 'replace') for item in items(ctypes.c_char_p)]


class Param(_Handle):
    """A parameter of a component.

    A value with a name, a type and limits, that can be read and changed from outside
    while the component runs (``ros2 param``). There is no callback: the component reads
    it when it wants to, and a change asked from outside is applied between cycles.

        max_speed = component.param('max_speed', 1.0, range=(0.0, 2.0))
        # In the step:
        limit = max_speed.get()
    """

    _destroy = _lib.lib.crom_param_destroy

    def __init__(self, pointer, name, kind):
        super().__init__(pointer)
        self._name = name
        self._kind = kind

    @property
    def name(self):
        """The name of the parameter."""
        return self._name

    def get(self):
        """Return the value of the parameter."""
        c_value = _lib.CParamValue()
        _lib.check(_lib.lib.crom_param_get(self._get(), ctypes.byref(c_value)))
        return _param_from_c(c_value)

    @property
    def value(self):
        """The value of the parameter: the same as :meth:`get`."""
        return self.get()

    def updated(self):
        """Tell whether the parameter was changed since the last :meth:`get`."""
        updated = ctypes.c_bool()
        _lib.check(_lib.lib.crom_param_updated(self._get(), ctypes.byref(updated)))
        return updated.value

    def set(self, value):  # noqa: A003 - the name of the operation in every language
        """Change the parameter from inside the component.

        The value is checked like one that comes from outside: one that breaks what was
        declared is refused.
        """
        c_value, _keep = _param_to_c(value, self._kind, f'parameter {self._name!r}')
        _lib.check(_lib.lib.crom_param_set(self._get(), ctypes.byref(c_value)))


def _numbers(values, count, what):
    try:
        found = tuple(float(v) for v in values)
    except (TypeError, ValueError):
        found = ()
    if len(found) != count or any(isinstance(v, bool) for v in values):
        raise Error(Status.ARGUMENT, f'{what} must be {count} numbers')
    return found


@dataclasses.dataclass(frozen=True)
class Transform:
    """A rigid transform between two frames: a rotation, then a translation."""

    translation: tuple = (0.0, 0.0, 0.0)
    """x, y, z."""

    rotation: tuple = (0.0, 0.0, 0.0, 1.0)
    """A unit quaternion: x, y, z, w."""

    def __post_init__(self):
        object.__setattr__(self, 'translation', _numbers(self.translation, 3, 'a translation'))
        object.__setattr__(self, 'rotation', _numbers(self.rotation, 4, 'a rotation'))

    @classmethod
    def from_translation(cls, x, y, z):
        """Return a translation without rotation."""
        return cls((x, y, z))

    @classmethod
    def from_xy_yaw(cls, x, y, yaw):
        """Return a transform in the plane: a place and a heading, in radians."""
        x, y, yaw = _numbers((x, y, yaw), 3, 'a place and a heading')
        out = _lib.CTransform()
        _lib.check(_lib.lib.crom_transform_from_xy_yaw(x, y, yaw, ctypes.byref(out)))
        return cls._from_c(out)

    @property
    def yaw(self):
        """The rotation around z, in radians."""
        return _lib.lib.crom_transform_yaw(ctypes.byref(self._to_c()))

    def then(self, other):
        """Return this transform after ``other``.

        With this one from frame B to frame A and ``other`` from C to B, the one from C
        to A.
        """
        if not isinstance(other, Transform):
            raise Error(Status.ARGUMENT, 'a transform is composed with another transform')
        out = _lib.CTransform()
        _lib.check(_lib.lib.crom_transform_then(
            ctypes.byref(self._to_c()), ctypes.byref(other._to_c()), ctypes.byref(out)))
        return Transform._from_c(out)

    def inverse(self):
        """Return the transform that undoes this one."""
        out = _lib.CTransform()
        _lib.check(_lib.lib.crom_transform_inverse(ctypes.byref(self._to_c()), ctypes.byref(out)))
        return Transform._from_c(out)

    def apply(self, point):
        """Return where a point (x, y, z) is after the transform."""
        moved = (ctypes.c_double * 3)(*_numbers(point, 3, 'a point'))
        _lib.check(_lib.lib.crom_transform_apply(ctypes.byref(self._to_c()), ctypes.byref(moved)))
        return tuple(moved)

    def rotate(self, vector):
        """Return a vector (x, y, z: a direction, a velocity, a force) turned, not moved."""
        v = _lib.lib.crom_transform_rotate(self._to_c(), _lib.CVector3(*_numbers(vector, 3, 'a vector')))
        return (v.x, v.y, v.z)

    def __mul__(self, other):
        """``a * b``, as in tf2: ``a`` after another transform ``b``; a point (x, y, z) moved;
        or a ``geometry_msgs`` message (Point, Vector3, Quaternion, Pose, Transform, Wrench,
        PoseWithCovariance, of CROM or of rclpy) in the frame this transform goes to, as
        tf2's ``doTransform``. A stamped one goes through :meth:`Tf.transform`."""
        if isinstance(other, Transform):
            return self.then(other)
        if isinstance(other, (tuple, list)):
            return self.apply(other)
        kind = _geometry_type(other)
        if kind is None:
            return NotImplemented
        if kind.endswith('Stamped'):
            raise Error(Status.ARGUMENT, f'{kind} says its frame: move it with tf.transform(msg, target)')
        return _moved(self, other, kind)

    def _to_c(self):
        return _lib.CTransform(
            (ctypes.c_double * 3)(*self.translation), (ctypes.c_double * 4)(*self.rotation))

    @classmethod
    def _from_c(cls, c):
        return cls(tuple(c.translation), tuple(c.rotation))


def _geometry_type(msg):
    # 'geometry_msgs/msg/Point' of a message of CROM or of rclpy; None for anything else.
    if isinstance(msg, Message):
        return msg.TYPE[len('geometry_msgs/msg/'):] if msg.TYPE.startswith('geometry_msgs/msg/') else None
    module = type(msg).__module__ or ''
    return type(msg).__name__ if module.startswith('geometry_msgs.msg') else None


def _xyz(v):
    return _lib.CVector3(v.x, v.y, v.z)


def _put_xyz(v, c):
    v.x, v.y, v.z = c.x, c.y, c.z


def _pose_c(p):
    return _lib.CTransform((ctypes.c_double * 3)(p.position.x, p.position.y, p.position.z),
                           (ctypes.c_double * 4)(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))


def _put_pose(p, c):
    p.position.x, p.position.y, p.position.z = c.translation
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = c.rotation


def _moved(transform, msg, kind):
    # A copy of `msg` (a geometry_msgs message of type `kind`, not stamped) moved by `transform`.
    t = transform._to_c()
    out = copy.deepcopy(msg)
    if kind in ('Point', 'Point32'):
        moved = (ctypes.c_double * 3)(msg.x, msg.y, msg.z)
        _lib.check(_lib.lib.crom_transform_apply(ctypes.byref(t), ctypes.byref(moved)))
        out.x, out.y, out.z = (type(msg.x)(v) for v in moved)
    elif kind == 'Vector3':
        _put_xyz(out, _lib.lib.crom_transform_rotate(t, _xyz(msg)))
    elif kind == 'Quaternion':
        q = _lib.lib.crom_transform_quaternion(t, _lib.CQuaternion(msg.x, msg.y, msg.z, msg.w))
        out.x, out.y, out.z, out.w = q.x, q.y, q.z, q.w
    elif kind in ('Pose', 'Transform'):
        given = _pose_c(msg) if kind == 'Pose' else Transform(
            (msg.translation.x, msg.translation.y, msg.translation.z),
            (msg.rotation.x, msg.rotation.y, msg.rotation.z, msg.rotation.w))._to_c()
        moved = _lib.CTransform()
        _lib.check(_lib.lib.crom_transform_then(ctypes.byref(t), ctypes.byref(given), ctypes.byref(moved)))
        if kind == 'Pose':
            _put_pose(out, moved)
        else:
            out.translation.x, out.translation.y, out.translation.z = moved.translation
            out.rotation.x, out.rotation.y, out.rotation.z, out.rotation.w = moved.rotation
    elif kind == 'Wrench':
        w = _lib.lib.crom_transform_wrench(t, _lib.CWrench(_xyz(msg.force), _xyz(msg.torque)))
        _put_xyz(out.force, w.force)
        _put_xyz(out.torque, w.torque)
    elif kind == 'PoseWithCovariance':
        given = _lib.CPoseWithCovariance(_pose_c(msg.pose), _lib.CCovariance(
            (ctypes.c_double * 36)(*_numbers(msg.covariance, 36, 'a covariance'))))
        moved = _lib.lib.crom_transform_pose_with_covariance(t, given)
        _put_pose(out.pose, moved.pose)
        out.covariance = type(msg.covariance)(moved.covariance.values) if not isinstance(
            msg.covariance, list) else list(moved.covariance.values)
    else:
        raise Error(Status.ARGUMENT, f'geometry_msgs/{kind} is not moved by a transform (tf2 does not either)')
    return out


# The field of each stamped type that holds what moves, and its type.
_STAMPED = {
    'PointStamped': ('point', 'Point'), 'Vector3Stamped': ('vector', 'Vector3'),
    'QuaternionStamped': ('quaternion', 'Quaternion'), 'PoseStamped': ('pose', 'Pose'),
    'TransformStamped': ('transform', 'Transform'), 'WrenchStamped': ('wrench', 'Wrench'),
    'PoseWithCovarianceStamped': ('pose', 'PoseWithCovariance'),
}


@dataclasses.dataclass(frozen=True)
class Velocity:
    """How fast a frame moves: see :meth:`Tf.lookup_velocity`."""

    linear: tuple
    """Linear velocity (x, y, z), m/s."""

    angular: tuple
    """Angular velocity (x, y, z), rad/s."""

    stamp: 'Time'
    """The middle of the stretch it was measured over (a :class:`Time`)."""


@dataclasses.dataclass(frozen=True)
class StampedTransform:
    """A transform between two frames at an instant."""

    transform: Transform
    """What takes data in the source frame to the target frame."""

    stamp: 'Time'
    """The instant it holds at (a :class:`Time`); zero between frames that never move with
    respect to each other.
    """

    extrapolated: bool
    """Whether it is a guess ahead of the latest transform known, made by going on at the
    speed the frames had.
    """


def _int64(value, what):
    if isinstance(value, bool) or not isinstance(value, int) or not -2**63 <= value < 2**63:
        raise Error(Status.ARGUMENT, f'{what} must be a whole number of nanoseconds')
    return value


@functools.total_ordering
class Duration:
    """A span of time, with a sign (D-92): what is between two :class:`Time`.

    ``crom.Duration(0.5)`` is half a second; ``crom.Duration(nanoseconds=10)``, ten
    nanoseconds. Its arithmetic saturates instead of overflowing; the rules are the
    library's (``crom_ns_*``), the same in every language. NaN is refused.
    """

    __slots__ = ('_ns',)
    # What a field of a message takes it as (D-179).
    _FIELD_TYPE = 'builtin_interfaces/msg/Duration'

    def __init__(self, seconds=0.0, *, nanoseconds=None):
        # A duration of a message, as it is (D-179): ``crom.Duration(message.timeout)``.
        if getattr(seconds, 'TYPE', None) == self._FIELD_TYPE:
            nanoseconds = _lib.lib.crom_ns_from_msg(seconds.sec, seconds.nanosec)
        if nanoseconds is not None:
            self._ns = _int64(nanoseconds, 'nanoseconds')
            return
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
            raise Error(Status.ARGUMENT, 'a duration is a number of seconds')
        ns = ctypes.c_int64()
        _lib.check(_lib.lib.crom_ns_from_seconds(float(seconds), ctypes.byref(ns)))
        self._ns = ns.value

    @classmethod
    def from_msg(cls, msg):
        """From a ``builtin_interfaces/msg/Duration`` (or anything with sec and nanosec)."""
        return cls(nanoseconds=_lib.lib.crom_ns_from_msg(msg.sec, msg.nanosec))

    @property
    def nanoseconds(self):
        """Its nanoseconds."""
        return self._ns

    @property
    def seconds(self):
        """Its seconds."""
        return self._ns / 1e9

    @property
    def milliseconds(self):
        """Signed milliseconds, including the fractional part."""
        return self._ns / 1e6

    def to_msg(self, cls=None):
        """As a ``builtin_interfaces/msg/Duration`` (or ``cls``, with sec and nanosec): the
        nanoseconds within the second, never negative."""
        return _to_msg(self._ns, cls or message('builtin_interfaces/msg/Duration'))

    def __add__(self, other):
        if not isinstance(other, Duration):
            return NotImplemented
        return Duration(nanoseconds=_lib.lib.crom_ns_add(self._ns, other._ns))

    def __sub__(self, other):
        if not isinstance(other, Duration):
            return NotImplemented
        return Duration(nanoseconds=_lib.lib.crom_ns_sub(self._ns, other._ns))

    def __neg__(self):
        return Duration(nanoseconds=_lib.lib.crom_ns_sub(0, self._ns))

    def __mul__(self, factor):
        if isinstance(factor, bool) or not isinstance(factor, (int, float)):
            return NotImplemented
        ns = ctypes.c_int64()
        _lib.check(_lib.lib.crom_ns_scale(self._ns, float(factor), ctypes.byref(ns)))
        return Duration(nanoseconds=ns.value)

    __rmul__ = __mul__

    def __eq__(self, other):
        return isinstance(other, Duration) and self._ns == other._ns

    def __lt__(self, other):
        if not isinstance(other, Duration):
            return NotImplemented
        return self._ns < other._ns

    def __hash__(self):
        return hash(('Duration', self._ns))

    def __repr__(self):
        return f'crom.Duration(nanoseconds={self._ns})'


@functools.total_ordering
class Time:
    """An instant of the clock of the domain (D-92): nanoseconds since the Unix epoch, on
    the clock of the system, of a simulator or of a recording. What ``cycle.now`` says.
    """

    __slots__ = ('_ns',)
    # What a field of a message takes it as (D-179).
    _FIELD_TYPE = 'builtin_interfaces/msg/Time'

    def __init__(self, nanoseconds=0):
        # A stamp of a message, as it is (D-179): ``crom.Time(message.header.stamp)``.
        if getattr(nanoseconds, 'TYPE', None) == self._FIELD_TYPE:
            nanoseconds = _lib.lib.crom_ns_from_msg(nanoseconds.sec, nanoseconds.nanosec)
        self._ns = _int64(nanoseconds, 'nanoseconds')

    @classmethod
    def from_msg(cls, msg):
        """From a ``builtin_interfaces/msg/Time`` (or anything with sec and nanosec)."""
        return cls(_lib.lib.crom_ns_from_msg(msg.sec, msg.nanosec))

    @property
    def nanoseconds(self):
        """Nanoseconds since the Unix epoch."""
        return self._ns

    @property
    def seconds(self):
        """Seconds since the Unix epoch."""
        return self._ns / 1e9

    def to_msg(self, cls=None):
        """As a ``builtin_interfaces/msg/Time`` (or ``cls``, with sec and nanosec)."""
        return _to_msg(self._ns, cls or message('builtin_interfaces/msg/Time'))

    def __add__(self, other):
        if not isinstance(other, Duration):
            return NotImplemented
        return Time(_lib.lib.crom_ns_add(self._ns, other.nanoseconds))

    def __sub__(self, other):
        if isinstance(other, Time):
            return Duration(nanoseconds=_lib.lib.crom_ns_sub(self._ns, other._ns))
        if isinstance(other, Duration):
            return Time(_lib.lib.crom_ns_sub(self._ns, other.nanoseconds))
        return NotImplemented

    def __eq__(self, other):
        return isinstance(other, Time) and self._ns == other._ns

    def __lt__(self, other):
        if not isinstance(other, Time):
            return NotImplemented
        return self._ns < other._ns

    def __hash__(self):
        return hash(('Time', self._ns))

    def __repr__(self):
        return f'crom.Time({self._ns})'


def _to_msg(ns, cls):
    sec, nanosec = ctypes.c_int32(), ctypes.c_uint32()
    _lib.check(_lib.lib.crom_ns_to_msg(ns, ctypes.byref(sec), ctypes.byref(nanosec)))
    return cls(sec=sec.value, nanosec=nanosec.value)


def _instant(value, what):
    if not isinstance(value, Time):
        raise Error(Status.ARGUMENT, f'{what} must be a crom.Time (cycle.now)')
    return value.nanoseconds


# Why the last lookup of each thread gave nothing (Tf.why).
_tf_why = threading.local()


class Tf(_Handle):
    """The transforms between frames, as a component knows them: the TF of ROS 2.

    Made by :meth:`Component.tf`, read from ``/tf`` and ``/tf_static``::

        tf = component.tf()

        def step(cycle):
            found = tf.at('map', 'laser', cycle.now)
            if found is None:
                ...  # tf.why says what is missing; ask again in the next cycle
            else:
                ...  # found.transform, found.extrapolated

    A lookup never waits. :meth:`Component.run` takes in what arrived when each cycle
    begins, and the picture holds still during the step. Between two transforms the
    answer is interpolated, as tf2 does; a little ahead of the latest one (50 ms, or 1.5
    times the usual interval between the transforms of the slowest frame on the way if
    that is further) it is where the frames would be by going on at the speed they had,
    and it says so.
    """

    _destroy = _lib.lib.crom_tf_destroy

    @property
    def why(self):
        """Why the last lookup of this thread gave nothing; empty if it gave a transform.

        Of the thread, as in C++: activities that share a buffer look up from their own
        threads, and one does not overwrite what another was told."""
        return getattr(_tf_why, 'text', '')

    def _looked_up(self, status, found):
        if status == Status.TRANSFORM:
            _tf_why.text = _lib.lib.crom_last_error().decode('utf-8', 'replace')
            return None
        _lib.check(status)
        _tf_why.text = ''
        return StampedTransform(
            Transform._from_c(found.transform), Time(found.stamp_ns), bool(found.extrapolated))

    def at(self, target, source, when):
        """Return what takes data in ``source`` to ``target`` at an instant, or None.

        The instant is a :class:`Time`, as ``cycle.now``. When the
        transform is not known, :attr:`why` says what is missing.
        """
        found = _lib.CStampedTransform()
        return self._looked_up(_lib.lib.crom_tf_at(
            self._get(), _lib.text(target, 'the target frame'),
            _lib.text(source, 'the source frame'), _instant(when, 'when'),
            ctypes.byref(found)), found)

    def latest(self, target, source):
        """Return the latest transform there is between two frames, or None."""
        found = _lib.CStampedTransform()
        return self._looked_up(_lib.lib.crom_tf_latest(
            self._get(), _lib.text(target, 'the target frame'),
            _lib.text(source, 'the source frame'), ctypes.byref(found)), found)

    def at_through(self, target, target_at, source, source_at, fixed):
        """Return ``source`` at one instant to ``target`` at another, or None.

        It goes through ``fixed``, a frame that does not move meanwhile: where something
        seen then is now.
        """
        found = _lib.CStampedTransform()
        return self._looked_up(_lib.lib.crom_tf_at_through(
            self._get(), _lib.text(target, 'the target frame'), _instant(target_at, 'target_at'),
            _lib.text(source, 'the source frame'), _instant(source_at, 'source_at'),
            _lib.text(fixed, 'the fixed frame'), ctypes.byref(found)), found)

    def transform(self, msg, target):
        """Return a stamped ``geometry_msgs`` message in frame ``target``, or None.

        As tf2's ``Buffer.transform``: by the transform at the instant of its header (zero: the
        latest), never waiting; the copy says ``target`` and the instant of that transform.
        PointStamped, PoseStamped, Vector3Stamped (only turned), QuaternionStamped,
        TransformStamped, WrenchStamped and PoseWithCovarianceStamped (its covariance
        turned), of CROM or of rclpy. When the transform is not known, :attr:`why` says why.
        """
        kind = _geometry_type(msg)
        if kind not in _STAMPED:
            raise Error(Status.ARGUMENT, 'tf.transform moves a stamped geometry_msgs message '
                        f'({", ".join(_STAMPED)}), not {type(msg).__name__}')
        found = self.at(target, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        if found is None:
            return None
        field, inner = _STAMPED[kind]
        out = copy.copy(msg)
        setattr(out, field, _moved(found.transform, getattr(msg, field), inner))
        out.header = copy.deepcopy(msg.header)
        out.header.frame_id = target
        out.header.stamp = found.stamp.to_msg(type(msg.header.stamp))
        return out

    def lookup_velocity(self, tracking, observation, time, averaging, *, reference=None,
                        point=(0.0, 0.0, 0.0), point_frame=None):
        """Return how fast ``tracking`` moves with respect to ``observation``, or None.

        As tf2's ``lookupVelocity``: at ``time`` (a :class:`Time`; zero, the latest), measured
        over ``averaging`` seconds; the velocity of ``point`` of ``point_frame`` (by default
        the origin of ``tracking``), and the angular velocity, in ``reference`` (by default
        ``observation``). A :class:`Velocity`.
        """
        found = _lib.CVelocity()
        given = (ctypes.c_double * 3)(*_numbers(point, 3, 'a point'))
        status = _lib.lib.crom_tf_velocity(
            self._get(), _lib.text(tracking, 'the tracking frame'), _lib.text(observation, 'the observation frame'),
            None if reference is None else _lib.text(reference, 'the reference frame'), _lib.CVector3(*given),
            None if point_frame is None else _lib.text(point_frame, 'the frame of the point'),
            _instant(time, 'time'), _lib.duration(averaging, 'averaging'), ctypes.byref(found))
        if status == Status.TRANSFORM:
            _tf_why.text = _lib.lib.crom_last_error().decode('utf-8', 'replace')
            return None
        _lib.check(status)
        _tf_why.text = ''
        return Velocity((found.linear.x, found.linear.y, found.linear.z),
                        (found.angular.x, found.angular.y, found.angular.z), Time(found.stamp_ns))

    def update(self):
        """Take in the transforms that arrived.

        :meth:`Component.run` does it when each cycle begins: this is for a program with
        a loop of its own.
        """
        _lib.check(_lib.lib.crom_tf_update(self._get()))

    def _span(self, function, seconds, what):
        if isinstance(seconds, (int, float)) and not isinstance(seconds, bool) and seconds < 0:
            raise Error(Status.ARGUMENT, f'{what} is negative')
        _lib.check(function(self._get(), _lib.ns(seconds, what)))

    def set_future_extrapolation(self, seconds):
        """Say how far ahead of the latest transform a lookup is still answered at least (0.05).

        Further when the frames are told more slowly: 1.5 times their usual interval.

        Zero turns it off: a lookup ahead of what is known then gives None, as in tf2.
        """
        self._span(_lib.lib.crom_tf_set_future_extrapolation, seconds, 'how far ahead')

    def set_extrapolation_window(self, seconds):
        """Say over which stretch of the past the speed of the frames is measured (0.05)."""
        self._span(_lib.lib.crom_tf_set_extrapolation_window, seconds, 'the window')

    def set_cache(self, seconds):
        """Say how long transforms are kept (10 seconds)."""
        self._span(_lib.lib.crom_tf_set_cache, seconds, 'the cache')

    def _told(self, parent, child, stamp_ns, transform, fixed):
        if not isinstance(transform, Transform):
            raise Error(Status.ARGUMENT, 'a crom.Transform says where a frame is')
        taken = ctypes.c_bool()
        _lib.check(_lib.lib.crom_tf_set(
            self._get(), _lib.text(parent, 'the parent frame'), _lib.text(child, 'the child frame'),
            stamp_ns, ctypes.byref(transform._to_c()), fixed, ctypes.byref(taken)))
        return taken.value

    def set(self, parent, child, stamp, transform):  # noqa: A003 - the name of the operation
        """Tell this buffer, and nobody else, where ``child`` is at an instant.

        What a component knows before it comes back on ``/tf``. Returns whether it was
        kept: a transform that makes no sense, or older than what is kept, is not.
        """
        return self._told(parent, child, _instant(stamp, 'stamp'), transform, False)

    def set_static(self, parent, child, transform):
        """Like :meth:`set`, for a transform that holds at every instant."""
        return self._told(parent, child, 0, transform, True)


class TfBroadcaster(_Handle):
    """Tells where frames are; made by :meth:`Component.tf_broadcaster`.

    The ones that move go on ``/tf``, the ones that do not on ``/tf_static``::

        tf = component.tf_broadcaster()
        tf.send_static('base_link', 'laser', crom.Transform.from_translation(0.2, 0.0, 0.3))

        def step(cycle):
            tf.send('odom', 'base_link', cycle.now, crom.Transform.from_xy_yaw(x, y, yaw))
    """

    _destroy = _lib.lib.crom_tf_broadcaster_destroy

    @staticmethod
    def _transform(transform):
        if not isinstance(transform, Transform):
            raise Error(Status.ARGUMENT, 'a crom.Transform says where a frame is')
        return ctypes.byref(transform._to_c())

    def send(self, parent, child, stamp, transform):
        """Tell where ``child`` is with respect to ``parent`` at an instant."""
        _lib.check(_lib.lib.crom_tf_send(
            self._get(), _lib.text(parent, 'the parent frame'), _lib.text(child, 'the child frame'),
            _instant(stamp, 'stamp'), self._transform(transform)))

    def send_static(self, parent, child, transform):
        """Tell where ``child`` is with respect to ``parent``, for good.

        A transform that holds at every instant, and that whoever arrives later still gets.
        """
        _lib.check(_lib.lib.crom_tf_send_static(
            self._get(), _lib.text(parent, 'the parent frame'), _lib.text(child, 'the child frame'),
            self._transform(transform)))


@dataclasses.dataclass(frozen=True)
class Service:
    """A service type: what ``package/srv/Name`` describes. See :func:`service`."""

    TYPE: str
    """ROS type name, ``package/srv/Name``."""

    Request: type
    """The class of what is asked."""

    Response: type
    """The class of what is answered."""


_services = {}
_services_lock = threading.Lock()


def service(ros_type):
    """Return the request and response classes of a service, given as ``'package/srv/Name'``.

        AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')
        request = AddTwoInts.Request(a=2, b=3)
    """
    parts = _lib.text(ros_type, 'the service type').decode().split('/')
    if len(parts) != 3 or parts[1] != 'srv' or '_' in parts[2] or not all(parts):
        raise Error(Status.TYPE, f"'{ros_type}' is not a service type (package/srv/Name)")
    with _services_lock:
        found = _services.get(ros_type)
        if found is None:
            found = Service(
                ros_type, message(ros_type + '_Request'), message(ros_type + '_Response'))
            _services[ros_type] = found
        return found


def _service_type(service_type):
    if isinstance(service_type, str):
        return service(service_type)
    if isinstance(service_type, Service):
        return service_type
    raise Error(
        Status.ARGUMENT, 'the service type must come from crom.service() or be a type name')


@dataclasses.dataclass(frozen=True)
class Ticket:
    """A request a server took and has not answered yet: it goes back with the answer."""

    client: int
    """Identifier of the client that sent the request."""

    seq: int
    """Sequence number of the request from that client."""


def _view(data, size):
    # Decoded straight from memory that stays untouched until the next call.
    return (ctypes.c_ubyte * size.value).from_address(data.value) if size.value else b''


class Server(_Handle):
    """The server of a service.

    There is no callback: the step of the component looks at the requests that arrived
    and answers them.

        add = component.serve(AddTwoInts, '/add_two_ints')
        # In the step:
        add.serve(lambda request: AddTwoInts.Response(sum=request.a + request.b))
    """

    # A port of an activity on requests (D-161).
    _PORT = _lib.PORT_SERVER


    _destroy = _lib.lib.crom_server_destroy

    def __init__(self, pointer, service_type):
        super().__init__(pointer)
        self._service = service_type

    @property
    def service(self):
        """The type of the service."""
        return self._service

    @property
    def lost(self):
        """How many requests it lost: overwritten in their clients' histories before it took
        them (D-171). Each client is told which: its take raises ``Status.LOST``."""
        return _lib.lib.crom_server_lost(self._get())

    def take(self):
        """Return the next request not taken yet and its ticket, or ``None``.

        Requests come oldest first. One that cannot be decoded is taken, and reported
        with an exception.
        """
        data, size = ctypes.c_void_p(), ctypes.c_size_t()
        ticket, available = _lib.CTicket(), ctypes.c_bool()
        _lib.check(_lib.lib.crom_server_take(
            self._get(), ctypes.byref(data), ctypes.byref(size), ctypes.byref(ticket),
            ctypes.byref(available)))
        if not available.value:
            return None
        taken = Ticket(ticket.client, ticket.seq)
        return _decode(self._service.Request, _view(data, size)), taken

    def reply(self, ticket, response):
        """Answer the request ``ticket`` came with."""
        if not isinstance(ticket, Ticket):
            raise Error(Status.ARGUMENT, 'the ticket must be the one that came with the request')
        if not isinstance(response, self._service.Response):
            raise Error(
                Status.MESSAGE,
                f'expected {self._service.Response.TYPE}, got {type(response).__name__}')
        data = _encode(response)
        c_ticket = _lib.CTicket(ticket.client, ticket.seq)
        _lib.check(_lib.lib.crom_server_reply(
            self._get(), ctypes.byref(c_ticket), data, len(data)))

    def wait(self, timeout):
        """Block until a request is there, for at most ``timeout`` seconds; ``False`` on
        timeout. With it a server serves without a rate of its own::

            while crom.ok():
                if add.wait(1.0):
                    add.serve(answer)
        """
        return _wait(_lib.lib.crom_server_wait, self._get(), timeout)

    def serve(self, answer):
        """Answer every request that arrived with ``answer(request)``; return how many.

        A request that cannot be decoded, or for which ``answer`` raises, gets no answer:
        the others are still answered (by the core) and, at the end, the first exception of
        ``answer`` is raised, or else a ``crom.Error`` (``Status.MESSAGE``) for a request
        that could not be read. ``answer`` must not use this server.
        """
        if not callable(answer):
            raise Error(Status.ARGUMENT, 'answer must be callable')
        kept = []
        request_type, response_type = self._service.Request, self._service.Response

        # The core takes each request and answers it with what this sets (D-163).
        def code(_user, data, size, reply):
            try:
                try:
                    request = _decode(request_type, ctypes.string_at(data, size))
                except Exception:  # noqa: B902 - a request that cannot be read gets no answer
                    return int(Status.MESSAGE)
                response = answer(request)
                if not isinstance(response, response_type):
                    raise Error(
                        Status.MESSAGE,
                        f'expected {response_type.TYPE}, got {type(response).__name__}')
                encoded = _encode(response)
                _lib.check(_lib.lib.crom_reply_set(reply, encoded, len(encoded)))
                return 0
            except BaseException as error:  # noqa: B902 - raised once the others are answered
                kept.append(error)
                return int(Status.ARGUMENT)
        served, error = ctypes.c_size_t(), ctypes.c_void_p()
        with self._lend() as pointer:
            status = _lib.lib.crom_server_serve(
                pointer, _lib.ANSWER_FN(code), None, ctypes.byref(served), ctypes.byref(error))
        _told(status, error, kept[:1])
        return served.value


class Client(_Handle):
    """A client of a service.

        add = component.client(AddTwoInts, '/add_two_ints')
        number = add.call(AddTwoInts.Request(a=2, b=3))
        # Later, in a step:
        answer = add.take()         # (number, response), or None
    """

    _destroy = _lib.lib.crom_client_destroy

    def __init__(self, pointer, service_type, name=''):
        super().__init__(pointer)
        self._service = service_type
        self._name = name

    @property
    def service(self):
        """The type of the service."""
        return self._service

    @property
    def name(self):
        """Fully qualified name of the service."""
        return self._name

    @property
    def lost(self):
        """How many of its calls it was told were lost (D-171): answers overwritten before it
        took them, and requests its server lost. Each loss also raises ``Status.LOST`` once
        from :meth:`take`."""
        return _lib.lib.crom_client_lost(self._get())

    def server_ready(self):
        """Whether a server is there. A request sent while there is none is not answered."""
        ready = ctypes.c_bool()
        _lib.check(_lib.lib.crom_client_ready(self._get(), ctypes.byref(ready)))
        return ready.value

    def call(self, request):
        """Send a request, without waiting; return its number, which its answer carries."""
        data = self._encode_request(request)
        seq = ctypes.c_uint64()
        _lib.check(_lib.lib.crom_client_call(self._get(), data, len(data), ctypes.byref(seq)))
        return seq.value

    def _encode_request(self, request):
        if not isinstance(request, self._service.Request):
            raise Error(
                Status.MESSAGE,
                f'expected {self._service.Request.TYPE}, got {type(request).__name__}')
        return _encode(request)

    def take(self):
        """Return the next answer that arrived, as ``(number, response)``, or ``None``.

        Raises ``Status.LOST`` once for each loss: answers overwritten before they were
        taken, requests its server lost, or answers lost on the link between machines; its
        message says which (D-171). An answer that came after a loss may be returned before
        it is told."""
        data, size = ctypes.c_void_p(), ctypes.c_size_t()
        seq, available = ctypes.c_uint64(), ctypes.c_bool()
        _lib.check(_lib.lib.crom_client_take(
            self._get(), ctypes.byref(data), ctypes.byref(size), ctypes.byref(seq),
            ctypes.byref(available)))
        if not available.value:
            return None
        return seq.value, _decode(self._service.Response, _view(data, size))

    def wait(self, timeout):
        """Block until an answer may have arrived, for at most ``timeout`` seconds."""
        return _wait(_lib.lib.crom_client_wait, self._get(), timeout)

    def ask(self, request, timeout=None):
        """Ask and wait for the answer, all in one.

            response = add.ask(AddTwoInts.Request(a=2, b=3))

        Waits for a server if there is none yet, sends the request and returns its
        answer, within ``timeout`` seconds in all (:func:`service_timeout` if none is
        given). Otherwise it raises a ``crom.Error`` (``Status.UNANSWERED``) that says what
        was missing.

        For a program without a cycle. Inside a step it is refused
        (``Status.WOULD_BLOCK``): a step must not wait, or it loses its pace. There,
        :meth:`call` and :meth:`answer`.
        """
        data = self._encode_request(request)
        answer = ctypes.c_void_p()
        size = ctypes.c_size_t()
        with _WaitInTheCore():
            nanoseconds = (_lib.lib.crom_service_timeout() if timeout is None
                           else _lib.ns(timeout, 'timeout'))
            code = _lib.lib.crom_client_ask(
                self._get(), data, len(data), nanoseconds,
                ctypes.byref(answer), ctypes.byref(size), None)
        _lib.check(code)
        return _decode(self._service.Response, ctypes.string_at(answer.value or 0, size.value))

    def call_wait(self, request, timeout):
        """Send a request and wait for its answer, for at most ``timeout`` seconds.

        Returns ``None`` if it did not arrive in time (it may still arrive: :meth:`take`
        hands it out then). Not for a step that must not block.
        """
        data = self._encode_request(request)
        answer = ctypes.c_void_p()
        size = ctypes.c_size_t()
        available = ctypes.c_bool()
        with _WaitInTheCore():
            code = _lib.lib.crom_client_call_wait(
                self._get(), data, len(data), _lib.ns(timeout, 'timeout'),
                ctypes.byref(answer), ctypes.byref(size), ctypes.byref(available))
        _lib.check(code)
        if not available.value:
            return None
        return _decode(self._service.Response, ctypes.string_at(answer.value or 0, size.value))

    def answer(self):
        """Return the answer to the last request sent with :meth:`call`, once.

        ``None`` until it has arrived, and afterwards. For a step, which must not wait:

            add.call(request)            # in one cycle
            response = add.answer()      # in the ones that follow: None until it is there
        """
        data, size, available = ctypes.c_void_p(), ctypes.c_size_t(), ctypes.c_bool()
        _lib.check(_lib.lib.crom_client_answer(
            self._get(), ctypes.byref(data), ctypes.byref(size), ctypes.byref(available)))
        if not available.value:
            return None
        return _decode(self._service.Response, _view(data, size))


# The work left with Component.when_quiet(), by the number the library knows it by: two
# functions made once, so that none is ever freed while the library is inside it.
_work_keys = itertools.count(1)
_work_left = {}


@_lib.QUIET_FN
def _do_work(key):
    try:
        _work_left[key]()
        return 0
    except BaseException as error:  # noqa: B902 - it must not cross the library
        _lib.fail_transition(error)
        return Status.INTERNAL


@_lib.DROP_FN
def _drop_work(key):
    _work_left.pop(key, None)


# The work waited for with Component.in_quiet(), by its number: [work, result, raised].
_work_waited = {}


@_lib.QUIET_FN
def _do_waited(key):
    call = _work_waited[key]
    try:
        call[1] = call[0]()
        return 0
    except BaseException as error:  # noqa: B902 - it must not cross the library
        call[2] = error
        return Status.INTERNAL


class Component(_Handle):
    """A component. It appears on the ROS graph as a node with this name.

    The domain comes from the environment (``ROS_DOMAIN_ID``, ``CROM_SHM_DIR``) unless
    ``domain_id`` is given, with ``shm_dir`` optionally saying where its shared memory is.
    ``arguments`` (a list like ``sys.argv``) are where it takes its remappings and its
    parameters from, instead of the command line of the process.
    """

    _destroy = _lib.lib.crom_component_destroy

    def __init__(self, name, namespace='/', *, domain_id=None, shm_dir=None, arguments=None):
        pointer = ctypes.c_void_p()
        name, namespace = _lib.text(name, 'the name'), _lib.text(namespace, 'the namespace')
        if arguments is not None:
            if domain_id is not None or shm_dir is not None:
                raise Error(Status.ARGUMENT, 'arguments go with the domain of the environment')
            if isinstance(arguments, (str, bytes)):
                raise Error(Status.ARGUMENT, 'arguments is a list of texts, like sys.argv')
            texts = [_lib.text(argument, 'an argument') for argument in arguments]
            array = (ctypes.c_char_p * len(texts))(*texts)
            _lib.check(_lib.lib.crom_component_create_with(
                name, namespace, array, len(texts), ctypes.byref(pointer)))
        elif domain_id is None:
            if shm_dir is not None:
                raise Error(Status.ARGUMENT, 'shm_dir needs a domain_id')
            _lib.check(_lib.lib.crom_component_create(name, namespace, ctypes.byref(pointer)))
        else:
            if isinstance(domain_id, bool) or not isinstance(domain_id, int) or (
                    not 0 <= domain_id < 2**32):
                raise Error(Status.DOMAIN, f'invalid domain id {domain_id!r}')
            directory = None if shm_dir is None else _lib.text(str(shm_dir), 'shm_dir')
            _lib.check(_lib.lib.crom_component_create_in(
                name, namespace, domain_id, directory, ctypes.byref(pointer)))
        super().__init__(pointer)
        # Its own code for the transitions, given to the core once: whoever makes one calls it.
        self._own_thrown = []
        self._own_code = _own_transition_code(weakref.ref(self), self._own_thrown)
        _lib.check(_lib.lib.crom_component_on_transition(pointer, self._own_code, None))

    def follow(self, leader):
        """Make the life cycle of ``leader`` the life cycle of this component too.

        Several components of one process that are configured, activated and shut down as
        one: every cycle of this component then follows where the main cycles of the leader
        take it. Before the component has any cycle.
        """
        if not isinstance(leader, Component):
            raise Error(Status.ARGUMENT, 'a component follows a crom.Component')
        _lib.check(_lib.lib.crom_component_follow(self._get(), leader._get()))

    def follow_with(self, leader, on_transition):
        """Like follow(), with code of this component for the transitions of the group.

        ``on_transition(name)`` is called with ``'configure'``, ``'activate'``,
        ``'deactivate'``, ``'cleanup'`` or ``'shutdown'``; returning ``False`` refuses. An
        exception is a failure, not a refusal: the transition is not made, the group goes
        through the error processing of ROS 2 (``'error'``) and the run of the leader ends
        with that error. Going up (configure, activate) the leader
        makes it first and then its followers, in the order they followed; if one refuses,
        those that made it are taken back (cleanup, deactivate) in reverse order and
        nobody changes state. Going down (deactivate, cleanup, shutdown) the group stops
        starting steps and waits for those in progress, in every thread; then the
        followers make it in reverse order and the leader last, and the group goes down
        whoever refuses. The code runs in the thread that makes the transition, never
        during a step of the group. Before the leader makes any transition.
        """
        if not isinstance(leader, Component):
            raise Error(Status.ARGUMENT, 'a component follows a crom.Component')
        code = self._transition_code(on_transition)
        _lib.check(_lib.lib.crom_component_follow_with(self._get(), leader._get(), code, None))
        # Kept while the component lives: the library calls it.
        self._on_transition = code

    def transition(self, name, on_transition=None):
        """Make a transition of the life cycle by hand; whether it was made.

        With ``on_transition(name)`` as the code of this component and that of its
        followers, as its main cycles would (see follow_with()); without it, the component's
        own: its ``on_transition`` (a method of its class, or what was given to it), which the
        core uses. Before a run (which then goes on from where they left it), for programs
        without cycles, and for tests. Not made if it does not start from the state the group
        is in, nor if it is refused going up. An error if this component follows another, or
        while a run drives its group, but inside :meth:`when_quiet` and :meth:`in_quiet`.
        """
        codes = {transition: code for code, transition in _TRANSITIONS.items()}
        if name not in codes:
            raise Error(Status.ARGUMENT, f'{name!r} is not a transition')
        # Without code, the component's own, which the core holds (during a run too).
        thrown = self._own_thrown if on_transition is None else []
        code = _lib.TRANSITION_FN() if on_transition is None else self._transition_code(on_transition, thrown)
        made = ctypes.c_bool(False)
        status = _lib.lib.crom_component_transition(self._get(), codes[name], code, None, ctypes.byref(made))
        # What the code raised leaves as it was raised; then what the library says.
        if thrown:
            raise thrown.pop()
        _lib.check(status)
        return made.value

    def when_quiet(self, work):
        """Leave ``work()`` to be done between cycles, with no step in progress.

        In any cycle of the component or of its group. Never waits: it can be asked in a
        step. The thread that drives the life cycle does it a moment later, in the order it
        was asked. Inside, :meth:`transition` makes the transitions of the group and
        parameters can be set, so a program configures itself again without ending its run.
        What is asked from outside meanwhile waits for it. An exception ends the run, which
        says it. Work still waiting when the run ends is dropped.
        """
        if not callable(work):
            raise Error(Status.ARGUMENT, 'work must be callable')

        key = next(_work_keys)
        _work_left[key] = work
        status = _lib.lib.crom_component_when_quiet(self._get(), _do_work, _drop_work, key)
        if status != 0:
            del _work_left[key]
        _lib.check(status)

    def in_quiet(self, work, timeout):
        """Do ``work()`` as :meth:`when_quiet` does and wait for it: what it returns or raises.

        It is code of the transitions of this component (D-180), active or inactive. While
        no run drives the group it runs at once in this thread, and so it does in code for
        the transitions of the group, which holds it. An :class:`Error`: ``Status.CLOSED``
        if the run ends before it ran, ``Status.UNANSWERED`` if it did not start within
        ``timeout`` seconds (then it never runs; begun, it is waited for to its end),
        ``Status.ACTIVITY`` from a step of the group, ``Status.WOULD_BLOCK`` from another
        step or from the thread that does the work of the group, busy elsewhere (it could
        never start): there use :meth:`when_quiet`.
        """
        if not callable(work):
            raise Error(Status.ARGUMENT, 'work must be callable')
        nanoseconds = _lib.duration(timeout, 'timeout')
        key = next(_work_keys)
        call = _work_waited[key] = [work, None, None]
        try:
            status = _lib.lib.crom_component_in_quiet(self._get(), _do_waited, key, nanoseconds)
        finally:
            # Never called once the library returns.
            del _work_waited[key]
        if call[2] is not None:
            raise call[2]
        _lib.check(status)
        return call[1]

    def _transition_code(self, on_transition, thrown=None):
        if not callable(on_transition):
            raise Error(Status.ARGUMENT, 'on_transition must be callable')

        def call(_context, code):
            try:
                return on_transition(_TRANSITIONS.get(code, 'unknown')) is not False
            except BaseException as error:  # noqa: B902 - it must not cross the library
                # A failure, not a refusal: the run that drives it ends with it.
                if thrown is not None and not thrown:
                    thrown.append(error)
                _lib.fail_transition(error)
                return False
        return _lib.TRANSITION_FN(call)

    @property
    def name(self):
        """Name of the component, as it is once its arguments are applied."""
        return _lib.lib.crom_component_name(self._get()).decode()

    @property
    def namespace(self):
        """Namespace of the component."""
        return _lib.lib.crom_component_namespace(self._get()).decode()

    def mode_epoch(self):
        """How many times the system reached another mode: to see, outside a cycle,
        whether it moved since an earlier look. A step reads ``cycle.mode_changed``."""
        return _lib.lib.crom_component_mode_epoch(self._get())

    @property
    def state(self):
        """Where the component is in its life.

        ``'unconfigured'``, ``'inactive'``, ``'active'`` or ``'finalized'``: what its main
        cycles last made of it, or those of the component it follows.
        """
        now = ctypes.c_int32()
        _lib.check(_lib.lib.crom_component_state(self._get(), ctypes.byref(now)))
        return {code: name for name, code in _STATES.items()}[now.value]

    def connect_in(self, message_type, topic, options=None):
        """Connect to a typed topic for reading.

        `message_type` is a ROS type name such as `'std_msgs/msg/String'` or the class
        returned by `message`. `topic` is resolved in the component's namespace and may
        be remapped. `options` accepts an `Options` instance and defaults to `None`,
        which selects the core's connection settings.

        Returns an `In`. The topic can be opened before it has a writer.
        Raises `Error` if the name is invalid or the existing topic type differs.
        """
        return self._connect(_lib.lib.crom_connect_in, In, message_type, topic, options)

    def connect_out(self, message_type, topic, options=None):
        """Connect to a typed topic for writing and return an `Out`.

        Pass a ROS type name or the class returned by `message` as `message_type`.
        `topic` is resolved in the component's namespace and may be remapped. With
        `options=None` the core chooses the connection defaults.

        A topic admits several writers. Each writer has its own output handle.
        Raises `Error` if the name is invalid or the existing topic type differs.
        """
        return self._connect(_lib.lib.crom_connect_out, Out, message_type, topic, options)

    def connect_in_generic(self, topic, type_name, options=None):
        """Connect for reading to a topic by the name of its type (``'nav_msgs/msg/Odometry'``):
        its messages come as CDR bytes, header included (D-94, D-125). What a bridge or a
        recorder needs. The type must be installed."""
        return self._connect_generic(_lib.lib.crom_connect_in, GenericIn, topic, type_name, options)

    def connect_out_generic(self, topic, type_name, options=None):
        """Connect for writing to a topic by the name of its type: it publishes CDR bytes."""
        return self._connect_generic(_lib.lib.crom_connect_out, GenericOut, topic, type_name, options)

    def param(self, name, default, *, description='', read_only=False, range=None,  # noqa: A002
              type=None, required=False):  # noqa: A002 - the words a person would use
        """Declare a parameter; return its :class:`Param`.

        Its value is ``default`` unless one is given from outside (on the command line:
        ``--ros-args -p name:=value``). The default fixes its type: a bool, an int, a
        float, a str, bytes, or a list of bools, ints, floats or strs. ``type`` says it
        for a default that cannot (an empty list): ``'double_array'``, for example.
        ``range=(min, max)`` are the limits of a number, and ``read_only`` a parameter
        that nobody changes afterwards. ``required`` is a parameter with no value of its
        own: one must be given from outside, or the component is not made (the default only
        says its type). A value that breaks what was declared is refused, at the start or
        later.
        """
        text = _lib.text(name, 'the name of the parameter')
        if type is not None and type not in _PARAM_TYPES:
            raise Error(
                Status.ARGUMENT, f'the type of a parameter is one of {", ".join(_PARAM_TYPES)}')
        kind = _PARAM_TYPES[type] if type is not None else _param_type(default)
        if kind is None:
            raise Error(
                Status.ARGUMENT,
                f'parameter {name!r}: {default!r} does not say its type (see the type argument)')
        c_value, _keep = _param_to_c(default, kind, f'parameter {name!r}')
        c_options = _lib.CParamOptions(
            description=_lib.text(description, 'the description'), read_only=bool(read_only),
            required=bool(required))
        if range is not None:
            try:
                low, high = (float(limit) for limit in range)
            except (TypeError, ValueError):
                raise Error(Status.ARGUMENT, 'range is two numbers: (min, max)') from None
            c_options.has_range, c_options.min, c_options.max = 1, low, high
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_param_declare(
            self._get(), text, ctypes.byref(c_value), ctypes.byref(c_options),
            ctypes.byref(pointer)))
        return Param(pointer, name, kind)

    def now(self):
        """Return what time it is, as a :class:`Time`.

        By the clock of the domain: the clock of the system, or what a simulator or a
        recording that is played back say. Inside a step, ``cycle.now`` is the one to
        use: it is the same for the whole step.
        """
        now = ctypes.c_int64()
        _lib.check(_lib.lib.crom_now_ns(self._get(), ctypes.byref(now)))
        return Time(now.value)

    def tf(self, cycle=None):
        """Return the transforms between frames, to ask where things are: a :class:`Tf`.

        With ``cycle``, as the stages of this component with that name see them
        (``Chain.add(..., cycle=name)``): they keep the picture up to date, and it holds still
        during their steps.
        """
        pointer = ctypes.c_void_p()
        if cycle is None:
            _lib.check(_lib.lib.crom_tf_create(self._get(), ctypes.byref(pointer)))
        else:
            _lib.check(_lib.lib.crom_tf_create_for(
                self._get(), _lib.text(cycle, 'the name of the cycle'), ctypes.byref(pointer)))
        return Tf(pointer)

    def modes(self, machine=None):
        """Return the modes of the system, to see, follow and change them: a :class:`crom.modes.Modes`.

        Of ``machine`` if given; otherwise of this machine, or of the only one that has
        them. Made before the component runs: it has a thread of its own, which sends
        what is asked inside a step (D-105).
        """
        return _system_modes(self._get(), machine)

    def observe(self, node):
        """The live component ``node`` of its domain: its life cycle and its cycles, a
        :class:`crom.manage.ComponentView` (outside a step, D-123)."""
        from . import manage as _manage
        return _manage.observe(self._get(), node)

    def topic_watch(self, topic):
        """A topic looked at again and again without subscribing: a :class:`crom.manage.TopicWatch`."""
        from . import manage as _manage
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_topic_watch_create(self._get(), _lib.text(topic, 'topic'), ctypes.byref(pointer)))
        return _manage.TopicWatch(pointer)

    def system_view(self, what, argument=None):
        """What ``crom <what> --json`` says of its domain, read (D-125): ``'ps'``, ``'graph'``,
        ``'topic list'``, ``'topic info'`` (of the topic ``argument``), ``'clock'``,
        ``'lifecycle list'``, ``'lifecycle get'`` (of the component ``argument``), ``'node list'``,
        ``'service list'``, ``'action list'`` (with where each comes from: crom or ros2), ``'mode'``,
        ``'mode log'``, ``'audit'`` and ``'blackbox'`` (how far back in ``argument``), ``'blackbox
        incidents'``, ``'blackbox show'`` (an incident), ``'trace stats'`` and ``'trace spans'`` (how long to follow the
        traces). ``'param describe'`` asks the node:
        :meth:`crom.manage.Manager.system_view`. The other machines of the domain are asked:
        outside a step."""
        return _system_view(self._get(), what, argument)

    def system_watch(self):
        """``crom top --json`` of its domain, look after look: a :class:`crom.manage.SystemWatch`."""
        return _system_watch(self._get())

    def manager(self, timeout=5.0):
        """Asks other components without waiting, each to answer within ``timeout`` seconds:
        a :class:`crom.manage.Manager`. Made before the component runs (a thread of its own)."""
        return _system_manager(self._get(), timeout)

    def tf_broadcaster(self, options=None):
        """Return what tells where frames are: a :class:`TfBroadcaster`.

        Its outputs take ``options`` (an :class:`Options`): capacity, fixed, readers, local,
        integrity, valid_for; depth and durability are those of TF. Fixed, a real-time reader
        of /tf reads it wait-free (D-177).
        """
        if options is not None and not isinstance(options, Options):
            raise Error(Status.ARGUMENT, 'options must be a crom.Options')
        c_options = (options or Options())._to_c()
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_tf_broadcaster_create_with(
            self._get(), ctypes.byref(c_options), ctypes.byref(pointer)))
        return TfBroadcaster(pointer)

    def param_given(self, name):
        """Tell whether a value for a parameter was given from outside at the start.

        On the command line (``-p name:=value``) or in a parameter file, declared or not.
        """
        given = ctypes.c_bool()
        _lib.check(_lib.lib.crom_param_given(
            self._get(), _lib.text(name, 'the name of the parameter'), ctypes.byref(given)))
        return given.value

    def param_names(self):
        """Give the names of the parameters declared so far, in order."""
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_component_parameter_names(self._get(), ctypes.byref(pointer)))
        listed = _lib.taken_text(pointer)
        return listed.split('\n') if listed else []

    def param_values(self):
        """Give every parameter declared so far with its value now, by name.

        The whole configuration of the component, to show it, save it or sign it.
        """
        values = {}
        for name in self.param_names():
            pointer = ctypes.c_void_p()
            _lib.check(_lib.lib.crom_param_find(
                self._get(), _lib.text(name, 'the name of the parameter'),
                ctypes.byref(pointer)))
            try:
                c_value = _lib.CParamValue()
                _lib.check(_lib.lib.crom_param_get(pointer, ctypes.byref(c_value)))
                values[name] = _param_from_c(c_value)
            finally:
                _lib.lib.crom_param_destroy(pointer)
        return values

    def freeze_parameters(self, reason):
        """Refuse from now on every change of a parameter of this component.

        From outside or from inside, and ``reason`` says why: what a system whose
        configuration was checked does before it moves. Parameters are still read, and
        new ones declared.
        """
        _lib.check(_lib.lib.crom_component_freeze_parameters(
            self._get(), _lib.text(reason, 'the reason')))

    def unfreeze_parameters(self):
        """Let the parameters of this component change again."""
        _lib.check(_lib.lib.crom_component_freeze_parameters(self._get(), None))

    def serve_parameters(self):
        """Answer what was asked about the parameters of this component from outside.

        :meth:`run` does it between steps; a component that runs a loop of its own calls
        it there.
        """
        _lib.check(_lib.lib.crom_component_serve_parameters(self._get()))

    def serve_action(self, action_type, name, options=None, *, accept=None,
                     when_busy='replace'):
        """Serve an action, one goal at a time; return its :class:`ActionServer`.

        ``action_type`` comes from :func:`action` (or is its name). ``accept(goal)`` says
        which goals the server takes: the others are rejected and never reach the step.
        ``when_busy`` is what happens to a goal that arrives while another is pursued:
        ``'replace'`` (it comes next, and the server is told to stop), ``'queue'`` (it
        waits its turn) or ``'reject'``.
        """
        if accept is not None and not callable(accept):
            raise Error(Status.ARGUMENT, 'accept must be callable')
        if when_busy not in _BUSY:
            raise Error(Status.ARGUMENT, f'when_busy is one of {", ".join(_BUSY)}')
        found, pointer = self._action(_lib.lib.crom_serve_action, action_type, name, options)
        server = ActionServer(pointer, found, accept)
        _lib.check(_lib.lib.crom_action_server_when_busy(pointer, _BUSY[when_busy]))
        return server

    def serve_action_goals(self, action_type, name, options=None):
        """Serve an action, several goals at once; return its :class:`GoalsServer`."""
        found, pointer = self._action(_lib.lib.crom_serve_action_goals, action_type, name, options)
        return GoalsServer(pointer, found)

    def action_client(self, action_type, name, options=None):
        """Ask an action; return its :class:`ActionClient`. It need not be served yet."""
        found, pointer = self._action(
            _lib.lib.crom_action_client_create, action_type, name, options)
        return ActionClient(pointer, found, name)

    def _action(self, function, action_type, name, options):
        found = _action_type(action_type)
        if options is not None and not isinstance(options, Options):
            raise Error(Status.ARGUMENT, 'options must be a crom.Options')
        c_options = (options or Options())._to_c()
        pointer = ctypes.c_void_p()
        _lib.check(function(
            self._get(), _lib.text(name, 'the name of the action'), found.TYPE.encode(),
            ctypes.byref(c_options), ctypes.byref(pointer)))
        return found, pointer

    def serve(self, service_type, name, options=None):
        """Serve a service: the requests of every client arrive at the returned server.

        ``service_type`` comes from :func:`service` (or is its name). The capacity of
        ``options`` is the largest request and the largest response. A server does not
        get what was asked before it started.
        """
        return self._service(_lib.lib.crom_serve, Server, service_type, name, options)

    def client(self, service_type, name, options=None):
        """Make requests to a service. It does not need to be served yet."""
        return self._service(_lib.lib.crom_client_create, Client, service_type, name, options)

    def _service(self, function, wrapper, service_type, name, options):
        found = _service_type(service_type)
        if options is not None and not isinstance(options, Options):
            raise Error(Status.ARGUMENT, 'options must be a crom.Options')
        c_options = (options or Options())._to_c()
        pointer = ctypes.c_void_p()
        _lib.check(function(
            self._get(), _lib.text(name, 'the name of the service'), found.TYPE.encode(),
            ctypes.byref(c_options), ctypes.byref(pointer)))
        if wrapper is Client:
            return Client(pointer, found, name)
        return wrapper(pointer, found)

    def run(self, step=None, *, hz=None, period=None, inputs=(), outputs=(), on_new_data=(), on_request=(),
            on=(), raises=(), at_most=None, deadline=None, max_cycles=None, handle_signals=True,
            on_miss=None, on_stale=None, budget=None, on_stuck=None, on_daemon_lost=None,
            lifecycle_services=None, on_new_data_of=(), on_topics=(), hz_from=None):
        """Run this component until it ends; return a RunReport.

        A component written as a class (D-157, D-174) runs the schedule it declared with
        :meth:`schedule`: ``listener.run()``. Given a schedule, ``motor.run(hz=10)`` is the
        short form of ``motor.schedule(hz=10)`` and ``motor.run()``, for a program that says
        the rate from outside; it takes what :meth:`schedule` takes. The run is that of
        :func:`crom.run` with this component alone: in this thread, taking the signals.

        Given a step, ``component.run(step, hz=10)`` runs ``step(cycle)`` at a fixed rate in
        this thread, for a component that is not a class: ``hz`` cycles per second or one
        cycle every ``period`` seconds, each on a picture of ``inputs`` (what each held when
        the cycle began). An input with a freshness contract (``input.max_age``) must have a
        value that is recent enough, or the cycle is held, and counted. ``deadline``
        (seconds, by default the period) says how long a cycle may take before it counts as
        late; ``budget`` (seconds) how long the step takes at most, for ``crom check``;
        ``on_stuck=(seconds, 'exit')`` ends the process when a step goes on that long.
        ``on_miss``, ``on_stale`` and ``on_daemon_lost`` say what to do when the deadline is
        missed, an input keeps being stale or the daemon is gone: ``'warn'``,
        ``'deactivate'``, ``'fault'`` or ``'stop'``, or a tuple with how often. It ends when
        the step calls ``cycle.stop()``, on SIGINT or SIGTERM (``handle_signals=False`` leaves
        them alone), after ``max_cycles``, when the component is shut down, or when the step
        raises: the exception leaves ``run``. With what else wakes it (``on_new_data``,
        ``on_request``, ``on``), the step runs as an activity of one step with the component's
        name, as in every language (D-161); a rate asked of the configuration (``hz_from``) and
        waking on what it does not own (``on_new_data_of``, ``on_topics``) are of an activity
        or a schedule.

        Every component has the life cycle of a ROS 2 managed node, and its step only runs
        while it is active. It starts in the state :meth:`start_in` said (``'active'`` by
        default), and its ``on_transition(name)``, a method or an attribute, is called with
        ``'configure'``, ``'activate'``, ``'deactivate'``, ``'cleanup'`` or ``'shutdown'``
        when it is asked to change state, and ``'error'`` after a fault; returning ``False``
        refuses the change.
        """
        schedule = dict(
            hz=hz, period=period, inputs=inputs, outputs=outputs, on_new_data=on_new_data,
            on_request=on_request, on=on, raises=raises, at_most=at_most, deadline=deadline,
            max_cycles=max_cycles, on_miss=on_miss, on_stale=on_stale, budget=budget, on_stuck=on_stuck,
            on_daemon_lost=on_daemon_lost, lifecycle_services=lifecycle_services,
            on_new_data_of=on_new_data_of, on_topics=on_topics, hz_from=hz_from)
        if step is None:
            if handle_signals is not True:
                raise Error(Status.ARGUMENT, 'a run of a component takes the signals, as crom.run does: '
                            'handle_signals is for run(step, ...)')
            if any(value not in (None, ()) for value in schedule.values()):
                self.schedule(**schedule)
            return self._run_declared()
        if any(schedule[k] not in (None, ()) for k in ('on_new_data_of', 'on_topics', 'hz_from')):
            raise Error(Status.ARGUMENT, 'a step given to run() runs by its schedule and its own inputs: a rate '
                        'asked of the configuration (hz_from) and waking on what it does not own are of an '
                        'activity (activity(), schedule())')
        if any(schedule[k] not in (None, ()) for k in ('outputs', 'on_new_data', 'on_request', 'on', 'raises',
                                                       'at_most')):
            # Woken by something besides its clock, or with a rate it asks: an activity of one step,
            # with the component's name, run here (D-161, D-167), as in every language.
            if handle_signals is not True:
                raise Error(Status.ARGUMENT, 'a step that wakes on data, requests or triggers runs as an activity, '
                            'which takes the signals as crom.run does')
            given = {k: v for k, v in schedule.items() if v not in (None, ())}
            given['lifecycle_services'] = _BY_START if lifecycle_services is None else lifecycle_services
            made = _activity(self, None, step, **given)
            self.__dict__.setdefault('_activities', []).append(made)
            self.__dict__['_declared'] = made
            return self._run_declared()
        on_transition = getattr(self, 'on_transition', None)
        start = self.__dict__.get('_start', 'active')
        return _run(
            self._get(), step, hz, period, inputs, deadline, max_cycles, handle_signals,
            on_transition, start, None, on_miss, on_stale, budget, on_stuck, on_daemon_lost,
            lifecycle_services)

    def schedule(self, *, hz=None, period=None, inputs=(), outputs=(), on_new_data=(), on_request=(),
                 on=(), raises=(), at_most=None, in_calling_thread=False, deadline=None, max_cycles=None,
                 on_miss=None, on_stale=None, budget=None, on_stuck=None, on_daemon_lost=None,
                 lifecycle_services=None, on_new_data_of=(), on_topics=(), hz_from=None, offset=None):
        """How a component written as a class runs, when it runs in one way (D-174): its
        ``step(self, cycle)`` and when, said in its ``__init__`` after its ports::

            class Listener(crom.Component):
                def __init__(self):
                    super().__init__('listener')
                    self.chatter = self.connect_in(String, '/chatter')
                    self.schedule(on_new_data=self.chatter)   # or hz=2, on_request=self.sum

        It is exactly ``activity(<its name>, self.step, ...)``, with what :meth:`activity`
        takes (a single input, server or trigger needs no list): :meth:`run` runs it, and
        ``crom.run(a, b, c)`` runs several components, each with its schedule in its thread.
        A component that also has activities is refused by the run: its step is then one more
        activity. It offers the services of a ROS 2 managed node only if
        ``lifecycle_services`` says so or it does not start active. Keeping the
        :class:`Activity` it returns is optional.
        """
        def listed(value):
            return value if isinstance(value, (list, tuple)) else (value,)

        made = _activity(
            self, None, self._own_step(), hz=hz, period=period, inputs=listed(inputs), outputs=listed(outputs),
            on_new_data=listed(on_new_data), on_request=listed(on_request), on=listed(on), raises=listed(raises),
            at_most=at_most, in_calling_thread=in_calling_thread, deadline=deadline, max_cycles=max_cycles,
            on_miss=on_miss, on_stale=on_stale, budget=budget, on_stuck=on_stuck, on_daemon_lost=on_daemon_lost,
            lifecycle_services=_BY_START if lifecycle_services is None else lifecycle_services,
            on_new_data_of=listed(on_new_data_of), on_topics=listed(on_topics), hz_from=hz_from, offset=offset)
        self.__dict__.setdefault('_activities', []).append(made)
        self.__dict__['_declared'] = made
        return made

    def _run_declared(self):
        declared = self.__dict__.get('_declared')
        if declared is None or declared._ran:
            raise Error(Status.ARGUMENT, f'component {self.name!r} declares no schedule: schedule(...) in its '
                        '__init__, or crom.run(component) for its activities')
        reports = run(self)
        self.__dict__['_declared'] = None
        return reports.activities[0]

    def _own_step(self):
        # The step of a component written as a class (D-157).
        step = getattr(self, 'step', None)
        if not callable(step):
            raise Error(
                Status.ARGUMENT,
                f'component {self.name!r} has no step: define step(self, cycle), or give run() one')
        return step

    def activity(self, name, step, *, hz=None, period=None, inputs=(), outputs=(), on_new_data=(),
                 on_request=(), on=(), raises=(), at_most=None, in_calling_thread=False, deadline=None,
                 max_cycles=None, on_miss=None, on_stale=None, budget=None, on_stuck=None,
                 on_daemon_lost=None, on_new_data_of=(), on_topics=(), hz_from=None, offset=None):
        """An activity of this component (D-161): a step, ``step(cycle)``, and when it runs.

        ``name`` (letters, digits and ``_``) is its line in ``crom ps``
        (``/component:name``). It runs by its clock (``hz`` or ``period``) and, besides, as
        soon as one of ``on_new_data`` has new data, one of the servers in ``on_request`` is
        asked or one of the triggers of the component in ``on`` is raised (with no clock, only
        then), at most ``at_most`` times per second for them. ``inputs`` (whose picture each
        cycle takes) and ``outputs`` are its own ports; ``raises`` the triggers its step may
        raise; ``offset`` (seconds) places its cycles that long after the instants every
        periodic activity of the run shares (D-179); ``in_calling_thread`` runs it in the
        thread that calls :func:`crom.run`. The
        component keeps it, and ``crom.run(component)`` runs every activity it made::

            self.activity('count', self.count, hz=10.0)
            self.activity('listen', self.listen, on_new_data=[chatter])
        """
        made = _activity(self, name, step, hz=hz, period=period, inputs=inputs, outputs=outputs,
                         on_new_data=on_new_data, on_request=on_request, on=on, raises=raises,
                         at_most=at_most, in_calling_thread=in_calling_thread, deadline=deadline,
                         max_cycles=max_cycles, on_miss=on_miss, on_stale=on_stale, budget=budget,
                         on_stuck=on_stuck, on_daemon_lost=on_daemon_lost, on_new_data_of=on_new_data_of,
                         on_topics=on_topics, hz_from=hz_from, offset=offset)
        self.__dict__.setdefault('_activities', []).append(made)
        return made

    def trigger(self, name):
        """A trigger of this component (D-161): an activity whose ``raises`` names it raises it
        in its step, and the activities and steps of chains whose ``on`` names it wake at once,
        whatever thread they are in."""
        made = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_component_trigger(
            self._get(), _lib.text(name, 'the name of the trigger'), ctypes.byref(made)))
        trigger = Trigger(name)
        trigger._made, trigger._shared = made, True
        return trigger

    def start_in(self, state):
        """The state a run starts this component in: ``'active'`` by default; one that starts
        ``'unconfigured'`` or ``'inactive'`` waits to be taken further (``crom lifecycle set``)."""
        if state not in _STATES:
            raise Error(Status.ARGUMENT, f'the starting state is one of {", ".join(_STATES)}')
        _lib.check(_lib.lib.crom_component_start_in(self._get(), _STATES[state]))
        self.__dict__['_start'] = state

    def log(self, level, message):
        """Say something for people: on the console and on ``/rosout``.

        It never waits for the console: the line goes into its queue, which a thread of CROM
        writes (D-186). In a step, say things with it: never with ``print`` or
        ``sys.stderr``, which wait for the console.

        ``level`` is ``'debug'``, ``'info'``, ``'warn'``, ``'error'`` or ``'fatal'``. See
        also :meth:`debug`, :meth:`info`, :meth:`warn`, :meth:`error` and :meth:`fatal`.
        """
        if level not in _LEVELS:
            raise Error(Status.ARGUMENT, f'the level of a message is one of {", ".join(_LEVELS)}')
        # The core's rule for NUL and what is not UTF-8; lone surrogates go to it as they are.
        text = str(message).encode('utf-8', 'surrogatepass')
        _lib.check(_lib.lib.crom_log_n(self._get(), _LEVELS[level], text, len(text)))

    def debug(self, message):
        """Say something for whoever is debugging."""
        self.log('debug', message)

    def info(self, message):
        """Say that things go as expected."""
        self.log('info', message)

    def warn(self, message):
        """Say that something is odd."""
        self.log('warn', message)

    def error(self, message):
        """Say that something failed."""
        self.log('error', message)

    def fatal(self, message):
        """Say that something failed and the component cannot go on."""
        self.log('fatal', message)

    def set_log_level(self, level):
        """Leave out the messages less serious than ``level``."""
        if level not in _LEVELS:
            raise Error(Status.ARGUMENT, f'the level of a message is one of {", ".join(_LEVELS)}')
        _lib.check(_lib.lib.crom_log_set_level(self._get(), _LEVELS[level]))

    def _connect_generic(self, function, wrapper, topic, type_name, options):
        if options is not None and not isinstance(options, Options):
            raise Error(Status.ARGUMENT, 'options must be a crom.Options')
        c_options = (options or Options())._to_c()
        pointer = ctypes.c_void_p()
        _lib.check(function(
            self._get(), _lib.text(topic, 'the topic'), _lib.text(type_name, 'the type'),
            ctypes.byref(c_options), ctypes.byref(pointer)))
        return wrapper(pointer, type_name)

    def _connect(self, function, wrapper, message_type, topic, options):
        cls = _message_class(message_type)
        if options is not None and not isinstance(options, Options):
            raise Error(Status.ARGUMENT, 'options must be a crom.Options')
        c_options = (options or Options())._to_c()
        pointer = ctypes.c_void_p()
        _lib.check(function(
            self._get(), _lib.text(topic, 'the topic'), cls.TYPE.encode(),
            ctypes.byref(c_options), ctypes.byref(pointer)))
        return wrapper(pointer, cls)


#: The levels of the messages for people, with the numbers of rcl_interfaces/msg/Log.
_LEVELS = {'debug': 10, 'info': 20, 'warn': 30, 'error': 40, 'fatal': 50}
#: The states of the life cycle of a component, with the numbers the library gives them: the
#: words are the core's.
_STATES = {_lib.lib.crom_state_name(n).decode(): n for n in range(1, 5)}
#: The transitions, by the number the library hands out, with the words of the core.
_TRANSITIONS = {n: _lib.lib.crom_transition_name(n).decode() for n in (1, 2, 3, 4, 5, 60)}
#: What the cycles do when they keep missing their deadline, or an input keeps being stale.
_MISSES = {'warn': 0, 'deactivate': 1, 'fault': 2, 'stop': 3}


class Stop(enum.IntEnum):
    """Why a run ended."""

    STEP = 0
    """The step asked for it with ``cycle.stop()``."""

    SHUTDOWN = 1
    """SIGINT, SIGTERM or :func:`shutdown`."""

    MAX_CYCLES = 2
    """The cycles given as ``max_cycles`` were done."""

    FINALIZED = 3
    """The component was shut down: its life cycle reached the final state."""

    DEADLINE_MISSED = 4
    """The deadline was missed as often as ``on_miss`` allows, with ``'stop'``."""

    STALE = 5
    """An input was stale as long as ``on_stale`` allows, with ``'stop'``."""

    TOGETHER = 6
    """Another activity of the same run ended, and the run ended with it."""

    DAEMON_LOST = 7
    """The daemon of the domain was gone as long as ``on_daemon_lost`` allows, with ``'stop'``."""

    ALLOCATED = 8
    """A real-time step allocated, with ``on_alloc`` ``'stop'`` (C, C++, Ada, Rust)."""


@dataclasses.dataclass(frozen=True)
class RunReport:
    """What happened during a run. Times are in seconds."""

    name: str
    """What ran (D-179): the activity, ``/namespace/component:activity``; the schedule of a
    component, its one cycle, named as the component (``/talker``, 8.31); a chain, ``/component:chain.name``."""

    stop: Stop
    """Why it ended."""

    steps: int
    """Cycles in which the step ran."""

    held: int
    """Cycles in which it did not because a contract broke: an input's freshness, a mandatory
    input missing (D-182). A fault, never a cycle given to the life cycle."""

    deadline_misses: int
    """Cycles that finished after their deadline."""

    skipped: int
    """Scheduled cycles that never started because the previous ones took too long."""

    max_step: float
    """Longest step."""

    max_late: float
    """Longest delay between the scheduled start of a cycle and its real start."""

    budget_overruns: int = 0
    """Steps that took longer than the budget (``budget=``)."""

    allocations: int = 0
    """Allocations inside real-time steps: Python is never real time, so always 0 here."""

    withheld: int = 0
    """Cycles in which it did not because they were given to the life cycle: a transition, a
    change of parameters or work in quiet under way (D-182). Normal operation, not ``held``."""


class Cycle:
    """What a step knows about its cycle."""

    def __init__(self, pointer, tick):
        self._pointer = pointer
        #: Number of this cycle, starting at 1. Cycles that were held count.
        self.number = tick.cycle
        #: The time of this cycle, a :class:`Time`: the same for the whole step.
        self.now = Time(tick.now_ns)
        #: How long after its scheduled time this cycle started, in seconds.
        self.late = tick.late_ns / 1e9
        #: Whether the time of the domain started again since the step before (another
        #: source, or a jump back): what the step keeps with stamps of the time before is
        #: forgotten here.
        self.time_reset = bool(tick.time_reset)
        #: Whether the system reached another mode since the step before: what the step
        #: computed for the mode before (a plan, a window of measures) is of another mode.
        self.mode_changed = bool(tick.mode_changed)
        #: Cycles that ended after their deadline since the run started, before this one: of
        #: the chain or sequence, for the step of one of its stages.
        self.deadline_misses = tick.deadline_misses
        #: Cycles that never started because the ones before took too long, likewise.
        self.skipped = tick.skipped

    # How it is stopped and traced: a cycle of its own, or a step the core calls (D-87).
    _stop_fn = staticmethod(lambda pointer: _lib.lib.crom_cycle_stop(pointer))
    _trace_fn = staticmethod(lambda *args: _lib.lib.crom_cycle_trace(*args))

    def _live(self):
        # A cycle is valid during its step (D-179): kept after it, it says so.
        if self._pointer is None:
            raise Error(Status.ARGUMENT, 'a cycle is valid during its step: keep its number, now or late instead')
        return self._pointer

    def stop(self):
        """Make this cycle the last one."""
        _lib.check(self._stop_fn(self._live()))

    def span(self, name):
        """Mark a stretch of the step in the execution trace: ``with cycle.span('plan'):``.

        ``crom trace`` shows these stretches next to the steps themselves, which are traced
        without asking.
        """
        encoded = _lib.text(name, 'the name of a span')
        if not encoded:
            raise Error(Status.ARGUMENT, 'the name of a span cannot be empty')
        return _Span(self._live(), encoded, self._trace_fn)


@contextlib.contextmanager
def _during(cycle):
    # The cycle of a step, valid until the step returns (D-179).
    try:
        yield cycle
    finally:
        cycle._pointer = None


class _StepCycle(Cycle):
    """The cycle of a step that the core calls: of an activity, or of a stage of a loop."""

    _stop_fn = staticmethod(lambda pointer: _lib.lib.crom_step_stop(pointer))
    _trace_fn = staticmethod(lambda *args: _lib.lib.crom_step_trace(*args))


class _Span:
    """A stretch of a step; it lasts for as long as its ``with`` block."""

    def __init__(self, pointer, name, trace):
        self._pointer, self._name, self._start, self._trace = pointer, name, None, trace

    def __enter__(self):
        self._start = _lib.lib.crom_monotonic_ns()
        return self

    def __exit__(self, *_):
        self._trace(self._pointer, self._name, self._start, _lib.lib.crom_monotonic_ns())


def type_definition(ros_type):
    """The text of an installed message type and of the types it contains, as ROS 2 bags
    keep it."""
    pointer = ctypes.c_void_p()
    _lib.check(_lib.lib.crom_type_definition(_lib.text(ros_type, 'the type'), ctypes.byref(pointer)))
    return _lib.taken_text(pointer)


def installed_types():
    """What is installed: ``{'version': 1, 'interfaces': [...], 'types': [...]}``, sorted.
    Interfaces are whole messages, services and actions; types, what a topic can carry."""
    pointer = ctypes.c_void_p()
    _lib.check(_lib.lib.crom_types_installed(ctypes.byref(pointer)))
    return json.loads(_lib.taken_text(pointer))


# Whether the signals belong to CROM for the whole program (crom.init()): then no wait
# gives them back to the interpreter.
_taken = False


@dataclasses.dataclass(frozen=True)
class Why:
    """What stopped the program (D-129): the first cause, kept."""

    kind: str
    """``'signal'`` (SIGINT, Ctrl-C, or SIGTERM) or ``'requested'`` (:func:`shutdown`)."""

    signal: int
    """The number of the signal; 0 when the program asked."""

    text: str
    """What it says, ready to print: ``'SIGINT (Ctrl-C)'``, or the reason given."""

    def __str__(self):
        return self.text if self.kind == 'signal' or not self.text else f'asked by the program: {self.text}'


def init(args=None):
    """Starts a program as in ROS 2 (D-129).

    SIGINT and SIGTERM ask for an orderly stop (:func:`ok` turns false; a signal given again,
    more than 0.5 s later, ends the process at once), the components take their settings from ``args`` (``sys.argv`` by
    default: ``--ros-args ...``), and a :class:`crom.Error` nobody catches is said in one
    line, ``program: what happened``, instead of a traceback. A ``try`` of the program
    still gets its errors first. May be called again.
    """
    global _taken
    args = list(sys.argv if args is None else args)
    for arg in args:
        _lib.text(arg, 'an argument')
    array = (ctypes.c_char_p * max(len(args), 1))(*[a.encode('utf-8') for a in args])
    _lib.check(_lib.lib.crom_init(len(args), array if args else None))
    _taken = True
    if sys.excepthook is not _excepthook:
        global _previous_excepthook
        _previous_excepthook = sys.excepthook
        sys.excepthook = _excepthook


_previous_excepthook = sys.__excepthook__


def _excepthook(kind, error, trace):
    if isinstance(error, Error):
        program = os.path.basename(sys.argv[0]) if sys.argv and sys.argv[0] else 'python'
        print(f'{program}: {error}', file=sys.stderr)
        return
    _previous_excepthook(kind, error, trace)


def action_timeout():
    """Seconds an ask of an action waits when no time is given, in every language (60)."""
    return _lib.lib.crom_action_timeout() / 1e9


def service_timeout():
    """Seconds a call to a service waits when no time is given, in every language (5)."""
    return _lib.lib.crom_service_timeout() / 1e9


def ok():
    """Whether to go on: no stop was asked (Ctrl-C, SIGTERM, :func:`shutdown`). The first
    call takes the signals if :func:`init` did not."""
    if not _taken:
        init()
    return bool(_lib.lib.crom_ok())


def shutdown(reason=''):
    """Asks the program to stop, saying why: :func:`ok` turns false and every wait of CROM
    wakes. The first cause is kept."""
    _lib.check(_lib.lib.crom_shutdown(_lib.text(reason, 'the reason')))


def why():
    """What stopped the program (a :class:`Why`), or ``None``."""
    kind, signal_number, pointer = ctypes.c_int32(), ctypes.c_int32(), ctypes.c_void_p()
    _lib.check(_lib.lib.crom_why(ctypes.byref(kind), ctypes.byref(signal_number), ctypes.byref(pointer)))
    if kind.value == 0:
        return None
    text = _lib.taken_text(pointer) if pointer.value else ''
    return Why('signal' if kind.value == 1 else 'requested', signal_number.value, text)


def system_view(what, argument=None):
    """What ``crom <what> --json`` says of the domain of the environment (``ROS_DOMAIN_ID``,
    ``CROM_SHM_DIR``), without being a component: for a tool, as ``crom`` itself (D-125).
    The same as :meth:`Component.system_view`."""
    return _system_view(None, what, argument)


def system_manager(timeout=5.0):
    """Asks other components of the domain of the environment without waiting, each to
    answer within ``timeout`` seconds, without being a component: for a tool, a console
    (D-149); what it changes is audited for its actor (``CROM_ACTOR``). The same as
    :meth:`Component.manager`."""
    return _system_manager(None, timeout)


def system_modes(machine=None):
    """The modes of the domain of the environment, without being a component (D-149); a change
    is asked in the name of the actor (``CROM_ACTOR``). The same as :meth:`Component.modes`."""
    return _system_modes(None, machine)


def _system_manager(component, timeout):
    from . import manage as _manage
    pointer = ctypes.c_void_p()
    _lib.check(_lib.lib.crom_manager_create(component, _lib.ns(timeout, 'timeout'), ctypes.byref(pointer)))
    return _manage.Manager(pointer)


def _system_modes(component, machine):
    from . import modes as _modes
    pointer = ctypes.c_void_p()
    name = None if machine is None else _lib.text(machine, 'machine')
    _lib.check(_lib.lib.crom_modes_create(component, name, ctypes.byref(pointer)))
    return _modes.Modes(pointer)


def system_watch():
    """``crom top --json`` of the domain of the environment, look after look, without being
    a component: a :class:`crom.manage.SystemWatch`."""
    return _system_watch(None)


def _system_view(component, what, argument):
    pointer = ctypes.c_void_p()
    arg = None if argument is None else _lib.text(argument, 'argument')
    _lib.check(_lib.lib.crom_system_view(component, _lib.text(what, 'what'), arg, ctypes.byref(pointer)))
    return json.loads(_lib.taken_text(pointer))


def _system_watch(component):
    from . import manage as _manage
    pointer = ctypes.c_void_p()
    _lib.check(_lib.lib.crom_system_watch_create(component, ctypes.byref(pointer)))
    return _manage.SystemWatch(pointer)


def _stop_kind():
    # What stop was asked (0 none, 1 a signal, 2 the program), without taking the signals.
    kind, number, pointer = ctypes.c_int32(), ctypes.c_int32(), ctypes.c_void_p()
    _lib.check(_lib.lib.crom_why(ctypes.byref(kind), ctypes.byref(number), ctypes.byref(pointer)))
    if pointer.value:
        _lib.lib.crom_string_free(pointer)
    return kind.value


def clear_shutdown():
    """Forgets a stop and its cause: for tests, and a program that handled it and goes on."""
    _lib.lib.crom_shutdown_clear()


_ns = _lib.duration


# What crom_lifecycle_services_t says (D-157); _BY_START, how a class asks for BY_START (D-163).
_LIFECYCLE_SERVICES_OFFERED, _LIFECYCLE_SERVICES_NOT_OFFERED = (
    _lib.LIFECYCLE_SERVICES_OFFERED, _lib.LIFECYCLE_SERVICES_NOT_OFFERED)
_BY_START = object()


def _at_most(schedule, hz):
    # The most runs per second for triggers, in the schedule: turned and checked by the core.
    if isinstance(hz, bool) or not isinstance(hz, (int, float)):
        raise Error(Status.ARGUMENT, 'at_most is a positive number of runs per second')
    _lib.check(_lib.lib.crom_schedule_at_most_hz(ctypes.byref(schedule), float(hz)))
    return schedule


def _schedule(hz, period, deadline, max_cycles, budget=None, on_stuck=None, on_daemon_lost=None,
              clockless=False):
    # Built and checked by the library (crom_schedule_hz, crom_schedule_every,
    # crom_schedule_check): this only says it in Python.
    if not clockless and (hz is None) == (period is None):
        raise Error(Status.ARGUMENT, 'a run takes either hertz or a period')
    schedule = _lib.CSchedule()
    if clockless:
        # The core's defaults, then no period and no clock (D-163).
        _lib.check(_lib.lib.crom_schedule_hz(1.0, ctypes.byref(schedule)))
        schedule.period_ns, schedule.run_flags = 0, _lib.RUN_WITHOUT_CLOCK
    elif period is None:
        if isinstance(hz, bool) or not isinstance(hz, (int, float)):
            raise Error(Status.ARGUMENT, 'a run needs a number of hertz')
        _lib.check(_lib.lib.crom_schedule_hz(float(hz), ctypes.byref(schedule)))
    else:
        _lib.check(_lib.lib.crom_schedule_every(_ns(period, 'the period'), ctypes.byref(schedule)))
    # A field whose zero means "not said" is set through the library, which judges it (D-118).
    def given(what, value):
        _lib.check(_lib.lib.crom_schedule_set(ctypes.byref(schedule), what, value))

    if deadline is not None:
        given(_SCHEDULE_DEADLINE, _ns(deadline, 'the deadline'))
    if max_cycles is not None:
        if isinstance(max_cycles, bool) or not isinstance(max_cycles, int):
            raise Error(Status.ARGUMENT, 'max_cycles must be a whole number (None: no limit)')
        given(_SCHEDULE_MAX_CYCLES, max(min(max_cycles, 2**63 - 1), -2**63))
    if budget is not None:
        given(_SCHEDULE_BUDGET, _ns(budget, 'the budget'))
    if on_stuck is not None:
        # (seconds, 'warn' or 'exit'): what a step that goes on that long makes it do.
        try:
            after, what = on_stuck
        except (TypeError, ValueError):
            raise Error(Status.ARGUMENT, "on_stuck is (seconds, 'warn' or 'exit')") from None
        if what not in ('warn', 'exit'):
            raise Error(Status.ARGUMENT, "on_stuck is (seconds, 'warn' or 'exit')")
        given(_SCHEDULE_STUCK_EXIT if what == 'exit' else _SCHEDULE_STUCK_WARN,
              _ns(after, 'the time a step may go on'))
    if on_daemon_lost is not None:
        # A reaction, or (reaction, seconds): what to do when the daemon is gone that long.
        parts = on_daemon_lost if isinstance(on_daemon_lost, tuple) else (on_daemon_lost,)
        if not parts or len(parts) > 2 or parts[0] not in _MISSES:
            raise Error(Status.ARGUMENT,
                        f"on_daemon_lost is one of {', '.join(map(repr, _MISSES))}, or a tuple of one "
                        'and how many seconds the daemon may be gone')
        schedule.on_daemon_lost = _MISSES[parts[0]]
        if len(parts) == 2:
            schedule.daemon_lost_after_ns = _ns(parts[1], 'the time the daemon may be gone')
    _lib.check(_lib.lib.crom_schedule_check(ctypes.byref(schedule)))
    return schedule


def _reaction(value, what, counts):
    """A reaction as given to run: a name, or a name followed by `counts` whole numbers."""
    parts = value if isinstance(value, tuple) else (value,)
    usage = f"{what} is one of {', '.join(map(repr, _MISSES))}, or a tuple of one and " + (
        'how many misses in how many cycles' if counts == 2 else 'how many cycles in a row')
    # Only the shape is Python's; whether the numbers make sense is the library's to say.
    if not parts or parts[0] not in _MISSES or len(parts) not in (1, 1 + counts) or not all(
            isinstance(n, int) and not isinstance(n, bool) and 0 <= n < 2**32 for n in parts[1:]):
        raise Error(Status.ARGUMENT, usage)
    return (_MISSES[parts[0]],) + tuple(parts[1:]) + (1,) * (counts + 1 - len(parts))


def _handles(step, inputs):
    if not callable(step):
        raise Error(Status.ARGUMENT, 'the step must be callable')
    inputs = tuple(inputs)
    if not all(isinstance(i, (In, GenericIn)) for i in inputs):
        raise Error(Status.ARGUMENT, 'the inputs of a run must be crom.In or crom.GenericIn objects')
    return (ctypes.c_void_p * len(inputs))(*(i._get() for i in inputs)), len(inputs)


# What may be given to a chain or an activity as one of its ports.
_PORT_CLASSES = ()


def _ports(step, ports):
    # The ports named, kept as they are: found when the run starts (D-179).
    if not callable(step):
        raise Error(Status.ARGUMENT, 'the step must be callable')
    ports = tuple(ports)
    if not all(isinstance(p, _PORT_CLASSES) for p in ports):
        raise Error(
            Status.ARGUMENT,
            'the ports of a run are crom.In, crom.GenericIn, crom.Out, crom.GenericOut, Shared readers and '
            'writers, Mailbox senders and receivers and servers')
    return ports


def _port_array(ports, whose):
    # The ports named, as the core takes them now; one closed meanwhile is said (D-179).
    resolved = []
    for index, port in enumerate(ports):
        if port._pointer is None:
            raise Error(
                Status.ARGUMENT,
                f'{whose}: its port {index + 1} of {len(ports)} (a {type(port).__name__}) was closed before the '
                'run: a port a run names stays open while it runs')
        resolved.append(_lib.CPort(port._PORT, port._get()))
    return (_lib.CPort * max(len(resolved), 1))(*resolved), len(resolved)


def _wait(function, pointer, timeout):
    # One wait of the core (D-163): the time is its to keep, a signal is handled as in `ask`.
    nanoseconds = _lib.ns(timeout, 'timeout')
    happened = ctypes.c_bool()
    with _WaitInTheCore():
        code = function(pointer, nanoseconds, ctypes.byref(happened))
    _lib.check(code)
    return happened.value


class _WaitInTheCore:
    """Around a call that waits inside the library: Ctrl-C ends the wait at once.

    Python runs its signal handlers only between calls, so the library takes SIGINT and
    SIGTERM while it waits (the wait then ends with a shutdown requested), and they are
    given back to the interpreter after; a signal that came is raised as Python would.
    Only the main thread receives signals, so only there is anything done.
    """

    def __enter__(self):
        self._previous = {}
        # After crom.init() the signals are CROM's already: nothing to take or give back.
        if not _taken and threading.current_thread() is threading.main_thread():
            self._previous = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
            self._before = _stop_kind()
            _lib.check(_lib.lib.crom_init(0, None))
        return self

    def __exit__(self, kind, error, trace):
        if not self._previous:
            return False
        for number, handler in self._previous.items():
            if handler is not None:
                signal.signal(number, handler)
        if not self._before and _stop_kind() == 1:
            # The signal was for this program: as Python would have said it. A stop the
            # program asked for stays, for crom.ok() to say.
            _lib.lib.crom_shutdown_clear()
            raise KeyboardInterrupt
        return False


class _Signals:
    """The library takes the signals during a run; the interpreter gets them back after.

    Only the main thread can do that.
    """

    def __init__(self, schedule, handle_signals):
        self._previous = {}
        takes = bool(handle_signals) and threading.current_thread() is threading.main_thread()
        schedule.handle_signals = takes
        if takes and not _taken:
            self._previous = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}

    def __enter__(self):
        return self

    def __exit__(self, *_):
        for number, handler in self._previous.items():
            if handler is not None:
                signal.signal(number, handler)


def _report(pointer):
    report = _lib.CRunReport()
    _lib.check(_lib.lib.crom_cycle_report(pointer, ctypes.byref(report)))
    return _report_from(report)


def _create_cycle(component, cycle, schedule, pointer):
    if cycle is None:
        _lib.check(_lib.lib.crom_cycle_create(component, ctypes.byref(schedule), ctypes.byref(pointer)))
    else:
        _lib.check(_lib.lib.crom_cycle_create_named(
            component, _lib.text(cycle, 'the name of the cycle'), ctypes.byref(schedule),
            ctypes.byref(pointer)))


def _lifecycle_services(schedule, offered):
    # Whether a component offers the services of a managed node: by the rule (None), by its
    # start (_BY_START, a class), or as said.
    if offered is _BY_START:
        schedule.lifecycle_services = _lib.LIFECYCLE_SERVICES_BY_START
    elif offered is not None:
        if not isinstance(offered, bool):
            raise Error(Status.ARGUMENT, 'lifecycle_services is True or False (None: by the rule)')
        schedule.lifecycle_services = _LIFECYCLE_SERVICES_OFFERED if offered else _LIFECYCLE_SERVICES_NOT_OFFERED


def _run(component, step, hz, period, inputs, deadline, max_cycles, handle_signals,
         on_transition=None, start='active', cycle=None, on_miss=None, on_stale=None, budget=None,
         on_stuck=None, on_daemon_lost=None, lifecycle_services=None):
    handles, count = _handles(step, inputs)
    schedule = _schedule(hz, period, deadline, max_cycles, budget, on_stuck, on_daemon_lost)
    if on_miss is not None:
        schedule.on_miss, schedule.miss_after, schedule.miss_within = _reaction(on_miss, 'on_miss', 2)
    if on_stale is not None:
        schedule.on_stale, schedule.stale_after = _reaction(on_stale, 'on_stale', 1)
    _lib.check(_lib.lib.crom_schedule_check(ctypes.byref(schedule)))
    if start not in _STATES:
        raise Error(Status.ARGUMENT, f'the starting state is one of {", ".join(_STATES)}')
    if on_transition is not None and not callable(on_transition):
        raise Error(Status.ARGUMENT, 'on_transition must be callable')
    schedule.start_state = _STATES[start]
    schedule.managed = on_transition is not None
    _lifecycle_services(schedule, lifecycle_services)
    pointer = ctypes.c_void_p()
    tick, lib = _lib.CTick(), _lib.lib
    with _Signals(schedule, handle_signals):
        try:
            _create_cycle(component, cycle, schedule, pointer)
            thrown = None
            while True:
                begun = lib.crom_cycle_begin(pointer, handles, count, ctypes.byref(tick))
                # The run ends with the failure of a transition: its exception leaves run.
                if begun != 0 and thrown is not None:
                    raise thrown
                _lib.check(begun)
                if tick.kind == _lib.TICK_STOP:
                    break
                if tick.kind == _lib.TICK_STEP:
                    try:
                        with _during(Cycle(pointer, tick)) as cycle:
                            step(cycle)
                    finally:
                        # Also when the step raises: the inputs follow their topics again.
                        lib.crom_cycle_end(pointer, handles, count)
                elif tick.kind == _lib.TICK_TRANSITION:
                    accepted = False
                    try:
                        # Refused by returning False; an exception fails it: the core runs the
                        # error processing, and the first one leaves run once it is over.
                        accepted = on_transition(_TRANSITIONS.get(tick.stop, 'unknown')) is not False
                    except BaseException as error:  # noqa: B902 - raised when the run ends
                        thrown = thrown or error
                        _lib.fail_transition(error)
                    finally:
                        lib.crom_cycle_transition_done(pointer, accepted)
            if thrown is not None:
                raise thrown
            return _report(pointer)
        finally:
            if pointer:
                lib.crom_cycle_destroy(pointer)


class Sequence:
    """The engine of a chain (D-161): programs use :class:`Chain`, which runs on it. It stays
    reachable as ``crom.Sequence``, out of ``__all__``, for the tests of that engine.

    Several components of one process that run one after the other in every cycle.

    ::

        sequence = crom.Sequence()
        sequence.add(sensor, read)
        sequence.add(filter, smooth, inputs=[raw])
        sequence.add(control, decide, inputs=[filtered])
        whole, stages = sequence.run(hz=20.0)

    Each cycle runs the step of every component in the order they were added. A component
    takes the picture of its inputs right before its own step, so it works on what the
    components before it published in this very cycle. Each one keeps its own freshness
    contracts (its step is held if they do not hold; the others still run), its counters,
    and its line in ``crom ps`` and ``crom trace``. The core runs it and calls each step
    back (D-87): the same engine as a :class:`Chain`.
    """

    def __init__(self):
        self._stages = []
        self._triggers = []

    def trigger(self, name):
        """Make a trigger of this sequence, called ``name`` in what is said about it.

        A stage that names it in ``raises`` raises it in its step, and the stages after it
        that name it in ``on`` run in that same cycle, whatever their rate. See
        :class:`Trigger`.
        """
        _lib.text(name, 'the name of the trigger')
        trigger = Trigger(name)
        self._triggers.append(trigger)
        return trigger

    def trigger_on(self, name, topics):
        """Make a trigger of this sequence that the core raises when new data comes on
        ``topics`` (at most 64; a relative name as the component of the first stage that listens
        resolves it): the stages that name it in ``on`` run as soon as
        there is some, also between the cycles of the sequence (D-156). See
        :class:`DataTrigger`.
        """
        _lib.text(name, 'the name of the trigger')
        topics = tuple(topics)
        if not topics or not all(isinstance(t, str) for t in topics):
            raise Error(Status.ARGUMENT, 'a trigger by data takes one topic name at least')
        trigger = DataTrigger(name, topics)
        self._triggers.append(trigger)
        return trigger

    def trigger_on_ports(self, name, inputs):
        """Make a trigger of this sequence that the core raises when new data comes on what
        ``inputs`` read (at most 64), as :meth:`trigger_on` but by inputs, not names (D-162):
        it follows them when they move to another topic, and does not own them, so they go
        on being read wherever they are.
        """
        _lib.text(name, 'the name of the trigger')
        inputs = _watched(inputs)
        trigger = DataTrigger(name, (), inputs, on_inputs=True)
        self._triggers.append(trigger)
        return trigger

    def add(self, component, step=None, inputs=(), *, cycle=None, hz=None, period=None,
            deadline=None, start=None, on_transition=None, raises=(), on=(), at_most=None,
            on_new_data=False, on_request=False):
        """Add a component at the end of the sequence, with its step and its ports.

        Without ``step``, a component written as a class (D-157) runs its ``step(cycle)``
        and, if it defines one, its ``on_transition(name)``.

        ``inputs`` are its ports: topics, :class:`Shared` readers and writers,
        :class:`Mailbox` senders and receivers; while it runs they are its own.

        ``hz`` (or ``period``, in seconds) is a rate of its own: the component then runs
        in the first cycle of the sequence at or after each of its instants, without
        drift, instead of in every one. It cannot be more often than the sequence.
        ``deadline`` is how long after the start of the cycle of the sequence it may end
        (by default, the deadline of the sequence).

        ``cycle`` is a name for cycles of the component besides its main ones, so that the
        same component can be in another sequence with its main ones; see
        :meth:`Component.run`. ``start`` is the state the component starts in, and
        ``on_transition(name)`` its code for the transitions of its life cycle, as in
        :meth:`Component.run`: in a cycle of the sequence a component is first taken
        through the transitions asked of it, and then its step runs, if it is active.

        ``raises`` are the triggers of the sequence its step may raise
        (:meth:`Trigger.raise_`), and ``on`` those that make it run besides its own rate:
        in the cycle in which a stage before it raises one, with its next cycle by the
        clock a whole period later. ``at_most`` (hertz) is the most often it runs then: a
        trigger that comes sooner waits for the first cycle that is not, and several that
        wait are one. See :class:`Trigger`.

        ``on`` may also name a trigger by data (:meth:`trigger_on`), and ``on_new_data``
        makes it run as soon as one of its own ``inputs`` has new data, and ``on_request`` as
        soon as a server among them is asked: in all, also between the cycles of the sequence,
        which wakes up for it (D-156, D-161). For data, ``at_most`` is
        the most runs for data, besides those of its own rate; without it, as many as the
        sequence has cycles. With ``on_request`` and no ``at_most``, it runs on each request
        as it comes (D-181), and ``crom check`` cannot bound it until it says one.

        ``hz`` and ``at_most`` can also be functions that give the rate: they are called
        each time the component becomes active, with no transition in progress and before
        its first step. So a rate that is part of its configuration changes when it is
        configured again without ending the run (:meth:`Component.when_quiet`). One that
        cannot be ends the run.
        """
        if not isinstance(component, Component):
            raise Error(Status.ARGUMENT, 'a sequence is made of crom.Component objects')
        if step is None:
            step = component._own_step()
            if on_transition is None:
                on_transition = getattr(component, 'on_transition', None)
        raises, on = tuple(raises), tuple(on)
        for trigger in raises + on:
            if not isinstance(trigger, Trigger):
                raise Error(Status.ARGUMENT, 'raises and on take crom.Trigger objects')
            if not any(trigger is mine for mine in self._triggers):
                raise Error(
                    Status.ARGUMENT, f"the trigger '{trigger.name}' is not of this sequence")
        if at_most is not None and not callable(at_most):
            at_most = _at_most(_lib.CSchedule(), at_most).at_most_ns
        ports = _ports(step, inputs)
        if hz is not None and period is not None:
            raise Error(Status.ARGUMENT, 'a stage takes either hertz or a period')
        own = None
        if callable(hz):
            own = hz
        elif hz is not None or period is not None:
            own = _schedule(hz, period, None, None).period_ns
        if deadline is not None:
            deadline = _lib.duration(deadline, 'the deadline')
            if deadline == 0:
                raise Error(Status.ARGUMENT, 'the deadline must be a positive number of seconds')
        if start is not None and start not in _STATES:
            raise Error(Status.ARGUMENT, f'the starting state is one of {", ".join(_STATES)}')
        if on_transition is not None and not callable(on_transition):
            raise Error(Status.ARGUMENT, 'on_transition must be callable')
        if cycle is not None:
            _lib.text(cycle, 'the name of the cycle')
            if on_transition is not None or start is not None:
                raise Error(
                    Status.ARGUMENT,
                    'cycles with a name follow the life cycle of the component: it is the '
                    'main ones that take start and on_transition')
        self._stages.append(
            (component, step, ports, (cycle, own, deadline, start, on_transition),
             (raises, on, at_most, bool(on_new_data), bool(on_request))))
        return self

    def __len__(self):
        return len(self._stages)

    def _chain(self, name, schedule, runner):
        # Made in the core with each stage; what the core calls back is kept by `runner`.
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_chain_create(
            _lib.text(name, 'the name of the chain'), ctypes.byref(schedule), ctypes.byref(pointer)))
        try:
            # Its triggers, made again for this run: those of a run before are of a chain
            # that is gone.
            for trigger in self._triggers:
                trigger._make(pointer)
            for number, (component, step, named, setup, triggered) in enumerate(self._stages, 1):
                cycle, own, deadline, start, on_transition = setup
                raises, on, at_most, on_new_data, on_request = triggered
                stage = _lib.CStage()
                stage.raises, stage.raises_count = _trigger_list(raises)
                stage.on, stage.on_count = _trigger_list(on)
                stage.on_new_data = on_new_data
                if callable(at_most):
                    stage.at_most_rate = runner.rate(at_most)
                else:
                    stage.at_most_every_ns = at_most or 0
                runner.keep_alive(stage.raises, stage.on)
                stage.component = component._get()
                stage.cycle = cycle.encode() if cycle is not None else None
                if callable(own):
                    stage.rate = runner.rate(own)
                else:
                    stage.period_ns = own or 0
                stage.deadline_ns = deadline or 0
                stage.start_state = _STATES[start] if start is not None else 0
                ports, count = _port_array(named, f"chain '{name}', step {number} (component '{component.name}')")
                stage.ports, stage.port_count = ports, count
                stage.step = runner.step(step)
                stage.transition = runner.transition(on_transition)
                runner.keep_alive(stage, ports)
                add = _lib.lib.crom_chain_add_on_request if on_request else _lib.lib.crom_chain_add
                _lib.check(add(pointer, ctypes.byref(stage)))
        except BaseException:
            _lib.lib.crom_chain_destroy(pointer)
            raise
        return pointer

    def run(self, *, hz=None, period=None, deadline=None, max_cycles=None, handle_signals=True):
        """Run the sequence until it is told to stop; return its report and one per component.

        The arguments and the ways of ending are those of :meth:`Component.run`; a step
        that calls ``cycle.stop()`` ends the run once its cycle is finished by everyone.
        """
        return self._run('sequence', _schedule(hz, period, deadline, max_cycles), handle_signals)

    def _run(self, name, schedule, handle_signals):
        runner = _Runner()
        with _Signals(schedule, handle_signals):
            pointer = self._chain(name, schedule, runner)
            try:
                whole = _lib.CRunReport()
                each = _lib.sized_array(_lib.CRunReport, max(len(self._stages), 1))
                status = _lib.lib.crom_chain_run(pointer, ctypes.byref(whole), each, len(self._stages))
            finally:
                _lib.lib.crom_chain_destroy(pointer)
        runner.finish(status)
        return _report_from(whole), [_report_from(each[i]) for i in range(len(self._stages))]


def _own_transition_code(component, thrown):
    # The code of a component for its transitions, as the core calls it: its on_transition (a
    # method of its class, or what was given to it), found when called; the first exception
    # kept in `thrown` for whoever made the transition. `component` is a weak reference.
    def call(_context, code):
        mine = getattr(component(), 'on_transition', None)
        if not callable(mine):
            return True
        try:
            return mine(_TRANSITIONS.get(code, 'unknown')) is not False
        except BaseException as error:  # noqa: B902 - it must not cross the library
            if not thrown:
                thrown.append(error)
            _lib.fail_transition(error)
            return False
    return _lib.TRANSITION_FN(call)


class _Runner:
    """What the core calls back during a run, kept alive, and the first exception raised.

    An exception of a step ends the run (its step answers with an error, and so does the
    next step of anyone); the run then raises it, once everything stopped.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._first = None
        self._alive = []

    def keep_alive(self, *things):
        self._alive.extend(things)

    def _keep(self, error):
        with self._lock:
            if self._first is None:
                self._first = error

    def step(self, step):
        def call(_user, pointer, tick):
            # Nothing may be raised through the C interface.
            if self._first is not None:
                return Status.INTERNAL
            try:
                with _during(_StepCycle(pointer, tick.contents)) as cycle:
                    step(cycle)
                return 0
            except BaseException as error:  # noqa: B902 - raised when the run is over
                self._keep(error)
                return Status.INTERNAL

        made = _lib.STEP_FN(call)
        self._alive.append(made)
        return made

    def rate(self, rate):
        def call(_user):
            try:
                return float(rate())
            except BaseException as error:  # noqa: B902 - no rate: raised after the run
                self._keep(error)
                return math.nan

        made = _lib.RATE_FN(call)
        self._alive.append(made)
        return made

    def transition(self, on_transition):
        if on_transition is None:
            return _lib.TRANSITION_FN()

        def call(_user, transition):
            try:
                return on_transition(_TRANSITIONS.get(transition, 'unknown')) is not False
            except BaseException as error:  # noqa: B902 - failed, and raised after the run
                self._keep(error)
                _lib.fail_transition(error)
                return False

        made = _lib.TRANSITION_FN(call)
        self._alive.append(made)
        return made

    def finish(self, status):
        if self._first is not None:
            raise self._first
        _lib.check(status)


def _report_from(c):
    return RunReport(
        c.name.decode('utf-8', 'replace'), Stop(c.stop), c.steps, c.held, c.deadline_misses, c.skipped,
        c.max_step_ns / 1e9, c.max_late_ns / 1e9, c.budget_overruns, c.allocations, c.withheld)


def _trigger_list(triggers):
    # The handles of some triggers as the C interface takes them: an array and its count.
    if not triggers:
        return None, 0
    handles = (ctypes.c_void_p * len(triggers))(*[t._made for t in triggers])
    return ctypes.cast(handles, ctypes.POINTER(ctypes.c_void_p)), len(triggers)


class Trigger:
    """A trigger of a :class:`Sequence` or a :class:`Chain`, made with their ``trigger``::

        news = fast.trigger('news')

        def read(cycle):
            if scan.updated():
                news.raise_()          # only in the step of a stage that declared it

        fast.add(sensors, read, inputs=[scan], raises=[news])
        fast.add(localizer, predict, hz=50.0, on=[news], at_most=100.0)

    What a stage raises in its step for the stages after it to run in that same cycle,
    whatever their own rate says (D-144). Only the step of a stage that declared it
    (``raises``) raises it: a stage that merely runs or publishes triggers nobody. It lasts
    for the cycle it is raised in. Raising it never waits.
    """

    def __init__(self, name):
        self._name = name
        self._made = None

    @property
    def name(self):
        """Its name, for what is said about it."""
        return self._name

    def raise_(self):
        """Raise it for the cycle in progress.

        Only in the step of a stage that declared it with ``raises``: anywhere else it is
        an error and nothing is raised.
        """
        if self._made is None:
            raise Error(
                Status.ARGUMENT,
                f"trigger '{self._name}': raised only in the step of a stage that declared it")
        _lib.check(_lib.lib.crom_trigger_raise(self._made))

    def _make(self, chain):
        # The one of the chain that is about to run.
        self._destroy()
        made = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_chain_trigger(
            chain, _lib.text(self._name, 'the name of the trigger'), ctypes.byref(made)))
        self._made = made

    def _destroy(self):
        if self._made is not None:
            _lib.lib.crom_trigger_destroy(self._made)
            self._made = None

    def __del__(self):
        try:
            self._destroy()
        except Exception:
            pass


def _watched(inputs):
    # The inputs a trigger on ports is given, checked (D-162).
    inputs = tuple(inputs)
    if not all(isinstance(i, (In, GenericIn)) for i in inputs):
        raise Error(Status.ARGUMENT, 'a trigger on ports watches inputs')
    return inputs


class DataTrigger(Trigger):
    """A trigger the core raises when new data comes on its topics (D-156), made with
    :meth:`Sequence.trigger_on` or :meth:`Chain.trigger_on`::

        scans = fast.trigger_on('scans', ['/scan', '/imu'])

        def perceive(cycle):
            if scans.has_new('/scan'):
                ...

        fast.add(perception, perceive, inputs=[scan], on=[scans], at_most=50.0)

    A stage that names it in ``on`` runs as soon as there is data, also between the cycles
    of its sequence, which wakes up for it; the stages that do not listen wait for the
    clock, whose instants stay where they were. No step raises it. In the step of a stage
    that listens, :meth:`fired` and :meth:`has_new` say whether, and on which of its topics,
    there is data the stage has not had since its last run.
    """

    def __init__(self, name, topics, inputs=(), on_inputs=False):
        super().__init__(name)
        self._given = tuple(topics)
        self._inputs = tuple(inputs)
        self._on_inputs = on_inputs
        self._lock = threading.Lock()

    @property
    def topics(self):
        """Its topics, in the order given; of a trigger on inputs, those they read now."""
        if self._on_inputs:
            with self._lock:
                return tuple(i.topic for i in self._inputs)
        return self._given

    def watch(self, inputs):
        """Of a trigger on inputs (:meth:`Chain.trigger_on_ports`): watch these from now on
        instead, from any thread (D-162). For inputs made later than the trigger, as a
        component that makes them when it configures: given them then, other ones after a new
        configuration, and none when they go. Its chain takes their topics between its
        cycles."""
        if not self._on_inputs:
            raise Error(Status.ARGUMENT, f"trigger '{self._name}': only a trigger on inputs watches others")
        inputs = _watched(inputs)
        with self._lock:
            if self._made is not None:
                handles = (ctypes.c_void_p * max(len(inputs), 1))(*[i._get() for i in inputs])
                _lib.check(_lib.lib.crom_trigger_watch(self._made, handles, len(inputs)))
            self._inputs = inputs

    def raise_(self):
        """Refused: the core raises it, when its topics have new data."""
        raise Error(
            Status.ARGUMENT,
            f"trigger '{self._name}': raised by the core when its topics have new data, not by a step")

    def fired(self):
        """In the step of a stage that listens: whether one of its topics has data the
        stage has not had since its last run."""
        if self._made is None:
            return False
        fired = ctypes.c_bool()
        _lib.check(_lib.lib.crom_trigger_fired(self._made, ctypes.byref(fired)))
        return fired.value

    def has_new(self, topic):
        """In the step of a stage that listens: whether ``topic`` (its name, or its place in
        the list) has data the stage has not had since its last run."""
        if self._made is None:
            return False
        has = ctypes.c_bool()
        if isinstance(topic, str):
            # By its name, on the core's list (D-163).
            _lib.check(_lib.lib.crom_trigger_has_new_topic(
                self._made, _lib.text(topic, 'the topic'), ctypes.byref(has)))
            return has.value
        if isinstance(topic, bool) or not isinstance(topic, int) or topic < 0:
            return False
        _lib.check(_lib.lib.crom_trigger_has_new(self._made, topic, ctypes.byref(has)))
        return has.value

    def _make(self, chain):
        # The one of the chain that is about to run.
        self._destroy()
        made = ctypes.c_void_p()
        name = _lib.text(self._name, 'the name of the trigger')
        if self._on_inputs:
            with self._lock:
                handles = (ctypes.c_void_p * max(len(self._inputs), 1))(*[i._get() for i in self._inputs])
                _lib.check(_lib.lib.crom_chain_trigger_on_ports(
                    chain, name, handles, len(self._inputs), ctypes.byref(made)))
                self._made = made
            return
        topics = (ctypes.c_char_p * len(self._given))(*[t.encode() for t in self._given])
        _lib.check(_lib.lib.crom_chain_trigger_on(chain, name, topics, len(self._given), ctypes.byref(made)))
        self._made = made


def _activity(component, name, step, *, hz=None, period=None, inputs=(), outputs=(), on_new_data=(),
              on_request=(), on=(), raises=(), at_most=None, in_calling_thread=False, deadline=None,
              max_cycles=None, on_miss=None, on_stale=None, budget=None, on_stuck=None,
              on_daemon_lost=None, lifecycle_services=None, on_new_data_of=(), on_topics=(), hz_from=None,
              offset=None):
    # No name: the schedule of the component, its one cycle (D-174).
    if name is not None:
        _lib.text(name, 'the name of the activity')
    on_new_data, on_request, on, raises = tuple(on_new_data), tuple(on_request), tuple(on), tuple(raises)
    on_new_data_of, on_topics = tuple(on_new_data_of), tuple(on_topics)
    for given in on_new_data_of:
        if not isinstance(given, (In, GenericIn)):
            raise Error(Status.ARGUMENT, 'on_new_data_of takes inputs (crom.In)')
    if hz_from is not None and not callable(hz_from):
        raise Error(Status.ARGUMENT, 'hz_from is a function that gives the rate in hertz')
    woken = bool(on_new_data or on_request or on or on_new_data_of or on_topics)
    # No clock: no period either, the core looks between wake-ups at a pace of its own.
    clockless = hz is None and period is None and woken
    ports = _ports(step, (*inputs, *outputs, *on_new_data, *on_request))
    schedule = _schedule(hz, period, deadline, max_cycles, budget, on_stuck, on_daemon_lost, clockless)
    if on_miss is not None:
        schedule.on_miss, schedule.miss_after, schedule.miss_within = _reaction(on_miss, 'on_miss', 2)
    if on_stale is not None:
        schedule.on_stale, schedule.stale_after = _reaction(on_stale, 'on_stale', 1)
    flags = 0
    if on_new_data:
        flags |= _lib.RUN_ON_NEW_DATA
    if on_request:
        flags |= _lib.RUN_ON_REQUEST
    if clockless:
        flags |= _lib.RUN_WITHOUT_CLOCK
    if in_calling_thread:
        flags |= _lib.RUN_IN_CALLING_THREAD
    schedule.run_flags = flags
    if at_most is not None:
        _at_most(schedule, at_most)
    if offset is not None:
        # Where its cycles fall in their period, after the origin of the run (D-179).
        schedule.offset_ns = _ns(offset, 'the offset')
    _lifecycle_services(schedule, lifecycle_services)
    _lib.check(_lib.lib.crom_schedule_check(ctypes.byref(schedule)))
    for trigger in (*on, *raises):
        if not getattr(trigger, '_shared', False):
            raise Error(Status.ARGUMENT, 'an activity takes triggers of its component (Component.trigger)')
    wakes = (on_new_data_of, [_lib.text(t, 'a topic') for t in on_topics], hz_from)
    return Activity(component, name, step, schedule, ports, on, raises, wakes)


def activity(name, step, **schedule):
    """An activity of the component of the process (D-124): for a program of ROS 2 that takes
    from CROM a schedule, a deadline, reactions and ``crom ps`` without making a component.
    The component of the process is called as the program; ROS 2 sees only its ``/rosout``
    (D-189), CROM all of it (``/program:name``). As :meth:`Component.activity`; run it with ``crom.run(...)``::

        control = crom.activity('control', follow, hz=100.0, inputs=[order_reader])
        crom.run(control)
    """
    return _activity(None, name, step, **schedule)


_process_transitions = None
_process_start = 0


def start_in(state):
    """The state a run of the activities of the process starts it in (D-124, D-161):
    ``'active'`` unless said; one that starts ``'unconfigured'`` or ``'inactive'`` waits to be
    taken further (``crom lifecycle set /program ...``)."""
    global _process_start
    if state not in _STATES or state == 'finalized':
        raise Error(Status.ARGUMENT, 'the process starts unconfigured, inactive or active')
    _process_start = _STATES[state]


def set_on_transition(code):
    """Code for the transitions of the component of the process (D-124), in a run of its
    activities and chains: ``code(name)`` returns whether it accepts each. It returns
    ``code``, so it also decorates it."""
    global _process_transitions
    if code is not None and not callable(code):
        raise Error(Status.ARGUMENT, 'on_transition must be callable')
    _process_transitions = code
    return code


def now():
    """What time it is by the clock of the domain, as a :class:`Time`, for a program without a
    component (D-124). Inside a step, ``cycle.now``."""
    ns = ctypes.c_int64()
    _lib.check(_lib.lib.crom_now_ns(None, ctypes.byref(ns)))
    return Time(ns.value)


def log(level, message):
    """Say something for people as the component of the process (D-124), for a program without
    a component of its own: a step of an activity of :func:`crom.activity`, a callback, the
    script. On the console in the format of ROS 2, in the black box and on ``/rosout``, as the
    node named after the program (D-189). It never waits for the console (D-186). ``level`` is ``'debug'``, ``'info'``, ``'warn'``, ``'error'`` or ``'fatal'``."""
    if level not in _LEVELS:
        raise Error(Status.ARGUMENT, f'the level of a message is one of {", ".join(_LEVELS)}')
    text = str(message).encode('utf-8', 'surrogatepass')
    _lib.check(_lib.lib.crom_log_n(None, _LEVELS[level], text, len(text)))


def debug(message):
    """Say something for whoever is debugging, as the process: see :func:`log`."""
    log('debug', message)


def info(message):
    """Say that things go as expected, as the process: see :func:`log`."""
    log('info', message)


def warn(message):
    """Say that something is odd, as the process: see :func:`log`."""
    log('warn', message)


def error(message):
    """Say that something failed, as the process: see :func:`log`."""
    log('error', message)


def fatal(message):
    """Say that something failed and the process cannot go on: see :func:`log`."""
    log('fatal', message)


def set_log_level(level):
    """Leave out the messages of the process less serious than ``level``."""
    if level not in _LEVELS:
        raise Error(Status.ARGUMENT, f'the level of a message is one of {", ".join(_LEVELS)}')
    _lib.check(_lib.lib.crom_log_set_level(None, _LEVELS[level]))


class Activity:
    """One way a component runs (D-161): a step and when it runs, in a thread CROM makes.
    Made with :meth:`Component.activity`, which keeps it in its component, or with
    :func:`crom.activity` for the component of the process; run with :func:`crom.run`."""

    def __init__(self, component, name, step, schedule, ports, on=(), raises=(), wakes=((), (), None)):
        # No name: the schedule of its component, its one cycle (D-174).
        declared = name is None
        if declared:
            name = component.name
        self._component, self._name, self._ran, self._runner = component, name, False, None
        activity = self

        def call(_user, pointer, tick):
            # Nothing may be raised through the C interface: what a step raises leaves the run.
            runner = activity._runner
            if runner is None or runner._first is not None:
                return Status.INTERNAL
            try:
                with _during(_StepCycle(pointer, tick.contents)) as cycle:
                    step(cycle)
                return 0
            except BaseException as error:  # noqa: B902 - raised when the run is over
                runner._keep(error)
                return Status.INTERNAL

        self._call = _lib.STEP_FN(call)
        data_of, topics, hz_from = wakes

        def rate(_user):
            # Asked each time its component becomes active: what it raises leaves the run.
            try:
                return float(hz_from())
            except BaseException as error:  # noqa: B902 - raised when the run is over
                if activity._runner is not None:
                    activity._runner._keep(error)
                return math.nan

        self._rate = _lib.RATE_FN(rate) if hz_from is not None else _lib.RATE_FN()
        names = (ctypes.c_char_p * max(len(topics), 1))(*topics)
        # What its schedule names, given to the core when a run takes it (D-179).
        self._named, self._bound = (ports, on, raises, data_of), False
        self._whose = (f"activity '{name}'" if component is None else
                       f"component '{name}' (its schedule)" if declared else
                       f"activity '{name}' of component '{component.name}'")
        self._alive = [schedule, names]
        made = ctypes.c_void_p()
        # Made first, told what else wakes it, then given its step (D-162).
        if declared:
            _lib.check(_lib.lib.crom_component_schedule(
                component._get(), ctypes.byref(schedule), None, ctypes.byref(made)))
        else:
            _lib.check(_lib.lib.crom_activity_create(
                None if component is None else component._get(), _lib.text(name, 'the name of the activity'),
                ctypes.byref(schedule), None, ctypes.byref(made)))
        self._made = made
        if topics:
            _lib.check(_lib.lib.crom_activity_on_topics(made, names, len(topics)))

    def _bind(self):
        # Its ports and its step, given to the core once, when a run takes it (D-179).
        if self._bound:
            return
        ports, on, raises, data_of = self._named
        array, count = _port_array(ports, self._whose)
        inputs, _ = _port_array(data_of, self._whose)
        stage = _lib.CStage()
        stage.ports, stage.port_count = array, count
        stage.step = self._call
        stage.rate = self._rate
        stage.raises, stage.raises_count = _trigger_list(raises)
        stage.on, stage.on_count = _trigger_list(on)
        handles = (ctypes.c_void_p * max(len(data_of), 1))(*[p.handle for p in inputs][:len(data_of)])
        self._alive += [array, stage, inputs, handles]
        if data_of:
            _lib.check(_lib.lib.crom_activity_on_new_data_of(self._made, handles, len(data_of)))
        _lib.check(_lib.lib.crom_activity_set_step(self._made, ctypes.byref(stage)))
        self._bound = True

    @property
    def name(self):
        """Its name."""
        return self._name

    def __del__(self):
        try:
            if getattr(self, '_made', None) is not None:
                _lib.lib.crom_activity_destroy(self._made)
                self._made = None
        except Exception:
            pass


class Chain:
    """Steps of several components, one after the other, in a fixed order, in one thread
    CROM makes (D-161), run with :func:`crom.run` next to the activities::

        fast = crom.Chain('fast', hz=200.0)
        fast.add(localizer, predict, inputs=[odom])
        fast.add(controller, follow, inputs=[pose, cmd], hz=100.0)
        crom.run(robot, fast)

    The arguments of the chain are those of :meth:`Sequence.run`, and those of ``add``
    those of :meth:`Sequence.add`. What its steps are given becomes the chain's own.
    """

    def __init__(self, name, *, hz=None, period=None, deadline=None, max_cycles=None, in_calling_thread=False):
        self._name = name
        _lib.text(name, 'the name of the chain')
        self._schedule = _schedule(hz, period, deadline, max_cycles)
        if in_calling_thread:
            self._schedule.run_flags = _lib.RUN_IN_CALLING_THREAD
        self._stages = Sequence()

    @property
    def name(self):
        """Its name."""
        return self._name

    def add(self, component, step=None, inputs=(), **stage):
        """Add a step of a component at the end of the chain, as :meth:`Sequence.add` does."""
        self._stages.add(component, step, inputs, **stage)
        return self

    def trigger(self, name):
        """Make a trigger of this chain, as :meth:`Sequence.trigger` does."""
        return self._stages.trigger(name)

    def trigger_on(self, name, topics):
        """Make a trigger by data of this chain, as :meth:`Sequence.trigger_on` does."""
        return self._stages.trigger_on(name, topics)

    def trigger_on_ports(self, name, inputs):
        """Make a trigger by data of this chain on what ``inputs`` read, following them when
        they move (D-162), as :meth:`Sequence.trigger_on_ports` does::

            sensor_data = rt.trigger_on_ports('sensor_data', [scan, imu])
        """
        return self._stages.trigger_on_ports(name, inputs)

    def __len__(self):
        return len(self._stages)

    def run_alone(self, *, handle_signals=True):
        """Run it alone, in this thread, as :meth:`Sequence.run` does."""
        schedule = _lib.CSchedule.from_buffer_copy(self._schedule)
        return self._stages._run(self._name, schedule, handle_signals)


@dataclasses.dataclass(frozen=True)
class RunReports:
    """What a run did: one report per activity (those its components kept first, in the order
    they were made, then those given), and one per chain."""

    activities: list
    """One report per activity."""

    chains: list
    """One per chain: its report as a whole and one per step, ``(whole, stages)``."""


class _EventLoop:
    """An event loop of the next run (D-178): ``serve()`` waits for events from outside CROM
    (an executor of ROS 2) in a thread of CROM until ``stop()`` makes it return; ``stop`` is
    called when the run ends, and again every 20 ms until ``serve`` returned. It follows no
    life cycle. What ``crom_ros2`` builds on; keep it until the run ends."""

    def __init__(self, component, name, role, serve, stop):
        self.error = None

        def call_serve(_user):
            # Nothing may be raised through the C interface: kept, raised after the run.
            try:
                serve()
                return True
            except BaseException as error:  # noqa: B902 - raised when the run is over
                self.error = error
                return False

        def call_stop(_user):
            try:
                stop()
            except BaseException:  # noqa: B902 - asked again in 20 ms
                pass

        self._serve, self._stop = _lib.SERVE_FN(call_serve), _lib.STOP_FN(call_stop)
        made = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_event_loop_create(
            None if component is None else component._get(), _lib.text(name, 'the name of the event loop'),
            _lib.text(role, 'the role'), self._serve, self._stop, None, ctypes.byref(made)))
        self._made = made

    def close(self):
        """Destroys it: one a run did not take is never run."""
        if self._made is not None:
            _lib.lib.crom_event_loop_destroy(self._made)
            self._made = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


def run(*things):
    """Run what it is given until one of its activities ends, or until SIGINT or SIGTERM
    (D-161): components (every activity each one made), activities of the process
    (:func:`crom.activity`) and chains, each in a thread CROM makes, or the one that says
    ``in_calling_thread`` in this thread (a run of one activity runs it here). This thread
    drives the life cycle of each component, from the state it says
    (:meth:`Component.start_in`) and with its ``on_transition(name)``, if it has one. An
    exception of a step ends the run, and leaves ``run`` once everything stopped::

        crom.run(node)
        crom.run(sensors, localizer, controller, rt)
        crom.run(loggers, rt)       # a list of components, and a chain
    """
    # Lists and tuples of them too, mixed (D-179): crom.run(loggers, rt).
    things = tuple(t for each in things for t in (each if isinstance(each, (list, tuple)) else (each,)))
    if not things:
        raise Error(Status.ARGUMENT, 'crom.run(): what it runs')
    return _run_things(things)


def _run_things(things):
    # crom.run, also with nothing: the component of the process alone, with its event loops.
    components = [t for t in things if isinstance(t, Component)]
    activities = [t for t in things if isinstance(t, Activity)]
    chains = [t for t in things if isinstance(t, Chain)]
    if len(components) + len(activities) + len(chains) != len(things):
        raise Error(Status.ARGUMENT, 'a run takes components, activities and chains')
    given = []
    for each in activities:
        if each._component is None:
            given.append(each)
        elif not any(each._component is c for c in components):
            raise Error(Status.ARGUMENT, f"activity '{each.name}' is run by its component: give the component")
    runner = _Runner()
    kept = [a for c in components for a in c.__dict__.get('_activities', []) if not a._ran]
    for each in (*kept, *given):
        each._runner = runner
    # What their schedules name is found now, whatever the order it was made in (D-179).
    for each in (*kept, *given):
        each._bind()
    made_chains = []
    previous = {}
    if not _taken and threading.current_thread() is threading.main_thread():
        previous = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        for component in components:
            # Without code of its own its transitions are simply made, and it offers the
            # services of a managed node only if it does not start active (D-157): the core
            # holds no code of it during the run.
            if not callable(getattr(component, 'on_transition', None)):
                _lib.check(_lib.lib.crom_component_on_transition(component._get(), _lib.TRANSITION_FN(), None))
        for chain in chains:
            made_chains.append(chain._stages._chain(chain._name, chain._schedule, runner))
        room = len(kept) + len(given) + sum(1 + len(chain) for chain in chains)
        reports = _lib.sized_array(_lib.CRunReport, max(room, 1))
        acts = (ctypes.c_void_p * max(len(given), 1))(*[a._made for a in given])
        chain_handles = (ctypes.c_void_p * max(len(made_chains), 1))(*made_chains)
        if components:
            handles = (ctypes.c_void_p * len(components))(*[c._get() for c in components])
            status = _lib.lib.crom_run_components(
                handles, len(components), acts, len(given), chain_handles, len(made_chains), reports, room)
        else:
            status = _lib.lib.crom_run(
                None, _process_start, runner.transition(_process_transitions), None, acts, len(given), chain_handles, len(made_chains),
                reports, room)
    finally:
        for component in components:
            # Its own code again, and what it raised in a transition the run made leaves the run.
            if component._pointer is not None:
                _lib.lib.crom_component_on_transition(component._pointer, component._own_code, None)
            if component._own_thrown:
                runner._keep(component._own_thrown.pop())
        for each in (*kept, *given):
            each._ran = True
        for pointer in made_chains:
            _lib.lib.crom_chain_destroy(pointer)
        # The run took SIGINT and SIGTERM; the interpreter gets them back.
        for number, handler in previous.items():
            if handler is not None:
                signal.signal(number, handler)
    runner.finish(status)
    at = len(kept) + len(given)
    out = RunReports([_report_from(reports[i]) for i in range(at)], [])
    for chain in chains:
        whole = _report_from(reports[at])
        stages = [_report_from(reports[at + 1 + i]) for i in range(len(chain))]
        out.chains.append((whole, stages))
        at += 1 + len(chain)
    return out


def _room(name, cls, prototype, size, what):
    # Room for every message of the type, or `size` bytes if given: the core says which.
    if prototype is None:
        prototype = cls()
    elif not isinstance(prototype, cls):
        raise Error(Status.MESSAGE, f'expected {cls.TYPE}, got {type(prototype).__name__}')
    if size is not None and (isinstance(size, bool) or not isinstance(size, int) or size <= 0):
        raise Error(Status.ARGUMENT, f'{what} is a positive number of bytes')
    room = ctypes.c_size_t()
    _lib.check(_lib.lib.crom_type_room(
        _lib.text(name, 'the name'), _lib.text(cls.TYPE, 'the type'), size or 0, ctypes.byref(room)))
    if room.value < len(_encode(prototype)):
        raise Error(Status.TOO_LARGE, f'{what}: the prototype does not fit in {room.value} bytes')
    return room.value


class Shared(_Handle):
    """The latest value of something between the activities of a component (D-87).

    One writer, up to 16 readers, nobody waits; a reader sees one value for a whole step.
    Of anything (D-145): the values stay in the program as they are, and what a reader gets
    is the object that was published, which nobody should change afterwards::

        target = crom.Shared('target')
        writer = target.writer()     # give it to one activity: writer.publish(value)
        reader = target.reader()     # to another: reader.get()

    With a message type the values are encoded instead, and only messages of that type are
    taken: ``crom.Shared('target', Twist)``. Every value of the type fits; a type without a
    largest message (a string or a sequence without a bound) needs ``capacity``, in bytes.
    """

    _destroy = _lib.lib.crom_shared_destroy
    # The buffers of the core: 2 and one per reader.
    _BUFFERS = 18

    def __init__(self, name, message_type=None, *, capacity=None, prototype=None):
        cls = None if message_type is None else _message_class(message_type)
        if cls is None and (capacity is not None or prototype is not None):
            raise Error(Status.ARGUMENT, 'capacity and prototype are of a shared value of messages')
        room = 0 if cls is None else _room(name, cls, prototype, capacity, 'capacity')
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_shared_create(
            _lib.text(name, 'the name of the shared value'), room, ctypes.byref(pointer)))
        super().__init__(pointer)
        self._cls = cls
        self._values = [None] * self._BUFFERS if cls is None else None

    def writer(self):
        """Its writer: there is one."""
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_shared_writer(self._get(), ctypes.byref(pointer)))
        return SharedWriter(pointer, self._cls, self._values)

    def reader(self):
        """One more reader."""
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_shared_reader(self._get(), ctypes.byref(pointer)))
        return SharedReader(pointer, self._cls, self._values)


class SharedWriter(_Handle):
    """The writer of a :class:`Shared`."""

    _destroy = _lib.lib.crom_shared_writer_destroy
    _PORT = _lib.PORT_SHARED_WRITER

    def __init__(self, pointer, cls, values):
        super().__init__(pointer)
        self._cls = cls
        self._values = values

    def publish(self, value):
        """Make ``value`` the latest; its number. Never waits."""
        seq = ctypes.c_uint64()
        if self._values is not None:
            # The core says which buffer nobody looks at: the value goes there as it is.
            idx = ctypes.c_uint32()
            _lib.check(_lib.lib.crom_shared_begin(self._get(), ctypes.byref(idx)))
            self._values[idx.value] = value
            _lib.check(_lib.lib.crom_shared_commit(self._get(), ctypes.byref(seq)))
            return seq.value
        if not isinstance(value, self._cls):
            raise Error(Status.MESSAGE, f'expected {self._cls.TYPE}, got {type(value).__name__}')
        data = _encode(value)
        _lib.check(_lib.lib.crom_shared_publish(self._get(), data, len(data), ctypes.byref(seq)))
        return seq.value


class SharedReader(_Handle):
    """A reader of a :class:`Shared`."""

    _destroy = _lib.lib.crom_shared_reader_destroy
    _PORT = _lib.PORT_SHARED_READER

    def __init__(self, pointer, cls, values):
        super().__init__(pointer)
        self._cls = cls
        self._values = values
        self._value = None
        self._seq = 0

    def get(self):
        """The latest value, ``None`` before the first; in a step, the one of the start of
        its cycle."""
        seq, available = ctypes.c_uint64(), ctypes.c_bool()
        if self._values is not None:
            idx = ctypes.c_uint32()
            _lib.check(_lib.lib.crom_shared_pin(
                self._get(), ctypes.byref(idx), ctypes.byref(seq), ctypes.byref(available)))
            if not available.value:
                return None
            self._seq = seq.value
            return self._values[idx.value]
        data, size = ctypes.c_void_p(), ctypes.c_size_t()
        _lib.check(_lib.lib.crom_shared_get(
            self._get(), ctypes.byref(data), ctypes.byref(size), ctypes.byref(seq),
            ctypes.byref(available)))
        if not available.value:
            return None
        if seq.value != self._seq:
            view = (ctypes.c_ubyte * size.value).from_address(data.value) if size.value else b''
            self._value, self._seq = _decode(self._cls, view), seq.value
        return self._value

    @property
    def seq(self):
        """The number of the value :meth:`get` gave last (0: none yet)."""
        return self._seq


class Mailbox(_Handle):
    """Notices between the activities of a component (D-87).

    Anybody sends; the one that holds the receiver takes them in order, each once; sending
    never waits (``send`` says ``False`` when it is full). ``capacity`` messages at a time,
    of anything (D-145): they stay in the program as they are::

        aborts = crom.Mailbox('aborts', 8)
        sender, receiver = aborts.sender(), aborts.receiver()

    With a message type they are encoded instead, and only messages of that type are taken:
    ``crom.Mailbox('aborts', String, 8, size=512)``. A type without a largest message (a
    string or a sequence without a bound) needs ``size``, in bytes.
    """

    _destroy = _lib.lib.crom_mailbox_destroy

    def __init__(self, name, message_type=None, capacity=None, *, size=None, prototype=None):
        # Without a type, the capacity comes first: crom.Mailbox('aborts', 8).
        if capacity is None and isinstance(message_type, int) and not isinstance(message_type, bool):
            message_type, capacity = None, message_type
        cls = None if message_type is None else _message_class(message_type)
        if cls is None and (size is not None or prototype is not None):
            raise Error(Status.ARGUMENT, 'size and prototype are of a mailbox of messages')
        room = 0 if cls is None else _room(name, cls, prototype, size, 'size')
        if isinstance(capacity, bool) or not isinstance(capacity, int) or capacity <= 0:
            raise Error(Status.ARGUMENT, 'the capacity of a mailbox is a positive number of messages')
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_mailbox_create(
            _lib.text(name, 'the name of the mailbox'), capacity, room, ctypes.byref(pointer)))
        super().__init__(pointer)
        self._cls = cls
        self._cells = [None] * capacity if cls is None else None

    def sender(self):
        """A sender: as many as wanted."""
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_mailbox_sender(self._get(), ctypes.byref(pointer)))
        return MailboxSender(pointer, self._cls, self._cells)

    def receiver(self):
        """Its receiver: there is one."""
        pointer = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_mailbox_receiver(self._get(), ctypes.byref(pointer)))
        return MailboxReceiver(pointer, self._cls, self._cells)


class MailboxSender(_Handle):
    """A sender to a :class:`Mailbox`."""

    _destroy = _lib.lib.crom_mailbox_sender_destroy
    _PORT = _lib.PORT_MAILBOX_SENDER

    def __init__(self, pointer, cls, cells):
        super().__init__(pointer)
        self._cls = cls
        self._cells = cells

    def send(self, value):
        """Send ``value``: ``False`` if the mailbox is full (nothing was sent). Never waits."""
        if self._cells is not None:
            # The core says which cell is this sender's: the value goes there as it is.
            pos, cell, claimed = ctypes.c_uint64(), ctypes.c_uint32(), ctypes.c_bool()
            _lib.check(_lib.lib.crom_mailbox_claim(
                self._get(), ctypes.byref(pos), ctypes.byref(cell), ctypes.byref(claimed)))
            if not claimed.value:
                return False
            self._cells[cell.value] = value
            _lib.check(_lib.lib.crom_mailbox_commit(self._get(), pos))
            return True
        if not isinstance(value, self._cls):
            raise Error(Status.MESSAGE, f'expected {self._cls.TYPE}, got {type(value).__name__}')
        data = _encode(value)
        sent = ctypes.c_bool()
        _lib.check(_lib.lib.crom_mailbox_send(self._get(), data, len(data), ctypes.byref(sent)))
        return sent.value


class MailboxReceiver(_Handle):
    """The receiver of a :class:`Mailbox`."""

    _destroy = _lib.lib.crom_mailbox_receiver_destroy
    _PORT = _lib.PORT_MAILBOX_RECEIVER

    def __init__(self, pointer, cls, cells):
        super().__init__(pointer)
        self._cls = cls
        self._cells = cells

    def _take(self):
        # The next message as (True, message), or (False, None) when there is none.
        available = ctypes.c_bool()
        if self._cells is not None:
            cell = ctypes.c_uint32()
            _lib.check(_lib.lib.crom_mailbox_peek(self._get(), ctypes.byref(cell), ctypes.byref(available)))
            if not available.value:
                return False, None
            value, self._cells[cell.value] = self._cells[cell.value], None
            _lib.check(_lib.lib.crom_mailbox_release(self._get(), None))
            return True, value
        data, size = ctypes.c_void_p(), ctypes.c_size_t()
        _lib.check(_lib.lib.crom_mailbox_take(
            self._get(), ctypes.byref(data), ctypes.byref(size), ctypes.byref(available)))
        if not available.value:
            return False, None
        view = (ctypes.c_ubyte * size.value).from_address(data.value) if size.value else b''
        return True, _decode(self._cls, view)

    def drain(self, receive=None):
        """Take every message that arrived, in order, each once.

        Returns them as a list; with ``receive``, calls ``receive(message)`` for each and
        returns how many there were.
        """
        taken = []
        while True:
            available, value = self._take()
            if not available:
                break
            if receive is not None:
                receive(value)
            taken.append(value)
        return len(taken) if receive is not None else taken


_PORT_CLASSES = (
    In, GenericIn, Out, GenericOut, SharedReader, SharedWriter, MailboxReceiver, MailboxSender, Server, ActionServer,
    GoalsServer)


class Rate:
    """Keeps a period without drift: sleep() waits until the next tick, not 'what is left'.

    If one or more ticks already passed it does not sleep, counts them as missed and goes on
    from now. Waiting ends early on process shutdown.

    Pass exactly one of `hz` and `period`. `hz` is a positive, finite rate in cycles per
    second. The keyword-only `period` is the positive interval between ticks, in seconds.
    Both arguments default to `None` to indicate omission. An invalid rate, period, or
    combination of arguments raises `Error` with `Status.ARGUMENT`.
    """

    def __init__(self, hz=None, *, period=None):
        if (hz is None) == (period is None):
            raise Error(Status.ARGUMENT, 'a rate takes either hertz or a period')
        handle = ctypes.c_void_p()
        if period is None:
            if isinstance(hz, bool) or not isinstance(hz, (int, float)):
                raise Error(Status.ARGUMENT, 'a rate is a positive number of hertz')
            _lib.check(_lib.lib.crom_rate_create_hz(float(hz), ctypes.byref(handle)))
        else:
            _lib.check(_lib.lib.crom_rate_create(_lib.ns(period, 'period'), ctypes.byref(handle)))
        self._handle = handle

    def __del__(self):
        handle = getattr(self, '_handle', None)
        if handle:
            _lib.lib.crom_rate_destroy(handle)

    @property
    def period(self):
        """Seconds between two ticks."""
        return _lib.lib.crom_rate_period_ns(self._handle) / 1e9

    @property
    def missed(self):
        """Total ticks missed since creation, initially zero."""
        return _lib.lib.crom_rate_missed(self._handle)

    def sleep(self):
        """Sleep until the next tick; ticks already passed are counted as missed."""
        _lib.check(_lib.lib.crom_rate_sleep(self._handle))


class Throttle:
    """Lets something through at most once per period: a message a loop would repeat.

        rarely = crom.Throttle(2.0)
        if rarely():
            component.warn('no map yet')

    The first time goes through. Real time, from any thread. The library's (crom_throttle_*).
    """

    def __init__(self, period):
        handle = ctypes.c_void_p()
        _lib.check(_lib.lib.crom_throttle_create(_lib.ns(period, 'period'), ctypes.byref(handle)))
        self._handle = handle

    def __del__(self):
        handle = getattr(self, '_handle', None)
        if handle:
            _lib.lib.crom_throttle_destroy(handle)

    def __call__(self):
        """Whether a period went by since the last time it said yes."""
        return bool(_lib.lib.crom_throttle_allow(self._handle))


# `crom.remote`: rewiring components from outside, also after a bare `import crom`.
from . import remote  # noqa: E402, F401
# `crom.clock`: the clock of the domain from outside (D-125).
from . import clock  # noqa: E402, F401
from . import manage  # noqa: E402, F401
