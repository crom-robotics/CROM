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

    reader = component.connect(String, '/chatter')
    message = reader.get()          # None until someone writes

Every failure is a ``crom.Error``. An object is used by one thread at a time; different
objects may be used from different threads.
"""

import ctypes
import dataclasses
import math
import time

from . import _lib
from ._lib import Error, Status
from ._messages import decode as _decode, encode as _encode, message, Message

__all__ = [
    'Component', 'Error', 'In', 'Message', 'Options', 'Out', 'Rate', 'SampleInfo', 'Status',
    'message',
]

# Longest uninterrupted sleep inside the library, so that Ctrl-C is answered promptly.
_WAIT_SLICE = 0.1


@dataclasses.dataclass
class Options:
    """Settings of one connection."""

    #: Largest message in bytes. Writers size their buffers with it.
    capacity: int = 64 * 1024
    #: How many readers a written topic admits at once.
    max_readers: int = 8
    #: History depth announced on the ROS graph.
    depth: int = 10
    #: Reliable (default) or best effort, as announced on the ROS graph.
    reliable: bool = True
    #: Transient local or volatile (default), as announced on the ROS graph.
    transient_local: bool = False

    def _to_c(self):
        for name, limit in (('capacity', 2**63), ('max_readers', 2**32), ('depth', 2**32)):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value < limit:
                raise Error(Status.ARGUMENT, f'options: {name} must be a non-negative integer')
        return _lib.COptions(
            self.capacity, self.max_readers, self.depth, bool(self.reliable),
            bool(self.transient_local))


@dataclasses.dataclass(frozen=True)
class SampleInfo:
    """Where a value comes from."""

    #: Sequence number given by its writer, starting at 1. Each writer counts on its own.
    seq: int
    #: Source timestamp, nanoseconds since the Unix epoch.
    stamp_ns: int
    #: Which writer of the topic it comes from, among those this input has seen.
    writer: int

    def age(self):
        """Seconds elapsed since the source timestamp; zero if it is in the future."""
        return max(0.0, (time.time_ns() - self.stamp_ns) / 1e9)


def _seconds_to_ns(seconds, what):
    if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or math.isnan(seconds):
        raise Error(Status.ARGUMENT, f'{what} must be a number of seconds')
    return int(min(max(seconds, 0.0), 1e9) * 1e9)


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

    def __init__(self, pointer):
        self._pointer = pointer

    def _get(self):
        if self._pointer is None:
            raise Error(Status.ARGUMENT, f'this {type(self).__name__} was closed')
        return self._pointer

    def close(self):
        """Release it now. Closing twice is harmless; using it afterwards is an error."""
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


class In(_Handle):
    """A topic open for reading."""

    _destroy = _lib.lib.crom_in_destroy

    def __init__(self, pointer, cls):
        super().__init__(pointer)
        self._cls = cls
        self._value = None
        self._info = None

    @property
    def topic(self):
        """Fully qualified topic name."""
        return _lib.lib.crom_in_topic(self._get()).decode()

    def _sample(self, function):
        data, size = ctypes.c_void_p(), ctypes.c_size_t()
        info, available = _lib.CSampleInfo(), ctypes.c_bool()
        _lib.check(function(
            self._get(), ctypes.byref(data), ctypes.byref(size), ctypes.byref(info),
            ctypes.byref(available)))
        if not available.value:
            return False
        # Decoded straight from shared memory, which stays untouched until the next call.
        view = (ctypes.c_ubyte * size.value).from_address(data.value) if size.value else b''
        value = _decode(self._cls, view)
        self._value, self._info = value, SampleInfo(info.seq, info.stamp_ns, info.writer)
        return True

    def get(self):
        """Return the latest value, or ``None`` if nothing was ever written.

        The value stays available after its writer is gone. With several writers it is the
        value published last, whoever wrote it; see :meth:`drain` to get one from each.
        """
        self._sample(_lib.lib.crom_in_take)
        return self._value

    def get_fresh(self, max_age):
        """Like :meth:`get`, but only if the value is at most ``max_age`` seconds old."""
        limit = _seconds_to_ns(max_age, 'max_age') / 1e9
        self.get()
        if self._info is not None and self._info.age() <= limit:
            return self._value
        return None

    def updated(self):
        """Tell whether a value newer than the one last returned by get() is available."""
        updated = ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_updated(self._get(), ctypes.byref(updated)))
        return updated.value

    def wait(self, timeout):
        """Block until updated() would be true, for at most ``timeout`` seconds."""
        left = _seconds_to_ns(timeout, 'timeout')
        updated = ctypes.c_bool()
        while True:
            piece = min(left, int(_WAIT_SLICE * 1e9))
            _lib.check(_lib.lib.crom_in_wait(self._get(), piece, ctypes.byref(updated)))
            left -= piece
            if updated.value or left <= 0:
                return updated.value

    def drain(self, receive=None):
        """Take the new value of every writer of the topic, oldest first.

        Returns them as a list of ``(message, info)``; with ``receive``, calls
        ``receive(message, info)`` for each and returns how many there were. If a value
        cannot be decoded, or ``receive`` raises, the others are still delivered and the
        first exception is raised at the end.
        """
        taken, failures = [], []

        def collect(data, size, info, _user):
            # Nothing may be raised through the C interface.
            try:
                view = (ctypes.c_ubyte * size).from_address(data) if size else b''
                value = _decode(self._cls, view)
                sample = SampleInfo(info.contents.seq, info.contents.stamp_ns, info.contents.writer)
                if receive is not None:
                    receive(value, sample)
                taken.append((value, sample))
            except BaseException as error:  # noqa: B902 - re-raised below
                failures.append(error)

        count = ctypes.c_size_t()
        _lib.check(_lib.lib.crom_in_drain(
            self._get(), _lib.SAMPLE_FN(collect), None, ctypes.byref(count)))
        if taken:
            self._value, self._info = taken[-1]
        if failures:
            raise failures[0]
        return count.value if receive is not None else taken

    @property
    def info(self):
        """Sequence, timestamp and writer of the value last returned by get()."""
        return self._info

    @property
    def has_writer(self):
        """Whether the topic currently has a live writer."""
        return bool(_lib.lib.crom_in_has_writer(self._get()))

    @property
    def writers(self):
        """How many live writers the topic has, as of the last read."""
        return _lib.lib.crom_in_writers(self._get())

    def remap(self, topic):
        """Point this input at another topic of the same type, while running."""
        self._remap(topic, -1)

    def remap_when_ready(self, topic, timeout):
        """Like remap(), but only once the new topic has data. Returns whether it switched."""
        return self._remap(topic, _seconds_to_ns(timeout, 'timeout'))

    def _remap(self, topic, wait_ns):
        before = self.topic
        switched = ctypes.c_bool()
        _lib.check(_lib.lib.crom_in_remap(
            self._get(), _lib.text(topic, 'the topic'), wait_ns, ctypes.byref(switched)))
        if self.topic != before:
            self._value = self._info = None
        return switched.value


class Out(_Handle):
    """A topic open for writing."""

    _destroy = _lib.lib.crom_out_destroy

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

    def set(self, value):  # noqa: A003 - the name of the operation in every language
        """Publish a value and return its sequence number.

        If it does not fit in the topic, or cannot be encoded, nothing is published.
        """
        if not isinstance(value, self._cls):
            raise Error(
                Status.MESSAGE, f'expected {self._cls.TYPE}, got {type(value).__name__}')
        data = _encode(value)
        seq = ctypes.c_uint64()
        _lib.check(_lib.lib.crom_out_set(self._get(), data, len(data), ctypes.byref(seq)))
        return seq.value

    def remap(self, topic):
        """Move this output to another topic name, while running."""
        _lib.check(_lib.lib.crom_out_remap(self._get(), _lib.text(topic, 'the topic')))


class Component(_Handle):
    """A component. It appears on the ROS graph as a node with this name.

    The domain comes from the environment (``ROS_DOMAIN_ID``, ``CROM_SHM_DIR``) unless
    ``domain_id`` is given, with ``shm_dir`` optionally saying where its shared memory is.
    """

    _destroy = _lib.lib.crom_component_destroy

    def __init__(self, name, namespace='/', *, domain_id=None, shm_dir=None):
        pointer = ctypes.c_void_p()
        name, namespace = _lib.text(name, 'the name'), _lib.text(namespace, 'the namespace')
        if domain_id is None:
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

    def connect(self, message_type, topic, options=None):
        """Connect to a topic for reading. It does not need to exist yet."""
        return self._connect(_lib.lib.crom_connect_in, In, message_type, topic, options)

    def connect_out(self, message_type, topic, options=None):
        """Connect to a topic for writing. A topic admits several writers."""
        return self._connect(_lib.lib.crom_connect_out, Out, message_type, topic, options)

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


class Rate:
    """Keeps a period without drift: sleep() waits until the next tick, not 'what is left'."""

    def __init__(self, hz=None, *, period=None):
        if (hz is None) == (period is None):
            raise Error(Status.ARGUMENT, 'a rate takes either hertz or a period')
        value = hz if period is None else period
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not (
                math.isfinite(value) and value > 0):
            raise Error(Status.ARGUMENT, 'a rate needs a positive, finite number')
        self.period = 1.0 / hz if period is None else float(period)
        self.missed = 0
        self._next = time.monotonic() + self.period

    def sleep(self):
        """Sleep until the next tick; ticks already passed are counted as missed."""
        now = time.monotonic()
        if now >= self._next:
            self.missed += int((now - self._next) / self.period) + 1
            self._next = now + self.period
            return
        time.sleep(self._next - now)
        self._next += self.period
