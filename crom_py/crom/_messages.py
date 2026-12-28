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

"""Message classes built at run time from the ROS 2 definitions, and their CDR encoding.

``message('geometry_msgs/msg/Twist')`` returns a class. There is no generation step: the
definition is read from the installed message package the first time the type is asked for.
"""

import json
import math
import struct
import sys
import threading

from ._lib import describe_type, Error, Status

HEADER = b'\x00\x01\x00\x00'

# keyword -> (struct code, size, is integer, lowest, highest)
_NUMBERS = {
    'int8': ('b', 1, True, -2**7, 2**7 - 1),
    'uint8': ('B', 1, True, 0, 2**8 - 1),
    'byte': ('B', 1, True, 0, 2**8 - 1),
    'char': ('B', 1, True, 0, 2**8 - 1),
    'int16': ('h', 2, True, -2**15, 2**15 - 1),
    'uint16': ('H', 2, True, 0, 2**16 - 1),
    'int32': ('i', 4, True, -2**31, 2**31 - 1),
    'uint32': ('I', 4, True, 0, 2**32 - 1),
    'int64': ('q', 8, True, -2**63, 2**63 - 1),
    'uint64': ('Q', 8, True, 0, 2**64 - 1),
    'float32': ('f', 4, False, None, None),
    'float64': ('d', 8, False, None, None),
}
_BYTES = ('uint8', 'byte', 'char')
# A wstring is text too: on the wire, UTF-16 units of four bytes each.
_TEXTS = ('string', 'wstring')

_lock = threading.Lock()
_classes = {}


def _fail(text):
    raise Error(Status.MESSAGE, text)


class _Field:
    __slots__ = ('name', 'base', 'nested', 'arity', 'size', 'string_bound', 'default', 'cls')

    def __init__(self, description):
        self.name = description['name']
        self.base = description['base']
        self.nested = description['nested']
        self.arity = description['arity']
        self.size = description['size']
        self.string_bound = description['string_bound']
        self.default = description['default']
        self.cls = None

    def element_default(self):
        if self.base == 'nested':
            return self.cls()
        if self.base == 'bool':
            return False
        if self.base in _TEXTS:
            return ''
        return 0 if _NUMBERS[self.base][2] else 0.0

    def initial(self):
        if self.arity == 'single':
            if self.default is None or self.base == 'nested':
                return self.element_default()
            return self._written_default()
        if self.base in _BYTES:
            return bytes(self.size) if self.arity == 'array' else b''
        if self.arity == 'array':
            return [self.element_default() for _ in range(self.size)]
        return []

    def _written_default(self):
        text = self.default
        if self.base == 'bool':
            if text in ('true', 'True', '1'):
                return True
            if text in ('false', 'False', '0'):
                return False
        elif self.base in _TEXTS:
            quoted = len(text) >= 2 and text[0] == text[-1] and text[0] in '"\''
            return text[1:-1] if quoted else text
        else:
            try:
                return int(text) if _NUMBERS[self.base][2] else float(text)
            except ValueError:
                pass
        raise Error(Status.TYPE, f"field '{self.name}': cannot use the default value '{text}'")


# A field of at least this many bytes is not copied while the message is built: it is kept
# as it is and copied once, where the message goes (D-128). Below it, copying costs less than
# lending (measured: even near 100 KB; 1 MB 42 and 9.8 MB 21 times faster).
LEND_AT = 128 * 1024

# The struct codes a buffer of numbers may come in, as they are in a message (little endian).
_LITTLE = sys.byteorder == 'little'


class _Writer:
    """Builds a message; alignment counts from the end of the header.

    ``data`` is the part being written. Big fields are lent (``lend``): the message is then
    ``parts`` followed by ``data``.
    """

    __slots__ = ('data', 'parts', 'before')

    def __init__(self):
        self.data = bytearray(HEADER)
        self.parts = None
        # Bytes in ``parts``.
        self.before = 0

    def position(self):
        return self.before + len(self.data)

    def align(self, size):
        misplaced = (self.position() - 4) % size
        if misplaced:
            self.data.extend(bytes(size - misplaced))

    def put(self, raw):
        """Bytes of a field: kept as they are if they are many, copied if they are few."""
        if len(raw) < LEND_AT:
            self.data.extend(raw)
            return
        if self.parts is None:
            self.parts = []
        self.parts.append(self.data)
        self.parts.append(raw)
        self.before += len(self.data) + len(raw)
        self.data = bytearray()

    def length(self, count):
        if count > 0xffffffff:
            _fail('a sequence is too long for a message')
        self.align(4)
        self.data.extend(struct.pack('<I', count))


class BytesView:
    """Bytes of a message read in place (``In.view``): the data of an image, of a point cloud.

    It reads like bytes (``len``, indexing, ``==``, ``bytes(...)``) and gives its buffer to
    whoever asks (``numpy.frombuffer``, ``memoryview``), read only. It is valid until the next
    call on the input it came from; used afterwards it raises ``ValueError``. Whatever was
    made from it must be gone by then: the input refuses to go on while it is not.
    """

    __slots__ = ('_view',)

    def __init__(self, view):
        self._view = view

    def __buffer__(self, flags):
        # Every buffer handed out hangs on this view, so that its end can tell (D-128).
        return self._view

    def __release_buffer__(self, buffer):
        pass

    def __len__(self):
        return len(self._view)

    def __getitem__(self, index):
        return self._view[index]

    def __iter__(self):
        return iter(self._view)

    def __bytes__(self):
        return self._view.tobytes()

    def tobytes(self):
        return self._view.tobytes()

    def __eq__(self, other):
        try:
            return self._view == memoryview(other).cast('B')
        except TypeError:
            return NotImplemented

    __hash__ = None

    def __repr__(self):
        try:
            return f'BytesView({len(self._view)} bytes)'
        except ValueError:
            return 'BytesView(ended)'


# A buffer of our own (PEP 688) needs Python 3.12; before, a plain read-only memoryview, whose
# end cannot see what was made from it.
_LEND_AS = BytesView if sys.version_info >= (3, 12) else None


class _Reader:
    """Reads a message. With ``lent`` (a list), byte buffers are read in place: read-only
    memoryviews of ``data``, each kept in ``lent`` to be released later (D-128)."""

    __slots__ = ('view', 'position', 'end', 'lent')

    def __init__(self, data, lent=None):
        self.lent = lent
        if lent is None:
            self.view = memoryview(data).cast('B')
        else:
            whole = memoryview(data)
            flat = whole.cast('B')
            self.view = flat.toreadonly()
            # Released last to first: the slices, then what they come from.
            lent.extend((whole, flat, self.view))
        self.end = len(self.view)
        if self.end < 4:
            _fail('the message is shorter than its header')
        if self.view[0] != 0 or self.view[1] != 1:
            _fail('unsupported message encoding')
        self.position = 4

    def align(self, size):
        misplaced = (self.position - 4) % size
        if misplaced:
            self.position += size - misplaced
            if self.position > self.end:
                _fail('the message is truncated')

    def take(self, size):
        start = self.position
        if size > self.end - start:
            _fail('the message is truncated')
        self.position = start + size
        return start

    def count(self, min_size):
        self.align(4)
        (count,) = struct.unpack_from('<I', self.view, self.take(4))
        if count > (self.end - self.position) // max(min_size, 1):
            _fail('the message is truncated')
        return count


def _put_number(writer, field, value, where):
    code, size, integer, lowest, highest = _NUMBERS[field.base]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        _fail(f'{where}: expected a number, got {type(value).__name__}')
    if integer:
        if not isinstance(value, int):
            _fail(f'{where}: expected an integer, got {type(value).__name__}')
        if not lowest <= value <= highest:
            _fail(f'{where}: {value} does not fit in {field.base}')
    writer.align(size)
    try:
        writer.data.extend(struct.pack('<' + code, value))
    except (struct.error, OverflowError):
        _fail(f'{where}: {value!r} does not fit in {field.base}')


def _put_string(writer, field, value, where):
    if not isinstance(value, str):
        _fail(f'{where}: expected a string, got {type(value).__name__}')
    if '\0' in value:
        _fail(f'{where}: a string cannot contain a NUL character')
    if field.string_bound is not None and len(value) > field.string_bound:
        _fail(f'{where}: length {len(value)} exceeds the bound {field.string_bound}')
    try:
        encoded = value.encode('utf-8')
    except UnicodeEncodeError:
        _fail(f'{where}: the string cannot be encoded as UTF-8')
    writer.length(len(encoded) + 1)
    writer.data.extend(encoded)
    writer.data.append(0)


def _put_wstring(writer, field, value, where):
    if not isinstance(value, str):
        _fail(f'{where}: expected a string, got {type(value).__name__}')
    if '\0' in value:
        _fail(f'{where}: a string cannot contain a NUL character')
    try:
        code = value.encode('utf-16-le')
    except UnicodeEncodeError:
        _fail(f'{where}: the string cannot be encoded as UTF-16')
    units = len(code) // 2
    # A bound of a wstring counts its UTF-16 units.
    if field.string_bound is not None and units > field.string_bound:
        _fail(f'{where}: length {units} exceeds the bound {field.string_bound}')
    writer.length(units)
    if units:
        writer.data.extend(struct.pack(f'<{units}I', *struct.unpack(f'<{units}H', code)))


def _put_element(writer, field, value, where):
    if field.base == 'nested':
        if not isinstance(value, field.cls):
            _fail(f'{where}: expected {field.nested}, got {type(value).__name__}')
        _encode_fields(writer, value)
    elif field.base == 'bool':
        if not isinstance(value, bool):
            _fail(f'{where}: expected a boolean, got {type(value).__name__}')
        writer.data.append(1 if value else 0)
    elif field.base == 'string':
        _put_string(writer, field, value, where)
    elif field.base == 'wstring':
        _put_wstring(writer, field, value, where)
    else:
        _put_number(writer, field, value, where)


def _bytes_of(value):
    """The bytes of a contiguous buffer of bytes, without copying; None if it is not one."""
    try:
        view = memoryview(value)
    except TypeError:
        return None
    if not view.c_contiguous or view.itemsize != 1 or view.format not in ('B', 'b', 'c'):
        view.release()
        return None
    return view.cast('B') if view.ndim != 1 or view.format != 'B' else view


def _numbers_of(value, code, count):
    """The bytes of a contiguous buffer of ``count`` numbers of struct code ``code`` in
    little endian, without copying; None if it is not one (they are then packed)."""
    if isinstance(value, (list, tuple)):
        return None
    try:
        view = memoryview(value)
    except TypeError:
        return None
    form = view.format
    native = form in (code, '@' + code, '=' + code) and _LITTLE
    if not (native or form == '<' + code) or not view.c_contiguous or view.ndim != 1 \
            or len(view) != count or view.itemsize != struct.calcsize('<' + code):
        view.release()
        return None
    return view.cast('B')


def _encode_fields(writer, message):
    fields = message._fields
    if not fields:
        # Placeholder member of an empty structure.
        writer.data.append(0)
        return
    for field in fields:
        value = getattr(message, field.name)
        where = f'{message.TYPE}.{field.name}'
        if field.arity == 'single':
            _put_element(writer, field, value, where)
            continue
        flat = None
        if field.base in _BYTES:
            # Bytes as they are (bytes, bytearray, a numpy array...): no copy.
            raw = value if isinstance(value, (bytes, bytearray)) else _bytes_of(value)
            if raw is None:
                try:
                    raw = bytes(value)
                except (TypeError, ValueError):
                    _fail(f'{where}: expected bytes or integers from 0 to 255')
            count = len(raw)
        else:
            if isinstance(value, (str, bytes)) or not hasattr(value, '__len__'):
                _fail(f'{where}: expected a sequence, got {type(value).__name__}')
            count = len(value)
            if field.base in _NUMBERS:
                # Numbers already laid out as the message has them: no copy, nothing to check.
                flat = _numbers_of(value, _NUMBERS[field.base][0], count)
        if field.arity == 'array':
            if count != field.size:
                _fail(f'{where}: length {count}, expected {field.size}')
        else:
            if field.arity == 'bounded' and count > field.size:
                _fail(f'{where}: length {count} exceeds the bound {field.size}')
            writer.length(count)
        if field.base in _BYTES:
            writer.put(raw)
        elif flat is not None:
            writer.align(_NUMBERS[field.base][1])
            writer.put(flat)
        elif field.base in _NUMBERS and count:
            code, size, integer, lowest, highest = _NUMBERS[field.base]
            for item in value:
                if isinstance(item, bool) or not isinstance(item, (int, float)) or (
                        integer and not isinstance(item, int)):
                    _fail(f'{where}: expected numbers, got {type(item).__name__}')
                if integer and not lowest <= item <= highest:
                    _fail(f'{where}: {item} does not fit in {field.base}')
            writer.align(size)
            try:
                writer.data.extend(struct.pack(f'<{count}{code}', *value))
            except (struct.error, OverflowError):
                _fail(f'{where}: a value does not fit in {field.base}')
        else:
            for item in value:
                _put_element(writer, field, item, where)


def _get_string(reader, field, where):
    count = reader.count(1)
    start = reader.take(count)
    raw = bytes(reader.view[start:start + count])
    # The length counts a terminating NUL; zero means an empty string without one.
    if count:
        if raw[-1] != 0:
            _fail('string without terminator')
        raw = raw[:-1]
    # The core's one rule (crom_cdr_text), with the codec of the language: UTF-8 without NUL.
    try:
        value = raw.decode('utf-8')
    except UnicodeDecodeError:
        _fail('string is not UTF-8')
    if '\0' in value:
        _fail('a string cannot contain a NUL character')
    if field.string_bound is not None and len(value) > field.string_bound:
        _fail(f'{where}: length {len(value)} exceeds the bound {field.string_bound}')
    return value


def _get_wstring(reader, field, where):
    units = reader.count(4)
    if field.string_bound is not None and units > field.string_bound:
        _fail(f'{where}: length {units} exceeds the bound {field.string_bound}')
    start = reader.take(4 * units)
    values = struct.unpack_from(f'<{units}I', reader.view, start)
    if any(v > 0xffff for v in values):
        _fail('a wstring unit that is not UTF-16')
    try:
        value = struct.pack(f'<{units}H', *values).decode('utf-16-le')
    except UnicodeDecodeError:
        _fail('a wstring that is not UTF-16')
    if '\0' in value:
        _fail('a string cannot contain a NUL character')
    return value


def _get_bool(reader):
    byte = reader.view[reader.take(1)]
    if byte > 1:
        _fail('invalid boolean')
    return byte == 1


def _get_element(reader, field, where):
    if field.base == 'nested':
        return _decode_fields(reader, field.cls)
    if field.base == 'bool':
        return _get_bool(reader)
    if field.base == 'string':
        return _get_string(reader, field, where)
    if field.base == 'wstring':
        return _get_wstring(reader, field, where)
    code, size = _NUMBERS[field.base][:2]
    reader.align(size)
    return struct.unpack_from('<' + code, reader.view, reader.take(size))[0]


def _min_size(field):
    if field.base in _NUMBERS:
        return _NUMBERS[field.base][1]
    return 4 if field.base in _TEXTS else 1


def _decode_fields(reader, cls):
    message = cls.__new__(cls)
    fields = cls._fields
    if not fields:
        reader.take(1)
        return message
    for field in fields:
        where = f'{cls.TYPE}.{field.name}'
        if field.arity == 'single':
            value = _get_element(reader, field, where)
        else:
            if field.arity == 'array':
                count = field.size
            else:
                count = reader.count(_min_size(field))
                if field.arity == 'bounded' and count > field.size:
                    _fail(f'{where}: length {count} exceeds the bound {field.size}')
            if field.base in _BYTES:
                start = reader.take(count)
                if reader.lent is None:
                    value = bytes(reader.view[start:start + count])
                else:
                    part = reader.view[start:start + count]
                    reader.lent.append(part)
                    value = part if _LEND_AS is None else _LEND_AS(part)
            elif field.base in _NUMBERS:
                code, size = _NUMBERS[field.base][:2]
                if count:
                    reader.align(size)
                    start = reader.take(count * size)
                    value = list(struct.unpack_from(f'<{count}{code}', reader.view, start))
                else:
                    value = []
            else:
                value = [_get_element(reader, field, where) for _ in range(count)]
        object.__setattr__(message, field.name, value)
    return message


class Message:
    """Base of every message class. Fields are attributes; constants are class attributes."""

    __slots__ = ()
    TYPE = ''
    TYPE_HASH = ''
    _fields = ()

    def __init__(self, **values):
        for field in self._fields:
            object.__setattr__(self, field.name, field.initial())
        for name, value in values.items():
            setattr(self, name, value)

    def __setattr__(self, name, value):
        # A misspelled field must not pass silently.
        if name not in self.__slots__:
            raise AttributeError(f"{self.TYPE} has no field '{name}'")
        # A crom.Time or crom.Duration given to a field of that type of ROS 2 (D-179):
        # ``message.header.stamp = cycle.now``.
        kind = getattr(type(value), '_FIELD_TYPE', None)
        if kind is not None:
            field = next((f for f in self._fields if f.name == name), None)
            if field is not None and field.base == 'nested' and field.cls.TYPE == kind:
                value = value.to_msg(field.cls)
        object.__setattr__(self, name, value)

    def __eq__(self, other):
        if type(other) is not type(self):
            return NotImplemented
        return all(_same(getattr(self, f.name), getattr(other, f.name)) for f in self._fields)

    __hash__ = None

    def __repr__(self):
        fields = ', '.join(f'{f.name}={getattr(self, f.name)!r}' for f in self._fields)
        return f'{self.TYPE}({fields})'

    def encode(self):
        """The message in CDR, as ROS 2 sends it."""
        return encode(self)

    @classmethod
    def decode(cls, data):
        """Build a message from CDR. Raises ``crom.Error`` if the bytes are not one."""
        return decode(cls, data)


def encode(message):
    """A message in CDR. A function, because a field may be called ``encode``."""
    if not isinstance(message, Message):
        raise Error(Status.MESSAGE, f'expected a message, got {type(message).__name__}')
    parts, last = encode_parts(message)
    return bytes(last) if parts is None else b''.join([*parts, last])


def encode_parts(message):
    """A message in CDR, in pieces: (None, all of it) or (the first pieces, the last one). The
    big fields are not copied: the pieces are the values the message holds (D-128)."""
    if not isinstance(message, Message):
        raise Error(Status.MESSAGE, f'expected a message, got {type(message).__name__}')
    writer = _Writer()
    _encode_fields(writer, message)
    return writer.parts, writer.data


def decode(cls, data, lent=None):
    """Build a message of class ``cls`` from CDR. With ``lent`` (a list), its byte buffers are
    read-only memoryviews of ``data``, kept in ``lent``: see ``In.view``."""
    try:
        return _decode_fields(_Reader(data, lent), cls)
    except (struct.error, IndexError, ValueError, TypeError) as error:
        raise Error(Status.MESSAGE, f'{cls.TYPE}: malformed message ({error})') from None


def _same(a, b):
    # NaN is not equal to itself, but a message equals its copy.
    if isinstance(a, float) and isinstance(b, float):
        return a == b or (math.isnan(a) and math.isnan(b))
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    return a == b


def _constant(description):
    value = description['value']
    if description['base'] in ('float32', 'float64') and isinstance(value, str):
        return float(value)
    return value


def _build(name, description, building):
    if name in _classes:
        return _classes[name]
    if name in building:
        raise Error(Status.TYPE, f'{name} contains itself')
    building.add(name)
    fields = [_Field(f) for f in description['types'][name]['fields']]
    namespace = {
        '__slots__': tuple(f.name for f in fields),
        'TYPE': name,
        'TYPE_HASH': description['hash'] if name == description['type'] else '',
        '_fields': tuple(fields),
        '__doc__': f'The ROS 2 message {name}.',
    }
    for field in fields:
        if field.base == 'nested':
            field.cls = _build(field.nested, description, building)
    for constant in description['types'][name]['constants']:
        if constant['name'] not in namespace['__slots__']:
            namespace[constant['name']] = _constant(constant)
    cls = type(name.rsplit('/', 1)[-1], (Message,), namespace)
    cls.__qualname__ = cls.__name__
    cls.__module__ = name.split('/', 1)[0]
    building.discard(name)
    _classes[name] = cls
    return cls


def message(ros_type):
    """The class of a ROS 2 message type, given as ``'package/msg/Name'``."""
    with _lock:
        cls = _classes.get(ros_type)
        if cls is not None and cls.TYPE_HASH:
            return cls
        description = json.loads(describe_type(ros_type))
        cls = _build(description['type'], description, set())
        # A class first built as part of another one learns its own hash here.
        if not cls.TYPE_HASH:
            cls.TYPE_HASH = description['hash']
        _classes[ros_type] = cls
        return cls
