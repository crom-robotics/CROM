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

"""Message classes and their encoding, against messages serialized by ROS 2 itself."""

import math
import os
import random

import crom
import pytest


def fixtures_path():
    # Where the build says they are; otherwise, in the crom package of the environment.
    candidates = [os.environ.get('CROM_FIXTURES', '')]
    for variable in ('AMENT_PREFIX_PATH', 'CONDA_PREFIX'):
        for prefix in os.environ.get(variable, '').split(os.pathsep):
            candidates.append(os.path.join(prefix, 'share', 'crom', 'test', 'cdr_fixtures.txt'))
    for path in candidates:
        if path and os.path.isfile(path):
            return path
    raise AssertionError(f'cdr_fixtures.txt not found; looked in {candidates}')


def fixtures():
    with open(fixtures_path()) as file:
        return [(line.split('\t')[0], bytes.fromhex(line.split('\t')[1])) for line in file if '\t' in line]


def recorded_hashes():
    path = os.path.join(os.path.dirname(fixtures_path()), 'cdr_fixture_hashes.txt')
    with open(path) as file:
        return dict(line.rstrip('\n').split('\t') for line in file if '\t' in line and not line.startswith('#'))


def here(ros_type, recorded):
    """Whether the type is installed here as it was where the fixtures were made."""
    try:
        cls = crom.message(ros_type)
    except crom.Error as error:
        if 'not found' not in str(error):
            raise
        return False
    return recorded.get(ros_type) in (None, cls.TYPE_HASH)


# The fixtures were written on Rolling: a distribution without some of their types, or with
# another definition of them (another hash), checks the others, and says which were left out.
ALL = fixtures()
RECORDED = recorded_hashes()
MISSING = sorted({ros_type for ros_type, _ in ALL if not here(ros_type, RECORDED)})
FIXTURES = [(ros_type, ros) for ros_type, ros in ALL if ros_type not in MISSING]


def test_the_fixtures_are_of_types_installed_here():
    types = {ros_type for ros_type, _ in ALL}
    print(f'types of the fixtures not installed here, or defined otherwise: {MISSING}')
    # A few types of another release of ROS 2; more would be something else.
    assert len(MISSING) * 20 <= len(types), \
        f'{len(MISSING)} of {len(types)} types missing or defined otherwise: {MISSING}'


SUFFIXES = ['_SendGoal_Request', '_SendGoal_Response', '_GetResult_Request', '_GetResult_Response',
            '_FeedbackMessage', '_Goal', '_Result', '_Feedback', '_Request', '_Response']


def ros_hash(ros_type):
    """The hash ROS 2 generated for a type, from the JSON next to its definition; None if absent."""
    pkg, kind, name = ros_type.split('/')
    base = next((name[:-len(s)] for s in SUFFIXES if kind != 'msg' and name.endswith(s)), name)
    import json
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        path = os.path.join(prefix, 'share', pkg, kind, base + '.json')
        if os.path.isfile(path):
            with open(path) as file:
                hashes = {h['type_name']: h['hash_string'] for h in json.load(file)['type_hashes']}
            return hashes.get(ros_type)
    return None


# The hash the generated code carries is the one ROS 2 generated, for every type checked.
# Verifies TL-1.
def test_every_generated_type_carries_the_hash_of_ros():
    compared = 0
    for ros_type in sorted({t for t, _ in FIXTURES}):
        expected = ros_hash(ros_type)
        if expected is None:
            continue
        assert crom.message(ros_type).TYPE_HASH == expected, ros_type
        compared += 1
    assert compared * 2 >= len({t for t, _ in FIXTURES}), f'only {compared} with a hash of ROS 2'


# Verifies TL-1.
def test_every_fixture_survives_the_round_trip():
    checked, types = 0, set()
    # Every type of the fixtures has a class (wstring too, since D-128).
    for number, (ros_type, ros) in enumerate(FIXTURES, 1):
        cls = crom.message(ros_type)
        decoded = cls.decode(ros)
        ours = decoded.encode()
        where = f'line {number}: {ros_type}'
        # Alignment padding aside (ROS does not zero it), what ROS wrote.
        assert len(ours) <= len(ros), where
        assert all(a == b or a == 0 for a, b in zip(ours, ros)), where
        # And decoding what we wrote gives the same message.
        assert cls.decode(ours) == decoded, where
        assert cls.decode(ours).encode() == ours, where
        types.add(ros_type)
        checked += 1
    print(f'fixtures checked: {checked} over {len(types)} types')
    assert checked == len(FIXTURES) and len(types) >= 250 - len(MISSING)


def test_every_shortening_of_a_message_is_an_error():
    cuts = 0
    for ros_type, ros in FIXTURES[::4]:
        cls = crom.message(ros_type)
        ours = cls.decode(ros).encode()
        for size in range(len(ours)):
            with pytest.raises(crom.Error) as caught:
                cls.decode(ours[:size])
            assert caught.value.status == crom.Status.MESSAGE, f'{ros_type} cut to {size}'
            cuts += 1
    assert cuts >= 3000


def test_garbage_is_an_error_or_a_message_but_never_another_exception():
    rng = random.Random(20261207)
    accepted = refused = 0
    for ros_type, ros in FIXTURES:
        cls = crom.message(ros_type)
        if len(ros) <= 4:
            continue
        for _ in range(10):
            data = bytearray(ros)
            for _ in range(3):
                data[rng.randrange(4, len(data))] = rng.randrange(256)
            try:
                cls.decode(bytes(data))
                accepted += 1
            except crom.Error as error:
                assert error.status == crom.Status.MESSAGE
                refused += 1
    print(f'mutated messages: {accepted} still valid, {refused} refused')
    assert accepted > 0 and refused > 0
    for junk in (b'', b'\x00', b'\x00\x01\x00', b'\x00\x00\x00\x00\x00', b'\xff' * 12, bytearray(3), memoryview(b'\x01')):
        with pytest.raises(crom.Error):
            crom.message('std_msgs/msg/String').decode(junk)
    for not_bytes in (None, 5, 'text', [1, 2, 3]):
        with pytest.raises(crom.Error):
            crom.message('std_msgs/msg/String').decode(not_bytes)


def test_classes_fields_defaults_and_constants():
    Twist = crom.message('geometry_msgs/msg/Twist')
    assert Twist is crom.message('geometry_msgs/msg/Twist'), 'one class per type'
    assert Twist.TYPE == 'geometry_msgs/msg/Twist' and Twist.TYPE_HASH.startswith('RIHS01_')
    assert Twist.__name__ == 'Twist' and Twist.__module__ == 'geometry_msgs'
    twist = Twist()
    assert (twist.linear.x, twist.angular.z) == (0.0, 0.0)
    # Nested messages are not shared between instances.
    twist.linear.x = 1.5
    assert Twist().linear.x == 0.0
    # The class of a contained type is the same one you get by name, and knows its hash.
    Vector3 = crom.message('geometry_msgs/msg/Vector3')
    assert type(twist.linear) is Vector3 and Vector3.TYPE_HASH.startswith('RIHS01_')

    # Defaults written in the definitions, and arrays of the declared length.
    assert crom.message('geometry_msgs/msg/Quaternion')().w == 1.0
    covariance = crom.message('geometry_msgs/msg/PoseWithCovariance')().covariance
    assert covariance == [0.0] * 36
    Image = crom.message('sensor_msgs/msg/Image')
    image = Image()
    assert (image.data, image.encoding, image.height, image.header.frame_id) == (b'', '', 0, '')
    assert crom.message('unique_identifier_msgs/msg/UUID')().uuid == bytes(16)
    # Constants.
    NavSatStatus = crom.message('sensor_msgs/msg/NavSatStatus')
    assert NavSatStatus.STATUS_NO_FIX == -1 and NavSatStatus.SERVICE_GPS == 1
    assert crom.message('sensor_msgs/msg/PointField').FLOAT32 == 7

    # Keyword construction, comparison and text.
    a = Twist(linear=Vector3(x=1.0, y=2.0))
    assert a.linear.y == 2.0 and a == Twist(linear=Vector3(x=1.0, y=2.0)) and a != Twist()
    assert a != 'a twist' and repr(Vector3(x=1.0)) == 'geometry_msgs/msg/Vector3(x=1.0, y=0.0, z=0.0)'
    nan = Vector3(x=math.nan)
    assert nan == Vector3(x=math.nan), 'a message equals its copy even with NaN'
    with pytest.raises(TypeError):
        hash(a)

    # A misspelled field does not pass silently.
    with pytest.raises(AttributeError, match='lineal'):
        Twist(lineal=Vector3())
    with pytest.raises(AttributeError, match='speed'):
        twist.speed = 3


def test_types_that_do_not_exist_or_cannot_be_built():
    for bad in ('', 'String', 'std_msgs/msg/NoSuchType', 'no_such_pkg/msg/String', 'a/b/c/d'):
        with pytest.raises(crom.Error) as caught:
            crom.message(bad)
        assert caught.value.status == crom.Status.TYPE, bad
    for not_text in (None, 5, b'std_msgs/msg/String'):
        with pytest.raises(crom.Error) as caught:
            crom.message(not_text)
        assert caught.value.status == crom.Status.ARGUMENT


def test_values_of_the_wrong_kind_are_refused_when_encoding():
    String = crom.message('std_msgs/msg/String')
    Image = crom.message('sensor_msgs/msg/Image')
    Time = crom.message('builtin_interfaces/msg/Time')
    Pose = crom.message('geometry_msgs/msg/PoseWithCovariance')
    Descriptor = crom.message('rcl_interfaces/msg/ParameterDescriptor')
    Bool = crom.message('std_msgs/msg/Bool')
    bad = [
        (String(data=5), 'expected a string'),
        (String(data=b'bytes'), 'expected a string'),
        (String(data='a\0b'), 'NUL'),
        (String(data='\ud800'), 'UTF-8'),
        (Time(sec=1.5), 'expected an integer'),
        (Time(sec='1'), 'expected a number'),
        (Time(sec=True), 'expected a number'),
        (Time(sec=2**31), 'does not fit in int32'),
        (Time(nanosec=-1), 'does not fit in uint32'),
        (Image(height=None), 'expected a number'),
        (Image(data='text'), 'expected bytes'),
        (Image(data=[1, 2, 300]), 'expected bytes'),
        (Image(header=String()), 'expected std_msgs/msg/Header'),
        (Pose(covariance=[0.0] * 35), 'length 35, expected 36'),
        (Pose(covariance=[0.0] * 35 + ['x']), 'expected numbers'),
        (Pose(covariance=7), 'expected a sequence'),
        (Pose(covariance='x' * 36), 'expected a sequence'),
        (Bool(data=1), 'expected a boolean'),
    ]
    for value, why in bad:
        with pytest.raises(crom.Error, match=why) as caught:
            value.encode()
        assert caught.value.status == crom.Status.MESSAGE
    # Bounds: at most one range in a ParameterDescriptor.
    Range = crom.message('rcl_interfaces/msg/FloatingPointRange')
    with pytest.raises(crom.Error, match='exceeds the bound 1'):
        Descriptor(floating_point_range=[Range(), Range()]).encode()
    assert Descriptor.decode(Descriptor(floating_point_range=[Range()]).encode()).floating_point_range == [Range()]

    # What is accepted: integers where floats go, any byte container, tuples for sequences.
    assert Pose.decode(Pose(covariance=tuple(range(36))).encode()).covariance == [float(i) for i in range(36)]
    for data in (b'\x01\x02', bytearray(b'\x01\x02'), memoryview(b'\x01\x02'), [1, 2]):
        assert Image.decode(Image(data=data).encode()).data == b'\x01\x02'
    assert String.decode(String(data='ñandú €').encode()).data == 'ñandú €'
    extremes = Time(sec=-2**31, nanosec=2**32 - 1)
    assert Time.decode(extremes.encode()) == extremes


def test_known_bytes():
    String = crom.message('std_msgs/msg/String')
    assert String(data='hi').encode() == bytes([0, 1, 0, 0, 3, 0, 0, 0, 0x68, 0x69, 0])
    assert String.decode(bytes([0, 1, 0, 0, 0, 0, 0, 0])).data == '', 'ROS also writes length 0'
    Empty = crom.message('std_msgs/msg/Empty')
    assert Empty().encode() == bytes([0, 1, 0, 0, 0]) and Empty.decode(Empty().encode()) == Empty()
    for broken, why in (
        (bytes([0, 1, 0, 0, 3, 0, 0, 0, 0x68, 0x69, 0x78]), 'terminator'),
        (bytes([0, 1, 0, 0, 2, 0, 0, 0, 0xff, 0]), 'UTF-8'),
        (bytes([0, 1, 0, 0, 0xff, 0xff, 0xff, 0x7f, 0x68]), 'truncated'),
        (bytes([0, 0, 0, 0, 1, 0, 0, 0, 0]), 'encoding'),
    ):
        with pytest.raises(crom.Error, match=why):
            String.decode(broken)
    with pytest.raises(crom.Error, match='boolean'):
        crom.message('std_msgs/msg/Bool').decode(bytes([0, 1, 0, 0, 2]))


def test_the_text_of_a_string_follows_the_cores_rule():
    # The cases the core checks on its C interface, next to the fixtures.
    path = os.path.join(os.path.dirname(fixtures_path()), 'text_cases.txt')
    String = crom.message('std_msgs/msg/String')
    checked = 0
    with open(path) as file:
        for line in file:
            if line.startswith('#') or not line.strip():
                continue
            fields = line.split()
            raw = b'' if fields[0] == '-' else bytes.fromhex(fields[0])
            message = bytes([0, 1, 0, 0]) + (len(raw) + 1).to_bytes(4, 'little') + raw + b'\0'
            if fields[1] == 'ok':
                value = String.decode(message).data
                assert len(value) == int(fields[2]) and String(data=value).encode() == message, line
            else:
                with pytest.raises(crom.Error, match='NUL' if fields[1] == 'nul' else 'UTF-8'):
                    String.decode(message)
            checked += 1
    assert checked >= 30
    # Both ways: a NUL is not sent, nor what cannot be UTF-8.
    for text, why in (('a\0b', 'NUL'), ('\udc80', 'UTF-8')):
        with pytest.raises(crom.Error, match=why):
            String(data=text).encode()


def test_a_wstring_goes_as_ros_2_puts_it():
    # The bytes of rclpy's serialize_message for example_interfaces/msg/WString (the same with
    # Zenoh and Fast DDS): the count of UTF-16 units, then each unit in four bytes.
    WString = crom.message('example_interfaces/msg/WString')
    for text, wire in (
            ('', '00 01 00 00 00 00 00 00'),
            ('a', '00 01 00 00 01 00 00 00 61 00 00 00'),
            ('ñ€', '00 01 00 00 02 00 00 00 f1 00 00 00 ac 20 00 00'),
            ('😀', '00 01 00 00 02 00 00 00 3d d8 00 00 00 de 00 00')):
        assert WString(data=text).encode() == bytes.fromhex(wire), text
        assert WString.decode(bytes.fromhex(wire)).data == text
    # Not a unit, half a pair, a NUL, not text: refused, never another exception.
    for wire in ('00 01 00 00 01 00 00 00 00 00 01 00', '00 01 00 00 01 00 00 00 3d d8 00 00',
                 '00 01 00 00 01 00 00 00 00 00 00 00', '00 01 00 00 09 00 00 00 61 00 00 00'):
        with pytest.raises(crom.Error):
            WString.decode(bytes.fromhex(wire))
    for bad in ('a\0b', '\ud83d', 5):
        with pytest.raises(crom.Error):
            WString(data=bad).encode()
    # In sequences, arrays and with defaults (test_msgs/msg/WStrings), round trip.
    WStrings = crom.message('test_msgs/msg/WStrings')
    message = WStrings()
    assert message.wstring_value_default3 == 'ハローワールド'
    message.unbounded_sequence_of_wstrings = ['x', '😀', '']
    message.array_of_wstrings = ['a', 'b', 'c']
    assert WStrings.decode(message.encode()) == message
