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

"""TF in Python against what tf2 answers (crom/crates/crom/tests/fixtures/tf2_parity.txt)."""

import itertools
import os
import pathlib
import shutil
import threading
import time

import crom
import pytest



def _fixtures_path():
    # Where the build says they are; otherwise, in the crom package of the environment.
    candidates = [os.environ.get('CROM_TF2_FIXTURES', '')]
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        candidates.append(os.path.join(prefix, 'share', 'crom', 'test', 'tf2_parity.txt'))
    for path in candidates:
        if path and os.path.isfile(path):
            return path
    raise AssertionError(f'tf2_parity.txt not found; looked in {candidates}')


FIXTURES = pathlib.Path(_fixtures_path()).read_text().splitlines()
_counter = itertools.count()
os.environ.setdefault('CROM_AUTOSTART', '0')
MS = 1_000_000


def msg(name, **values):
    return crom.message(f'geometry_msgs/msg/{name}')(**values)


@pytest.fixture
def domain_dir():
    d = f'/dev/shm/crom-py-tfp-{os.getpid()}-{next(_counter)}'
    shutil.rmtree(d, ignore_errors=True)
    yield d
    shutil.rmtree(d, ignore_errors=True)


def cases(kind):
    for line in FIXTURES:
        words = line.split(' ')
        if words[0] == kind:
            values = [float(w) for w in words[1:]]
            yield crom.Transform(values[:3], values[3:7]), values[7:]


def close(got, want, what=''):
    assert len(got) == len(want), what
    for g, w in zip(got, want):
        assert abs(g - w) <= 1e-9 * max(abs(w), 1.0), f'{what}: {got} != {want}'


def close_rotation(got, want, what=''):
    # A rotation is the same as its opposite quaternion.
    sign = 1.0 if abs(got[3] - want[3]) < 1e-6 else -1.0
    close([v * sign for v in got], want, what)


def xyz(v):
    return (v.x, v.y, v.z)


def pose_of(p):
    return (p.position.x, p.position.y, p.position.z,
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)


def pose_msg(v):
    return msg('Pose', position=msg('Point', x=v[0], y=v[1], z=v[2]),
               orientation=msg('Quaternion', x=v[3], y=v[4], z=v[5], w=v[6]))


def test_every_kind_of_message_moves_as_tf2_moves_it():
    seen = 0
    for t, v in cases('point'):
        close(xyz(t * msg('Point', x=v[0], y=v[1], z=v[2])), v[3:], 'point')
        close(t * tuple(v[:3]), v[3:], 'a point as numbers')
        seen += 1
    for t, v in cases('vector'):
        close(xyz(t * msg('Vector3', x=v[0], y=v[1], z=v[2])), v[3:], 'vector')
        close(t.rotate(v[:3]), v[3:], 'rotate')
        seen += 1
    for t, v in cases('quaternion'):
        q = t * msg('Quaternion', x=v[0], y=v[1], z=v[2], w=v[3])
        close((q.x, q.y, q.z, q.w), v[4:], 'quaternion')
        seen += 1
    for t, v in cases('pose'):
        got = pose_of(t * pose_msg(v))
        close(got[:3], v[7:10], 'pose')
        close_rotation(got[3:], v[10:], 'pose')
        seen += 1
    for kind in ('transform', 'compose'):
        for t, v in cases(kind):
            other = crom.Transform(v[:3], v[3:7])
            got = t * other
            close(got.translation, v[7:10], kind)
            close_rotation(got.rotation, v[10:], kind)
            m = t * msg('Transform', translation=msg('Vector3', x=v[0], y=v[1], z=v[2]),
                        rotation=msg('Quaternion', x=v[3], y=v[4], z=v[5], w=v[6]))
            close(xyz(m.translation), v[7:10], kind)
            seen += 1
    for t, v in cases('inverse'):
        close(t.inverse().translation, v[:3], 'inverse')
        close_rotation(t.inverse().rotation, v[3:], 'inverse')
        seen += 1
    for t, v in cases('wrench'):
        w = t * msg('Wrench', force=msg('Vector3', x=v[0], y=v[1], z=v[2]),
                    torque=msg('Vector3', x=v[3], y=v[4], z=v[5]))
        close(xyz(w.force) + xyz(w.torque), v[6:], 'wrench')
        seen += 1
    for t, v in cases('pose_cov'):
        given = msg('PoseWithCovariance', pose=pose_msg(v), covariance=v[7:43])
        got = t * given
        close(pose_of(got.pose)[:3], v[43:46], 'pose_cov')
        close_rotation(pose_of(got.pose)[3:], v[46:50], 'pose_cov')
        close(list(got.covariance), v[50:], 'covariance')
        assert list(given.covariance) == pytest.approx(v[7:43]), 'the original is left alone'
        seen += 1
    assert seen == 15 * 9


def test_messages_of_rclpy_move_too():
    geometry = pytest.importorskip('geometry_msgs.msg')
    t = crom.Transform.from_xy_yaw(1.0, 2.0, 1.5707963267948966)
    moved = t * geometry.Point(x=1.0, y=0.0, z=0.5)
    assert isinstance(moved, geometry.Point)
    close(xyz(moved), (1.0, 3.0, 0.5))


def test_what_is_not_moved_says_so():
    t = crom.Transform()
    with pytest.raises(crom.Error, match='tf.transform'):
        t * msg('PointStamped')
    with pytest.raises(crom.Error, match='is not moved'):
        t * msg('Twist')
    with pytest.raises(TypeError):
        t * 'a point'
    with pytest.raises(crom.Error):
        t.rotate((1, 2))


def told(domain_dir):
    tf = crom.Component(f'asker{next(_counter)}', '/', domain_id=8, shm_dir=domain_dir).tf()
    for line in FIXTURES:
        w = line.split(' ')
        if w[0] == 'set':
            stamp, values = int(w[3]), [float(x) for x in w[4:]]
            t = crom.Transform(values[:3], values[3:])
            assert tf.set_static(w[1], w[2], t) if stamp < 0 else tf.set(w[1], w[2], crom.Time(stamp), t)
    return tf


def test_stamped_messages_move_by_the_transform_at_their_header(domain_dir):
    tf = told(domain_dir)
    seen = 0
    for line in FIXTURES:
        w = line.split(' ')
        if not w[0].startswith('stamped_'):
            continue
        target, frame, stamp = w[1], w[2], crom.Time(int(w[3]))
        v, out_stamp = [float(x) for x in w[4:-1]], int(w[-1])
        header = crom.message('std_msgs/msg/Header')(frame_id=frame, stamp=stamp.to_msg())
        if w[0] == 'stamped_point':
            got = tf.transform(msg('PointStamped', header=header, point=msg('Point', x=v[0], y=v[1], z=v[2])), target)
            close(xyz(got.point), v[3:], line)
        else:
            got = tf.transform(msg('PoseStamped', header=header, pose=pose_msg(v)), target)
            close(pose_of(got.pose)[:3], v[7:10], line)
            close_rotation(pose_of(got.pose)[3:], v[10:], line)
        assert (got.header.frame_id, crom.Time.from_msg(got.header.stamp).nanoseconds) == (target, out_stamp)
        assert header.frame_id == frame, 'the original is left alone'
        seen += 1
    assert seen == 12
    # Every stamped type; and what is not known is None, with why.
    header = crom.message('std_msgs/msg/Header')(frame_id='base', stamp=crom.Time(1500 * MS).to_msg())
    for kind in ('Vector3Stamped', 'QuaternionStamped', 'TransformStamped', 'WrenchStamped',
                 'PoseWithCovarianceStamped'):
        got = tf.transform(msg(kind, header=header), 'odom')
        assert got.header.frame_id == 'odom', kind
    child = tf.transform(msg('TransformStamped', header=header, child_frame_id='tool'), 'map')
    assert child.child_frame_id == 'tool' and child.transform.translation.x == pytest.approx(0.55)
    lost = msg('PointStamped', header=crom.message('std_msgs/msg/Header')(frame_id='nowhere'))
    assert tf.transform(lost, 'map') is None and 'nowhere' in tf.why
    with pytest.raises(crom.Error, match='stamped'):
        tf.transform(msg('Point'), 'map')


def test_velocities_are_those_of_tf2(domain_dir):
    tf = told(domain_dir)
    seen = 0
    for line in FIXTURES:
        w = line.split(' ')
        if w[0] != 'velocity':
            continue
        got = tf.lookup_velocity(w[1], w[2], crom.Time(int(w[3])), int(w[4]) / 1e9)
        want = [float(x) for x in w[5:11]]
        assert list(got.linear) + list(got.angular) == pytest.approx(want, abs=1e-7), line
        assert int(w[11]) < 0 or got.stamp.nanoseconds == int(w[11]), line
        seen += 1
    assert seen == 7
    # Of a point of the frame, in another frame; zero is the latest; what cannot be told.
    v = tf.lookup_velocity('spinner', 'odom', crom.Time(1100 * MS), 0.1, reference='map', point=(1, 0, 0),
                           point_frame='spinner')
    assert v.angular[2] == pytest.approx(0.8) and v.linear[1] == pytest.approx(0.8 * 0.9968017063026194)
    assert tf.lookup_velocity('base', 'odom', crom.Time(0), 0.1).stamp.nanoseconds == 1950 * MS
    assert tf.lookup_velocity('base', 'nowhere', crom.Time(1500 * MS), 0.1) is None and 'nowhere' in tf.why
    with pytest.raises(crom.Error):
        tf.lookup_velocity('base', 'odom', crom.Time(1500 * MS), 0.0)


def test_each_activity_sees_the_transforms_its_cycle_took(domain_dir):
    # Two activities share the buffer of their component (8.25, case 16): what the fast one takes
    # in, the slow one sees only when its next cycle begins.
    teller = crom.Component('teller', '/', domain_id=8, shm_dir=domain_dir).tf_broadcaster()
    planner = crom.Component('planner', '/', domain_id=8, shm_dir=domain_dir)
    tf = planner.tf()
    t0 = 1_000_000_000_000
    teller.send('odom', 'base', crom.Time(t0), crom.Transform())
    fast_steps, seen = [0], []
    lock = threading.Lock()

    def fast(cycle):
        with lock:
            fast_steps[0] += 1
        teller.send('odom', 'base', crom.Time(t0 + cycle.number * MS), crom.Transform())

    def latest():
        found = tf.latest('odom', 'base')
        return found.stamp.nanoseconds if found else 0

    def slow(cycle):
        before, start = latest(), fast_steps[0]
        give_up = time.monotonic() + 5
        while fast_steps[0] < start + 3 and time.monotonic() < give_up:
            time.sleep(0.001)
        seen.append((before, latest(), fast_steps[0] - start))
        if cycle.number >= 3:
            cycle.stop()

    planner.activity('fast', fast, period=0.001)
    planner.activity('slow', slow, period=0.005)
    crom.run(planner)
    assert len(seen) >= 3, seen
    for before, after, fast_cycles in seen:
        assert fast_cycles >= 3 and before == after, seen
    assert all(b[0] > a[0] for a, b in zip(seen, seen[1:])), seen

