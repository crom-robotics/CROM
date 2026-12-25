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

"""What tf2 answers, for CROM's TF to be checked against (crom/crates/crom/tests/fixtures).

Run with ROS 2 sourced (tf2_ros, tf2_geometry_msgs, tf_transformations):

    python3 tools/tf2_fixtures.py > crom/crates/crom/tests/fixtures/tf2_parity.txt

One line per case, numbers separated by spaces. A transform is tx ty tz qx qy qz qw.
  point|vector|quaternion|pose|transform|wrench|pose_cov  <transform> <input> <expected>
  compose <a> <b> <a * b>          inverse <a> <a^-1>
  set <parent> <child> <stamp_ns> <transform>      (static: stamp_ns -1)
  stamped_point|stamped_pose <target> <frame> <stamp_ns> <input> <expected> <stamp_ns out>
  velocity <tracking> <observation> <time_ns> <averaging_ns> <linear> <angular> <stamp_ns>
"""

import math
import random

from builtin_interfaces.msg import Duration as DurationMsg
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import (Point, PointStamped, Pose, PoseStamped, PoseWithCovarianceStamped,
                               TransformStamped, Vector3Stamped)
from rclpy.duration import Duration
import tf2_geometry_msgs  # noqa: F401 (registers the conversions of Buffer.transform)
from tf2_geometry_msgs import (do_transform_point, do_transform_pose,
                               do_transform_pose_with_covariance_stamped, do_transform_vector3)
import tf2_py
import tf2_ros
import tf_transformations as tt

rng = random.Random(20261225)


def unit(q):
    n = math.sqrt(sum(v * v for v in q))
    return [v / n for v in q]


def random_transform():
    return [rng.uniform(-3, 3) for _ in range(3)] + unit([rng.gauss(0, 1) for _ in range(4)])


def stamped(t, parent='a', child='b', stamp_ns=0):
    m = TransformStamped()
    m.header.frame_id, m.child_frame_id = parent, child
    m.header.stamp = TimeMsg(sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9)
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t[:3]
    r = m.transform.rotation
    r.x, r.y, r.z, r.w = t[3:]
    return m


def matrix(t):
    m = tt.quaternion_matrix(t[3:])
    m[:3, 3] = t[:3]
    return m


def of_matrix(m):
    return list(m[:3, 3]) + list(tt.quaternion_from_matrix(m))


def pose_msg(p):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = p[:3]
    o = pose.orientation
    o.x, o.y, o.z, o.w = p[3:]
    return pose


def pose_of(pose):
    o = pose.orientation
    return [pose.position.x, pose.position.y, pose.position.z, o.x, o.y, o.z, o.w]


def vector3(t, v):
    s = Vector3Stamped()
    s.vector.x, s.vector.y, s.vector.z = v
    out = do_transform_vector3(s, stamped(t)).vector
    return [out.x, out.y, out.z]


def covariance():
    # A symmetric positive definite 6x6, row major.
    a = [[rng.uniform(-1, 1) for _ in range(6)] for _ in range(6)]
    return [sum(a[i][k] * a[j][k] for k in range(6)) + (0.5 if i == j else 0.0)
            for i in range(6) for j in range(6)]


def line(*parts):
    words = []
    for part in parts:
        if isinstance(part, (list, tuple)):
            words += [repr(float(v)) for v in part]
        else:
            words.append(str(part))
    print(' '.join(words))


def math_cases():
    transforms = [[0, 0, 0, 0, 0, 0, 1], [1, 2, 3, 0, 0, 0, 1],
                  [0.5, -0.25, 0, 0, 0, math.sin(0.6), math.cos(0.6)]]
    transforms += [random_transform() for _ in range(12)]
    for t in transforms:
        p = [rng.uniform(-5, 5) for _ in range(3)]
        point = do_transform_point(PointStamped(point=Point(x=p[0], y=p[1], z=p[2])), stamped(t)).point
        line('point', t, p, [point.x, point.y, point.z])
        v = [rng.uniform(-5, 5) for _ in range(3)]
        line('vector', t, v, vector3(t, v))
        q = unit([rng.gauss(0, 1) for _ in range(4)])
        line('quaternion', t, q, tt.quaternion_multiply(t[3:], q))
        pose = random_transform()
        line('pose', t, pose, pose_of(do_transform_pose(pose_msg(pose), stamped(t))))
        other = random_transform()
        line('transform', t, other, of_matrix(matrix(t) @ matrix(other)))
        force, torque = ([rng.uniform(-5, 5) for _ in range(3)] for _ in range(2))
        line('wrench', t, force + torque, vector3(t, force) + vector3(t, torque))
        with_cov = PoseWithCovarianceStamped()
        with_cov.pose.pose = pose_msg(random_transform())
        with_cov.pose.covariance = covariance()
        moved = do_transform_pose_with_covariance_stamped(with_cov, stamped(t)).pose
        line('pose_cov', t, pose_of(with_cov.pose.pose) + list(with_cov.pose.covariance),
             pose_of(moved.pose) + list(moved.covariance))
        line('compose', t, other, of_matrix(matrix(t) @ matrix(other)))
        line('inverse', t, of_matrix(tt.inverse_matrix(matrix(t))))


MS = 1_000_000


def buffer_cases():
    buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
    core = tf2_py.BufferCore(DurationMsg(sec=10))
    sets = []

    def put(parent, child, stamp_ns, t):
        sets.append((parent, child, stamp_ns, t))
        m = stamped(t, parent, child, max(stamp_ns, 0))
        if stamp_ns < 0:
            buffer.set_transform_static(m, 'fixtures')
            core.set_transform_static(m, 'fixtures')
        else:
            buffer.set_transform(m, 'fixtures')
            core.set_transform(m, 'fixtures')

    put('base', 'laser', -1, [0.2, 0.0, 0.3, 0, 0, math.sin(0.1), math.cos(0.1)])
    for i in range(21):
        stamp = 1000 * MS + i * 50 * MS
        s = (stamp - 1000 * MS) / 1e9
        # odom: drifts in the map without turning.
        put('map', 'odom', stamp, [0.1 * s, -0.05 * s, 0.0, 0, 0, 0, 1])
        # base: drives without turning, along x and a little up.
        put('odom', 'base', stamp, [1.0 * s, 0.3 * s, 0.01 * s, 0, 0, 0, 1])
        # spinner: turns on itself about z at the origin of odom.
        put('odom', 'spinner', stamp, [0.0, 0.0, 0.0, 0, 0, math.sin(0.4 * s), math.cos(0.4 * s)])
        # turner: drives and turns (for lookups between transforms).
        yaw, pitch = 0.8 * s, 0.3 * s
        put('odom', 'turner', stamp, [2.0 * s, math.sin(s), 0.1, *tt.quaternion_from_euler(0.1, pitch, yaw)])
    for parent, child, stamp, t in sets:
        line('set', parent, child, stamp, t)

    lookups = [('map', 'laser', 1234 * MS), ('map', 'turner', 1333 * MS), ('laser', 'turner', 1001 * MS),
               ('turner', 'map', 1999 * MS), ('map', 'turner', 0), ('odom', 'laser', 1500 * MS)]
    for target, frame, stamp in lookups:
        p = [rng.uniform(-2, 2) for _ in range(3)]
        msg = PointStamped(point=Point(x=p[0], y=p[1], z=p[2]))
        msg.header.frame_id, msg.header.stamp = frame, TimeMsg(sec=stamp // 10**9, nanosec=stamp % 10**9)
        out = buffer.transform(msg, target)
        out_ns = out.header.stamp.sec * 10**9 + out.header.stamp.nanosec
        line('stamped_point', target, frame, stamp, p, [out.point.x, out.point.y, out.point.z], out_ns)
        pose = random_transform()
        msg = PoseStamped(pose=pose_msg(pose))
        msg.header.frame_id, msg.header.stamp = frame, TimeMsg(sec=stamp // 10**9, nanosec=stamp % 10**9)
        out = buffer.transform(msg, target)
        out_ns = out.header.stamp.sec * 10**9 + out.header.stamp.nanosec
        line('stamped_pose', target, frame, stamp, pose, pose_of(out.pose), out_ns)

    # Velocities where tf2's formula and its documentation agree: frames that do not turn,
    # and a turn about z at the origin.
    queries = [('base', 'odom', 1500 * MS, 100 * MS), ('base', 'odom', 1975 * MS, 200 * MS),
               ('base', 'map', 1250 * MS, 50 * MS), ('odom', 'map', 1600 * MS, 300 * MS),
               ('spinner', 'odom', 1400 * MS, 100 * MS), ('spinner', 'odom', 2000 * MS, 100 * MS),
               ('laser', 'base', 1500 * MS, 100 * MS)]
    for tracking, observation, time, averaging in queries:
        t = TimeMsg(sec=time // 10**9, nanosec=time % 10**9)
        d = DurationMsg(sec=averaging // 10**9, nanosec=averaging % 10**9)
        (lin, ang) = core.lookupVelocityCore(tracking, observation, t, d)
        # The stamp: the middle of tf2's window, which ends at the latest transform (2 s here) at
        # most; -1 between frames that never move, whose stamp tf2 makes of a latest instant 0.
        stamp = -1
        if (tracking, observation) != ('laser', 'base'):
            end = min(time + averaging // 2, 2000 * MS)
            stamp = max(10_000 + averaging, end) - averaging + averaging // 2
        line('velocity', tracking, observation, time, averaging, list(lin), list(ang), stamp)


if __name__ == '__main__':
    print('# Generated by tools/tf2_fixtures.py from tf2_geometry_msgs, tf_transformations and tf2 (ROS 2 '
          'Rolling). Do not edit.')
    math_cases()
    buffer_cases()
