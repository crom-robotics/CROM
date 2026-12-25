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

"""A real-time input of a writer that grows (D-177), through Python: the busy reads of an
input, the wait_free option of an input, and a TF broadcaster that takes options."""

import ctypes
import itertools
import os
import shutil

import crom
from crom import _lib
import pytest

String = crom.message('std_msgs/msg/String')
_counter = itertools.count()
os.environ.setdefault('CROM_AUTOSTART', '0')
T0 = crom.Time(1_000_000_000_000)


class Domain:
    """A private domain directory per test, removed at the end."""

    def __init__(self):
        self.dir = f'/dev/shm/crom-py-bounded-{os.getpid()}-{next(_counter)}'
        shutil.rmtree(self.dir, ignore_errors=True)

    def component(self, name):
        return crom.Component(name, domain_id=8, shm_dir=self.dir)


@pytest.fixture
def domain():
    d = Domain()
    yield d
    shutil.rmtree(d.dir, ignore_errors=True)


def test_an_input_says_its_busy_reads_and_takes_wait_free(domain):
    c = domain.component('node')
    out = c.connect_out(String, '/grows')
    out.set(String(data='hello'))
    assert crom.Options().wait_free is False
    strict = c.connect_in(String, '/grows', crom.Options(wait_free=True))
    plain = c.connect_in(String, '/grows')
    assert strict.get().data == 'hello' and plain.get().data == 'hello'
    # Outside a real-time cycle a read is never busy.
    assert (strict.busy, plain.busy) == (0, 0)
    generic = c.connect_in_generic('/grows', 'std_msgs/msg/String', crom.Options(wait_free=True))
    assert generic.busy == 0
    # The option reaches the library at its place in the struct (ABI 1.14).
    given = crom.Options(wait_free=True)._to_c()
    assert given.wait_free is True and given.size == ctypes.sizeof(_lib.COptions)


def test_a_tf_broadcaster_takes_options(domain):
    fixed = domain.component('robot').tf_broadcaster(crom.Options(capacity=2048, fixed=True))
    tf = domain.component('asker').tf()
    fixed.send('odom', 'base', T0, crom.Transform.from_xy_yaw(1.0, 0.0, 0.0))
    fixed.send_static('base', 'laser', crom.Transform.from_translation(0.5, 0, 0))
    tf.update()
    found = tf.at('odom', 'laser', T0)
    assert found.transform.translation == pytest.approx((1.5, 0.0, 0.0))
    # Fixed: a message larger than its capacity is an error, not a slot that grows.
    with pytest.raises(crom.Error):
        for i in range(200):
            fixed.send_static('base', f'a_frame_with_a_long_name_{i}', crom.Transform.from_translation(0, 0, 0))
    # Without options, as before; options of another kind are refused.
    domain.component('other').tf_broadcaster().send('map', 'odom', T0, crom.Transform.from_xy_yaw(0, 0, 0))
    with pytest.raises(crom.Error):
        domain.component('wrong').tf_broadcaster({'fixed': True})
