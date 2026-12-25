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

"""A value is accepted whole, or not at all (D-166): the probes of the audit, through Python."""

import ctypes
import itertools
import os
import shutil
import subprocess
import threading
import time

import crom
from crom import _lib
import pytest

String = crom.message('std_msgs/msg/String')
Bool = crom.message('std_msgs/msg/Bool')
_counter = itertools.count()
os.environ.setdefault('CROM_AUTOSTART', '0')
# Not a Bool: the core takes it (a CDR header), the decoder does not.
GARBAGE = bytes([0, 1, 0, 0, 7])


class Domain:
    """A private domain directory per test, removed at the end; the environment points at it."""

    def __init__(self):
        self.dir = f'/dev/shm/crom-py-accepted-{os.getpid()}-{next(_counter)}'
        shutil.rmtree(self.dir, ignore_errors=True)
        self.saved = {k: os.environ.get(k) for k in ('CROM_SHM_DIR', 'ROS_DOMAIN_ID')}
        os.environ['CROM_SHM_DIR'], os.environ['ROS_DOMAIN_ID'] = self.dir, '8'

    def component(self, name):
        return crom.Component(name, domain_id=8, shm_dir=self.dir)

    def close(self):
        for key, value in self.saved.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
        shutil.rmtree(self.dir, ignore_errors=True)


@pytest.fixture
def domain():
    d = Domain()
    yield d
    d.close()


def raw_set(out, data):
    """Publishes bytes as they are, as a faulty program in any language could."""
    _lib.check(_lib.lib.crom_out_set(out._get(), data, len(data), ctypes.byref(ctypes.c_uint64())))


def refuses(f):
    with pytest.raises(crom.Error):
        f()


def test_a_stale_value_never_comes_back(domain):
    # I19: true, expired, then a sample that cannot be decoded: still none.
    c = domain.component('node')
    reader = c.connect_in(Bool, '/cmd')
    out = c.connect_out(Bool, '/cmd', crom.Options(valid_for=0.1))
    out.set(Bool(data=True))
    assert reader.get().data is True
    first = reader.info
    time.sleep(0.16)
    assert reader.get() is None
    raw_set(out, GARBAGE)
    refuses(reader.get)
    assert reader.get() is None
    assert reader.info == first
    # Counted by the core, which keeps the state of the input (D-166).
    assert (reader.refused, reader.invalid_times) == (1, 0)


def test_a_value_keeps_its_own_expiry_when_another_writer_sends_garbage(domain):
    c = domain.component('node')
    reader = c.connect_in(Bool, '/cmd')
    out = c.connect_out(Bool, '/cmd', crom.Options(valid_for=0.1))
    other = domain.component('other').connect_out(Bool, '/cmd')
    out.set(Bool(data=True))
    assert reader.get().data is True
    raw_set(other, GARBAGE)
    refuses(reader.get)
    assert reader.get().data is True
    time.sleep(0.16)
    assert reader.get() is None


def test_ten_bad_samples_then_a_good_one(domain):
    c = domain.component('node')
    reader = c.connect_in(Bool, '/s')
    out = c.connect_out(Bool, '/s')
    out.set(Bool(data=False))
    assert reader.get().data is False
    for _ in range(10):
        raw_set(out, GARBAGE)
        refuses(reader.get)
        assert reader.info.seq == 1
    out.set(Bool(data=True))
    assert reader.get().data is True
    assert reader.info.seq == 12 and reader.age() < 1.0
    # get_fresh judges the value accepted, not the one refused.
    time.sleep(0.2)
    raw_set(out, GARBAGE)
    refuses(lambda: reader.get_fresh(0.1))
    assert reader.get_fresh(0.1) is None and reader.info.seq == 12


def test_take_drain_and_remap_leave_get_with_what_was_accepted(domain):
    # I18 through Python: what drain accepted is what get gives, and a remap forgets it.
    c = domain.component('node')
    out = c.connect_out(String, '/cmd', crom.Options(history=4))
    reader = c.connect_in(String, '/cmd')
    out.set(String(data='A'))
    assert reader.get().data == 'A'
    out.set(String(data='B'))
    out.set(String(data='C'))
    # A drain brings every message of the history once, also what get read.
    assert [(m.data, i.seq) for m, i in reader.drain()] == [('A', 1), ('B', 2), ('C', 3)]
    assert reader.get().data == 'C' and reader.info.seq == 3
    reader.remap('/empty')
    assert reader.get() is None and reader.info is None and reader.topic == '/empty'
    # A drain with a sample that cannot be decoded keeps the last good one.
    garbled = c.connect_out(Bool, '/b', crom.Options(history=4))
    bools = c.connect_in(Bool, '/b')
    garbled.set(Bool(data=True))
    raw_set(garbled, GARBAGE)
    seen = []
    refuses(lambda: bools.drain(lambda m, i: seen.append(i.seq)))
    assert seen == [1] and bools.get().data is True and bools.info.seq == 1


def test_a_remap_from_outside_forgets_what_the_old_topic_gave(domain):
    talker = domain.component('talker').connect_out(String, '/chatter')
    reader = domain.component('listener').connect_in(String, '/chatter')
    talker.set(String(data='A'))
    assert reader.get().data == 'A'
    stop, lock = threading.Event(), threading.Lock()

    def loop():
        while not stop.is_set():
            with lock:
                reader.get()
            time.sleep(0.001)

    thread = threading.Thread(target=loop)
    thread.start()
    try:
        crom.remote.remap('/listener', {'/chatter': '/empty'})
    finally:
        stop.set()
        thread.join()
    assert reader.topic == '/empty'
    assert reader.get() is None and reader.info is None and reader.age() is None


def test_a_clock_that_starts_again_forgets_freshness(domain):
    c = domain.component('node')
    out = c.connect_out(String, '/g')
    reader = c.connect_in(String, '/g')
    out.set(String(data='before'))
    assert reader.get_fresh(100.0).data == 'before'
    crom.clock.restart()
    assert reader.get_fresh(100.0) is None and reader.age() is None
    assert reader.get().data == 'before', 'kept, as a value'
    out.set(String(data='after'))
    assert reader.get_fresh(100.0).data == 'after'


def test_a_stamp_from_the_future_has_no_age(domain):
    os.environ['CROM_FAULTS'] = '1'
    try:
        c = domain.component('node')
        out = c.connect_out(String, '/f')
        reader = c.connect_in(String, '/f')
        subprocess.run(['crom', 'fault', '/f', 'stamp', '+10s'], check=True, timeout=30,
                       stdout=subprocess.DEVNULL)
        out.set(String(data='future'))
        assert reader.get_fresh(1.0) is None and reader.age() is None
        assert reader.get().data == 'future'
        assert reader.invalid_times == 1
    finally:
        os.environ.pop('CROM_FAULTS', None)


def test_a_duration_that_would_round_to_nothing_is_refused(domain):
    # I20: the core converts every duration, the same in every language.
    c = domain.component('node')
    for bad in (1e-10, 4e-10, -1.0, float('nan'), float('inf')):
        refuses(lambda bad=bad: c.connect_out(String, '/tiny', crom.Options(valid_for=bad)))
    reader = c.connect_in(String, '/tiny')
    # The contract is the core's: what it rounded to, never a copy kept here.
    assert reader.max_age is None
    reader.max_age = 0.25
    assert reader.max_age == 0.25
    reader.max_age = 5e-10
    assert reader.max_age == 1e-9
    reader.max_age = None
    assert reader.max_age is None
    for bad in (1e-10, -0.5, float('inf')):
        with pytest.raises(crom.Error):
            reader.max_age = bad
        refuses(lambda bad=bad: reader.get_fresh(bad))
    assert crom.Options(valid_for=5e-10)._valid_for_ns() == 1
