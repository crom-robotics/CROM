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

"""A loss is never silent (D-171), and the core checks what a binding decodes in a cycle with a
freshness contract (D-166), through Python."""

import ctypes
import itertools
import os
import shutil

import crom
from crom import _lib
import pytest

String = crom.message('std_msgs/msg/String')
AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')
_counter = itertools.count()
os.environ.setdefault('CROM_AUTOSTART', '0')
# A CDR header and nothing of a string after it.
GARBAGE = bytes([0, 1, 0, 0])


class Domain:
    """A private domain directory per test, removed at the end; the environment points at it."""

    def __init__(self):
        self.dir = f'/dev/shm/crom-py-losses-{os.getpid()}-{next(_counter)}'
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


def test_a_drain_says_what_its_writer_lost_and_the_input_counts_it(domain):
    c = domain.component('node')
    out = c.connect_out(String, '/events', crom.Options(history=4, capacity=32, fixed=True))
    reader = c.connect_in(String, '/events')
    out.set(String(data='m1'))
    assert [(v.data, i.lost) for v, i in reader.drain()] == [('m1', 0)]
    for n in range(2, 32):
        out.set(String(data=f'm{n}'))
    got = reader.drain()
    lost = got[0][1].lost
    assert lost > 0, 'the history keeps about four'
    assert got[0][1].seq == 2 + lost
    assert all(i.lost == 0 for _, i in got[1:])
    assert len(got) + lost == 30
    assert reader.lost == lost
    out.set(String(data='m32'))
    assert [i.lost for _, i in reader.drain()] == [0]
    assert reader.lost == lost


def test_a_client_that_calls_faster_than_its_server_takes_is_told(domain):
    node = domain.component('node')
    server = node.serve(AddTwoInts, '/add')
    client = node.client(AddTwoInts, '/add', crom.Options(history=4))
    assert server.serve(lambda r: AddTwoInts.Response(sum=r.a + r.b)) == 0
    assert client.server_ready()
    for n in range(1, 41):
        client.call(AddTwoInts.Request(a=n, b=0))
    served = server.serve(lambda r: AddTwoInts.Response(sum=r.a + r.b))
    assert server.lost > 0 and served + server.lost == 40
    with pytest.raises(crom.Error) as e:
        client.take()
    assert e.value.status == crom.Status.LOST
    assert 'lost by the server' in str(e.value)
    kept = []
    while (answer := client.take()) is not None:
        assert answer[1].sum == answer[0]
        kept.append(answer[0])
    assert kept == list(range(server.lost + 1, 41))
    assert client.lost == server.lost


def test_a_cycle_with_a_freshness_contract_does_not_run_on_what_cannot_be_decoded(domain):
    # The core checks the sample against its type before the cycle accepts it (D-166).
    c = domain.component('node')
    out = c.connect_out(String, '/s')
    reader = c.connect_in(String, '/s')
    reader.max_age = 0.05
    raw_set(out, GARBAGE)
    report = c.run(lambda cycle: None, period=0.001, inputs=[reader], max_cycles=2, handle_signals=False)
    assert (report.steps, report.held) == (0, 2)
    assert reader.refused == 1
    out.set(String(data='good'))
    seen = []
    c.run(lambda cycle: seen.append(reader.get().data), period=0.001, inputs=[reader], max_cycles=1,
          handle_signals=False)
    assert seen == ['good']
