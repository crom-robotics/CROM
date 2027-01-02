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

"""The Python API: components that read and write topics through shared memory."""

import atexit
import inspect
import itertools
import os
import shutil
import sys
import threading
import time
import weakref

import crom
import pytest

String = crom.message('std_msgs/msg/String')
Image = crom.message('sensor_msgs/msg/Image')
_counter = itertools.count()
# A component of a domain of the environment starts its daemon, which would outlive the
# tests and make their directories again: these tests start it themselves where they need it.
os.environ.setdefault('CROM_AUTOSTART', '0')


class Domain:
    """A private domain directory per test, removed at the end."""

    def __init__(self):
        self.dir = f'/dev/shm/crom-py-test-{os.getpid()}-{next(_counter)}'
        shutil.rmtree(self.dir, ignore_errors=True)

    def component(self, name, namespace='/'):
        return crom.Component(name, namespace, domain_id=8, shm_dir=self.dir)

    def slots(self):
        if not os.path.isdir(self.dir):
            return 0
        # Every component has its /rosout (D-179): what is counted is what the test made.
        return sum(1 for name in os.listdir(self.dir) if name.endswith('.data') and not name.startswith('%2Frosout'))


@pytest.fixture
def domain():
    d = Domain()
    yield d
    shutil.rmtree(d.dir, ignore_errors=True)


# The component of the process is made once per process (D-124): every test that uses it
# works in this domain, which lasts as long as the tests.
_PROCESS_DOMAIN = Domain()
atexit.register(shutil.rmtree, _PROCESS_DOMAIN.dir, True)


def status_of(function, *arguments, **keywords):
    with pytest.raises(crom.Error) as caught:
        function(*arguments, **keywords)
    assert str(caught.value)
    return caught.value.status


def test_set_then_get(domain):
    component = domain.component('node')
    out = component.connect_out(String, '/chatter')
    reader = component.connect_in('std_msgs/msg/String', 'chatter')
    # A string has no largest size: a small start, which grows.
    assert (out.topic, reader.topic, out.capacity) == ('/chatter', '/chatter', 4096)
    # Its one reader, from the moment it connects.
    assert out.readers == 1
    assert component.connect_out(String, '/nobody').readers == 0
    # Nothing to read before anyone writes.
    assert reader.get() is None and not reader.updated() and reader.info is None
    assert reader.age() is None
    assert reader.has_writer

    assert out.set(String(data='hello')) == 1
    assert reader.updated()
    assert reader.get().data == 'hello'
    assert not reader.updated()
    assert reader.info.seq == 1 and reader.age() < 10
    assert reader.get().data == 'hello', 'without news, the same value again'
    assert out.set(String(data='ñandú €')) == 2
    assert reader.get().data == 'ñandú €' and reader.info.seq == 2


def test_only_what_is_signed_is_read(domain):
    # Integrity (D-110): what a writer that adds a check publishes is read; what one that does not
    # publishes, refused as if it had not come.
    component = domain.component('node')
    reader = component.connect_in(String, '/cmd', crom.Options(integrity=True))
    plain = component.connect_out(String, '/cmd')
    plain.set(String(data='without a check'))
    assert reader.get() is None, 'a message without a check is refused'
    checked = component.connect_out(String, '/cmd', crom.Options(integrity=True))
    checked.set(String(data='checked'))
    assert reader.get().data == 'checked'


def test_a_message_is_good_for_what_its_writer_says(domain):
    # Aud-8: past what its writer said, a message is as none, whatever its reader asks.
    component = domain.component('node')
    out = component.connect_out(String, '/cmd', crom.Options(valid_for=0.04))
    reader = component.connect_in(String, '/cmd')
    out.set(String(data='go'))
    assert reader.get().data == 'go'
    time.sleep(0.07)
    assert reader.get() is None, 'past its 40 ms'
    out.set(String(data='again'))
    assert reader.get().data == 'again'
    for bad in (-1, 'soon', True, float('nan'), 1e12):
        with pytest.raises(crom.Error):
            component.connect_out(String, '/bad', crom.Options(valid_for=bad))


def test_values_outlive_their_writer_and_freshness_tells(domain):
    component = domain.component('node')
    reader = component.connect_in(String, '/t')
    out = component.connect_out(String, '/t')
    assert not reader.updated()
    out.set(String(data='last words'))
    assert reader.get().data == 'last words' and reader.writers == 1
    out.close()
    assert not reader.updated() and not reader.has_writer
    assert reader.get().data == 'last words'
    assert reader.get_fresh(3600).data == 'last words'
    time.sleep(0.002)
    assert reader.get_fresh(1e-9) is None
    assert domain.slots() == 0


def test_several_writers_and_drain(domain):
    component = domain.component('node')
    reader = component.connect_in(String, '/tf')
    assert reader.drain() == []
    outs = [component.connect_out(String, '/tf') for _ in range(3)]
    outs[1].set(String(data='b1'))
    outs[0].set(String(data='a1'))
    outs[1].set(String(data='b2'))
    outs[2].set(String(data='c1'))
    taken = reader.drain()
    assert [m.data for m, _ in taken] == ['a1', 'b2', 'c1'], 'one per writer, oldest first'
    assert len({info.writer for _, info in taken}) == 3
    assert reader.writers == 3 and not reader.updated()
    assert reader.get().data == 'c1'
    # get() is the value published last, whoever wrote it.
    outs[2].set(String(data='c2'))
    outs[0].set(String(data='a2'))
    assert reader.get().data == 'a2'
    # get() and drain() are two readings: what get() read, a drain still brings, once.
    assert [m.data for m, _ in reader.drain()] == ['c2', 'a2'] and reader.drain() == []
    # With a callback, it returns how many there were.
    outs[1].set(String(data='b3'))
    seen = []
    assert reader.drain(lambda message, info: seen.append((message.data, info.seq))) == 1
    assert seen == [('b3', 3)]


def test_an_exception_in_drain_is_raised_after_the_rest_is_delivered(domain):
    component = domain.component('node')
    reader = component.connect_in(String, '/t')
    outs = [component.connect_out(String, '/t') for _ in range(3)]
    for out, text in zip(outs, ('one', 'boom', 'three')):
        out.set(String(data=text))
    seen = []

    def receive(message, _info):
        if message.data == 'boom':
            raise KeyError('the user\'s own exception')
        seen.append(message.data)

    with pytest.raises(KeyError):
        reader.drain(receive)
    assert seen == ['one', 'three']
    assert reader.drain() == [], 'everything counts as taken'
    outs[0].set(String(data='after'))
    assert reader.get().data == 'after'


def test_waiting(domain):
    component = domain.component('node')
    reader = component.connect_in(String, '/t')
    start = time.monotonic()
    assert not reader.wait(0.06)
    assert time.monotonic() - start >= 0.05
    assert not reader.wait(0)
    # A negative wait is a mistake (D-118), not "do not wait".
    with pytest.raises(crom.Error) as caught:
        reader.wait(-5)
    assert caught.value.status == crom.Status.ARGUMENT
    # Longer than one slice of the wait: still on time.
    start = time.monotonic()
    assert not reader.wait(0.25)
    assert 0.2 <= time.monotonic() - start < 2.0

    # A writer that appears and publishes while we wait wakes us.
    def writer():
        other = domain.component('writer')
        time.sleep(0.05)
        out = other.connect_out(String, '/t')
        out.set(String(data='woken'))
        time.sleep(0.3)

    thread = threading.Thread(target=writer)
    start = time.monotonic()
    thread.start()
    assert reader.wait(20)
    assert time.monotonic() - start < 5
    assert reader.get().data == 'woken'
    thread.join()
    for bad in ('1', None, float('nan'), True):
        assert status_of(reader.wait, bad) == crom.Status.ARGUMENT


def test_remapping_while_running(domain):
    component = domain.component('driver', '/robot')
    out = component.connect_out(String, 'cmd')
    reader = component.connect_in(String, '/other')
    assert out.topic == '/robot/cmd'
    out.set(String(data='one'))
    assert not reader.remap_when_ready('/nothing', 0.02) and reader.topic == '/other'
    assert reader.remap_when_ready('/robot/cmd', 5) and reader.topic == '/robot/cmd'
    assert reader.get().data == 'one'

    out.remap('/moved')
    assert out.topic == '/moved' and out.set(String(data='two')) == 1
    assert reader.get().data == 'one'
    reader.remap('/moved')
    assert reader.get().data == 'two'
    reader.remap('/empty')
    assert reader.get() is None and reader.info is None
    assert status_of(out.remap, 'bad name') == crom.Status.NAME
    assert status_of(reader.remap, 'a//b') == crom.Status.NAME
    assert status_of(reader.remap, 5) == crom.Status.ARGUMENT
    assert (out.topic, reader.topic) == ('/moved', '/empty')


def test_failures_are_exceptions_with_their_kind(domain):
    component = domain.component('node')
    assert status_of(domain.component, 'bad name') == crom.Status.NAME
    assert status_of(domain.component, 'node', 'no_slash') == crom.Status.NAME
    assert status_of(crom.Component, 'node', domain_id=999, shm_dir='/dev/shm/x') == crom.Status.DOMAIN
    assert status_of(crom.Component, 'node', domain_id=-1) == crom.Status.DOMAIN
    assert status_of(crom.Component, 'node', domain_id=1, shm_dir='relative') == crom.Status.DOMAIN
    assert status_of(crom.Component, 'node', shm_dir='/dev/shm/x') == crom.Status.ARGUMENT
    assert status_of(crom.Component, 5) == crom.Status.ARGUMENT
    assert status_of(crom.Component, 'a\0b') == crom.Status.ARGUMENT
    assert status_of(component.connect_in, String, '') == crom.Status.NAME
    assert status_of(component.connect_out, String, '/a b') == crom.Status.NAME
    assert status_of(component.connect_in, String, None) == crom.Status.ARGUMENT
    assert status_of(component.connect_in, 'std_msgs/msg/Nope', '/t') == crom.Status.TYPE
    for not_a_type in (None, 5, str, crom.Message, String()):
        assert status_of(component.connect_in, not_a_type, '/t') == crom.Status.ARGUMENT
    assert status_of(component.connect_in, String, '/t', options={'capacity': 1}) == crom.Status.ARGUMENT
    for bad in (crom.Options(capacity=-1), crom.Options(max_readers=2**32), crom.Options(depth=1.5),
                crom.Options(capacity=True), crom.Options(wait_free_readers=-1)):
        assert status_of(component.connect_out, String, '/t', bad) == crom.Status.ARGUMENT

    # A topic that exists with another type.
    out = component.connect_out(String, '/typed')
    assert status_of(component.connect_in, 'std_msgs/msg/Empty', '/typed') == crom.Status.TYPE_MISMATCH

    # A message larger than a fixed topic: refused with both sizes, nothing published.
    small = component.connect_out(String, '/small', crom.Options(capacity=16, fixed=True))
    reader = component.connect_in(String, '/small')
    with pytest.raises(crom.Error, match='16') as caught:
        small.set(String(data='this text does not fit in sixteen bytes'))
    assert caught.value.status == crom.Status.TOO_LARGE
    assert reader.get() is None
    assert small.set(String(data='1234567')) == 1, 'exactly the capacity fits'
    assert status_of(small.set, String(data='12345678')) == crom.Status.TOO_LARGE
    assert reader.get().data == '1234567'

    # An elastic topic (the default) makes room instead, with no gap in the numbering.
    roomy = component.connect_out(String, '/roomy', crom.Options(capacity=16))
    roomy_reader = component.connect_in(String, '/roomy')
    assert roomy.set(String(data='short')) == 1
    assert roomy.set(String(data='z' * 5000)) == 2
    assert roomy_reader.get().data == 'z' * 5000

    # Values that are not the message of the topic, or cannot be encoded.
    for wrong in (None, 'text', Image(), {'data': 'x'}):
        assert status_of(out.set, wrong) == crom.Status.MESSAGE
    assert status_of(out.set, String(data=5)) == crom.Status.MESSAGE
    assert out.set(String(data='fine')) == 1, 'the output keeps working'

    # No reader place left.
    narrow = component.connect_out(String, '/narrow', crom.Options(max_readers=1))
    first = component.connect_in(String, '/narrow')
    assert status_of(component.connect_in, String, '/narrow') == crom.Status.SHM
    del narrow, first


def test_a_message_that_cannot_be_decoded_is_reported_once(domain):
    component = domain.component('node')
    Bool = crom.message('std_msgs/msg/Bool')
    reader = component.connect_in(Bool, '/garbled')
    good = component.connect_out(Bool, '/garbled')
    good.set(Bool(data=True))
    assert reader.get().data is True
    # Another writer of the same topic publishes bytes that are not a Bool: through the
    # library directly, as a faulty program in any language could.
    from crom import _lib
    import ctypes
    raw = component.connect_out(Bool, '/garbled')
    garbage = bytes([0, 1, 0, 0, 7])
    _lib.check(_lib.lib.crom_out_set(raw._get(), garbage, len(garbage), ctypes.byref(ctypes.c_uint64())))
    assert reader.updated()
    assert status_of(reader.get) == crom.Status.MESSAGE
    assert not reader.updated(), 'it counts as taken'
    assert reader.get().data is True, 'the value read before is still there'
    # In a drain, the good ones are delivered and the bad one is reported at the end.
    # A header and nothing more: CDR for the core, no Bool to decode.
    _lib.check(_lib.lib.crom_out_set(raw._get(), garbage[:4], 4, ctypes.byref(ctypes.c_uint64())))
    good.set(Bool(data=False))
    seen = []
    assert status_of(reader.drain, lambda message, _info: seen.append(message.data)) == crom.Status.MESSAGE
    assert seen == [False] and reader.get().data is False


def test_images_travel_whole(domain):
    component = domain.component('camera')
    options = crom.Options(capacity=4 * 1024 * 1024)
    out = component.connect_out(Image, '/image', options)
    reader = component.connect_in(Image, '/image', options)
    image = Image(height=720, width=1280, encoding='rgb8', step=1280 * 3)
    image.header.frame_id = 'camera'
    image.header.stamp.sec = 12
    image.data = bytes(i * 31 % 256 for i in range(4096)) * (720 * 1280 * 3 // 4096)
    for round_number in range(3):
        image.header.stamp.nanosec = round_number
        assert out.set(image) == round_number + 1
        assert reader.get() == image
    # The value handed out does not live in shared memory: it survives the next publication.
    kept = reader.get()
    image.encoding = 'bgr8'
    out.set(image)
    reader.get()
    assert kept.encoding == 'rgb8' and len(kept.data) == len(image.data)
    exact = component.connect_out(Image, '/exact', crom.Options(capacity=len(image.encode()) - 1, fixed=True))
    assert status_of(exact.set, image) == crom.Status.TOO_LARGE


def test_closing_and_lifetime(domain):
    component = domain.component('node')
    out = component.connect_out(String, '/t')
    reader = component.connect_in(String, '/t')
    # Endpoints outlive their component.
    component.close()
    component.close()
    assert out.set(String(data='still here')) == 1
    assert reader.get().data == 'still here'
    assert status_of(component.connect_in, String, '/t') == crom.Status.ARGUMENT
    # A closed endpoint refuses every use instead of crashing.
    reader.close()
    for use in (reader.get, reader.updated, reader.drain, lambda: reader.topic, lambda: reader.writers,
                lambda: reader.wait(0.01), lambda: reader.remap('/x')):
        assert status_of(use) == crom.Status.ARGUMENT
    out.close()
    out.close()
    assert status_of(out.set, String()) == crom.Status.ARGUMENT
    assert domain.slots() == 0
    # As context managers.
    with domain.component('scoped') as scoped, scoped.connect_out(String, '/s') as scoped_out:
        scoped_out.set(String(data='x'))
        assert domain.slots() == 1
    assert domain.slots() == 0
    # Dropping the last reference releases it too.
    lost = domain.component('lost').connect_out(String, '/lost')
    assert domain.slots() == 1
    del lost
    assert domain.slots() == 0


def test_a_writer_and_a_reader_in_other_threads(domain):
    samples = 2000

    def writer():
        out = domain.component('writer').connect_out(String, '/load')
        for n in range(1, samples + 1):
            out.set(String(data=str(n)))
        time.sleep(0.5)

    thread = threading.Thread(target=writer)
    reader = domain.component('reader').connect_in(String, '/load')
    thread.start()
    last, deadline = 0, time.monotonic() + 30
    while last < samples:
        assert time.monotonic() < deadline, f'stuck at {last}'
        reader.wait(0.05)
        if reader.updated():
            value = int(reader.get().data)
            assert value > last and value == reader.info.seq
            last = value
    thread.join()


def test_rate():
    rate = crom.Rate(200.0)
    assert rate.period == pytest.approx(0.005)
    start = time.monotonic()
    for _ in range(10):
        rate.sleep()
    assert 0.045 <= time.monotonic() - start < 2.0
    assert rate.missed == 0
    time.sleep(0.022)
    rate.sleep()
    assert rate.missed >= 4, 'ticks that passed are counted, not caught up in a burst'
    assert crom.Rate(period=0.004).period == 0.004
    for bad in (0, -1.0, float('nan'), float('inf'), '10', None, True):
        assert status_of(crom.Rate, bad) == crom.Status.ARGUMENT
    assert status_of(crom.Rate, 10, period=0.1) == crom.Status.ARGUMENT
    assert status_of(crom.Rate, period=0) == crom.Status.ARGUMENT


def test_throttle():
    rarely = crom.Throttle(0.05)
    assert rarely() and not rarely()
    time.sleep(0.06)
    assert rarely() and not rarely()
    for bad in (0, -1.0, float('nan'), 'x', None):
        assert status_of(crom.Throttle, bad) == crom.Status.ARGUMENT
    # From many threads at once, one goes through.
    once = crom.Throttle(3600.0)
    passed = []
    workers = [threading.Thread(target=lambda: passed.append(once())) for _ in range(8)]
    for w in workers:
        w.start()
    for w in workers:
        w.join()
    assert passed.count(True) == 1


def test_runs_that_make_no_sense_are_refused(domain):
    component = domain.component('node')
    reader = component.connect_in(String, '/t')

    def step(_cycle):
        raise AssertionError('the step ran')

    for bad in (0, -1.0, float('nan'), float('inf'), '10', True, 1e-6):
        assert status_of(component.run, step, hz=bad) == crom.Status.ARGUMENT, bad
    for bad in (0, -1.0, float('nan'), float('inf'), '1', True, 86401):
        assert status_of(component.run, step, period=bad) == crom.Status.ARGUMENT, bad
    assert status_of(component.run, step) == crom.Status.ARGUMENT
    assert status_of(component.run, step, hz=10, period=0.1) == crom.Status.ARGUMENT
    assert status_of(component.run, 'not callable', hz=10) == crom.Status.ARGUMENT
    assert status_of(component.run, step, hz=10, deadline=0) == crom.Status.ARGUMENT
    assert status_of(component.run, step, hz=10, max_cycles=0) == crom.Status.ARGUMENT
    assert status_of(component.run, step, hz=10, max_cycles=1.5) == crom.Status.ARGUMENT
    assert status_of(component.run, step, hz=10, inputs=[reader, 'x']) == crom.Status.ARGUMENT
    for bad in (-1, float('nan'), '1', True):
        with pytest.raises(crom.Error):
            reader.max_age = bad
    assert reader.max_age is None
    component.close()
    assert status_of(component.run, step, hz=10) == crom.Status.ARGUMENT


def test_the_step_runs_at_the_rate_on_a_picture_of_its_inputs(domain):
    component = domain.component('node')
    out = component.connect_out(String, '/t')
    reader = component.connect_in(String, '/t')
    other = component.connect_in(String, '/other')
    out.set(String(data='zero'))
    seen = []

    def step(cycle):
        fresh = reader.updated()
        before = reader.get().data
        # What is published during the step is for the next cycle.
        out.set(String(data=f'from {cycle.number}'))
        assert reader.get().data == before and other.get() is None and not other.updated()
        assert cycle.late >= 0 and cycle.now.nanoseconds > 0
        seen.append((cycle.number, before, fresh))

    start = time.monotonic()
    report = component.run(
        step, period=0.005, inputs=(reader, other), max_cycles=20, handle_signals=False)
    assert 0.095 <= time.monotonic() - start < 2.0
    assert seen[0] == (1, 'zero', True) and seen[1] == (2, 'from 1', True)
    assert seen[-1] == (20, 'from 19', True) and len(seen) == 20
    assert (report.stop, report.steps, report.held) == (crom.Stop.MAX_CYCLES, 20, 0)
    assert report.max_step > 0 and report.max_late >= 0
    # Outside a cycle the input follows its topic again.
    assert reader.updated() and reader.get().data == 'from 20'


def test_a_step_never_sees_an_input_that_breaks_its_contract(domain):
    component = domain.component('node')
    out = component.connect_out(String, '/sensor')
    reader = component.connect_in(String, '/sensor')
    reader.max_age = 0.03
    assert reader.max_age == 0.03
    ran = []
    report = component.run(
        ran.append, period=0.002, inputs=[reader], max_cycles=5, handle_signals=False)
    assert (ran, report.steps, report.held) == ([], 0, 5)
    # A broken contract is never a cycle given to the life cycle (D-182).
    assert report.withheld == 0

    out.set(String(data='reading'))
    published = time.monotonic()

    def step(_cycle):
        assert time.monotonic() - published < 0.06, 'a stale value reached the step'
        assert reader.get().data == 'reading'

    report = component.run(
        step, period=0.005, inputs=[reader], max_cycles=20, handle_signals=False)
    assert report.steps >= 3 and report.held >= 10 and report.steps + report.held == 20
    reader.max_age = None
    report = component.run(step_nothing, hz=1000, inputs=[reader], max_cycles=2, handle_signals=False)
    assert (report.steps, report.held) == (2, 0)


def step_nothing(_cycle):
    pass


def test_stopping_deadlines_and_exceptions(domain):
    component = domain.component('node')
    out = component.connect_out(String, '/t')
    reader = component.connect_in(String, '/t')

    resets = []

    def step(cycle):
        resets.append(cycle.time_reset)
        if cycle.number == 2:
            time.sleep(0.05)
        if cycle.number == 3:
            cycle.stop()

    report = component.run(step, period=0.02, deadline=0.005, budget=0.002, handle_signals=False)
    # The time of the system never starts again by itself.
    assert resets == [False, False, False]
    assert (report.stop, report.steps, report.skipped) == (crom.Stop.STEP, 3, 1)
    assert report.deadline_misses == 2 and report.max_step >= 0.05 and report.max_late >= 0.005
    # Over its budget of 2 ms: the long step; a short one too when a busy machine holds it.
    assert 1 <= report.budget_overruns <= 3
    # A budget of zero, or over the deadline, makes no sense.
    for budget in (0, 0.006):
        with pytest.raises(crom.Error):
            component.run(step, period=0.02, deadline=0.005, budget=budget, handle_signals=False)
    # A step that goes on too long: (seconds, 'warn' or 'exit').
    for wrong in (0.5, (0.5, 'stop'), (0, 'exit'), ('soon', 'warn')):
        with pytest.raises(crom.Error):
            component.run(step, period=0.02, on_stuck=wrong, handle_signals=False)

    # An exception of the step leaves run(), and the input is not left with the picture.
    out.set(String(data='one'))
    steps = []

    def failing(cycle):
        steps.append(cycle.number)
        reader.get()
        raise ValueError('the step failed')

    with pytest.raises(ValueError, match='the step failed'):
        component.run(failing, hz=1000, inputs=[reader], handle_signals=False)
    assert steps == [1]
    out.set(String(data='two'))
    assert reader.updated() and reader.get().data == 'two'


def test_requests_and_signals_end_a_run_in_order(domain):
    import signal
    component = domain.component('node')
    assert crom.why() is None
    threading.Timer(0.1, crom.shutdown, ('the test is over',)).start()
    start = time.monotonic()
    report = component.run(step_nothing, period=5.0, handle_signals=False)
    assert (report.stop, report.steps) == (crom.Stop.SHUTDOWN, 1)
    assert time.monotonic() - start < 2.0
    assert crom.why() == crom.Why('requested', 0, 'the test is over')
    assert str(crom.why()) == 'asked by the program: the test is over'
    crom.clear_shutdown()
    assert crom.why() is None

    # A real signal: the cycle in progress finishes, run() returns, and afterwards the
    # interpreter has its own handlers back.
    before = signal.getsignal(signal.SIGINT)
    for number in (signal.SIGTERM, signal.SIGINT):
        finished = []

        def step(cycle, number=number, finished=finished):
            os.kill(os.getpid(), number)
            deadline = time.monotonic() + 5.0
            while crom.why() is None and time.monotonic() < deadline:
                time.sleep(0.001)
            finished.append(cycle.number)

        start = time.monotonic()
        report = component.run(step, period=5.0)
        assert (report.stop, report.steps, finished) == (crom.Stop.SHUTDOWN, 1, [1]), number
        assert time.monotonic() - start < 2.0
        assert (crom.why().kind, crom.why().signal) == ('signal', number)
        crom.clear_shutdown()
        assert signal.getsignal(signal.SIGINT) is before
    with pytest.raises(KeyboardInterrupt):
        os.kill(os.getpid(), signal.SIGINT)
        time.sleep(1.0)


def test_stretches_of_a_step_with_a_name(domain):
    component = domain.component('node')
    steps = []

    def step(cycle):
        with cycle.span('plan'):
            with cycle.span('x' * 200):
                pass
        for bad in ('', 'a\0b', 5, None):
            assert status_of(cycle.span, bad) == crom.Status.ARGUMENT, bad
        # An exception inside a stretch ends the stretch and goes on its way.
        with pytest.raises(ValueError):
            with cycle.span('failing'):
                raise ValueError('inside')
        steps.append(cycle.number)

    report = component.run(step, hz=1000, max_cycles=3, handle_signals=False)
    assert (steps, report.steps) == ([1, 2, 3], 3)


def test_a_sequence_runs_its_components_in_order_on_fresh_pictures(domain):
    sensor, filt, control = (domain.component(n) for n in ('sensor', 'filter', 'control'))
    raw = sensor.connect_out(String, '/raw')
    raw_in = filt.connect_in(String, '/raw')
    filtered = filt.connect_out(String, '/filtered')
    filtered_in = control.connect_in(String, '/filtered')
    starving = control.connect_in(String, '/nobody')
    starving.max_age = 1.0
    seen, order = [], []

    def read(cycle):
        order.append(('sensor', cycle.number))
        raw.set(String(data=str(cycle.number)))

    def pass_on(cycle):
        order.append(('filter', cycle.number))
        filtered.set(raw_in.get())

    def decide(cycle):
        order.append(('control', cycle.number))
        seen.append((cycle.number, int(filtered_in.get().data)))
        if cycle.number == 4:
            cycle.stop()

    sequence = crom.Sequence()
    sequence.add(sensor, read)
    sequence.add(filt, pass_on, inputs=[raw_in])
    sequence.add(control, decide, inputs=[filtered_in])
    # A component twice in one sequence: the second time, in cycles with a name.
    sequence.add(control, lambda cycle: seen.append('ran'), inputs=[starving], cycle='starving')
    assert len(sequence) == 4
    whole, stages = sequence.run(period=0.002, handle_signals=False)
    # What the sensor reads in a cycle reaches the controller in it.
    assert seen == [(1, 1), (2, 2), (3, 3), (4, 4)]
    assert order[:3] == [('sensor', 1), ('filter', 1), ('control', 1)] and len(order) == 12
    # The cycle in which a step asks to stop is finished by everyone.
    assert (whole.stop, whole.steps) == (crom.Stop.STEP, 4)
    assert [s.steps for s in stages] == [4, 4, 4, 0] and stages[3].held == 4

    # An exception of a step leaves run(); who comes after it does not run that cycle.
    ran = []

    def failing(cycle):
        raise ValueError('the step failed')

    sequence = crom.Sequence()
    sequence.add(sensor, lambda cycle: ran.append('first'))
    sequence.add(filt, failing, inputs=[raw_in])
    sequence.add(control, lambda cycle: ran.append('last'))
    with pytest.raises(ValueError, match='the step failed'):
        sequence.run(hz=1000, handle_signals=False)
    assert ran == ['first']
    raw.set(String(data='after'))
    assert raw_in.updated() and raw_in.get().data == 'after', 'the input is not left frozen'

    # Misuse, and a sequence with nothing in it.
    assert status_of(crom.Sequence().add, 'not a component', read) == crom.Status.ARGUMENT
    assert status_of(crom.Sequence().add, sensor, 'not callable') == crom.Status.ARGUMENT
    assert status_of(crom.Sequence().add, sensor, read, inputs=['x']) == crom.Status.ARGUMENT
    assert status_of(crom.Sequence().run) == crom.Status.ARGUMENT
    whole, stages = crom.Sequence().run(hz=1000, max_cycles=3, handle_signals=False)
    assert (whole.steps, stages) == (3, [])


def test_a_component_has_activities_at_their_own_rates(domain):
    component = domain.component('robot')
    counts = {'fast': 0, 'slow': 0}

    def fast(cycle):
        counts['fast'] += 1

    def slow(cycle):
        counts['slow'] += 1
        if counts['slow'] == 10:
            cycle.stop()

    component.activity('fast', fast, period=0.001)
    component.activity('slow', slow, period=0.005)
    reports = crom.run(component)
    assert [r.steps for r in reports.activities][1] == 10
    assert counts['fast'] >= 3 * counts['slow']
    # A component runs no cycles with a name of its own any more (D-161): chains have them.
    assert 'cycle' not in inspect.signature(component.run).parameters

    # A stage with a name takes in its own picture of the frames and the component's (tf()).
    told = domain.component('teller').tf_broadcaster()
    main_tf, fast_tf = component.tf(), component.tf('fast')
    told.send('odom', 'base', T0, crom.Transform.from_translation(1, 0, 0))
    seen = []
    crom.Chain('see', period=0.001, max_cycles=1).add(
        component, lambda cycle: seen.append((fast_tf.latest('odom', 'base'), main_tf.latest('odom', 'base'))),
        cycle='fast').run_alone(handle_signals=False)
    assert seen[0][0] is not None and seen[0][1] is not None
    # And so does an activity: a Tf read in its step is up to date, nothing by hand.
    reader = domain.component('tf_reader')
    tf = reader.tf()
    found = []

    def read(cycle):
        found.append(tf.latest('odom', 'base'))
        if cycle.number >= 3:
            cycle.stop()

    reader.activity('read', read, period=0.001)
    crom.run(reader)
    assert found and found[-1] is not None and found[-1].transform.translation[0] == 1
    assert status_of(component.tf, '') == crom.Status.ARGUMENT
    assert status_of(component.tf, 7) == crom.Status.ARGUMENT


def test_a_stage_goes_at_a_rate_of_its_own(domain):
    # Exact while the sequence itself loses no cycle: a run that did is tried again.
    for attempt in range(10):
        names = [f'{name}{attempt}' for name in ('every', 'third', 'uneven')]
        every, third, uneven = (domain.component(name) for name in names)
        now, ran = [0], {'third': [], 'uneven': []}

        def count(cycle):
            now[0] = cycle.number

        sequence = crom.Sequence()
        sequence.add(every, count)
        sequence.add(third, lambda cycle: ran['third'].append(now[0]), hz=1000 / 30)
        sequence.add(uneven, lambda cycle: ran['uneven'].append(now[0]), period=0.025)
        whole, stages = sequence.run(period=0.010, max_cycles=12, handle_signals=False)
        assert stages[0].steps == 12
        # Never more often than its rate, and never held for it.
        assert len(ran['third']) <= 4 and len(ran['uneven']) <= 5
        assert stages[1].held + stages[2].held == 0
        if whole.skipped == 0:
            assert ran['third'] == [1, 4, 7, 10]
            # Every 25 ms in cycles of 10: at 0, 30 (for 25), 50, 80 (for 75), 100.
            assert ran['uneven'] == [1, 4, 6, 9, 11]
            assert stages[1].skipped + stages[2].skipped == 0
            break
    else:
        pytest.fail('the sequence lost cycles in every one of ten runs')

    # What makes no sense is refused: when it is said, or when the sequence starts.
    node = domain.component('node')
    sequence = crom.Sequence()
    for wrong in ({'hz': 0}, {'hz': 'fast'}, {'period': -1}, {'hz': 10, 'period': 0.1},
                  {'deadline': 0}, {'start': 'asleep'}, {'on_transition': 7}, {'cycle': 7},
                  {'cycle': 'x', 'start': 'inactive'}):
        assert status_of(sequence.add, node, lambda cycle: None, **wrong) == crom.Status.ARGUMENT
    assert len(sequence) == 0
    sequence.add(node, lambda cycle: None, period=0.005)
    assert status_of(sequence.run, period=0.010, max_cycles=1, handle_signals=False) == crom.Status.ARGUMENT
    # Nothing of what was refused is left.
    sequence = crom.Sequence()
    sequence.add(node, lambda cycle: None, period=0.020, deadline=0.015)
    assert sequence.run(period=0.010, max_cycles=4, handle_signals=False)[1][0].steps == 2


def test_a_stage_runs_its_code_for_its_transitions(domain):
    a, b, c = (domain.component(name) for name in 'abc')
    log, steps = [], {'b': 0, 'c': 0}

    def a_step(cycle):
        if cycle.number == 1:
            log.append('a step')

    def b_transition(name):
        log.append(f'b {name}')
        return name != 'activate'

    sequence = crom.Sequence()
    sequence.add(a, a_step, on_transition=lambda name: log.append(f'a {name}'))
    # One that does not want to work.
    sequence.add(b, lambda cycle: steps.__setitem__('b', steps['b'] + 1), on_transition=b_transition)
    # One that starts further back than the others, without code for its transitions.
    sequence.add(c, lambda cycle: steps.__setitem__('c', steps['c'] + 1), start='inactive')
    whole, stages = sequence.run(period=0.002, max_cycles=5, handle_signals=False)
    # In the first cycle each one is taken to where it starts, in order, and runs.
    assert log == ['a configure', 'a activate', 'a step', 'b configure', 'b activate']
    assert [stage.steps for stage in stages] == [5, 0, 0]
    assert steps == {'b': 0, 'c': 0}

    # Another run goes on from where each one was: a is not configured twice.
    log.clear()
    again = crom.Sequence()
    again.add(a, lambda cycle: None, on_transition=lambda name: log.append(f'a {name}'))
    _, stages = again.run(period=0.001, max_cycles=2, handle_signals=False)
    assert (log, stages[0].steps) == ([], 2)

    # An exception in the code of a transition fails it: its error processing (which raises
    # too, so it is finalized) and the exception leaves the run.
    def broken(name):
        raise RuntimeError('in the transition')

    d = domain.component('d')
    failing = crom.Sequence()
    failing.add(d, lambda cycle: None, on_transition=broken)
    with pytest.raises(RuntimeError):
        failing.run(period=0.001, max_cycles=1, handle_signals=False)
    assert d.state == 'finalized'
    # Finalized for good: made anew to be used again.
    again = crom.Sequence()
    again.add(d, lambda cycle: None)
    with pytest.raises(crom.Error, match='make the component anew'):
        again.run(period=0.001, max_cycles=1, handle_signals=False)


def test_components_of_a_process_share_one_life_cycle(domain):
    leader, sensors, control = (domain.component(name) for name in ('system', 'sensors', 'control'))
    sensors.follow(leader)
    control.follow(leader)
    assert status_of(control.follow, leader) == crom.Status.ARGUMENT
    assert status_of(control.follow, control) == crom.Status.ARGUMENT
    assert status_of(control.follow, 'system') == crom.Status.ARGUMENT
    assert (leader.state, control.state) == ('unconfigured', 'unconfigured')
    assert (leader.name, leader.namespace) == ('system', '/')
    assert domain.component('arm', '/left').namespace == '/left'

    log = []

    def on_transition(name):
        log.append(name)
        # While its code for a transition runs, nobody has moved yet.
        assert control.state != 'active'

    sequence = crom.Sequence()
    # The followers before the leader: in its first cycle it is not active yet for them.
    sequence.add(sensors, lambda cycle: log.append('sensors'))
    sequence.add(leader, lambda cycle: log.append('system'), on_transition=on_transition)
    sequence.add(control, lambda cycle: log.append('control'))
    whole, stages = sequence.run(period=0.002, max_cycles=2, handle_signals=False)
    assert log == ['configure', 'activate', 'system', 'control', 'sensors', 'system', 'control']
    assert [stage.steps for stage in stages] == [1, 2, 2]
    assert (leader.state, sensors.state, control.state) == ('active', 'active', 'active')

    # A component that already has cycles does not change whose life cycle it follows.
    late = domain.component('late')
    late.run(
        lambda cycle: status_of(late.follow, leader) == crom.Status.ARGUMENT or pytest.fail('followed'),
        period=0.001, max_cycles=1, handle_signals=False)


class GroupLog:
    """What the members of a group were asked ('who:transition'), and what they refuse."""

    def __init__(self):
        self.said, self.refused, self.lock = [], set(), threading.Lock()

    def code(self, who):
        def on_transition(name):
            with self.lock:
                self.said.append(f'{who}:{name}')
                # Its error processing recovers it, unless said otherwise.
                if f'{who}:raises' in self.refused and name != 'error':
                    raise RuntimeError(f'the code of {who}')
                return f'{who}:{name}' not in self.refused
        return on_transition

    def take(self):
        with self.lock:
            said, self.said = self.said, []
            return said


def test_a_group_runs_the_code_of_each_member_in_order_all_or_none_going_up(domain):
    log = GroupLog()
    leader, a, b = (domain.component(name) for name in ('system', 'a', 'b'))
    a.follow_with(leader, log.code('a'))
    b.follow_with(leader, log.code('b'))
    system = log.code('system')

    assert leader.transition('configure', system)
    assert log.take() == ['system:configure', 'a:configure', 'b:configure']
    log.refused = {'b:activate'}
    assert not leader.transition('activate', system)
    assert log.take() == [
        'system:activate', 'a:activate', 'b:activate', 'a:deactivate', 'system:deactivate']
    assert b.state == 'inactive'
    # An exception is a failure: nothing is undone, the group goes to its error processing
    # (followers first), which recovers it: unconfigured, and an error.
    log.refused = {'a:raises'}
    with pytest.raises(crom.Error, match='its code for activate failed: RuntimeError: the code of a'):
        leader.transition('activate', system)
    assert log.take() == ['system:activate', 'a:activate', 'b:error', 'a:error', 'system:error']
    assert (leader.state, a.state) == ('unconfigured', 'unconfigured')
    # The leader's own code: its exception leaves as it was raised.
    log.refused = {'system:raises'}
    with pytest.raises(RuntimeError, match='the code of system'):
        leader.transition('configure', system)
    assert log.take() == ['system:configure', 'b:error', 'a:error', 'system:error']
    log.refused = set()
    assert leader.transition('configure', system)
    assert leader.transition('activate', system)
    log.take()

    # Down: the followers first, in reverse order; refused or not, it is made.
    log.refused = {'b:deactivate', 'system:deactivate'}
    assert leader.transition('deactivate', system)
    assert log.take() == ['b:deactivate', 'a:deactivate', 'system:deactivate']
    assert (leader.state, a.state) == ('inactive', 'inactive')
    # Without code of the leader; and nothing for a transition that does not apply.
    assert leader.transition('cleanup')
    assert log.take() == ['b:cleanup', 'a:cleanup']
    assert not leader.transition('activate')
    assert log.take() == []

    # The life cycle is the leader's; and not by hand while cycles of the group exist.
    assert status_of(a.transition, 'configure') == crom.Status.ARGUMENT
    assert status_of(leader.transition, 'jump') == crom.Status.ARGUMENT
    assert status_of(leader.transition, 'configure', 'x') == crom.Status.ARGUMENT
    assert status_of(a.follow_with, leader, 'x') == crom.Status.ARGUMENT
    refused_inside = []
    sequence = crom.Sequence()
    sequence.add(a, lambda cycle: refused_inside.append(
        status_of(leader.transition, 'configure') == crom.Status.ARGUMENT))
    sequence.add(leader, lambda cycle: None)
    sequence.run(period=0.001, max_cycles=2, handle_signals=False)
    assert refused_inside and all(refused_inside)
    assert log.take() == ['a:configure', 'b:configure', 'a:activate', 'b:activate']


def test_whose_code_is_called_once_its_component_is_gone(domain):
    log = GroupLog()
    leader, a = domain.component('system'), domain.component('a')
    a.follow_with(leader, log.code('a'))
    gone = domain.component('gone')
    gone.follow_with(leader, log.code('gone'))
    gone.close()
    assert leader.transition('configure')
    assert log.take() == ['a:configure']
    # Once the leader went past unconfigured, code joins no more; a leader follows nobody.
    assert status_of(domain.component('late').follow_with, leader, log.code('late')) == \
        crom.Status.ARGUMENT
    assert status_of(leader.follow, domain.component('boss')) == crom.Status.ARGUMENT


def test_no_code_for_a_transition_runs_while_a_step_of_the_group_does(domain):
    leader, worker = domain.component('system'), domain.component('worker')
    log = GroupLog()
    code = log.code('worker')
    state = {'in_step': 0, 'steps': 0, 'overlaps': 0}

    def on_transition(name):
        state['overlaps'] += state['in_step'] > 0
        return code(name)

    worker.follow_with(leader, on_transition)

    def step(cycle):
        state['in_step'] += 1
        state['steps'] += 1
        time.sleep(0.003)
        state['in_step'] -= 1

    # The worker steps in a thread of its own until the group is shut down.
    working = threading.Thread(
        target=lambda: worker.run(step, period=0.001, handle_signals=False))
    working.start()

    def lead(start, cycles):
        sequence = crom.Sequence()
        sequence.add(leader, lambda cycle: None, on_transition=log.code('system'), start=start)
        sequence.run(period=0.001, max_cycles=cycles, handle_signals=False)

    for _ in range(5):
        lead('active', 15)
        lead('inactive', 1)
    lead('finalized', 1)
    working.join(timeout=20)
    assert not working.is_alive()
    assert state['overlaps'] == 0, 'code for a transition ran during a step'
    assert state['steps'] > 5
    said = log.take()
    assert len(said) == 2 * 12
    assert said[:2] == ['system:configure', 'worker:configure']
    assert said[4:6] == ['worker:deactivate', 'system:deactivate'], 'going down, the follower first'
    assert said[-1] == 'system:shutdown'


def _missed(before, total):
    # Which cycles missed their deadline, from what each step was told of the cycles before it
    # and what the report says of all: a loaded machine misses more than the slow steps of a
    # test, and those misses are as real (16.18).
    return [after > b for b, after in zip(before, before[1:] + [total])]


def _reaction_at(missed, after, within):
    # The cycle at which a reaction to `after` misses in the last `within` cycles comes (D-82).
    return next((k for k in range(len(missed)) if sum(missed[max(0, k - within + 1):k + 1]) >= after), None)


def test_reactions_to_missed_deadlines_and_stale_inputs(domain):
    component = domain.component('node')
    # Reactions that make no sense are refused at once.
    for wrong in ('crash', ('stop', 2, 1), ('stop', 0, 1), ('stop', 1, 65), ('stop', 1), ('stop', True, 2), ()):
        with pytest.raises(crom.Error) as e:
            component.run(lambda c: None, period=0.001, on_miss=wrong, handle_signals=False)
        assert e.value.status == crom.Status.ARGUMENT, wrong
    with pytest.raises(crom.Error):
        component.run(lambda c: None, period=0.001, on_stale=('stop', 0), handle_signals=False)
    # The daemon gone (Aud-9): shorter than its beat can tell, or not a reaction, refused.
    for wrong in (('stop', 0.1), 'crash', ('stop', 1.0, 2), ('stop', -1)):
        with pytest.raises(crom.Error):
            component.run(lambda c: None, period=0.001, on_daemon_lost=wrong, handle_signals=False)
    # Never seen, never lost: the run ends as it was told.
    quiet = component.run(lambda c: None, period=0.001, max_cycles=20, on_daemon_lost=('stop', 2.0),
                          handle_signals=False)
    assert quiet.stop == crom.Stop.MAX_CYCLES
    assert crom.Stop.DAEMON_LOST == 7
    assert crom.Stop.ALLOCATED == 8

    # Stop after two misses in the last three cycles (on a quiet machine, the fourth).
    before = []

    def slow_every_other(cycle):
        before.append(cycle.deadline_misses)
        if len(before) % 2 == 0:
            time.sleep(0.006)

    report = component.run(
        slow_every_other, period=0.005, deadline=0.002, on_miss=('stop', 2, 3), max_cycles=200,
        handle_signals=False)
    assert report.stop == crom.Stop.DEADLINE_MISSED
    missed = _missed(before, report.deadline_misses)
    assert all(missed[i] for i in range(1, len(missed), 2)), f'a slow step is a miss: {missed}'
    assert _reaction_at(missed, 2, 3) == len(missed) - 1, f'it stopped at the second miss: {missed}'

    # A fault runs the error processing of ROS 2; refused, the component is finalized.
    seen, before = [], []

    def slow_third(cycle):
        before.append(cycle.deadline_misses)
        if len(before) == 3:
            time.sleep(0.006)

    def on_transition(name):
        seen.append(name)
        return name != 'error'

    faulty = domain.component('faulty')
    faulty.on_transition = on_transition
    report = faulty.run(slow_third, period=0.005, deadline=0.002, on_miss='fault', handle_signals=False)
    assert report.stop == crom.Stop.FINALIZED
    assert seen == ['configure', 'activate', 'error']
    # At its first miss (on a quiet machine, the third cycle).
    missed = _missed(before, report.deadline_misses)
    assert len(missed) <= 3 and _reaction_at(missed, 1, 1) == len(missed) - 1, missed

    # An input that keeps being stale stops the cycles, which never ran the step.
    writer = domain.component('sensor')
    writer.connect_out(String, '/scan').set(String(data='old'))
    time.sleep(0.02)
    scan = component.connect_in(String, '/scan')
    scan.max_age = 0.005
    steps = []
    report = component.run(
        lambda c: steps.append(1), period=0.005, inputs=[scan], on_stale=('stop', 3), handle_signals=False)
    assert (report.stop, report.held, steps) == (crom.Stop.STALE, 3, [])


def test_the_life_cycle_of_a_run(domain):
    component = domain.component('node')
    log = []
    component.on_transition = log.append
    report = component.run(lambda cycle: log.append('step'), hz=1000, max_cycles=2, handle_signals=False)
    # Active by default: configured and activated, then the steps.
    assert log == ['configure', 'activate', 'step', 'step'] and report.steps == 2

    # Refused on the way up: it stays where it got to. Over before it starts: it ends.
    log.clear()
    component.start_in('finalized')
    component.on_transition = lambda name: log.append(name)
    report = component.run(lambda cycle: log.append('step'), hz=1000, handle_signals=False)
    assert (log, report.stop, report.steps) == (['shutdown'], crom.Stop.FINALIZED, 0)

    def failing(name):
        raise ValueError('in the transition')

    component.start_in('active')
    component.on_transition = failing
    with pytest.raises(ValueError, match='in the transition'):
        component.run(lambda cycle: None, hz=1000, handle_signals=False)
    # Its error processing raised too: finalized for good.
    assert component.state == 'finalized'
    for bad in ('running', None, 3):
        assert status_of(component.start_in, bad) == crom.Status.ARGUMENT
    component.on_transition = 'x'
    assert status_of(component.run, lambda c: None, hz=10) == crom.Status.ARGUMENT
    # The keywords of before D-161 are gone: the component says them.
    assert not {'start', 'on_transition'} & set(inspect.signature(component.run).parameters)


def test_messages_for_people_and_outputs_that_keep_their_messages(domain, capfd):
    component = domain.component('node', '/robot')
    component.info('ready')
    component.warn('the map is old: ñandú €')
    component.debug('left out')
    component.set_log_level('debug')
    component.debug('now it counts')
    component.log('fatal', 'the end')
    component.error(42)
    lines = capfd.readouterr().err.splitlines()
    assert [line.split('] ', 1)[0] for line in lines] == ['[INFO', '[WARN', '[DEBUG', '[FATAL', '[ERROR']
    assert all('[robot.node]: ' in line for line in lines)
    assert lines[1].endswith('[robot.node]: the map is old: ñandú €') and lines[4].endswith(': 42')
    for bad in ('loud', None, 20):
        assert status_of(component.log, bad, 'x') == crom.Status.ARGUMENT
        assert status_of(component.set_log_level, bad) == crom.Status.ARGUMENT
    # The core's one rule: a NUL is a space, a lone surrogate (not UTF-8) shows as U+FFFD.
    component.info('a\0b')
    component.warn('odd \udc80 text')
    said = capfd.readouterr().err.splitlines()
    assert said[0].endswith('[robot.node]: a b') and said[1].endswith('[robot.node]: odd \ufffd\ufffd\ufffd text')

    # An output that keeps its last messages: a drain gets every one of them.
    events = component.connect_out(String, '/events', crom.Options(capacity=256, history=8))
    plain = component.connect_out(String, '/plain')
    reader = component.connect_in(String, '/events')
    state = component.connect_in(String, '/plain')
    for n in range(5):
        events.set(String(data=f'event {n}'))
        plain.set(String(data=f'state {n}'))
    assert [m.data for m, _ in reader.drain()] == [f'event {n}' for n in range(5)]
    assert [m.data for m, _ in state.drain()] == ['state 4']
    assert reader.drain() == [] and reader.get().data == 'event 4'
    assert status_of(component.connect_out, String, '/x', crom.Options(history=-1)) == crom.Status.ARGUMENT



AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')


def add(request):
    return AddTwoInts.Response(sum=request.a + request.b)


def test_a_call_without_a_time_waits_the_one_of_every_language(domain):
    assert crom.service_timeout() == 5.0
    assert crom.action_timeout() == 60.0
    client = domain.component('node').client(AddTwoInts, '/nobody_serves')
    start = time.monotonic()
    with pytest.raises(crom.Error):
        client.ask(AddTwoInts.Request(a=1, b=1))
    assert 5.0 <= time.monotonic() - start < 10.0


def test_a_server_waits_for_requests_without_a_rate_of_its_own(domain):
    node = domain.component('node')
    server = node.serve(AddTwoInts, '/add')
    client = node.client(AddTwoInts, '/add')
    # Nothing asked: it waits its time; zero does not wait; a negative one is a mistake.
    start = time.monotonic()
    assert not server.wait(0.05)
    assert time.monotonic() - start >= 0.05
    assert not server.wait(0)
    with pytest.raises((crom.Error, ValueError)):
        server.wait(-1)
    # Something asked: at once, until served.
    client.call(AddTwoInts.Request(a=2, b=3))
    assert server.wait(5)
    assert server.wait(0)
    assert server.serve(add) == 1
    assert not server.wait(0.01)
    # Woken by a client of another thread.

    def ask():
        for n in range(20):
            time.sleep(0.002)
            client.call(AddTwoInts.Request(a=n, b=1))
    asker = threading.Thread(target=ask)
    asker.start()
    served = 0
    while served < 20:
        assert server.wait(20), served
        served += server.serve(add)
    asker.join()
    assert served == 20


def test_a_request_is_answered_and_the_answer_reaches_who_asked(domain):
    node = domain.component('node')
    one = node.client(AddTwoInts, '/add')
    other = node.client('example_interfaces/srv/AddTwoInts', '/add')
    assert not one.server_ready()
    assert one.take() is None
    server = node.serve(AddTwoInts, '/add')
    assert one.server_ready()
    assert server.take() is None
    assert server.serve(add) == 0
    assert server.service is AddTwoInts and one.service is AddTwoInts

    first = one.call(AddTwoInts.Request(a=2, b=3))
    second = one.call(AddTwoInts.Request(a=10, b=20))
    assert other.call(AddTwoInts.Request(a=-4, b=4)) == 1
    assert (first, second) == (1, 2)
    assert server.serve(add) == 3
    assert one.take() == (1, AddTwoInts.Response(sum=5))
    assert one.take() == (2, AddTwoInts.Response(sum=30))
    assert one.take() is None
    assert other.take() == (1, AddTwoInts.Response(sum=0))
    assert other.take() is None

    # One request at a time, with its ticket.
    one.call(AddTwoInts.Request(a=7, b=8))
    request, ticket = server.take()
    assert request == AddTwoInts.Request(a=7, b=8)
    assert ticket.seq == 3
    assert one.take() is None
    server.reply(ticket, add(request))
    # A second answer to one request is not handed out.
    server.reply(ticket, AddTwoInts.Response(sum=-1))
    assert one.take() == (3, AddTwoInts.Response(sum=15))
    assert one.take() is None
    # An answer to what nobody asked reaches nobody.
    server.reply(crom.Ticket(99, 1), AddTwoInts.Response(sum=1))
    assert one.take() is None and other.take() is None

    # A server does not get what was asked before it started.
    one.call(AddTwoInts.Request(a=1, b=1))
    server.close()
    assert not one.server_ready()
    with node.serve(AddTwoInts, '/add') as again:
        assert again.take() is None
        one.call(AddTwoInts.Request(a=20, b=22))
        assert again.serve(add) == 1
    assert one.take() == (5, AddTwoInts.Response(sum=42))


def test_waiting_for_an_answer(domain):
    node = domain.component('node')
    client = node.client(AddTwoInts, '/add')
    # Nobody serves: the wait ends by itself, and so does one of no time at all.
    start = time.monotonic()
    assert client.call_wait(AddTwoInts.Request(a=1, b=1), 0.05) is None
    assert time.monotonic() - start >= 0.05
    assert client.call_wait(AddTwoInts.Request(a=1, b=1), 0) is None
    assert client.wait(0) is False

    stop, served = threading.Event(), []

    def work():
        with domain.component('server') as other, other.serve(AddTwoInts, '/add') as server:
            while not stop.is_set():
                served.append(server.serve(add))
                time.sleep(0.001)

    worker = threading.Thread(target=work)
    worker.start()
    try:
        deadline = time.monotonic() + 20
        while not client.server_ready() and time.monotonic() < deadline:
            time.sleep(0.001)
        assert client.server_ready()
        for n in range(50):
            assert client.call_wait(AddTwoInts.Request(a=n, b=1000), 20) == (
                AddTwoInts.Response(sum=n + 1000))
    finally:
        stop.set()
        worker.join()
    assert sum(served) == 50
    assert not client.server_ready()


def test_asking_and_waiting_for_the_answer_all_in_one(domain):
    node = domain.component('node')
    client = node.client(AddTwoInts, '/add')
    # Nobody serves: said after the time given, not for ever.
    start = time.monotonic()
    assert status_of(client.ask, AddTwoInts.Request(a=1, b=1), 0.06) == crom.Status.UNANSWERED
    assert time.monotonic() - start >= 0.06
    assert status_of(client.ask, 'two and three') == crom.Status.MESSAGE
    assert status_of(client.ask, AddTwoInts.Request(), 'soon') == crom.Status.ARGUMENT
    stop = threading.Event()

    def slow(request):
        if request.a < 0:
            time.sleep(0.08)
        return add(request)

    def work():
        # The server arrives while the client is already asking.
        time.sleep(0.03)
        with domain.component('server') as other, other.serve(AddTwoInts, '/add') as server:
            while not stop.is_set():
                server.serve(slow)
                time.sleep(0.001)

    worker = threading.Thread(target=work)
    worker.start()
    try:
        for n in range(30):
            assert client.ask(AddTwoInts.Request(a=n, b=1000), 20).sum == n + 1000
        # A server that takes its time is asked once, however long the client waits.
        asked = []
        slow_stop = threading.Event()

        def count(request):
            asked.append(request.a)
            time.sleep(0.35)
            return add(request)

        def slow_work():
            with domain.component('slow') as other, other.serve(AddTwoInts, '/slow') as server:
                while not slow_stop.is_set():
                    server.serve(count)
                    time.sleep(0.001)

        slow_worker = threading.Thread(target=slow_work)
        slow_worker.start()
        try:
            patient = node.client(AddTwoInts, '/slow')
            assert patient.name == '/slow'
            assert patient.ask(AddTwoInts.Request(a=7, b=1), 20).sum == 8
            assert asked == [7]
        finally:
            slow_stop.set()
            slow_worker.join()
        # An answer that does not come in time is said too; the late one bothers nobody.
        assert status_of(client.ask, AddTwoInts.Request(a=-1, b=0), 0.02) == crom.Status.UNANSWERED
        assert client.ask(AddTwoInts.Request(a=2, b=3)).sum == 5
    finally:
        stop.set()
        worker.join()


def test_a_step_does_not_wait_it_asks_and_looks_later(domain):
    node = domain.component('node')
    server = node.serve(AddTwoInts, '/add')
    client = node.client(AddTwoInts, '/add')
    assert client.answer() is None
    refused, answered = [], []

    def step(cycle):
        if cycle.number == 1:
            # What waits is refused, with what to use instead, and sends nothing.
            refused.append(status_of(client.ask, AddTwoInts.Request(a=1, b=1), 20))
            refused.append(status_of(client.call_wait, AddTwoInts.Request(a=1, b=1), 20))
            refused.append(status_of(client.wait, 1.0))
            # The way of a step: ask now...
            assert client.call(AddTwoInts.Request(a=20, b=22)) == 1
        # ...and look in the cycles that follow, without waiting.
        response = client.answer()
        if response is not None:
            answered.append((cycle.number, response.sum))
        server.serve(add)

    report = node.run(step, period=0.002, max_cycles=40, handle_signals=False)
    assert refused == [crom.Status.WOULD_BLOCK] * 3
    assert len(answered) == 1 and answered[0][1] == 42 and answered[0][0] > 1, answered
    assert report.steps == 40
    assert client.answer() is None, 'an answer is given once'
    # Outside a step, the same calls wait as they say.
    assert client.call_wait(AddTwoInts.Request(a=1, b=1), 0.01) is None


def test_what_is_wrong_with_a_service_is_reported_and_harms_nobody(domain):
    node = domain.component('node')
    # Types that are not service types.
    for bad in ('std_msgs/msg/String', 'example_interfaces/srv/AddTwoInts_Request', 'srv', ''):
        assert status_of(crom.service, bad) == crom.Status.TYPE
    assert status_of(crom.service, 7) == crom.Status.ARGUMENT
    assert status_of(crom.service, 'nothing/srv/Nothing') == crom.Status.TYPE
    assert status_of(node.serve, String, '/add') == crom.Status.ARGUMENT
    assert status_of(node.client, None, '/add') == crom.Status.ARGUMENT
    assert status_of(node.serve, AddTwoInts, 'not a name') == crom.Status.NAME
    assert status_of(node.client, AddTwoInts, 'not a name') == crom.Status.NAME
    assert status_of(node.serve, AddTwoInts, 5) == crom.Status.ARGUMENT
    assert status_of(node.serve, AddTwoInts, '/add', options=3) == crom.Status.ARGUMENT
    assert crom.service('example_interfaces/srv/AddTwoInts') is AddTwoInts

    server = node.serve(AddTwoInts, '/add')
    client = node.client(AddTwoInts, '/add')
    assert status_of(client.call, AddTwoInts.Response(sum=1)) == crom.Status.MESSAGE
    assert status_of(client.call, 'two and three') == crom.Status.MESSAGE
    assert status_of(server.reply, crom.Ticket(1, 1), AddTwoInts.Request()) == crom.Status.MESSAGE
    assert status_of(server.reply, (1, 1), AddTwoInts.Response()) == crom.Status.ARGUMENT
    assert status_of(server.serve, None) == crom.Status.ARGUMENT
    assert status_of(client.wait, 'soon') == crom.Status.ARGUMENT
    # None of that used a number.
    assert client.call(AddTwoInts.Request(a=1, b=1)) == 1

    # An exception in the answer of one request is raised after the others are answered.
    client.call(AddTwoInts.Request(a=13, b=0))
    client.call(AddTwoInts.Request(a=2, b=2))

    def unlucky(request):
        if request.a == 13:
            raise ValueError('unlucky')
        return add(request)

    with pytest.raises(ValueError, match='unlucky'):
        server.serve(unlucky)
    assert client.take() == (1, AddTwoInts.Response(sum=2))
    assert client.take() == (3, AddTwoInts.Response(sum=4))
    assert client.take() is None
    # An answer of the wrong kind is no answer, and the next request is served.
    client.call(AddTwoInts.Request(a=1, b=1))
    client.call(AddTwoInts.Request(a=5, b=5))
    answers = iter(['five', AddTwoInts.Response(sum=10)])
    assert status_of(server.serve, lambda _request: next(answers)) == crom.Status.MESSAGE
    assert client.take() == (5, AddTwoInts.Response(sum=10))

    # A request that does not fit is refused and uses no number.
    tight = node.client(AddTwoInts, '/tight', crom.Options(capacity=16, fixed=True))
    assert status_of(tight.call, AddTwoInts.Request(a=1, b=2)) == crom.Status.TOO_LARGE

    # Closed, they refuse to work.
    server.close()
    client.close()
    assert status_of(server.take) == crom.Status.ARGUMENT
    assert status_of(client.call, AddTwoInts.Request()) == crom.Status.ARGUMENT
    assert status_of(client.server_ready) == crom.Status.ARGUMENT


def test_every_type_of_parameter_is_declared_read_and_changed(domain):
    node = domain.component('node')
    values = {
        'flag': True, 'count': 3, 'big': -2**63, 'speed': 1.5, 'frame': 'map',
        'blob': b'\x00\x07\xff', 'flags': [True, False, True], 'counts': [-1, 0, 1],
        'gains': [0.5, -1.0], 'mixed': [1, 2.5], 'names': ['one', 'two words', ''],
    }
    params = {name: node.param(name, value) for name, value in values.items()}
    for name, value in values.items():
        assert params[name].get() == value and params[name].value == value, name
        assert type(params[name].get()) is type(value), name
        assert params[name].name == name and not params[name].updated()
    assert all(isinstance(item, float) for item in params['mixed'].get())
    # A default that does not say its type needs to be told.
    assert status_of(node.param, 'empty', []) == crom.Status.ARGUMENT
    empty = node.param('empty', [], type='double_array')
    assert empty.get() == []
    empty.set([1, 2.5])
    assert empty.get() == [1.0, 2.5]

    changes = {
        'flag': False, 'count': -7, 'speed': 2, 'frame': 'odom', 'blob': b'', 'flags': [],
        'counts': [2**63 - 1], 'gains': (1, 2, 3), 'names': ['x'],
    }
    for name, value in changes.items():
        params[name].set(value)
    assert params['flag'].get() is False and params['count'].get() == -7
    assert params['speed'].get() == 2.0 and isinstance(params['speed'].get(), float)
    assert params['frame'].get() == 'odom' and params['blob'].get() == b''
    assert params['flags'].get() == [] and params['counts'].get() == [2**63 - 1]
    assert params['gains'].get() == [1.0, 2.0, 3.0] and params['names'].get() == ['x']
    assert not params['speed'].updated(), 'its own change is not news to the one who made it'
    node.serve_parameters()

    # A value of another type is refused where it is given, and nothing changes.
    wrong = {
        'flag': 1, 'count': 1.5, 'speed': 'fast', 'frame': 3, 'blob': 'text', 'flags': [1, 0],
        'counts': [1.5], 'gains': ['a'], 'names': [1], 'big': 2**63,
    }
    for name, value in wrong.items():
        before = params[name].get()
        assert status_of(params[name].set, value) == crom.Status.ARGUMENT, name
        assert params[name].get() == before, name
    assert status_of(params['frame'].set, 'a\0b') == crom.Status.ARGUMENT

    # A parameter outlives the handle of its component; closed, it refuses to work.
    speed = params['speed']
    node.close()
    assert speed.get() == 2.0
    speed.close()
    assert status_of(speed.get) == crom.Status.ARGUMENT
    assert status_of(speed.set, 1.0) == crom.Status.ARGUMENT


def test_what_was_declared_is_what_a_parameter_admits(domain):
    node = domain.component('node')
    speed = node.param('speed', 1.0, description='how fast', range=(0, 2))
    speed.set(2.0)
    assert status_of(speed.set, 2.5) == crom.Status.ARGUMENT
    assert status_of(speed.set, float('nan')) == crom.Status.ARGUMENT
    assert speed.get() == 2.0
    wheels = node.param('wheels', 4, read_only=True)
    assert status_of(wheels.set, 3) == crom.Status.ARGUMENT
    assert wheels.get() == 4

    # Declared again the same way: another handle of the same parameter, with its value.
    assert node.param('speed', 0.25, range=(0, 2)).get() == 2.0
    # What cannot be declared: again with other limits or as another type.
    assert status_of(node.param, 'speed', 1.0) == crom.Status.ARGUMENT
    assert status_of(node.param, 'speed', 'fast', range=(0, 2)) == crom.Status.ARGUMENT
    for bad in ('', 'two words', '.x', 'a/b'):
        assert status_of(node.param, bad, 1.0) == crom.Status.ARGUMENT, bad
    assert status_of(node.param, 7, 1.0) == crom.Status.ARGUMENT
    assert status_of(node.param, 'far', 9.0, range=(0, 2)) == crom.Status.ARGUMENT
    assert status_of(node.param, 'upside_down', 1.5, range=(2, 1)) == crom.Status.ARGUMENT
    assert status_of(node.param, 'limits', 1.0, range=(0,)) == crom.Status.ARGUMENT
    assert status_of(node.param, 'limits', 1.0, range='ab') == crom.Status.ARGUMENT
    assert status_of(node.param, 'kind', 1.0, type='number') == crom.Status.ARGUMENT
    assert status_of(node.param, 'kind', 'text', type='double') == crom.Status.ARGUMENT
    assert status_of(node.param, 'thing', object()) == crom.Status.ARGUMENT
    assert status_of(node.param, 'thing', None) == crom.Status.ARGUMENT
    assert status_of(node.param, 'words', 'x', description=3) == crom.Status.ARGUMENT
    # None of them was left half declared.
    assert node.param('far', 1.0, range=(0, 2)).get() == 1.0
    assert node.param('kind', 2, type='double').get() == 2.0


def test_a_step_reads_a_parameter_like_an_input(domain):
    node = domain.component('node')
    speed = node.param('speed', 1.0)
    seen = []

    def step(cycle):
        seen.append(speed.get())
        if cycle.number == 2:
            speed.set(3.0)

    report = node.run(step, period=0.001, max_cycles=5, handle_signals=False)
    assert report.steps == 5
    assert seen == [1.0, 1.0, 3.0, 3.0, 3.0]


T0, MS = crom.Time(1_000_000_000_000), crom.Duration(0.001)


def test_what_one_component_tells_another_finds(domain):
    told = domain.component('teller').tf_broadcaster()
    tf = domain.component('asker').tf()
    # Nothing is known: a lookup gives nothing and says why, at once.
    assert tf.at('odom', 'base', T0) is None
    assert "'odom' does not exist" in tf.why

    told.send_static('base', 'laser', crom.Transform.from_translation(0.5, 0, 0))
    for i in range(11):
        told.send('odom', 'base', T0 + i * 10 * MS, crom.Transform.from_xy_yaw(0.1 * i, 0.0, 0.0))
    tf.update()

    # Between two transforms, through the fixed one.
    found = tf.at('odom', 'laser', T0 + 55 * MS)
    assert tf.why == ''
    assert found.transform.translation == pytest.approx((1.05, 0.0, 0.0))
    assert (found.stamp, found.extrapolated) == (T0 + 55 * MS, False)

    # A little ahead: a guess, and it says so. Too far ahead, or too old: nothing.
    found = tf.at('odom', 'base', T0 + 120 * MS)
    assert found.transform.translation[0] == pytest.approx(1.2) and found.extrapolated is True
    assert tf.at('odom', 'base', T0 + 200 * MS) is None and 'the future' in tf.why
    assert tf.at('odom', 'base', T0 - MS) is None and 'the past' in tf.why

    # Without guessing it is tf2.
    tf.set_future_extrapolation(0)
    assert tf.at('odom', 'base', T0 + 101 * MS) is None
    tf.set_future_extrapolation(1.0)
    tf.set_extrapolation_window(0.02)
    assert tf.at('odom', 'base', T0 + 1000 * MS).transform.translation[0] == pytest.approx(10.0)

    # The latest, the other way round, and through a frame that stands still.
    found = tf.latest('laser', 'odom')
    assert found.transform.translation[0] == pytest.approx(-1.5) and found.stamp == T0 + 100 * MS
    found = tf.at_through('laser', T0 + 100 * MS, 'laser', T0, 'odom')
    assert found.transform.translation[0] == pytest.approx(-1.0)
    assert tf.latest('odom', 'nowhere') is None and "'nowhere' does not exist" in tf.why


def test_misuse_of_transforms_is_an_error_not_a_lookup_that_found_nothing(domain):
    told = domain.component('teller').tf_broadcaster()
    tf = domain.component('asker').tf()
    good = crom.Transform()
    assert status_of(tf.set_future_extrapolation, -0.1) == crom.Status.ARGUMENT
    assert status_of(tf.set_future_extrapolation, 'soon') == crom.Status.ARGUMENT
    assert status_of(tf.set_extrapolation_window, 0) == crom.Status.ARGUMENT
    assert status_of(tf.set_cache, 0) == crom.Status.ARGUMENT
    assert status_of(tf.set_cache, True) == crom.Status.ARGUMENT
    tf.set_cache(30)
    for arguments in (('odom', 'base', 1.5), ('odom', 'base', None), ('odom', 'base', True),
                      (7, 'base', T0), ('odom', b'base', T0), ('od\0om', 'base', T0),
                      ('odom', 'base', 2**63)):
        assert status_of(tf.at, *arguments) == crom.Status.ARGUMENT
    assert status_of(tf.latest, 'odom', None) == crom.Status.ARGUMENT
    assert status_of(tf.at_through, 'a', T0, 'b', T0, 3) == crom.Status.ARGUMENT

    assert status_of(told.send, 'odom', 'base', T0, (1, 2, 3)) == crom.Status.ARGUMENT
    assert status_of(told.send, 'odom', 'base', T0, None) == crom.Status.ARGUMENT
    assert status_of(told.send, 'odom', 'base', 0.5, good) == crom.Status.ARGUMENT
    assert status_of(told.send, 'odom', 'odom', T0, good) == crom.Status.ARGUMENT
    assert status_of(told.send, '', 'base', T0, good) == crom.Status.ARGUMENT
    assert status_of(told.send_static, 'odom', '', good) == crom.Status.ARGUMENT
    none = crom.Transform(rotation=(0, 0, 0, 0))
    assert status_of(told.send, 'odom', 'base', T0, none) == crom.Status.ARGUMENT
    assert status_of(told.send_static, 'odom', 'base', none) == crom.Status.ARGUMENT
    nan = crom.Transform((float('nan'), 0, 0))
    assert status_of(told.send, 'odom', 'base', T0, nan) == crom.Status.ARGUMENT
    for bad in ((1, 2), 'abc', None, (1, 2, 'x'), (True, 0, 0)):
        assert status_of(crom.Transform, bad) == crom.Status.ARGUMENT
    assert status_of(crom.Transform, (0, 0, 0), (0, 0, 1)) == crom.Status.ARGUMENT
    assert status_of(good.then, (0, 0, 0)) == crom.Status.ARGUMENT
    assert status_of(good.apply, (1, 2)) == crom.Status.ARGUMENT
    assert status_of(crom.Transform.from_xy_yaw, 'a', 0, 0) == crom.Status.ARGUMENT
    # None of it was told.
    tf.update()
    assert tf.at('odom', 'base', T0) is None
    # Closed, they say so.
    tf.close()
    told.close()
    assert status_of(tf.latest, 'odom', 'base') == crom.Status.ARGUMENT
    assert status_of(told.send, 'odom', 'base', T0, good) == crom.Status.ARGUMENT


def test_a_buffer_takes_what_its_component_knows(domain):
    told = domain.component('teller').tf_broadcaster()
    tf = domain.component('asker').tf()
    other = domain.component('other').tf()
    here = crom.Transform.from_translation(1, 2, 0)
    assert tf.set('map', 'odom', T0, here)
    assert tf.set_static('base', 'laser', crom.Transform.from_translation(0.2, 0, 0))
    assert tf.latest('map', 'odom').transform.translation == pytest.approx((1.0, 2.0, 0.0))
    assert tf.latest('base', 'laser').transform.translation == pytest.approx((0.2, 0.0, 0.0))
    # Only this buffer knows: nothing was published.
    other.update()
    assert other.latest('map', 'odom') is None
    # What comes on /tf joins it.
    told.send('odom', 'base', T0, crom.Transform.from_translation(1, 0, 0))
    tf.update()
    assert tf.at('map', 'laser', T0).transform.translation == pytest.approx((2.2, 2.0, 0.0))
    # Not kept: no rotation, its own parent, older than the cache.
    assert not tf.set('map', 'odom', T0, crom.Transform((0, 0, 0), (0, 0, 0, 0)))
    assert not tf.set('map', 'map', T0, here)
    assert not tf.set('map', 'odom', T0 - crom.Duration(60), here)
    assert status_of(tf.set, 'map', 'odom', 1.5, here) == crom.Status.ARGUMENT
    assert status_of(tf.set, 'map', 'odom', T0, None) == crom.Status.ARGUMENT
    assert status_of(tf.set_static, 7, 'odom', here) == crom.Status.ARGUMENT


def test_a_component_takes_its_parameters_from_the_arguments_it_is_given(domain, monkeypatch):
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '6')
    fast = crom.Component('fast', arguments=['prog', '--ros-args', '-p', 'max_speed:=2.5'])
    slow = crom.Component(
        'slow', arguments=['prog', '--ros-args', '-p', 'max_speed:=0.25', '-p', 'fast:label:=x'])
    bare = crom.Component('bare', arguments=[])
    assert fast.param_given('max_speed') and slow.param_given('max_speed')
    assert not slow.param_given('label') and not bare.param_given('max_speed')
    assert fast.param('max_speed', 1.0).get() == 2.5
    assert slow.param('max_speed', 1.0).get() == 0.25
    assert bare.param('max_speed', 1.0).get() == 1.0
    # A required one: given, its value; not given, the component cannot have it.
    assert fast.param('max_speed', 0.0, required=True).get() == 2.5
    with pytest.raises(crom.Error) as caught:
        bare.param('radius', 0.0, required=True)
    assert '-p radius:=<value>' in str(caught.value)
    for wrong in ('prog -p a:=1', b'prog', [7], ['pr\0og']):
        with pytest.raises(crom.Error) as caught:
            crom.Component('wrong', arguments=wrong)
        assert caught.value.status == crom.Status.ARGUMENT
    with pytest.raises(crom.Error) as caught:
        crom.Component('wrong', arguments=[], domain_id=6)
    assert caught.value.status == crom.Status.ARGUMENT
    with pytest.raises(crom.Error) as caught:
        crom.Component('broken', arguments=['prog', '--ros-args', '--params-file', '/nonexistent/p.yaml'])
    assert 'p.yaml' in str(caught.value)


def test_a_parameter_nobody_gave_is_not_given(domain):
    node = domain.component('node')
    assert not node.param_given('max_speed')
    node.param('max_speed', 1.0)
    assert not node.param_given('max_speed')
    assert status_of(node.param_given, 7) == crom.Status.ARGUMENT


def test_the_whole_configuration_of_a_component_can_be_read(domain):
    node = domain.component('node')
    assert node.param_names() == []
    assert node.param_values() == {}
    speed = node.param('speed', 1.5)
    node.param('flag', True)
    node.param('count', 3)
    node.param('frame', 'map')
    node.param('raw', b'\x00\xff')
    node.param('controller.gains', [1.0, 0.5])
    names = node.param('names', ['a', 'b c'])
    assert node.param_names() == [
        'controller.gains', 'count', 'flag', 'frame', 'names', 'raw', 'speed']
    values = node.param_values()
    assert values == {
        'controller.gains': [1.0, 0.5], 'count': 3, 'flag': True, 'frame': 'map',
        'names': ['a', 'b c'], 'raw': b'\x00\xff', 'speed': 1.5}
    assert type(values['flag']) is bool and type(values['count']) is int
    # The values of now, every time.
    speed.set(0.25)
    names.set(['z'])
    values = node.param_values()
    assert (values['speed'], values['names']) == (0.25, ['z'])


def test_frozen_parameters_do_not_change_until_they_are_let_go(domain):
    node = domain.component('node')
    speed = node.param('speed', 1.5)
    node.unfreeze_parameters()
    speed.set(1.0)
    node.freeze_parameters('the configuration is signed')
    with pytest.raises(crom.Error) as refused:
        speed.set(2.0)
    assert refused.value.status == crom.Status.ARGUMENT
    assert 'cannot be changed: the configuration is signed' in str(refused.value)
    assert speed.get() == 1.0
    assert node.param_values() == {'speed': 1.0}
    late = node.param('late', 1)
    assert status_of(late.set, 2) == crom.Status.ARGUMENT
    assert status_of(node.freeze_parameters, 7) == crom.Status.ARGUMENT
    node.unfreeze_parameters()
    speed.set(2.0)
    late.set(2)
    assert (speed.get(), late.get()) == (2.0, 2)


def test_the_cycles_take_the_transforms_in_and_hold_them_still(domain):
    told = domain.component('teller').tf_broadcaster()
    asker = domain.component('asker')
    tf = asker.tf()
    seen = []
    told.send('odom', 'base', T0, crom.Transform.from_translation(1, 0, 0))

    def step(cycle):
        # What is told during the step is for the next cycle.
        told.send(
            'odom', 'base', T0 + crom.Duration(nanoseconds=cycle.number), crom.Transform.from_translation(cycle.number + 1, 0, 0))
        seen.append(tf.latest('odom', 'base').transform.translation[0])

    report = asker.run(step, period=0.001, max_cycles=3, handle_signals=False)
    assert report.steps == 3
    assert seen == [1.0, 2.0, 3.0]


def test_the_time_is_the_one_of_the_domain(domain):
    node = domain.component('node')
    assert abs(node.now().nanoseconds - time.time_ns()) < 1_000_000_000
    seen = []
    node.run(lambda cycle: seen.append(cycle.now.nanoseconds), period=0.001, max_cycles=1,
             handle_signals=False)
    assert abs(seen[0] - time.time_ns()) < 5_000_000_000
    node.close()
    assert status_of(node.now) == crom.Status.ARGUMENT


def test_transforms_compose_undo_and_move_points():
    quarter = 1.5707963267948966
    a = crom.Transform.from_xy_yaw(1.0, 0.0, quarter)
    b = crom.Transform.from_translation(2, 0, 0)
    ab = a.then(b)
    assert ab.translation == pytest.approx((1.0, 2.0, 0.0))
    assert ab.yaw == pytest.approx(quarter)
    same = ab.then(ab.inverse())
    assert same.translation == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert same.yaw == pytest.approx(0.0, abs=1e-12)
    assert a.apply((1, 0, 0)) == pytest.approx((1.0, 1.0, 0.0))
    assert crom.Transform() == crom.Transform((0, 0, 0), (0, 0, 0, 1))
    assert crom.Transform().yaw == 0.0


Fibonacci = crom.action('example_interfaces/action/Fibonacci')


def fibonacci_step(server, sequence):
    """One step of a server that pursues one goal at a time: a number per step."""
    goal = server.goal()
    if goal is None:
        return
    if server.started:
        sequence[:] = [0, 1]
    if server.stop_requested():
        server.canceled(Fibonacci.Result(sequence=sequence))
    elif len(sequence) >= goal.order + 2:
        server.succeed(Fibonacci.Result(sequence=sequence))
    else:
        sequence.append(sequence[-1] + sequence[-2])
        server.feedback(Fibonacci.Feedback(sequence=sequence))


def test_an_action_with_several_goals_at_once(domain):
    node = domain.component('node')
    server = node.serve_action_goals(Fibonacci, '/fibonacci')
    assert server.action is Fibonacci
    clients = [node.action_client(Fibonacci, '/fibonacci') for _ in range(3)]
    assert server.take_goal() is None and server.pursued() == []
    for client, order in zip(clients, [3, 5, -1]):
        client.send(Fibonacci.Goal(order=order))

    # Three goals asked for, in order: the ones with a sense are taken.
    server.poll()
    taken = []
    while (asked := server.take_goal()) is not None:
        goal_id, goal = asked
        taken.append((goal_id, goal.order))
        if goal.order >= 0:
            server.accept(goal_id)
        else:
            server.reject(goal_id)
    assert [order for _, order in taken] == [3, 5, -1]
    (three, _), (five, _), (wrong, _) = taken
    assert len(three) == 16
    assert server.status(three) == 'executing' and server.status(wrong) == 'unknown'
    assert sorted(server.pursued()) == sorted([three, five])
    assert status_of(clients[2].result) == crom.Status.UNANSWERED

    # News for each goal reach its own client.
    server.feedback(three, Fibonacci.Feedback(sequence=[0, 1, 1]))
    assert clients[0].feedback().sequence == [0, 1, 1]
    assert clients[1].feedback() is None

    # One asked to stop: the server is told which, and says how it ended.
    clients[1].stop()
    server.poll()
    assert server.take_cancel() == five and server.take_cancel() is None
    assert server.status(five) == 'canceling'
    server.canceled(five, Fibonacci.Result(sequence=[0, 1]))
    server.succeed(three, Fibonacci.Result(sequence=[0, 1, 1, 2]))
    server.poll()
    first, second = clients[0].result(), clients[1].result()
    assert (first.status, first.result.sequence) == ('succeeded', [0, 1, 1, 2])
    assert (second.status, second.result.sequence) == ('canceled', [0, 1])
    assert server.pursued() == [] and server.status(three) == 'succeeded'

    # Misuse is refused.
    assert status_of(server.accept, b'short') == crom.Status.ARGUMENT
    assert status_of(server.feedback, three, Fibonacci.Result()) == crom.Status.MESSAGE
    assert status_of(server.feedback, wrong, Fibonacci.Feedback()) != 0


def test_an_action_one_goal_at_a_time_and_nothing_to_keep_track_of(domain):
    node = domain.component('node')
    client = node.action_client(Fibonacci, '/fibonacci')
    assert not client.server_ready() and client.name == '/fibonacci'
    server = node.serve_action(Fibonacci, '/fibonacci', accept=lambda goal: goal.order >= 0)
    assert client.server_ready()
    assert server.action is Fibonacci and client.action is Fibonacci
    sequence = []
    # Nothing to do, and nothing that can be said about no goal.
    assert server.goal() is None and not server.started and not server.stop_requested()
    assert status_of(server.feedback, Fibonacci.Feedback()) == crom.Status.MESSAGE
    assert status_of(server.succeed, Fibonacci.Result()) == crom.Status.MESSAGE
    assert not client.busy and client.feedback() is None and client.result() is None
    client.stop()

    # A goal: sent, followed step by step, and reached.
    client.send(Fibonacci.Goal(order=3))
    assert client.busy
    seen, ended = [], None
    for _ in range(20):
        fibonacci_step(server, sequence)
        news = client.feedback()
        if news is not None:
            seen.append(len(news.sequence))
        ended = client.result()
        if ended is not None:
            break
    assert seen == [3, 4, 5]
    assert ended == crom.Outcome('succeeded', Fibonacci.Result(sequence=[0, 1, 1, 2, 3]))
    assert not client.busy and client.result() is None

    # A goal the server does not take never reaches its step.
    client.send(Fibonacci.Goal(order=-1))
    fibonacci_step(server, sequence)
    assert server.goal() is None
    assert status_of(client.result) == crom.Status.UNANSWERED

    # Stopped by whoever asked for it.
    client.send(Fibonacci.Goal(order=30))
    fibonacci_step(server, sequence)
    fibonacci_step(server, sequence)
    client.stop()
    fibonacci_step(server, sequence)
    ended = None
    for _ in range(5):
        server.goal()
        ended = ended or client.result()
    assert ended == crom.Outcome('canceled', Fibonacci.Result(sequence=[0, 1, 1, 2]))

    # A newer goal takes the place of the one in progress, which is given up.
    other = node.action_client('example_interfaces/action/Fibonacci', '/fibonacci')
    client.send(Fibonacci.Goal(order=30))
    fibonacci_step(server, sequence)
    other.send(Fibonacci.Goal(order=1))
    first = second = None
    for _ in range(20):
        fibonacci_step(server, sequence)
        first = first or client.result()
        second = second or other.result()
    assert first.status == 'aborted'
    assert second == crom.Outcome('succeeded', Fibonacci.Result(sequence=[0, 1, 1]))

    # What is wrong is said where it is done.
    assert status_of(client.send, Fibonacci.Result()) == crom.Status.MESSAGE
    assert status_of(client.send, 'ten') == crom.Status.MESSAGE
    client.send(Fibonacci.Goal(order=5))
    fibonacci_step(server, sequence)
    assert status_of(server.feedback, Fibonacci.Result()) == crom.Status.MESSAGE
    assert status_of(server.succeed, 'done') == crom.Status.MESSAGE
    assert server.goal() is not None, 'the goal goes on'
    for bad in ('std_msgs/msg/String', 'example_interfaces/action/Fibonacci_Goal', '', 'x'):
        assert status_of(crom.action, bad) == crom.Status.TYPE
    assert status_of(crom.action, 3) == crom.Status.ARGUMENT
    assert status_of(node.serve_action, String, '/x') == crom.Status.ARGUMENT
    assert status_of(node.serve_action, Fibonacci, 'not a name') == crom.Status.NAME
    assert status_of(node.serve_action, Fibonacci, '/x', accept=3) == crom.Status.ARGUMENT
    assert status_of(node.serve_action, Fibonacci, '/x', when_busy='wait') == crom.Status.ARGUMENT
    assert status_of(node.action_client, None, '/x') == crom.Status.ARGUMENT
    rejecting = node.serve_action(Fibonacci, '/busy', when_busy='reject')
    one, two = node.action_client(Fibonacci, '/busy'), node.action_client(Fibonacci, '/busy')
    one.send(Fibonacci.Goal(order=2))
    rejecting.goal()
    two.send(Fibonacci.Goal(order=1))
    rejecting.goal()
    assert status_of(two.result) == crom.Status.UNANSWERED


def test_asking_for_a_goal_all_in_one_but_never_in_a_step(domain):
    node = domain.component('node')
    client = node.action_client(Fibonacci, '/fibonacci')
    # Nobody serves: said after the time given, not for ever.
    assert status_of(client.ask, Fibonacci.Goal(order=1), 0.06) == crom.Status.UNANSWERED
    assert status_of(client.ask, Fibonacci.Goal(order=1), 1, 'news') == crom.Status.ARGUMENT
    stop = threading.Event()

    def work():
        with domain.component('server') as other:
            server = other.serve_action(Fibonacci, '/fibonacci', accept=lambda g: g.order >= 0)
            sequence = []

            def step(cycle):
                if stop.is_set():
                    cycle.stop()
                fibonacci_step(server, sequence)

            other.run(step, period=0.002, handle_signals=False)
            server.close()

    worker = threading.Thread(target=work)
    worker.start()
    try:
        lengths = []
        outcome = client.ask(
            Fibonacci.Goal(order=6), 20, lambda news: lengths.append(len(news.sequence)))
        assert outcome == crom.Outcome(
            'succeeded', Fibonacci.Result(sequence=[0, 1, 1, 2, 3, 5, 8, 13]))
        assert lengths and lengths[-1] == 8 and lengths == sorted(lengths)
        # Not taken, and too slow for the time given: both said, and the slow one stopped.
        assert status_of(client.ask, Fibonacci.Goal(order=-1), 20) == crom.Status.UNANSWERED
        assert status_of(client.ask, Fibonacci.Goal(order=40), 0.03) == crom.Status.UNANSWERED
        assert client.ask(Fibonacci.Goal(order=0), 20).result.sequence == [0, 1]

        # In a step waiting is refused, and nothing is sent: send, and look later.
        seen = {}

        def step(cycle):
            if cycle.number == 1:
                seen['refused'] = status_of(client.ask, Fibonacci.Goal(order=3), 20)
                assert not client.busy
                client.send(Fibonacci.Goal(order=3))
            outcome = client.result()
            if outcome is not None:
                seen['outcome'] = outcome
                cycle.stop()

        node.run(step, period=0.002, max_cycles=500, handle_signals=False)
        assert seen['refused'] == crom.Status.WOULD_BLOCK
        assert seen['outcome'].result.sequence == [0, 1, 1, 2, 3]
    finally:
        stop.set()
        worker.join()



def test_components_are_rewired_from_outside(domain, monkeypatch):
    # crom.remote looks at the domain of the variables of the process.
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    component = domain.component('listener')
    reader = component.connect_in(String, '/chatter')
    stop = threading.Event()

    def read():
        while not stop.is_set():
            reader.get()
            time.sleep(0.001)

    thread = threading.Thread(target=read)
    thread.start()
    try:
        [found] = crom.remote.ports()
        assert found.node == '/listener' and found.pid == os.getpid() and found.machine
        assert found.ports == (crom.remote.Port(False, '/chatter', '/chatter', 'std_msgs/msg/String'),)
        # Checked first (D-149): what would change, and nothing changed.
        assert crom.remote.check('/listener', {'/chatter': '/other'}) == \
            [crom.remote.Remapped(False, '/chatter', '/chatter', '/other')]
        assert crom.remote.ports()[0].ports[0].current == '/chatter'
        with pytest.raises(crom.Error, match='it would not be done: /nothing:=/x'):
            crom.remote.check('/listener', {'/nothing': '/x'})
        assert status_of(crom.remote.check, '/listener', {'/chatter': '/x'}, -1) == crom.Status.ARGUMENT
        assert crom.remote.check('/listener', []) == []
        done = crom.remote.remap('/listener', {'/chatter': '/other'})
        assert done == [crom.remote.Remapped(False, '/chatter', '/chatter', '/other')]
        assert crom.remote.ports()[0].ports[0].current == '/other'
        # Pairs too; and by the name it points at now.
        assert crom.remote.remap('listener', [('/other', '/third')])[0].now == '/third'
        assert crom.remote.reset('/listener')[0].now == '/chatter'
        assert crom.remote.reset('/listener') == []
        # What cannot be done raises, says why, and changes nothing.
        with pytest.raises(crom.Error) as caught:
            crom.remote.remap('/listener', {'/nothing': '/x'})
        assert '/listener has no port /nothing' in str(caught.value)
        assert status_of(crom.remote.remap, '/ghost', {'/a': '/b'}) == crom.Status.NAME
        # What is not a rule is refused here; whether names make sense, the core says.
        for bad in [[('/a',)], [1], {'/a': 3}, {None: '/x'}]:
            assert status_of(crom.remote.remap, '/listener', bad) == crom.Status.ARGUMENT
        for bad in [{'/chatter': 'b c'}, {'': '/x'}]:
            assert status_of(crom.remote.remap, '/listener', bad) not in (crom.Status.ARGUMENT, 0)
        assert crom.remote.remap('/listener', {}) == []
        for when_ready, timeout in [(-1, 5.0), ('x', 5.0), (None, float('nan')), (None, True), (None, -0.5)]:
            assert status_of(crom.remote.remap, '/listener', {'/chatter': '/x'}, when_ready, timeout) == \
                crom.Status.ARGUMENT
        with pytest.raises(crom.Error, match='timeout cannot be negative'):
            crom.remote.reset('/listener', -1)
        assert status_of(crom.remote.reset, 3) == crom.Status.ARGUMENT
        assert crom.remote.ports()[0].ports[0].current == '/chatter'
    finally:
        stop.set()
        thread.join()


def test_ctrl_c_ends_a_wait_in_the_library_at_once(domain):
    # The wait is the core's (crom_client_ask): Python runs its handlers only between
    # calls, so the library takes the signal meanwhile and the wait ends; it is raised as
    # Python would, and the interpreter has its handlers back.
    import os
    import signal
    import threading
    node = domain.component('asker')
    client = node.client(AddTwoInts, '/nobody_serves')
    before = signal.getsignal(signal.SIGINT)
    threading.Timer(0.2, os.kill, (os.getpid(), signal.SIGINT)).start()
    started = time.monotonic()
    with pytest.raises(KeyboardInterrupt):
        client.ask(AddTwoInts.Request(a=1, b=2), timeout=30.0)
    assert 0.15 < time.monotonic() - started < 2.0
    assert signal.getsignal(signal.SIGINT) is before
    assert crom.why() is None
    # Without a signal it waits its time, and says nobody serves.
    with pytest.raises(crom.Error) as caught:
        client.ask(AddTwoInts.Request(a=1, b=2), timeout=0.1)
    assert caught.value.status == crom.Status.UNANSWERED


def test_run_with_an_activity_a_chain_a_shared_value_and_a_mailbox(domain):
    system, worker = domain.component('system'), domain.component('worker')
    speed = crom.Shared('speed', String, capacity=64)
    notices = crom.Mailbox('notices', String, 4, size=64)
    writer, reader = speed.writer(), speed.reader()
    sender, receiver = notices.sender(), notices.receiver()
    counts = {'planned': 0, 'controlled': 0, 'braked': 0, 'changed_inside': 0}
    transitions, threads = [], set()

    def plan(cycle):
        writer.publish(String(data=str(cycle.number)))
        if cycle.number == 3:
            assert sender.send(String(data='brake'))
        threads.add(threading.get_ident())
        counts['planned'] += 1
        if counts['planned'] >= 30:
            cycle.stop()

    def control(cycle):
        for notice in receiver.drain():
            assert notice.data == 'brake'
            counts['braked'] += 1
        first = reader.get()
        time.sleep(0.0002)
        if (first and first.data) != (reader.get() and reader.get().data):
            counts['changed_inside'] += 1
        threads.add(threading.get_ident())
        counts['controlled'] += 1

    planner = system.activity('plan', plan, period=0.005, inputs=[writer, sender])
    assert planner.name == 'plan'
    chain = crom.Chain('control', period=0.001).add(worker, control, [reader, receiver])
    assert (chain.name, len(chain)) == ('control', 1)
    system.on_transition = lambda t: transitions.append(t)
    reports = crom.run(system, chain)
    assert [r.stop for r in reports.activities] == [crom.Stop.STEP]
    (whole, stages), = reports.chains
    assert whole.stop == crom.Stop.TOGETHER and len(stages) == 1
    assert stages[0].steps == counts['controlled'] > 30
    assert counts['planned'] == 30 and counts['braked'] == 1
    assert counts['changed_inside'] == 0, 'a shared value changed inside a step'
    assert transitions == ['configure', 'activate']
    # Two threads made by the core, none of them this one.
    assert len(threads) == 2 and threading.get_ident() not in threads


def test_outputs_belong_to_their_activity_and_exceptions_leave_run(domain):
    component = domain.component('robot')
    out = component.connect_out(String, '/owned')
    refused = []

    def other(cycle):
        try:
            out.set(String(data='not mine'))
        except crom.Error as error:
            refused.append(error.status)
        if len(refused) >= 3:
            cycle.stop()

    owner = component.activity('owner', lambda c: out.set(String(data='mine')), period=0.001, inputs=[out])
    component.activity('other', other, period=0.002)
    crom.run(component)
    assert refused == [crom.Status.ACTIVITY] * 3

    # What a step raises ends the run and leaves it as it was raised.
    def failing(cycle):
        raise LookupError('on purpose')

    with pytest.raises(LookupError, match='on purpose'):
        component.activity('failing', failing, period=0.001)
        crom.run(component)

    # What is not a component, an activity or a chain: refused, and so is nothing at all.
    assert status_of(crom.run, component, 'owner') == crom.Status.ARGUMENT
    assert status_of(crom.run, 'robot') == crom.Status.ARGUMENT
    assert status_of(crom.run) == crom.Status.ARGUMENT
    # An activity of a component runs with its component (D-161).
    assert status_of(crom.run, owner) == crom.Status.ARGUMENT
    # What makes no sense is said when the activity is made.
    assert status_of(component.activity, 'no spaces', lambda c: None, hz=1.0) == crom.Status.ARGUMENT
    assert status_of(component.activity, 'x', 'not callable', hz=1.0) == crom.Status.ARGUMENT
    assert status_of(component.activity, 'x', lambda c: None) == crom.Status.ARGUMENT
    assert status_of(component.activity, 'x', lambda c: None, hz=1.0, inputs=[3]) == crom.Status.ARGUMENT


def test_a_chain_runs_alone_and_sequences_go_through_the_core(domain):
    a, b = domain.component('a'), domain.component('b')
    order = []
    chain = crom.Chain('pair', period=0.001, max_cycles=5)
    chain.add(a, lambda cycle: order.append(('a', cycle.number)))
    chain.add(b, lambda cycle: order.append(('b', cycle.number)), hz=500.0)
    whole, stages = chain.run_alone(handle_signals=False)
    assert (whole.stop, whole.steps) == (crom.Stop.MAX_CYCLES, 5)
    assert [s.steps for s in stages] == [5, 3]
    assert order[:3] == [('a', 1), ('b', 1), ('a', 2)]
    # A chain takes a name and a schedule.
    assert status_of(crom.Chain, 3, hz=1.0) == crom.Status.ARGUMENT
    assert status_of(crom.Chain, 'fine') == crom.Status.ARGUMENT
    # Alone, an empty chain runs its cycles like an empty sequence; crom.run refuses it.
    assert crom.Chain('empty', hz=1000.0, max_cycles=3).run_alone(handle_signals=False)[0].steps == 3
    assert status_of(crom.run, a, crom.Chain('empty', hz=1.0)) == crom.Status.ARGUMENT
    assert status_of(chain.add, 'a', lambda c: None) == crom.Status.ARGUMENT


def _triggered_cycles(domain, raise_in, cycles, at_most=None):
    """Cycles of a sequence (counted by its first stage) in which its second one ran.

    The first raises a trigger in the cycles of `raise_in`; the second runs every hour by
    the clock (once, in its first cycle) and on the trigger.
    """
    a, b = domain.component('a'), domain.component('b')
    now, ran = [0], []
    sequence = crom.Sequence()
    news = sequence.trigger('news')
    assert news.name == 'news'

    def raising(cycle):
        now[0] = cycle.number
        if cycle.number in raise_in:
            news.raise_()

    sequence.add(a, raising, raises=[news])
    sequence.add(b, lambda cycle: ran.append(now[0]), period=3600.0, on=[news], at_most=at_most)
    whole, stages = sequence.run(period=0.01, max_cycles=cycles, handle_signals=False)
    assert whole.steps == cycles and stages[1].steps == len(ran)
    return ran


def test_a_stage_runs_in_the_cycle_a_stage_before_it_raises_its_trigger(domain):
    assert _triggered_cycles(domain, [], 10) == [1]


def test_a_stage_runs_for_each_trigger_raised(domain):
    assert _triggered_cycles(domain, [4, 5, 9], 12) == [1, 4, 5, 9]


def test_a_stage_runs_for_triggers_at_most_as_often_as_it_says(domain):
    # Raised in every cycle from the second; at most every 4 cycles (25 Hz at 10 ms). The
    # last one waits and is served in 13, though nothing is raised then.
    assert _triggered_cycles(domain, range(2, 13), 14, at_most=25.0) == [1, 5, 9, 13]


def _publish_later(component, topic, after):
    """Publishes one message on `topic` from another thread, `after` seconds from now."""
    out = component.connect_out(String, topic)

    def later():
        time.sleep(after)
        out.set(String(data='news'))

    thread = threading.Thread(target=later)
    thread.start()
    return thread, out


# D-156: a stage on a trigger by data runs as soon as the data comes, between the cycles
# of its sequence; the step is told which topic brought it.
def test_a_stage_runs_as_soon_as_data_comes_on_a_trigger_by_data(domain):
    writer, listener = domain.component('writer'), domain.component('listener')
    sequence = crom.Sequence()
    data = sequence.trigger_on('data', ['/news', '/other'])
    assert isinstance(data, crom.DataTrigger) and data.topics == ('/news', '/other')
    assert status_of(data.raise_) == crom.Status.ARGUMENT
    assert not data.fired() and not data.has_new('/news'), 'nothing before it runs'
    told = []

    def listen(cycle):
        told.append((time.monotonic(), data.fired(), data.has_new('/news'), data.has_new(0),
                     data.has_new('/other'), data.has_new('/nowhere'), data.has_new(70)))

    sequence.add(listener, listen, period=3600.0, on=[data], at_most=100.0)
    thread, _out = _publish_later(writer, '/news', 0.25)
    published = time.monotonic() + 0.25
    sequence.run(period=0.2, max_cycles=4, handle_signals=False)
    thread.join()
    runs = [t for t in told if t[1]]
    assert len(runs) == 1, told
    when, _, by_name, by_place, other, nowhere, far = runs[0]
    assert by_name and by_place and not other and not nowhere and not far
    # Seen at once, not at the next cycle of the clock (up to 0.2 s later).
    assert when - published < 0.1, when - published


# D-162: a trigger on inputs made with none watches what it is given later.
def test_a_trigger_on_ports_made_empty_watches_what_it_is_given_later(domain):
    writer, listener = domain.component('writer'), domain.component('listener')
    late = listener.connect_in(String, '/late')
    chain = crom.Chain('late', period=0.25, max_cycles=3)
    data = chain.trigger_on_ports('data', [])
    fired = []
    chain.add(listener, lambda cycle: fired.append(data.fired()), period=3600.0, on=[data], at_most=100.0)

    def give_later():
        time.sleep(0.25)
        data.watch([late])

    giver = threading.Thread(target=give_later)
    giver.start()
    thread, _out = _publish_later(writer, '/late', 0.35)
    chain.run_alone(handle_signals=False)
    giver.join()
    thread.join()
    assert fired.count(True) == 1, fired
    assert data.topics == ('/late',)


# D-162: a trigger on inputs the stage does not own follows them when they move.
def test_a_trigger_on_ports_follows_an_input_that_moves(domain):
    writer, listener = domain.component('writer'), domain.component('listener')
    news = listener.connect_in(String, '/news')
    chain = crom.Chain('ports', period=0.3, max_cycles=3)
    data = chain.trigger_on_ports('data', [news])
    assert isinstance(data, crom.DataTrigger) and data.topics == ('/news',)
    fired = []

    def listen(cycle):
        if data.fired():
            fired.append((data.has_new(0), data.has_new('/moved')))
        # The first message moves the input, as a program may.
        if news.updated() and news.topic == '/news':
            news.remap('/moved')

    chain.add(listener, listen, period=3600.0, on=[data], at_most=100.0)
    first, _a = _publish_later(writer, '/news', 0.25)
    second, _b = _publish_later(writer, '/moved', 0.5)
    chain.run_alone(handle_signals=False)
    first.join()
    second.join()
    assert fired == [(True, False), (True, True)], fired
    assert data.topics == ('/moved',)
    assert crom.Sequence().trigger_on_ports('none yet', []).topics == ()
    assert status_of(crom.Sequence().trigger_on('names', ['/n']).watch, [news]) == crom.Status.ARGUMENT
    assert status_of(crom.Sequence().trigger_on_ports, 'names', ['/a']) == crom.Status.ARGUMENT
    twice = crom.Chain('twice', period=0.1, max_cycles=1)
    twice.add(listener, lambda cycle: None, period=3600.0, on=[twice.trigger_on_ports('t', [news, news])])
    assert status_of(twice.run_alone, handle_signals=False) == crom.Status.ARGUMENT


def test_a_stage_runs_on_the_data_of_its_own_inputs(domain):
    writer, listener = domain.component('writer'), domain.component('listener')
    scan = listener.connect_in(String, '/scan')
    got = []
    chain = crom.Chain('own', period=0.2, max_cycles=4)
    chain.add(listener, lambda cycle: got.append(scan.updated()), inputs=[scan], period=3600.0,
             on_new_data=True)
    assert chain.trigger_on('other', ['/x']).name == 'other'
    thread, _out = _publish_later(writer, '/scan', 0.25)
    # The other trigger is listened to by nobody: refused when the chain runs.
    assert status_of(chain.run_alone, handle_signals=False) == crom.Status.ARGUMENT
    thread.join()
    chain = crom.Chain('own', period=0.2, max_cycles=4)
    chain.add(listener, lambda cycle: got.append(scan.updated()), inputs=[scan], period=3600.0,
             on_new_data=True)
    thread, _out = _publish_later(writer, '/scan', 0.25)
    chain.run_alone(handle_signals=False)
    thread.join()
    assert got.count(True) >= 1, got
    # A list of topics that is not one.
    assert status_of(crom.Sequence().trigger_on, 'empty', []) == crom.Status.ARGUMENT
    assert status_of(crom.Sequence().trigger_on, 'numbers', [3]) == crom.Status.ARGUMENT


def test_a_trigger_is_raised_only_in_the_step_of_a_stage_that_declared_it(domain):
    a, b, c = (domain.component(n) for n in 'abc')
    sequence = crom.Sequence()
    news = sequence.trigger('news')
    # Before anything runs.
    assert status_of(news.raise_) == crom.Status.ARGUMENT
    refused, ran = [], []
    # A stage that did not declare it: refused, and nothing is raised.
    sequence.add(a, lambda cycle: refused.append(status_of(news.raise_)))
    sequence.add(b, lambda cycle: None, raises=[news])
    sequence.add(c, lambda cycle: ran.append(cycle.number), period=3600.0, on=[news])
    sequence.run(period=0.002, max_cycles=6, handle_signals=False)
    assert refused == [crom.Status.ARGUMENT] * 6
    assert ran == [1]
    # After the run.
    assert status_of(news.raise_) == crom.Status.ARGUMENT


def test_a_component_configures_itself_again_and_its_chains_go_on(domain):
    system, planner = domain.component('system'), domain.component('planner')
    planned = []
    planner.follow_with(system, planned.append)
    rate = system.param('rate', 20.0)
    asked, slow, fast, changed = [], [], [], []

    def again():
        for name in ('deactivate', 'cleanup'):
            assert system.transition(name)
        rate.set(100.0)
        for name in ('configure', 'activate'):
            assert system.transition(name)
        changed.append(True)

    def lead(cycle):
        if cycle.number == 100:
            system.when_quiet(again)
        if cycle.number == 200:
            cycle.stop()

    def ask():
        asked.append(rate.get())
        return asked[-1]

    rt = crom.Chain('rt', period=0.002)
    rt.add(system, lead, cycle='rt')
    rt.add(planner, lambda cycle: (fast if changed else slow).append(cycle.number), hz=ask)
    crom.run(system, rt)
    assert asked == [20.0, 100.0]
    assert 3 <= len(slow) <= 6 and 14 <= len(fast) <= 22, (slow, fast)
    at = planned.index('deactivate')
    assert planned[at:at + 4] == ['deactivate', 'cleanup', 'configure', 'activate']
    assert status_of(system.when_quiet, 7) == crom.Status.ARGUMENT


def test_work_that_raises_ends_the_run_and_what_is_left_is_let_go(domain):
    node = domain.component('node')
    done = []

    def gone():
        raise RuntimeError('the device is gone')

    def step(cycle):
        if cycle.number == 3:
            node.when_quiet(gone)
            node.when_quiet(lambda: done.append(True))

    rt = crom.Chain('rt', period=0.002)
    rt.add(node, step, cycle='rt')
    with pytest.raises(crom.Error, match='the device is gone'):
        crom.run(node, rt)
    assert not done
    assert not crom._work_left


class _Braking(crom.Component):
    # Its deactivate brakes: its code must run however the transition is made.
    def __init__(self, domain):
        super().__init__('braking', domain_id=8, shm_dir=domain.dir)
        self.seen, self.refuse, self.stuck = [], False, False

    def on_transition(self, name):
        self.seen.append(name)
        if name == 'cleanup' and self.stuck:
            raise RuntimeError('the brake is stuck')
        return not (name == 'activate' and self.refuse)


def test_transitions_by_hand_in_a_run_run_the_code_of_the_component(domain):
    # transition() inside when_quiet runs the component's own code during the run; its
    # refusal and what it raises are its own; after the run too.
    braking = _Braking(domain)
    made = []

    def down_and_up():
        made.append((braking.transition('deactivate'), braking.state))
        braking.refuse = True
        made.append((braking.transition('activate'), braking.state))
        braking.refuse = False
        made.append((braking.transition('activate'), braking.state))

    def step(cycle):
        if cycle.number == 3:
            braking.when_quiet(down_and_up)
        if cycle.number == 10:
            cycle.stop()

    rt = crom.Chain('rt', period=0.002)
    rt.add(braking, step, cycle='rt')
    crom.run(braking, rt)
    assert made == [(True, 'inactive'), (False, 'inactive'), (True, 'active')], made
    at = braking.seen.index('deactivate')
    assert braking.seen[at:at + 3] == ['deactivate', 'activate', 'activate'], braking.seen
    braking.stuck = True
    assert braking.transition('deactivate')
    with pytest.raises(RuntimeError, match='the brake is stuck'):
        braking.transition('cleanup')
    # And with code given to a plain component.
    plain, told = domain.component('plain'), []
    plain.on_transition = lambda name: told.append(name) is None

    def other(cycle):
        if cycle.number == 3:
            plain.when_quiet(lambda: (plain.transition('deactivate'), plain.transition('activate')))
        if cycle.number == 10:
            cycle.stop()

    rt = crom.Chain('rt', period=0.002)
    rt.add(plain, other, cycle='rt')
    crom.run(plain, rt)
    at = told.index('deactivate')
    assert told[at:at + 2] == ['deactivate', 'activate'], told


def test_in_quiet_waits_for_work_of_a_running_component_active_and_inactive(domain):
    # D-180: done in the thread of the run, as code of the transitions of the component,
    # active and inactive; refused from a step of its own group; at once before and after.
    pilot = domain.component('pilot')
    steps, from_step, stop = [], [], []
    here = threading.get_ident()

    def step(cycle):
        steps.append(cycle.number)
        if len(steps) == 1:
            from_step.append(status_of(pilot.in_quiet, lambda: None, 1.0))
        if stop:
            cycle.stop()

    pilot.activity('a', step, period=0.002)
    assert pilot.in_quiet(threading.get_ident, 1.0) == here
    runner = threading.Thread(target=crom.run, args=(pilot,))
    runner.start()
    try:
        me = domain.component('manager')
        manager = me.manager(timeout=3.0)
        deadline = time.monotonic() + 10.0
        while len(steps) < 5:
            assert time.monotonic() < deadline
            time.sleep(0.001)
        assert pilot.in_quiet(threading.get_ident, 10.0) != here
        assert pilot.in_quiet(lambda: pilot.state, 10.0) == 'active'
        assert manager.transition('/pilot', 'deactivate').wait(5.0).done
        assert pilot.in_quiet(lambda: pilot.state, 10.0) == 'inactive'

        def gone():
            raise RuntimeError('not now')

        with pytest.raises(RuntimeError, match='not now'):
            pilot.in_quiet(gone, 10.0)
        # Transitions inside: back to work.
        assert pilot.in_quiet(lambda: pilot.transition('activate'), 10.0)
        count = len(steps)
        while len(steps) <= count:
            assert time.monotonic() < deadline + 10.0
            time.sleep(0.001)
    finally:
        stop.append(True)
        runner.join()
    assert from_step == [crom.Status.ACTIVITY]
    assert pilot.in_quiet(threading.get_ident, 1.0) == here
    assert status_of(pilot.in_quiet, lambda: None, 0.0) == crom.Status.ARGUMENT
    assert status_of(pilot.in_quiet, 7, 1.0) == crom.Status.ARGUMENT
    assert not crom._work_waited


def test_reads_in_quiet_withhold_cycles_and_leave_held_at_zero(domain):
    # D-182: the cycles due during work in quiet are withheld, never held: no contract broke.
    robot = domain.component('robot')
    steps, stop, reports = [], [], []

    def step(cycle):
        steps.append(cycle.number)
        if stop:
            cycle.stop()

    # Two activities: whichever does not drive the life cycle has cycles due during the work.
    robot.activity('a', step, period=0.001)
    robot.activity('b', step, period=0.001)
    runner = threading.Thread(target=lambda: reports.append(crom.run(robot)))
    runner.start()
    try:
        deadline = time.monotonic() + 10.0
        while len(steps) < 5:
            assert time.monotonic() < deadline
            time.sleep(0.001)
        for _ in range(3):
            # Long enough for several cycles of the activities to be due meanwhile.
            assert robot.in_quiet(lambda: time.sleep(0.005) or True, 10.0)
    finally:
        stop.append(True)
        runner.join()
    activities = reports[0].activities
    assert all(r.held == 0 for r in activities), activities
    assert sum(r.withheld for r in activities) > 0, activities


def test_a_step_sees_what_its_chain_counts_so_far(domain):
    a = domain.component('a')
    seen = []

    def step(cycle):
        seen.append((cycle.deadline_misses, cycle.skipped))
        if cycle.number == 2:
            time.sleep(0.13)

    sequence = crom.Sequence()
    sequence.add(a, step)
    sequence.run(period=0.04, max_cycles=4, handle_signals=False)
    assert seen[:2] == [(0, 0), (0, 0)]
    assert seen[2][0] == 1 and seen[2][1] >= 2, seen


def test_a_rate_that_raises_or_cannot_be_ends_the_run(domain):
    a, b, c, d = (domain.component(n) for n in 'abcd')

    def no_plugin():
        raise RuntimeError('no plugin')

    sequence = crom.Sequence()
    sequence.add(a, lambda cycle: None, hz=no_plugin)
    with pytest.raises(RuntimeError, match='no plugin'):
        sequence.run(period=0.002, max_cycles=10, handle_signals=False)
    ran = []
    sequence = crom.Sequence()
    sequence.add(b, ran.append, hz=lambda: 0.0)
    with pytest.raises(crom.Error, match='0 is not a rate for a stage'):
        sequence.run(period=0.002, max_cycles=10, handle_signals=False)
    assert not ran
    # And the most often it runs.
    sequence = crom.Sequence()
    news = sequence.trigger('news')
    sequence.add(c, lambda cycle: news.raise_(), raises=[news])
    sequence.add(d, ran.append, hz=0.01, on=[news], at_most=lambda: 50.0)
    sequence.run(period=0.002, max_cycles=100, handle_signals=False)
    assert 9 <= len(ran) <= 11


def test_triggers_that_cannot_work_are_refused(domain):
    a, b = domain.component('a'), domain.component('b')

    def nothing(cycle):
        pass

    def said(build):
        sequence = crom.Sequence()
        build(sequence)
        with pytest.raises(crom.Error) as refused:
            sequence.run(period=0.002, max_cycles=3, handle_signals=False)
        return str(refused.value)

    def listens_first(s):
        t = s.trigger('news')
        s.add(a, nothing, period=1.0, on=[t])
        s.add(b, nothing, raises=[t])
    assert 'which no stage before it raises' in said(listens_first)

    def nobody_raises(s):
        s.trigger('orphan')
        s.add(a, nothing)
    assert 'a trigger no stage raises' in said(nobody_raises)

    # A stage that already runs in every cycle may listen too: nothing changes for it.
    every_cycle = crom.Sequence()
    heard = every_cycle.trigger('news')
    every_cycle.add(a, nothing, raises=[heard])
    every_cycle.add(b, nothing, on=[heard])
    _whole, stages = every_cycle.run(period=0.002, max_cycles=5, handle_signals=False)
    assert stages[1].steps == 5

    def too_often(s):
        t = s.trigger('news')
        s.add(a, nothing, raises=[t])
        s.add(b, nothing, hz=50.0, on=[t], at_most=10000.0)
    assert 'at_most is more often than its sequence' in said(too_often)

    # Said when the stage is added: a trigger of another sequence, what is no trigger, what
    # is no rate.
    sequence, other = crom.Sequence(), crom.Sequence()
    foreign = other.trigger('theirs')
    assert status_of(sequence.add, a, nothing, raises=[foreign]) == crom.Status.ARGUMENT
    assert status_of(sequence.add, a, nothing, period=1.0, on=[foreign]) == crom.Status.ARGUMENT
    assert status_of(sequence.add, a, nothing, raises=['news']) == crom.Status.ARGUMENT
    own = sequence.trigger('ours')
    assert status_of(sequence.add, a, nothing, period=1.0, on=[own], at_most=0.0) == \
        crom.Status.ARGUMENT
    assert status_of(sequence.trigger, 3) == crom.Status.ARGUMENT
    assert len(sequence) == 0


def test_a_chain_of_a_run_has_triggers_and_a_sequence_runs_again_with_its_own(domain):
    system, a, b = (domain.component(n) for n in ('system', 'a', 'b'))
    now, ran = [0], []
    fast = crom.Chain('fast', period=0.002)
    news = fast.trigger('news')

    def raising(cycle):
        now[0] = cycle.number
        if cycle.number % 5 == 0:
            news.raise_()
        if cycle.number >= 20:
            cycle.stop()

    fast.add(a, raising, raises=[news])
    fast.add(b, lambda cycle: ran.append(now[0]), period=3600.0, on=[news])
    crom.run(system, fast)
    assert ran == [1, 5, 10, 15, 20]

    # A sequence run twice: its triggers are of the run in progress each time.
    c, d = domain.component('c'), domain.component('d')
    listened = []
    sequence = crom.Sequence()
    again = sequence.trigger('again')
    sequence.add(c, lambda cycle: again.raise_(), raises=[again])
    sequence.add(d, lambda cycle: listened.append(cycle.number), period=3600.0, on=[again])
    sequence.run(period=0.002, max_cycles=5, handle_signals=False)
    sequence.run(period=0.002, max_cycles=5, handle_signals=False)
    assert len(listened) == 10


def test_a_shared_value_of_anything_is_the_object_that_was_published():
    # Without a message type the values stay in the program as they are (D-145).
    grid = crom.Shared('grid')
    writer, slow, fast = grid.writer(), grid.reader(), grid.reader()
    assert slow.get() is None and slow.seq == 0
    first = {'frame': 'odom', 'cells': [1, 2, 3]}
    assert writer.publish(first) == 1
    assert slow.get() is first and slow.seq == 1
    # Whatever is published later, each reader gets the latest when it asks.
    for number in range(2, 60):
        value = ('later', number)
        assert writer.publish(value) == number
        assert fast.get() is value and fast.seq == number
    assert slow.get() == ('later', 59)
    # Anything at all, None too: seq says whether there is a value.
    assert writer.publish(None) == 60
    assert fast.get() is None and fast.seq == 60
    assert status_of(grid.writer) == crom.Status.ARGUMENT, 'one writer'
    # What belongs to a shared value of messages is refused without a type.
    assert status_of(crom.Shared, 'odd', capacity=64) == crom.Status.ARGUMENT
    assert status_of(crom.Shared, 'odd', prototype=String()) == crom.Status.ARGUMENT


def test_a_mailbox_of_anything_hands_the_objects_in_order():
    box = crom.Mailbox('box', 2)
    sender, receiver = box.sender(), box.receiver()
    assert receiver.drain() == []
    one, two = ['one'], {'two': 2}
    assert sender.send(one) and box.sender().send(two)
    assert not sender.send('three'), 'full: nothing sent, nothing waited'
    got = receiver.drain()
    assert got[0] is one and got[1] is two
    assert sender.send(None) and sender.send(4)
    seen = []
    assert receiver.drain(seen.append) == 2 and seen == [None, 4]
    assert status_of(box.receiver) == crom.Status.ARGUMENT, 'one receiver'
    assert status_of(crom.Mailbox, 'odd', 0) == crom.Status.ARGUMENT
    assert status_of(crom.Mailbox, 'odd') == crom.Status.ARGUMENT
    assert status_of(crom.Mailbox, 'odd', 2, size=64) == crom.Status.ARGUMENT
    # Many senders in threads: nothing lost, each in its order.
    import threading
    many = crom.Mailbox('many', 16)
    taker = many.receiver()

    def send(who):
        mine, number = many.sender(), 0
        while number < 2000:
            if mine.send((who, number)):
                number += 1

    threads = [threading.Thread(target=send, args=(who,)) for who in range(4)]
    for thread in threads:
        thread.start()
    following, taken = [0] * 4, 0
    while taken < 8000:
        for who, number in taker.drain():
            assert number == following[who]
            following[who] += 1
            taken += 1
    for thread in threads:
        thread.join()
    assert taker.drain() == []


def test_shared_values_and_mailboxes_say_what_does_not_fit():
    small = crom.Shared('small', String, capacity=12, prototype=String(data='abc'))
    writer, reader = small.writer(), small.reader()
    assert reader.get() is None and reader.seq == 0
    assert writer.publish(String(data='xyz')) == 1
    assert reader.get().data == 'xyz' and reader.seq == 1
    assert status_of(writer.publish, String(data='longer than its room')) == crom.Status.TOO_LARGE
    assert reader.get().data == 'xyz'
    assert status_of(writer.publish, Image()) == crom.Status.MESSAGE
    # One writer.
    assert status_of(small.writer) == crom.Status.ARGUMENT
    assert status_of(crom.Shared, 'tiny', String, capacity=2, prototype=String(data='abc')) == \
        crom.Status.TOO_LARGE
    assert status_of(crom.Shared, 'odd', String, capacity=0) == crom.Status.ARGUMENT
    assert status_of(crom.Shared, 'odd', String, capacity=64, prototype=Image()) == crom.Status.MESSAGE
    # A type with a largest message needs no size; one without needs it, and is told so.
    color = crom.message('std_msgs/msg/ColorRGBA')
    colors = crom.Shared('colors', color)
    assert colors.writer().publish(color(r=1.0, a=1.0)) == 1
    assert crom.Mailbox('colors', color, 2).sender().send(color(g=1.0))
    for make in (lambda: crom.Shared('text', String), lambda: crom.Mailbox('texts', String, 2)):
        with pytest.raises(crom.Error) as refused:
            make()
        assert refused.value.status == crom.Status.ARGUMENT
        assert 'give the size' in str(refused.value) and 'without a bound' in str(refused.value)

    box = crom.Mailbox('box', String, 2, size=12, prototype=String(data='abc'))
    sender, receiver = box.sender(), box.receiver()
    assert box.sender().send(String(data='one')) and sender.send(String(data='two'))
    assert not sender.send(String(data='six')), 'full: nothing sent, nothing waited'
    got = []
    assert receiver.drain(lambda m: got.append(m.data)) == 2 and got == ['one', 'two']
    assert receiver.drain() == []
    assert status_of(sender.send, String(data='far too long for it')) == crom.Status.TOO_LARGE
    # One receiver.
    assert status_of(box.receiver) == crom.Status.ARGUMENT
    for capacity in (0, -1, 2.0, True):
        assert status_of(crom.Mailbox, 'bad', String, capacity, size=64) == crom.Status.ARGUMENT


def test_code_for_a_transition_that_raises_ends_a_run_instead_of_waiting(domain):
    # Refusing configure would leave the run waiting for ever, unconfigured; an exception
    # is a failure: the run ends, and the exception leaves crom.run.
    component = domain.component('robot')
    steps = []
    work = component.activity('work', lambda cycle: steps.append(cycle.number), period=0.001)

    said = []

    def no_map(name):
        said.append(name)
        if name == 'configure':
            raise LookupError('no map')

    started = time.monotonic()
    with pytest.raises(LookupError, match='no map'):
        component.on_transition = no_map
        crom.run(component)
    assert time.monotonic() - started < 5 and steps == []
    # Its error processing recovered it: unconfigured.
    assert said == ['configure', 'error']
    assert component.state == 'unconfigured'


def test_time_and_duration_follow_the_rules_of_the_core(domain):
    t = crom.Time(1_000_000_000)
    half = crom.Duration(0.5)
    assert (t + half).nanoseconds == 1_500_000_000 and (t + half).seconds == 1.5
    assert (t - half) - t == crom.Duration(nanoseconds=-500_000_000)
    assert half * 3 == 3 * half == crom.Duration(1.5) and -half < half and t < t + half
    # Saturated, never wrapped.
    latest = crom.Time(2**63 - 1)
    assert (latest + half).nanoseconds == 2**63 - 1
    assert (crom.Time(-2**63) - latest).nanoseconds == -2**63
    # Messages: the nanoseconds within the second, never negative.
    stamp = crom.Duration(-1.5).to_msg()
    assert (stamp.sec, stamp.nanosec) == (-2, 500_000_000)
    assert crom.Duration.from_msg(stamp) == crom.Duration(-1.5)
    assert crom.Time.from_msg(t.to_msg()) == t and type(t.to_msg()).TYPE == 'builtin_interfaces/msg/Time'
    assert {t, crom.Time(1_000_000_000)} == {t}
    # What is not a time is refused.
    assert status_of(crom.Duration, float('nan')) == crom.Status.ARGUMENT
    assert status_of(lambda: half * float('nan')) == crom.Status.ARGUMENT
    for bad in ('1', None, True):
        assert status_of(crom.Duration, bad) == crom.Status.ARGUMENT
    assert status_of(crom.Time, 2**63) == crom.Status.ARGUMENT
    assert status_of(crom.Duration, nanoseconds=1.5) == crom.Status.ARGUMENT
    with pytest.raises(TypeError):
        t + t
    # A cycle says its time; a transform takes it as an instant.
    component = domain.component('clock')
    seen = []
    component.run(lambda cycle: seen.append((cycle.now, cycle.now.nanoseconds)), hz=1000, max_cycles=3,
                  handle_signals=False)
    assert all(now.nanoseconds == ns for now, ns in seen) and seen[0][0] < seen[2][0]
    assert component.now() - seen[2][0] < crom.Duration(5.0)


def test_the_modes_of_the_system_from_a_program(domain, monkeypatch):
    # Without a daemon: what the domain has is read; what is asked waits for one.
    monkeypatch.setenv('CROM_AUTOSTART', '0')
    component = domain.component('manager')
    modes = component.modes()
    with pytest.raises(crom.Error) as caught:
        modes.names()
    assert caught.value.status == crom.Status.MODE
    os.makedirs(domain.dir, exist_ok=True)
    with open(os.path.join(domain.dir, '.modes'), 'w') as table:
        table.write('mode\tnominal\nactive\tnominal\t/pilot\nmode\tsafe_stop\n')
    assert modes.names() == ['nominal', 'safe_stop']
    assert modes.status() is None and modes.current() is None
    # Asked: no daemon takes it, and it fails at once, saying so (Aud-9); never waiting.
    request = modes.set('safe_stop')
    time.sleep(0.3)
    with pytest.raises(crom.Error) as caught:
        request.outcome()
    assert caught.value.status == crom.Status.MODE and 'no daemon to take it' in str(caught.value)
    with pytest.raises(crom.Error) as caught:
        request.wait(0.2)
    assert caught.value.status == crom.Status.MODE
    # A mode there is not: said by its request.
    wrong = modes.set('flying')
    with pytest.raises(crom.Error) as caught:
        wrong.wait(5.0)
    assert caught.value.status == crom.Status.MODE and "no mode 'flying'" in str(caught.value)
    # A reason too long: the request fails at once, saying so (D-121).
    long = modes.set('safe_stop', 'x' * 300)
    with pytest.raises(crom.Error) as caught:
        long.wait(5.0)
    assert caught.value.status == crom.Status.MODE and 'longer than 256' in str(caught.value)
    # Nothing moved the mode epoch: no mode was reached.
    assert component.mode_epoch() == 0
    assert modes.history() == []
    status_of(modes.set, '')
    modes.close()
    assert status_of(modes.names) == crom.Status.ARGUMENT


def test_the_structs_of_python_are_laid_out_as_the_header_says():
    # The layout a C compiler makes of crom.h, kept under its version (D-118): every
    # struct Python hands to the library must have the same size and offsets.
    import ctypes

    import crom._lib as lib
    import crom.manage as manage
    import crom.modes as modes
    import crom.remote as remote
    here = os.path.dirname(os.path.abspath(__file__))
    beside = os.path.join(here, '..', '..', 'crom', 'crates', 'crom-sys', 'abi', 'layout.txt')
    kept = os.environ.get('CROM_ABI_LAYOUT_FILE', beside)
    with open(kept) as f:
        lines = f.read().split('\n')
    assert lines[0] == f'abi {lib.ABI_MAJOR}.{lib.ABI_MINOR}', 'crom_py is of another version of the C interface'
    sizes, offsets = {}, {}
    for line in filter(None, lines[1:]):
        name, a, b = line.split(' ')
        if '.' in name:
            offsets[name] = (int(a), int(b))
        else:
            sizes[name] = (int(a), int(b))
    ours = {
        'crom_options_t': lib.COptions, 'crom_sample_info_t': lib.CSampleInfo,
        'crom_goal_id_t': lib.CGoalId, 'crom_schedule_t': lib.CSchedule, 'crom_tick_t': lib.CTick,
        'crom_run_report_t': lib.CRunReport, 'crom_ticket_t': lib.CTicket,
        'crom_param_value_t': lib.CParamValue, 'crom_transform_t': lib.CTransform,
        'crom_stamped_transform_t': lib.CStampedTransform, 'crom_param_options_t': lib.CParamOptions,
        'crom_port_t': lib.CPort, 'crom_stage_t': lib.CStage,
        'crom_mode_status_t': modes._Status, 'crom_mode_event_t': modes._Event,
        'crom_remote_port_t': remote._Port, 'crom_remote_component_t': remote._Component,
        'crom_remote_change_t': remote._Change, 'crom_remote_rule_t': remote._Rule,
        'crom_cycle_view_t': manage._CycleView, 'crom_component_view_t': manage._ComponentView,
        'crom_topic_view_t': manage._TopicView,
        'crom_vector3_t': lib.CVector3, 'crom_quaternion_t': lib.CQuaternion, 'crom_wrench_t': lib.CWrench,
        'crom_covariance_t': lib.CCovariance, 'crom_pose_with_covariance_t': lib.CPoseWithCovariance,
        'crom_velocity_t': lib.CVelocity,
    }
    # Of what Python does not have, on purpose: guarded states (D-98), as its own lock
    # already serializes everything.
    not_here = {'crom_guarded_stats_t'}
    # Every other struct of the header is mirrored, and every mirror is of the header.
    assert sorted(ours) == sorted(set(sizes) - not_here)
    for name, struct in ours.items():
        assert (ctypes.sizeof(struct), ctypes.alignment(struct)) == sizes[name], name
        # A word Python keeps for itself is named otherwise here.
        c_name = {'from_mode': 'from'}
        fields = [(f[0], c_name.get(f[0], f[0])) for f in struct._fields_]
        kept_fields = [k.split('.', 1)[1] for k in offsets if k.split('.', 1)[0] == name]
        assert [c for _, c in fields] == kept_fields, f'{name}: {fields} != {kept_fields}'
        for field, c in fields:
            got = getattr(struct, field)
            assert (got.offset, got.size) == offsets[f'{name}.{c}'], f'{name}.{c}'


def test_other_components_are_seen_measured_and_asked(domain):
    # D-123: a component's life and cycles, a topic without subscribing, and requests
    # that never wait.
    pilot = domain.component('pilot')
    speed = pilot.param('max_speed', 1.0, range=(0.0, 2.0))
    out = pilot.connect_out(String, '/speed')
    stop = threading.Event()
    seen_speed = []

    def step(cycle):
        seen_speed.append(speed.get())
        out.set(String(data='go'))
        if stop.is_set():
            cycle.stop()

    runner = threading.Thread(target=lambda: pilot.run(step, hz=50, handle_signals=False))
    runner.start()
    try:
        me = domain.component('manager')
        deadline = time.monotonic() + 10
        while True:
            try:
                view = me.observe('/pilot')
                if view.state == 'active':
                    break
            except crom.Error:
                pass
            assert time.monotonic() < deadline, 'the pilot never ran'
            time.sleep(0.02)
        assert (view.node, view.pid, view.stuck) == ('/pilot', os.getpid(), None)
        assert len(view.cycles) == 1 and abs(view.cycles[0].period - 0.02) < 1e-9
        assert status_of(me.observe, '/nobody') == crom.Status.ARGUMENT
        # The topic: no rate at the first look, about 50 Hz later.
        watch = me.topic_watch('/speed')
        first = watch.look()
        assert first.writers == 1 and first.hz is None
        time.sleep(0.4)
        later = watch.look()
        assert 30 < later.hz < 70 and later.size > 0 and later.age is not None
        assert status_of(me.topic_watch, 'speed') == crom.Status.ARGUMENT
        # Asked without waiting.
        manager = me.manager(timeout=3.0)
        assert manager.set_parameters('/pilot', {'max_speed': 0.5}).wait(5.0) == crom.manage.AskedOutcome(True)
        deadline = time.monotonic() + 5
        while not seen_speed or seen_speed[-1] != 0.5:
            assert time.monotonic() < deadline, 'max_speed never changed'
            time.sleep(0.02)
        refused = manager.set_parameters('/pilot', {'max_speed': 9.0}).wait(5.0)
        assert not refused.done and refused.how == 'failed' and '/pilot' in refused.why
        assert manager.transition('/pilot', 'deactivate').wait(5.0).done
        assert me.observe('/pilot').state == 'inactive'
        again = manager.transition('/pilot', 'deactivate').wait(5.0)
        assert not again.done
        assert manager.transition('/pilot', 'activate').wait(5.0).done
        assert status_of(manager.transition, '/pilot', 'fly') == crom.Status.ARGUMENT
        assert status_of(manager.set_parameters, '/pilot', {}) == crom.Status.ARGUMENT
    finally:
        stop.set()
        runner.join()


def test_activities_of_the_process_without_a_component(monkeypatch, capfd):
    # D-124: a program of ROS 2 takes activities from CROM without making a component; they
    # are of the component of the process, named after the script or module (here pytest).
    domain = _PROCESS_DOMAIN
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    monkeypatch.setenv('CROM_AUTOSTART', '0')
    assert crom.now().nanoseconds > 0
    steps, stop, transitions = [], threading.Event(), []

    def tick(cycle):
        steps.append(cycle.number)
        # Nothing in hand: it says things as the process.
        crom.info(f'tick {cycle.number} of the process')
        if stop.is_set():
            cycle.stop()

    activity = crom.activity('tick', tick, period=0.002)
    reports = []
    crom.set_on_transition(lambda t: transitions.append(t) or True)
    # Whoever reads /rosout, there before the process says anything (D-189).
    watcher = domain.component('watcher')
    rosout = watcher.connect_in('rcl_interfaces/msg/Log', '/rosout', crom.Options(depth=1000))
    running = threading.Thread(target=lambda: reports.append(crom.run(activity)))
    running.start()
    names = []
    deadline = time.monotonic() + 10
    while len(names) < 2 and time.monotonic() < deadline:
        try:
            names = sorted(c.name for c in watcher.observe('/pytest').cycles)
        except crom.Error:
            pass
        time.sleep(0.01)
    assert names == ['/pytest', '/pytest:tick']
    while len(steps) < 5 and time.monotonic() < deadline:
        time.sleep(0.001)
    stop.set()
    running.join(10)
    assert reports and reports[0].activities[0].steps >= 5
    assert transitions == ['configure', 'activate']
    # Said as the process, by the thread of the console (written within a second).
    said = ''
    while '[pytest]: tick 1 of the process' not in said and time.monotonic() < deadline:
        said += capfd.readouterr().err
        time.sleep(0.05)
    assert '[INFO] [' in said and '[pytest]: tick 1 of the process' in said, said[-500:]
    # And on /rosout, as the node called as the program (D-189).
    lines = [(m.name, m.level, m.msg) for m, _ in rosout.drain()]
    assert ('pytest', 20, 'tick 1 of the process') in lines, lines[:5]
    assert all(name == 'pytest' for name, _, _ in lines), lines[:5]
    with pytest.raises(crom.Error):
        crom.log('loud', 'no such level')
    # An activity of the process does not run with a component, nor the other way round.
    loose = crom.activity('loose', lambda c: None, period=0.001)
    assert status_of(crom.run, watcher, loose) == crom.Status.ARGUMENT
    owned = watcher.activity('owned', lambda c: None, period=0.001)
    assert status_of(crom.run, owned) == crom.Status.ARGUMENT
    assert status_of(crom.run, loose, owned) == crom.Status.ARGUMENT
    crom.set_on_transition(None)


# D-128: big fields are not copied while the message is built; they go once into the topic.
def test_big_fields_are_written_once_and_arrive_whole(domain):
    import array
    from crom import _messages
    component = domain.component('camera')
    PointCloud2 = crom.message('sensor_msgs/msg/PointCloud2')
    Float64Array = crom.message('std_msgs/msg/Float64MultiArray')
    pixels = bytes(range(256)) * 1000
    # The same bytes whatever holds them, small or big, and the same as packing them.
    for data in (pixels, bytearray(pixels), memoryview(pixels), list(pixels[:5000]),
                 b'', b'xy', bytes(_messages.LEND_AT - 1), bytes(_messages.LEND_AT)):
        image = Image(height=1, width=len(data), encoding='mono8', step=len(data), data=data)
        parts, last = _messages.encode_parts(image)
        assert (parts is None) == (len(data) < _messages.LEND_AT), len(data)
        assert _messages.encode(image) == Image.decode(_messages.encode(image)).encode()
        assert Image.decode(_messages.encode(image)).data == bytes(data)
    # Numbers laid out as the message has them are not packed again; any other are.
    values = [0.5 * k for k in range(3000)]
    packed = Float64Array(data=values).encode()
    for numbers in (array.array('d', values), memoryview(array.array('d', values)), values, tuple(values)):
        assert Float64Array(data=numbers).encode() == packed, type(numbers)
    # Of another width or kind: packed one by one, as before.
    assert Float64Array(data=array.array('f', values[:10])).encode() == Float64Array(data=values[:10]).encode()
    assert Float64Array(data=array.array('q', range(10))).encode() == Float64Array(data=list(range(10))).encode()

    # Published: what arrives is what was sent, on an elastic topic that has to grow and on
    # a fixed one that refuses it whole.
    out = component.connect_out(Image, '/camera', crom.Options(capacity=64))
    reader = component.connect_in(Image, '/camera')
    for size in (10, 300_000, 5000, 1_000_000):
        image = Image(height=1, width=size, encoding='mono8', step=size, data=bytearray(pixels * 4)[:size])
        seq = out.set(image)
        got = reader.get()
        assert got.data == bytes(image.data) and got.width == size, (seq, size)
    cloud_out = component.connect_out(PointCloud2, '/cloud')
    cloud_in = component.connect_in(PointCloud2, '/cloud')
    cloud = PointCloud2(height=1, width=10_000, point_step=8, row_step=80_000, data=bytes(80_000))
    cloud_out.set(cloud)
    assert cloud_in.get().data == bytes(80_000)
    fixed = component.connect_out(Image, '/fixed', crom.Options(capacity=4096, fixed=True))
    fixed_reader = component.connect_in(Image, '/fixed')
    assert status_of(fixed.set, Image(data=pixels)) == crom.Status.TOO_LARGE
    assert fixed_reader.get() is None
    # A buffer that cannot be lent as it is (not contiguous): copied, the same bytes.
    strided = memoryview(bytearray(pixels))[::2]
    out.set(Image(data=strided))
    assert reader.get().data == bytes(strided)


def test_numpy_arrays_go_as_they_are_when_they_are_laid_out_as_the_message():
    numpy = pytest.importorskip('numpy')
    Float64Array = crom.message('std_msgs/msg/Float64MultiArray')
    values = [0.5 * k for k in range(3000)]
    packed = Float64Array(data=values).encode()
    assert Float64Array(data=numpy.array(values)).encode() == packed
    assert Float64Array(data=numpy.array(values, dtype='>f8')).encode() == packed, 'big endian: packed'
    assert Float64Array(data=numpy.array(values)[::2]).encode() == Float64Array(data=values[::2]).encode()
    # Rows are not numbers: refused, as a list of lists is.
    with pytest.raises(crom.Error, match='expected numbers'):
        Float64Array(data=numpy.array(values).reshape(100, 30)).encode()
    pixels = bytes(range(256)) * 100
    assert Image(data=numpy.frombuffer(pixels, dtype=numpy.uint8)).encode() == Image(data=pixels).encode()


# D-128: a view reads in place; its buffers end at the next call on the input.
def test_a_view_reads_in_place_and_its_buffers_end_at_the_next_call(domain):
    component = domain.component('camera')
    out = component.connect_out(Image, '/image')
    reader = component.connect_in(Image, '/image')
    assert reader.view() is None, 'nothing written'
    pixels = bytes(range(256)) * 1200
    out.set(Image(height=1, width=len(pixels), encoding='mono8', step=len(pixels), data=pixels))
    image = reader.view()
    assert isinstance(image.data, crom.BytesView) and memoryview(image.data).readonly
    assert image.data == pixels and image.encoding == 'mono8' and image.width == len(pixels)
    assert image.data[3] == 3 and list(image.data[:4]) == [0, 1, 2, 3] and len(image.data) == len(pixels)
    with pytest.raises(TypeError):
        image.data[0] = 1  # never written through
    with pytest.raises(TypeError):
        memoryview(image.data)[0] = 1
    # A reading, as get() is: nothing new after it.
    assert not reader.updated()
    kept = bytes(image.data)
    # The next call ends it: used afterwards, it raises instead of reading what came later.
    out.set(Image(data=b'other'))
    again = reader.view()
    with pytest.raises(ValueError):
        bytes(image.data)
    assert repr(image.data) == 'BytesView(ended)'
    assert kept == pixels and again.data == b'other'
    # get() still gives values of their own.
    out.set(Image(data=b'own'))
    got = reader.get()
    assert isinstance(got.data, bytes) and got.data == b'own'
    with pytest.raises(ValueError):
        len(again.data)
    # A view is published again as it is (an image passed on), without copying it first.
    out.set(Image(data=pixels))
    relay_out = component.connect_out(Image, '/relayed')
    relay_in = component.connect_in(Image, '/relayed')
    relay_out.set(reader.view())
    assert relay_in.get().data == pixels
    # Empty buffers, and a type with no buffers at all.
    out.set(Image())
    assert len(reader.view().data) == 0
    text_out = component.connect_out(String, '/text')
    strings = component.connect_in(String, '/text')
    text_out.set(String(data='hola'))
    assert strings.view().data == 'hola'


def test_a_buffer_made_from_a_view_stops_the_input_until_it_is_gone(domain):
    numpy = pytest.importorskip('numpy')
    component = domain.component('camera')
    out = component.connect_out(Image, '/image')
    reader = component.connect_in(Image, '/image')
    out.set(Image(data=bytes(range(200))))
    pixels = numpy.frombuffer(reader.view().data, dtype=numpy.uint8)
    assert int(pixels.sum()) == sum(range(200))
    # While the numpy array lives, the input refuses to go on (and to close): it would
    # otherwise leave the array pointing at memory that is no longer its own.
    for call in (reader.view, reader.get, reader.drain, reader.close):
        with pytest.raises(crom.Error, match='still in use'):
            call()
    copied = numpy.array(pixels)
    del pixels
    assert reader.view().data == bytes(range(200))
    assert int(copied.sum()) == sum(range(200))
    reader.close()


# D-125: what the commands of crom say, read in Python as their --json says it.
def test_the_answers_of_crom_are_read_as_their_json(domain):
    component = domain.component('asker')
    out = component.connect_out(String, '/chatter')
    out.set(String(data='hi'))
    topics = component.system_view('topic list')
    assert topics['version'] >= 1 and '/chatter' in [t['name'] for t in topics['topics']]
    info = component.system_view('topic info', '/chatter')
    assert info['topic'] == '/chatter', info
    assert any(n['node'] == '/asker' for n in component.system_view('ps')['nodes']), 'ps names it'
    for what, argument, why in (('tops', None, "no answer called 'tops'"),
                                ('topic info', None, 'needs an argument'),
                                ('ps', 'x', 'takes no argument')):
        with pytest.raises(crom.Error, match=why) as caught:
            component.system_view(what, argument)
        assert caught.value.status == crom.Status.ARGUMENT
    watch = component.system_watch()
    for _ in range(2):
        out.set(String(data='again'))
        assert watch.look()['version'] >= 1
    # The map, look after look (D-149): boxes and links, with their rates.
    the_map = component.system_watch()
    for all_ in (False, True):
        said = the_map.graph(all_)
        assert said['version'] == 1 and isinstance(said['links'], list), said
        assert any(b['id'] == '/asker' for b in said['boxes']), said
    # What it costs, look after look (D-154): rates only from the second look.
    used = component.system_watch()
    assert used.usage()['machines'][0]['interval'] is None
    here = used.usage()['machines'][0]
    assert here['local'] and here['cores'] and isinstance(here['processes'], list), here


# D-94, D-125: ports by the name of their type, with CDR bytes.
def test_generic_ports_carry_the_bytes_of_any_type(domain):
    component = domain.component('bridge')
    typed_out = component.connect_out(String, '/typed')
    raw_in = component.connect_in_generic('/typed', 'std_msgs/msg/String')
    assert raw_in.type == 'std_msgs/msg/String' and raw_in.topic == '/typed'
    typed_out.set(String(data='hola'))
    taken = raw_in.drain()
    assert len(taken) == 1 and String.decode(taken[0][0]).data == 'hola' and taken[0][1].seq == 1
    raw_out = component.connect_out_generic('/raw', 'std_msgs/msg/String')
    typed_in = component.connect_in(String, '/raw')
    assert raw_out.set(String(data='adios').encode()) == 1
    assert typed_in.get().data == 'adios'
    for bad in (b'', b'\x00\x00\x00\x00abc', b'xy'):
        with pytest.raises(crom.Error) as caught:
            raw_out.set(bad)
        assert caught.value.status == crom.Status.ARGUMENT
    assert status_of(component.connect_in_generic, '/x', 'no_such_pkg/msg/Nothing') == crom.Status.TYPE
    assert status_of(component.connect_in_generic, '/typed', 'std_msgs/msg/Empty') == crom.Status.TYPE_MISMATCH
    assert not raw_in.wait(0.05), 'nothing new'


def test_installed_types_and_their_definitions():
    text = crom.type_definition('std_msgs/msg/Header')
    assert 'string frame_id' in text and 'MSG: builtin_interfaces/Time' in text
    for bad, status in (('std_msgs/msg/NoSuchType', crom.Status.TYPE), ('not a type', crom.Status.TYPE),
                        ('std_srvs/srv/SetBool_Request', crom.Status.ARGUMENT), (3, crom.Status.ARGUMENT),
                        ('a\0b', crom.Status.ARGUMENT)):
        assert status_of(crom.type_definition, bad) == status, bad
    installed = crom.installed_types()
    assert installed['version'] == 1
    assert 'std_srvs/srv/SetBool' in installed['interfaces']
    assert 'std_srvs/srv/SetBool' not in installed['types'], 'a whole service is no type'
    assert {'std_msgs/msg/Header', 'std_srvs/srv/SetBool_Request'} <= set(installed['types'])
    assert installed['types'] == sorted(installed['types'])


def test_the_clock_of_the_domain_from_outside(domain, monkeypatch):
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '9')
    domain.component('clock_user')
    # A pin needs a daemon to keep it; a pin that cannot be is refused first.
    assert status_of(crom.clock.pin, 'sim') == crom.Status.UNANSWERED
    for bad in ('auto', 'gazebo 2w', '', 3):
        assert status_of(crom.clock.pin, bad) == crom.Status.ARGUMENT, bad
    assert crom.clock.pinned() is None
    assert status_of(crom.clock.unpin) == crom.Status.UNANSWERED
    before, after = crom.clock.restart()
    assert after > before
    assert crom.clock.restart()[0] == after


def test_a_program_started_with_init_stops_in_order_and_says_why(tmp_path):
    # Its own process: init() takes the signals for the whole program.
    import subprocess
    script = tmp_path / 'stopper.py'
    script.write_text(
        'import os, signal, time, crom\n'
        'crom.init()\n'
        'assert crom.ok() and crom.why() is None\n'
        'os.kill(os.getpid(), signal.SIGINT)\n'
        'deadline = time.monotonic() + 5\n'
        'while crom.ok() and time.monotonic() < deadline:\n'
        '    time.sleep(0.001)\n'
        'print(crom.why())\n'
        'crom.clear_shutdown()\n'
        'crom.init()\n'
        'rate = crom.Rate(0.2)\n'
        'rate.sleep()\n'
        'import threading\n'
        'threading.Timer(0.1, crom.shutdown, ("enough",)).start()\n'
        'start = time.monotonic()\n'
        'rate.sleep()\n'
        'print("woke" if time.monotonic() - start < 2 else "slept on", crom.why())\n')
    done = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    assert done.stdout.splitlines() == ['SIGINT (Ctrl-C)', 'woke asked by the program: enough'], done.stdout


def test_a_crom_error_nobody_catches_is_said_in_one_line(tmp_path):
    import subprocess
    script = tmp_path / 'listener.py'
    script.write_text(
        'import crom\n'
        'crom.init()\n'
        'try:\n'
        '    crom.Rate(-1)\n'
        'except crom.Error:\n'
        '    print("caught first")\n'
        'crom.Rate(-1)\n')
    done = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, timeout=30)
    assert done.returncode == 1
    assert done.stdout == 'caught first\n'
    assert done.stderr == 'listener.py: a rate is a positive number of hertz, not -1\n', done.stderr
    # Other errors keep their traceback.
    script.write_text('import crom\ncrom.init()\nraise ValueError("not ours")\n')
    done = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, timeout=30)
    assert done.returncode == 1 and 'Traceback' in done.stderr and 'ValueError: not ours' in done.stderr


def test_a_tool_sees_the_domain_without_being_a_component(domain, monkeypatch):
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    talker = domain.component('talker')
    seen = talker.connect_out(String, '/seen')  # kept: a port lives while it is referenced
    names = [t['name'] for t in crom.system_view('topic list')['topics']]
    assert '/seen' in names
    assert '/tool' not in [n['node'] for n in crom.system_view('ps')['nodes']]
    nodes = {n['name']: (n['origin'], n['machine']) for n in crom.system_view('node list')['nodes']}
    assert nodes['/talker'] == ('crom', 'local'), nodes
    assert crom.system_view('service list')['version'] == 1
    assert crom.system_view('action list')['actions'] == []
    assert [t['origins'] for t in crom.system_view('topic list')['topics'] if t['name'] == '/seen'] == [['crom']]
    assert status_of(crom.system_view, 'nonsense') == crom.Status.ARGUMENT
    crom.system_watch().look()
    del seen


def test_the_kit_for_testing_what_uses_crom(monkeypatch):
    from crom import testing
    with testing.Domain() as a, testing.Domain() as b:
        assert a.dir != b.dir and a.dir.is_dir()
        assert a.env['CROM_SHM_DIR'] == str(a.dir)
        # A program runs in the domain, with its environment.
        p = a.run(sys.executable, '-c', 'import os; print(os.environ["CROM_SHM_DIR"])')
        p.wait(timeout=30)
        testing.wait_until(lambda: any(str(a.dir) in f.read_text() for f in a.dir.glob('*.log')),
                           'the program to say its domain')
        # A daemon of pretend lets what needs one work.
        monkeypatch.setenv('CROM_SHM_DIR', a.env['CROM_SHM_DIR'])
        monkeypatch.setenv('ROS_DOMAIN_ID', a.env['ROS_DOMAIN_ID'])
        assert status_of(crom.clock.pin, 'sim') == crom.Status.UNANSWERED
        with testing.FakeDaemon(a):
            crom.clock.pin('sim')
            assert crom.clock.pinned() == 'sim'
        # A wait that gives up says what it waited for.
        with pytest.raises(AssertionError, match='waiting for the impossible'):
            testing.wait_until(lambda: False, 'the impossible', timeout=0.05)
        left = a.dir
    assert not left.exists()


def test_the_template_of_an_extension_passes_its_own_test():
    # templates/crom_ext_python is copied by whoever starts an extension: its test runs
    # here, so that it never goes stale (D-125).
    import pathlib
    import subprocess
    template = pathlib.Path(__file__).resolve().parents[2] / 'templates' / 'crom_ext_python'
    if not template.is_dir():
        pytest.skip('the sources of CROM are not here')
    done = subprocess.run(
        [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', str(template / 'test')],
        capture_output=True, text=True, timeout=120)
    assert done.returncode == 0, done.stdout + done.stderr


def test_a_view_of_the_system_is_asked_in_a_step_and_looked_at_in_a_later_one(domain):
    watcher = domain.component('watcher')
    manager = watcher.manager(timeout=3.0)
    asked, told = [], []

    def step(cycle):
        if not asked:
            asked.append(manager.system_view('ps'))
        elif (view := asked[0].outcome()) is not None:
            told.append(view)
            cycle.stop()

    watcher.run(step, hz=200.0, max_cycles=2000, handle_signals=False)
    assert told and told[0].done and '/watcher' in str(told[0].told), told
    assert status_of(manager.system_view, 'nothing') == crom.Status.ARGUMENT
    assert status_of(manager.system_view, 'topic info') == crom.Status.ARGUMENT
    refused = manager.system_view('lifecycle get', '/nobody').wait(5.0)
    assert not refused.done and '/nobody' in refused.why and refused.told is None


def test_a_tool_manages_the_domain_and_reads_what_it_kept(domain, monkeypatch):
    # D-149: a manager and the modes of the environment's domain, without being a component.
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    monkeypatch.setenv('CROM_ACTOR', 'crom-manager:py')
    pilot = domain.component('tool_pilot')
    pilot.param('max_speed', 1.5, description='how fast at most', range=(0.0, 2.0))
    stop = threading.Event()

    def step(cycle):
        if stop.is_set():
            cycle.stop()

    runner = threading.Thread(target=lambda: pilot.run(step, hz=50, handle_signals=False))
    runner.start()
    try:
        manager = crom.system_manager(timeout=3.0)
        described = manager.system_view('param describe', 'tool_pilot').wait(10.0)
        assert described.done, described
        speed = [p for p in described.told['parameters'] if p['name'] == 'max_speed']
        assert speed == [{'name': 'max_speed', 'type': 'double', 'value': '1.5', 'description': 'how fast at most',
                          'read_only': False, 'range': [0.0, 2.0]}]
        assert manager.set_parameters('/tool_pilot', {'max_speed': 0.5}).wait(5.0) == crom.manage.AskedOutcome(True)
        entries = crom.system_view('audit', '1h')['entries']
        # (The pilot, in this same process, notes what it was given too.)
        assert 'crom-manager:py' in [e['actor'] for e in entries if e['target'] == '/tool_pilot'], entries
        with pytest.raises(crom.Error, match='through a Manager'):
            crom.system_view('param describe', '/tool_pilot')
    finally:
        stop.set()
        runner.join()
    modes = crom.system_modes()
    with pytest.raises(crom.Error):
        modes.status()


# Components written as classes (D-157).
class _Counter(crom.Component):

    def __init__(self, domain, name, stop_at=None):
        super().__init__(name, domain_id=8, shm_dir=domain.dir)
        self.steps = 0
        self._stop_at = stop_at

    def step(self, cycle):
        self.steps += 1
        if self._stop_at is not None and cycle.number >= self._stop_at:
            cycle.stop()


class _Governed(_Counter):

    def __init__(self, *arguments, **keywords):
        super().__init__(*arguments, **keywords)
        self.told = []

    def on_transition(self, transition):
        self.told.append(transition)
        return True


def _offers_lifecycle(domain, node):
    path = os.path.join(domain.dir, 'endpoints')
    if not os.path.isdir(path):
        return False
    for name in os.listdir(path):
        try:
            with open(os.path.join(path, name)) as record:
                if f'{node}/get_state' in record.read():
                    return True
        except OSError:
            pass
    return False


def test_a_class_runs_its_step_at_the_rate_asked_for(domain):
    counter = _Counter(domain, 'counter', stop_at=20)
    start = time.monotonic()
    report = counter.run(period=0.01)
    took = time.monotonic() - start
    assert (report.steps, counter.steps, report.stop) == (20, 20, crom.Stop.STEP)
    # 20 cycles at 100 Hz: the first at once, the last 190 ms later.
    assert 0.185 <= took < 2.0
    # With inputs and max_cycles; and the step given by hand is still there.
    again = _Counter(domain, 'again')
    text = again.connect_in('std_msgs/msg/String', '/inheritance_text')
    assert again.run(period=0.001, inputs=[text], max_cycles=3).steps == 3
    by_hand = []
    again.run(lambda cycle: by_hand.append(cycle.number), period=0.001, max_cycles=2, handle_signals=False)
    assert (again.steps, by_hand) == (3, [1, 2])


def test_a_class_makes_its_transitions_and_offers_the_services_only_when_declared(domain):
    quiet = _Governed(domain, 'quiet', stop_at=3)
    quiet.run(period=0.001)
    assert quiet.told == ['configure', 'activate']
    assert not _offers_lifecycle(domain, '/quiet')
    asked = _Governed(domain, 'asked', stop_at=3)
    seen = []
    looking = threading.Thread(
        target=lambda: asked.run(period=0.005, lifecycle_services=True))
    looking.start()
    deadline = time.monotonic() + 5
    while not seen and time.monotonic() < deadline:
        if _offers_lifecycle(domain, '/asked'):
            seen.append(True)
        time.sleep(0.001)
    looking.join(10)
    assert seen
    waiting = _Governed(domain, 'waiting')
    waiting.start_in('inactive')
    waits = threading.Thread(target=lambda: waiting.run(period=0.001, max_cycles=1))
    waits.start()
    deadline = time.monotonic() + 5
    while not _offers_lifecycle(domain, '/waiting') and time.monotonic() < deadline:
        time.sleep(0.001)
    assert _offers_lifecycle(domain, '/waiting')
    while waiting.state != 'inactive' and time.monotonic() < deadline:
        time.sleep(0.001)
    done = domain.component('tool').manager(timeout=3).transition('/waiting', 'activate').wait(5).done
    if not done:
        crom.shutdown()
    waits.join(10)
    crom.clear_shutdown()
    assert done
    assert (waiting.steps, waiting.told[-1]) == (1, 'activate')
    assert status_of(lambda: _Counter(domain, 'x').run(hz=10, lifecycle_services='yes')) == crom.Status.ARGUMENT


def test_a_component_without_its_step_says_so(domain):
    plain = domain.component('plain')
    with pytest.raises(crom.Error) as caught:
        plain.run(hz=100, max_cycles=1)
    assert caught.value.status == crom.Status.ARGUMENT
    assert "component 'plain' has no step" in str(caught.value)
    chain = crom.Chain('rt', period=0.001)
    assert status_of(chain.add, plain) == crom.Status.ARGUMENT


def test_classes_and_functions_share_a_chain_of_the_process(monkeypatch):
    domain = _PROCESS_DOMAIN
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    monkeypatch.setenv('CROM_AUTOSTART', '0')
    n = next(_counter)
    fast = _Counter(domain, f'fast{n}', stop_at=40)
    slow = _Governed(domain, f'slow{n}')
    plain = domain.component(f'plain{n}')
    by_function = []
    main_loop = crom.Chain('main_loop', period=0.002)
    main_loop.add(fast)
    main_loop.add(slow, hz=250.0)
    main_loop.add(plain, lambda cycle: by_function.append(cycle.number))
    reports = crom.run(main_loop)
    (whole, stages), = reports.chains
    assert stages[0].steps == fast.steps == 40
    assert 18 <= slow.steps <= 22
    assert len(by_function) >= 39
    assert slow.told == ['configure', 'activate']
    # A chain alone runs too.
    again = crom.Chain('again', period=0.001)
    counter = _Counter(domain, f'again{n}', stop_at=3)
    again.add(counter)
    assert crom.run(again).chains[0][1][0].steps == 3


def test_a_sequence_takes_classes_too(domain):
    first = _Counter(domain, 'first', stop_at=5)
    second = _Governed(domain, 'second')
    sequence = crom.Sequence()
    sequence.add(first)
    sequence.add(second)
    sequence.run(period=0.001, handle_signals=False)
    assert (first.steps, second.steps) == (5, 5)
    assert second.told == ['configure', 'activate']


# D-161: activities wake on new data, on requests and on triggers of their component.
def test_an_activity_runs_on_new_data_without_a_clock(domain):
    writer, listener = domain.component('writer'), domain.component('listener')
    scan = listener.connect_in(String, '/scan161')
    got = []

    def listen(cycle):
        got.append((time.monotonic(), scan.get().data))
        cycle.stop()

    listener.activity('listen', listen, on_new_data=[scan])
    thread, _out = _publish_later(writer, '/scan161', 0.2)
    published = time.monotonic() + 0.2
    started = time.monotonic()
    reports = crom.run(listener)
    thread.join()
    assert [data for _, data in got] == ['news']
    assert got[0][0] - published < 0.1 and got[0][0] - started >= 0.15
    assert reports.activities[0].steps == 1
    # Inputs, not names of topics.
    assert status_of(listener.activity, 'x', listen, on_new_data=['/scan161']) == crom.Status.ARGUMENT


# D-179: what a schedule names is found when the run starts, whatever the order.
def test_a_port_only_the_schedule_keeps_lives_for_the_run(domain):
    class Listener(crom.Component):
        def __init__(self):
            super().__init__('local_ports', '/', domain_id=8, shm_dir=domain.dir)
            # Not kept by the component: the schedule keeps it, so the run finds it.
            local = self.connect_in(String, '/local179')
            self.got = []
            self.schedule(on_new_data=local, max_cycles=1)
            self.alive = weakref.ref(local)

        def step(self, cycle):
            self.got.append(self.alive().get().data)

    writer, listener = domain.component('writer179'), Listener()
    thread, _out = _publish_later(writer, '/local179', 0.1)
    reports = crom.run(listener)
    thread.join()
    assert listener.got == ['news'] and reports.activities[0].steps == 1


def test_a_port_closed_before_the_run_is_said_never_a_crash(domain):
    node = domain.component('closer')
    scan = node.connect_in(String, '/closed179')
    out = node.connect_out(String, '/closed179b')
    node.activity('listen', lambda cycle: None, on_new_data=[scan], outputs=[out], max_cycles=1)
    out.close()
    with pytest.raises(crom.Error) as caught:
        crom.run(node)
    said = str(caught.value)
    assert "activity 'listen' of component 'closer'" in said and 'port 1 of 2 (a Out)' in said, said
    assert 'was closed before the run' in said, said
    # A chain says the same.
    other = domain.component('closer2')
    gone = other.connect_in(String, '/closed179c')
    chain = crom.Chain('rt', hz=100.0, max_cycles=1)
    chain.add(other, lambda cycle: None, inputs=[gone])
    gone.close()
    with pytest.raises(crom.Error) as caught:
        crom.run(chain)
    assert "chain 'rt', step 1 (component 'closer2')" in str(caught.value), str(caught.value)


def test_an_activity_wakes_on_inputs_it_does_not_own_and_on_topics(domain):
    # D-162, D-173: under a clock of a minute, woken by the data of an input another part of
    # the program reads, or of a topic by name; the input is read where the program keeps it.
    for how in ('on_new_data_of', 'on_topics'):
        writer, listener = domain.component(f'writer_{how}'), domain.component(f'listener_{how}')
        topic = f'/scan_{how}'
        scan = listener.connect_in(String, topic)
        got = []

        def listen(cycle):
            got.extend(m.data for m, _ in scan.drain())
            if got:
                cycle.stop()

        woken = {how: [scan] if how == 'on_new_data_of' else [topic]}
        # Besides its clock, at most 100 runs a second for the data.
        listener.activity('listen', listen, period=60.0, at_most=100.0, **woken)
        thread, _out = _publish_later(writer, topic, 0.3)
        started = time.monotonic()
        crom.run(listener)
        thread.join()
        assert got == ['news'] and time.monotonic() - started < 30, how
    node = domain.component('checked')
    assert status_of(node.activity, 'x', lambda c: None, period=1.0, on_new_data_of=['/t']) == crom.Status.ARGUMENT
    assert status_of(node.activity, 'y', lambda c: None, period=1.0, on_topics=['/t', '/t']) == crom.Status.ARGUMENT


def test_an_activity_asks_its_rate_of_its_configuration(domain):
    # hz_from: asked when the component becomes active; the schedule is the most often it runs.
    node = domain.component('planner')
    rate = node.param('rate', 20.0)
    times = []

    def plan(cycle):
        times.append(time.monotonic())
        if len(times) == 4:
            cycle.stop()

    node.activity('plan', plan, hz=500.0, hz_from=rate.get)
    crom.run(node)
    assert times[-1] - times[0] >= 0.14, 'at 20 Hz, not 500'
    assert status_of(node.activity, 'z', plan, hz=1.0, hz_from=5.0) == crom.Status.ARGUMENT


def test_a_step_given_to_run_wakes_on_its_inputs_as_an_activity(domain):
    # D-161, D-173: a step that wakes on its own inputs runs as an activity of one step.
    writer, listener = domain.component('writer_run'), domain.component('listener_run')
    scan = listener.connect_in(String, '/scan_run')
    got = []

    def listen(cycle):
        # The first cycle of its clock comes at once, before the data.
        if scan.get() is not None:
            got.append(scan.get().data)
            cycle.stop()

    thread, _out = _publish_later(writer, '/scan_run', 0.3)
    started = time.monotonic()
    listener.run(listen, hz=1 / 60, inputs=[scan], on_new_data=[scan], at_most=100.0)
    thread.join()
    assert got == ['news'] and time.monotonic() - started < 30
    assert status_of(listener.run, listen, hz=1.0, hz_from=lambda: 1.0) == crom.Status.ARGUMENT


def _serve_three_in_a_slow_chain(domain, at_most=None):
    """Three requests asked in turn to a step of a chain with a clock of 30 s woken by requests,
    at most ``at_most`` times per second if given: how many times the step ran and how long
    the run took. On any load (16.18), with at_most its runs are its first, by the clock, and
    at most one per gap among the instants that passed (a run serves every request there, also
    those that come while it serves); with the old rule the second waited for the clock."""
    node, asker = domain.component('server'), domain.component('asker')
    server = node.serve(AddTwoInts, '/add181')
    served, steps = [0], [0]

    def answer(cycle):
        steps[0] += 1
        served[0] += server.serve(add)
        if served[0] >= 3:
            cycle.stop()

    chain = crom.Sequence()
    chain.add(node, answer, [server], on_request=True, at_most=at_most)
    client = asker.client(AddTwoInts, '/add181')

    def ask():
        deadline = time.monotonic() + 10.0
        while not client.server_ready() and time.monotonic() < deadline:
            time.sleep(0.005)
        time.sleep(0.1)
        for n in (1, 2, 3):
            assert client.ask(AddTwoInts.Request(a=n, b=1), timeout=10.0).sum == n + 1

    asking = threading.Thread(target=ask)
    asking.start()
    start = time.monotonic()
    chain.run(period=30.0, handle_signals=False)
    took = time.monotonic() - start
    asking.join()
    assert served[0] == 3
    return steps[0], took


def test_a_step_of_a_chain_with_a_slow_clock_serves_each_request_as_it_comes(domain):
    # D-181: without at_most, each request as it comes, not once per cycle of the chain.
    _, took = _serve_three_in_a_slow_chain(domain)
    assert took < 10.0, took


def test_with_at_most_a_step_on_requests_waits_for_its_gap_not_for_its_clock(domain):
    steps, took = _serve_three_in_a_slow_chain(domain, at_most=5.0)
    assert steps <= 2 + int(took / 0.2) and took < 10.0, (steps, took)


def test_an_activity_answers_requests_as_they_come(domain):
    node, asker = domain.component('server'), domain.component('asker')
    server = node.serve(AddTwoInts, '/add161')
    served = []

    def answer(cycle):
        served.append(server.serve(add))

    node.activity('answer', answer, on_request=[server])
    client = asker.client(AddTwoInts, '/add161')
    answers = []

    def ask():
        for n in (1, 2, 3):
            answers.append(client.ask(AddTwoInts.Request(a=n, b=1), timeout=5.0).sum)
        crom.shutdown()

    asking = threading.Thread(target=ask)
    asking.start()
    crom.run(node)
    asking.join(10)
    crom.clear_shutdown()
    assert answers == [2, 3, 4]
    assert sum(served) == 3
    assert status_of(node.activity, 'x', answer, on_request=[client]) == crom.Status.ARGUMENT


def test_activities_of_a_component_share_its_triggers_across_threads(domain):
    component = domain.component('robot')
    news = component.trigger('news')
    raised, woken = [], []

    # Raised again once the raise before woke the other, four times: ordered by what each saw,
    # not by a time, which only real time promises (16.18). The cycle number ends a hang.
    def raising(cycle):
        if len(woken) >= 4 or cycle.number >= 5000:
            cycle.stop()
        elif len(woken) == len(raised) and cycle.number % 5 == 0:
            raised.append(time.monotonic())
            news.raise_()

    def woke(cycle):
        woken.append((time.monotonic(), threading.get_ident()))

    component.activity('raising', raising, period=0.002, raises=[news])
    component.activity('woke', woke, on=[news])
    crom.run(component)
    assert len(woken) == len(raised) == 4, (raised, woken)
    # Each wake comes after its raise, and in a thread of its own.
    assert all(w >= r for (w, _), r in zip(woken, raised)), (raised, woken)
    assert threading.get_ident() not in {t for _, t in woken}
    # A trigger of another component is not one of its own.
    foreign = domain.component('other').trigger('theirs')
    component.activity('x', woke, on=[foreign])
    assert status_of(crom.run, component) == crom.Status.ARGUMENT
    assert status_of(component.trigger, 3) == crom.Status.ARGUMENT


def test_an_activity_runs_in_the_calling_thread_when_it_says_so(domain):
    component = domain.component('robot')
    here, there = [], []

    def mine(cycle):
        here.append(threading.get_ident())
        if cycle.number == 5:
            cycle.stop()

    component.activity('mine', mine, period=0.002, in_calling_thread=True)
    component.activity('theirs', lambda cycle: there.append(threading.get_ident()), period=0.002)
    reports = crom.run(component)
    assert set(here) == {threading.get_ident()} and len(here) == 5
    assert there and threading.get_ident() not in set(there)
    assert reports.activities[0].steps == 5
    # One at most asks for this thread.
    twice = domain.component('twice')
    twice.activity('one', mine, period=0.002, in_calling_thread=True)
    twice.activity('two', mine, period=0.002, in_calling_thread=True)
    assert status_of(crom.run, twice) == crom.Status.ARGUMENT
    # Alone, an activity runs here by itself.
    alone = domain.component('alone')
    seen = []
    alone.activity('only', lambda c: seen.append(threading.get_ident()) or c.stop(), period=0.001)
    crom.run(alone)
    assert seen == [threading.get_ident()]


def test_a_component_starts_where_it_says_and_runs_its_activities_once(domain):
    component = domain.component('robot')
    told, steps = [], []
    component.on_transition = told.append
    component.start_in('inactive')

    def step(cycle):
        steps.append(cycle.number)
        cycle.stop()

    component.activity('work', step, period=0.002)
    running = threading.Thread(target=lambda: crom.run(component))
    running.start()
    deadline = time.monotonic() + 5
    while not _offers_lifecycle(domain, '/robot') and time.monotonic() < deadline:
        time.sleep(0.001)
    offered = _offers_lifecycle(domain, '/robot')
    while component.state != 'inactive' and time.monotonic() < deadline:
        time.sleep(0.001)
    done = domain.component('tool').manager(timeout=3).transition('/robot', 'activate').wait(5).done
    if not done:
        crom.shutdown()
    running.join(10)
    crom.clear_shutdown()
    assert offered and done
    assert told == ['configure', 'activate'] and steps == [1]
    assert status_of(component.start_in, 'running') == crom.Status.ARGUMENT
    # A component with no activity (or whose activities ran) lives until the run is
    # stopped, as a node that only spins: here, until shutdown.
    left = []
    living = threading.Thread(target=lambda: left.append(crom.run(component)))
    living.start()
    time.sleep(0.1)
    assert living.is_alive()
    crom.shutdown()
    living.join(10)
    crom.clear_shutdown()
    assert left and left[0].activities == []


def test_the_process_starts_where_it_says(monkeypatch):
    # D-124, D-161: activities of the process start it inactive when it says so.
    domain = _PROCESS_DOMAIN
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    monkeypatch.setenv('CROM_AUTOSTART', '0')
    steps = []
    crom.start_in('inactive')
    try:
        work = crom.activity('waits', lambda cycle: steps.append(cycle.number) or cycle.stop(), period=0.002)
        running = threading.Thread(target=lambda: crom.run(work))
        running.start()
        watcher = domain.component('starter')
        deadline = time.monotonic() + 10
        state = None
        while state != 'inactive' and time.monotonic() < deadline:
            try:
                state = watcher.observe('/pytest').state
            except crom.Error:
                pass
            time.sleep(0.01)
        assert state == 'inactive' and steps == []
        done = watcher.manager(timeout=3).transition('/pytest', 'activate').wait(5).done
        if not done:
            crom.shutdown()
        running.join(10)
        crom.clear_shutdown()
        # One step once activated; a cycle that met the activation is counted withheld (D-182),
        # so its number may be past 1.
        assert done and len(steps) == 1, steps
    finally:
        crom.start_in('active')
    assert status_of(crom.start_in, 'finalized') == crom.Status.ARGUMENT
    assert status_of(crom.start_in, 'asleep') == crom.Status.ARGUMENT


# D-163: what the binding did by itself is the core's now.
def test_a_generic_output_refuses_what_is_not_cdr_in_the_core(domain):
    component = domain.component('bridge')
    raw_out = component.connect_out_generic('/raw163', 'std_msgs/msg/String')
    typed_in = component.connect_in(String, '/raw163')
    for bad in (b'', b'\x00', b'\x00\x01\x00', b'\x00\x00\x00\x00abc', b'\x01\x00\x00\x00abc', bytearray(b'xy')):
        with pytest.raises(crom.Error) as caught:
            raw_out.set(bad)
        assert caught.value.status == crom.Status.ARGUMENT and '/raw163' in str(caught.value), bad
    assert not typed_in.updated(), 'nothing refused is published'
    assert raw_out.set(bytearray(String(data='ok').encode())) == 1
    assert typed_in.get().data == 'ok'


def test_serve_answers_what_it_can_and_raises_the_first_failure_at_the_end(domain, monkeypatch):
    node = domain.component('node')
    server = node.serve(AddTwoInts, '/add163')
    client = node.client(AddTwoInts, '/add163')

    def answers(count):
        got, deadline = {}, time.monotonic() + 10
        while len(got) < count and time.monotonic() < deadline:
            client.wait(1.0)
            while (taken := client.take()) is not None:
                got[taken[0]] = taken[1].sum
        return got

    def answer(request):
        if request.a == 2:
            raise ValueError('two')
        if request.a == 3:
            return 'not a response'
        if request.a == 5:
            raise KeyboardInterrupt
        return add(request)

    # Nothing asked: nothing answered.
    assert server.serve(answer) == 0
    numbers = [client.call(AddTwoInts.Request(a=a, b=10)) for a in (1, 2, 3, 4)]
    assert server.wait(5)
    with pytest.raises(ValueError, match='two'):
        server.serve(answer)
    assert answers(2) == {numbers[0]: 11, numbers[3]: 14}, 'the others are still answered'
    assert not server.wait(0), 'the failed ones are taken, not answered'
    # A response of another type is a failure of the code, said as itself.
    client.call(AddTwoInts.Request(a=3, b=0))
    assert server.wait(5)
    assert status_of(server.serve, answer) == crom.Status.MESSAGE
    # Not even Ctrl-C crosses the library: raised at the end, the others answered.
    numbers = [client.call(AddTwoInts.Request(a=a, b=1)) for a in (5, 6)]
    assert server.wait(5)
    with pytest.raises(KeyboardInterrupt):
        server.serve(answer)
    assert answers(1) == {numbers[1]: 7}
    # A request that cannot be read is not answered, and said by the core.
    real = crom._decode

    def unreadable(cls, data, *rest):
        value = real(cls, data, *rest)
        if cls is AddTwoInts.Request and value.a == 13:
            raise crom.Error(crom.Status.MESSAGE, 'garbled')
        return value

    monkeypatch.setattr(crom, '_decode', unreadable)
    numbers = [client.call(AddTwoInts.Request(a=a, b=1)) for a in (13, 7)]
    assert server.wait(5)
    with pytest.raises(crom.Error) as caught:
        server.serve(add)
    assert caught.value.status == crom.Status.MESSAGE and 'could not be read' in str(caught.value)
    assert answers(1) == {numbers[1]: 8}
    monkeypatch.undo()
    # The answer cannot use or close its own server while the core serves.
    client.call(AddTwoInts.Request(a=1, b=1))
    assert server.wait(5)
    assert status_of(server.serve, lambda request: server.take()) == crom.Status.WOULD_BLOCK
    client.call(AddTwoInts.Request(a=1, b=1))
    assert server.wait(5)
    assert status_of(server.serve, lambda request: server.close()) == crom.Status.WOULD_BLOCK
    # Still whole afterwards.
    number = client.call(AddTwoInts.Request(a=20, b=22))
    assert server.wait(5) and server.serve(add) == 1
    assert answers(1) == {number: 42}
    assert status_of(server.serve, 'answer') == crom.Status.ARGUMENT


def test_the_filter_of_a_goal_runs_in_the_core_and_its_failure_is_raised(domain, monkeypatch):
    node = domain.component('node')

    def accept(goal):
        if goal.order == 7:
            raise ValueError('seven')
        return goal.order >= 0

    server = node.serve_action(Fibonacci, '/fib163', accept=accept, when_busy='queue')
    clients = [node.action_client(Fibonacci, '/fib163') for _ in range(4)]
    for client, order in zip(clients, (-1, 7, 2, 3)):
        client.send(Fibonacci.Goal(order=order))
    # Refused, refused on a failure, taken: the failure is raised once the goal is known...
    with pytest.raises(ValueError, match='seven'):
        server.goal()
    # ...and the goal taken comes with the next call, as new.
    goal = server.goal()
    assert goal == Fibonacci.Goal(order=2) and server.started
    assert server.goal() == goal and not server.started
    assert status_of(clients[0].result) == crom.Status.UNANSWERED
    assert status_of(clients[1].result) == crom.Status.UNANSWERED
    server.succeed(Fibonacci.Result(sequence=[0, 1, 1, 2]))
    assert server.goal() == Fibonacci.Goal(order=3) and server.started
    server.succeed(Fibonacci.Result())
    # A goal that cannot be read is refused, and said by the core.
    real = crom._decode

    def unreadable(cls, data, *rest):
        value = real(cls, data, *rest)
        if cls is Fibonacci.Goal and value.order == 9:
            raise crom.Error(crom.Status.MESSAGE, 'garbled')
        return value

    monkeypatch.setattr(crom, '_decode', unreadable)
    clients[0].send(Fibonacci.Goal(order=9))
    with pytest.raises(crom.Error) as caught:
        server.goal()
    assert caught.value.status == crom.Status.MESSAGE and 'could not be read' in str(caught.value)
    assert server.goal() is None and not server.started
    monkeypatch.undo()
    # The filter cannot use its own server meanwhile.
    reentrant = node.serve_action(Fibonacci, '/fib163b', accept=lambda g: reentrant.goal())
    other = node.action_client(Fibonacci, '/fib163b')
    other.send(Fibonacci.Goal(order=1))
    assert status_of(reentrant.goal) == crom.Status.WOULD_BLOCK
    assert reentrant.goal() is None
    # Without a filter the first goal is taken without being read by the binding.
    plain = node.serve_action(Fibonacci, '/fib163c')
    asker = node.action_client(Fibonacci, '/fib163c')
    asker.send(Fibonacci.Goal(order=-5))
    assert plain.goal() == Fibonacci.Goal(order=-5) and plain.started


def test_an_action_client_waits_for_news_in_one_call_of_the_core(domain):
    node = domain.component('node')
    client = node.action_client(Fibonacci, '/fib163w')
    # Nothing followed: nothing happens, and it waits its time.
    assert client.wait(0) is False
    start = time.monotonic()
    assert client.wait(0.25) is False
    assert 0.2 <= time.monotonic() - start < 2.0
    for bad in (-1, '1', None, float('nan'), True):
        assert status_of(client.wait, bad) == crom.Status.ARGUMENT, bad
    stop = threading.Event()

    def work():
        with domain.component('server') as other:
            server = other.serve_action(Fibonacci, '/fib163w')
            sequence = []
            while not stop.is_set():
                fibonacci_step(server, sequence)
                time.sleep(0.02)
            server.close()

    worker = threading.Thread(target=work)
    worker.start()
    try:
        deadline = time.monotonic() + 10
        while not client.server_ready() and time.monotonic() < deadline:
            time.sleep(0.005)
        client.send(Fibonacci.Goal(order=3))
        news, outcome = 0, None
        while outcome is None and time.monotonic() < deadline:
            assert client.wait(5), 'woken by what the server says'
            news += client.feedback() is not None
            outcome = client.result()
        assert outcome == crom.Outcome('succeeded', Fibonacci.Result(sequence=[0, 1, 1, 2, 3]))
        assert news >= 1
    finally:
        stop.set()
        worker.join()


def test_waits_are_one_call_of_the_core(domain):
    import os
    import signal
    node = domain.component('node')
    reader = node.connect_in(String, '/w163')
    generic = node.connect_in_generic('/w163', 'std_msgs/msg/String')
    server = node.serve(AddTwoInts, '/w163')
    client = node.client(AddTwoInts, '/w163')
    # Longer than the slices of before, and on time.
    for wait in (reader.wait, generic.wait, server.wait, client.wait):
        start = time.monotonic()
        assert wait(0.25) is False
        assert 0.2 <= time.monotonic() - start < 2.0, wait
        assert wait(0) is False
        for bad in (-1, '1', None, float('nan'), True):
            assert status_of(wait, bad) == crom.Status.ARGUMENT, (wait, bad)
    # Ctrl-C during a wait is raised as Python would, and the interpreter has its handlers.
    before = signal.getsignal(signal.SIGINT)
    for wait in (reader.wait, server.wait, client.wait):
        threading.Timer(0.1, os.kill, (os.getpid(), signal.SIGINT)).start()
        start = time.monotonic()
        with pytest.raises(KeyboardInterrupt):
            wait(1.0)
        assert time.monotonic() - start < 3.0
        assert signal.getsignal(signal.SIGINT) is before
        assert crom.why() is None
    # A stop the program asks for is no Ctrl-C: it stays, for crom.ok() to say.
    threading.Timer(0.1, crom.shutdown, ('enough',)).start()
    try:
        assert reader.wait(0.5) is False
        assert crom.why() == crom.Why('requested', 0, 'enough')
    finally:
        crom.clear_shutdown()
    # Woken by what comes.
    out = node.connect_out(String, '/w163')
    threading.Timer(0.1, out.set, (String(data='now'),)).start()
    start = time.monotonic()
    assert reader.wait(20) and time.monotonic() - start < 5


def test_rates_and_clockless_activities_are_the_cores(domain):
    node = domain.component('node')
    scan = node.connect_in(String, '/s163')
    clockless = node.activity('listen', lambda cycle: None, on_new_data=[scan], at_most=50.0)
    schedule = clockless._alive[0]
    assert schedule.period_ns == 0, 'no period of the binding: the core looks at its own pace'
    assert schedule.run_flags & crom._lib.RUN_WITHOUT_CLOCK
    assert schedule.at_most_ns == 20_000_000
    clocked = node.activity('tick', lambda cycle: None, hz=10.0, on_new_data=[scan])
    assert clocked._alive[0].period_ns == 100_000_000
    assert not clocked._alive[0].run_flags & crom._lib.RUN_WITHOUT_CLOCK
    for bad in (0, -1.0, float('nan'), float('inf'), 1e12, True, '5'):
        assert status_of(node.activity, 'bad', lambda cycle: None, on_new_data=[scan], at_most=bad) == \
            crom.Status.ARGUMENT, bad
        assert status_of(crom.Sequence().add, node, lambda cycle: None, period=1.0, at_most=bad) == \
            crom.Status.ARGUMENT, bad
    # A clockless activity with a deadline still holds together.
    node.activity('late', lambda cycle: None, on_new_data=[scan], deadline=0.5)


def test_has_new_by_name_asks_the_core(domain):
    sequence = crom.Sequence()
    data = sequence.trigger_on('data', ['/n163'])
    assert data.has_new('/n163') is False and data.has_new(0) is False, 'nothing before it runs'
    listener, writer = domain.component('listener'), domain.component('writer')
    told = []

    def listen(cycle):
        if data.fired():
            told.append((data.has_new('/n163'), data.has_new('/other'), data.has_new(''),
                         data.has_new(True), data.has_new(1.5), data.has_new(-1)))

    sequence.add(listener, listen, period=3600.0, on=[data], at_most=100.0)
    thread, _out = _publish_later(writer, '/n163', 0.1)
    sequence.run(period=0.15, max_cycles=3, handle_signals=False)
    thread.join()
    assert told == [(True, False, False, False, False, False)], told


def test_a_class_offers_the_lifecycle_services_by_where_it_starts(domain):
    unconfigured = _Governed(domain, 'unconfigured163')
    unconfigured.start_in('unconfigured')
    running = threading.Thread(
        target=lambda: unconfigured.run(period=0.001, max_cycles=1))
    running.start()
    deadline = time.monotonic() + 5
    while not _offers_lifecycle(domain, '/unconfigured163') and time.monotonic() < deadline:
        time.sleep(0.001)
    try:
        assert _offers_lifecycle(domain, '/unconfigured163')
    finally:
        crom.shutdown()
        running.join(10)
        crom.clear_shutdown()
    # Said by hand, it is what is said.
    told = _Governed(domain, 'told163', stop_at=2)
    told.run(period=0.001, lifecycle_services=False)
    assert told.told == ['configure', 'activate']


def test_the_testing_kit_takes_its_domain_and_daemon_from_the_core():
    import stat
    from crom import testing
    with testing.Domain() as a, testing.Domain(number=42) as b:
        assert str(a.dir).startswith('/dev/shm/crom-test-') and a.dir != b.dir
        assert stat.S_IMODE(a.dir.stat().st_mode) == 0o700
        assert 100 <= a.number < 200 and b.number == 42
        assert a.env['ROS_DOMAIN_ID'] == str(a.number) and b.env['ROS_DOMAIN_ID'] == '42'
        daemon = testing.FakeDaemon(a)
        with daemon:
            assert (a.dir / '.cromd.lock').exists()
            # One daemon of a domain: a second one is refused.
            with pytest.raises(crom.Error):
                with testing.FakeDaemon(a):
                    pass
        # Let go: it can be taken again.
        with testing.FakeDaemon(a):
            pass
        left = a.dir
    assert not left.exists()


class Blinker(crom.Component):
    """Taken to work by its program before its run (9.11), with its own on_transition."""

    def __init__(self, directory):
        super().__init__('blinker', '/', domain_id=8, shm_dir=directory)
        self.start_in('unconfigured')
        self.said, self.steps, self.refuse = [], 0, None

    def step(self, cycle):
        self.steps += 1

    def on_transition(self, name):
        self.said.append(name)
        return name != self.refuse


def test_a_class_makes_its_transitions_by_hand_before_its_run_with_its_own_code(domain):
    node = Blinker(domain.dir)
    assert node.transition('configure') and node.transition('activate')
    report = node.run(hz=1000, max_cycles=3)
    assert (report.steps, node.steps, node.said) == (3, 3, ['configure', 'activate'])
    # Its code refuses to activate again; code given by hand is used instead of its own.
    assert node.transition('deactivate')
    node.refuse = 'activate'
    assert not node.transition('activate')
    assert node.transition('activate', lambda name: True)
    assert node.said == ['configure', 'activate', 'deactivate', 'activate']
    assert node.state == 'active'
    # The words of the states and transitions are the core's.
    assert crom._STATES == {'unconfigured': 1, 'inactive': 2, 'active': 3, 'finalized': 4}
    assert crom._TRANSITIONS[60] == 'error'


# ---- A component says how it runs (D-174) ----

class _Talker(crom.Component):

    def __init__(self, domain, until):
        super().__init__('talker', domain_id=8, shm_dir=domain.dir)
        self.out = self.connect_out(String, '/declared_chatter')
        self._until = until
        self.schedule(period=0.02)

    def step(self, cycle):
        self.out.set(String(data=str(cycle.number)))
        if cycle.number >= self._until:
            cycle.stop()


class _Listener(crom.Component):

    def __init__(self, domain):
        super().__init__('listener', domain_id=8, shm_dir=domain.dir)
        self.chatter = self.connect_in(String, '/declared_chatter')
        self.heard = []
        self.schedule(on_new_data=self.chatter)

    def step(self, cycle):
        self.heard.extend(m.data for m, _ in self.chatter.drain())


class _Adder(crom.Component):

    def __init__(self, domain, answers):
        super().__init__('adder', domain_id=8, shm_dir=domain.dir)
        self.sum = self.serve(AddTwoInts, '/declared_add')
        self.schedule(on_request=self.sum, max_cycles=answers)

    def step(self, cycle):
        self.sum.serve(add)


class _Both(_Counter):

    def __init__(self, domain):
        super().__init__(domain, 'both')
        self.schedule(period=0.001)
        self.activity('report', lambda cycle: None, period=0.001)


def test_a_class_declares_its_schedule_and_run_runs_it_here(domain):
    counter = _Counter(domain, 'counter', stop_at=5)
    own = counter.schedule(period=0.002)
    assert own.name == 'counter'
    report = counter.run()
    assert (report.steps, report.stop, counter.steps) == (5, crom.Stop.STEP, 5)
    # Used up by the run: run() again has nothing declared, and says how to say it.
    with pytest.raises(crom.Error) as caught:
        counter.run()
    assert 'declares no schedule' in str(caught.value)
    # Declared twice: said at once; and signals are of a run with its step.
    twice = _Counter(domain, 'twice', stop_at=1)
    twice.schedule(period=0.002)
    assert status_of(twice.schedule, period=0.003) == crom.Status.ARGUMENT
    assert status_of(lambda: twice.run(handle_signals=False)) == crom.Status.ARGUMENT
    # A step given to run() wakes on its own inputs and servers (D-173: as an activity of one
    # step, test_a_step_given_to_run_wakes_on_its_inputs_as_an_activity); waking on what it does
    # not own is of a schedule.
    plain = domain.component('plain')
    text = plain.connect_in(String, '/declared_plain')
    assert status_of(lambda: plain.run(lambda c: None, hz=1.0, on_new_data_of=[text])) == crom.Status.ARGUMENT


def test_components_with_their_own_schedules_run_together_on_data_and_by_rate(domain):
    talker, listener = _Talker(domain, 10), _Listener(domain)
    reports = crom.run(talker, listener)
    assert [r.stop for r in reports.activities] == [crom.Stop.STEP, crom.Stop.TOGETHER]
    assert reports.activities[0].steps == 10
    assert len(listener.heard) >= 8
    assert listener.heard == [str(i + 1) for i in range(len(listener.heard))]


def test_several_classes_with_different_rates_run_each_at_its_own(domain):
    fast, middle, slow = _Counter(domain, 'fast', stop_at=50), _Counter(domain, 'middle'), _Counter(domain, 'slow')
    fast.schedule(period=0.01)
    middle.schedule(period=0.025)
    slow.schedule(period=0.1)
    steps = [r.steps for r in crom.run(fast, middle, slow).activities]
    # Half a second: 50 at 100 Hz, about 20 at 40 Hz and 5 at 10 Hz.
    assert steps[0] == 50
    assert 14 <= steps[1] <= 26, steps
    assert 3 <= steps[2] <= 7, steps


def test_a_server_declares_its_schedule_on_its_requests(domain):
    adder = _Adder(domain, 3)
    client = domain.component('asking').client(AddTwoInts, '/declared_add')
    answered = []

    def ask():
        for n in range(3):
            time.sleep(0.03)
            answered.append(client.ask(AddTwoInts.Request(a=n, b=1), timeout=5).sum)

    asker = threading.Thread(target=ask)
    asker.start()
    report = adder.run()
    asker.join(10)
    assert (report.steps, report.stop) == (3, crom.Stop.MAX_CYCLES)
    assert answered == [1, 2, 3]


def test_a_trigger_wakes_a_declared_schedule_of_another_component(domain):
    planner, follower = _Counter(domain, 'planner', stop_at=20), _Counter(domain, 'follower')
    ready = planner.trigger('ready')
    planner_step = planner.step

    def plan(cycle):
        if cycle.number % 2 == 0 and cycle.number <= 8:
            ready.raise_()
        planner_step(cycle)

    planner.step = plan
    planner.schedule(period=0.005, raises=ready)
    follower.schedule(on=ready)
    crom.run(planner, follower)
    assert follower.steps == 4


def test_a_schedule_and_activities_on_one_component_are_refused_by_the_run(domain):
    with pytest.raises(crom.Error) as caught:
        crom.run(_Both(domain))
    assert caught.value.status == crom.Status.ARGUMENT
    assert 'make its step one more activity' in str(caught.value)


# ---- A declared schedule is one cycle, which drives its component (D-174) ----

class _Placed(crom.Component):
    """Says when each of its cycles was due, the pages of status it sees, and its transitions."""

    def __init__(self, domain, name, **when):
        super().__init__(name, domain_id=8, shm_dir=domain.dir)
        self._status = os.path.join(domain.dir, 'status')
        self.due, self.pages, self.threads, self.told = [], [], [], []
        self.schedule(**when)

    def on_transition(self, transition):
        self.told.append((transition, threading.get_ident()))
        return True

    def step(self, cycle):
        self.due.append(time.monotonic_ns() - round(cycle.late * 1e9))
        self.pages.append(sum(1 for f in os.listdir(self._status) if f.endswith('.status')))
        self.threads.append(threading.get_ident())


def test_a_declared_schedule_is_one_cycle_that_keeps_its_place_in_an_order(domain):
    # An order of one place, at +7 ms of 20 ms, as `crom schedule set` writes it.
    os.makedirs(domain.dir, exist_ok=True)
    with open(os.path.join(domain.dir, '.schedule'), 'w') as table:
        table.write('crom-schedule\t1\norder\tc\t0\t/placed\t20000000\t7000000\n')
    placed = _Placed(domain, 'placed', period=0.05, max_cycles=10)
    # Half a period away from its place when it starts.
    p = 20_000_000

    def past(at):
        return (at + p - 7_000_000) % p

    time.sleep(((p // 2 + p - past(time.monotonic_ns())) % p) / 1e9)
    report = placed.run()
    assert report.steps == 10
    # Each cycle due at its place, give or take the time between its start and its step.
    off = [past(d) for d in placed.due]
    assert all(d < 2_000_000 or d > p - 2_000_000 for d in off), off
    # One page while it ran: the component's, no cycle that only drives it.
    assert placed.pages == [1] * 10
    # Its transitions made by its own cycle, in the thread of its steps.
    assert [t for t, _ in placed.told] == ['configure', 'activate']
    assert all(thread == placed.threads[0] for _, thread in placed.told)


def test_each_declared_schedule_drives_its_component_in_its_own_thread(domain):
    a, b = _Placed(domain, 'a', period=0.003, max_cycles=30), _Placed(domain, 'b', period=0.005)
    reports = crom.run(a, b)
    assert reports.activities[0].stop == crom.Stop.MAX_CYCLES
    # Two pages, one per component; each made its transitions in the thread of its steps.
    assert set(a.pages) == {2}
    assert a.threads[0] != b.threads[0]
    for c in (a, b):
        assert [t for t, _ in c.told] == ['configure', 'activate']
        assert all(thread == c.threads[0] != threading.get_ident() for _, thread in c.told)


# ---- What fmrico met writing programs by hand (D-179) ----

def test_each_report_carries_the_name_of_what_ran(domain):
    node = domain.component('reporter')
    node.activity('main', lambda cycle: None, hz=200.0, max_cycles=2)
    node.activity('aux', lambda cycle: None, hz=200.0, max_cycles=5)
    reports = crom.run(node)
    assert [r.name for r in reports.activities] == ['/reporter:main', '/reporter:aux']
    # The schedule of a component is its one cycle, named as the component (8.31).
    declared = domain.component('declared')
    declared.step = lambda cycle: None
    declared.schedule(hz=200.0, max_cycles=2)
    assert [r.name for r in crom.run(declared).activities] == ['/declared']


def test_a_cycle_kept_after_its_step_says_so(domain):
    node = domain.component('keeper')
    kept = []
    node.activity('main', kept.append, hz=200.0, max_cycles=1)
    crom.run(node)
    assert kept[0].number == 1
    with pytest.raises(crom.Error) as caught:
        kept[0].stop()
    assert 'valid during its step' in str(caught.value)
    with pytest.raises(crom.Error):
        kept[0].span('late')


def test_a_run_takes_lists_mixed_with_chains(domain):
    loggers = [domain.component(f'logger{i}') for i in range(3)]
    for each in loggers:
        each.activity('main', lambda cycle: None, hz=100.0, max_cycles=3)
    sensor = domain.component('sensor179')
    chain = crom.Chain('rt', hz=100.0, max_cycles=3)
    chain.add(sensor, lambda cycle: None)
    reports = crom.run(loggers, chain)
    assert len(reports.activities) == 3 and len(reports.chains) == 1


def test_an_offset_staggers_activities_of_one_rate(domain):
    node = domain.component('stagger')
    a, b = [], []
    # Python is never real time: when a cycle starts is not promised (16.18), the instant it
    # was due is (its time less how late it began), as the core tells each step.
    def due(cycle):
        return cycle.now.nanoseconds - round(cycle.late * 1e9)

    node.activity('a', lambda cycle: a.append(due(cycle)), hz=20.0, max_cycles=5)
    node.activity('b', lambda cycle: b.append(due(cycle)), hz=20.0, offset=0.02)
    crom.run(node)
    assert len(a) == 5 and len(b) >= 3, (a, b)
    # Where b's instants fall after a's in the period, by phase (a thread that came late
    # begins a period later, on the same instants): the median of every pair.
    gaps = sorted((y - x) % 50_000_000 for x in a for y in b)
    assert 18_000_000 < gaps[len(gaps) // 2] < 22_000_000, (a, b)
    assert status_of(node.activity, 'c', lambda cycle: None, hz=20.0, offset=0.05) == crom.Status.ARGUMENT


def test_a_mailbox_wakes_an_activity_as_a_topic_does(domain):
    Int32 = crom.message('std_msgs/msg/Int32')
    mailbox = crom.Mailbox('numbers', Int32, 8)
    sender, receiver = mailbox.sender(), mailbox.receiver()
    node = domain.component('boxed')
    got = []
    node.activity('listen', lambda cycle: receiver.drain(lambda m: got.append(m.data)),
                  on_new_data=[receiver], max_cycles=3)

    def speak():
        for i in range(1, 4):
            time.sleep(0.03)
            sender.send(Int32(data=i))

    thread = threading.Thread(target=speak)
    thread.start()
    reports = crom.run(node)
    thread.join()
    assert got == [1, 2, 3] and reports.activities[0].steps == 3


def test_times_of_messages_are_assigned_both_ways():
    Header = crom.message('std_msgs/msg/Header')
    header = Header()
    now = crom.Time(1_700_000_000_123_456_789)
    header.stamp = now
    assert (header.stamp.sec, header.stamp.nanosec) == (1_700_000_000, 123_456_789)
    assert crom.Time(header.stamp) == now
    assert header.decode(header.encode()).stamp.nanosec == 123_456_789
    Duration = crom.message('builtin_interfaces/msg/Duration')
    assert crom.Duration(Duration(sec=-2, nanosec=500_000_000)) == crom.Duration(-1.5)
    # A stamp is no duration.
    with pytest.raises(crom.Error):
        crom.Time(Duration(sec=1, nanosec=0))


def test_an_activity_of_the_process_is_a_method_of_its_object(monkeypatch):
    # The class of ROS 2 that keeps it: crom.activity('talker', self.publish, hz=...).
    domain = _PROCESS_DOMAIN
    monkeypatch.setenv('CROM_SHM_DIR', domain.dir)
    monkeypatch.setenv('ROS_DOMAIN_ID', '8')
    monkeypatch.setenv('CROM_AUTOSTART', '0')

    class Talker:
        def __init__(self):
            self.count = 0
            self.activity = crom.activity('talker179', self.publish, hz=200.0, max_cycles=3)

        def publish(self, cycle):
            self.count += 1

    talker = Talker()
    crom.run(talker.activity)
    assert talker.count == 3


# D-162 "an activity too": woken by the data of inputs it does not own, generic ones too.
def test_an_activity_wakes_on_the_data_of_inputs_it_does_not_own(domain):
    writer, listener = domain.component('writer_of'), domain.component('watcher')
    scan = listener.connect_in(String, '/scan_of')
    raw = listener.connect_in_generic('/raw_of', 'std_msgs/msg/String')
    got = []

    def sense(cycle):
        scan.drain(lambda m, info: got.append(m.data))
        raw.drain(lambda data, info: got.append(len(data)))
        if len(got) >= 2:
            cycle.stop()

    listener.activity('sense', sense, on_new_data_of=[scan, raw])
    t1, _o1 = _publish_later(writer, '/scan_of', 0.2)
    t2, _o2 = _publish_later(writer, '/raw_of', 0.3)
    started = time.monotonic()
    reports = crom.run(listener)
    t1.join()
    t2.join()
    assert time.monotonic() - started < 0.9, 'woken by data, not by a clock'
    assert got[0] == 'news' and isinstance(got[1], int)
    assert reports.activities[0].steps >= 2
    # Inputs only, and only in a schedule.
    out = writer.connect_out(String, '/scan_of2')
    assert status_of(listener.activity, 'x', sense, on_new_data_of=[out]) == crom.Status.ARGUMENT
    assert status_of(listener.run, sense, hz=10, on_new_data_of=[scan]) == crom.Status.ARGUMENT


# Generic ports are ports as any other: in a schedule, as inputs, outputs and wakes.
def test_generic_ports_are_first_class_in_schedules(domain):
    writer, relay = domain.component('writer_g'), domain.component('relay_g')
    source = relay.connect_in_generic('/chatter_g', 'std_msgs/msg/String')
    sink = relay.connect_out_generic('/chatter_g_raw', 'std_msgs/msg/String')
    relayed = []

    def step(cycle):
        source.drain(lambda data, info: (sink.set(data), relayed.append(len(data))))
        if relayed:
            cycle.stop()

    relay.activity('relay', step, on_new_data=[source], outputs=[sink])
    thread, _out = _publish_later(writer, '/chatter_g', 0.2)
    crom.run(relay)
    thread.join()
    assert relayed


# Tf.why is of the thread that looked up, as in C++: two activities never overwrite it.
def test_tf_why_is_of_the_thread_that_looked_up(domain):
    tf = domain.component('asker_why').tf()
    assert tf.at('odom', 'base', T0) is None
    said = tf.why
    other = []
    thread = threading.Thread(target=lambda: other.append(tf.why))
    thread.start()
    thread.join()
    assert "'odom' does not exist" in said and other == ['']


# max_cycles: one rule, the core's: zero makes no sense (no limit: do not say it).
def test_max_cycles_zero_is_refused_as_in_every_language(domain):
    node = domain.component('zero_cycles')
    assert status_of(node.activity, 'x', lambda cycle: None, hz=10, max_cycles=0) == crom.Status.ARGUMENT
