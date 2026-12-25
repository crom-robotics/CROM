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

"""The other side of a cell of the matrix (D-173): `peer.py <feature> <clock> <woken>`.

It plays what the feature needs from outside (data, requests, goals, parameters, transforms,
transitions) and judges what the program of the cell reported on /m/out. It prints `PASS` or
`FAIL <why>` and ends with 0 or 1. Every judgement is on what the core promises (an order, a
value, a count, a stamp), with wide limits only where a wake-up is told from a slow clock.
"""

import struct
import sys
import threading
import time

import crom

String = crom.message('std_msgs/msg/String')
AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')
Fibonacci = crom.action('example_interfaces/action/Fibonacci')
# How long a cell may take to show what it must, whatever the load of the machine.
PATIENCE = 20.0


class Fail(Exception):
    pass


class Peer:
    def __init__(self, clock, woken):
        self.node = crom.Component('peer')
        self.reports = self.node.connect_in(String, '/m/out')
        self.seen = []          # (text, stamp in ns), in order
        self.stop = threading.Event()
        self.threads = []
        if woken == 'data':
            self.every(1.0 / clock, self._ticker())

    def _ticker(self):
        tick = self.node.connect_out(String, '/m/tick')
        count = [0]

        def beat():
            count[0] += 1
            tick.set(String(data=f'tick {count[0]}'))
        return beat

    def every(self, period, work):
        """Runs work() every period in a thread of its own until the end."""
        def loop():
            rate = crom.Rate(period=period)
            while not self.stop.is_set():
                work()
                rate.sleep()
        thread = threading.Thread(target=loop, daemon=True)
        thread.start()
        self.threads.append(thread)

    def look(self):
        for message, info in self.reports.drain():
            self.seen.append((message.data, info.stamp.nanoseconds))
        return self.seen

    def until(self, what, judge, timeout=PATIENCE):
        """Waits until judge(seen) is true; fails saying what was awaited and what came."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            verdict = judge(self.look())
            if verdict:
                return verdict
            time.sleep(0.01)
        raise Fail(f'{what}; seen: {self.tail()}')

    def tail(self, n=12):
        return [text for text, _ in self.seen[-n:]]

    def values(self, key):
        return [text.split(' ', 1)[1] for text, _ in self.look() if text.split(' ', 1)[0] == key]

    def close(self):
        self.stop.set()
        for thread in self.threads:
            thread.join(2.0)


def numbers(values, prefix):
    found = []
    for value in values:
        if value.startswith(prefix) and value[len(prefix):].isdigit():
            found.append(int(value[len(prefix):]))
    return found


def increasing(sequence):
    return all(a < b for a, b in zip(sequence, sequence[1:]))


def topic(peer):
    out = peer.node.connect_out(String, '/m/in')
    count = [0]

    def publish():
        count[0] += 1
        out.set(String(data=f'n{count[0]}'))
    peer.every(0.05, publish)

    def judge(_):
        echoed = numbers(peer.values('echo'), 'n')
        # The latest value each time: never one older than one echoed before.
        if not all(a <= b for a, b in zip(echoed, echoed[1:])):
            raise Fail(f'an older value after a newer one: {echoed}')
        return len(set(echoed)) >= 3
    peer.until('three echoes of the latest value', judge)


def drain(peer):
    out = peer.node.connect_out(String, '/m/in', crom.Options(history=32))
    burst = 0
    end = time.monotonic() + PATIENCE
    while time.monotonic() < end:
        burst += 1
        first = burst * 100
        for k in range(first, first + 10):
            out.set(String(data=f'd{k}'))
        time.sleep(0.5)
        got = numbers(peer.values('got'), 'd')
        if not increasing(got):
            raise Fail(f'drained out of order or twice: {got}')
        if all(k in got for k in range(first, first + 10)):
            return
    raise Fail(f'no burst of ten drained whole; seen: {peer.tail()}')


def service(peer):
    client = peer.node.client(AddTwoInts, '/m/add')
    for k in range(3):
        answer = client.ask(AddTwoInts.Request(a=k, b=100), timeout=PATIENCE)
        if answer.sum != k + 100:
            raise Fail(f'{k} + 100 answered {answer.sum}')


def trigger_request(peer):
    client = peer.node.client(AddTwoInts, '/m/add')
    # The first answer may wait for the server to start; then five in a row, each woken by
    # its request: a clock of 1 Hz alone would take four seconds or more.
    client.ask(AddTwoInts.Request(a=1, b=1), timeout=PATIENCE)
    # Each 0.1 s after the answer before: later than the step's at_most (20 Hz) allows another
    # run, so each wakes it; the clock alone would answer one a second.
    started = time.monotonic()
    for k in range(5):
        time.sleep(0.1)
        answer = client.ask(AddTwoInts.Request(a=k, b=7), timeout=PATIENCE)
        if answer.sum != k + 7:
            raise Fail(f'{k} + 7 answered {answer.sum}')
    took = time.monotonic() - started
    if took > 3.0:
        raise Fail(f'five requests took {took:.2f} s: answered by the clock, not woken by them')


def action(peer):
    client = peer.node.action_client(Fibonacci, '/m/fib')
    news = []
    outcome = client.ask(Fibonacci.Goal(order=5), timeout=PATIENCE, news=news.append)
    if outcome.status != 'succeeded' or list(outcome.result.sequence) != [0, 1, 1, 2, 3, 5]:
        raise Fail(f'ended {outcome.status} with {list(outcome.result.sequence)}')
    if not news:
        raise Fail('no feedback before the result')


def parameter(peer):
    peer.until('the default gain', lambda _: '1.0' in peer.values('gain'))
    asked = peer.node.manager().set_parameters('/cell', {'gain': 2.5})
    peer.until('the parameter set', lambda _: asked.outcome() is not None)
    if not asked.outcome().done:
        raise Fail(f'refused: {asked.outcome()}')
    peer.until('the new gain seen by the step', lambda _: '2.5' in peer.values('gain'))


def rate_param(peer):
    def judge(_):
        stamps = [int(v) for v in peer.values('tick')]
        return stamps if len(stamps) >= 6 else None
    stamps = peer.until('six steps', judge)
    gaps = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
    # The parameter says 5 Hz (200 ms) under a schedule of at most 50 Hz (20 ms).
    if min(gaps) < 100:
        raise Fail(f'steps {min(gaps):.0f} ms apart: the rate of the parameter (5 Hz) was not taken; {gaps}')


def _broadcast(peer, period):
    told = peer.node.tf_broadcaster()
    count = [0]

    def send():
        count[0] += 1
        told.send('odom', 'base', peer.node.now(), crom.Transform.from_xy_yaw(count[0] * 0.1, 0.0, 0.0))
    peer.every(period, send)


def tf(peer):
    _broadcast(peer, 0.05)

    def judge(_):
        xs = [float(v) for v in peer.values('tf')]
        return len(set(xs)) >= 3
    peer.until('three positions, updated', judge)


def tf_view(peer):
    _broadcast(peer, 0.02)

    def judge(_):
        views = [tuple(float(x) for x in v.split()) for v in peer.values('view')]
        for first, second in views:
            if first != second:
                raise Fail(f'the transform moved inside one step: {first} then {second}')
        return len({first for first, _ in views}) >= 3
    peer.until('three steps, each with one position, moving between them', judge)


def lifecycle(peer):
    manager = peer.node.manager()
    time.sleep(1.0)
    if peer.values('active'):
        raise Fail(f'it stepped while inactive: {peer.tail()}')

    def ask(transition):
        asked = manager.transition('/cell', transition)
        peer.until(f'{transition} made', lambda _: asked.outcome() is not None)
        if not asked.outcome().done:
            raise Fail(f'{transition} refused: {asked.outcome()}')

    ask('activate')
    peer.until('steps once active', lambda _: peer.values('active'))
    ask('deactivate')
    count = len(peer.look())
    time.sleep(0.6)
    if len(peer.look()) != count:
        raise Fail(f'it stepped after it was deactivated: {peer.tail()}')
    ask('activate')
    peer.until('steps again', lambda _: len(peer.look()) > count)


def modes(peer):
    def judge(seen):
        texts = [text for text, _ in seen]
        if 'asked degraded' not in texts:
            return False
        return 'mode_changed' in texts[texts.index('asked degraded'):]
    peer.until('the mode asked from the step, then mode_changed', judge)


def shared(peer):
    def judge(_):
        states = numbers(peer.values('shared'), 's')
        notices = numbers(peer.values('notice'), 'n')
        if not all(a <= b for a, b in zip(states, states[1:])):
            raise Fail(f'an older state after a newer one: {states}')
        if notices and notices != list(range(notices[0], notices[0] + len(notices))):
            raise Fail(f'notices lost or out of order: {notices}')
        return len(set(states)) >= 3 and len(notices) >= 5
    peer.until('three states and five notices in order', judge)


def _woken_by_data(peer, key):
    out = peer.node.connect_out(String, '/m/in', crom.Options(history=32))
    out.set(String(data='t0'))
    peer.until('the first value', lambda _: peer.values(key))
    time.sleep(0.2)
    before = len(peer.values(key))
    # Ten values in one second; a clock of 1 Hz alone would see two at most.
    for k in range(1, 11):
        out.set(String(data=f't{k}'))
        time.sleep(0.1)
    time.sleep(0.3)
    seen = numbers(peer.values(key)[before:], 't')
    if len(set(seen)) < 5:
        raise Fail(f'woken {len(set(seen))} times for ten values: {seen}')


def trigger_data(peer):
    _woken_by_data(peer, 'seen')


def trigger_port(peer):
    _woken_by_data(peer, 'seen')


def trigger_topic(peer):
    _woken_by_data(peer, 'seen')


def trigger_named(peer):
    def judge(_):
        woken = [int(v) for v in peer.values('woken')]
        if len(woken) < 2:
            return False
        stamps = [stamp for text, stamp in peer.seen if text.startswith('woken ')]
        # Raised at 10 Hz under a clock of 1 Hz: five runs in two seconds were woken.
        recent = [s for s in stamps if s >= stamps[-1] - 2_000_000_000]
        return len(recent) >= 5
    peer.until('five runs in two seconds, woken by the trigger', judge)


def max_age(peer):
    out = peer.node.connect_out(String, '/m/in')
    for round_ in range(2):
        for k in range(10):
            out.set(String(data=f'f{round_}{k}'))
            time.sleep(0.05)
        time.sleep(0.8)
    reports = [v.split() for v in peer.values('fresh')]
    if len(reports) < 3:
        raise Fail(f'{len(reports)} steps with fresh data: {peer.tail()}')
    for value, age in reports:
        if value == 'None' or int(age) > 200:
            raise Fail(f'a step ran on {value}, {age} ms old, with max_age 200 ms')


def valid_for(peer):
    out = peer.node.connect_out(String, '/m/in', crom.Options(valid_for=0.3))
    for value in ('v1', 'v2'):
        out.set(String(data=value))
        # The message was written before this instant: it is good until 0.3 s after it.
        until = peer.node.now().nanoseconds + 300_000_000

        def judge(_):
            steps = [v.split() for v in peer.values('valid')]
            return [int(at) for text, at in steps if text == value]
        peer.until(f'a step on {value}', judge)
        time.sleep(0.6)
        late = [at for at in judge(None) if at > until]
        if late:
            raise Fail(f'a step ran on {value} {(late[0] - until) / 1e6:.0f} ms after it expired (valid_for 0.3 s)')


def integrity(peer):
    checked = peer.node.connect_out(String, '/m/in', crom.Options(integrity=True))
    count = [0]

    def publish():
        count[0] += 1
        checked.set(String(data=f'i{count[0]}'))
    peer.every(0.05, publish)
    peer.until('checked messages read', lambda _: len(peer.values('integrity')) >= 3)
    # A writer without the check: what it writes is refused and counted.
    unchecked = peer.node.connect_out_generic('/m/in', 'std_msgs/msg/String')
    unchecked.set(_cdr_string('bad'))

    def judge(_):
        for value in peer.values('integrity'):
            text, refused = value.split()
            if text == 'bad':
                raise Fail('an unchecked message was read')
            if int(refused) >= 1:
                return True
        return False
    peer.until('the unchecked message refused and counted', judge)


def _cdr_string(text, length=None):
    data = text.encode() + b'\0'
    return b'\x00\x01\x00\x00' + struct.pack('<I', len(data) if length is None else length) + data


def acceptance(peer):
    typed = peer.node.connect_out(String, '/m/in')
    raw = peer.node.connect_out_generic('/m/in', 'std_msgs/msg/String')
    seq = typed.set(String(data='a1'))
    peer.until('a1 accepted', lambda _: any(v.startswith('a1 ') for v in peer.values('accept')))
    # A string that says it is longer than the message: it cannot be decoded.
    raw.set(_cdr_string('xy', length=1 << 20))

    def judge(_):
        for value in peer.values('accept'):
            text, refused, held = value.split()
            if text != 'a1':
                raise Fail(f'it holds {text} after a sample that does not decode')
            if int(refused) >= 1:
                if int(held) != seq:
                    raise Fail(f'the info is of another sample: seq {held}, a1 was {seq}')
                return True
        return False
    peer.until('the bad sample refused, a1 kept with its info', judge)
    typed.set(String(data='a2'))
    peer.until('a2 accepted after it', lambda _: any(v.startswith('a2 ') for v in peer.values('accept')))


def lifecycle_error(peer):
    pass


def main():
    feature, clock, woken = sys.argv[1], float(sys.argv[2]), sys.argv[3]
    peer = Peer(clock, woken)
    try:
        globals()[feature](peer)
    except Fail as failed:
        print(f'FAIL {failed}', flush=True)
        return 1
    except crom.Error as error:
        print(f'FAIL {error}; seen: {peer.tail()}', flush=True)
        return 1
    finally:
        peer.close()
    print('PASS', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
