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

"""crom_ros2.rclpy (D-178): each scenario runs in probe.py, a process of its own (one init
per process), stopped with SIGINT as a user would and read from its stdout."""

import os
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import crom
from crom_ros2 import rclpy as crom_rclpy
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PROBE = os.path.join(HERE, 'probe.py')


@pytest.fixture(scope='module')
def env():
    shm = tempfile.mkdtemp(prefix='crom_ros2_py_', dir='/dev/shm')
    made = dict(os.environ)
    made.update({
        'ROS_DOMAIN_ID': str(20 + os.getpid() % 70),
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
        'CROM_SHM_DIR': shm,
        'CROM_AUTOSTART': '0',
        'PYTHONUNBUFFERED': '1',
    })
    yield made
    shutil.rmtree(shm, ignore_errors=True)


class Probe:
    # A probe running, its stdout read line by line.

    def __init__(self, env, *args):
        self.lines = []
        self._partial = b''
        self.process = subprocess.Popen(
            [sys.executable, PROBE, *args], stdout=subprocess.PIPE, env=env, start_new_session=True)

    def _read(self, until):
        left = until - time.monotonic()
        if left <= 0:
            return False
        ready, _, _ = select.select([self.process.stdout], [], [], left)
        if not ready:
            return False
        chunk = os.read(self.process.stdout.fileno(), 4096)
        if not chunk:
            return False
        self._partial += chunk
        *whole, self._partial = self._partial.split(b'\n')
        self.lines.extend(line.decode() for line in whole)
        return True

    def wait_line(self, prefix, within):
        until = time.monotonic() + within
        while time.monotonic() < until:
            if any(line.startswith(prefix) for line in self.lines):
                return True
            if not self._read(until):
                return False
        return False

    def finish(self, within):
        until = time.monotonic() + within
        while self._read(until):
            pass
        try:
            return self.process.wait(timeout=max(until - time.monotonic(), 0.1))
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGKILL)
            self.process.wait()
            return -9

    def values(self):
        found = {}
        for line in self.lines:
            for word in line.split():
                key, eq, value = word.partition('=')
                if eq:
                    found[key] = value
        return found

    def text(self):
        return '\n'.join(self.lines)


def test_sigint_stops_everything_in_order(env):
    probe = Probe(env, 'order')
    assert probe.wait_line('ready', 30), probe.text()
    time.sleep(0.3)
    probe.process.send_signal(signal.SIGINT)
    assert probe.finish(30) == 0, probe.text()
    v = probe.values()
    assert int(v['steps']) > 5, probe.text()
    assert int(v['loose']) > 5 and int(v['owned']) > 5, probe.text()
    assert v['after'] == '0', probe.text()
    assert v['in_step'] == '0', probe.text()
    assert v['ros_after_crom'] == '1', probe.text()
    assert v['ros_ok'] == '0', probe.text()
    assert v['why'] == 'signal', probe.text()


def test_deactivating_the_process_does_not_stop_ros2(env):
    probe = Probe(env, 'lifecycle')
    assert probe.wait_line('ready', 30), probe.text()
    asked = subprocess.run(
        [os.environ.get('CROM_TOOL', 'crom'), 'lifecycle', 'set', '/probe', 'deactivate'],
        env=env, capture_output=True, timeout=30)
    assert asked.returncode == 0, asked.stderr.decode() + probe.text()
    assert probe.wait_line('deactivated', 10), probe.text()
    time.sleep(0.5)
    probe.process.send_signal(signal.SIGINT)
    assert probe.finish(30) == 0, probe.text()
    v = probe.values()
    assert v['steps_after'] == '0', probe.text()
    assert int(v['calls_after']) > 20, probe.text()


def test_ros_arguments_reach_ros2(env):
    probe = Probe(env, 'remap', '--ros-args', '-r', '__node:=renamed')
    assert probe.finish(30) == 0, probe.text()
    v = probe.values()
    assert v['name'] == 'renamed', probe.text()
    assert v['ros_ok'] == '1', probe.text()


def test_spin_at_runs_callbacks_only_in_its_turns(env):
    probe = Probe(env, 'spin_at')
    assert probe.finish(30) == 0, probe.text()
    v = probe.values()
    assert int(v['calls']) > 10, probe.text()
    assert v['in_step'] == v['calls'], probe.text()
    assert int(v['turns']) >= 10, probe.text()


def test_event_driven_callbacks_have_no_polling_quantum(env):
    event = Probe(env, 'latency', 'event')
    assert event.finish(60) == 0, event.text()
    poll = Probe(env, 'latency', 'poll')
    assert poll.finish(60) == 0, poll.text()
    print('event:', event.text())
    print('poll: ', poll.text())
    e, p = event.values(), poll.values()
    assert int(e['samples']) > 80 and int(p['samples']) > 80
    # Polling at 100 Hz waits up to 10 ms, about 5 on average; a callback woken by its
    # message waits well under that, even in Python.
    assert int(e['p50_us']) < 2500, event.text()
    assert int(p['p50_us']) > 2000, poll.text()
    assert int(p['p90_us']) > int(e['p90_us']), event.text() + poll.text()


def test_run_refuses_what_is_neither_crom_nor_ros2():
    with pytest.raises(crom.Error):
        crom_rclpy.run(42)


def test_spin_at_refuses_what_is_not_a_node_or_an_executor():
    with pytest.raises(crom.Error):
        crom_rclpy.spin_at('node', hz=10.0)
