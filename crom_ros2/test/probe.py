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

"""What test_rclpy starts: one scenario of crom_ros2.rclpy per run, said as key=value.

    probe.py order | lifecycle | remap ... | latency event|poll | spin_at
"""

import resource
import sys
import threading
import time

import crom
from crom_ros2 import rclpy as crom_rclpy
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile
from std_msgs.msg import Int64


def say(line):
    sys.stdout.write(line + '\n')
    sys.stdout.flush()


def in_step():
    return bool(crom._lib.lib.crom_in_step())


class Ticking:
    # A node with a timer that counts its callbacks and the last time one ran.

    def __init__(self, name, period):
        self.node = rclpy.create_node(name)
        self.calls = 0
        self.in_step = 0
        self.last_ns = 0
        self.timer = self.node.create_timer(period, self._tick)

    def _tick(self):
        self.calls += 1
        self.in_step += 1 if in_step() else 0
        self.last_ns = time.monotonic_ns()


class Stamped(SingleThreadedExecutor):
    # An executor that keeps when its spin last returned: when it stopped.

    stopped_ns = 0

    def spin_until_future_complete(self, *args, **kwargs):
        try:
            super().spin_until_future_complete(*args, **kwargs)
        finally:
            self.stopped_ns = time.monotonic_ns()


def order():
    loose = Ticking('loose', 0.005)
    owned = Ticking('owned', 0.01)
    executor = Stamped()
    executor.add_node(owned.node)
    state = {'last_step': 0, 'told': False}

    def work(cycle):
        state['last_step'] = time.monotonic_ns()
        if not state['told'] and loose.calls > 5 and owned.calls > 5:
            state['told'] = True
            say('ready')

    reports = crom_rclpy.run(crom.activity('work', work, hz=50.0), loose.node, executor)
    loose_end, owned_end = loose.calls, owned.calls
    time.sleep(0.3)
    say(f'steps={reports.activities[0].steps}')
    say(f'loose={loose_end} owned={owned_end}')
    say(f'after={(loose.calls - loose_end) + (owned.calls - owned_end)}')
    say(f'in_step={loose.in_step + owned.in_step}')
    # The executors stop after the activities: the spin returned after the last step.
    say(f"ros_after_crom={1 if executor.stopped_ns >= state['last_step'] else 0}")
    say(f'ros_ok={1 if rclpy.ok() else 0}')
    why = crom.why()
    say(f"why={'signal' if why is not None and why.kind == 'signal' else 'other'}")


def lifecycle():
    loose = Ticking('loose', 0.005)
    state = {'deactivated': False, 'steps_after': 0, 'calls_after': 0, 'told': False}

    @crom.set_on_transition
    def on_transition(transition):
        if transition == 'deactivate':
            state['deactivated'] = True
            say('deactivated')
        return True

    def work(cycle):
        if state['deactivated']:
            state['steps_after'] += 1
        if not state['told'] and loose.calls > 5:
            state['told'] = True
            say('ready')

    def count():
        if state['deactivated']:
            state['calls_after'] += 1

    timer = loose.node.create_timer(0.005, count)  # noqa: F841
    crom_rclpy.run(crom.activity('work', work, hz=50.0), loose.node)
    say(f"steps_after={state['steps_after']}")
    say(f"calls_after={state['calls_after']}")


def remap():
    node = rclpy.create_node('probe_node')
    crom_rclpy.run(crom.activity('once', lambda cycle: cycle.stop(), hz=10.0), node)
    say(f'name={node.get_name()}')
    say(f'ros_ok={1 if rclpy.ok() else 0}')


def cpu_ms():
    use = resource.getrusage(resource.RUSAGE_SELF)
    return (use.ru_utime + use.ru_stime) * 1e3


def latency(how):
    node = rclpy.create_node('latency_probe')
    lock = threading.Lock()
    delays = []

    def arrived(sent):
        now = time.monotonic_ns()
        with lock:
            delays.append(now - sent.data)

    sub = node.create_subscription(Int64, '/crom_ros2_latency_py', arrived, QoSProfile(depth=100))  # noqa: F841
    publisher = node.create_publisher(Int64, '/crom_ros2_latency_py', QoSProfile(depth=100))
    until = time.monotonic() + 10.0
    while publisher.get_subscription_count() == 0 and time.monotonic() < until:
        time.sleep(0.01)
    messages = 111

    def send(cycle):
        message = Int64()
        message.data = time.monotonic_ns()
        publisher.publish(message)
        if cycle.number >= messages:
            cycle.stop()

    sender = crom.activity('send', send, hz=37.0)
    before = cpu_ms()
    if how == 'poll':
        # What ros2_with_crom_py did before crom_ros2: an activity that polls the executor.
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        crom_rclpy.run(sender, crom.activity('ros', lambda cycle: executor.spin_once(timeout_sec=0.0), hz=100.0))
    else:
        crom_rclpy.run(sender, node)
    cpu = cpu_ms() - before
    with lock:
        ordered = sorted(delays)
    if not ordered:
        say('samples=0')
        return 1

    def at(q):
        return ordered[min(len(ordered) - 1, int(q * len(ordered)))] / 1e3

    say(f'samples={len(ordered)} mean_us={sum(ordered) / len(ordered) / 1e3:.0f} p50_us={at(0.5):.0f} '
        f'p90_us={at(0.9):.0f} p99_us={at(0.99):.0f} max_us={ordered[-1] / 1e3:.0f} cpu_ms={cpu:.0f}')
    return 0


def spin_at():
    loose = Ticking('loose', 0.002)

    def stop_later(cycle):
        if cycle.number >= 10:
            cycle.stop()

    reports = crom_rclpy.run(crom.activity('stop_later', stop_later, hz=10.0), crom_rclpy.spin_at(loose.node, hz=20.0))
    say(f'calls={loose.calls} in_step={loose.in_step}')
    say(f'turns={reports.activities[1].steps}')


def main():
    crom_rclpy.init()
    args = rclpy.utilities.remove_ros_args(sys.argv)
    scenario = args[1] if len(args) > 1 else ''
    if scenario == 'latency' and len(args) > 2:
        return latency(args[2])
    known = {'order': order, 'lifecycle': lifecycle, 'remap': remap, 'spin_at': spin_at}
    if scenario not in known:
        sys.stderr.write('probe.py: order | lifecycle | remap | latency event|poll | spin_at\n')
        return 2
    return known[scenario]() or 0


if __name__ == '__main__':
    sys.exit(main())
