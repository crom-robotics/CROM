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

"""ROS 2 nodes of the stress bench (ros2_bridge_load): python3 nodes.py <role> <json>.

Roles: relay (republishes what it reads, byte for byte), server (AddTwoInts), client
(AddTwoInts at a rate, each request given up after its timeout). Lines on stdout as the
workers of the bench say them (ready, summary <json>, done); commands on stdin (go, finish);
SIGTERM ends it cleanly.
"""

import json
import os
import random
import signal
import sys
import threading
import time

from example_interfaces.srv import AddTwoInts
import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt8MultiArray

stop = threading.Event()
commands = []
lock = threading.Lock()


def say(line):
    print(line, flush=True)


def read_commands():
    for line in sys.stdin:
        with lock:
            commands.append(line.strip())
    with lock:
        commands.append('exit')


def command():
    with lock:
        return commands.pop(0) if commands else None


def qos(depth):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE)


def relay(node, args):
    out = node.create_publisher(UInt8MultiArray, args['to'], qos(args['depth']))
    count = [0]

    def on(msg):
        out.publish(msg)
        count[0] += 1

    node.create_subscription(UInt8MultiArray, args['from'], on, qos(args['depth']))
    say('ready')
    spin(node, lambda: None)
    say('summary ' + json.dumps({'relayed': count[0]}))


def server(node, args):
    served = [0]

    def on(request, response):
        response.sum = request.a + request.b
        served[0] += 1
        return response

    node.create_service(AddTwoInts, args['service'], on)
    say('ready')
    spin(node, lambda: None)
    say('summary ' + json.dumps({'served': served[0]}))


def client(node, args):
    c = node.create_client(AddTwoInts, args['service'])
    if not c.wait_for_service(timeout_sec=40.0):
        say('fatal no server for ' + args['service'])
        return
    say('ready')
    rate, timeout = args['rate'], args['timeout_ms'] / 1000.0
    st = {'sent': 0, 'answered': 0, 'wrong': 0, 'timed_out': 0, 'late': 0, 'lat': []}
    pending = {}
    state = {'going': False, 'finish_at': None, 'next': 0.0, 'said': False}

    def tick():
        now = time.monotonic()
        cmd = command()
        if cmd == 'go':
            state['going'], state['next'] = True, now
        elif cmd == 'finish':
            state['going'], state['finish_at'] = False, now + timeout
        if state['going'] and now >= state['next']:
            state['next'] += 1.0 / rate
            st['sent'] += 1
            req = AddTwoInts.Request()
            req.a, req.b = (args['id'] << 32) | st['sent'], random.getrandbits(30)
            pending[st['sent']] = (c.call_async(req), req.a + req.b, now)
        for n, (future, total, at) in list(pending.items()):
            if future.done():
                del pending[n]
                if future.result() is None or future.result().sum != total:
                    st['wrong'] += 1
                elif now - at > timeout:
                    st['late'] += 1
                else:
                    st['answered'] += 1
                    st['lat'].append(now - at)
            elif now - at > timeout:
                del pending[n]
                st['timed_out'] += 1
        if state['finish_at'] is not None and not state['said'] and (not pending or now >= state['finish_at']):
            state['said'] = True
            lat = sorted(st.pop('lat')) or [0.0]
            st['p50_ms'] = 1e3 * lat[len(lat) // 2]
            st['p99_ms'] = 1e3 * lat[min(len(lat) - 1, int(len(lat) * 0.99))]
            st['open'] = len(pending)
            say('summary ' + json.dumps(st))
            say('done')

    spin(node, tick)


def spin(node, tick):
    # Until SIGTERM.
    while not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.002)
        tick()


def main():
    role, args = sys.argv[1], json.loads(sys.argv[2])
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    threading.Thread(target=read_commands, daemon=True).start()
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node(f'stress_{role}_{os.getpid()}')
    try:
        {'relay': relay, 'server': server, 'client': client}[role](node, args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
