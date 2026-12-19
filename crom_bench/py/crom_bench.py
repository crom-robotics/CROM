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

"""The benchmark publisher and subscriber as CROM components in Python.

    crom_bench_py pub --workload image_vga --rate 30 --duration 10 --topic /bench --readers 3
    crom_bench_py sub --workload image_vga --topic /bench --warmup 1 --timeout 20

Same workloads, options and report as the Rust and C++ programs, so that every pair of
languages can be measured. Every message carries its sequence number in the first 8 bytes
of `data` and the wall-clock time of publication in `header.stamp`.
"""

import json
import math
import sys
import time

import crom

WORKLOADS = {
    # name: (cloud, height, width, step)
    'image_vga': (False, 480, 640, 3),
    'image_1080p': (False, 1080, 1920, 3),
    'cloud_lidar16': (True, 1, 30000, 16),
    'cloud_lidar64': (True, 1, 131072, 32),
    'cloud_rgbd': (True, 480, 640, 32),
}


def workload(name):
    if name in WORKLOADS:
        return WORKLOADS[name]
    if name.startswith('blob:') and name[5:].isdigit() and 8 <= int(name[5:]) <= 0xffffffff:
        return (False, 1, int(name[5:]), 1)
    raise ValueError(f"unknown workload '{name}'")


def arguments(words):
    values = {}
    if len(words) % 2:
        raise ValueError(f'{words[-1]} needs a value')
    for key, value in zip(words[::2], words[1::2]):
        if not key.startswith('--'):
            raise ValueError(f"expected --option, got '{key}'")
        if key[2:] in values:
            raise ValueError(f'{key} given twice')
        values[key[2:]] = value
    return values


def number(values, name, default):
    try:
        value = float(values.get(name, default))
    except ValueError:
        value = math.nan
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"--{name}: bad number '{values.get(name)}'")
    return value


def usage():
    """CPU seconds (user + system) and peak resident memory in KiB, from /proc."""
    with open('/proc/self/stat') as file:
        fields = file.read().rsplit(')', 1)[1].split()
    cpu = (int(fields[11]) + int(fields[12])) / 100.0
    peak = 0
    with open('/proc/self/status') as file:
        for line in file:
            if line.startswith('VmHWM:'):
                peak = int(line.split()[1])
    return cpu, peak


def publish(values):
    name = values.get('workload', 'blob:64')
    cloud, height, width, step = workload(name)
    rate_hz = number(values, 'rate', 10.0)
    duration = number(values, 'duration', 10.0)
    size = height * width * step
    tail = bytes(i % 251 for i in range(251)) * (size // 251 + 1)
    tail = tail[8:size]
    if cloud:
        PointCloud2 = crom.message('sensor_msgs/msg/PointCloud2')
        PointField = crom.message('sensor_msgs/msg/PointField')
        fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
                  for n, o in (('x', 0), ('y', 4), ('z', 8))]
        fields.append(
            PointField(name='rgb', offset=16, datatype=PointField.UINT32, count=1) if step >= 32
            else PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1))
        message = PointCloud2(
            height=height, width=width, fields=fields, point_step=step, row_step=width * step,
            is_dense=True)
        message.header.frame_id = 'sensor_frame'
    else:
        Image = crom.message('sensor_msgs/msg/Image')
        message = Image(
            height=height, width=width, encoding='rgb8' if step == 3 else 'mono8', step=width * step)
        message.header.frame_id = 'camera_optical_frame'

    component = crom.Component(values.get('node', 'crom_bench_pub'))
    options = crom.Options(capacity=size + 1024, max_readers=int(number(values, 'readers', 4.0)))
    out = component.connect_out(type(message), values.get('topic', '/bench'), options)
    start = time.monotonic()
    rate = crom.Rate(rate_hz)
    sent = 0
    while time.monotonic() - start < duration:
        message.data = sent.to_bytes(8, 'little') + tail
        now = time.time_ns()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(now, 1_000_000_000)
        out.set(message)
        sent += 1
        rate.sleep()
    cpu, peak = usage()
    print(json.dumps({
        'role': 'pub', 'impl': 'crom_py', 'workload': name, 'rate': rate_hz, 'sent': sent,
        'missed_cycles': rate.missed, 'wall_s': round(time.monotonic() - start, 3),
        'cpu_s': round(cpu, 3), 'peak_rss_kb': peak}), flush=True)


def summarize(latencies_ns):
    """Latency statistics in microseconds; percentiles by the nearest-rank method."""
    if not latencies_ns:
        return dict.fromkeys(('min', 'mean', 'p50', 'p90', 'p99', 'p999', 'max', 'stddev'), 0.0)
    values = sorted(v / 1000.0 for v in latencies_ns)
    n = len(values)
    mean = sum(values) / n

    def rank(p):
        return values[min(max(math.ceil(p * n), 1), n) - 1]

    return {
        'min': values[0], 'mean': mean, 'p50': rank(0.50), 'p90': rank(0.90), 'p99': rank(0.99),
        'p999': rank(0.999), 'max': values[-1],
        'stddev': math.sqrt(sum((v - mean) ** 2 for v in values) / n)}


def subscribe(values):
    name = values.get('workload', 'blob:64')
    cloud, height, width, step = workload(name)
    warmup_ns = int(number(values, 'warmup', 1.0) * 1e9)
    idle = number(values, 'idle', 2.0)
    timeout = number(values, 'timeout', 30.0)
    # The Python API decodes into an owned message: there is no in-place reading.
    if values.get('read', 'copy') != 'copy':
        raise ValueError("--read: only 'copy' is available in Python")
    message_type = 'sensor_msgs/msg/PointCloud2' if cloud else 'sensor_msgs/msg/Image'
    component = crom.Component(values.get('node', 'crom_bench_sub'))
    reader = component.connect_in(
        message_type, values.get('topic', '/bench'),
        crom.Options(capacity=height * width * step + 1024))

    started = time.monotonic()
    latencies = []
    first_seq, last_seq, out_of_order, skipped = None, 0, 0, 0
    first_stamp, last_arrival = None, None
    while time.monotonic() - started < timeout:
        if not reader.wait(0.1):
            if last_arrival is not None and time.monotonic() - last_arrival >= idle:
                break
            continue
        message = reader.get()
        if message is None:
            continue
        now = time.time_ns()
        last_arrival = time.monotonic()
        if len(message.data) < 8:
            raise ValueError('message too short to carry a sequence number')
        seq = int.from_bytes(message.data[:8], 'little')
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if first_stamp is None:
            first_stamp = stamp
        if stamp < first_stamp + warmup_ns:
            skipped += 1
            continue
        if first_seq is None:
            first_seq = seq
        elif seq <= last_seq:
            out_of_order += 1
        last_seq = max(last_seq, seq)
        latencies.append(now - stamp)
    stats = summarize(latencies)
    expected = 0 if first_seq is None else last_seq - first_seq + 1
    cpu, peak = usage()
    report = {
        'role': 'sub', 'impl': 'crom_py', 'read': 'copy', 'workload': name,
        'first_seq': first_seq or 0, 'last_seq': last_seq, 'received': len(latencies),
        'expected': expected, 'lost': max(expected - len(latencies), 0),
        'out_of_order': out_of_order, 'warmup_skipped': skipped}
    report.update({f'{key}_us': round(value, 1) for key, value in stats.items()})
    report.update({
        'wall_s': round(time.monotonic() - started, 3), 'cpu_s': round(cpu, 3), 'peak_rss_kb': peak})
    print(json.dumps(report), flush=True)


def main():
    roles = {'pub': publish, 'sub': subscribe}
    try:
        if len(sys.argv) < 2 or sys.argv[1] not in roles:
            raise ValueError('usage: crom_bench_py pub|sub [--option value]...')
        roles[sys.argv[1]](arguments(sys.argv[2:]))
    except (ValueError, crom.Error) as error:
        sys.exit(f'crom_bench_py: {error}')


if __name__ == '__main__':
    main()
