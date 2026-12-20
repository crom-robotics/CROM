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

"""Runs the same publish/subscribe load on CROM, ROS 2 and their combinations.

Everything is isolated from other ROS systems on the machine: own Zenoh router
on a private port, own ROS domain, own shared memory directory.

Run inside the `bench` Pixi environment, after building the release binaries:
    tools/cargo.sh build --release -p cromd --bins && CROM_PKG=crom_bench tools/cargo.sh build --release
    pixi run -e bench python3 tools/bench/run_bench.py --plan full --out <dir>

The whole plan runs --repeat times (3 for full, 1 for quick), one pass after another, so
that whatever the machine does meanwhile falls on every combination alike. The CPU governor
must be `performance` (sudo cpupower frequency-set -g performance); the bench changes
nothing of the system, and --any-governor runs it anyway, said in the report.
"""

import argparse
import json
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
RUST_BIN = WS / 'crom' / 'target' / 'release'
BENCH_BIN = WS / 'crom_bench' / 'target' / 'release'

# (publisher, subscriber, ROS middleware, label)
COMBOS = [
    ('crom', 'crom', None, 'CROM -> CROM'),
    ('crom', 'ros', 'zenoh', 'CROM -> ROS 2'),
    ('ros', 'crom', 'zenoh', 'ROS 2 -> CROM'),
    ('ros', 'ros', 'zenoh', 'ROS 2 -> ROS 2 (rmw_zenoh)'),
    ('ros', 'ros', 'fastdds', 'ROS 2 -> ROS 2 (Fast DDS)'),
]

# (workload, rates in Hz)
FULL = [
    ('blob:64', [10, 100, 1000]),
    ('blob:1024', [10, 100, 1000]),
    ('blob:65536', [10, 100, 1000]),
    ('blob:1048576', [10, 100]),
    ('image_vga', [30]),
    ('image_1080p', [30]),
    ('cloud_lidar16', [10]),
    ('cloud_lidar64', [10]),
    ('cloud_rgbd', [30]),
]
# (workload, rate, subscriber counts)
FULL_FANOUT = [('blob:1024', 100, [4, 16]), ('image_vga', 30, [4, 16])]
QUICK = [('blob:1024', [1000]), ('cloud_rgbd', [30])]
QUICK_FANOUT = [('blob:1024', 100, [4])]

# The cost of each language API: every pair of languages through shared memory, reading
# a copy of the message in all of them, and Rust reading in place as the reference.
LANGUAGES = {'crom': 'Rust', 'crom_cpp': 'C++', 'crom_py': 'Python'}
LANGUAGE_COMBOS = [(p, s, None, f'{LANGUAGES[p]} -> {LANGUAGES[s]}') for p in LANGUAGES for s in LANGUAGES]
LANGUAGE_COMBOS.append(('crom', 'crom_view', None, 'Rust -> Rust (in place)'))
LANGUAGE_SIZES = [('blob:1024', [1000]), ('image_vga', [30]), ('cloud_rgbd', [30])]


def lan_address():
    """An address of this machine that is not loopback (no packet is sent)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(('192.0.2.1', 9))
        return s.getsockname()[0]


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def cpu_seconds(pid):
    """User + system CPU time of a process, from /proc."""
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return (int(fields[11]) + int(fields[12])) / 100.0
    except (OSError, IndexError, ValueError):
        return 0.0


class Session:
    """Router, daemon and environments shared by every run."""

    def __init__(self, out, crom_read='view', cromd_mode='peer', pub_cpu=None, cromd_bin=None):
        self.out = out
        self.crom_read = crom_read
        self.pub_cpu = pub_cpu
        self.prefix = Path(os.environ['CONDA_PREFIX'])
        self.port = free_port()
        self.shm = Path(f'/dev/shm/crom-bench-{os.getpid()}')
        self.children = []
        endpoint = f'tcp/127.0.0.1:{self.port}'
        base = dict(os.environ)
        base.update({
            'ROS_DOMAIN_ID': '45',
            'ROS_LOG_DIR': str(out / 'ros_log'),
            'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
            'CROM_SHM_DIR': str(self.shm),
            'CROM_ZENOH_ROUTER': endpoint,
            # Hermetic: the machine's `crom security` (TLS) would cut off the plain ROS 2 nodes
            'CROM_SECURITY_DIR': str(out / 'no-security'),
            # The gateway runs only in the runs that measure it
            'CROM_AUTOSTART': '0',
        })
        base.pop('ZENOH_CONFIG_OVERRIDE', None)
        self.env_zenoh = dict(base, RMW_IMPLEMENTATION='rmw_zenoh_cpp', ZENOH_CONFIG_OVERRIDE=(
            f'connect/endpoints=["{endpoint}"];scouting/multicast/enabled=false'))
        self.env_fastdds = dict(base, RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_DOMAIN_ID='97')
        # client: the router also listens on a LAN address, and cromd, given that one, is a
        # client of it (all its data through the router) instead of a peer of every node.
        listen = [endpoint]
        cromd_env = self.env_zenoh
        if cromd_mode == 'client':
            far = f'tcp/{lan_address()}:{self.port}'
            listen.append(far)
            cromd_env = dict(self.env_zenoh, CROM_ZENOH_ROUTER=far)
        router_env = dict(base, RMW_IMPLEMENTATION='rmw_zenoh_cpp', ZENOH_CONFIG_OVERRIDE=(
            f'listen/endpoints={json.dumps(listen)};scouting/multicast/enabled=false'))
        # A failure halfway would leave the router running: whatever was spawned goes down.
        try:
            self.router = self.spawn([self.prefix / 'lib/rmw_zenoh_cpp/rmw_zenohd'], router_env, 'router.log')
            deadline = time.time() + 15
            while True:
                try:
                    socket.create_connection(('127.0.0.1', self.port), timeout=0.2).close()
                    break
                except OSError:
                    if time.time() > deadline:
                        raise RuntimeError('the Zenoh router did not start')
                    time.sleep(0.1)
            self.cromd = self.spawn([cromd_bin or RUST_BIN / 'cromd'], cromd_env, 'cromd.log')
            time.sleep(0.5)
        except BaseException:
            self.close()
            raise

    def spawn(self, cmd, env, log=None, capture=False):
        stdout = subprocess.PIPE if capture else open(self.out / log, 'ab')
        stderr = subprocess.PIPE if capture else subprocess.STDOUT
        p = subprocess.Popen([str(c) for c in cmd], env=env, stdout=stdout, stderr=stderr, stdin=subprocess.DEVNULL)
        self.children.append(p)
        return p

    def program(self, impl, role):
        """Command of the publisher or subscriber of an implementation."""
        installed = self.prefix / 'lib' / 'crom_bench'
        if impl in ('crom', 'crom_view'):
            # From cycles tied to a processor, when asked: what a component with real time does.
            tied = ['--cpu', str(self.pub_cpu)] if role == 'pub' and self.pub_cpu is not None else []
            return [BENCH_BIN / f'crom_bench_{role}'] + tied
        if impl == 'crom_cpp':
            return [installed / f'crom_bench_{role}_cpp']
        if impl == 'crom_py':
            return [installed / 'crom_bench_py', role]
        return [installed / f'ros_bench_{role}']

    def close(self):
        for p in self.children:
            if p.poll() is None:
                p.kill()
        for p in self.children:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
        shutil.rmtree(self.shm, ignore_errors=True)


def last_json(text):
    for line in reversed(text.strip().splitlines()):
        if line.startswith('{'):
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                pass
    return None


def run_one(session, index, combo, workload, rate, subs, duration, warmup):
    pub_impl, sub_impl, middleware, label = combo
    env = session.env_fastdds if middleware == 'fastdds' else session.env_zenoh
    topic = f'/bench_{index}'
    total = duration + warmup
    record = {'combo': label, 'pub_impl': pub_impl, 'sub_impl': sub_impl, 'middleware': middleware or 'shm',
              'workload': workload, 'rate': rate, 'subs': subs, 'duration_s': duration}
    sub_procs = []
    for i in range(subs):
        cmd = session.program(sub_impl, 'sub') + [
            '--workload', workload, '--topic', topic, '--warmup', warmup,
            '--idle', 1.5, '--timeout', total + 15, '--node', f'bench_sub_{index}_{i}']
        if sub_impl == 'crom':
            cmd += ['--read', session.crom_read]
        elif sub_impl == 'crom_view':
            cmd += ['--read', 'view']
        sub_procs.append(session.spawn(cmd, env, capture=True))
    # Discovery: the subscribers must be known before the first message.
    time.sleep(2.0)
    daemons = (cpu_seconds(session.cromd.pid), cpu_seconds(session.router.pid))
    cmd = session.program(pub_impl, 'pub') + [
        '--workload', workload, '--rate', rate, '--duration', total,
        '--topic', topic, '--node', f'bench_pub_{index}']
    if pub_impl.startswith('crom'):
        # The subscribers, the daemon's forwarder and one spare.
        cmd += ['--readers', subs + 2]
    pub = session.spawn(cmd, env, capture=True)
    try:
        pub_out, pub_err = pub.communicate(timeout=total + 20)
    except subprocess.TimeoutExpired:
        pub.kill()
        pub_out, pub_err = pub.communicate()
    record['cromd_cpu_s'] = round(cpu_seconds(session.cromd.pid) - daemons[0], 3)
    record['router_cpu_s'] = round(cpu_seconds(session.router.pid) - daemons[1], 3)
    record['pub'] = last_json(pub_out.decode(errors='replace'))
    errors = []
    if record['pub'] is None:
        errors.append('pub: ' + pub_err.decode(errors='replace').strip()[-300:])
    record['subs_reports'] = []
    for p in sub_procs:
        try:
            out, err = p.communicate(timeout=20)
        except subprocess.TimeoutExpired:
            p.kill()
            out, err = p.communicate()
            errors.append('sub: did not finish')
        report = last_json(out.decode(errors='replace'))
        if report is None:
            errors.append('sub: ' + err.decode(errors='replace').strip()[-300:])
        else:
            record['subs_reports'].append(report)
    for p in [pub] + sub_procs:
        session.children.remove(p)
    record['errors'] = errors
    return record


def summarize(record):
    """One line of figures per run: the worst subscriber for the tail, the median one for p50."""
    reports = record['subs_reports']
    pub = record['pub']
    if not reports or not pub:
        return None
    sent = pub['sent']
    # Delivered: of what was published from each subscriber's first counted message on.
    ratios = [r['received'] / max(1, sent - r['first_seq']) for r in reports if r['received']]
    p50s = sorted(r['p50_us'] for r in reports)
    wall = pub['wall_s']
    return {
        'p50_us': p50s[len(p50s) // 2],
        'p99_us': max(r['p99_us'] for r in reports),
        'p999_us': max(r['p999_us'] for r in reports),
        'max_us': max(r['max_us'] for r in reports),
        'delivered': min(ratios) if len(ratios) == len(reports) else 0.0,
        'out_of_order': sum(r['out_of_order'] for r in reports),
        'pub_cpu_pct': 100 * pub['cpu_s'] / wall,
        'sub_cpu_pct': 100 * sum(r['cpu_s'] for r in reports) / len(reports) / wall,
        'cromd_cpu_pct': 100 * record['cromd_cpu_s'] / wall,
        'router_cpu_pct': 100 * record['router_cpu_s'] / wall,
        'pub_rss_mb': pub['peak_rss_kb'] / 1024,
        'sub_rss_mb': max(r['peak_rss_kb'] for r in reports) / 1024,
        'pub_missed': pub['missed_cycles'],
    }


def machine_info():
    def read(path):
        try:
            return Path(path).read_text().strip()
        except OSError:
            return 'unknown'
    model = next((line.split(':', 1)[1].strip() for line in read('/proc/cpuinfo').splitlines()
                  if line.startswith('model name')), 'unknown')
    return {
        'kernel': os.uname().release,
        'preempt_rt': 'PREEMPT_RT' in os.uname().version,
        'cpu': model,
        'cores': os.cpu_count(),
        'governor': read('/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor'),
        'loadavg_start': read('/proc/loadavg'),
        'date': time.strftime('%Y-%m-%d %H:%M:%S'),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--plan', choices=['quick', 'full', 'languages'], default='quick')
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--duration', type=float, default=None, help='seconds measured per run')
    parser.add_argument('--crom-read', choices=['view', 'copy'], default='view',
                        help='how CROM subscribers read: in place (view) or decoding a copy')
    parser.add_argument('--only', default=None, help='comma-separated workloads to keep from the plan')
    parser.add_argument('--combos', default=None,
                        help='comma-separated combo indexes to keep (0 CROM->CROM, 1 CROM->ROS 2, ...)')
    parser.add_argument('--cromd', choices=['peer', 'client'], default='peer',
                        help='how cromd reaches the router: as a peer of every node or as a client')
    parser.add_argument('--repeat', type=int, default=None, help='passes of the whole plan (3 full, 1 quick)')
    parser.add_argument('--pub-cpu', type=int, default=None,
                        help='CROM publishers send from cycles tied to this processor')
    parser.add_argument('--cromd-bin', type=Path, default=None, help='the cromd to run (default: the release one built here)')
    parser.add_argument('--any-governor', action='store_true',
                        help='run even if the CPU governor is not performance (said in the report)')
    args = parser.parse_args()
    repeat = args.repeat or (3 if args.plan == 'full' else 1)
    if repeat < 1:
        parser.error('--repeat: at least 1')
    governor = machine_info()['governor']
    if governor not in ('performance', 'unknown') and not args.any_governor:
        print(f'the CPU governor is {governor}: figures would follow the frequency, not CROM. '
              'sudo cpupower frequency-set -g performance (or --any-governor, said in the report)', file=sys.stderr)
        return 2
    duration = args.duration or (3.0 if args.plan == 'quick' else 10.0)
    warmup = 1.0
    if args.plan == 'languages':
        # Like with like: every subscriber decodes a copy, except the one that says otherwise.
        args.crom_read = 'copy'
        runs = [(c, w, r, 1) for w, rates in LANGUAGE_SIZES for r in rates for c in LANGUAGE_COMBOS]
    else:
        sizes, fanout = (FULL, FULL_FANOUT) if args.plan == 'full' else (QUICK, QUICK_FANOUT)
        runs = [(c, w, r, 1) for w, rates in sizes for r in rates for c in COMBOS]
        runs += [(c, w, r, n) for w, r, counts in fanout for n in counts for c in COMBOS]
    if args.only:
        keep = set(args.only.split(','))
        runs = [r for r in runs if r[1] in keep]
    if args.combos:
        keep = {COMBOS[int(i)] for i in args.combos.split(',')}
        runs = [r for r in runs if r[0] in keep]

    args.out.mkdir(parents=True, exist_ok=True)
    info = machine_info()
    (args.out / 'machine.json').write_text(json.dumps(info, indent=2))
    estimate = repeat * len(runs) * (duration + warmup + 5.5)
    print(f'{repeat} x {len(runs)} runs, about {estimate / 60:.0f} min', flush=True)

    info['crom_read'] = args.crom_read
    info['cromd'] = args.cromd
    info['pub_cpu'] = args.pub_cpu
    info['cromd_bin'] = str(args.cromd_bin) if args.cromd_bin else None
    info['repeat'] = repeat
    info['plan'] = args.plan
    session = Session(args.out, args.crom_read, args.cromd, args.pub_cpu, args.cromd_bin)
    start = time.time()
    try:
        with open(args.out / 'results.jsonl', 'w') as results:
            for rep, (i, (combo, workload, rate, subs)) in ((r, x) for r in range(repeat) for x in enumerate(runs)):
                record = run_one(session, rep * len(runs) + i, combo, workload, rate, subs, duration, warmup)
                record['rep'] = rep
                record['summary'] = summarize(record)
                results.write(json.dumps(record) + '\n')
                results.flush()
                s = record['summary']
                figures = (f"p50 {s['p50_us']:.0f} us, p99 {s['p99_us']:.0f} us, max {s['max_us']:.0f} us, "
                           f"delivered {100 * s['delivered']:.1f}%") if s else f"FAILED {record['errors']}"
                print(f'[{rep + 1}.{i + 1}/{len(runs)}] {combo[3]:28} {workload:14} {rate:>5} Hz x{subs:<2} {figures}', flush=True)
    finally:
        session.close()
    info['loadavg_end'] = Path('/proc/loadavg').read_text().strip()
    info['elapsed_s'] = round(time.time() - start, 1)
    (args.out / 'machine.json').write_text(json.dumps(info, indent=2))
    print(f'done in {info["elapsed_s"] / 60:.1f} min; results in {args.out}', flush=True)


if __name__ == '__main__':
    sys.exit(main())
