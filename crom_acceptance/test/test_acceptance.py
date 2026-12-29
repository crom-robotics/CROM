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

"""The site's code examples as acceptance tests (D-173, rule 2).

Each example, in C++ and Python, for ROS 2 (the reference) and for CROM, is started as a user
starts it (the second program 1 s after the first), left to work, stopped with SIGINT (Ctrl-C)
and must end with code 0; what it printed is checked against what it is for: it talks, it
answers, its rates, its transforms, its transitions. The judgements are of order and values,
never of how fast a machine is.
"""

import concurrent.futures
import itertools
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import pytest

SOURCE = os.environ.get('ACCEPTANCE_SOURCE', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
BUILD = os.environ.get('ACCEPTANCE_BUILD', '')
ROS2 = os.environ.get('ACCEPTANCE_ROS2', '0') == '1'
JOBS = int(os.environ.get('ACCEPTANCE_JOBS', '4'))
_numbers = itertools.count()


def said(output, pattern):
    """The groups of every line whose message (after '[node]: ') matches `pattern`."""
    found = []
    for line in output.splitlines():
        message = line.split(']: ', 1)[1] if ']: ' in line else line
        match = re.fullmatch(pattern, message.strip())
        if match:
            found.append(match.groups())
    return found


def counting(output, pattern, least):
    """`pattern` with one number, said at least `least` times, counting up by one."""
    numbers = [int(g[0]) for g in said(output, pattern)]
    assert len(numbers) >= least, f'{pattern}: {numbers}'
    assert numbers == list(range(numbers[0], numbers[0] + len(numbers))), f'{pattern}: not one by one: {numbers}'
    return numbers


def check_hello(outs):
    assert counting(outs[0], r'Hello (\d+)', 3)[0] == 1


def check_publisher(outs):
    assert counting(outs[0], r"Publishing: 'Hello World: (\d+)'", 3)[0] == 1


def check_subscriber(outs):
    check_publisher(outs)
    heard = [int(g[0]) for g in said(outs[1], r"I heard: 'Hello World: (\d+)'")]
    assert len(heard) >= 2 and heard == sorted(set(heard)), f'heard: {heard}'


def check_service(outs):
    asked = [tuple(map(int, g)) for g in said(outs[0], r'(\d+) \+ 10 = (\d+)')]
    sums = [int(g[0]) for g in said(outs[1], r'The sum is (\d+)')]
    assert all(s == a + 10 for a, s in asked), f'server: {asked}'
    assert len(sums) >= 2 and sums == list(range(sums[0], sums[0] + len(sums))), f'client: {sums}'
    assert set(sums) <= {s for _, s in asked}, f'answered {sums}, served {asked}'


def check_action(outs):
    fib = [0, 1, 1, 2, 3, 5, 8, 13, 21]
    assert said(outs[0], r'Goal: order 8') and said(outs[0], r'Goal succeeded'), outs[0]
    news = said(outs[1], r'Feedback: \[?([\d ,]+)\]?')
    result = said(outs[1], r'Result: \[?([\d ,]+)\]?')
    assert news, outs[1]
    assert result and [int(n) for n in re.findall(r'\d+', result[-1][0])] == fib, f'result: {result}'


def check_rates(outs):
    counts = {}
    for name in ('fast', 'medium', 'slow'):
        lines = [line for line in outs[0].splitlines() if f'[{name}]:' in line]
        counts[name] = counting('\n'.join(lines), r'Tick (\d+)', 1)[-1]
    assert counts['fast'] > counts['medium'] > counts['slow'] >= 2, counts


def check_pipeline(outs):
    got = [int(g[0]) for g in said(outs[0], r'Got (\d+)')]
    assert len(got) >= 3 and got == list(range(got[0], got[0] + 2 * len(got), 2)), f'got: {got}'


def check_tf(outs):
    number = r'(-?[\d.]+)'
    pattern = rf'robot at \({number}, {number}\) in world, looking at \({number}, {number}\)'
    seen = [tuple(float(v) for v in g) for g in said(outs[0], pattern)]
    assert len(seen) >= 2 and len({(x, y) for x, y, _, _ in seen}) >= 2, f'seen: {seen}'
    # On a circle of 2 m around the world's origin, as the publisher moves it, looking at a point
    # 1 m ahead of it, outwards (printed with two decimals).
    for x, y, ax, ay in seen:
        assert abs(math.hypot(x, y) - 2.0) < 0.02 and abs(math.hypot(ax, ay) - 3.0) < 0.02, seen


def check_lifecycle(outs):
    order = ['on_configure', 'on_activate', 'Active', 'Active', 'on_deactivate', 'on_shutdown']
    messages = [m[0] for m in said(outs[0], r'(on_\w+|Active)\b.*')]
    at = 0
    for message in messages:
        if at < len(order) and message == order[at]:
            at += 1
    assert at == len(order), f'expected {order} in order; said {messages}'


def check_nothing(outs):
    pass


# Each example: its programs (started in this order), how long it works, what is checked and
# which program ends by itself.
EXAMPLES = {
    '4.1 idle': (['ex01_idle'], 2.0, check_nothing, ()),
    '4.2 loop': (['ex02_loop'], 2.7, check_hello, ()),
    '4.2 timer': (['ex02_timer'], 2.7, check_hello, ()),
    '4.3 publisher': (['ex03_publisher'], 2.7, check_publisher, ()),
    '4.4 subscriber': (['ex03_publisher', 'ex04_subscriber'], 3.5, check_subscriber, ()),
    '4.5 service': (['ex05_server', 'ex05_client'], 4.0, check_service, ()),
    '4.6 action': (['ex06_action_server', 'ex06_action_client'], 15.0, check_action, (1,)),
    '4.7 rates': (['ex07_rates'], 3.6, check_rates, ()),
    '4.8 pipeline': (['ex08_pipeline'], 2.7, check_pipeline, ()),
    '4.9 tf': (['ex09_tf'], 3.6, check_tf, ()),
    '4.10 lifecycle': (['ex10_lifecycle'], 3.6, check_lifecycle, ()),
}
VARIANTS = [v for v in ('crom cpp', 'crom py', 'ros2 cpp', 'ros2 py') if ROS2 or v.startswith('crom')]
# Examples whose check holds while they run (nothing of it comes at Ctrl-C), and how much longer
# than their time they may take to hold it.
READY = {'4.4 subscriber': check_subscriber, '4.5 service': check_service}
READY_MORE_S = 20.0


def _ready(check, logs, count):
    """Whether what the programs printed so far already passes `check`."""
    outs = []
    for i in range(count):
        with open(os.path.join(logs, f'{i}')) as f:
            outs.append(f.read())
    try:
        check(outs)
        return True
    except AssertionError:
        return False


def command(variant, program):
    system, language = variant.split()
    if language == 'py':
        return [sys.executable, os.path.join(SOURCE, system, 'py', f'{program}.py')]
    return [os.path.join(BUILD, f'{system}_{program}')]


def _stop(process):
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    try:
        return process.wait(15)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()
        return None


def run_example(case):
    """Runs one example in one variant: (passed, why)."""
    name, variant = case
    programs, seconds, check, by_itself = EXAMPLES[name]
    number = next(_numbers)
    directory = f'/dev/shm/crom-acceptance-{os.getpid()}-{number}'
    logs = tempfile.mkdtemp(prefix='crom-acceptance-')
    env = dict(os.environ, CROM_SHM_DIR=directory, CROM_AUTOSTART='0', ROS_DOMAIN_ID=str(120 + number % 50),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', PYTHONUNBUFFERED='1', RCUTILS_LOGGING_BUFFERED_STREAM='0')
    processes = []
    try:
        for i, program in enumerate(programs):
            out = open(os.path.join(logs, f'{i}'), 'w')
            processes.append(subprocess.Popen(command(variant, program), env=env, stdout=out,
                                              stderr=subprocess.STDOUT, start_new_session=True))
            if i == 0 and len(programs) > 1:
                time.sleep(1.0)
        end = time.monotonic() + seconds
        problems = []
        for i in by_itself:
            try:
                code = processes[i].wait(max(0.0, end - time.monotonic()))
                if code != 0:
                    problems.append(f'{programs[i]} ended by itself with code {code}')
            except subprocess.TimeoutExpired:
                problems.append(f'{programs[i]} did not end by itself in {seconds} s')
        time.sleep(max(0.0, end - time.monotonic()) if not by_itself else 0.5)
        # What may be judged while it runs is waited for, not assumed done in a given time: how
        # long discovery takes is the machine's (16.18), up to READY_MORE_S more.
        if name in READY:
            more = time.monotonic() + READY_MORE_S
            while time.monotonic() < more and not _ready(READY[name], logs, len(programs)):
                time.sleep(0.5)
        for i in reversed(range(len(processes))):
            if i in by_itself:
                continue
            if processes[i].poll() is not None:
                problems.append(f'{programs[i]} ended before Ctrl-C, with code {processes[i].returncode}')
                continue
            code = _stop(processes[i])
            if code != 0:
                problems.append(f'{programs[i]} did not end after Ctrl-C' if code is None
                                else f'{programs[i]} ended with code {code} after Ctrl-C')
        outs = []
        for i in range(len(programs)):
            with open(os.path.join(logs, f'{i}')) as f:
                outs.append(f.read())
        try:
            check(outs)
        except AssertionError as failed:
            problems.append(f'what it printed: {failed}')
        if problems:
            shown = '\n'.join(f'--- {p}:\n' + o[-2000:] for p, o in zip(programs, outs))
            return False, '; '.join(problems) + '\n' + shown
        return True, ''
    finally:
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        shutil.rmtree(directory, ignore_errors=True)
        shutil.rmtree(logs, ignore_errors=True)


CASES = [(name, variant) for name in EXAMPLES for variant in VARIANTS]


@pytest.fixture(scope='session')
def results():
    with concurrent.futures.ThreadPoolExecutor(JOBS) as pool:
        done = dict(zip(CASES, pool.map(run_example, CASES)))
    summary = os.environ.get('ACCEPTANCE_SUMMARY')
    if summary:
        with open(summary, 'w') as f:
            for case, (ok, why) in done.items():
                f.write(f"{case[0]:<16}{case[1]:<10}{'pass' if ok else 'FAIL'}  {why.splitlines()[0] if why else ''}\n")
    return done


@pytest.mark.parametrize('case', CASES, ids=[f'{n}-{v}'.replace(' ', '_') for n, v in CASES])
def test_example(case, results):
    passed, why = results[case]
    assert passed, why
