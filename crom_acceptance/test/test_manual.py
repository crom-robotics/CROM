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

"""fmrico's programs written by hand as acceptance tests (D-179).

Each is started, left to work, stopped with SIGINT and must end with code 0; what it printed
is checked against what it is for. Times are judged with margins of tens of milliseconds, the
size of what was wrong (a 100 ms look, periods not aligned), never of a machine's speed.
"""

import itertools
import os
import re
import shutil
import signal
import subprocess
import tempfile
import time

BUILD = os.environ.get('ACCEPTANCE_BUILD', '')
_numbers = itertools.count()


def run(program, seconds, *args):
    """Runs `program` for `seconds`, stops it with SIGINT: (code, output)."""
    number = next(_numbers)
    directory = f'/dev/shm/crom-manual-{os.getpid()}-{number}'
    env = dict(os.environ, CROM_SHM_DIR=directory, CROM_AUTOSTART='0', ROS_DOMAIN_ID=str(170 + number % 30))
    with tempfile.TemporaryFile('w+') as out:
        process = subprocess.Popen([os.path.join(BUILD, f'manual_{program}'), *args], env=env, stdout=out,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            time.sleep(seconds)
            os.killpg(process.pid, signal.SIGINT)
            code = process.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            code = process.wait()
        finally:
            shutil.rmtree(directory, ignore_errors=True)
        out.seek(0)
        return code, out.read()


def lines(output, pattern):
    return [m.groups() for m in (re.search(pattern, line) for line in output.splitlines()) if m]


def reports(output):
    return {name: (stop, int(steps)) for name, stop, steps in
            lines(output, r'^report (\S+) stop (\S+) steps (\d+)')}


def test_simple_runs_and_stops():
    code, output = run('simple', 1.5)
    assert code == 0, output
    assert lines(output, r'\[present\]: present'), output


def test_rt_logger_reports_its_name():
    code, output = run('rt_logger', 2.2)
    assert code == 0, output
    said = reports(output)
    assert said['/rtlogger:rtlogger'][0] == 'shutdown' and said['/rtlogger:rtlogger'][1] >= 5, output
    hellos = [int(n) for (n,) in lines(output, r'Hello (\d+)$')]
    assert hellos == list(range(1, len(hellos) + 1)), output


def cycles(output):
    # The time of each cycle of each activity, by cycle number.
    found = {}
    for logger, which, number, at in lines(output, r'\[(rtlogger_\d)\]: (step|auxiliary_step) (\d+) at (\d+)'):
        found.setdefault(int(number), {})[f'{logger}_{which}'] = int(at)
    return found


def test_rt_multi_logger_fires_together():
    code, output = run('rt_multi_logger', 2.4)
    assert code == 0, output
    assert len(reports(output)) == 10, output
    seen = cycles(output)
    full = [k for k, at in seen.items() if len(at) == 10]
    assert len(full) >= 5, output
    # The time of a cycle is when its thread began it: a loaded machine delays one now and then.
    spreads = sorted((max(seen[k].values()) - min(seen[k].values())) / 1e6 for k in full)
    assert spreads[len(spreads) // 2] < 5.0 and spreads[-1] < 40.0, f'the ten activities apart (ms): {spreads}'


def test_rt_multi_logger_staggered_by_offsets():
    code, output = run('rt_multi_logger', 2.4, '--offsets')
    assert code == 0, output
    seen = cycles(output)
    full = [k for k, at in seen.items() if len(at) == 10]
    assert len(full) >= 4, output
    for i in range(1, 5):
        gaps = sorted((seen[k][f'rtlogger_{i + 1}_step'] - seen[k][f'rtlogger_{i}_step']) / 1e6 for k in full)
        assert 15.0 < gaps[len(gaps) // 2] < 25.0, f'rtlogger_{i + 1} after rtlogger_{i} (ms): {gaps}'


def test_talker_listener_made_in_any_order_hears_each_number_at_once():
    code, output = run('talker_listener', 2.6)
    assert code == 0, output
    heard = [(int(n), float(age)) for n, age in lines(output, r'received (\d+) with age ([\d.]+) ms')]
    assert len(heard) >= 8, output
    numbers = [n for n, _ in heard]
    assert numbers == list(range(numbers[0], numbers[0] + len(numbers))), output
    # Each on its own, as it comes: never two together, never waiting for a look.
    assert all(int(t) == 1 for (t,) in lines(output, r'took (\d+)$')), output
    assert max(age for _, age in heard) < 50.0, heard


def test_a_mailbox_wakes_its_listener():
    code, output = run('talker_listener_mailbox', 2.4)
    assert code == 0, output
    delays = [float(d) for (d,) in lines(output, r'received a message with delay ([\d.]+) ms')]
    assert len(delays) >= 8 and max(delays) < 50.0, output


def test_a_mailbox_within_a_chain():
    code, output = run('talker_listener_mailbox_chained', 2.4)
    assert code == 0, output
    delays = [float(d) for (d,) in lines(output, r'received a message with delay ([\d.]+) ms')]
    assert len(delays) >= 8 and max(delays) < 50.0, output
    assert any('estimate' in name for name in reports(output)), output
