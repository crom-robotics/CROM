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

"""The matrix of D-173 for one language (MATRIX_LANGUAGE): every cell of matrix.yaml run.

Each cell is the program of the language (MATRIX_PROGRAM, a command) with `<feature> <model>`
and the peer (peer.py) in a domain of their own. The cells run MATRIX_JOBS at a time, all
before the first test; each test then says what its cell did. A cell passes when the peer says
PASS, the program printed what the feature says it prints and, stopped with SIGINT (or ending by
itself), it ended with code 0.
"""

import concurrent.futures
import itertools
import os
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import pytest

HERE = os.environ.get('MATRIX_DIR', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, HERE)
import generate  # noqa: E402

LANGUAGE = os.environ.get('MATRIX_LANGUAGE') or 'python'
PROGRAM = shlex.split(os.environ.get('MATRIX_PROGRAM') or f'{sys.executable} {HERE}/cells/python/matrix_cell.py')
JOBS = int(os.environ.get('MATRIX_JOBS', '4'))
ONLY = os.environ.get('MATRIX_ONLY', '')          # "feature" or "feature model", to run a part
CELLS = [c for c in generate.cells(LANGUAGE)
         if not ONLY or ONLY.split() in ([c['feature']], [c['feature'], c['model']])]
# How long the peer may take, and the program after it, whatever the load of the machine.
PEER_LIMIT, END_LIMIT = 60.0, 15.0
_domains = itertools.count()


def _cromd():
    given = os.environ.get('MATRIX_CROMD')
    if given:
        return given
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        found = os.path.join(prefix, 'lib', 'crom', 'cromd')
        if os.path.exists(found):
            return found
    return shutil.which('cromd') or 'cromd'


def _environment(directory, number):
    env = dict(os.environ)
    env.update(
        CROM_SHM_DIR=directory, ROS_DOMAIN_ID=str(150 + number % 80), CROM_AUTOSTART='0',
        CROM_ZENOH_ROUTER='tcp/127.0.0.1:9', CROM_SECURITY_DIR=os.path.join(directory, 'no-security'),
        PYTHONUNBUFFERED='1')
    env.pop('ZENOH_SESSION_CONFIG_URI', None)
    return env


def _stop(process, how=signal.SIGINT, limit=END_LIMIT):
    """Signals the group of `process` and waits for it; kills what is left. Its code, or None."""
    if process.poll() is None:
        try:
            os.killpg(process.pid, how)
        except ProcessLookupError:
            pass
    try:
        return process.wait(limit)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()
        return None


def run_cell(cell):
    """Runs one cell; returns (passed, what it says)."""
    try:
        return _run_cell(cell)
    except Exception as error:  # noqa: BLE001 - one cell that cannot run is that cell's failure
        return False, f'the cell could not run: {error!r}'


def _run_cell(cell):
    number = next(_domains)
    directory = f'/dev/shm/crom-matrix-{os.getpid()}-{number}'
    shutil.rmtree(directory, ignore_errors=True)
    env = _environment(directory, number)
    logs = tempfile.mkdtemp(prefix='crom-matrix-')
    daemon = None
    try:
        if cell['daemon']:
            os.makedirs(directory, exist_ok=True)
            arguments = []
            for kind, text in cell['daemon'].items():
                path = os.path.join(logs, kind)
                with open(path, 'w') as f:
                    f.write(text)
                arguments += [f'--{kind}', path]
            daemon = subprocess.Popen([_cromd(), *arguments], env=env,
                                      stdout=open(os.path.join(logs, 'cromd'), 'w'), stderr=subprocess.STDOUT,
                                      start_new_session=True)
            end = time.monotonic() + 10
            while not os.path.exists(os.path.join(directory, '.cromd.lock')) and time.monotonic() < end:
                time.sleep(0.05)
        out = open(os.path.join(logs, 'program'), 'w')
        program = subprocess.Popen([*PROGRAM, cell['feature'], cell['model']], env=env, stdout=out,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        peer = subprocess.run(
            [sys.executable, os.path.join(HERE, 'peer.py'), cell['feature'], str(cell['clock']), cell['woken']],
            env=env, capture_output=True, text=True, timeout=PEER_LIMIT + 10, check=False)
        verdict = (peer.stdout.strip().splitlines() or ['FAIL the peer said nothing'])[-1]
        if cell['ends'] == 'by itself':
            try:
                code = program.wait(END_LIMIT)
            except subprocess.TimeoutExpired:
                code = _stop(program, signal.SIGKILL)
                verdict = 'FAIL it did not end by itself'
        else:
            if program.poll() is not None and verdict == 'PASS':
                verdict = f'FAIL it ended before it was stopped, with code {program.returncode}'
            code = _stop(program)
        out.close()
        with open(os.path.join(logs, 'program')) as f:
            printed = f.read()
        problems = []
        if verdict != 'PASS':
            problems.append(verdict)
        if code != 0:
            problems.append('it did not end after SIGINT' if code is None else f'it ended with code {code}')
        lines = printed.splitlines()
        at = 0
        for expected in cell['prints']:
            while at < len(lines) and not lines[at].startswith(expected):
                at += 1
            if at == len(lines):
                problems.append(f'it did not print {expected!r} (in order)')
                break
            at += 1
        if not problems:
            return True, ''
        tail = '\n'.join(printed.splitlines()[-25:])
        return False, '; '.join(problems) + f'\n--- peer:\n{peer.stderr[-1500:]}--- program:\n{tail}'
    except subprocess.TimeoutExpired:
        return False, 'the peer did not end'
    finally:
        for process in (locals().get('program'), daemon):
            if process is not None and process.poll() is None:
                _stop(process, signal.SIGKILL, 5)
        shutil.rmtree(directory, ignore_errors=True)
        shutil.rmtree(logs, ignore_errors=True)


@pytest.fixture(scope='session')
def results():
    runnable = [c for c in CELLS if c['status'] != 'not_applicable']
    started = time.monotonic()
    with concurrent.futures.ThreadPoolExecutor(JOBS) as pool:
        done = dict(zip([(c['feature'], c['model']) for c in runnable], pool.map(run_cell, runnable)))
    took = time.monotonic() - started
    passed = sum(1 for ok, _ in done.values() if ok)
    lines = [f'matrix {LANGUAGE}: {passed}/{len(runnable)} cells passed in {took:.0f} s']
    for c in CELLS:
        key = (c['feature'], c['model'])
        if c['status'] == 'not_applicable':
            state, why = 'n/a', c['why']
        else:
            ok, why = done[key]
            state = ('pass' if ok else 'FAIL') + (' (open)' if c['status'] == 'open' else '')
        lines.append(f"{c['feature']:<17}{c['model']:<16}{state:<12}{why.splitlines()[0] if why else ''}")
    summary = os.environ.get('MATRIX_SUMMARY')
    if summary:
        with open(summary, 'w') as f:
            f.write('\n'.join(lines) + '\n')
    print('\n' + lines[0], file=sys.stderr)
    return done


@pytest.mark.parametrize('cell', CELLS, ids=[f"{c['feature']}-{c['model']}" for c in CELLS])
def test_cell(cell, results):
    if cell['status'] == 'not_applicable':
        pytest.skip(cell['why'])
    passed, why = results[(cell['feature'], cell['model'])]
    if cell['status'] == 'open':
        if passed:
            pytest.fail(f"it passes now: remove its 'open' from matrix.yaml ({cell['why']})")
        pytest.xfail(cell['why'])
    assert passed, why
