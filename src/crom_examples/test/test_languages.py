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

"""The same talker and listener in Rust, C++, Python and Ada: every pair talks, and each of
them talks with the ROS 2 demo nodes through cromd."""

import fcntl
import os
import pathlib
import shutil
import signal
import socket
import struct
import subprocess
import time

import pytest

SUFFIXES = {'rust': '', 'cpp': '_cpp', 'python': '_py', 'ada': '_ada'}
# The languages the build says it has; they must all be there. Ada is optional in a build.
LANGUAGES = {
    name: SUFFIXES[name]
    for name in os.environ.get('CROM_TEST_LANGUAGES', 'rust:cpp:python').split(':')}
TIMEOUT = 30.0


def executable(package, name):
    # Where the build says the programs are; otherwise, in the packages of the environment.
    candidates = [
        pathlib.Path(d) / name
        for d in os.environ.get('CROM_TEST_PROGRAM_DIRS', '').split(os.pathsep)
        if d and pathlib.Path(d).name == package]
    for variable in ('AMENT_PREFIX_PATH', 'CONDA_PREFIX'):
        for prefix in os.environ.get(variable, '').split(os.pathsep):
            if prefix:
                candidates.append(pathlib.Path(prefix) / 'lib' / package / name)
    for path in candidates:
        if path.is_file():
            return str(path)
    return None


def required(package, name):
    path = executable(package, name)
    assert path is not None, (
        f'{package}/{name} not found (CROM_TEST_PROGRAM_DIRS='
        f'{os.environ.get("CROM_TEST_PROGRAM_DIRS")}, '
        f'AMENT_PREFIX_PATH={os.environ.get("AMENT_PREFIX_PATH")})')
    return path


class Processes:
    """Programs started by a test, each in its own process group and killed at the end."""

    def __init__(self, tmp_path):
        self.tmp_path = tmp_path
        self.running = []
        self.by_tag = {}

    def start(self, tag, command, env):
        log = open(self.tmp_path / f'{tag}.log', 'w')
        process = subprocess.Popen(
            command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.running.append((process, log))
        self.by_tag[tag] = process
        return self.tmp_path / f'{tag}.log'

    def kill(self, tag):
        """Kill one program, as a crash would."""
        process = self.by_tag[tag]
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()

    def interrupt(self, tag, timeout=10.0):
        """Send SIGINT to one program, as Ctrl-C does, and return its exit status."""
        process = self.by_tag[tag]
        process.send_signal(signal.SIGINT)
        return process.wait(timeout=timeout)

    def stop(self):
        for process, log in self.running:
            try:
                # Its own group, and nothing else: the pid we started.
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()
            log.close()
        self.running = []


@pytest.fixture
def processes(tmp_path):
    p = Processes(tmp_path)
    yield p
    p.stop()


def heard(log):
    return [line for line in log.read_text(errors='replace').splitlines() if 'I heard' in line]


def wait_until(condition, what, logs=()):
    deadline = time.monotonic() + TIMEOUT
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.05)
    details = '\n'.join(f'--- {log.name}\n{log.read_text(errors="replace")[-600:]}' for log in logs)
    raise AssertionError(f'timed out waiting for {what}\n{details}')


def domain_env(shm_dir, domain_id):
    env = dict(os.environ)
    # The daemon is started by the tests that want one, never as a side effect.
    env.update(
        ROS_DOMAIN_ID=str(domain_id), CROM_SHM_DIR=str(shm_dir), PYTHONUNBUFFERED='1',
        CROM_AUTOSTART='0')
    return env


def daemon_running(shm_dir):
    # The daemon of a domain keeps this file locked for as long as it lives. Asked
    # without taking the lock (F_OFD_GETLK), so that the daemon is never disturbed.
    try:
        with open(pathlib.Path(shm_dir) / '.cromd.lock', 'r+') as lock:
            probe = struct.pack('hhqqi', fcntl.F_WRLCK, os.SEEK_SET, 0, 0, 0)
            answer = fcntl.fcntl(lock, fcntl.F_OFD_GETLK, probe)
            return struct.unpack('hhqqi', answer)[0] != fcntl.F_UNLCK
    except FileNotFoundError:
        return False


def test_every_pair_of_languages_talks_through_shared_memory(processes):
    # Every pair at once, each in its own shared memory directory. No daemon, no network.
    pairs = {}
    dirs = []
    for (talker, t_suffix), (listener, l_suffix) in (
            (t, l) for t in LANGUAGES.items() for l in LANGUAGES.items()):
        shm = pathlib.Path(f'/dev/shm/crom-pairs-{os.getpid()}-{talker}-{listener}')
        shutil.rmtree(shm, ignore_errors=True)
        dirs.append(shm)
        env = domain_env(shm, 20)
        log = processes.start(
            f'listener-{talker}-{listener}', [required('crom_examples', 'listener' + l_suffix)], env)
        processes.start(
            f'talker-{talker}-{listener}', [required('crom_examples', 'talker' + t_suffix)], env)
        pairs[(talker, listener)] = log
    try:
        for (talker, listener), log in pairs.items():
            wait_until(
                lambda log=log: len(heard(log)) >= 3,
                f'the {listener} listener to hear the {talker} talker', [log])
            numbers = [int(line.split('Hello World: ')[1].rstrip(']')) for line in heard(log)]
            assert numbers == list(range(numbers[0], numbers[0] + len(numbers))), (
                f'{talker} -> {listener}: lost or reordered: {numbers}')
    finally:
        processes.stop()
        for shm in dirs:
            shutil.rmtree(shm, ignore_errors=True)


def lines_with(log, text):
    return [line for line in log.read_text(errors='replace').splitlines() if text in line]


def test_a_relay_in_every_language_runs_only_on_fresh_data_and_stops_in_order(processes):
    # The relay hands its loop to CROM: two cycles per second on /chatter, with data at
    # most 2.5 s old. One relay per language, each with its own talker and directory.
    # Each step pretends to work for 30 ms, in a stretch with a name of its own.
    logs, dirs, envs = {}, [], {}
    for language, suffix in LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-relay-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        dirs.append(shm)
        envs[language] = domain_env(shm, 22)
        logs[language] = processes.start(
            f'relay-{language}', [required('crom_examples', 'relay' + suffix), '30'], envs[language])
        processes.start(f'talker-{language}', [required('crom_examples', 'talker')], envs[language])
    try:
        # With a talker, the step runs: new data in some cycles, the same again in others.
        for language, log in logs.items():
            wait_until(
                lambda log=log: len(lines_with(log, '(new)')) >= 2 and lines_with(log, '(again)'),
                f'the {language} relay to run on the data of the talker', [log])
        # What every relay executes is traced without asking, and can be looked at.
        for language in logs:
            def stats(language=language):
                done = subprocess.run(
                    [required('bin', 'crom'), 'trace', 'stats'], env=envs[language],
                    capture_output=True, text=True, timeout=TIMEOUT)
                assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
                return done, {line.split()[0]: line.split() for line in done.stdout.splitlines()[1:]}
            # A step is in the trace once it has ended.
            wait_until(
                lambda: int(stats()[1].get('/relay', [0, 0])[1]) >= 3,
                f'three steps of the {language} relay in its trace', [logs[language]])
            done, rows = stats()
            # Two steps per second.
            assert 1.8 <= float(rows['/relay'][2]) <= 2.2, f'{language}:\n{done.stdout}'
            # And the stretch the step marked: once per step, about 30 ms each.
            work = rows.get('/relay:work')
            assert work and int(work[1]) >= 3, f'{language}:\n{done.stdout}'
            assert work[4] == 'ms' and 29.0 <= float(work[3]) <= 60.0, f'{language}:\n{done.stdout}'
        # The talker dies. Once its last message is too old, the step stops running.
        for language in logs:
            processes.kill(f'talker-{language}')
        time.sleep(4.0)
        quiet = {language: len(lines_with(log, 'heard')) for language, log in logs.items()}
        time.sleep(1.5)
        for language, log in logs.items():
            assert len(lines_with(log, 'heard')) == quiet[language], (
                f'the {language} relay ran its step on stale data:\n{log.read_text()[-600:]}')
        # A talker is back: the step runs again, and knows how many cycles were held.
        # (A relay that started before its talker already said so once.)
        before = {language: len(lines_with(log, 'fresh data after')) for language, log in logs.items()}
        for language in logs:
            processes.start(
                f'talker-again-{language}', [required('crom_examples', 'talker')], envs[language])
        for language, log in logs.items():
            wait_until(
                lambda log=log, language=language: (
                    len(lines_with(log, 'fresh data after')) > before[language]
                    and len(lines_with(log, 'heard')) > quiet[language]),
                f'the {language} relay to run again', [log])
            held = int(lines_with(log, 'fresh data after')[-1].split('after ')[1].split()[0])
            assert held >= 3, f'{language}: {held} held cycles'
        # Ctrl-C: the relay finishes its cycle, says what happened and leaves in order.
        for language, log in logs.items():
            assert processes.interrupt(f'relay-{language}') == 0, (
                f'the {language} relay did not end in order:\n{log.read_text()[-600:]}')
            summary = lines_with(log, 'Stopped:')
            assert len(summary) == 1, f'{language}:\n{log.read_text()[-600:]}'
            steps, held = int(summary[0].split()[1]), int(summary[0].split()[3])
            assert steps >= 4 and held >= 3, f'{language}: {summary[0]}'
            # What it wrote is gone with it: nothing is left for the daemon to clean.
            leftovers = [p.name for p in dirs[list(logs).index(language)].glob('*relay*.data')]
            assert leftovers == [], f'{language}: {leftovers}'
    finally:
        processes.stop()
        for shm in dirs:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_metronome_in_every_language_with_and_without_real_time(tmp_path):
    # A thousand cycles per second for one second, and how steady they were. Real time
    # is asked for where the language offers it, and taken where the machine allows it.
    shm = pathlib.Path(f'/dev/shm/crom-metronome-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 25)
    try:
        for language, suffix in LANGUAGES.items():
            for arguments in (['1'], ['rt', '1']):
                done = subprocess.run(
                    [required('crom_examples', 'metronome' + suffix)] + arguments, env=env,
                    capture_output=True, text=True, timeout=TIMEOUT)
                what = f'{language} {arguments}:\n{done.stdout}{done.stderr}'
                assert done.returncode == 0, what
                lines = done.stdout.splitlines()
                assert lines[0] == '1000 Hz for 1 s...' and len(lines) == 3, what
                if 'rt' not in arguments:
                    assert lines[1] == 'Ordinary scheduling', what
                elif language == 'python':
                    assert lines[1] == 'Real time is not offered in Python: ordinary scheduling', what
                else:
                    # A cycle of 1 ms has priority 80 everywhere.
                    assert lines[1] == 'Real time, priority 80' or lines[1].startswith(
                        'Real time is not allowed here'), what
                words = lines[2].split()
                assert words[1:5] == ['cycles:', 'latest', 'start', words[4]] and words[5] == 'us,', what
                # Every cycle is accounted for: run, or skipped because the machine was busy.
                assert int(words[0]) == 1000, what
                assert int(words[4]) >= 0 and 'late,' in words and words[-1] == 'skipped', what
    finally:
        shutil.rmtree(shm, ignore_errors=True)


# Sequences of components are not offered in Ada yet.
SEQUENCE_LANGUAGES = {name: suffix for name, suffix in LANGUAGES.items() if name != 'ada'}


def test_a_pipeline_in_one_process_runs_in_the_order_it_was_given():
    # Sensor, filter and controller in one process. In that order a reading reaches the
    # controller in the cycle it was taken; the other way round, two cycles later.
    for language, suffix in SEQUENCE_LANGUAGES.items():
        for arguments, age in ((['12'], 0), (['reverse', '12'], 2)):
            shm = pathlib.Path(f'/dev/shm/crom-pipeline-{os.getpid()}-{language}-{age}')
            shutil.rmtree(shm, ignore_errors=True)
            try:
                done = subprocess.run(
                    [required('crom_examples', 'pipeline' + suffix)] + arguments,
                    env=domain_env(shm, 30), capture_output=True, text=True, timeout=TIMEOUT)
                what = f'{language} {arguments}:\n{done.stdout}{done.stderr}'
                assert done.returncode == 0, what
                lines = done.stdout.splitlines()
                work = [line for line in lines if 'the controller works on reading' in line]
                assert lines[-1].startswith('Stopped: 12 cycles, longest '), what
                # Every cycle from the first one that has something to work on.
                assert len(work) == 12 - age, what
                for number, line in enumerate(work, start=1 + age):
                    expected = (
                        f'Cycle {number}: the controller works on reading {number - age} '
                        f'({age} cycles old)')
                    assert line == expected, what
            finally:
                shutil.rmtree(shm, ignore_errors=True)


def test_a_component_with_a_fast_loop_and_a_slow_one():
    # A controller that plans in its main cycles and commands in others, half as often as
    # the sensor of its fast sequence reads.
    for language, suffix in SEQUENCE_LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-two-rates-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'two_rates' + suffix), '6'],
                env=domain_env(shm, 36), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            plans = [line for line in lines if line.startswith('Plan ')]
            assert [line.split(':')[0] for line in plans] == [f'Plan {n}' for n in range(1, 7)], what
            words = lines[-1].split()
            assert words[:1] == ['Stopped:'] and words[2] == 'plans,' and words[-1] == 'readings', what
            stopped_plans, commands, readings = int(words[1]), int(words[3]), int(words[6])
            assert stopped_plans == 6, what
            # Six plans at 5 Hz are a second: about a hundred readings, and never more
            # than one command for every two of them.
            assert readings >= 50, what
            assert readings // 4 <= commands <= readings // 2 + 2, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_heater_in_every_language_is_taken_through_its_life_from_outside(processes):
    # A component that starts unconfigured and is told what to do with `crom lifecycle`.
    for language, suffix in SEQUENCE_LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-heater-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 32)

        def crom_command(*arguments, env=env):
            done = subprocess.run(
                [required('bin', 'crom'), 'lifecycle', *arguments], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            return done.returncode, (done.stdout + done.stderr).strip()

        try:
            log = processes.start(
                f'heater-{language}', [required('crom_examples', 'heater' + suffix)], env)
            wait_until(
                lambda: crom_command('get', '/heater') == (0, 'unconfigured'),
                f'the {language} heater to be there, unconfigured', [log])
            assert crom_command('list')[1].split()[-3:] == ['/heater', str(
                processes.by_tag[f'heater-{language}'].pid), 'unconfigured']
            # What does not start from where it is is refused, and nothing runs.
            code, text = crom_command('set', '/heater', 'activate')
            assert code == 1 and 'cannot activate from there' in text, text
            assert crom_command('set', '/heater', 'configure') == (0, '/heater: unconfigured -> inactive')
            assert crom_command('set', '/heater', 'activate') == (0, '/heater: inactive -> active')
            wait_until(
                lambda: len(lines_with(log, 'degrees')) >= 4, f'the {language} heater to heat', [log])
            assert crom_command('set', '/heater', 'deactivate') == (0, '/heater: active -> inactive')
            heated = len(lines_with(log, 'Cycle'))
            # Its own code refuses to clean up while hot: it stays inactive.
            code, text = crom_command('set', '/heater', 'cleanup')
            assert code == 1 and text.endswith('/heater refused to cleanup: it stays inactive'), text
            assert crom_command('get', '/heater') == (0, 'inactive')
            time.sleep(1.2)
            assert len(lines_with(log, 'Cycle')) == heated, 'a step ran while inactive'
            assert crom_command('set', '/heater', 'shutdown') == (0, '/heater: inactive -> finalized')
            assert processes.by_tag[f'heater-{language}'].wait(timeout=10) == 0
            text = log.read_text()
            order = [
                'Waiting to be configured', 'Configured: the target is 23.0 degrees',
                'Activated: heating', 'Cycle 1: 20.8 degrees', 'Deactivated: not heating',
                'Refusing to clean up: still at', 'Shutting down', 'Stopped: ']
            positions = [text.find(piece) for piece in order]
            assert all(p >= 0 for p in positions) and positions == sorted(positions), (
                f'{language}:\n{text}')
            # What it says about its life goes through its logger, in the format of ROS 2.
            lines = [line for line in text.splitlines() if '[heater]: ' in line]
            assert len(lines) >= 6 and all(line.startswith(('[INFO] [', '[WARN] [')) for line in lines), text
            assert any(line.startswith('[WARN] [') and 'Refusing to clean up' in line for line in lines), text
            code, text = crom_command('get', '/heater')
            assert code == 1 and 'no local component' in text, text
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_cruise_in_every_language_takes_and_changes_its_parameters(processes):
    # A component with parameters, given a value when it starts and told others with
    # `crom param` while it runs: no daemon, no network.
    for language, suffix in SEQUENCE_LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-cruise-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 34)
        cruise = [required('crom_examples', 'cruise' + suffix), '--ros-args', '-p']

        def crom_param(*arguments, env=env):
            done = subprocess.run(
                [required('bin', 'crom'), 'param', *arguments], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            return done.returncode, (done.stdout + done.stderr).strip()

        try:
            tag = f'cruise-{language}'
            log = processes.start(tag, cruise + ['max_speed:=0.5'], env)
            wait_until(
                lambda: lines_with(log, 'Cruising at 0.5 m/s'),
                f'the {language} cruise to start at the speed it was given', [log])
            assert lines_with(log, '4 wheels, at most 0.5 m/s'), log.read_text()
            assert crom_param('list') == (0, '/cruise:\n  label\n  max_speed\n  wheels')
            assert crom_param('get', '/cruise', 'max_speed') == (0, '0.5')
            assert crom_param('get', '/cruise', 'label') == (0, 'Cruising')
            assert crom_param('describe', '/cruise', 'max_speed', 'wheels') == (
                0, 'max_speed: double, 0 to 2\n  How fast to go, in m/s\nwheels: integer, read only')

            assert crom_param('set', '/cruise', 'max_speed', '1.5') == (0, '/cruise: max_speed = 1.5')
            wait_until(
                lambda: lines_with(log, 'Cruising at 1.5 m/s'),
                f'the {language} cruise to go at the new speed', [log])
            assert len(lines_with(log, 'max_speed is now 1.5 m/s')) == 1, log.read_text()
            # What breaks what the component declared is refused before it reaches it.
            code, text = crom_param('set', '/cruise', 'max_speed', '9')
            assert code == 1 and text.endswith("must be between 0 and 2: 9 is not"), text
            code, text = crom_param('set', '/cruise', 'max_speed', 'fast')
            assert code == 1 and text.endswith('is of type double, not string'), text
            code, text = crom_param('set', '/cruise', 'wheels', '3')
            assert code == 1 and text.endswith('it is read only'), text
            assert crom_param('set', '/cruise', 'label', 'Rolling along')[0] == 0
            wait_until(
                lambda: lines_with(log, 'Rolling along at 1.5 m/s'),
                f'the {language} cruise to say its new label', [log])
            assert crom_param('get', '/cruise', 'max_speed') == (0, '1.5')
            assert len(lines_with(log, 'max_speed is now')) == 1, log.read_text()
            assert not lines_with(log, ' at 9 m/s'), log.read_text()
            # Ctrl-C ends it in order.
            assert processes.interrupt(tag) == 0
            assert lines_with(log, 'Stopped: '), log.read_text()
            code, text = crom_param('get', '/cruise', 'max_speed', '--timeout', '0.3')
            assert code == 1 and 'has no parameters' in text, text

            # A value given at the start that breaks the limits: it does not start.
            done = subprocess.run(
                cruise + ['max_speed:=9'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert done.returncode == 1, done.stdout + done.stderr
            assert 'must be between 0 and 2: 9 is not' in done.stderr, done.stderr
            assert 'Cycle' not in done.stdout, done.stdout

            # The same values from a file, as ROS 2 programs take them; then one more
            # on the command line, which is given later and wins.
            program = pathlib.Path(required('crom_examples', 'cruise' + suffix))
            file = program.parents[2] / 'share' / 'crom_examples' / 'params' / 'cruise.params.yaml'
            from_file = [str(program), '--ros-args', '--params-file', str(file)]
            log = processes.start(f'file-{language}', from_file + ['-p', 'wheels:=3'], env)
            wait_until(
                lambda: lines_with(log, 'Strolling at 0.75 m/s'),
                f'the {language} cruise to take its parameters from the file', [log])
            assert lines_with(log, '3 wheels, at most 0.75 m/s'), log.read_text()
            assert processes.interrupt(f'file-{language}') == 0
            # Told where its parameters are, it does not start without them.
            done = subprocess.run(
                from_file[:-1] + ['/nowhere/cruise.yaml'], env=env, capture_output=True, text=True,
                timeout=TIMEOUT)
            assert done.returncode == 1, done.stdout + done.stderr
            assert 'cannot read the file' in done.stderr, done.stderr
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.parametrize('server', [name for name in LANGUAGES if name != 'ada'])
def test_an_action_is_served_and_asked(processes, server):
    # The action of the ROS 2 tutorials, between CROM components: no daemon, no network.
    # The server of each language is asked by the client of every language.
    shm = pathlib.Path(f'/dev/shm/crom-action-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 35)
    languages = [name for name in LANGUAGES if name != 'ada']
    clients = {
        name: [required('crom_examples', 'fibonacci_action_client' + LANGUAGES[name])]
        for name in languages}

    def ask(*arguments, client=None):
        return subprocess.run(
            (client or clients['rust']) + [str(a) for a in arguments], env=env,
            capture_output=True, text=True, timeout=TIMEOUT)

    try:
        log = processes.start(
            'server', [required('crom_examples', 'fibonacci_action_server' + LANGUAGES[server])],
            env)
        for other in languages[1:]:
            done = ask(4, client=clients[other])
            assert done.returncode == 0, done.stdout + done.stderr
            assert done.stdout.splitlines()[-1] == 'Result: 0 1 1 2 3 5', done.stdout
            done = ask(40, 3, client=clients[other])
            assert done.returncode == 0, done.stdout + done.stderr
            assert done.stdout.splitlines()[-1].startswith('Canceled, with: 0 1 1 2 3'), done.stdout
            done = ask(-1, client=clients[other])
            assert done.returncode == 1 and 'rejected' in done.stderr, done.stdout + done.stderr
        done = ask(6)
        assert done.returncode == 0, done.stdout + done.stderr
        lines = done.stdout.splitlines()
        assert lines[0] == 'Sending goal: order 6', done.stdout
        # One piece of news per number, each one number longer, and the result at the end.
        news = [line for line in lines if line.startswith('Feedback: ')]
        assert news == [
            'Feedback: ' + ' '.join(str(n) for n in [0, 1, 1, 2, 3, 5, 8, 13][:length])
            for length in range(3, 9)], done.stdout
        assert lines[-1] == 'Result: 0 1 1 2 3 5 8 13', done.stdout
        # A goal the server does not take.
        done = ask(-1)
        assert done.returncode == 1 and 'the server rejected the goal' in done.stderr, done.stderr
        # A long one, stopped after three pieces of news.
        done = ask(40, 3)
        assert done.returncode == 0, done.stdout + done.stderr
        lines = done.stdout.splitlines()
        assert 'Asking the server to stop' in lines, done.stdout
        assert lines[-1].startswith('Canceled, with: 0 1 1 2 3'), done.stdout
        assert len(lines[-1].split()) < 20, done.stdout
        # One after the other: the server is free again as soon as a goal ends.
        for n in (3, 4, 5):
            done = ask(n)
            assert done.returncode == 0, done.stdout + done.stderr
            assert len(done.stdout.splitlines()[-1].split()) == n + 3, done.stdout
        others = len(languages) - 1
        assert len(lines_with(log, 'Working on a goal')) == 5 + 2 * others, log.read_text()
        assert len(lines_with(log, 'Stopped after')) == 1 + others, log.read_text()
        assert len(lines_with(log, 'Goal reached')) == 4 + others, log.read_text()
        # The action is listed as one; what it is made of is not shown.
        crom = required('bin', 'crom')
        listed = subprocess.run(
            [crom, 'action', 'list', '-t'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
        assert listed.stdout == '/fibonacci [example_interfaces/action/Fibonacci]\n', listed.stdout
        for what in ('service', 'topic'):
            shown = subprocess.run(
                [crom, what, 'list'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert '_action' not in shown.stdout and '_crom_' not in shown.stdout, shown.stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def where(log, frame='moon'):
    """Return the (x, y) a tf_listener printed, and whether each was a guess ahead."""
    found = []
    for line in lines_with(log, f'{frame} is at ('):
        x, y, _ = line.split('(')[1].split(')')[0].split(',')
        found.append((float(x), float(y), 'a little ahead' in line))
    return found


TF_LANGUAGES = [name for name in LANGUAGES if name != 'ada']


@pytest.mark.parametrize('teller', TF_LANGUAGES)
def test_transforms_are_told_and_asked(processes, teller):
    # A planet goes round the origin, a moon hangs from it: one component tells where
    # they are, and one in each language asks. No daemon, no network.
    shm = pathlib.Path(f'/dev/shm/crom-tf-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 36)
    try:
        told = processes.start(
            'broadcaster', [required('crom_examples', 'tf_broadcaster' + LANGUAGES[teller])], env)
        for language in TF_LANGUAGES:
            listener = required('crom_examples', 'tf_listener' + LANGUAGES[language])
            log = processes.start(f'listener_{language}', [listener], env)
            wait_until(
                lambda: len(where(log)) >= 4, f'the {language} listener to find the moon',
                [log, told])
            seen = where(log)
            # The moon is half a metre from a planet that is two from the origin, and moves.
            for x, y, _ in seen:
                assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, seen
            assert len({(x, y) for x, y, _ in seen}) == len(seen), seen
            # "Now" is ahead of the last transform told: the answer says that it is a guess.
            assert any(ahead for _, _, ahead in seen), log.read_text()
            # Frames that are not there: said, cycle after cycle, without waiting.
            other = processes.start(f'nowhere_{language}', [listener, 'world', 'nowhere'], env)
            wait_until(
                lambda: len(lines_with(
                    other, "not known yet: frame 'nowhere' does not exist")) >= 2,
                f'the {language} listener to say that a frame is missing', [other])
        # The topics of TF are topics like any other.
        topics = subprocess.run(
            [required('bin', 'crom'), 'topic', 'list', '-t'], env=env, capture_output=True,
            text=True, timeout=TIMEOUT)
        assert '/tf [tf2_msgs/msg/TFMessage]' in topics.stdout, topics.stdout
        assert '/tf_static [tf2_msgs/msg/TFMessage]' in topics.stdout, topics.stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def recorded(text, topic='/chatter'):
    """Return how many messages of a topic `crom bag` says there are."""
    for line in text.splitlines():
        words = line.replace('Topics:', '').split()
        if words and words[0] == topic:
            return int(words[-1])
    raise AssertionError(f'{topic} is not in:\n{text}')


def test_what_a_system_says_is_recorded_and_played_back(processes):
    # A talker is recorded for a while. Later, with the talker gone, the recording is
    # played to a listener, which hears what the talker said. No daemon, no network.
    shm = pathlib.Path(f'/dev/shm/crom-bag-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 37)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'run.mcap')
    try:
        talker = processes.start('talker', [required('crom_examples', 'talker')], env)
        record = processes.start('record', [crom, 'bag', 'record', '-o', file, '/chatter'], env)
        wait_until(
            lambda: lines_with(record, 'Recording /chatter [example_interfaces/msg/String]'),
            'the recorder to find the topic', [record, talker])
        time.sleep(3.2)
        # Ctrl-C ends the recording in order: the file is closed, and it says what it holds.
        assert processes.interrupt('record') == 0, record.read_text()
        written = lines_with(record, 'messages of 1 topics written to')
        assert written, record.read_text()
        count = int(written[0].split()[0])
        assert 3 <= count <= 6, record.read_text()
        processes.kill('talker')

        info = subprocess.run(
            [crom, 'bag', 'info', file], env=env, capture_output=True, text=True, timeout=TIMEOUT)
        assert info.returncode == 0, info.stderr
        assert f'Messages:  {count}\n' in info.stdout, info.stdout
        assert recorded(info.stdout) == count
        assert 'Cut short' not in info.stdout

        # A recording is never written over.
        again = subprocess.run(
            [crom, 'bag', 'record', '-o', file, '/chatter', '--duration', '0.1'], env=env,
            capture_output=True, text=True, timeout=TIMEOUT)
        assert again.returncode != 0 and 'cannot write' in again.stderr, again

        listener = processes.start('listener', [required('crom_examples', 'listener')], env)
        time.sleep(0.5)
        began = time.monotonic()
        play = run_to_the_end([crom, 'bag', 'play', file], env, [listener])
        assert play.returncode == 0, play.stderr
        assert f'{count} messages of 1 topics played' in play.stdout, play.stdout
        # With the pace it was recorded at: one message per second.
        assert time.monotonic() - began >= count - 1.5
        wait_until(lambda: len(heard(listener)) >= count, 'the listener to hear it', [listener])
        said_then = [line.split('I heard: ')[1] for line in heard(listener)]
        assert len(said_then) == count, said_then
        numbers = [int(text.strip('[]').split(': ')[1]) for text in said_then]
        assert numbers == list(range(numbers[0], numbers[0] + count)), said_then
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def clock_says(crom, env):
    done = subprocess.run([crom, 'clock'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
    assert done.returncode == 0, done.stderr
    return done.stdout


def record_the_moon(processes, crom, env, file):
    """Record a planet and its moon going round for a while, and leave nothing running."""
    told = processes.start('broadcaster', [required('crom_examples', 'tf_broadcaster')], env)
    time.sleep(0.5)
    made = run_to_the_end([crom, 'bag', 'record', '-o', file, '-a', '--duration', '3'], env, [told])
    assert made.returncode == 0, made.stderr
    assert recorded(made.stdout, '/tf') >= 40 and recorded(made.stdout, '/tf_static') == 1, made.stdout
    processes.kill('broadcaster')


@pytest.mark.parametrize('language', TF_LANGUAGES)
def test_a_recording_played_with_its_clock_is_the_time_of_everybody(processes, language):
    # Transforms are recorded. Played back later with the clock, a component that asks
    # where the moon is "now" gets an answer: its now is the time of the recording.
    shm = pathlib.Path(f'/dev/shm/crom-clock-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 38)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'moon.mcap')
    try:
        record_the_moon(processes, crom, env, file)
        assert clock_says(crom, env).startswith('Source: system\n')
        log = processes.start(
            'listener', [required('crom_examples', 'tf_listener' + LANGUAGES[language])], env)
        time.sleep(0.5)
        play = processes.start('play', [crom, 'bag', 'play', file, '--clock'], env)
        wait_until(lambda: len(where(log)) >= 3, 'the listener to find the moon', [log, play])
        said_now = clock_says(crom, env)
        assert said_now.startswith('Source: replay\n') and 'Pace:   1 times' in said_now, said_now
        wait_until(lambda: lines_with(play, 'topics played'), 'the recording to end', [play])
        for x, y, _ in where(log):
            assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, log.read_text()
        # When it ends, time is the one of the system again.
        assert clock_says(crom, env).startswith('Source: system\n')
        # Played without the clock, the transforms of then say nothing about now.
        found = len(where(log))
        again = run_to_the_end([crom, 'bag', 'play', file], env, [log])
        assert again.returncode == 0, again.stderr
        time.sleep(0.6)
        assert len(where(log)) == found, log.read_text()
        assert lines_with(log, 'would be a guess into the future'), log.read_text()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.parametrize('language', TF_LANGUAGES)
def test_a_recording_played_in_lockstep_gives_the_same_every_time(processes, language):
    # Three seconds of transforms, played in lockstep as fast as the listener can follow:
    # it takes a fraction of the time, the listener misses nothing, and played again it
    # prints the same again, digit by digit.
    shm = pathlib.Path(f'/dev/shm/crom-lockstep-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 39)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'moon.mcap')
    try:
        record_the_moon(processes, crom, env, file)
        log = processes.start(
            'listener', [required('crom_examples', 'tf_listener' + LANGUAGES[language])], env)
        time.sleep(0.6)
        seen = []
        for _ in range(3):
            before = len(where(log))
            began = time.monotonic()
            play = run_to_the_end(
                [crom, 'bag', 'play', file, '--lockstep', '--rate', '1000', '--delay', '0'], env,
                [log])
            assert play.returncode == 0, play.stderr
            assert 'in lockstep with the components' in play.stdout, play.stdout
            # Three seconds of recording, two cycles per second of it, in much less.
            assert time.monotonic() - began < 2.0, play.stdout
            time.sleep(0.3)
            seen.append(where(log)[before:])
        assert 5 <= len(seen[0]) <= 7, log.read_text()
        for x, y, _ in seen[0]:
            assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, log.read_text()
        assert seen[1] == seen[0] and seen[2] == seen[0], seen
        assert clock_says(crom, env).startswith('Source: system\n')
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


# Rust, C++ and Python have services; every server is asked by every client.
SERVICE_LANGUAGES = [name for name in LANGUAGES if name != 'ada']


@pytest.mark.parametrize('server', SERVICE_LANGUAGES)
def test_a_service_is_served_and_asked(processes, server):
    # The service of the ROS 2 demos, between CROM components: no daemon, no network.
    shm = pathlib.Path(f'/dev/shm/crom-service-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 33)
    clients = {
        name: [required('crom_examples', 'add_two_ints_client' + LANGUAGES[name])]
        for name in SERVICE_LANGUAGES}
    try:
        log = processes.start(
            'server', [required('crom_examples', 'add_two_ints_server' + LANGUAGES[server])], env)
        asked = 0
        for client in clients.values():
            # The last one wraps around, as the sum of two 64-bit numbers does.
            for a, b, total in ((2, 3, 5), (-7, 7, 0), (2**40, 1, 2**40 + 1), (2**63 - 1, 1, -2**63)):
                done = subprocess.run(
                    client + [str(a), str(b)], env=env, capture_output=True, text=True,
                    timeout=TIMEOUT)
                assert done.returncode == 0, done.stdout + done.stderr
                assert done.stdout.strip() == f'Result of add_two_ints: {total}', done.stdout
                asked += 1
        # Several clients at once, of every language: each one gets its own answer.
        several = [
            subprocess.Popen(
                clients[SERVICE_LANGUAGES[n % len(SERVICE_LANGUAGES)]] + [str(n), '1000'], env=env,
                stdout=subprocess.PIPE, text=True)
            for n in range(9)]
        for n, running in enumerate(several):
            out, _ = running.communicate(timeout=TIMEOUT)
            assert running.returncode == 0 and out.strip() == f'Result of add_two_ints: {n + 1000}', out
        asked += len(several)
        assert len(lines_with(log, 'Incoming request')) == asked, log.read_text()
        # The service is listed as one; the topics it is made of are not shown.
        listed = subprocess.run(
            [required('bin', 'crom'), 'service', 'list', '-t'], env=env, capture_output=True,
            text=True, timeout=TIMEOUT)
        assert listed.stdout == '/add_two_ints [example_interfaces/srv/AddTwoInts]\n', listed.stdout
        topics = subprocess.run(
            [required('bin', 'crom'), 'topic', 'list'], env=env, capture_output=True, text=True,
            timeout=TIMEOUT)
        assert '_crom_' not in topics.stdout, topics.stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def run_to_the_end(command, env, logs):
    """Run a program that ends by itself; if it does not, say what the others were doing."""
    try:
        return subprocess.run(command, env=env, capture_output=True, text=True, timeout=TIMEOUT)
    except subprocess.TimeoutExpired as late:
        details = '\n'.join(
            f'--- {log.name}\n{log.read_text(errors="replace")[-1500:]}' for log in logs)
        raise AssertionError(
            f'{command[0]} did not end in {TIMEOUT} s: {late.stdout} {late.stderr}\n{details}')


def said(done):
    """What a tool of ROS 2 printed, without what its Zenoh session says about itself."""
    lines = (done.stdout + done.stderr).splitlines()
    return '\n'.join(line for line in lines if 'zenoh::' not in line).strip()


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or executable('demo_nodes_cpp', 'talker') is None,
    reason='needs rmw_zenoh_cpp and demo_nodes_cpp')
def test_every_language_talks_with_ros_2_nodes(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 21)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)

        # A ROS 2 talker is heard by the listener of every language at once.
        processes.start('ros_talker', [required('demo_nodes_cpp', 'talker')], env)
        logs = {
            language: processes.start(
                f'listener_{language}', [required('crom_examples', 'listener' + suffix)], env)
            for language, suffix in LANGUAGES.items()}
        for language, log in logs.items():
            wait_until(
                lambda log=log: len(heard(log)) >= 2,
                f'the {language} listener to hear the ROS 2 talker', [log, cromd, router])
        processes.stop()

        # And the talker of every language is heard by a ROS 2 listener. Nobody starts the
        # daemon here: the talker does, as the first component of its domain, and the
        # daemon leaves by itself once the talker is gone.
        auto = dict(env, CROM_AUTOSTART='1', CROM_CROMD=required('crom', 'cromd'), CROM_IDLE_EXIT='1')
        for language, suffix in LANGUAGES.items():
            shutil.rmtree(shm, ignore_errors=True)
            router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
            time.sleep(2.0)
            ros_listener = processes.start(
                f'ros_listener_{language}', [required('demo_nodes_cpp', 'listener')], env)
            assert not daemon_running(shm)
            processes.start(f'talker_{language}', [required('crom_examples', 'talker' + suffix)], auto)
            wait_until(lambda: daemon_running(shm), f'the {language} talker to start the daemon')
            wait_until(
                lambda: len(heard(ros_listener)) >= 2,
                f'the ROS 2 listener to hear the {language} talker',
                [ros_listener, shm / '.cromd.log', router])
            processes.stop()
            wait_until(lambda: not daemon_running(shm), 'the daemon to leave with its last component')
    finally:
        processes.stop()
        # A daemon started on demand is not ours to kill: it leaves by itself.
        deadline = time.monotonic() + TIMEOUT
        while daemon_running(shm) and time.monotonic() < deadline:
            time.sleep(0.1)
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None
    or executable('demo_nodes_cpp', 'add_two_ints_server') is None
    or executable('demo_nodes_cpp', 'add_two_ints_client') is None,
    reason='needs rmw_zenoh_cpp and demo_nodes_cpp')
def test_services_are_asked_and_served_across_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-service-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 22)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    ros_client = [required('demo_nodes_cpp', 'add_two_ints_client')]
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start(
            'cromd', [required('crom', 'cromd')], dict(env, CROM_STATS_PERIOD='1'))
        time.sleep(0.5)

        # The server of every language answers a ROS 2 client, which asks for 2 + 3.
        for language in SERVICE_LANGUAGES:
            tag = f'server_{language}'
            server = processes.start(
                tag, [required('crom_examples', 'add_two_ints_server' + LANGUAGES[language])], env)
            for _ in range(2):
                done = run_to_the_end(ros_client, env, [server, cromd, router])
                heard_back = done.stdout + done.stderr
                assert 'Result of add_two_ints: 5' in heard_back, (
                    f'{language}: {heard_back}\n{server.read_text()}\n{cromd.read_text()}')
            assert len(lines_with(server, 'Incoming request')) == 2, server.read_text()
            # It leaves in order, and its service leaves with it before the next one comes.
            assert processes.interrupt(tag) == 0
            wait_until(
                lambda: not list(shm.glob('**/*_crom_reply*')),
                f'the service of the {language} server to be gone', [server, cromd])

        # And a ROS 2 server answers the client of every language.
        ros_server = processes.start(
            'ros_server', [required('demo_nodes_cpp', 'add_two_ints_server')], env)
        asked = 0
        for language in SERVICE_LANGUAGES:
            client = [required('crom_examples', 'add_two_ints_client' + LANGUAGES[language])]
            for a, b in ((20, 22), (-5, 3)):
                done = run_to_the_end(
                    client + [str(a), str(b)], env, [ros_server, cromd, router])
                assert done.returncode == 0, (
                    f'{language}: {done.stdout}{done.stderr}\n{ros_server.read_text()}\n'
                    f'{cromd.read_text()}')
                assert done.stdout.strip() == f'Result of add_two_ints: {a + b}', done.stdout
                asked += 1
        wait_until(
            lambda: len(lines_with(ros_server, 'Incoming request')) == asked,
            'the ROS 2 server to have served every request', [ros_server, cromd, router])
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def has_ros2_lifecycle():
    prefixes = os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
    return shutil.which('ros2') is not None and any(
        (pathlib.Path(prefix) / 'share' / 'ros2lifecycle').is_dir() for prefix in prefixes if prefix)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2_lifecycle(),
    reason='needs rmw_zenoh_cpp and ros2 lifecycle')
def test_a_heater_in_every_language_is_driven_with_the_tools_of_ros_2(processes):
    # The same component, told what to do by `ros2 lifecycle`: it is a managed node of
    # ROS 2 for whoever looks from there.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-life-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 23)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        first = True
        for language, suffix in SEQUENCE_LANGUAGES.items():
            tag = f'heater-{language}'
            log = processes.start(tag, [required('crom_examples', 'heater' + suffix)], env)
            logs = [log, cromd, router]

            def ros2(*arguments, logs=logs):
                done = run_to_the_end(
                    [shutil.which('ros2'), 'lifecycle', *arguments, '--no-daemon'], env, logs)
                return said(done)

            wait_until(
                lambda: lines_with(log, 'Waiting to be configured'),
                f'the {language} heater to be there', logs)
            if first:
                # Listed among the managed nodes, with what it can do from where it is.
                wait_until(
                    lambda: '/heater' in ros2('nodes').split(), 'the heater among the nodes', logs)
                assert ros2('get', '/heater') == 'unconfigured [1]'
                listed = ros2('list', '/heater')
                assert '- configure [1]' in listed and '- shutdown [5]' in listed, listed
                assert 'activate' not in listed, listed
            wait_until(
                lambda: 'Transitioning successful' in ros2('set', '/heater', 'configure'),
                f'the {language} heater to be configured from ROS 2', logs)
            assert 'Transitioning successful' in ros2('set', '/heater', 'activate')
            wait_until(
                lambda: len(lines_with(log, 'degrees')) >= 4, f'the {language} heater to heat', logs)
            assert ros2('get', '/heater') == 'active [3]'
            if first:
                assert 'Transitioning successful' in ros2('set', '/heater', 'deactivate')
                # Its own code refuses to clean up while hot: ROS 2 is told, and it stays.
                assert 'Transitioning failed' in ros2('set', '/heater', 'cleanup')
                assert ros2('get', '/heater') == 'inactive [2]'
            assert 'Transitioning successful' in ros2('set', '/heater', 'shutdown')
            assert processes.by_tag[tag].wait(timeout=10) == 0
            assert lines_with(log, 'Shutting down'), log.read_text()
            wait_until(
                lambda: not list(shm.glob('**/*_crom_reply*')),
                f'the services of the {language} heater to be gone', logs)
            first = False
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def has_ros2(package):
    prefixes = os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
    return shutil.which('ros2') is not None and any(
        (pathlib.Path(prefix) / 'share' / package).is_dir() for prefix in prefixes if prefix)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2param'),
    reason='needs rmw_zenoh_cpp and ros2 param')
def test_the_parameters_of_a_cruise_are_those_of_a_ros_2_node(processes):
    # The same component, asked and told by `ros2 param`.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-param-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 24)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        first = True
        for language, suffix in SEQUENCE_LANGUAGES.items():
            tag = f'cruise-{language}'
            log = processes.start(
                tag, [required('crom_examples', 'cruise' + suffix), '--ros-args', '-p',
                      'max_speed:=0.5'], env)
            logs = [log, cromd, router]

            def ros2(*arguments, logs=logs):
                done = run_to_the_end(
                    [shutil.which('ros2'), 'param', *arguments, '--no-daemon'], env, logs)
                return said(done)

            wait_until(
                lambda: lines_with(log, 'Cruising at 0.5 m/s'),
                f'the {language} cruise to be there', logs)
            wait_until(
                lambda: ros2('get', '/cruise', 'max_speed') == 'Double value is: 0.5',
                f'ROS 2 to read a parameter of the {language} cruise', logs)
            if first:
                assert ros2('list') == '/cruise:\n  label\n  max_speed\n  wheels'
                described = ros2('describe', '/cruise', 'max_speed', 'wheels')
                for piece in (
                        'Type: double', 'Description: How fast to go, in m/s', 'Min value: 0.0',
                        'Max value: 2.0', 'Type: integer', 'Read only: true'):
                    assert piece in described, described
                dumped = ros2('dump', '/cruise')
                assert 'max_speed: 0.5' in dumped and 'wheels: 4' in dumped, dumped
            assert ros2('set', '/cruise', 'max_speed', '1.5') == 'Set parameter successful'
            wait_until(
                lambda: lines_with(log, 'Cruising at 1.5 m/s'),
                f'the {language} cruise to go at the speed ROS 2 told it', logs)
            refused = ros2('set', '/cruise', 'max_speed', '9.0')
            assert refused.startswith('Setting parameter failed') and 'between 0 and 2' in refused
            if first:
                assert 'read only' in ros2('set', '/cruise', 'wheels', '3')
                assert ros2('get', '/cruise', 'label') == 'String value is: Cruising'
            assert processes.interrupt(tag) == 0
            assert not lines_with(log, ' at 9 m/s'), log.read_text()
            wait_until(
                lambda: not list(shm.glob('**/*_crom_reply*')),
                f'the services of the {language} cruise to be gone', logs)
            first = False
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def has_rclpy_actions():
    try:
        import example_interfaces.action  # noqa: F401
        import rclpy.action  # noqa: F401
    except ImportError:
        return False
    return True


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2action')
    or not has_rclpy_actions(),
    reason='needs rmw_zenoh_cpp, ros2 action and rclpy')
def test_actions_are_asked_and_served_across_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-action-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 25)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    client = [required('crom_examples', 'fibonacci_action_client')]
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)

        # A CROM server, asked by the action client of the tools of ROS 2.
        server = processes.start(
            'server', [required('crom_examples', 'fibonacci_action_server')], env)
        logs = [server, cromd, router]

        def ros2(*arguments):
            return said(run_to_the_end([shutil.which('ros2'), 'action', *arguments], env, logs))

        # (Without the daemon of the tools of ROS 2: it would outlive the test.)
        wait_until(
            lambda: 'Action servers: 1' in ros2('info', '/fibonacci', '--no-daemon'),
            'ROS 2 to see the action server', logs)
        output = ros2(
            'send_goal', '/fibonacci', 'example_interfaces/action/Fibonacci', '{order: 4}',
            '--feedback')
        assert 'Goal accepted' in output and 'Goal finished with status: SUCCEEDED' in output, output
        # (How many pieces of news reach a client that just arrived depends on the machine.)
        assert 1 <= output.count('Feedback:') <= 4, output
        result = output[output.index('Result:'):]
        assert [int(line[2:]) for line in result.splitlines() if line.startswith('- ')] == [
            0, 1, 1, 2, 3, 5], output
        assert len(lines_with(server, 'Goal reached')) == 1, server.read_text()
        assert processes.interrupt('server') == 0
        wait_until(
            lambda: not list(shm.glob('**/*_crom_reply*')), 'the action to be gone', logs)

        # And a ROS 2 server, asked by a CROM client: a goal reached, and one stopped.
        ros_server = processes.start(
            'ros_server', [
                shutil.which('python3'),
                str(pathlib.Path(__file__).with_name('ros_fibonacci_server.py'))], env)
        logs = [ros_server, cromd, router]
        wait_until(lambda: lines_with(ros_server, 'Ready'), 'the ROS 2 action server', logs)
        done = run_to_the_end(client + ['6'], env, logs)
        assert done.returncode == 0, done.stdout + done.stderr + ros_server.read_text()
        lines = done.stdout.splitlines()
        assert lines[-1] == 'Result: 0 1 1 2 3 5 8 13', done.stdout
        assert len([line for line in lines if line.startswith('Feedback: ')]) >= 1, done.stdout
        done = run_to_the_end(client + ['200', '3'], env, logs)
        assert done.returncode == 0, done.stdout + done.stderr + ros_server.read_text()
        assert done.stdout.splitlines()[-1].startswith('Canceled, with: 0 1 1 2 3'), done.stdout
        wait_until(
            lambda: lines_with(ros_server, 'Goal canceled'), 'the ROS 2 server to stop', logs)
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or executable('tf2_ros', 'tf2_echo') is None
    or executable('tf2_ros', 'static_transform_publisher') is None,
    reason='needs rmw_zenoh_cpp and tf2_ros')
def test_transforms_are_shared_with_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-tf-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 26)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        # A ROS 2 node says, once and before anybody of CROM is there, where `world` is.
        static = processes.start('static', [
            required('tf2_ros', 'static_transform_publisher'), '--x', '10', '--frame-id', 'galaxy',
            '--child-frame-id', 'world'], env)
        time.sleep(1.5)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        told = processes.start('broadcaster', [required('crom_examples', 'tf_broadcaster')], env)

        # ROS 2 sees what the component tells, what moves and what does not.
        echo = processes.start('tf2_echo', [required('tf2_ros', 'tf2_echo'), 'world', 'moon'], env)
        wait_until(
            lambda: len(lines_with(echo, '- Translation: [')) >= 2,
            'tf2_echo to see the moon', [echo, told, cromd, router])
        x, y, z = (
            float(v) for v in lines_with(echo, '- Translation: [')[-1].split('[')[1].split(']')[0]
            .split(','))
        assert 1.4 < (x * x + y * y) ** 0.5 < 2.6 and abs(z) < 1e-6, echo.read_text()

        # And a component sees, through its own chain, what the ROS 2 node said before
        # it existed: the moon is ten metres further in `galaxy`.
        log = processes.start(
            'listener', [required('crom_examples', 'tf_listener'), 'galaxy', 'moon'], env)
        logs = [log, static, told, cromd, router]
        wait_until(lambda: len(where(log)) >= 3, 'the listener to find the moon in galaxy', logs)
        for x, y, _ in where(log):
            assert 1.4 < ((x - 10.0) ** 2 + y * y) ** 0.5 < 2.6, log.read_text()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2bag')
    or not has_ros2('rosbag2_storage_mcap'),
    reason='needs rmw_zenoh_cpp and ros2 bag with MCAP')
def test_recordings_are_shared_with_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-bag-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 27)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    crom = required('bin', 'crom')
    ours = str(processes.tmp_path / 'crom.mcap')
    theirs = processes.tmp_path / 'rosbag'
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        talker = processes.start('talker', [required('crom_examples', 'talker')], env)

        # The same system recorded by both, at the same time.
        rosbag = processes.start(
            'rosbag', ['ros2', 'bag', 'record', '-o', str(theirs), '--topics', '/chatter'], env)
        logs = [rosbag, talker, cromd, router]
        wait_until(
            lambda: lines_with(rosbag, 'All requested topics are subscribed'),
            'ros2 bag to subscribe', logs)
        made = run_to_the_end(
            [crom, 'bag', 'record', '-o', ours, '/chatter', '--duration', '3.5'], env, logs)
        assert made.returncode == 0, made.stderr
        assert processes.interrupt('rosbag', timeout=30.0) == 0, rosbag.read_text()
        processes.kill('talker')
        count = recorded(made.stdout)
        assert 3 <= count <= 6, made.stdout

        # ROS 2 reads what CROM recorded, and plays it to a component.
        info = run_to_the_end(['ros2', 'bag', 'info', ours], env, logs)
        assert (
            f'Topic: /chatter | Type: example_interfaces/msg/String | Count: {count} |'
            in said(info)), said(info)
        listener = processes.start('listener', [required('crom_examples', 'listener')], env)
        time.sleep(1.0)
        played = run_to_the_end(['ros2', 'bag', 'play', ours], env, logs + [listener])
        assert played.returncode == 0, said(played)
        wait_until(
            lambda: len(heard(listener)) >= count, 'the listener to hear what ROS 2 plays',
            logs + [listener])
        time.sleep(0.5)
        assert len(heard(listener)) == count, listener.read_text()
        processes.kill('listener')

        # CROM reads what ROS 2 recorded, and plays it to a node of ROS 2.
        file = sorted(theirs.glob('*.mcap'))[0]
        info = subprocess.run(
            [crom, 'bag', 'info', str(file)], env=env, capture_output=True, text=True,
            timeout=TIMEOUT)
        assert info.returncode == 0, info.stderr
        theirs_count = recorded(info.stdout)
        assert 3 <= theirs_count <= 8, info.stdout
        echo = processes.start('echo', [
            'ros2', 'topic', 'echo', '--no-daemon', '/chatter', 'example_interfaces/msg/String'],
            env)
        time.sleep(2.0)
        played = run_to_the_end([crom, 'bag', 'play', str(file), '--delay', '2'], env, logs + [echo])
        assert played.returncode == 0, played.stderr
        assert f'{theirs_count} messages of 1 topics played' in played.stdout, played.stdout
        wait_until(
            lambda: len(lines_with(echo, 'data: ')) >= theirs_count,
            'ros2 topic echo to print what CROM plays', logs + [echo])
        time.sleep(0.5)
        assert len(lines_with(echo, 'data: ')) == theirs_count, echo.read_text()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2bag')
    or not has_ros2('rosbag2_storage_mcap') or not has_ros2('rosgraph_msgs'),
    reason='needs rmw_zenoh_cpp and ros2 bag with MCAP')
def test_the_clock_of_ros_2_is_the_clock_of_the_components(processes):
    # The daemon is told to follow /clock, as a node with use_sim_time does. ROS 2 plays
    # a recording with its clock, and a component lives in that time.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-clock-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 28)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'moon.mcap')
    try:
        record_the_moon(processes, crom, env, file)
        env.update(
            RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
            CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}',
            ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
        router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
            f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
        env['ZENOH_CONFIG_OVERRIDE'] = (
            f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], dict(env, CROM_CLOCK='sim'))
        wait_until(
            lambda: clock_says(crom, env).startswith('Source: sim\n'),
            'the daemon to take the clock', [cromd, router])
        # Until somebody says what time it is, it is zero, and it stands still.
        assert 'Now:    0.000000000\n' in clock_says(crom, env)
        log = processes.start('listener', [required('crom_examples', 'tf_listener')], env)
        time.sleep(1.0)
        logs = [log, cromd, router]
        played = run_to_the_end(['ros2', 'bag', 'play', file, '--clock'], env, logs)
        assert played.returncode == 0, said(played)
        wait_until(lambda: len(where(log)) >= 3, 'the listener to find the moon', logs)
        for x, y, _ in where(log):
            assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, log.read_text()
        # The time of the recording, where ROS 2 left it; nobody is told it goes on.
        now = [line for line in clock_says(crom, env).splitlines() if line.startswith('Now:')]
        assert float(now[0].split()[1]) > 1.7e9, now
        steps = len(lines_with(log, 'Cycle '))
        time.sleep(1.2)
        assert len(lines_with(log, 'Cycle ')) == steps, 'a clock that stands still brings no cycles'
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)

