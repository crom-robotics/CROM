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

    def start(self, tag, command, env):
        log = open(self.tmp_path / f'{tag}.log', 'w')
        process = subprocess.Popen(
            command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.running.append((process, log))
        return self.tmp_path / f'{tag}.log'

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
