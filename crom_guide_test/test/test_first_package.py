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


"""The first package of the guide, as a beginner coming from ROS 2 writes it.

Its files are taken from the guide as they are written there, built with colcon in a
workspace of their own, and run: every listener hears every talker, in C++ and Python.
"""

import os
import pathlib
import re
import shutil
import signal
import subprocess
import time

SECTION = '## 16. Your first package'
TIMEOUT = 30.0


def files_of_the_guide():
    """The files the section shows, by their path: a bold path, then its block."""
    text = pathlib.Path(os.environ['CROM_GUIDE']).read_text()
    assert SECTION in text, 'the guide has no first package'
    section = text.split(SECTION, 1)[1].split('\n## ', 1)[0]
    found = re.findall(r'^\*\*`([^`]+)`\*\*\s*\n\s*```[a-z]*\n(.*?)\n```', section, re.S | re.M)
    assert found, 'no file in the section'
    return section, dict(found)


def test_the_first_package_of_the_guide_builds_and_its_components_talk(tmp_path):
    section, files = files_of_the_guide()
    assert {'src/my_robot/package.xml', 'src/my_robot/CMakeLists.txt', 'src/my_robot/src/talker.cpp',
            'src/my_robot/src/listener.cpp', 'talker.py', 'listener.py'} <= set(files), files.keys()
    # What it tells to run is what is run here.
    for command in ('colcon build', 'source install/setup.bash', 'ros2 run my_robot talker',
                    'ros2 run my_robot listener', 'python3 talker.py', 'python3 listener.py'):
        assert command in section, command
    ws = tmp_path / 'my_ws'
    for path, content in files.items():
        target = ws / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content + '\n')

    build = subprocess.run(['colcon', 'build', '--event-handlers', 'console_direct-'], cwd=ws,
                           capture_output=True, text=True, timeout=600)
    assert build.returncode == 0, build.stdout[-3000:] + build.stderr[-3000:]

    # Only the shared memory and the domain are its own, so that it meets no other test.
    shm = pathlib.Path(f'/dev/shm/crom-guide-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = dict(os.environ, CROM_SHM_DIR=str(shm), ROS_DOMAIN_ID='158', CROM_AUTOSTART='0',
               PYTHONUNBUFFERED='1')
    running = []

    def start(tag, command):
        log = tmp_path / f'{tag}.log'
        process = subprocess.Popen(['bash', '-c', f'source install/setup.bash && exec {command}'],
                                   cwd=ws, env=env, stdout=open(log, 'w'), stderr=subprocess.STDOUT,
                                   start_new_session=True)
        running.append(process)
        return log

    def until(what, log, text):
        deadline = time.monotonic() + TIMEOUT
        while time.monotonic() < deadline:
            if text in log.read_text(errors='replace'):
                return
            time.sleep(0.1)
        raise AssertionError(f'{what}: {log.read_text(errors="replace")[-1500:]}')

    try:
        cpp_listener = start('cpp-listener', 'ros2 run my_robot listener')
        py_listener = start('py-listener', 'python3 listener.py')
        start('cpp-talker', 'ros2 run my_robot talker')
        until('the C++ listener hears the C++ talker', cpp_listener, 'I heard: Hello from C++')
        until('the Python listener hears the C++ talker', py_listener, 'I heard: Hello from C++')
        start('py-talker', 'python3 talker.py')
        until('the C++ listener hears the Python talker', cpp_listener, 'I heard: Hello from Python')
        until('the Python listener hears the Python talker', py_listener, 'I heard: Hello from Python')
    finally:
        for process in running:
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=5)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                os.killpg(process.pid, signal.SIGKILL)
        shutil.rmtree(shm, ignore_errors=True)
