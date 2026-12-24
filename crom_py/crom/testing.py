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

"""Testing what uses CROM as CROM tests itself (D-125 Ext-7): a domain of its own for each
test, programs run in it, a daemon of pretend, and waits that say what they waited for.

    from crom import testing

    with testing.Domain() as domain:
        domain.run('talker')
        testing.wait_until(lambda: '/chatter' in domain.crom('topic', 'list').stdout,
                           'the talker publishes')

Never the domain of the user, never one shared with another test: each ``Domain`` has its
own directory in ``/dev/shm`` and its own number, and takes them away when it ends.
"""

import ctypes
import os
import pathlib
import shutil
import signal
import subprocess
import time

from . import _lib

__all__ = ['Domain', 'FakeDaemon', 'wait_until']


def wait_until(condition, what, timeout=10.0, every=0.02):
    """Waits until ``condition()`` is true, at most ``timeout`` seconds; if it never is,
    fails saying ``what`` it waited for."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(every)
    if condition():
        return
    raise AssertionError(f'timed out after {timeout} s waiting for {what}')


class Domain:
    """A domain of its own: a directory in ``/dev/shm``, a domain number, and the
    environment that points to them (``env``). Programs run with ``run`` are stopped, and
    the directory removed, when it ends (``with``, or ``close``)."""

    def __init__(self, number=None):
        # The directory and the number the core's own tests use (D-163).
        made, given = ctypes.c_void_p(), ctypes.c_uint32()
        _lib.check(_lib.lib.crom_testing_domain_create(ctypes.byref(made), ctypes.byref(given)))
        self.dir = pathlib.Path(_lib.taken_text(made))
        self.number = number if number is not None else given.value
        self.env = dict(os.environ)
        self.env.update(
            ROS_DOMAIN_ID=str(self.number), CROM_SHM_DIR=str(self.dir), CROM_AUTOSTART='0',
            PYTHONUNBUFFERED='1', CROM_SECURITY_DIR=str(self.dir / 'no-security'))
        for name in ('ZENOH_SESSION_CONFIG_URI', 'ZENOH_ROUTER_CONFIG_URI'):
            self.env.pop(name, None)
        self._running = []

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def run(self, program, *args):
        """Runs ``program`` (a path, or a name on the ``PATH``) in the domain, its output in
        ``self.dir / '<name>.log'``; returns the ``subprocess.Popen``."""
        log = open(self.dir / f'{pathlib.Path(program).name}.log', 'w')
        process = subprocess.Popen(
            [program, *args], env=self.env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self._running.append((process, log))
        return process

    def crom(self, *words, timeout=60):
        """``crom <words>`` in the domain: the ``subprocess.CompletedProcess``."""
        return subprocess.run(
            [shutil.which('crom') or 'crom', *words], env=self.env, capture_output=True, text=True,
            timeout=timeout)

    def close(self):
        """Stops what it ran (its whole group: what it started too) and removes the
        directory."""
        for process, log in self._running:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()
            log.close()
        self._running = []
        shutil.rmtree(self.dir, ignore_errors=True)


class FakeDaemon:
    """A daemon of pretend: it holds the lock of the daemon of ``domain`` (as ``cromd``
    does), so that what needs one finds one (a pin of the clock), without doing anything a
    daemon does. The core's own (D-163): a ``crom.Error`` if a daemon holds it already."""

    def __init__(self, domain):
        self._dir = _lib.text(str(domain.dir), 'the directory of the domain')
        self._number = domain.number
        self._held = None

    def __enter__(self):
        if self._held is None:
            held = ctypes.c_void_p()
            _lib.check(_lib.lib.crom_testing_fake_daemon_create(
                self._dir, self._number, ctypes.byref(held)))
            self._held = held
        return self

    def __exit__(self, *_):
        held, self._held = self._held, None
        if held is not None:
            _lib.lib.crom_testing_fake_daemon_destroy(held)
