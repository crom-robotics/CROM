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

"""The clock of the domain, from outside: what ``crom clock pin|unpin`` and
``crom fault clock-reset`` do.

    import crom.clock

    crom.clock.pin('sim')          # 'system', 'sim', 'gazebo' or 'gazebo <world>'
    crom.clock.pinned()            # 'sim', or None
    crom.clock.unpin()
    before, after = crom.clock.restart()

A pin lasts while the daemon of the domain lives (``Status.UNANSWERED`` without one). The
domain is the one of ``ROS_DOMAIN_ID`` and ``CROM_SHM_DIR``.
"""

import ctypes

from . import _lib

__all__ = ['pin', 'pinned', 'restart', 'unpin']


def pin(which):
    """Keeps the clock of the domain with ``which`` while its daemon lives."""
    _lib.check(_lib.lib.crom_clock_pin(_lib.text(which, 'the pin')))


def unpin():
    """Back to following ``/clock`` while a node publishes it."""
    _lib.check(_lib.lib.crom_clock_pin(None))


def pinned():
    """The pin, or ``None``."""
    pointer = ctypes.c_void_p()
    _lib.check(_lib.lib.crom_clock_pinned(ctypes.byref(pointer)))
    return _lib.taken_text(pointer) if pointer.value else None


def restart():
    """Starts the time of the domain again, as the system's: the epochs before and after.
    Refused while a source holds the clock, and in a domain sealed without faults."""
    before, after = ctypes.c_uint32(), ctypes.c_uint32()
    _lib.check(_lib.lib.crom_clock_restart(ctypes.byref(before), ctypes.byref(after)))
    return before.value, after.value
