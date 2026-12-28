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

"""ROS 2 and CROM in one Python program (D-178): one init, one run::

    from crom_ros2 import rclpy as crom_rclpy

    crom_rclpy.init()
    node = rclpy.create_node('motor_bridge')
    control = crom.activity('control', step, hz=500.0)
    crom_rclpy.run(control, node)      # Ctrl-C stops everything in order

The executors spin (event-driven, blocking) in threads of CROM; scheduling, signals and life
cycles stay in CROM's core.
"""

import atexit
import itertools
import sys

import crom
import rclpy
from rclpy.executors import Executor, SingleThreadedExecutor, TimeoutException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future

__all__ = ['init', 'run', 'spin_at']

# Whether this program's ROS 2 was started by init(): only then does CROM shut it down.
_ours = False
_at_exit = False
_spin_names = itertools.count(1)
# Callbacks spin_at runs in one turn, at most: a flood never keeps its activity.
_MOST_PER_TURN = 1000


def _shutdown_ros():
    global _ours
    if _ours:
        _ours = False
        rclpy.try_shutdown()


def init(args=None):
    """Start CROM and ROS 2 in one program: :func:`crom.init` (CROM keeps SIGINT and SIGTERM,
    to stop everything in order) and :func:`rclpy.init` with no signal handlers of its own
    (ROS 2 gets its arguments, ``--ros-args ...``; ``sys.argv`` by default). ROS 2 is shut
    down when a run ends with CROM stopped (Ctrl-C, :func:`crom.shutdown`), or when the
    program exits. May be called again."""
    global _ours, _at_exit
    args = list(sys.argv if args is None else args)
    crom.init(args)
    if not rclpy.ok():
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        _ours = True
    if not _at_exit:
        atexit.register(_shutdown_ros)
        _at_exit = True


class _Spinning:
    # An executor in an event loop of CROM: until asked to stop, or until ROS 2 ends.

    def __init__(self, executor):
        self._executor = executor
        self._stop = Future()

    def serve(self):
        while not self._stop.done() and self._executor.context.ok():
            self._executor.spin_until_future_complete(self._stop)

    def stop(self):
        if not self._stop.done():
            self._stop.set_result(True)
        self._executor.wake()


def _is_crom(thing):
    return isinstance(thing, (crom.Component, crom.Activity, crom.Chain))


def run(*things):
    """Run, until Ctrl-C or until one of its activities ends, what it is given, mixed in any
    order: CROM components, activities and chains (as :func:`crom.run`), and ROS 2 nodes and
    executors. The loose nodes go to one executor made here; each executor spins, blocking
    and event-driven, in an event loop of CROM (a thread of CROM; ``crom ps`` shows it as
    ``serving``), so a callback runs when its message comes. When the run ends the activities
    stop first, then the executors; no callback runs after it returns. CROM's life cycle
    governs CROM's activities, never ROS 2's callbacks. Returns CROM's reports::

        crom_rclpy.run(control, report, node)
    """
    ours = [t for t in things if _is_crom(t)]
    nodes = [t for t in things if isinstance(t, Node)]
    executors = [t for t in things if isinstance(t, Executor)]
    if len(ours) + len(nodes) + len(executors) != len(things):
        raise crom.Error(
            crom.Status.ARGUMENT,
            'crom_ros2.rclpy.run() takes components, activities and chains of CROM, and nodes and executors of ROS 2')
    first = next((t for t in ours if isinstance(t, crom.Component)), None)
    made = None
    if nodes:
        made = SingleThreadedExecutor()
        for node in nodes:
            made.add_node(node)
    loops = []

    def add(executor, name, role):
        spinning = _Spinning(executor)
        loops.append(crom._EventLoop(first, name, role, spinning.serve, spinning.stop))

    try:
        if made is not None:
            add(made, 'rclpy', f"rclpy executor, event-driven, {len(nodes)} node{'s' if len(nodes) != 1 else ''}")
        for i, executor in enumerate(executors, 1):
            add(executor, f'rclpy_{i}', 'rclpy executor, event-driven')
        try:
            reports = crom._run_things(ours)
        except BaseException:  # noqa: B902 - raised again below
            # What an executor raised says more than the run that it ended.
            for loop in loops:
                if loop.error is not None:
                    raise loop.error
            raise
        for loop in loops:
            if loop.error is not None:
                raise loop.error
    finally:
        for loop in loops:
            loop.close()
        if made is not None:
            for node in nodes:
                made.remove_node(node)
    # When CROM has stopped (Ctrl-C, crom.shutdown()), ROS 2 is shut down.
    if not crom.ok():
        _shutdown_ros()
    return reports


def spin_at(node_or_executor, **schedule):
    """An activity of the process (D-124) that runs the callbacks of ``node_or_executor``
    (a node gets an executor of its own) at the rate CROM schedules (the arguments of
    :func:`crom.activity`: ``hz=100.0``...): they run only in its turns, never outside them.
    Give it to :func:`run`. As every activity, it follows the life cycle of the process.
    Event-driven (``run(node)``) is the default::

        crom_rclpy.run(control, crom_rclpy.spin_at(node, hz=100.0))
    """
    if isinstance(node_or_executor, Executor):
        executor = node_or_executor
    elif isinstance(node_or_executor, Node):
        executor = SingleThreadedExecutor()
        executor.add_node(node_or_executor)
    else:
        raise crom.Error(crom.Status.ARGUMENT, 'crom_ros2.rclpy.spin_at() takes a node or an executor')
    n = next(_spin_names)
    name = 'rclpy_spin' if n == 1 else f'rclpy_spin_{n}'

    def step(cycle):
        # The callbacks ready now (at most a bounded number), then back to CROM until the next turn.
        for _ in range(_MOST_PER_TURN):
            try:
                handler, _, _ = executor.wait_for_ready_callbacks(timeout_sec=0.0)
            except TimeoutException:
                return
            handler()
            handler.result()  # what a callback raised ends the run

    return crom.activity(name, step, **schedule)
