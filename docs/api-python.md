# Python API

The `crom_py` package: `import crom`. Every failure is a `crom.Error` with a `status`
(`crom.Status`) that says what kind it is.

## A talker and a listener

```python
import crom

crom.init()
String = crom.message('example_interfaces/msg/String')
component = crom.Component('talker')
chatter = component.connect_out(String, '/chatter')
rate = crom.Rate(1.0)
count = 0
while crom.ok():
    count += 1
    chatter.set(String(data=f'Hello World: {count}'))
    rate.sleep()
```

```python
import crom

crom.init()
String = crom.message('example_interfaces/msg/String')
component = crom.Component('listener')
chatter = component.connect_in(String, '/chatter')
rate = crom.Rate(100.0)
while crom.ok():
    for message, info in chatter.drain():
        print(f'I heard: [{message.data}]')
    rate.sleep()
```

These are `talker_py` and `listener_py` in `crom_examples`. They talk to the Rust and C++
ones and to ROS 2 nodes.

## Starting, stopping and errors

A program starts and ends as in ROS 2: `crom.init()` first, then work while `crom.ok()`.

- **`crom.init(args=None)`** takes SIGINT (Ctrl-C) and SIGTERM (what systemd,
  `crom deploy stop` and `kill` send) for an orderly stop, for the whole program, and gives
  `args` (`sys.argv` if not given) to the components, which take their settings from them
  (`--ros-args -r __node:=other`, `-p name:=value`). It is optional, and may be called
  again: without it, the first `crom.ok()` calls it.
- **`crom.ok()`** is true until something asks the program to stop.
- **What asks for a stop.** The first SIGINT or SIGTERM: the loop sees `ok()` false at its
  next turn, and every wait of CROM (`rate.sleep()`, a client waiting for its answer, a
  run between two cycles) wakes at once. There is no `KeyboardInterrupt`: the loop ends
  where you wrote it, not in the middle of a line. A **second** signal ends the process at
  once: the way out of a program that does not look at `ok()`. And
  `crom.shutdown('reason')` from the program itself, from any thread.
- **`crom.why()`** says what stopped it, after the loop: `None` if nothing did, or a
  `crom.Why` with `kind` (`'signal'` or `'requested'`), `signal` (2 or 15) and `text`;
  `str(why)` is ready to print: `'SIGINT (Ctrl-C)'`, or `'asked by the program: reason'`.
  The first cause stays: a `shutdown()` after a Ctrl-C does not hide it.
- **Runs.** `component.run(...)` and `crom.run(...)` end in order with the same signals
  (`report.stop == crom.Stop.SHUTDOWN`) and leave `ok()` false. A step that calls
  `cycle.stop()` ends its run alone: that does not stop the program.

```python
crom.init()
robot = crom.Component('robot')
while crom.ok():
    if battery_low():
        crom.shutdown('battery low')
    rate.sleep()
print('stopped:', crom.why())   # SIGINT (Ctrl-C), or: asked by the program: battery low
```

**Errors.** Every failure is a `crom.Error` (with `status` and its message). After
`crom.init()`, one that nobody catches is said in one line, `program: what happened`, and
the program ends with 1, instead of a traceback:

```
$ listener.py
listener.py: topic '/chatter' exists with type std_msgs/msg/String, not example_interfaces/msg/String
```

A `try`/`except` of the program still gets its errors first, as always: catch them where
you want to do something about them. Only `crom.Error` is said this way: any other
exception keeps its traceback (the `sys.excepthook` there was before `crom.init()` gets
it).

Without `crom.init()` (a library, or a program with its own signal handling), CROM takes
the signals only while it waits inside a call, and gives them back to the interpreter
after: Ctrl-C then raises `KeyboardInterrupt`, as Python always does.

## Messages

`crom.message('package/msg/Name')` returns the class of a ROS 2 message. There is no
generation step: the class is built from the installed definition the first time it is
asked for.

```python
Twist = crom.message('geometry_msgs/msg/Twist')
Vector3 = crom.message('geometry_msgs/msg/Vector3')

twist = Twist(linear=Vector3(x=0.5))
twist.angular.z = 0.1
```

| In the definition | In Python |
|---|---|
| `float64 x`, `int32 n` | `float`, `int` |
| `bool flag` | `bool` |
| `string name` | `str` |
| `uint8[] data`, `uint8[16] uuid` | `bytes` |
| `float64[9] k`, `float32[] ranges` | `list` |
| `geometry_msgs/Point p` | an instance of that message class |
| `uint8 KIND=1` | the class attribute `KIND` |
| a default value | the initial value of the field |

A class has `TYPE` and `TYPE_HASH`; instances compare with `==` and print their fields.
Assigning to a field that does not exist is an `AttributeError`, so a typo does not pass
silently. Values are checked when a message is sent: a number that does not fit its type,
text where a number goes or a sequence longer than its bound is a `crom.Error`, and nothing
is published. A `wstring` is a `str`, as a `string` is; on the wire it is UTF-16, as ROS 2 sends it, and its bound counts UTF-16 units.

`message.encode()` gives the bytes ROS 2 puts on the wire, and `Class.decode(data)` reads them.

## Components

```python
component = crom.Component('planner')                  # root namespace
component = crom.Component('planner', '/robot1')
component = crom.Component('planner', domain_id=7)     # another domain (shm_dir= too)
component = crom.Component('planner', arguments=['prog', '--ros-args', '-p', 'max_speed:=0.5'])
```

A component takes its domain from the environment (`ROS_DOMAIN_ID`, `CROM_SHM_DIR`) unless
it is given `domain_id` (and `shm_dir`), and its remappings and parameters from the command
line of the process unless it is given `arguments` (a list like `sys.argv`; not with another
domain).

| | |
|---|---|
| `connect_in(message_type, topic, options=None)` | open a topic for reading: an `In` |
| `connect_out(message_type, topic, options=None)` | open a topic for writing: an `Out` |

`message_type` is a class from `crom.message()` or the type name. `crom.Options`:
`capacity` (largest message: by default what its type allows, or a small start that grows),
`max_readers` (64), `fixed` (memory reserved whole and never grown, for real time),
`wait_free_readers`, and the QoS announced to ROS 2 (`depth`, `reliable`, `transient_local`). `crom.Options(local=True)` keeps a topic on
this machine: an output is not sent outside, an input is not fed from outside, even when a
ROS 2 node publishes the topic. `crom.Options(integrity=True)` adds a check to what an output writes and
makes an input refuse what does not match (damaged, of another topic, without a check) as if it
had not come; every writer of the topic must add it
([features](features.md#checked-messages)). `crom.Options(valid_for=0.3)` makes each message
of an output good for 0.3 s after it is published: older, every reader of CROM takes it as
none (`rt_deadman` in the examples) ([features](features.md#messages-that-expire)).
An input of a real-time cycle reads a writer that gives it no help (an elastic one, the gateway's included) in at most 16 tries: a read overtaken at every try is *busy*, counted, and the input keeps what it held (D-177). `crom.Options(wait_free=True)` asks such an input for wait-free reads only: an elastic
writer is then refused when its cycle starts, and `crom check` says it as an error.

## Inputs

| | |
|---|---|
| `get()` | the latest value, or `None` if nothing was ever written |
| `view()` | the latest value read in place: its byte fields are `crom.BytesView`s of the shared memory, nothing copied; valid until the next call on the input |
| `updated()` | whether a value newer than the last one read is available |
| `wait(timeout)` | sleep until there is one, for at most that many seconds |
| `get_fresh(max_age)` | the value only if it is at most that many seconds old |
| `age()` | how many seconds old the last value is, by the clock of the domain |
| `drain()` | the new value of every writer (each in its order, writers merged by when they wrote), as a list of `(message, info)`; one that cannot be decoded is refused (D-166) |
| `drain(receive)` | the same through `receive(message, info)`; returns how many there were |
| `info` | sequence number, source timestamp and writer of the value last read |
| `has_writer`, `writers` | whether the topic has live writers, and how many |
| `refused`, `invalid_times` | how many messages it refused (a wrong check, a damaged header, bytes that do not decode) and how many values it took stamped ahead of the clock (D-166): counted by the core |
| `lost` | how many messages were lost: overwritten in their writer's history before a drain read them (D-171); a drain says them too, in `info.lost` of the next message of that writer |
| `busy` | how many of its real-time reads found nothing because a writer without help overtook every try (D-177); the cycle judges freshness as for a sample that did not come |
| `remap(topic)`, `remap_when_ready(topic, timeout)` | point the input at another topic |

A value returned by `get()` is yours: it does not change when the next one arrives.

**A value is accepted whole, or not at all** (D-166). The value, its `info`, its expiry and
the topic it came from always belong to one sample, decided by the core: the binding keeps
only its decoded copy. A sample that cannot be decoded, or whose check or header does not
match, is refused: the input keeps what it had, with its own expiry (an expired command never
comes back because a newer message was malformed), and `refused` counts it. A value stamped
ahead of the clock of the domain is kept but never fresh (`invalid_times`): a cycle that asks
for freshness is held by it. A remap, also one made from outside (`crom remap`), drops the old
value at the next read.

`view()` is for big messages, like images and point clouds. Their byte fields are
`crom.BytesView`s: they read like bytes (`len`, indexing, `==`, `bytes(...)`) and lend their
memory, read only, to whoever asks (`numpy.frombuffer(image.data, numpy.uint8)`,
`memoryview`). Text and arrays of numbers are copied, as in the other languages. A view is
valid until the next call on its input (`get`, `view`, `drain`, `remap`, `close`); used
afterwards it raises `ValueError`. What was made from it, such as a numpy array, must be gone
by then: while it is not, the input raises `crom.Error` instead of going on, because the array
would point at memory that is no longer its own. Keep what you need by copying it
(`bytes(...)`, `numpy.array(...)`). Inside a step a view is the picture of when the cycle
began, as `get()` is. It is a reading, as `get()` is: read an input with one of the two.
(Python 3.12 or later; before it, the byte fields are read-only `memoryview`s, and what is
made from them cannot be noticed.)

```python
image = camera.view()
if image is not None:
    pixels = numpy.frombuffer(image.data, dtype=numpy.uint8).reshape(image.height, image.width, 3)
    process(pixels)          # no copy
    del pixels               # before the next call on camera
```

## Outputs

| | |
|---|---|
| `set(message)` | publish; returns the sequence number |
| `capacity` | largest message it accepts |
| `readers` | how many inputs read it right now (one of them the gateway, while somebody outside asks for the topic) |
| `remap(topic)` | move the output to another topic |

Big fields (128 KiB or more of bytes, like the data of an image or a point cloud) are not
copied while the message is encoded: they are copied once, straight into the shared memory
of the topic. Give them as `bytes`, `bytearray`, `memoryview` or a contiguous numpy array.
Arrays of numbers go the same way when they are already laid out as the message has them
(a contiguous one-dimensional buffer of that type in little endian, such as
`numpy.array(values, dtype=numpy.float64)`); any other sequence is packed number by number.
A 9.8 MB image is published in under a millisecond.

## A cycle: `Component.run`

For a component that does the same thing at a fixed rate, `run` takes care of the loop:

```python
scan = component.connect_in('sensor_msgs/msg/LaserScan', '/scan')
cmd = component.connect_out('geometry_msgs/msg/Twist', '/cmd_vel')
scan.max_age = 0.15

def step(cycle):
    reading = scan.get()          # never None here: the contract says so
    cmd.set(compute(reading, cycle.now))

report = component.run(step, hz=20.0, inputs=[scan])
```

- **A picture of the inputs.** What each input in `inputs` held when the cycle began is
  what `get()` gives during the whole step, whatever is published meanwhile. (`drain` still
  looks at the topic.)
- **Freshness as a contract.** An input with `max_age` (seconds) must have a value that
  recent, or the step does not run in that cycle: the cycle is *held* and counted. A value
  stamped ahead of the clock holds it too. Every duration in seconds (`max_age`,
  `valid_for`, `period`, `deadline`...) goes through the one conversion of the core: a
  negative one, NaN, infinity, or a positive one that would round to zero nanoseconds
  (`1e-10`) raises `crom.Error` with `Status.ARGUMENT`, saying what it was for.
- **A fixed schedule.** `hz=` or `period=` (seconds). The first cycle starts at once and
  the next ones at fixed instants, without drift. Cycles that a long step ran over are
  skipped, not replayed.
- **Monitors.** `deadline=` says how long a cycle may take (by default, the period). The
  `RunReport` has `stop`, `steps`, `held`, `withheld`, `deadline_misses`, `skipped`,
  `max_step` and `max_late`; a broken contract (`held`) is told apart from a cycle given to the life cycle: a transition, a change of parameters or work in quiet (`withheld`, D-182).
- **Reactions.** A missed deadline is said, at most every ten seconds.
  `on_miss=('stop', 3, 5)` stops after 3 misses in the last 5 cycles (at most 64);
  `'deactivate'` takes the component to inactive, and `'fault'` runs the error processing
  of ROS 2 (`on_transition` gets `'error'`: accepted, unconfigured; refused, finalized).
  `on_stale=('stop', n)` does the same after `n` cycles in a row held by a stale input. A
  run stopped this way ends with `Stop.DEADLINE_MISSED` or `Stop.STALE`.
- **The daemon gone.** The modes, the restarts, the network and what cleans up after a process
  that died are kept by `cromd`; without it a cycle goes on, and says it once, when the
  daemon has been gone for 3 s (after it was seen: a program without a daemon from the
  start, while developing, says nothing), and once more when it is back. `on_daemon_lost=('stop', 2.0)` reacts as the others, and stops with
  `Stop.DAEMON_LOST` (`lifecycle_watchdog_py daemon` in the examples).
- **A budget.** `budget=0.005` says the step takes at most that: `crom check` counts on it,
  and a step that takes longer is counted (`report.budget_overruns`) and said. Python is
  never real time, so here it is a note for the check, not a guarantee.
- **A step that does not end.** A step that is still running after ten times its deadline
  (at least one second) is said, and `crom ps` shows it stuck; when it ends after all, that
  is said too. `on_stuck=(2.0, 'exit')` sets the time and ends the process with code 70
  instead, for whoever supervises it to start it again (`crom deploy` units restart it).
- **An orderly end.** The run ends when the step calls `cycle.stop()`, after
  `max_cycles=`, on SIGINT or SIGTERM, or when the step raises: the exception leaves
  `run()`. On a signal the cycle in progress finishes and `run()` returns with
  `report.stop == crom.Stop.SHUTDOWN`, instead of a `KeyboardInterrupt` in the middle of
  the step. Without `crom.init()` the interpreter has its own handlers back afterwards.
  This needs the main thread; elsewhere, or with `handle_signals=False`, signals are left
  alone.

- **Traces.** Every step is traced without asking. `with cycle.span('plan'):` marks a
  stretch inside the step. `crom trace` shows both.

`cycle.number`, `cycle.now` and `cycle.late` tell the step about its cycle. `cycle.now` is a
`crom.Time`, an instant of the clock of the domain; what is between two is a `crom.Duration`
(`crom.Duration(0.5)` is half a second), with a sign. Their arithmetic saturates instead of
overflowing, and `to_msg()` / `from_msg()` convert to and from `builtin_interfaces`.
The `Duration.milliseconds` property gives signed fractional milliseconds as a `float`.
`crom.shutdown('reason')` ends every run of the process. Python is never real time, and
real-time scheduling is not offered in it: expect a jitter of the order of a millisecond
(`rt_metronome_py` in `crom_examples` measures it).

### A life cycle

Every component has the life cycle of a ROS 2 managed node, and its step only runs while it
is active. By default the transitions are simply made when they are asked for (`crom
lifecycle set`). The component's `on_transition`, a method of its class or an attribute, is
its code for them, and `start_in` the state it starts in; `run` and `crom.run` both use
them (D-161):

```python
def on_transition(name):          # 'configure', 'activate', 'deactivate', 'cleanup', 'shutdown'
    if name == 'configure':
        return open_the_device()  # False refuses the transition

component.start_in('unconfigured')
component.on_transition = on_transition
component.run(step, hz=10.0)
```

An exception in `on_transition` is a failure, not a refusal: the transition is not made, the
component goes through the error processing of ROS 2 (`on_transition` gets `'error'`: `True`,
unconfigured; `False` or an exception, finalized for good, made anew to be used again), and
the exception leaves the run, also from `crom.run` and from the code of a follower (the run of
its leader ends with it). The run ends with `crom.Stop.FINALIZED` when the component is shut down. `lifecycle_heater.py` in
`crom_examples` is a complete program.

A component with `on_transition`, or with a `start` other than `'active'`, is a managed
node for ROS 2 as well: `ros2 lifecycle nodes|get|list|set` work on it.
`lifecycle_services=True` or `False` says it outright, either way. A component run with
`crom.run` says the same with `component.start_in(state)` and its `on_transition` (below).

### A component written as a class

A subclass of `crom.Component` defines `step(self, cycle)` and, if it wants,
`on_transition(self, name)` (D-157). When it runs in one way it says how in its `__init__`,
after its ports, with `schedule()` (D-174); `run()` runs it, and `Chain.add` takes the class
too:

```python
class Listener(crom.Component):
    def __init__(self):
        super().__init__('listener')
        self.chatter = self.connect_in(String, '/chatter')
        self.schedule(on_new_data=self.chatter)   # or hz=2, on_request=self.sum, ...

    def step(self, cycle):
        for message, _ in self.chatter.drain():
            self.info(f'I heard: {message.data}')

    def on_transition(self, name):   # optional
        return True

Listener().run()                       # alone, in this thread
crom.run(Talker(), Listener(), Server())   # several, each with its schedule, its thread
Motor().run(hz=10)                     # short form: schedule(hz=10) + run()
```

`schedule` takes what `activity` takes (`hz`, `period`, `inputs`, `outputs`, `on_new_data`,
`on_request`, `on`, `raises`, `at_most`, `deadline`, `max_cycles`, `budget`, the reactions;
a single port or trigger needs no list) and `lifecycle_services`; `run` takes the same. It is
the component's one cycle, named as it (`/listener`): it runs `step` and drives the life cycle
itself, between its steps (`on_transition` is called there); `crom ps` and `crom lifecycle list`
show one line, and `crom check`, an order of the system file and the trace name it `/listener`. Declared twice is refused at once, and a component with its schedule
and activities is refused by the run, saying to make the step one more activity. `run()` with
nothing declared says so. `run(step, hz=...)` with a step of its own runs it by its clock, for
a component that is not a class; `handle_signals` is for that form only.

A class always takes part in its transitions, and offers the services of a ROS 2 managed
node only with `lifecycle_services=True` or a `start` other than `'active'`, as in C++. One
without `step` is told so. `run_timer_py`, `lifecycle_heater_py` and
`run_activities_py` in `crom_examples` are complete programs.

Several components of one process can have **one life cycle**: `sensors.follow(system)`,
before `sensors` has any cycle, makes the life cycle of `system` its own. Every cycle of
`sensors` then follows where the main cycles of `system` take it, and it is `system` that
is asked for transitions. `component.state` tells where a component is; `component.name`
and `component.namespace`, what it is called.

Each one can bring its own code for the transitions: `sensors.follow_with(system,
on_transition)` (`False` refuses; an exception fails: error processing, and the run of the leader ends with it). Going up (configure, activate) the
leader makes it first and then its followers, in the order they followed; if one refuses,
those that made it are taken back (cleanup, deactivate) in reverse order and nobody
changes state. Going down (deactivate, cleanup, shutdown) the group stops starting steps
and waits for those in progress, in every thread; then the followers make it in reverse
order and the leader last, and the group goes down whoever refuses: a refusal is said, it
does not leave part of the group behind. No code for a transition runs during a step of
the group. Code that tries to change its own group (another transition, a new member) is
told no; a member dropped from it is left out at once. A transition can also be made by
hand while no run drives the group: `system.transition('configure', on_transition)`, or
`transition('configure')` with the component's own `on_transition` (a method of its class, or
what was given to it). Made before a run, the run goes on from where they left it, up to its
start state and never back down (design 9.11).
`lifecycle_group_py` in `crom_examples` is a complete program.

### Activities and `crom.run`

A component can run more than one step, each at its own pace, in threads CROM makes. Each
one is an **activity**: a step and when it runs. `crom.run` runs every activity of the
components it is given (D-161):

```python
class MyNode(crom.Component):
    def __init__(self):
        super().__init__('my_node')
        self.activity('count', self.count, hz=10.0)
        self.activity('report', self.report, period=1.0)

    def count(self, cycle):
        ...

    def report(self, cycle):
        ...

reports = crom.run(MyNode())   # two threads, one life cycle; Ctrl-C stops them in order
```

The component keeps every activity it makes: keeping what `activity` returns is optional.
The step is any callable that takes the cycle; a component that is not a class makes them
the same way: `robot.activity('drive', drive, hz=20.0, inputs=[scan])`. Nobody writes a
thread, a lock or a barrier.

The ports of an activity are known before it runs. `inputs=[...]` are those whose picture
each cycle takes when it begins (topics, `Shared` readers, `Mailbox` receivers), and
`outputs=[...]` those its step writes (outputs, `Shared` writers, `Mailbox` senders); both
become the activity's own. With a single activity, nothing is named: every input and output of its component is its own; with several, each names the outputs it writes. A mailbox or a shared value is not of a component: the activity that uses it names it. While it runs, its outputs are written from its step only
(`crom.Status.ACTIVITY` otherwise), and its inputs show, during each step, what their topics
held when its cycle began.

`crom.run(*things)` takes components, activities of the process and chains. It runs them
until one ends (`cycle.stop()`, an exception, the component shut down, Ctrl-C): the others
end with it (`crom.Stop.TOGETHER`), and an exception of a step leaves `crom.run` as it was
raised, once everything stopped. A component with no activity stays alive until the run is
ended: in the graph, answering its services. `reports.activities` has one report per
activity (those the components kept first, in the order they were made), and
`reports.chains` one `(whole, stages)` per chain. `run_activities.py` in `crom_examples` is a
complete program.

The thread that calls `crom.run` drives the life cycle of each component and applies its
parameters, with no step in progress. A component says the state it starts in and its code
for the transitions before the run:

```python
camera.start_in('unconfigured')                # 'active' by default
camera.on_transition = lambda name: name != 'configure' or open_the_device()
crom.run(camera, detector, tracker)            # several components, each with its life cycle
```

A class defines `on_transition(self, name)` instead. `False` refuses a transition; an
exception fails it (error processing) and leaves the run. Several components run in one `crom.run`, each with
its own life cycle, or one for all of them with `follow` (the leader must be in the run
too). An activity given to the run must be of one of its components.

Without a component, for a program of ROS 2 (`rclpy`) that only wants schedules and
deadlines for some of its code: `crom.activity('control', step, period=0.002)` makes an
activity of the component of the process (it takes the keywords of `Component.activity`),
`crom.run(control, plan)` runs them, `crom.set_on_transition(code)` (also a decorator) is
the code of that component for its transitions, `crom.start_in('inactive')` (before the
run; `'finalized'` is refused) the state it starts in, and `crom.now()` is the clock of the
domain. A run takes either components or activities of the process: mixing them is
`crom.Status.ARGUMENT`. That component is one per process, called as the script (`/run_process_py` for
the script `run_process_py`); CROM sees it, ROS 2 does not. `run_process.py` and `ros2_with_crom.py` in
`crom_examples` are complete programs.

### ROS 2 and CROM in one program: `crom_ros2.rclpy`

The package `crom_ros2` joins CROM and `rclpy` (D-178), and is the only part of CROM that
imports it:

```python
from crom_ros2 import rclpy as crom_rclpy

crom_rclpy.init()                         # crom.init and rclpy.init: CROM keeps Ctrl-C, ROS 2 gets --ros-args
node = rclpy.create_node('motor_bridge')
control = crom.activity('control', step, period=0.002)
crom_rclpy.run(control, report, node)     # until Ctrl-C: activities, then ROS 2, stop in order
crom_rclpy.run(robot, node, executor)     # components, nodes and executors, in any order
crom_rclpy.run(control, crom_rclpy.spin_at(node, hz=100.0))   # callbacks in turns
```

- `run(*things)` takes, mixed, what `crom.run` takes (components, activities, chains) and
  ROS 2 nodes and executors. Loose nodes go to one `SingleThreadedExecutor` it makes; each
  executor spins in an **event loop** of CROM: a thread of the run with no schedule and no
  life cycle, which `crom ps` shows as `serving` (`/ros2_with_crom_py:rclpy`). A callback
  runs when its message comes, not at the next poll: the executor waits without the GIL. When the run ends the
  activities stop first, then each executor is told to stop and waited for: no callback
  runs after `run` returns. What a callback raises leaves `run`. It returns CROM's reports.
- **Life cycles stay apart**: `crom lifecycle set /program deactivate` stops CROM's
  activities, never ROS 2's callbacks.
- `spin_at(node_or_executor, **schedule)` (the keywords of `crom.activity`) is the explicit
  option: an activity of the process that runs the ready callbacks in each of its turns,
  never outside them; it follows the life cycle of the process.
- ROS 2 is shut down when a run ends with CROM stopped (Ctrl-C, `crom.shutdown()`), or when
  the program exits.

### Waking on data, on requests and on triggers

An activity runs by its clock (`hz` or `period`), and can also run as soon as something
happens. Its thread sleeps until then. A component that runs in one way says the same with
`self.schedule(...)` in its `__init__` (D-174): `self.schedule(on_new_data=self.chatter)`.

```python
self.activity('listen', self.listen, on_new_data=[self.chatter])          # no clock
self.activity('control', self.control, hz=10.0, on_new_data=[self.scan], at_most=100.0)
self.activity('answer', self.answer, on_request=[self.service])           # no clock
```

- **On new data** of the inputs in `on_new_data` (D-156); they become the activity's own.
- **On a request** to a server in `on_request` (a service or an action server).
- **On a trigger** another activity raises, in any thread: a trigger of the component.
- **On data it does not own** (D-162): `on_new_data_of=[scan]` wakes it on inputs another
  part of the program reads (it follows them when they move), and `on_topics=['/scan']` on
  topics by name, without reading them. A `GenericIn` (and a `GenericOut` among the
  `outputs`) is a port as any other in a schedule.

`hz_from=f` is its rate, asked of `f` each time the component becomes active (D-147): its
`hz` is then the most often it runs. A step given to `run()` wakes on its own inputs and
servers too (`on_new_data`, `on_request`: it runs as an activity of one step);
`on_new_data_of`, `on_topics` and `hz_from` are of an activity or a schedule.

```python
class Planner(crom.Component):
    def __init__(self):
        super().__init__('planner')
        self.path_ready = self.trigger('path_ready')
        self.activity('plan', self.plan, hz=2.0, raises=[self.path_ready])
        self.activity('follow', self.follow, on=[self.path_ready])

    def plan(self, cycle):
        if new_path():
            self.path_ready.raise_()

    def follow(self, cycle):
        ...
```

With no `hz` or `period`, an activity runs only for what wakes it (it has no period: the
core looks between wake-ups at a pace of its own); with one, also by its clock, whose
instants stay where they were. Only a step that names a trigger in `raises`
raises it (`crom.Status.ARGUMENT` anywhere else); the run refuses a trigger that nobody
raises or nobody runs on. A step of a chain can raise a trigger of its component too
(`raises=[...]` of `Chain.add`), and an activity run on it. `at_most` (hertz) is the most
runs per second for what wakes it, besides those of the clock (turned into a time and checked
by the core: from one a day to 1e9): what comes sooner waits, and several that wait are one run. `listener_py`, `add_two_ints_server_py`
and `run_trigger_between_py` in `crom_examples` are complete programs.

### In the calling thread

A step that must run in the main thread (a graphics toolkit) says so:

```python
self.activity('draw', self.draw, hz=30.0, in_calling_thread=True)
self.activity('record', self.record, hz=5.0)        # a thread of CROM
```

The thread that calls `crom.run` then runs its steps, and makes the transitions between
them. A run of a single activity runs it there without asking. At most one activity or chain
of a run says it: two are refused before anything runs. `run_calling_thread_py` in
`crom_examples` is a complete program.

### Chains: steps of several components in one thread

```python
chain = crom.Chain('pipeline', hz=20.0)
chain.add(sensor, read)
chain.add(filter_, pass_on, inputs=[raw_in])
chain.add(controller, decide, inputs=[filtered_in])
whole, stages = chain.run_alone()                   # or crom.run(system, chain)
```

A chain is an activity with steps of several components, run in the order they were added,
in one thread. A component takes the picture of its inputs right before its own step: it
works on what the components before it published in this same cycle. Each one keeps its
freshness contracts (its step is held if they do not hold; the others still run), its
counters (`stages`, in order) and its line in `crom ps` and `crom trace`. `crom.Chain` takes
`hz` or `period`, `deadline`, `max_cycles` and `in_calling_thread`; `add` returns the chain,
so calls can follow one another. What a chain is given becomes its own. `run_alone()` runs it
in the calling thread, with nothing else; in `crom.run` it runs in a thread of its own next
to the activities, with the same life cycles and the same end. `chain_pipeline.py` (a chain run
alone), `chain_on_ports.py` (a chain and a component that declares its schedule, in one run)
and `run_reconfigure.py` (a chain at 100 Hz with a step at a rate of its own) in
`crom_examples` are complete programs.

`add` says more about a step with keywords (`on_request=True`: it also runs as soon as a
server among its ports is asked):

```python
chain.add(controller, command, inputs=[scan], hz=30.0)             # its own rate
chain.add(planner, plan, inputs=[map_], period=0.5, deadline=0.2)
chain.add(controller, command, inputs=[scan], cycle='fast', hz=50.0)
chain.add(driver, work, on_transition=ready, start='inactive')
```

A component with a rate of its own (`hz` or `period`) runs in the first cycle of the chain
at or after each of its own instants, without drift, instead of in every one: thirty times
per second in a chain at fifty is thirty times per second. It cannot be more often than the
chain. `deadline` is how long after the start of the cycle of the chain it may end (by
default, the deadline of the chain). With `on_transition`, in a cycle of the chain a
component is first taken through the transitions asked of it, and then its step runs, if it
is active.

`cycle` runs the step in cycles of the component besides its main ones, each with a name,
its rate and its thread: `/component:name` in `crom ps` and `crom trace`. So a component has
a fast part in a chain and a slow one in an activity. The run drives the main cycles of the
components it is given, so a step of one of them runs in cycles with a name. The component
has one life cycle: its main cycles take it through it, and the others follow. The
parameters are served by the main cycles. `component.tf('fast')` is the picture of the
frames those cycles keep.

A step also runs when a step before it asks, with a trigger of the chain:

```python
news = fast.trigger('news')

def read(cycle):
    if scan.updated():
        news.raise_()                            # only in the step that declared it

fast.add(sensors, read, [scan], raises=[news])
fast.add(localizer, predict, hz=50.0, on=[news], at_most=100.0)
```

A step runs by its rate, or in the cycle in which a step before it raises a trigger it
listens to (`on`): in the same cycle, in order, with its next cycle by the clock a whole
period later. Nothing else raises a trigger, and `raise_()` outside the step that declared
it (`raises`) is `crom.Status.ARGUMENT`. `at_most` (hertz) is the most often the step runs:
a trigger that comes sooner waits for the first cycle that is not. What cannot work is
refused when the step is added or when the chain runs. In `crom trace`, a cycle run for a
trigger is marked `triggered` and a trigger that waited `deferred`.

```python
scans = fast.trigger_on('scans', ['/scan', '/imu'])  # a crom.DataTrigger, raised by the core

def perceive(cycle):
    if scans.has_new('/scan'):                       # or has_new(0), fired()
        ...

fast.add(perception, perceive, [scan], on=[scans], at_most=50.0)
fast.add(sensors, read, [scan, imu], on_new_data=True)   # on its own inputs
```

A step can also run **as soon as new data comes** (D-156), also between the cycles of its
chain, which wakes up for it: a trigger the core raises when a sample arrives on its
topics, or the data of the step's own inputs. A cycle woken by data runs only the steps
that listen; the others wait for the clock, whose instants stay where they were. For data,
`at_most` bounds the runs for data, besides those of the clock (so it may be more often than
the chain); without it, as many runs for data as the chain has cycles. A step woken by requests
without `at_most` serves each request as it comes (D-181), not once per cycle of the chain;
`crom check` cannot bound it (unknown) until it says `at_most`. In the step,
`fired` and `has_new` say whether, and on which topic, there is data the step has not had
since its last run. The topics are watched without reading them: a watcher in the slot's
table of readers, which the writer wakes and nobody counts as a reader. `chain_on_data` in
`crom_examples` is a complete program.

**On inputs, not names** (D-162): a trigger on the inputs themselves follows them when they
move to another topic (`crom remap`, or the program), and does not own them: they go on
being read wherever the program keeps them. It may be made with none and be given them
later, from any thread, with `watch`: for inputs made when a component configures, given
them then, other ones after a new configuration, and none when they go. Its chain takes
their topics between its cycles; the places of `has_new` are those of the last list.

```python
sensor_data = rt.trigger_on_ports('sensor_data', [])   # none yet
sensor_data.watch([scan, imu])                          # when the inputs are made (configure)
sensor_data.watch([])                                   # before they go (cleanup)
```

`chain_on_ports.py` in `crom_examples` is a complete program: a step woken by inputs it does
not own, which keeps waking for one the step moves to another topic.

### Configuring again without ending the run

A component that configures itself again does not end its run. `component.when_quiet(work)` leaves work
to be done a moment later by the thread that drives the life cycle, with no step in progress
in any cycle of the component or of its group, and never waits: it can be asked in a step.
Inside, the transitions of the group are made by hand and parameters set; what is asked from
outside meanwhile (`crom lifecycle set`) waits for it, and nothing is lost. An error of the
work ends the run. A rate that is part of the configuration is given as a function:
`hz=f` and `at_most=f` of a step of a chain are asked each time the component becomes active,
before its first step, and one that cannot be ends the run. The rate of a chain itself does
not change while it runs. A step sees what its chain has counted so far in
`cycle.deadline_misses` and `cycle.skipped`.

```python
rt.add(planner, plan, hz=planner_rate.get)

def configure_again():
    robot.transition('deactivate')
    planner_rate.set(20.0)
    robot.transition('activate')

robot.when_quiet(configure_again)
```

`run_reconfigure.py` in `crom_examples` is a complete program.

`component.in_quiet(work, timeout)` asks for the work as `when_quiet` does and waits for it,
from outside the run (D-180): it returns what `work()` returns and raises what it raises. It is
code of the transitions of the component, in whatever state it is. While no run drives the
group it runs at once in the calling thread. A `crom.Error`: `Status.CLOSED` if the run ends
before it ran, `Status.UNANSWERED` if it did not start within `timeout` seconds (then it never
runs; begun, it is waited for to its end), `Status.ACTIVITY` from a step of the group,
`Status.WOULD_BLOCK` from another step or from the thread that does the work of the group while
it is busy elsewhere (it could never start). In code for the transitions of the group, which
holds it, it runs at once.

```python
state = robot.in_quiet(lambda: robot.state, 1.0)
```

### Between activities, without locks

```python
speed = crom.Shared('speed')                            # the latest value, of anything
notices = crom.Mailbox('notices', 8)                    # notices, in order, 8 at a time
writer, reader = speed.writer(), speed.reader()         # writer.publish(value); reader.get() (None before the first)
sender, receiver = notices.sender(), notices.receiver() # sender.send(value) is False when full; receiver.drain()
```

`Shared` is the latest state of something: one writer, up to 16 readers, nobody waits, and a
reader sees one value for the whole step. `Mailbox` carries notices: anybody sends, and the
one that holds the receiver takes them in order, each once.

The values are anything, and stay in the program as they are: what a reader gets is the
object that was published, which nobody should change afterwards (publish a new one).
`reader.seq` says whether there is a value when `None` is one.

With a message type they are encoded instead, and only messages of that type are taken:
`crom.Shared('speed', Twist)`, `crom.Mailbox('notices', String, 8, size=64)`. Their memory
is then taken when they are made: every message of the type fits; a type without a largest
message (a string or a sequence without a bound) needs `capacity`/`size` in bytes, and the
error says so; a value that does not fit is `crom.Status.TOO_LARGE` and changes nothing.

There is no `Guarded` (large state shared in place, with priority inheritance) in Python:
its own lock already serializes everything, so activities share a plain object. Nor real
time, so `on_alloc` and allocation watching do not apply (`report.allocations` is 0).

## What holds whatever the order (D-179)

- Ports given to a schedule, an activity or a chain are kept and found when the run starts;
  one closed before is an error that names the activity, the component and the port.
- `RunReport.name` says what ran.
- Periodic activities of one run share its origin; `offset=0.05` places one 50 ms after.
  Python has no real time, so no priority.
- `on_new_data=[receiver]` runs an activity on every message of a mailbox.
- A `Cycle` kept after its step refuses `stop()` and `span()`.
- `crom.run(loggers, chain)`: lists and tuples, mixed.
- `message.header.stamp = cycle.now` and `crom.Time(message.header.stamp)` (also
  `crom.Duration`).

## Actions

```python
Fibonacci = crom.action('example_interfaces/action/Fibonacci')

# A server, one goal at a time: its step asks for the goal and works on it.
fibonacci = component.serve_action(Fibonacci, '/fibonacci', accept=lambda goal: goal.order >= 0)

def step(cycle):
    goal = fibonacci.goal()
    if goal is None:
        return
    if fibonacci.started:
        ...                              # a new goal: start from scratch
    if fibonacci.stop_requested():
        fibonacci.canceled(so_far)
    elif done:
        fibonacci.succeed(result)
    else:
        fibonacci.feedback(news)
```

```python
fibonacci = component.action_client(Fibonacci, '/fibonacci')
# One call, in a program without a cycle:
outcome = fibonacci.ask(Fibonacci.Goal(order=10), news=print)   # outcome.status, outcome.result

# In a step, which must not wait: send, and look in the cycles that follow.
fibonacci.send(Fibonacci.Goal(order=10))
news = fibonacci.feedback()          # the latest news, or None
outcome = fibonacci.result()         # how it ended, or None until it has
fibonacci.stop()                     # ask the server to stop

# In a program without a cycle that follows the goal itself: sleep until something happens.
fibonacci.send(Fibonacci.Goal(order=10))
while (outcome := fibonacci.result()) is None:
    fibonacci.wait(1.0)              # True if news or the end may have come
```

There is nothing to keep track of: no goal handles, no callbacks, no thread. `goal()` is
also what attends whoever asks for results or asks to stop: call it in every step.
`when_busy` is what happens to a goal that arrives while another is pursued: `'replace'`
(the default: `stop_requested()` tells), `'queue'` or `'reject'`. The core offers the goals
asked for to `accept`: a goal it cannot read, or on which `accept` raises, is refused, the
next ones are still judged, and the first exception is raised by `goal()` (a goal taken
meanwhile comes with the next `goal()`, `started` true). A client's `wait(timeout)` is one
wait of the core, outside a step (`Status.WOULD_BLOCK` inside one). `outcome.status` is
`'succeeded'`, `'canceled'` or `'aborted'`. `ask` raises a `crom.Error`
(`Status.UNANSWERED`) if nobody serves, the goal is not taken, or it does not end in time,
and is refused inside a step (`Status.WOULD_BLOCK`). `fibonacci_action_server.py` and
`fibonacci_action_client.py` in `crom_examples` are complete programs.

A server that pursues **several goals at once** has them by name (16 bytes):
`component.serve_action_goals(Fibonacci, '/fibonacci')` gives a `GoalsServer` with
`take_goal()` (``(goal_id, goal)`` or `None`, to `accept(goal_id)` or `reject(goal_id)`),
`take_cancel()`, `pursued()`, `status(goal_id)` and `feedback`, `succeed`, `abort`,
`canceled`, each with the name of the goal first.

## Time

`component.now()` and, inside a step, `cycle.now` (the same for the whole step) are
the time of the domain: the clock of the system, or what a simulator or a recording that
is played back say, for every component at once. What is published is stamped with it,
cycles are its instants and freshness is judged by it; nothing has to be set in the
component.

When the time of the domain starts again (another source, or a jump back: a simulator that
restarts, a recording played from its start), `cycle.time_reset` is true in the next step:
what the step keeps with stamps of the time before is of another time.

## Transforms: TF

```python
# Telling where frames are.
told = component.tf_broadcaster()
# Fixed, for real-time readers of /tf (D-177): its messages must fit.
fixed = component.tf_broadcaster(crom.Options(capacity=4096, fixed=True))
told.send_static('base_link', 'laser', crom.Transform.from_translation(0.2, 0.0, 0.3))  # once

# Asking.
tf = component.tf()

def step(cycle):
    told.send('odom', 'base_link', cycle.now, crom.Transform.from_xy_yaw(x, y, yaw))
    found = tf.at('map', 'laser', cycle.now)
    if found is None:
        ...  # tf.why says what is missing: ask again in the next cycle
    else:
        ...  # found.transform, found.stamp, found.extrapolated
```

`tf.at(target, source, when)` is what takes data in `source` to `target` at an instant,
interpolated between the two transforms that surround it, as `tf2` does; `tf.latest(target,
source)` is the latest there is; `tf.at_through(...)` goes through a frame that does not
move, for "where is now what I saw then". They return `None` when the transform is not
known, which is not an error, and `tf.why` says what is missing: what the last lookup of
this thread was told, as in C++, so two activities never overwrite it. An instant of zero asks for
the latest, as in `tf2`. `crom.Transform` has `translation` and `rotation` (x, y, z, w),
`then`, `inverse`, `apply` (a point), `rotate` (a vector: turned, not moved), `yaw`,
`from_translation` and `from_xy_yaw`.

As with `tf2`, transforms are multiplied, and they move the types of `geometry_msgs`:

```python
robot = tf.latest('world', 'robot')           # a StampedTransform, or None
to_world = robot.transform * laser_in_robot   # composition: a * b is a after b
ahead = robot.transform * (1.0, 0.0, 0.0)     # a point (x, y, z)
goal_in_world = robot.transform * goal        # a Pose, Point, Vector3 (only turned), Quaternion,
                                              # Transform, Wrench or PoseWithCovariance
                                              # (its covariance turned), of CROM or of rclpy
seen = tf.transform(point_stamped, 'map')     # a stamped one: by the transform at its header
                                              # (frame_id, stamp; zero, the latest), never waiting
v = tf.lookup_velocity('base_link', 'odom', cycle.now, 0.1)  # v.linear, v.angular, v.stamp
```

`*` is the operator of `tf2`'s C++ (`tf2::Transform`, KDL) and of PyKDL; there is no `@`, one
operator for one thing. `tf.transform(msg, target)` moves `PointStamped`, `PoseStamped`,
`Vector3Stamped`, `QuaternionStamped`, `TransformStamped`, `WrenchStamped` and
`PoseWithCovarianceStamped`: a copy that says `target` and the instant of the transform used,
or `None` with `tf.why`. `tf.lookup_velocity(tracking, observation, time, averaging,
reference=None, point=(0, 0, 0), point_frame=None)` is `tf2`'s `lookupVelocity`, its window
included; it gives what `tf2` documents (the velocity of the point, in `reference`), which
`tf2`'s own formula does not for a frame that turns (design 14.9).

A lookup never waits. `run` takes in what arrived when each cycle begins, and the picture
holds still during the step; so does an activity, for the component's buffer (`tf()`) and its
own (`tf('name')`): with two activities, each sees what its cycle took when it began, whatever
the other takes in meanwhile (`tf_activities_py` in `crom_examples`). A program with a loop of
its own calls `tf.update()`. A
little ahead of the latest transform a lookup is answered by going on at the speed the
frames had (`found.extrapolated` tells): 50 ms, or one and a half times the usual interval
between the transforms of the slowest frame on the way if that is further (75 ms for a
frame told at 20 Hz). `tf.set_future_extrapolation(seconds)` changes the 50 ms, and zero
turns it off; `set_extrapolation_window` is the stretch of the past the speed
is measured over, and `set_cache` how long transforms are kept (ten seconds).
`tf.set(parent, child, stamp, transform)` and `tf.set_static(..)` tell this buffer, and
nobody else, what its component already knows, before it comes back on `/tf`.
`tf_broadcaster.py` and `tf_listener.py` in `crom_examples` are complete programs.

## Parameters

```python
max_speed = component.param(
    'max_speed', 1.0, description='How fast to go, in m/s', range=(0.0, 2.0))
label = component.param('label', 'Cruising')
wheels = component.param('wheels', 4, read_only=True)

def step(cycle):
    if max_speed.updated():       # it changed since the last get()
        ...
    limit = max_speed.get()
```

The default fixes the type: a `bool`, an `int`, a `float`, a `str`, `bytes`, or a list of
bools, ints, floats or strs (`type='double_array'` says it for a default that cannot, like
an empty list). The value is the default unless one is given on the command line
(`--ros-args -p max_speed:=0.5`, or `--ros-args --params-file robot.yaml` with a parameter file of ROS 2). `required=True` is a parameter with no value of its own: one
must be given from outside, or the component is not made (`crom check` says it before). A
value that breaks what was declared (another type, out
of `range`, a change to a `read_only` parameter) is refused: at the declaration and in
`set()` it is a `crom.Error`, from outside the one who asked is told why. Changes from
outside are applied between cycles by `run()`; a component with a loop of its own calls
`component.serve_parameters()` there. Declaring a parameter again the same way gives another
handle of it, with the value it has now. `component.param_given(name)` tells whether a value
was given from outside. `component.param_names()` lists what was declared and
`component.param_values()` gives every parameter with its value now, as a `dict`: the whole
configuration of a component, to show it, save it or sign it.
`component.freeze_parameters(reason)` refuses from then on every change, from outside or
from inside, saying `reason` (parameters are still read, and new ones declared), until
`component.unfreeze_parameters()`. And `crom.Component(name, arguments=[...])` makes a component with
a command line of its own. `params.py` in `crom_examples` is a complete program.

## Messages for people

```python
component.info('ready')
component.warn(f'the map is {age} s old')
```

`debug`, `info`, `warn`, `error` and `fatal` (or `log(level, text)`) print on the standard
error of the program, in the format of ROS 2, and publish on `/rosout`. Messages below
`info` are left out unless `set_log_level('debug')` or `CROM_LOG_LEVEL` says otherwise.
They never wait for the console (D-186).

`crom.info('...')` (and `crom.debug`, `warn`, `error`, `fatal`, `crom.log(level, text)`,
`crom.set_log_level`), module functions, say it as the component of the process (D-124), for a program without a component of its own: a
step of an activity of the process, a callback, main. The same line with the name of the
program, on the console, in the black box and on `/rosout`, as the node named after the
program (D-189).

## Events: outputs that keep their messages

```python
events = component.connect_out(Event, '/events', crom.Options(history=32))
```

With `history`, the output keeps its last messages and `drain()` on any input of the topic
returns every one of them, oldest first. Without it a topic holds its latest value only.

## Services

```python
AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')

# A server: its step answers what arrived.
service = component.serve(AddTwoInts, '/add_two_ints')
component.run(
    lambda cycle: service.serve(lambda request: AddTwoInts.Response(sum=request.a + request.b)),
    hz=100.0)
```

```python
# A client: ask now, look for the answer later.
service = component.client(AddTwoInts, '/add_two_ints')
number = service.call(AddTwoInts.Request(a=2, b=3))
# ...in a later cycle:
answer = service.take()             # (number, response), or None

# Or, in a program that may block, one call: it waits for the server, asks, and returns
# the answer (a crom.Error with Status.UNANSWERED says what was missing).
response = service.ask(AddTwoInts.Request(a=2, b=3))               # crom.service_timeout() (5 s) by default

# In a step, which must not wait: ask in one cycle, look in the ones that follow.
service.call(AddTwoInts.Request(a=2, b=3))
response = service.answer()         # the answer to the last request, once; None until then
```

Inside a step, `ask`, `call_wait` and `wait` are refused (`crom.Status.WOULD_BLOCK`), and
nothing is sent: a step has a pace to keep, and a slow server must not take it away.

`crom.service()` gives the type of a service, with its `Request` and `Response` classes.

There are no callbacks. `Server.serve` answers every request that arrived, in order;
`take` and `reply` do it one at a time, for a server that answers later (the `crom.Ticket`
of a request goes with its answer). `serve` hands the requests to the core, which answers
them with what the code returns: if the answer of one request raises, or a request cannot
be read, that request gets no answer, the others are answered, and at the end the first
exception of the code is raised, or else a `crom.Error` (`Status.MESSAGE`) for a request
that could not be read. The code must not use its own server (`Status.WOULD_BLOCK`).
`Client.server_ready()` tells whether somebody serves: a request made while nobody does is
asked to nobody, and a server does not do what was asked before it started. Every client
gets only its own answers. A loss is never silent (D-171): answers overwritten before the
client took them, or requests its server lost because it called faster than the server took
them (`Options.history` of the client), make `take` raise `Status.LOST` once for each loss (an answer
that came after it may be given first); `server.lost` and `client.lost` count them (`greedy_client.py` in
`crom_examples`). `Options.capacity` is the largest request and the largest
response. A server with no rate of its own waits for its requests:
`while crom.ok(): if service.wait(1.0): service.serve(add)` (refused inside a step, which
looks with `serve`). An activity that only serves wakes when it is asked:
`self.activity('answer', self.answer, on_request=[self.service])`.
`add_two_ints_server.py` (a class) and `add_two_ints_client.py` in `crom_examples` are
complete programs.

## Rewiring from outside: `crom.remote`

For a program that rewires others while they run (a GUI, a supervisor), what `crom remap`
does: `crom.remote.ports()` (each component and its ports: declared, current, type,
and `kind`: `'in'`, `'out'`, `'server'`, `'client'`, `'action_server'` or `'action_client'`;
a service or an action moves as one),
`crom.remote.remap(node, {port: topic}, when_ready=None, timeout=5.0)` and
`crom.remote.reset(node)`. A component of another machine is reached through the daemons, named `machine:/node` if it is not on this one only. All or nothing; a failure is a `crom.Error` that says why.
`crom.remote.check(node, {port: topic})` says what a remap would do, without doing it: the
same checks, where the component runs (`it would not be done: ...` if one fails); a remap
checks again. Example: `system_switchboard_py`, which checks its whole plan before it changes
anything.

## The clock of the domain from outside: `crom.clock`

```python
crom.clock.pin('sim')                # what crom clock pin does
crom.clock.pinned()                  # 'sim', or None
crom.clock.unpin()
before, after = crom.clock.restart()  # crom fault clock reset: the epochs
```

A pin lasts while the daemon of the domain lives (an error without one): `system`, `sim`, `gazebo` or `gazebo <world>`. Restarting the time is for a clock left behind: refused while a source holds it, and in a domain sealed without `faults: allowed`. The domain is the one of `ROS_DOMAIN_ID` and `CROM_SHM_DIR`. Example: `system_clock_pin_py`.

## Modes of the system: `component.modes()`

`modes = component.modes()` before the component runs (`machine='robot'` for another
machine): a `crom.modes.Modes`. `names()`, `current()`, `status()` and `history()` ask the
daemon: outside a step. `modes.set('degraded')` never waits, inside a step too
(`set('degraded', 'why')` says why, for the log): a `ModeRequest`, whose `outcome()` is `None`
while the change is made and then an `Outcome` (`reached`, or `now`, `why` and `how`:
`'failed'`, `'withdrawn'` when a transition will never be made, `'in_progress'` when it is
still being made, or `'superseded'`); `wait(seconds)` outside a step. A step reads
`cycle.mode_changed`, true in its first step after the system reached another mode;
`component.mode_epoch()` outside. Failures are `crom.Error`
with `crom.Status.MODE`. Example: `system_mode_manager_py`.

## Topics by the name of their type: CDR bytes

```python
scan = component.connect_in_generic('/scan', 'sensor_msgs/msg/LaserScan')
copy = component.connect_out_generic('/scan_copy', 'sensor_msgs/msg/LaserScan')
for data, info in scan.drain():      # bytes, header included
    copy.set(data)
```

For a bridge or a recorder: any type installed, without a class for it. `set` refuses bytes that
do not start with a little-endian CDR header (`crom.Status.ARGUMENT`, said by the core, as in
every language) and publishes nothing. `wait(timeout)` sleeps until something new is
there, outside a step. `ros2_raw_relay_py` in `crom_examples` is a complete program.

```python
text = crom.type_definition('sensor_msgs/msg/LaserScan')   # as ROS 2 bags keep it
installed = crom.installed_types()   # {'version': 1, 'interfaces': [...], 'types': [...]}
```

The types installed and the text of one, with the types it contains (what MCAP keeps):
what a recorder needs. A type not installed is `crom.Status.TYPE`; a part of a service or
action has no text of its own (`crom.Status.ARGUMENT`). Example: `system_type_info_py`.

## The system as `crom` sees it

```python
topics = component.system_view('topic list')          # read: a dict
info = component.system_view('topic info', '/scan')
top = component.system_watch()                       # `crom top --json`
changed = top.look()
the_map = component.system_watch()                   # a watch for the map
graph = the_map.graph()                              # `crom graph --json`, with rates
costs = component.system_watch()                     # a watch for usage
used = costs.usage()                                 # `crom usage --json`, with rates
```

What `crom ps`, `crom graph`, `crom topic list`, `crom topic info`, `crom node list`, `crom service list`, `crom action list`, `crom clock` and `crom lifecycle list|get` say, as their `--json` says it (the same text, with its "version"; its types in TypeScript are in `@crom/types`), comes from the core, so that a tool written in any language sees the system as `crom` does. The other machines of the domain are asked: outside a step. `system_look_around` in `crom_examples` is a complete program. What each machine, process and cycle costs comes the same way, look after look (`crom usage --json`, D-154): rates from the second look, `null` on the first; `system_usage_watch` in `crom_examples` is a complete program.

A tool that looks without being a component uses the functions of the module: `crom.system_view('topic list')` and `crom.system_watch()`, of the domain of the environment; one that also changes things, `crom.system_manager()` (transitions, parameters, `system_view('param describe', node)`) and `crom.system_modes()`, audited for its actor (`CROM_ACTOR`) (see [Extending crom](extending.md)).

## Other components, seen and asked

`component.observe('/pilot')` gives a `crom.manage.ComponentView` (`state`, `cause`, `stuck`,
`pid`, `cycles`); `component.topic_watch('/scan').look()` a `TopicView` (`writers`, `hz` since
the look before, `age`, `size`), without subscribing. Both outside a step.
`component.manager(timeout=5.0)` (before the component runs) asks without waiting:
`transition('/pilot', 'deactivate')` or `set_parameters('/pilot', {'max_speed': 0.3})` give
an `AskedRequest`, whose `outcome()` is `None` while it is made and then an `Asked` (`done`,
or `how` and `why`); `wait(seconds)` outside a step.
`system_view(what)` of the manager asks what `crom <what> --json` says (`"graph"`, `"node list"`,
`"topic info"` with its topic...) without waiting either (D-151): a step that watches the system
asks in one cycle and looks at `outcome().told` in a later one.

## Lifetime and threads

Components, inputs and outputs are released when they are no longer referenced, with
`close()`, or at the end of a `with` block. Using one after closing it is a `crom.Error`.
Inputs and outputs keep working after their component is closed.

An object is used by one thread at a time; different objects may be used from different
threads. Waiting does not hold the interpreter: other threads run, and Ctrl-C is answered.

## `crom.Rate`

`crom.Rate(100.0)` (hertz) or `crom.Rate(period=0.01)`. `sleep()` waits until the next tick
without drift; `missed` counts the ticks it could not keep.

`crom.Throttle(period)` lets something through at most once per period: `if rarely():`,
for a message a loop would otherwise repeat in every turn. The first time goes through.

## Who did what

Every change a program asks of a running system (rewiring, transitions, parameters, modes,
the clock, faults) is written where it is asked and where it is made, with the process
that asked: [`crom audit`](cli.md#crom-audit) shows it. A program that acts for somebody
says who with `CROM_ACTOR=crom-web:alice` in its environment.
