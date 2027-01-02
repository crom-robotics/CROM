# Rust API

The `crom` crate. Everything returns `Result<_, crom::Error>`.

## A talker and a listener

```rust
use crom::{Component, Rate};
use example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut component = Component::new("talker")?;
    let mut chatter = component.connect_out::<msg::String>("/chatter")?;
    let mut rate = Rate::new(1.0);
    let mut count = 0u64;
    while crom::ok() {
        count += 1;
        chatter.set(&msg::String { data: format!("Hello World: {count}") })?;
        rate.sleep();
    }
    Ok(())
}
```

```rust
use crom::Component;
use example_interfaces::msg;
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut component = Component::new("listener")?;
    let mut chatter = component.connect_in::<msg::String>("/chatter")?;
    while crom::ok() {
        // Asleep until a message comes, at most a second.
        if chatter.wait(Duration::from_secs(1))? {
            chatter.drain(|message, _| println!("I heard: [{}]", message.data))?;
        }
    }
    Ok(())
}
```

## Starting, stopping and errors

A program starts and ends as in ROS 2: `crom::init()` first, then work while `crom::ok()`.

- **`crom::init()`** takes SIGINT (Ctrl-C) and SIGTERM (what systemd, `crom deploy stop`
  and `kill` send) for an orderly stop. `crom::init_with(args)` also gives the components a
  command line of their own instead of that of the process (`--ros-args -r __node:=other`,
  `-p name:=value`). Both are optional and may be called again: without them, the first
  `crom::ok()` takes the signals.
- **`crom::ok()`** is true until something asks the program to stop. It is one atomic load:
  call it as often as you like, in a real-time loop too.
- **What asks for a stop.** The first SIGINT or SIGTERM: the loop sees `ok()` false at its
  next turn, and every wait of CROM (`Rate::sleep`, a client waiting for its answer, a run
  between two cycles) wakes at once. A **second** signal ends the process at once: the way
  out of a program that does not look at `ok()`. And `crom::shutdown("reason")` from the
  program itself, from any thread.
- **`crom::why()`** says what stopped it: `None`, or `Some(crom::Why::Signal(2))` (SIGINT;
  15 is SIGTERM) or `Some(crom::Why::Requested(reason))`. It is `Display`: `SIGINT
  (Ctrl-C)`, `asked by the program: reason`. The first cause stays.
- **Runs.** `component.run(...)` and `crom::run(...)` end in order with the same signals
  (`Stop::Shutdown`) and leave `ok()` false. A step that calls `ctx.stop()` ends its run
  alone: that does not stop the program.

```rust
crom::init();
while crom::ok() {
    if battery_low() {
        crom::shutdown("battery low");
    }
    rate.sleep();
}
println!("stopped: {}", crom::why().map(|w| w.to_string()).unwrap_or_default());
```

**Errors** are values (`Result<_, crom::Error>`): `main` returns one, and `?` takes it out.
Rust says it as `Error: ...` with code 1; there is nothing to hook.

**Panics.** CROM does not panic on what it is given, or on what it finds: anything that can go
wrong is an `Error`, and what would be an internal invariant is written so that it cannot
fail. The CI checks it (no `unwrap`, `expect`, `panic!` or `unreachable!` outside tests).
The exceptions are said where they are: `Rate::new` and `Rate::from_period` panic on a rate
that is not one, written in the code (`try_new` and `try_from_period` for one that comes
from outside), and `crom::testing` fails as assertions do. A panic in your own code is
yours, as in any Rust program, with two places where CROM catches it: in the code of a
transition of the life cycle, which then fails with the panic as its cause (the transition
is not made and the error processing of ROS 2 follows), and at the C interface, which no panic crosses (the other
languages get an error). In an activity that panics, the others of its run are told and
end. CROM is not built with `panic = "abort"`, so that these catches can work.

## Building

A ROS 2 package with Rust programs is built by colcon through CMake, against the crates the
`crom` package installs (sources and the crates they need, so it builds with no network):

```xml
<buildtool_depend>ament_cmake</buildtool_depend>
<build_depend>cargo</build_depend>
<depend>crom</depend>
```

```toml
# Cargo.toml
[package]
name = "my_robot"
version = "0.1.0"
edition = "2021"

[dependencies]
crom = "0.0.1"
```

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_robot NONE)
find_package(ament_cmake REQUIRED)
find_package(crom REQUIRED)  # brings cargo and crom_cargo_args()

crom_cargo_args(CARGO_ARGS)
set(TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo")
crom_cargo_output(OUT "${TARGET_DIR}")  # another directory when built for another platform
add_custom_target(my_robot_cargo ALL
  COMMAND ${CARGO_EXECUTABLE} build --release --bins ${CARGO_ARGS} --target-dir ${TARGET_DIR}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  VERBATIM)
install(PROGRAMS ${OUT}/talker ${OUT}/listener DESTINATION lib/${PROJECT_NAME})
ament_package()
```

Then `ros2 run my_robot talker`. The build is `--locked --offline`: commit the `Cargo.lock`
of the package (made once with `cargo generate-lockfile`, with CROM cloned next to it as in
`crom_examples/.cargo/config.toml`), and other crates must be among the ones CROM installs.
`crom_examples` is a complete package built this way.

## Components

```rust
let mut c = Component::new("planner")?;                       // root namespace, domain from the environment
let mut c = Component::builder("planner").namespace("/robot1").build()?;
```

| Method | |
|---|---|
| `connect_in::<T>(name)` / `connect_in_with(name, options)` | open a topic for reading |
| `connect_out::<T>(name)` / `connect_out_with(name, options)` | open a topic for writing |
| `connect_in_dyn`, `connect_out_dyn` | the same with the type given by name; values are `crom::Value` |
| `connect_in_bytes`, `connect_out_bytes` | the same with encoded messages (CDR) |
| `resolve(name)` | the full name a topic name resolves to |

`Options`: `capacity` (largest message: by default what its type allows, or a small start
that grows), `max_readers` (64), `fixed` (memory reserved whole and never grown, for real
time; see [memory](memory.md)), `wait_free_readers`, and the QoS announced to ROS 2 (`depth`, `reliable`, `transient_local`). `Options::default().local()`
keeps a topic on this machine: an output is not sent outside, an input is not fed from
outside, even when a ROS 2 node publishes the topic (`data_local_talker` in the examples).
`Options::default().valid_for(d)` makes each message of an output good for `d` after it is
published: older, every reader of CROM takes it as none, whether it declared a `max_age` or
not (`rt_deadman` in the examples) ([features](features.md#messages-that-expire)).
An input of a real-time cycle reads a writer that gives it no help (an elastic one, the gateway's included) in at most 16 tries: a read overtaken at every try is *busy*, counted, and the input keeps what it held (D-177). `Options::default().wait_free()` asks such an input for wait-free reads only: an elastic
writer is then refused when its cycle starts, and `crom check` says it as an error.
`Options::default().integrity()` checks the messages of a topic: an output adds a CRC-32C
to each, an input refuses what does not match, and `refused()` counts it; every writer of
the topic must declare it (`data_checked_talker`, `data_guarded_listener`).

The builder also has `domain(...)` and `interfaces(...)` (where messages come from),
`arguments(...)` (the command line it takes its parameters from; by default that of the
process), `autostart(bool)` (whether it starts `cromd` when none runs) and `hidden()`: out
of the graph of ROS 2, seen by CROM only (`crom ps`, `crom lifecycle`, traces), as the
component of a process is.

A topic does not need to exist to connect to it: an input returns `None` until someone
writes it.

## Inputs: `In<T>`

| Method | |
|---|---|
| `get()` | the latest value, or `None` if nothing was ever written |
| `updated()` | whether a value newer than the last one read is available |
| `wait(timeout)` | sleep until there is one; not for a thread that must not block |
| `get_fresh(max_age)` | the value only if it is at most that old |
| `age()` | how old the last value is, by the clock of the domain |
| `view()` | the value in place, borrowed from shared memory (types that support it) |
| `drain(f)` | call `f` with the new value of every writer (each in its order, writers merged by when they wrote); one that cannot be decoded is refused (D-166) |
| `info()` | sequence number, source timestamp and writer of the value last read |
| `has_writer()`, `writers()` (as of at most 0.1 s ago) | whether the topic has live writers, and how many |
| `refused()` | how many messages it refused: a check that did not match (integrity on), a damaged header, or bytes that could not be decoded (D-166) |
| `invalid_times()` | how many values it took stamped ahead of the clock of the domain: kept, never fresh (D-166) |
| `lost()` | how many messages were lost: overwritten in their writer's history before a drain read them (D-171); a drain says them too, in `SampleInfo::lost` of the next message of that writer |
| `busy()` | how many of its real-time reads found nothing because a writer without help overtook every try (D-177); the cycle judges freshness as for a sample that did not come |
| `remap(name)`, `remap_when_ready(name, timeout)` | point the input at another topic |

A value stays available after its writer is gone; `has_writer()` and `get_fresh()` tell
the difference.

**A value is accepted whole, or not at all** (D-166). What an input holds (the value, its
`SampleInfo`, its expiry and the topic it came from) always belongs to one sample. A sample
that cannot be decoded, or whose check or header does not match, is refused: the input keeps
what it had, with *its* expiry, so an expired command never comes back because a newer
message was malformed; the refusal is counted (`refused()`) and said at most every ten
seconds. A drain gives each writer's messages in the order it wrote them, merges writers by
when they wrote, and never hands out one that expired. A stamp ahead of the clock of the
domain is not age zero: the value is kept, never fresh (`PortState::InvalidTime`, counted by
`invalid_times()`), and a cycle that asks for freshness is held by it as by a stale input.
When the clock of the domain starts again (a reset, a jump back), every input keeps its value
and takes it as stale until a sample of the new time comes. In a cycle, freshness is judged on
the values the step will read.

## Outputs: `Out<T>`

| Method | |
|---|---|
| `set(&value)` | publish; returns the sequence number |
| `capacity()` | largest message it accepts |
| `readers()` | how many inputs read it right now (one of them the gateway, while somebody outside asks for the topic) |
| `remap(name)` | move the output to another topic |

A message larger than the capacity is refused with `Error::TooLarge`, and nothing is published.

## Messages

The types of a package of ROS 2 interfaces are the crate `crom_<package>`, made when your
package is built, from the ROS 2 package it depends on. Renamed in
`Cargo.toml`, a program uses them with the names of ROS 2: `sensor_msgs::msg::LaserScan`,
`example_interfaces::srv::AddTwoInts` with `AddTwoInts_Request` and `AddTwoInts_Response`,
`example_interfaces::action::Fibonacci` with `Fibonacci_Goal`, `Fibonacci_Result` and
`Fibonacci_Feedback`.

```toml
# Cargo.toml
[dependencies]
crom = "0.0.1"
sensor_msgs = { package = "crom_sensor_msgs", version = "0.0.1" }
```

What a package writes decides the name its code uses:

| In `Cargo.toml` | In the code |
|---|---|
| `sensor_msgs = { package = "crom_sensor_msgs", version = "0.0.1" }` | `sensor_msgs::msg::LaserScan` (as in ROS 2) |
| `crom_sensor_msgs = "0.0.1"` | `crom_sensor_msgs::msg::LaserScan` |

Either way the package says `<depend>sensor_msgs</depend>` in its `package.xml`, as a ROS 2
package would, and its `CMakeLists.txt` asks for the arguments of cargo:

```cmake
find_package(crom REQUIRED)
crom_cargo_args(MY_CARGO_ARGS)
```

`crom_cargo_args()` reads the `Cargo.toml`, makes in the build tree the crates it names and
those they contain, and points cargo at them. A crate of a package that is not in
`package.xml` stops the configuration, with the line to add.

The crate keeps its own name (`crom_sensor_msgs`), so it never clashes with another crate of
those types, such as one of rclrs. With cargo alone, make the crates with
`crom generate rust --out <dir>/crom_<package> --package <package>` (it prints the packages
its types contain, which need theirs too) and patch each one in `.cargo/config.toml`;
`tools/interfaces.sh` of `crom_examples` does it for a whole `Cargo.toml`. An interface
package of yours needs nothing for CROM: whoever uses it names it the same way. The types implement `crom::Message`, carry the constants and defaults of
the definition, and are the same messages ROS 2 nodes exchange; a service type implements
`crom::Service`, an action type `crom::Action`.

## A cycle: `Component::run`

For a component that does the same thing at a fixed rate, `run` takes care of the loop:

```rust
use crom::{Component, Schedule};
use std::time::Duration;

let mut component = Component::new("controller")?;
let mut scan = component.connect_in::<LaserScan>("/scan")?;
let mut cmd = component.connect_out::<Twist>("/cmd_vel")?;
scan.set_max_age(Some(Duration::from_millis(150)));

let schedule = Schedule::hz(100.0);
let report = component.run(schedule, (&mut scan, &mut cmd), |ctx, (scan, cmd)| {
    let reading = scan.get()?.expect("the contract says there is one");
    cmd.set(&compute(reading, ctx.now()))?;
    Ok(())
})?;
```

`ctx.now()` is a `crom::Time`, an instant of the clock of the domain; what is between two is a
`crom::Duration`, with a sign (`std::time::Duration` has none). Their arithmetic saturates
instead of overflowing, and `to_msg()` / `from_msg()` give the seconds and nanoseconds of
`builtin_interfaces`. `Duration::milliseconds()` returns signed fractional milliseconds
as an `f64`. A duration given in seconds (a configuration, a parameter) becomes
one through `crom::lasting(seconds, what)`, the one conversion of every language (D-166): a
negative value, NaN, infinity, more than 64 bits of nanoseconds, or a positive value that
would round to zero is `Error::Argument` naming `what`.

- **A picture of the inputs.** What each input held when the cycle began is what `get`,
  `view`, `updated` and `info` give during the whole step, whatever is published
  meanwhile. Two reads in one step never disagree. (`drain` still looks at the topic.)
- **Freshness as a contract.** An input with `set_max_age` must have a value that recent,
  or the step does not run in that cycle: the cycle is *held* and counted. The step needs
  no check of its own, and cannot forget it. A value stamped ahead of the clock holds it too
  (`PortState::InvalidTime`).
- **A fixed schedule.** `Schedule::hz(f)` and `Schedule::every(period)` give a schedule
  directly (`crom::hz(f)` and `crom::every(period)` say the same, shortly); a rate that makes no sense (not positive, or a period shorter than a nanosecond
  or longer than a day) is said by `run`, as is anything else of the schedule that cannot be.
  The first cycle starts at once and the next ones at fixed instants,
  without drift. A cycle that takes longer than its period makes the ones it ran over be
  skipped, not replayed in a burst, and the schedule keeps its phase.
- **Monitors.** `Schedule::deadline(d)` says how long a cycle may take (by default, the
  period). The `RunReport` that `run` returns counts steps, held cycles, withheld cycles,
  deadline misses and skipped cycles, and gives the longest step and the longest late start;
  a broken contract (`held`) is told apart from a cycle given to the life cycle: a transition, a change of parameters or work in quiet (`withheld`, D-182).
- **Reactions.** A missed deadline is said, at most every ten seconds.
  `Schedule::on_miss(Miss::Stop, 3, 5)` stops after 3 misses in the last 5 cycles (at most
  64); `Miss::Deactivate` takes the component to inactive, and `Miss::Fault` runs the error
  processing of ROS 2 (`Transition::Error`: accepted, unconfigured; refused, finalized).
  `Schedule::on_stale(miss, n)` does the same after `n` cycles in a row held by a stale
  input. A run stopped this way ends with `Stop::DeadlineMissed` or `Stop::Stale`.
- **The daemon gone.** The modes, the restarts, the network and what cleans up after a process
  that died are kept by `cromd`; without it a cycle goes on, and says it once, when the
  daemon has been gone for 3 s (after it was seen: a program without a daemon from the
  start, while developing, says nothing), and once more when it is back. `Schedule::on_daemon_lost(Miss::Stop, Duration::from_secs(2))` reacts as the others,
  and stops with `Stop::DaemonLost` (`lifecycle_watchdog daemon` in the examples).
- **A budget.** `Schedule::budget(d)` says the step takes at most `d` (at most the
  deadline): `crom check` uses it to prove, before anything runs, that the real-time
  cycles of a machine fit in its processors ([CLI](cli.md#crom-check)). A step that takes
  longer is counted (`RunReport::budget_overruns`) and said.
- **No allocation in real time.** With the allocator of CROM, one line in the program,
  every allocation made inside a real-time step (a schedule with `realtime`) is counted
  (`RunReport::allocations`, `crom ps`) and said at most every ten seconds:

  ```rust
  #[global_allocator]
  static ALLOCATOR: crom::rt::Watching = crom::rt::Watching;
  ```

  It wraps the allocator of the system: one load and one add per allocation, no lock.
  `Schedule::on_alloc(Miss::Stop)` ends the run with `Stop::Allocated` instead (for tests
  that must not allocate); `Fault` and `Deactivate` react as for a deadline. The core
  itself allocates nothing there. `rt_metronome` in the examples watches its steps.
- **A step that does not end.** A step that is still running after ten times its deadline
  (at least one second) is said, and `crom ps` shows it stuck; when it ends after all, that
  is said too. `Schedule::on_stuck(Duration::from_secs(2), Stuck::Exit)` sets the time and
  ends the process with code 70 (`STUCK_EXIT`) instead, for whoever supervises it to start
  it again (`crom deploy` units restart it). A thread of the process watches the steps: it
  is born with the first component, in ordinary scheduling and on every processor, and with
  no cycles it does not wake. Make components outside threads under a seccomp filter: the
  thread would inherit it.
- **An orderly end.** The run ends when the step calls `ctx.stop()`, after
  `Schedule::max_cycles(n)`, with the first error, or on SIGINT or SIGTERM: the cycle in
  progress finishes, `run` returns, and the component releases what it holds. A signal
  given again, more than 0.5 s later, terminates the process as usual. `Schedule::handle_signals(false)` leaves the
  signals alone. See Starting, stopping and errors.

- **Real time.** `Schedule::realtime(Realtime::Required)` (or `IfPermitted`) runs the
  cycles under real-time scheduling, with the memory of the process kept in RAM. The
  priority follows from the deadline, the shorter the higher: 100 µs or less is 90, 1 ms is
  80, 10 ms is 70, 100 ms is 60. `Schedule::cpu(n)` ties the cycles to one processor, also without real time.
  `RunReport::realtime` is the priority they ran with. The system has to allow it
  (`ulimit -r`, `ulimit -l unlimited`); with `Required`, `run` returns an error that says
  what is missing. A real-time step must not block or run without end. With `Required`, an
  input refuses a writer that gives it no help (one not fixed: [memory](memory.md#fixed-for-real-time)).

- **Traces.** Every step is traced without asking. `let _plan = ctx.span("plan");` marks a
  stretch inside the step, until the value is dropped. `crom trace` shows both.

The ports are one input or output, a tuple of up to twelve, or a `Vec<&mut dyn Port>`.
Inside the step, `ctx` gives the cycle number, its time (the same for the whole step), the
period and how late it started.

### A life cycle: `start_in` and `on_transition`

Every component has the life cycle of a ROS 2 managed node, and its step only runs while it
is active. By default the transitions are simply made when they are asked for (`crom
lifecycle set`). The component says where it starts and gives its code for them; `run`
and `crom::run` both use it (D-161):

```rust
use crom::{State, Transition};

component.start_in(State::Unconfigured);
component.on_transition(|transition| match transition {
    Transition::Configure => open_the_device(),
    Transition::Activate if too_hot() => Err(crom::refuse("still too hot")),
    Transition::Cleanup => close_the_device(),
    _ => Ok(()),
});
component.run(schedule, &mut input, |ctx, input| work(ctx, input))?;
```

The code is called with no step in progress and must be `Send + 'static`: state it shares
with the step goes in an `Arc` (`lifecycle_heater.rs` keeps it in an `Arc<Mutex<_>>`).

`Err(crom::refuse("why"))` refuses the transition: the component stays in the state it was
in, and whoever asked is told. Any other error is a failure, as an exception is in the
other languages (or a panic, or `crom::fail_transition`): the transition is not made, the
component goes through the error processing of ROS 2 (its code gets `Transition::Error`:
`Ok`, unconfigured; anything else, finalized for good, and a run or a transition of it is
an error until it is made anew) and the run that drives it ends with that error, recovered
or not: a configuration that throws is a defect that ends the program visibly. Whoever asked
from outside is told it failed (`TRANSITION_ERROR`), not that it was refused. The same holds for the code given to
`follow_with`, `transition_with` and `add_managed`. `State::name()` and `Transition::name()`
give the words of the core (`"unconfigured"`, `"configure"`...), the ones every language and
tool uses. The transitions that lead to the state
it starts in are made at the start, like any other.

A component with code for its transitions, or that does not start active, also offers the services
of a managed node of ROS 2 (`<node>/change_state`, `get_state`, `get_available_states`,
`get_available_transitions`, `get_transition_graph`) and tells every transition on
`<node>/transition_event`: `ros2 lifecycle` drives it. `Schedule::lifecycle_services(bool)`
says otherwise. The requests are answered between cycles by the thread that runs them;
where `lifecycle_msgs` is not installed there are no such services, and nothing else
changes.
The run ends with `Stop::Finalized` when the component is shut down. `lifecycle_heater.rs` in
`crom_examples` is a complete program.

Several components of one process can have **one life cycle**: `sensors.follow(&system)?`,
before `sensors` has any cycle, makes the life cycle of `system` its own. Every cycle of
`sensors` then follows where the main cycle of `system` takes it, and it is `system` that
is asked for transitions. `component.state()` tells where a component is.

Each one can bring its own code for the transitions: `sensors.follow_with(&system, |t|
open_or_close(t))?`. Going up (configure, activate) the leader makes it first and then its
followers, in the order they followed; if one refuses, those that made it are taken back
(cleanup, deactivate) in reverse order and nobody changes state. Going down (deactivate,
cleanup, shutdown) the group stops starting steps and waits for those in progress, in
every thread; then the followers make it in reverse order and the leader last, and the
group goes down whoever refuses: a refusal is said, it does not leave part of the group
behind. No code for a transition runs during a step of the group. Code that tries to
change its own group (another transition, a new member) is told no; a member dropped from
it is left out at once. A transition can also be made by hand while no run drives the group:
`system.transition_with(Transition::Configure, |t| ...)?`, or `system.transition(t)?` with the
code given to `on_transition` (none: simply made). Made before a run, the run goes on from
where they left it, up to its `start_in` and never back down (design 9.11). `lifecycle_group` in
`crom_examples` is a complete program.

### Activities and `crom::run`

A component can run more than one step, each at its own pace, in threads CROM makes. Each
one is an **activity**: a step and when it runs, its `Schedule`. `crom::run` runs every
activity of the components it is given (D-161):

```rust
let base = Component::new("base")?;
let mut control = base.activity("control", crom::every(ms(2)).deadline(us(500)).realtime(Realtime::Required))?;
control.step((encoders, motors), |ctx, (encoders, motors)| { /* ... */ Ok(()) })?;
let mut plan = base.activity("plan", crom::hz(10.0))?;
plan.step(cmd_vel, |ctx, cmd_vel| { /* ... */ Ok(()) })?;
let reports = crom::run(&[&base], vec![control, plan], vec![])?;
```

Nobody writes a thread, a lock or a barrier. With a single activity, nothing is named: every input and output of its component is its own; with several, each names the outputs it writes. A mailbox or a shared value is not of a component: the activity that uses it names it. The ports given to `step` become the
activity's: while it runs, its outputs are written from its step only (`Error::Activity`
otherwise, from another activity or from anywhere else), and its inputs show, during each
step, what their topics held when its cycle began. `activity.owns(&mut ports)?` makes ports
its own without handing them to the step (a member the step reaches otherwise). In a
component that runs several activities, writing an output that no activity owns is
`Error::Activity`, and the error says which activity should name it.

`crom::run(components, activities, chains)` runs them until one ends (`ctx.stop()`, an
error, the component shut down, Ctrl-C): the others end with it (`Stop::Together`), and the
first error is returned. `component.keep(activity)?` keeps an activity, with its step, in
its component: a run takes every activity its components keep, in the order they were kept,
before those it is given, so `crom::run(&[&base], vec![], vec![])` is enough. A component
with no activity stays alive until the run is ended: in the graph, answering its services.
`Reports` has one `RunReport` per activity (`reports.activities`) and one `ChainReport`
per chain (`reports.chains`). `run_activities.rs` in `crom_examples` is a complete program.

The thread that calls `crom::run` drives the life cycle of each component and applies its
parameters, with no step of any activity in progress: an activity that would start a step
meanwhile holds that cycle (counted in `held`), so one in real time never waits. A
component says the state it starts in and its code for the transitions before the run:

```rust
camera.start_in(State::Unconfigured);
camera.on_transition(|transition| match transition {
    Transition::Configure => open_the_device(),
    _ => Ok(()),
});
let reports = crom::run(&[&camera, &detector], vec![grab, detect], vec![])?;
```

An error from that code refuses the transition (`crom::refuse`) or fails it, as above. Several components run in one `crom::run`: each with its own life cycle,
or one for all of them with `follow` (the leader must be in the run too). An activity
given to the run must be of one of its components. `run_process.rs` in `crom_examples` is a
complete program.

**A component that runs in one way** says so with `schedule` (D-174): an `Activity` given its
step as any other, which is the component's one cycle, named as it (`/talker`, `Activity::label`):
it drives the life cycle of the component itself, between its steps, with its code
(`on_transition`); `crom ps` and `crom lifecycle list` show one line, and `crom check`, an order
of the system file and the trace name it `/talker`. Several such components run in one `crom::run`, each in its thread; one alone runs
in the calling thread:

```rust
let mut talk = talker.schedule(crom::hz(2.0))?;
talk.step(chatter, |ctx, chatter| chatter.set(&hello(ctx)))?;
let mut listen = listener.schedule(Schedule::on_data())?;
listen.step(heard, |_, heard| print_new(heard))?;
crom::run(&[&talker, &listener], vec![talk, listen], vec![])?;
```

A second `schedule` of a component is refused when it is made; a run refuses a component whose
schedule comes with other activities of it, saying to make the step one more activity. The
schedule's `lifecycle_services` says whether the component offers the services of a managed
node of ROS 2.

`crom::process::component()` is the component of the process: one per process, made
the first time, called as the program, without services (in the graph of ROS 2 it is a node
of that name with its `/rosout` only, D-189), for a program that only wants activities. Its activities run with `crom::run` as any.

### Waking on data, on requests and on triggers

An activity runs by its clock, and can also run as soon as something happens. Its thread
sleeps until then, with no CPU while it waits. A component that runs in one way takes the
same schedules with `node.schedule(...)` (D-174):

```rust
let mut listen = node.activity("listen", Schedule::on_data())?;            // no clock
listen.step(&mut chatter, |_, chatter| { /* ... */ Ok(()) })?;
let mut control = node.activity("control", crom::hz(10.0).on_new_data().at_most(100.0))?;
control.step((&mut scan, &mut cmd), |_, (scan, cmd)| { /* ... */ Ok(()) })?;
let mut answer = node.activity("answer", Schedule::on_requests())?;         // a server among its ports
answer.step(service, |_, service| service.serve(add).map(|_| ()))?;
```

- **On new data** of its own inputs (D-156): `Schedule::on_data()` has no clock;
  `.on_new_data()` adds it to a clock, whose instants stay where they were.
- **On a request** to a server among its ports (a service or an action):
  `Schedule::on_requests()` has no clock; `.on_request()` adds it to a clock.
- **On a trigger** another activity raises, in any thread: a trigger of the component.
- **On data it does not own** (D-162): `activity.on_new_data_of(&[&scan])?` wakes it on
  inputs another part of the program reads (it follows them when they move), and
  `activity.on_topics(&["/scan"])?` on topics by name, without reading them. Said before the
  step.

```rust
let path_ready = planner.trigger("path_ready")?;
let mut plan = planner.activity("plan", crom::hz(2.0))?;
plan.raises(&path_ready)?;
let raised = path_ready.clone();
plan.step((), move |_, _| { if new_path() { raised.raise()?; } Ok(()) })?;
let mut follow = planner.activity("follow", crom::hz(20.0).at_most(50.0))?;
follow.on(&path_ready)?;                     // or Schedule::on_triggers(): no clock
follow.step((), |_, _| { /* ... */ Ok(()) })?;
```

`raises` and `on` are said before the step is given. Only a step that declared a trigger
raises it; the run refuses a trigger that nobody raises or nobody runs on. Raising it costs
one atomic add, and a wake only while a listener sleeps. A step of a chain can raise a
trigger of its component, and an activity run on it (`StageSetup::raises`).

`at_most(hz)` is the most runs per second for what wakes it, besides those of the clock:
what comes sooner waits, and several that wait are one run. An activity with no clock and
nothing that wakes it is refused. A single component can wake on its data too:
`component.run(Schedule::on_data(), &mut chatter, step)`.

### A rate from the configuration

An activity whose rate is a parameter asks for it each time its component becomes active
(D-147, D-161), so that a reconfiguration takes the new one; its schedule is the most often
it may run:

```rust
let mut plan = planner.activity("plan", crom::hz(50.0))?;
let rate = rate.clone();
plan.hz_from(move || rate.get())?;
```

### In the calling thread

A step that must run in the main thread (a graphics toolkit, some drivers) says so:

```rust
let mut draw = viewer.activity("draw", crom::hz(30.0).in_calling_thread())?;
let mut record = viewer.activity("record", crom::hz(5.0))?;       // a thread of CROM
```

The thread that calls `crom::run` then runs its steps, and makes the transitions between
them; it may be real time. A run of a single activity runs it there without asking. At most
one activity or chain of a run asks for it: two are refused before anything runs.

### Chains: steps of several components in one thread

```rust
let mut chain = crom::Chain::new("pipeline", crom::hz(100.0));
chain.add(&sensor, &mut raw, |ctx, raw| raw.set(&read(ctx)).map(|_| ()))?;
chain.add(&filter, (&mut raw_in, &mut filtered), |_, (raw_in, filtered)| { /* ... */ Ok(()) })?;
chain.add(&controller, (&mut filtered_in, &mut command), |_, (input, command)| { /* ... */ Ok(()) })?;
let report = chain.run_alone()?;          // or crom::run(&[&system], activities, vec![chain])
```

A chain is an activity with steps of several components, run in the order they were added,
in one thread. A component takes the picture of its inputs right before its own step: it
works on what the components before it published in this same cycle. Each one keeps its
freshness contracts (its step is held if they do not hold; the others still run), its
counters (`report.stages`), and its line in `crom ps` and `crom trace`. The
real-time scheduling and the end are those of the chain (`report.whole`), and so are the rate and
the deadline (which counts for every component from the start of the cycle) unless a
component says otherwise. What a chain is given becomes its own, as with an activity.
`chain.run_alone()` runs it in the calling thread, with nothing else. In `crom::run` it runs
in a thread of its own next to the activities (or in the calling thread, with
`in_calling_thread()` in its schedule), with the same life cycles and the same end. The run
drives the main cycles of the components it is given, so a step of one of them in a chain
runs in cycles with a name (`.cycle("rt")`, below). `chain_pipeline.rs` (a chain run
alone), `chain_on_ports.rs` (a chain and a component that declares its schedule, in one run)
and `run_reconfigure.rs` (a chain at 100 Hz with a step at a rate of its own) in
`crom_examples` are complete programs, and
EasyNav runs on two chains (real time and slow) and three activities.

What `add` returns says more about a step (`StageSetup`):

```rust
chain.add(&controller, &mut scan, command)?.hz(30.0);                     // its own rate
chain.add(&planner, &mut map, plan)?.every(HALF_A_SECOND).deadline(SOON);
chain.add(&controller, &mut scan, command)?.cycle("fast").hz(50.0);       // other cycles of it
chain.add_managed(&driver, (), |event, _| match event { /* Event::Step, Event::Transition */ })?;
```

A component with a rate of its own runs in the first cycle of the chain at or after each
of its own instants, without drift, instead of in every one: thirty times per second in a
chain at fifty is thirty times per second. It cannot be more often than the chain
(the run says so). `add_managed` is for a step with code for its component's transitions:
in a cycle of the chain it is first taken through the transitions asked
of it, and then its step runs, if it is active; `start_in` is where it starts.

`cycle(name)` runs the step in cycles of the component besides its main ones, each with a
name, its rate and its thread: `/component:name` in `crom ps` and `crom trace`. So a
component can have a fast part in a chain and a slow one in an activity. The component has
one life cycle: its main cycles take it through it, and the others follow (their step runs
while the component is active; `component.state()` tells). No step of any of them runs
while a transition is made or a change of parameters is applied: one that would start
meanwhile holds its cycle instead of waiting. A component has one cycle with each name at
a time. `run_reconfigure.rs` in `crom_examples` is a complete program.

`.on_request()` of a step makes it run as soon as a server among its ports is asked, also
between the cycles of the chain.

A step also runs when a step before it asks, with a trigger of the chain:

```rust
let news = chain.trigger("news");
chain.add(&sensors, &mut scan, |_, scan| {
    if scan.updated() { news.raise()?; }      // only in the step that declared it
    Ok(())
})?.raises(&news);
chain.add(&localizer, ports, step)?.hz(50.0).on(&news).at_most(100.0);
```

Raised in a cycle, the steps after it with `on` run in that cycle, whatever their rate
says, and their next cycle by the clock is a whole period later. `at_most(hz)` is the most
often a step runs: a trigger that comes sooner waits for the first cycle that is not, and
several that wait are one. A step that only runs or publishes raises nothing. The run
refuses what cannot work: `on` for a trigger no step before raises, a trigger nobody raises
or nobody listens to, an `at_most` below its rate or above the chain's. A step that already
runs in every cycle may listen too: nothing changes for it. In `crom trace` a cycle run for
a trigger is marked `triggered`, and a trigger that waited, `deferred`.

```rust
let scans = chain.trigger_on("scans", &["/scan", "/imu"])?;      // a crom::DataTrigger
let told = scans.clone();
chain.add(&perception, &mut scan, move |_, scan| {
    if told.has_new("/scan") { /* ... */ }                         // or has_new(0), fired()
    Ok(())
})?.on(&scans).at_most(50.0);
chain.add(&sensors, &mut inputs, step)?.on_new_data();            // on its own inputs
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

```rust
let sensor_data = rt.trigger_on_ports("sensor_data", &[])?;    // none yet
// when the inputs are made (configure):
sensor_data.watch(&[&scan, &imu])?;
// before they go (cleanup):
sensor_data.watch(&[])?;
```

`chain_on_ports.rs` in `crom_examples` is a complete program: a step woken by inputs it does
not own, which keeps waking for one the step moves to another topic.

### Configuring again without ending the run

A component that configures itself again does not end its run. `component.when_quiet(work)` leaves work
to be done a moment later by the thread that drives the life cycle, with no step in progress
in any cycle of the component or of its group, and never waits: it can be asked in a step.
Inside, the transitions of the group are made by hand and parameters set; what is asked from
outside meanwhile (`crom lifecycle set`) waits for it, and nothing is lost. An error of the
work ends the run. A rate that is part of the configuration is given as a function:
`hz_from(f)` and `at_most_from(f)` are asked each time the component becomes active, before its first
step, and one that cannot be ends the run. The rate of a chain itself does not change while it
runs. A step sees what its chain has counted so far in `ctx.deadline_misses()` and `ctx.skipped()`.

```rust
rt.add(&planner, ports, plan)?.hz_from(move || *rate.lock().unwrap().get());
robot.when_quiet(move || {
    system.transition(Transition::Deactivate)?;
    change_what_it_was_configured_with()?;
    system.transition(Transition::Activate).map(|_| ())
});
```

`run_reconfigure.rs` in `crom_examples` is a complete program.

The work is code of the transitions of the component that asked for it (D-180): it uses every guarded state the component's activities use, whatever state it is in, and nothing else. `component.in_quiet(work, timeout)` asks for it as `when_quiet` does and waits
for it, from outside the run (a test, a supervisor, a tool): it returns what the work returns,
its error is the caller's (the run goes on), and its panic goes on in the caller. While no run
drives the group it runs at once in the calling thread. `Error::Closed` if the run ends before
it ran; `Error::Unanswered` if it did not start within `timeout`, and then it never runs (begun,
it is waited for to its end). In code for the transitions of the group, which holds it, it runs
at once. From a step of the group it is `Error::Activity` (it would wait for itself);
`Error::WouldBlock` from another step, and from the thread that does the work of the group while
it is busy elsewhere (code of another group it drives), where it could never start: there
`when_quiet`. Work left with `when_quiet` that the end of a run leaves
undone is said once in the log.

```rust
let cmd = robot.in_quiet({ let state = state.clone(); move || state.with(|s| s.cmd_vel) }, Duration::from_secs(1))?;
```

### Cooperation without locks: `Shared` and `Mailbox`

```rust
let speed = crom::Shared::new("speed", Twist::default())?;           // the latest value
let notices = crom::Mailbox::new("notices", 8, Text::default())?;    // notices, in order
plan.step((speed.writer()?, notices.sender()), |_, (speed, notices)| {
    *speed.write() = decide();
    speed.publish()?;
    if must_brake() && !notices.send(&Text::new("brake"))? { /* full: said, not waited */ }
    Ok(())
})?;
control.step((speed.reader()?, notices.receiver()?), |_, (speed, notices)| {
    notices.drain(|notice| brake(notice))?;
    if let Some(speed) = speed.get()? { /* the same value for the whole step */ }
    Ok(())
})?;
```

`Shared<T>` is the latest state of something: one writer, up to `MAX_READERS` (16) readers,
and nobody ever waits. The writer changes its own copy (`write`, which keeps what it last
published) and makes it seen with `publish`; a reader in a step sees the value there was when
its cycle began, the same until the step ends. It is the protocol of the topics in the memory
of the process: `readers + 2` buffers, so the writer always finds a free one and a reader
never sees a value half written. `Mailbox<T>` carries notices: any activity sends (`send`
says `false` when it is full: nothing is lost in silence), the one that holds the receiver
takes them in the order they were sent, each once. Both keep encoded messages in memory
taken when they are made, which never grows: every message of the type fits; a type
without a largest message (a string or a sequence without a bound) needs
`Shared::with_capacity` or `Mailbox::with_size`, and the error says so; a larger one is
`Error::TooLarge`, and nothing changes. All the buffers of one (`readers + 2`) or all its cells
take `MAX_EXCHANGE_BYTES` (1 GiB) at most: more, or memory the system refuses, is
`Error::Argument` when it is made; larger values are kept by the program (`kept`). They allocate nothing while they work, and contain
no `unsafe` code: their buffers are atomic words, so even a fault in their (model checked)
protocols could give wrong bytes, never undefined behaviour. The writer of a
`Shared` and the receiver of a `Mailbox` given to a step belong to that activity
(`Error::Activity` from anywhere else while it runs); readers and senders go anywhere.
`SharedBytes` and `MailboxBytes` are the same with encoded bytes, for other languages.

`SharedBytes::kept` and `MailboxBytes::kept` keep no bytes: the program keeps the values, of
any type, one per buffer or cell, and they say which (what `crom::Shared<T>` of C++ and
`crom.Shared` of Python stand on). The writer asks for a buffer nobody looks at (`begin`),
fills its own value of that number and makes it the latest (`commit`); a reader is told the
buffer of the latest value (`pin`), which stays the writer's to leave alone until the reader
asks again. A sender claims a cell (`claim`), fills it and commits it; the receiver is told
the cell of the next message (`peek`) and releases it (`release`). The protocols are the
same ones, and so are the rules of who uses what in a step.

### Large state in place: `Guarded`

```rust
let costmap = base.guarded("costmap", Costmap::new(2000, 2000))?;   // of the component
let (painted, looked) = (costmap.clone(), costmap.clone());          // clones are the same state
map.step((), move |_, ()| { painted.with(|c| c.paint(cell))?; Ok(()) })?;
control.step((), move |_, ()| { let cost = looked.with(|c| c.at(cell))?; /* ... */ Ok(()) })?;
```

For state too large to copy in every cycle as a `Shared` does, that one activity changes in
parts and another looks at. It is reached only inside `with`, which holds it and returns what
the closure returns; it is given back when the closure ends, also by a panic. A panic
poisons it (D-168): the state may be half updated, so every later `with` is
`Error::Poisoned` until `recover(|state| ...)` gets it as it was left, to check it or build it
again (said in the log); `poisoned()` asks. One made with `component.guarded(name, value)` is shared, when a
run starts, by the activities of that component and the chains with a step of it: nobody
lists its users. A state of several components is registered with each other that uses it,
`controller.uses(&nav_state)`: a run shares it among the activities and the chains with a step
of every component of the run that uses it, so `crom check` knows each of its holders.
`Guarded::new(name, value, &[map.owner(), control.owner()])` names them
instead (the `owner()` of an `Activity` or a `Chain`). Only they use it while they run;
before and after, any thread, to prepare it or read what is left. A `with` inside another one, of this state or of another, is `Error::Activity` and runs
nothing: guarded states never lock each other. Its lock inherits priority (a futex with
priority inheritance): one that waits raises the holder to its priority until it lets go.
Free, it is one atomic operation: no system call and no allocation (its memory is taken when
it is made). `stats()` says how many times it was used and waited for, the longest wait and
hold; `crom ps` says the same for each activity, the trace marks each wait (`wait:costmap`),
and a late cycle says what it waited for and who held it. `max_hold(d)`, before its users
run, declares the most a `with` holds it: what `crom check` counts as the blocking of the
activities of more priority; a longer hold is counted (`hold_overruns` in `stats()`)
and said by the cycle of the step. `max_hold_of(holder, d)` declares it for one holder,
named as `crom ps` names it (`/component:activity`, a chain by its name, or `/component` for
its own thread), zero for one that never holds it: `crom check` counts each holder's own
(`declared_hold_of` reads it). The code of the transitions of a component uses what its
activities use, also while they run; `crom check` counts the thread that makes them as one
more holder, of no real time. A hold is measured on the monotonic clock in a real-time step,
and elsewhere by what its thread ran (a holder preempted by the real-time ones is not holding
then). Keep inside only what needs it:
copy out, or write in, the least. `shared_costmap` in `crom_examples` is a complete program.
A name that ends with `*` is a family (D-150): it stands for itself and for every other guarded
state of the process whose name starts the same (`nav_state*`: `nav_state_pose`,
`nav_state_map`), also those made while it runs. The description says it once, with one
`max_hold` for any of them, and `crom check` counts one wait for each task of less priority.
One of a family is used by the users of its family (made with none of its own), so what is
declared of the family holds for each of it.

`crom::Cycle` gives the same cycles one at a time (`begin`, `end`), for code that has to
drive the loop itself.

## Reports, origins, offsets and priorities (D-179)

`RunReport::name` says what ran. Periodic activities of one run count their periods from one
origin; `Schedule::offset(d)` places one `d` later, `Schedule::priority(n)` gives its real-time
priority (with `realtime`), carried by its contract. A `MailboxReceiver` among the ports of an
activity on data (`Schedule::on_data()`) wakes it on every message.

## Services

```rust
use example_interfaces::srv::{AddTwoInts, AddTwoInts_Request, AddTwoInts_Response};

// The server: in its step, it answers what arrived.
let mut service = component.serve::<AddTwoInts>("/add_two_ints")?;
component.run(schedule, &mut service, |_, service| {
    service.serve(|request| AddTwoInts_Response { sum: request.a + request.b })?;
    Ok(())
})?;
```

```rust
// A client: ask now, take the answer in a later cycle.
let mut service = component.client::<AddTwoInts>("/add_two_ints")?;
let number = service.call(&AddTwoInts_Request { a: 2, b: 3 })?;
// ...
if let Some((answered, response)) = service.take()? { /* `answered == number` */ }

// Or, where waiting is allowed:
// One call: it waits for the server, asks, and returns the answer (an
// `Error::Unanswered` says what was missing).
let response = service.ask(&request)?;   // crom::SERVICE_TIMEOUT (5 s); ask_within(&request, t)

// In a step, which must not wait: ask in one cycle, look in the ones that follow.
service.call(&request)?;
if let Some(response) = service.answer()? { /* the answer to the last request, once */ }
```

There are no callbacks. `Server::serve` answers every request that arrived, in order;
`take` and `reply` do it one at a time, for a server that answers later (the `Ticket` of a
request goes with its answer). `Client::server_ready` tells whether somebody serves: a
request made while nobody does is asked to nobody, and a server does not do what was asked
before it started. An answer is not lost because the server that gave it has left. Every client gets only its own answers.
A loss is never silent (D-171): a client that asks more than its server keeps for it without
looking, or that calls faster than its server takes (its requests overwritten in its own
history, `Options::history` of the client), gets `Error::Lost` from `take` once for each
loss (`cause`, a `crom::Loss`: `Overwritten` answers, requests lost `ByServer`, or answers lost
`OnLink` between machines; its message says which in every language), then the answers kept; `Server::lost()` and `Client::lost()`
count them, and `crom ps` shows them (`LOST`). `Client::wait` sleeps until an answer may have
arrived (not in a step). `Options::capacity` is the
largest request and the largest response. A server with no rate of its own waits for its
requests: `while crom::ok() { if service.wait(Duration::from_secs(1))? { service.serve(add)?; } }`
(`wait` is refused inside a step, which looks with `serve` and does not wait). An activity
that only serves wakes when it is asked, with `Schedule::on_requests()` and the server among
its ports.

Inside a step (`crom::in_step()`), the calls that wait for somebody else (`ask`,
`call_wait`, `wait`, and `ask` and `wait` of an action client) are refused with
`Error::WouldBlock`, and nothing is sent: a step has a pace to keep.

A service type implements `crom::Service` (its name, `pkg/srv/Name`, and its request and
response messages); `serve_bytes` and `client_bytes` work with encoded messages for a type
that is only known by name. `add_two_ints_server.rs` and `add_two_ints_client.rs` in
`crom_examples` are complete programs.

## Actions

```rust
use example_interfaces::action::{Fibonacci, Fibonacci_Feedback, Fibonacci_Goal, Fibonacci_Result};

// A server, one goal at a time: its step asks for the goal and works on it.
let mut fibonacci = component.serve_action::<Fibonacci>("/fibonacci")?;
fibonacci.accept_if(|goal| goal.order >= 0);          // optional: the goals it takes
component.run(schedule, &mut fibonacci, |_, fibonacci| {
    let Some(goal) = fibonacci.goal()? else { return Ok(()) };
    if fibonacci.started() { /* a new goal: start from scratch */ }
    if fibonacci.stop_requested()? {
        fibonacci.canceled(&so_far)
    } else if done {
        fibonacci.succeed(&result)
    } else {
        fibonacci.feedback(&news)
    }
})?;
```

```rust
// A client: one call that waits for the server, sends the goal, hears the news and
// returns how it ended.
let mut fibonacci = component.action_client::<Fibonacci>("/fibonacci")?;
let outcome = fibonacci.ask(&Fibonacci_Goal { order: 10 }, |news| {   // crom::ACTION_TIMEOUT (60 s); ask_within for another
    println!("so far: {:?}", news);
})?;                                   // outcome.status, outcome.result

// In a step that must not wait: send, and look in the cycles that follow.
fibonacci.send(&goal)?;
if let Some(news) = fibonacci.feedback()? { /* the latest news */ }
if let Some(outcome) = fibonacci.result()? { /* it ended */ }
fibonacci.stop()?;                     // ask the server to stop
```

There is nothing to keep track of: no goal handles, no identifiers, no callbacks, no
thread. `goal()` gives the goal to work on and is what attends whoever asks for results or
asks to stop: call it in every step. A goal that arrives while another is pursued replaces
it (the server is told to stop, `stop_requested()`), waits its turn or is rejected:
`when_busy(WhenBusy::Replace | Queue | Reject)`, the first by default. `ask` gives an
`Error::Unanswered` that says why if nobody serves, the goal is not taken, or it does not
end in time (the server is then asked to stop).

A server that pursues **several goals at once** has them by name:
`component.serve_action_goals::<A>()` gives a `GoalsServer` (`take_goal`, `accept(id)`,
`reject(id)`, `feedback(id, ..)`, `succeed(id, ..)`, `cancel_requested(id)`,
`pursued()`), and a client follows several goals with `send_goal` (which gives the
`GoalId`), `cancel(id)` and `take()` (`ActionEvent::Accepted`, `Rejected`, `Feedback`,
`Finished`). The result of a goal is kept ten seconds after it ended, for whoever asks
late.

An action type implements `crom::Action` (its name, `pkg/action/Name`, and its goal,
result and feedback messages); `serve_action_bytes` and `action_client_bytes` work with
encoded messages for a type that is only known by name. An action is made of the three
services and two topics ROS 2 gives it, under `<name>/_action`.
`fibonacci_action_server.rs` and `fibonacci_action_client.rs` in `crom_examples` are
complete programs.

## Time

```rust
let now = component.now();          // outside a step
component.run(schedule, (), |ctx, _| {
    let now = ctx.now();            // the instant of the cycle: the same for the whole step
    Ok(())
})?;
```

The time is that of the clock of the domain (`component.clock()`): the clock of the
system, or what a simulator or a recording that is played back say, for every component
at once. Outputs stamp what they publish with it, cycles are its instants, and freshness
(`set_max_age`, `get_fresh`, `age()`) is judged by it. How long a
step takes is measured with the monotonic clock. `crom::ClockDriver` is for whoever is a
source of time (a bridge to a simulator): `claim`, then `set(now, pace)`.

`crom::Lockstep` is a source of time that waits for the components:

```rust
let mut time = crom::Lockstep::claim(&domain, crom::ClockSource::Simulation, start)?
    .expect("nobody else drives the clock");
loop {
    // ... publish what belongs to this instant ...
    let next = time.run_due(&|| false)?;      // the cycles due now, one at a time, in order
    time.advance(next.unwrap_or(time.now() + step));
}
```

The cycles of an instant run one at a time, in the order of the names of their
components, and `run_due` returns when all have ended, with the instant the next one is
due at. The same inputs give the same run, bit by bit.

When the time of the domain starts again (another source, or a jump back: a simulator that
restarts, a recording played from its start), `ctx.time_reset()` is true in the next step:
what the step keeps with stamps of the time before (a last stamp, a filter, a history) is
of another time. Outside a step, `component.time_epoch()` changes each time it happens.

A source that follows another time and drives it when it can (the daemon with a world of
Gazebo, `crom clock pin gazebo`) goes from one to the other without letting the clock go:
`Lockstep::take_over(driver, &domain, now)` takes a `ClockDriver` into lockstep, and
`into_driver()` gives it back, the cycles free again.

## Transforms: TF

```rust
use crom::Transform;

// Telling where frames are.
let mut tf = component.tf_broadcaster()?;
// Fixed, for real-time readers of /tf (D-177): its messages must fit.
let mut fixed = component.tf_broadcaster_with(Options::with_capacity(4096).fixed())?;
tf.send_static("base_link", "laser", Transform::from_translation(0.2, 0.0, 0.3))?;   // once
tf.send("odom", "base_link", ctx.now(), Transform::from_xy_yaw(x, y, yaw))?;       // in the step

// Asking.
let mut tf = component.tf()?;
component.run(schedule, &mut tf, |ctx, tf| {
    match tf.at("map", "laser", ctx.now()) {
        Ok(found) => { /* found.transform, found.stamp, found.extrapolated */ }
        Err(why) => { /* TfError::UnknownFrame, NotConnected or Extrapolation: ask again later */ }
    }
    Ok(())
})?;
```

`tf.at(target, source, when)` is what takes data in `source` to `target` at an instant,
interpolated between the two transforms that surround it, as `tf2` does;
`tf.latest(target, source)` is the latest there is; `tf.tree().at_through(...)` goes
through a frame that does not move, for "where is now what I saw then". An instant of zero
asks for the latest, as in `tf2`. `Transform` has `then`, `inverse`, `apply` (a point),
`rotate` (a vector), `rotate_quaternion`, `rotate_covariance`, `yaw`, `from_translation`,
`from_xy_yaw`, and `a * b` as in `tf2`: a transform after another, or a value of the
`Transformable` types (`Point`, `Vector3`, `Quaternion`, `Pose`, `Transform`, `Wrench`,
`PoseWithCovariance`) in the frame it goes to, as `doTransform`.

```rust
let robot = tf.latest("world", "robot")?;
let goal_in_world = robot.transform * Pose { position, orientation };
let (seen, used) = tf.view().transform(&Point(p), "laser", stamp, "map")?;   // by a header
let goal = tf.transform(&pose_stamped, "map")?;   // a stamped message of geometry_msgs, as tf2
let v = tf.lookup_velocity("base_link", "odom", ctx.now(), Duration::from_millis(100))?;
```

`tf.transform(&msg, target)` moves a stamped message of `geometry_msgs` (PointStamped,
Vector3Stamped, QuaternionStamped, PoseStamped, TransformStamped, WrenchStamped,
PoseWithCovarianceStamped) of any generated type, as `tf2`'s `Buffer::transform`: by the
transform at the instant of its header, a copy that says `target` and the instant used
(`TfError::Message` for any other type). It and `lookup_velocity` are on the component's
`Tf` and on a `SharedTf` (by what the caller sees) as on a `TfView`.

`lookup_velocity` (and `lookup_velocity_full`, with the reference frame, the point and its
frame) is `tf2`'s `lookupVelocity` with its window, giving what `tf2` documents (design 14.9).
A buffer two activities read is shared: `component.tf()?.share()` gives a `SharedTf`, a clone
for each activity's ports; each cycle takes in what arrived when it begins and, until it
ends, `shared.view(|tf| ...)` sees what was known then, whatever the other takes in.
`tf_activities.rs` in `crom_examples` is a complete program.

A lookup never waits. Handed to `run`, the buffer takes in what arrived when each cycle
begins and holds still during the step; with a loop of its own a component calls
`tf.update()`. A little ahead of the latest transform a lookup is answered by going on
at the speed the frames had (`found.extrapolated` tells): 50 ms, or one and a half times
the usual interval between the transforms of the slowest frame on the way if that is
further (75 ms for a frame told at 20 Hz). `tf.tree_mut().set_future_extrapolation(..)`
changes the 50 ms, and zero turns it off;
`set_extrapolation_window` is the stretch of the past the speed is measured over, and
`set_cache` how long transforms are kept (ten seconds). `TfTree` is the same without
topics, for transforms that come from elsewhere. `tf_broadcaster.rs` and `tf_listener.rs`
in `crom_examples` are complete programs.

## Parameters

```rust
use crom::ParamOptions;

let limits = ParamOptions::new().description("How fast to go, in m/s").range(0.0, 2.0);
let mut max_speed = component.param_with("max_speed", 1.0, limits)?;
let mut label = component.param("label", String::from("Cruising"))?;
let mut wheels = component.param_with("wheels", 4i64, ParamOptions::new().read_only())?;

component.run(schedule, &mut out, |ctx, out| {
    if max_speed.updated() { /* it changed since the last get() */ }
    let limit = *max_speed.get();
    // ...
})?;
```

The default fixes the type: `bool`, `i64`, `f64`, `String`, or a `Vec` of one of them
(`Vec<u8>` for bytes). The value is the default unless one is given on the command line of
the process (`--ros-args -p max_speed:=0.5`, or `--ros-args --params-file robot.yaml` with a parameter file of ROS 2; `ComponentBuilder::arguments` gives another
command line). A value that breaks what was declared (another type, out of the range, a
change to a read-only parameter) is refused: at the declaration it is an
`Error::Parameter`, from outside the one who asked is told why. A whole number is taken
where a number is expected, and `[]` for a list of any type. Declaring a parameter again the
same way gives another handle of it, with the value it has now. `component.param_given(name)`
tells whether a value was given from outside. `component.param_names()` lists what was
declared and `component.param_declared(name)` gives a handle of one whatever its type
(`Param<ParamValue>`): the whole configuration of a component, to show it, save it or sign
it. `component.freeze_parameters(reason)` refuses from then on every change, from outside or
from inside, saying `reason` (parameters are still read, and new ones declared), until
`component.unfreeze_parameters()`: what a system whose configuration was checked does
before it moves. A parameter with no value of its own, which
must be given from outside, is declared without a default, as in rclcpp:
`component.param_required::<f64>("robot_radius")?` (or `ParamOptions::new().required()`);
without a value given the component is not made, and `crom check` says it before anything
runs, with values out of range and names nobody declares ([CLI](cli.md#crom-check)).

`get` gives the value, at the cost of one atomic load when nothing changed; `updated`
tells whether it changed since the last `get`; `set` changes it from inside, checked the
same way. Changes from outside are applied between cycles by the thread that runs them
(`Component::run`); a component with a loop of its own calls
`component.serve_parameters()` there. The first parameter of a component brings its
parameter services with it (`rcl_interfaces`), and every change is told on
`/parameter_events`. `params.rs` in `crom_examples` is a complete program.

## Messages for people: `component.info` and `Logger`

```rust
component.info("ready");
component.warn(&format!("the map is {age} s old"));
let mut log = component.logger();   // for a step: made before run, used inside
```

`debug`, `info`, `warn`, `error` and `fatal` print on the standard error of the program, in
the format of ROS 2, and publish on `/rosout`, as in the other languages. Messages below
`info` are left out unless `set_log_level` or the environment (`CROM_LOG_LEVEL=debug`) says
otherwise. Logging never fails the component and allocates nothing, also in a step that runs
in real time (D-186): the line is built in a buffer of its own (a longer text is cut, and the
console says so), handed to the thread of the console and written on `/rosout` without
waiting. What the call is given is the caller's: a `format!` allocates, a fixed text does not.
A step has the component lent to its run, so it logs with a `Logger`
made before `run`, like the inputs and outputs (its own `set_level` for its level).

`crom::process::info("...")` (and `debug`, `warn`, `error`, `fatal`, `log(level, text)`,
`set_log_level`), from anywhere and with nothing in hand (no `&mut`), says it as the component of the process (D-124), for a program without a component of its own: a
step of an activity of the process, a callback, main. The same line with the name of the
program, on the console, in the black box and on `/rosout`, as the node named after the
program (D-189); it allocates nothing in a step either.

## Events: outputs that keep their messages

```rust
let options = Options { history: 32, ..Options::default() };
let mut events = component.connect_out_with::<Event>("/events", options)?;
```

With `history`, the output keeps its last messages (about that many of the largest size,
more when they are smaller), and `drain` on any input of the topic delivers every one of
them, oldest first. Without it a topic holds its latest value only. `get` is the latest
value either way. `get` and `drain` are two readings: what `get` read, a drain still
brings, once; inside a cycle, `get` is the picture taken when it began.

## Rewiring from outside: `crom::remote`

For a program that rewires others while they run (a GUI, a supervisor), what `crom remap`
does: `remote::ports(&domain)`, `remote::remap(&domain, node, &[(port, topic)], when_ready,
timeout)` and `remote::reset(&domain, node, timeout)`. A component of another machine is reached through the daemons, named `machine:/node` if it is not on this one only. All or nothing; a failure is an
`Error::Remap` that says why for each rule. Each port has its `kind` (`PortKind::Input`,
`Output`, `Server`, `Client`, `ActionServer`, `ActionClient`): a service or an action
moves as one, with all its parts. `remote::check(&domain, node, &[(port, topic)],
when_ready, timeout)` says what a remap would do, without doing it: the same checks, where
the component runs (`it would not be done: ...` if one fails), not noted in the audit; a
remap checks again. Example: `system_switchboard`, which checks its whole plan before it changes
anything.

## The clock of the domain from outside: `crom::clock`

```rust
crom::clock::pin(&domain, &crom::clock::Pin::parse("sim")?)?;         // what crom clock pin does
let now = crom::clock::pinned(&domain);                              // Some(Pin::Sim)
crom::clock::unpin(&domain)?;                                        // crom clock unpin
let done = crom::clock::restart(&domain)?;                           // crom fault clock reset
```

A pin lasts while the daemon of the domain lives (an error without one): `system`, `sim`, `gazebo` or `gazebo <world>`. Restarting the time is for a clock left behind: refused while a source holds it, and in a domain sealed without `faults: allowed`. The domain is the one of `ROS_DOMAIN_ID` and `CROM_SHM_DIR`. Example: `system_clock_pin`.

## Modes of the system: `component.modes()`

For a program that manages the modes of the system ([deploy](deploy.md#modes-of-the-system-modes)):
`let modes = component.modes()?` before the component runs (`modes.on("robot")` for those
of another machine). `names()`, `current()`, `status()` and `history(n)` ask the daemon:
outside a step. `modes.set("degraded")` never waits, inside a step too
(`set_because(mode, why)` says why, for the log): it gives a `ModeRequest`, whose
`outcome()` is `None` while the change is made and then `Outcome::Reached` or
`Outcome::NotReached { now, why, how }` (the fallback or the safe mode, after a failure;
`how` is `Failed`, `Withdrawn` when a transition was not taken in time and will never be
made, `InProgress` when it was taken and is still being made, or `Superseded`);
`wait(timeout)` waits for it outside a step. A step asks `ctx.mode_changed()`: true in its
first step after the system reached another mode (never after a failure back to the same
one); `component.mode_epoch()` says the same outside a cycle. A program may go up or down; the rules of the
system only go down. Example: `system_mode_manager`, which brings the rover back to `nominal`.

## The system as `crom` sees it: `crom::system`

```rust
let said = crom::system::answer(component.domain(), "topic list", None)?;   // JSON text
let value = crom::system::json::parse(&said)?;
let mut top = crom::system::Watch::new(component.domain())?;                 // `crom top --json`
let changed = top.look()?;
let mut map = crom::system::Watch::new(component.domain())?;                 // a watch for the map
let graph = map.graph(false)?;                                                // `crom graph --json`, rates
let mut costs = crom::system::Watch::new(component.domain())?;               // a watch for usage
let used = costs.usage()?;                                                    // `crom usage --json`, rates
```

What `crom ps`, `crom graph`, `crom topic list`, `crom topic info`, `crom node list`, `crom service list`, `crom action list`, `crom clock` and `crom lifecycle list|get` say, as their `--json` says it (the same text, with its "version"; its types in TypeScript are in `@crom/types`), comes from the core, so that a tool written in any language sees the system as `crom` does. The other machines of the domain are asked: outside a step. `system_look_around` in `crom_examples` is a complete program. What each machine, process and cycle costs comes the same way, look after look (`crom usage --json`, D-154): rates from the second look, `null` on the first; `system_usage_watch` in `crom_examples` is a complete program. `crom::system::View` is the picture they are made from, and `crom::picture` names
everything in it. A tool that looks again and again keeps a `crom::picture::Reader` and asks it with `take(host)` (or `View::read(&domain, &mut reader)`): the same picture `Picture::take` gives, without opening every slot and reading every record at each look (D-158); a `crom::system::Watch` keeps one.

A tool that looks without being a component calls `crom::system::answer(&domain, ...)` with `crom::Domain::from_env()`; `crom::testing` gives its tests a domain of their own (see [Extending crom](extending.md)).

## The types of messages: `crom::types`

```rust
let installed = crom::types::installed_types(&crom::types::ShareDirs::from_env());
let mut registry = crom::types::Registry::new(crom::types::ShareDirs::from_env());
let text = crom::types::definition(&mut registry, "sensor_msgs/msg/LaserScan");   // as ros2 bag keeps it
let shown = crom::types::format_message(&mut registry, "std_msgs/msg/String", &value)?; // as topic echo
```

What `crom topic echo`, `crom bag` and the completion of names use: the types installed, the
text of a definition with the types it contains (what MCAP keeps), and a message as `ros2
topic echo` prints it. The registry reads the installed definitions, or others
(`MemorySource`). Its hash and fields are in `crom::describe_type`.
`installed_definition(type)` and `installed_json()` do the same from the environment
alone, and are what the other languages get. `system_type_info` in `crom_examples` is a complete
program.

## The formats of CROM: `crom-formats`

The files CROM writes and reads, as a library for tools of your own, with no command line
in between:

```rust
use crom_formats::{blackbox, mcap, trace};

let info = mcap::info("run.mcap")?;                       // topics, messages, first and last
mcap::read_file("run.mcap", |record| { /* Schema, Channel, Message */ Ok(ControlFlow::Continue(())) })?;
let mut bag = mcap::BagWriter::new(std::fs::File::create("out.mcap")?, "my tool")?;

let yaets = trace::to_yaets(&spans);                      // spans from crom::traces::collect
let perfetto = trace::to_perfetto(&spans);                // ui.perfetto.dev opens it

for r in blackbox::records(&domain) { /* on disk, then in the ring */ }
```

- **`mcap`**: recordings in MCAP with the profile of ROS 2, as `ros2 bag` writes them by
  default: `BagWriter` (channels, messages, the summary `ros2 bag info` reads), `read_records`
  / `read_file` record by record (a reader may stop early), and `info`. A file cut short (a
  recorder that died) is read as far as it goes, and `info.complete` says so.
- **`trace`**: execution traces as YAETS (`name start end` per line, both ways) and as the
  JSON trace events of Perfetto and Chrome; `keep_last` keeps the last seconds.
- **`blackbox`**: the records of the black box as they are kept on disk (`encode`, `decode`,
  `read_all`: framed, each with its CRC, so one cut by a power loss is skipped), and
  `records(domain)`: what a domain holds, on disk and in its ring. `crom::blackbox::Ring`
  reads the ring of a domain and follows it (`read_from`, `wait_important`); reading never
  turns the box on.

These are what `crom bag`, `crom trace` and `crom blackbox` use.

## The shared memory of a domain: `crom::inspect`

```rust
let changes = crom::inspect::Changes::open(component.domain())?;   // one atomic load per look
let mut seen = changes.value();
// ... later: only when it changed, look again.
if changes.value() != seen {
    for (writer, slot) in crom::inspect::slots(component.domain(), "/scan") {
        println!("{writer}: message {} with {} readers", slot.seq, slot.readers.len());
    }
}
```

`Changes` is a count that changes whenever a writer comes to the domain or leaves it: a tool
that follows the topics (as `crom bag record` does) looks again only then. `slots` gives each
writer of a topic and its shared memory, with the readers in it, and `refused_by` what each
reader refused because a check did not match. Nothing here reads a message. In the
other languages, `system_view("topic info", topic)` says the same writers and readers.

## Other components, seen and asked: `crom::observe`, `Manager`

`crom::observe::component(&domain, "/pilot")` gives another component as its pages say it:
its life cycle, why a reaction took it out of work, whether its step is stuck, its process
and its cycles (rate, steps, held, late, the longest step, guarded waits). A
`crom::observe::TopicWatch::new(&domain, "/scan")?` looks at a topic without subscribing:
`look()` gives its live writers, the age and size of its newest message and its rate since
the look before. Both read files: outside a step. `component.manager()?` (made before the
component runs) asks without waiting: `transition("/pilot", Transition::Deactivate)` or
`set_parameters("/pilot", &[("max_speed", ParamValue::Double(0.3))])` give an `Asked`, whose
`outcome()` is `None` while it is made and then `Answer::Done` or `Answer::NotDone { how,
why }` (`Failed`, `Withdrawn`: a transition not taken in time, which will never be made, or
`InProgress`); `wait(timeout)` outside a step. `crom top` measures topics with the same.
`system_view(what)` of the manager asks what `crom <what> --json` says (`"graph"`, `"node list"`,
`"topic info"` with its topic...) without waiting either (D-151): a step that watches the system
asks in one cycle and looks at its outcome, `AskedOutcome::Told`, in a later one.

## Who did what: `crom::audit`

Every change asked of a running system through `crom::remote`, `crom::manage` (and its
`Manager`), `crom::clock`, `crom::faults` or the modes is written by the function that asks
it, and again where it is made ([`crom audit`](cli.md#crom-audit)). A program that acts for
somebody says who, once: `crom::audit::set_actor("crom-web:alice")` (or `CROM_ACTOR` in its
environment, which the other languages use). `crom::audit::entries(&domain)` gives what the
record of a domain holds, oldest first; `crom::audit::note` writes an entry of a change of the
program's own.

## Timing

`Rate::new(hz)` keeps a period without drift (`sleep()` waits until the next tick, not
"what is left"); `missed()` counts the ticks it could not keep. `crom::Throttle::new(period)`
lets something through at most once per period (`allow()`): a message a step would
otherwise repeat in every cycle.
