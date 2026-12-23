# C++ API

The `crom_cpp` package: headers only, C++17. Every failure is a `crom::Error` with a
`status()` that says what kind it is.

## A talker and a listener

```cpp
#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component component("talker");
  auto chatter = component.connect_out<crom::example_interfaces::msg::String>("/chatter");
  crom::Rate rate(1.0);
  crom::example_interfaces::msg::String message;
  for (std::uint64_t count = 1; crom::ok(); ++count) {
    message.data = "Hello World: " + std::to_string(count);
    chatter.set(message);
    rate.sleep();
  }
}
```

```cpp
#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component component("listener");
  auto chatter = component.connect_in<crom::example_interfaces::msg::String>("/chatter");
  crom::Rate rate(100.0);
  while (crom::ok()) {
    chatter.drain(
      [](const crom::example_interfaces::msg::String & message, const crom::SampleInfo &) {
        std::cout << "I heard: [" << message.data << "]" << std::endl;
      });
    rate.sleep();
  }
}
```

These are `talker_cpp` and `listener_cpp` in `crom_examples`. They talk to the Rust ones
and to ROS 2 nodes.

## Starting, stopping and errors

A program starts and ends as in ROS 2: `crom::init(argc, argv)` first, then work while
`crom::ok()`.

- **`crom::init(argc, argv)`** takes SIGINT (Ctrl-C) and SIGTERM (what systemd,
  `crom deploy stop` and `kill` send) for an orderly stop, and gives `argv` to the
  components, which take their settings from it (`--ros-args -r __node:=other`,
  `-p name:=value`). It is optional, and may be called again: without it, the first
  `crom::ok()` takes the signals, and the components read the command line of the process.
  `crom::init()` with no arguments does the same with that command line.
- **`crom::ok()`** is true until something asks the program to stop. It is one atomic load:
  call it as often as you like, in a real-time loop too.
- **What asks for a stop.** The first SIGINT or SIGTERM: the loop sees `ok()` false at its
  next turn, and every wait of CROM (`Rate::sleep()`, a client waiting for its answer, a
  run between two cycles) wakes at once instead of finishing its time. A **second** signal
  ends the process at once, as it would without CROM: the way out of a program that does
  not look at `ok()`. And `crom::shutdown("reason")` from the program itself, from any
  thread.
- **`crom::why()`** says what stopped it, after the loop: nothing (`std::nullopt`) if
  nothing did, or a `crom::Why` with `kind` (`Signal` or `Requested`), `signal` (2 or 15)
  and `text`, ready to print: `"SIGINT (Ctrl-C)"`, `"SIGTERM"`, or the reason given. The
  first cause stays: a `shutdown()` after a Ctrl-C does not hide it.
- **Runs.** `component.run(...)` and `crom::run(...)` end in order with the same signals
  (`report.stop == crom::Stop::Shutdown`) and leave `ok()` false. A run whose step calls
  `cycle.stop()` ends alone: that does not stop the program.

```cpp
int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component robot("robot");
  // ...
  while (crom::ok()) {
    if (battery_low()) {
      crom::shutdown("battery low");
    }
    rate.sleep();
  }
  std::cout << "stopped: " << crom::why()->text << std::endl;  // "SIGINT (Ctrl-C)", "battery low"
}
```

**Errors.** Every failure is a `crom::Error` (with `status()` and `what()`). After
`crom::init`, one that nobody catches is said in one line, `program: what happened`, and
the program ends with 1, instead of `terminate called after throwing an instance of...`
and an abort:

```
$ listener
listener: topic '/chatter' exists with type std_msgs/msg/String, not example_interfaces/msg/String
```

A `try`/`catch` of the program still gets its errors first, as always: catch them where
you want to do something about them (try again, use a default, close something of your own).
Two things to know:

- Without a `try`, C++ does not promise that destructors run before the program ends. For
  an error while starting it does not matter; for an orderly end after an error, catch it.
- Only `crom::Error` is said this way. Any other exception goes on to the handler there was
  before `crom::init` (`std::terminate` by default), so nothing of yours is hidden.

**With rclcpp in the same program**, leave the signals to CROM and look at `crom::ok()`:

```cpp
crom::init(argc, argv);
rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
// ...
while (crom::ok()) { executor.spin_some(); /* ... */ }
rclcpp::shutdown();
```

If both took the signals, the last one would win and the other would never see Ctrl-C.
`ros2_with_crom` in `crom_examples` is a complete program.

## Building

```cmake
find_package(crom_cpp REQUIRED)

find_package(crom_sensor_msgs REQUIRED)
find_package(crom_geometry_msgs REQUIRED)

add_executable(my_node src/my_node.cpp)
target_link_libraries(my_node crom::crom crom::sensor_msgs crom::geometry_msgs)
```

```xml
<depend>crom_cpp</depend>
<depend>crom_sensor_msgs</depend>
<depend>crom_geometry_msgs</depend>
```

## Messages

The types of a package of ROS 2 interfaces come from one package that generates them
once, from the installed definitions, and installs them: `crom_sensor_msgs` for
`sensor_msgs`, and so on (the usual ones are in [`crom_interfaces`](../crom_interfaces)). Linking `crom::sensor_msgs` is all it takes. They are
included and named as in ROS 2:

```cpp
#include "crom/sensor_msgs/msg/laser_scan.hpp"

crom::sensor_msgs::msg::LaserScan scan;          // a plain struct
scan.header.frame_id = "laser";       // std::string
scan.ranges.resize(360);              // std::vector<float>
```

| In the definition | In C++ |
|---|---|
| `float64 x` | `double x` |
| `string name` | `std::string name` |
| `float64[9] k` | `std::array<double, 9> k` |
| `float32[] ranges`, `int32[<=3] few` | `std::vector<float> ranges`, `std::vector<std::int32_t> few` |
| `geometry_msgs/Point p` | `crom::geometry_msgs::msg::Point p` |
| `uint8 KIND=1` | `static constexpr std::uint8_t KIND = 1` |
| a default value | the initial value of the field |

Each struct also has `TYPE`, `TYPE_HASH`, `==` and `!=`. A field whose name is a C++ keyword
gets a trailing underscore (`class_`). Bounds (`<=N`) are checked when a message is sent and
when it is received.

The types are `crom::<package>::msg::<Name>`, in `crom/<package>/msg/<name>.hpp` (and
`crom::<package>::srv::<Name>`, `crom::<package>::action::<Name>`), with `SharedPtr`,
`ConstSharedPtr` and `UniquePtr`. They are plain structures generated by CROM, in a namespace
and a directory of their own: a program can include them next to those of `rosidl`, and use
`rclcpp` too. A `wstring` is a `std::string` of UTF-8 text, as a `string` is (its view copies it: it is UTF-16 on the wire, as ROS 2 sends it, and its bound counts UTF-16 units); `crom::to_ros` and `crom::from_ros` convert it to and from the `std::u16string` of `rosidl`.

Each type also has its conversion to and from the one of ROS 2, in
`crom/ros/<package>/msg/<name>.hpp` (which includes both):

```cpp
#include "crom/ros/geometry_msgs/msg/twist_stamped.hpp"

geometry_msgs::msg::TwistStamped theirs = crom::to_ros(ours);         // CROM -> ROS 2
crom::geometry_msgs::msg::TwistStamped ours = crom::from_ros(theirs);  // ROS 2 -> CROM
```

With that header included, a port also takes the type of ROS 2 itself: code written for ROS 2
keeps its types, and nothing is converted by hand. The topic is that of CROM's type of the
same name (the same type for every tool and every language, the same bytes), and the port
converts at its border, field by field; `view()` reads CROM's view, in place. A type of ROS 2
without its header is refused when compiling, saying which one to include.

```cpp
#include "crom/ros/geometry_msgs/msg/twist_stamped.hpp"

auto cmd = component.connect_in<geometry_msgs::msg::TwistStamped>("/cmd_vel");
auto limited = component.connect_out<geometry_msgs::msg::TwistStamped>("/cmd_vel_limited");
```

`ros_types_cpp` in `crom_examples` is a complete program (a speed limiter, without `rclcpp`).

So an `rclcpp` node can keep its subscriptions, publishers and parameters, and hand to CROM
what ROS 2 does not give: an activity in real time, with its deadline, its life cycle and
`crom ps`, without making a component (below, "Without a component"). `ros2_with_crom` in
`crom_examples` is one: `/cmd_vel` taken by `rclcpp`, a motor driven at 500 Hz by CROM, its
state told on `/motor/velocity` by `rclcpp`, and the executor of `rclcpp` spun by a CROM
activity.

Ports by the name of their type carry CDR bytes as they travel, header included (what
`rclcpp::SerializedMessage` holds), for programs that move messages without looking inside:

```cpp
crom::GenericOut out = component.connect_out_generic("/odom", "nav_msgs/msg/Odometry");
out.set(bytes, size);                                   // not CDR little endian: Status::Argument
crom::GenericIn in = component.connect_in_generic("/cmd_vel", "geometry_msgs/msg/Twist");
in.drain([](const std::uint8_t * data, std::size_t size, const crom::SampleInfo & info) {...});
```

`crom_dds_bridge` is made of them. `crom::type_definition("sensor_msgs/msg/LaserScan")` is
the text of an installed type with the types it contains, as ROS 2 bags keep it, and
`crom::installed_types()` what is installed, as JSON
(`{"version":1,"interfaces":[...],"types":[...]}`): what a recorder needs. Example:
`type_info_cpp`.

For an interface package of your own, or one that has no companion yet, one call does it
(`crom_idl`):

```cmake
find_package(crom_idl REQUIRED)
crom_interface_package(my_interfaces DEPENDS std_msgs geometry_msgs)
```

## Components

```cpp
crom::Component component("planner");               // root namespace
crom::Component component("planner", "/robot1");
crom::Component other("planner", "/", 7, "");        // domain 7 (its default directory)
crom::Component tuned("planner", "/", {"prog", "--ros-args", "-p", "max_speed:=0.5"});
```

A component takes its domain from the environment (`ROS_DOMAIN_ID`, `CROM_SHM_DIR`) unless
it is given one (and a directory of shared memory, empty for the default), and its
remappings and parameters from the command line of the process unless it is given its own
arguments (the first the name of the program, as in `argv`).

| | |
|---|---|
| `connect_in<T>(topic, options = {})` | open a topic for reading: an `In<T>` |
| `connect_out<T>(topic, options = {})` | open a topic for writing: an `Out<T>` |

`crom::Options`: `capacity` (largest message: by default what its type allows, or a small
start that grows; `crom::Options::with_capacity(n)`), `max_readers` (64), `fixed` (memory
reserved whole and never grown, for real time; `.as_fixed()`), `wait_free_readers`, and
the QoS announced to ROS 2 (`depth`, `reliable`, `transient_local`). With
`local = true` the topic stays on this machine: an output is not sent outside, an input is
not fed from outside, even when a ROS 2 node publishes the topic. With `integrity = true`
(`.with_integrity()`) an output adds a check to what it writes and an input refuses what does not
match (damaged, of another topic, without a check) as if it had not come; every writer of the
topic must add it ([features](features.md#checked-messages)). With `valid_for`
(`.with_valid_for(std::chrono::milliseconds(300))`) each message of an output is good for
that long after it is published: older, every reader of CROM takes it as none (`deadman` in
the examples) ([features](features.md#messages-that-expire)).

## Inputs: `crom::In<T>`

| | |
|---|---|
| `get()` | pointer to the latest value, or `nullptr` if nothing was ever written; valid until the next call |
| `view()` | the latest value read in place (`std::optional<T::View>`): strings are `std::string_view` and byte buffers `crom::cdr::Bytes`, borrowed from the shared memory until the next call on the input; nothing is copied |
| `updated()` | whether a value newer than the last one read is available |
| `wait(timeout)` | sleep until there is one; not for a thread that must not block |
| `get_fresh(max_age)` | the value only if it is at most that old |
| `age()` | how old the last value is, by the clock of the domain (simulated or recorded time too) |
| `drain(f)` | call `f(const T &, const crom::SampleInfo &)` with the new value of every writer, oldest first |
| `info()` | sequence number, source timestamp and writer of the value last read |
| `has_writer()`, `writers()` | whether the topic has live writers, and how many |
| `remap(topic)`, `remap_when_ready(topic, timeout)` | point the input at another topic |

```cpp
if (const auto * scan = laser.get()) {
  use(*scan);
}
```

`view()` is for big messages, like images and point clouds: `get()` decodes the message into
a value of its own (the data is copied), `view()` reads it where it is. A type with no strings
and no byte buffers has itself as its view. Inside a step the view is the picture of when the
cycle began, as `get()` is. It is a reading, as `get()` is: afterwards `updated()` says whether
a newer value came. Read an input with one of the two.

```cpp
if (const auto image = camera.view()) {
  process(image->data.data(), image->data.size(), image->encoding);   // no copy
}
```

## Outputs: `crom::Out<T>`

| | |
|---|---|
| `set(value)` | publish; returns the sequence number. Encoded straight into shared memory |
| `capacity()` | largest message it accepts |
| `readers()` | how many inputs read it right now (one of them the gateway, while somebody outside asks for the topic): for work only worth doing when somebody looks |
| `remap(topic)` | move the output to another topic |

A message larger than the capacity throws `crom::Error` with `Status::TooLarge`, and
nothing is published.

## A cycle: `Component::run`

For a component that does the same thing at a fixed rate, `run` takes care of the loop:

```cpp
auto scan = component.connect_in<crom::sensor_msgs::msg::LaserScan>("/scan");
auto cmd = component.connect_out<crom::geometry_msgs::msg::Twist>("/cmd_vel");
scan.set_max_age(150ms);

const auto report = component.run(
  crom::Schedule::hz(100.0), crom::Inputs(scan), [&](crom::Cycle & cycle) {
    const auto * reading = scan.get();      // never null here: the contract says so
    cmd.set(compute(*reading, cycle.now()));
  });
```

- **A picture of the inputs.** What each input in `crom::Inputs(...)` held when the cycle
  began is what `get()` gives during the whole step, whatever is published meanwhile.
  (`drain` still looks at the topic.)
- **Freshness as a contract.** An input with `set_max_age` must have a value that recent,
  or the step does not run in that cycle: the cycle is *held* and counted.
- **A fixed schedule.** `Schedule::hz(f)` or `Schedule::every(period)`. The first cycle
  starts at once and the next ones at fixed instants, without drift. Cycles that a long
  step ran over are skipped, not replayed, and the schedule keeps its phase.
- **Monitors.** `.deadline(d)` says how long a cycle may take (by default, the period). The
  `RunReport` counts `steps`, `held`, `deadline_misses` and `skipped`, and gives `max_step`
  and `max_late`.
- **Reactions.** A missed deadline is said, at most every ten seconds.
  `.on_miss(crom::Miss::Stop, 3, 5)` stops after 3 misses in the last 5 cycles (at most
  64); `Miss::Deactivate` takes the component to inactive, and `Miss::Fault` runs the error
  processing of ROS 2 (`Transition::Error`: accepted, unconfigured; refused, finalized).
  `.on_stale(miss, n)` does the same after `n` cycles in a row held by a stale input. A run
  stopped this way ends with `Stop::DeadlineMissed` or `Stop::Stale`.
- **The daemon gone.** The modes, the restarts, the network and what cleans up after a process
  that died are kept by `cromd`; without it a cycle goes on, and says it once, when the
  daemon has been gone for 3 s (after it was seen: a program without a daemon from the
  start, while developing, says nothing), and once more when it is back. `.on_daemon_lost(crom::Miss::Stop, 2s)` reacts as the others, and stops with
  `Stop::DaemonLost` (`watchdog_cpp daemon` in the examples).
- **A budget.** `.budget(5ms)` says the step takes at most that (at most the deadline):
  `crom check` uses it to prove, before anything runs, that the real-time cycles of a
  machine fit in its processors ([CLI](cli.md#crom-check)). A step that takes longer is
  counted (`report.budget_overruns`) and said.
- **No allocation in real time.** `crom_watch_allocations(my_program)` in CMake links
  `libcrom_watch`, which tells the core of every `malloc` (and so every `new` and every
  container that grows): one made inside a real-time step is counted
  (`report.allocations`, `crom ps`) and said at most every ten seconds.
  `.on_alloc(crom::Miss::Stop)` ends the run with `Stop::Allocated` instead. Without it,
  nothing is watched and `crom ps` says nothing of it; `LD_PRELOAD=libcrom_watch.so` does
  the same for a program already built.
- **A step that does not end.** A step that is still running after ten times its deadline
  (at least one second) is said, and `crom ps` shows it stuck; when it ends after all, that
  is said too. `.on_stuck(2s, crom::Stuck::Exit)` sets the time and ends the process with
  code 70 instead, for whoever supervises it to start it again (`crom deploy` units
  restart it).
- **An orderly end.** The run ends when the step calls `cycle.stop()`, after
  `.max_cycles(n)`, on SIGINT or SIGTERM (the cycle in progress finishes first; a second
  signal terminates the process; `.handle_signals(false)` leaves them alone), or when the
  step throws: the exception leaves `run()`.

- **Real time.** `.realtime(crom::Realtime::Required)` (or `IfPermitted`) runs the cycles
  under real-time scheduling, with the memory of the process kept in RAM. The priority
  follows from the deadline, the shorter the higher (1 ms is 80, 10 ms is 70).
  `.cpu(n)` ties the cycles to one processor (also without real time), and `report.realtime` is the priority they
  ran with. The system has to allow it (`ulimit -r`, `ulimit -l unlimited`); with
  `Required`, `run()` throws an error that says what is missing. A real-time step must not
  block or run without end.

- **Traces.** Every step is traced without asking. `auto plan = cycle.span("plan");` marks
  a stretch inside the step, until the value is destroyed. `crom trace` shows both. A
  literal name is not copied; a name made at run time (that of a plugin, say) goes in a
  `crom::SpanName`, made once outside the cycles, so the span takes no memory in a
  real-time step: `crom::SpanName name("mpc.update_rt");` ... `auto s = cycle.span(name);`.
  A `std::string` is copied.

`cycle.number()`, `cycle.now()` (the same for the whole step) and `cycle.late()` tell
the step about its cycle. `crom::shutdown("reason")` ends every run of the process (see
Starting, stopping and errors).

`cycle.now()` is a `crom::Time`: an instant of the clock of the domain (the system's, a
simulator's or a recording's). What is between two is a `crom::Duration`, with a sign, like
`rclcpp::Duration`; it converts from `std::chrono` (`500ms`) and to it (`to_chrono()`). Their
arithmetic saturates instead of overflowing, and `to_msg<crom::builtin_interfaces::msg::Time>()` /
`from_msg()` work with any message that has `sec` and `nanosec`:

```cpp
const crom::Time now = cycle.now();
if (now - last_seen > crom::Duration(500ms)) {/* stale */}
msg.header.stamp = now.to_msg<crom::builtin_interfaces::msg::Time>();
```

### A life cycle

Every component has the life cycle of a ROS 2 managed node, and its step only runs while it
is active. With `run(schedule, inputs, step)` the transitions are simply made when they are
asked for (`crom lifecycle set`). A fourth argument is the code of the component for them:

```cpp
auto schedule = crom::Schedule::hz(10.0);
schedule.start_in(crom::State::Unconfigured);
component.run(
  schedule, crom::Inputs(input), [&](crom::Cycle & cycle) {work(cycle);},
  [&](crom::Transition transition) {
    if (transition == crom::Transition::Configure) {return open_the_device();}
    return true;
  });
```

Returning `false` refuses the transition: the component stays in the state it was in, and
whoever asked is told. An exception is not a refusal but a failure: the transition is refused
and the run ends, the exception leaving `run` (a refused `configure` would otherwise leave it
waiting for ever). The run ends with `crom::Stop::Finalized` when the component is shut
down. `heater.cpp` in `crom_examples` is a complete program.

A component with code for its transitions, or that does not start active, is a managed
node for ROS 2 as well: `ros2 lifecycle nodes|get|list|set` work on it.
`Schedule::lifecycle_services(bool)` says it outright, either way.

### A component written as a class

A class derived from `crom::Component` overrides `step()` and, if it wants, `on_transition()`
(D-157). `run`, `Loop::add` and `Sequence::add` take it without a closure:

```cpp
class Motor : public crom::Component
{
public:
  Motor() : crom::Component("motor") {}
  void step(crom::Cycle & cycle) override {...}
  bool on_transition(crom::Transition t) override {...}   // optional: accepts by default
};

Motor motor;
motor.run(crom::Schedule::hz(10.0));          // or run(schedule, crom::Inputs(...))

crom::Loop main_loop("main_loop", crom::Schedule::hz(500.0));
main_loop.add(motor).hz(100.0);               // add(motor, crom::Inputs(...)) with ports
crom::run(main_loop);                         // loops of the process, no component needed
```

`add()` does not compile a class without `step()`; `run()` of one throws `component 'x' has
no step`. A class always takes part in its transitions, and offers the services of a ROS 2
managed node only when its schedule says so (`lifecycle_services(true)`) or it does not start
active; in a loop or sequence, when it overrides `on_transition()`. The step of an activity
can be a method: `count_.step(this, &MyNode::count)`. So can the step of a stage, which
suits a component with several steps in several loops: `rt.add(controller,
&Controller::cycle_rt)`, `main.add(node, crom::Inputs(abort), &Node::follow_goals)`, or a
method of another object for that component, `rt.add(sensors, *this, &System::sense_rt)`
(the stage is still the component's). `std::cout << report` prints a report
in one line. `inheritance_cpp`, `inheritance_lifecycle_cpp` and `inheritance_activities_cpp`
in `crom_examples` are complete programs.

Several components of one process can have **one life cycle**: `sensors.follow(system)`,
before `sensors` has any cycle, makes the life cycle of `system` its own. Every cycle of
`sensors` then follows where the main cycles of `system` take it: they run while it is
active and end when it is shut down, and it is `system` that is asked for transitions and
runs code for them. `component.state()` tells where a component is; `component.name()` and
`component.node_namespace()`, what it is called.

Each one can bring its own code for the transitions: `sensors.follow(system,
[](crom::Transition t) {return ...;})` (an exception fails: refused, and the run of the
leader ends with that error). Going up
(configure, activate) the leader makes it first and then its followers, in the order they
followed; if one refuses, those that made it are taken back (cleanup, deactivate) in
reverse order and nobody changes state. Going down (deactivate, cleanup, shutdown) the
group stops starting steps and waits for those in progress, in every thread; then the
followers make it in reverse order and the leader last, and the group goes down whoever
refuses: a refusal is said, it does not leave part of the group behind. No code for a
transition runs during a step of the group. Code that tries to change its own group
(another transition, a new member) is told no; a member dropped from it is left out at
once. A transition can also be made by hand, with no cycle of the group running:
`system.transition(crom::Transition::Configure, code)`, for programs without cycles and
for tests. A run goes on from where the component is. `group_cpp` in `crom_examples` is a
complete program.

### Several components in a fixed order: `crom::Sequence`

```cpp
crom::Sequence sequence;
sequence.add(sensor, [&](crom::Cycle & cycle) {raw.set(read(cycle));});
sequence.add(filter, crom::Inputs(raw_in), [&](crom::Cycle &) {/* ... */});
sequence.add(controller, crom::Inputs(filtered_in), [&](crom::Cycle &) {/* ... */});
const auto report = sequence.run(crom::Schedule::hz(100.0));
```

Every cycle runs the step of each component in the order they were added, in one thread.
A component takes the picture of its inputs right before its own step: it works on what
the components before it published in this same cycle. Each one keeps its freshness
contracts (its step is held if they do not hold; the others still run), its counters
(`report.stages`, in order), and its line in `crom ps` and `crom trace`. The real-time
scheduling and the end of the run are those of the sequence (`report.whole`), and so are the
rate and the deadline unless a component says otherwise. The components and their inputs
must outlive the run. `pipeline.cpp` in `crom_examples` is a complete program.

What `add` returns says more about a component:

```cpp
sequence.add(controller, crom::Inputs(scan), command).hz(30.0);          // its own rate
sequence.add(planner, crom::Inputs(map), plan).every(500ms).deadline(200ms);
sequence.add(driver, work, [&](crom::Transition transition) {return ready(transition);});
```

- **A rate of its own.** `.hz(f)` or `.every(period)`: the component runs in the first
  cycle of the sequence at or after each of its own instants, without drift, instead of in
  every one. Thirty times per second in a sequence at fifty is thirty times per second.
  It cannot be more often than the sequence. `crom ps` shows each component at its rate.
- **Its deadline.** `.deadline(d)` is how long after the start of the cycle of the sequence
  the component may end; by default, the deadline of the sequence.
- **Code for its transitions.** A fourth argument to `add`, as in `Component::run`: in a
  cycle of the sequence a component is first taken through the transitions asked of it,
  and then its step runs, if it is active. `.start_in(state)` is where it starts.

### A fast loop and a slow one in one component

A component can have other cycles besides its main ones, each with a name, its rate and
its thread:

```cpp
// On its own:
std::thread fast([&] {component.run_as("fast", crom::Schedule::hz(500.0), crom::Inputs(imu), balance);});
component.run(crom::Schedule::hz(10.0), crom::Inputs(map), plan);

// Or as a stage of another sequence:
fast_sequence.add(controller, crom::Inputs(scan), command).cycle("fast").hz(50.0);
slow_sequence.add(controller, crom::Inputs(map), plan);
```

`crom ps` and `crom trace` show them as `/component:name`. The component has one life
cycle: its main cycles take it through it, and the others follow (their step runs while the
component is active). The parameters are served by the main cycles, between their steps; a
step of the others that needs one value from start to end reads it once.
`component.tf("fast")` is the picture of the frames those cycles keep. A component has one
cycle with each name at a time, and one main cycle. `two_rates.cpp` in `crom_examples` is a
complete program.

### A stage that also runs when another one asks: triggers

```cpp
auto news = rt.trigger("news");                  // of a crom::Loop or a crom::Sequence
rt.add(sensors, crom::Inputs(scan), [&](crom::Cycle &) {
    if (scan.updated()) {news.raise();}          // only in the step of a stage that declared it
  }).raises(news);
rt.add(localizer, ports, step).hz(50.0).on(news).at_most(100.0);
```

A stage runs by its rate, or in the cycle in which a stage before it raises a trigger it
listens to (`on`): in the same cycle, in order, with its next cycle by the clock a whole
period later. Nothing else raises a trigger: a stage that merely runs or publishes triggers
nobody, and `raise()` outside the step of a stage that declared it (`raises`) throws.
`at_most(hz)` is the most often the stage runs: a trigger that comes sooner waits for the
first cycle that is not, and several that wait are one, so a fast sensor never drags a loop
to its rate. `run` refuses what cannot work: `on` for a trigger no stage before raises, a
trigger nobody raises or nobody listens to, an `at_most` below its rate or above the
loop's. A stage that already runs in every cycle may listen too: nothing changes for it. In `crom trace`, a cycle run for a trigger is marked
`triggered` and a trigger that waited `deferred`.

```cpp
const crom::TopicTrigger scans = rt.trigger("scans", {"/scan", "/imu"});  // raised by the core
rt.add(perception, crom::Inputs(scan), [&](crom::Cycle &) {
    if (scans.has_new("/scan")) {...}                                     // or has_new(0), fired()
  }).on(scans).at_most(50.0);
rt.add(sensors, crom::Inputs(scan, imu), step).on_new_data();             // on its own inputs
```

A stage can also run **as soon as new data comes** (D-156), also between the cycles of its
sequence, which wakes up for it: a trigger the core raises when a sample arrives on its
topics, or the data of the stage's own inputs. A cycle woken by data runs only the stages
that listen; the others wait for the clock, whose instants stay where they were. For data,
`at_most` bounds the runs for data, besides those of the clock (so it may be more often than
the sequence); without it, as many runs for data as the sequence has cycles. In the step,
`fired` and `has_new` say whether, and on which topic, there is data the stage has not had
since its last run. The topics are watched without reading them: a watcher in the slot's
table of readers, which the writer wakes and nobody counts as a reader. `TopicTrigger` has no `raise()`. `on_data` in
`crom_examples` is a complete program.

A component that configures itself again does not end its run. `component.when_quiet(work)` leaves work
to be done a moment later by the thread that drives the life cycle, with no step in progress
in any cycle of the component or of its group, and never waits: it can be asked in a step.
Inside, the transitions of the group are made by hand and parameters set; what is asked from
outside meanwhile (`crom lifecycle set`) waits for it, and nothing is lost. An error of the
work ends the run. A rate that is part of the configuration is given as a function:
`hz([&] {...})` and `at_most([&] {...})` are asked each time the component becomes active, before its first
step, and one that cannot be ends the run. The rate of a loop itself does not change while it
runs. A step sees what its loop has counted so far in `cycle.deadline_misses()` and `cycle.skipped()`.

```cpp
rt.add(planner, ports, plan).hz([&] {return planner_rate.get();});
robot.when_quiet([&] {
  robot.transition(crom::Transition::Deactivate);
  planner_rate.set(20.0);
  robot.transition(crom::Transition::Activate);
});
```

### Activities and loops: threads CROM makes

```cpp
auto control = base.activity("control", crom::Schedule::every(2ms).realtime(crom::Realtime::IfPermitted));
control.step(crom::Ports(encoders, motors), [&](crom::Cycle & cycle) {/* ... */});
auto plan = base.activity("plan", crom::Schedule::hz(10.0));
plan.step(crom::Ports(cmd_vel), [&](crom::Cycle & cycle) {/* ... */});
crom::Loop rt("rt", crom::Schedule::hz(200.0));
rt.add(localizer, crom::Inputs(odom), [&](crom::Cycle & c) {localizer.predict(c);});
const auto reports = crom::run(base, {&control, &plan}, {&rt});  // optional: start state, on_transition
```

An activity is one way a component runs: its schedule, its ports and its step, in a thread
CROM makes, prioritizes and stops; a `crom::Loop` is a `Sequence` with a name and its
schedule, run the same way. Nobody writes a thread, a lock or a barrier. The ports given
become the activity's or the loop's own: while it runs, its outputs are written from its
steps only (`crom::Status::Activity` otherwise), and its inputs show, during each step, what
their topics held when its cycle began. `crom::run` runs them until one ends: the others end
with it (`crom::Stop::Together`). The thread that calls it looks after the life cycle (with
`on_transition`, if given) and the parameters, with no step of any of them in progress: one
that would start meanwhile holds its cycle, so one in real time never waits. What a step
throws ends the run, and leaves `run` once everything stopped. `RunReports` has one report
per activity and, per loop, its whole and its stages. `crom trace` shows each loop as a
whole too, as `/component:loop.name`, next to its stages. `activities.cpp` in `crom_examples` is a
complete program.

**Without a component.** A program of ROS 2 that only wants a schedule, a deadline,
reactions, real time and `crom ps` for some of its code does not need to make a component:

```cpp
crom::Activity control("control", crom::Schedule::every(2ms).deadline(1ms).realtime(crom::Realtime::IfPermitted));
control.step(crom::Ports(order_reader), [&](crom::Cycle & cycle) {/* ... */});
crom::Activity ros("ros", crom::Schedule::hz(100.0));
ros.step(crom::Ports(order_writer), [&](crom::Cycle &) {executor.spin_some(0ms);});
const auto reports = crom::run({&control, &ros});   // optional: start state, on_transition
const crom::Time now = crom::now();                  // the clock of the domain, outside a step
```

These activities are of the component of the process: one per process, made when first
needed, called as the program (`/ros2_with_crom`), in the domain of the environment. CROM
sees it as any component (`crom ps`, `crom trace`, `crom lifecycle set /ros2_with_crom
deactivate`); ROS 2 does not see it at all: it offers no services and no topics, and the
program has its own nodes. An activity of the process runs with `crom::run(activities)`, and
one of a component with `crom::run(component, ...)`: mixing them is refused.
`ros2_with_crom` in `crom_examples` is a complete program.

Between activities, without locks:

```cpp
crom::Shared<Costmap> map("map");            // the latest value, of any type that can be copied
crom::Mailbox<Notice> notices("notices", 8); // notices, in order, 8 at a time, of any type
auto writer = map.writer();       // to one activity: writer.publish(costmap);
auto reader = map.reader();       // to another: const Costmap * now = reader.get();  (null before the first)
auto sender = notices.sender();   // anybody: sender.send(Notice{...}) is false when full
auto receiver = notices.receiver();  // one: receiver.drain([](const Notice & n) {...});
```

`Shared` is the latest state of something: one writer, up to 16 readers, nobody waits, and a
reader sees one value for the whole step. `Mailbox` carries notices: anybody sends, and the
one that holds the receiver takes them in order, each once. The writer and the receiver
given to a step belong to its activity.

The values are of any type, messages or not, and stay in the program as they are: nothing
is encoded and nothing has a size to declare. The core only says which value is the latest
and which ones are being looked at. So `reader.get()` is not a copy: it points at the value
in place, which the writer never touches while that reader looks at it, until the reader
asks again (`reader.value()` is the same as a reference, and throws before the first
value). `writer.publish(value)` copies `value` over one published before that nobody looks
at any more, so a vector that already has its capacity allocates nothing;
`writer.fill([&](Costmap & next) {...})` fills the next value in place, without a copy;
`writer.write()` is the writer's own copy to change in parts, published with `publish()`.
A mailbox moves each message in and out (`receiver.take()` gives the next one, if any).

State too large to copy in every cycle, that one activity changes in parts and another looks
at, is a `crom::Guarded`:

```cpp
crom::Guarded<Costmap> costmap("costmap", Costmap(2000, 2000), {&map, &control});
costmap.with([&](Costmap & c) {c.paint(cell);});                     // in map's step
const double cost = costmap.with([&](Costmap & c) {return c.at(cell);});  // in control's
```

It is reached only inside `with`, which holds it and returns what the function returns (a
value: the state is not reached outside); what the function throws leaves `with` once the
state is given back. Only the activities and loops given use it while they run
(`crom::Status::Activity` from anywhere else); before and after, any thread. One made with
no users is anybody's at any time (a blackboard the whole program shares): the description
of the program gives it to every one of its cycles, and `crom check` counts the most it is
held (`max_hold`) as what any of them may wait. A `with` inside
another one throws too: guarded states never lock each other. Its lock inherits priority,
and free it costs one atomic operation. `max_hold(d)`, before its users run, declares the
most any `with` holds it: the blocking `crom check` counts for the activities of more
priority; a longer hold is counted (`hold_overruns` in `stats()`) and said by the
cycle of the step. `stats()` gives what it measured; `crom ps` shows the same for each
activity. Copies are the same state. `costmap_guard.cpp` is a complete program.
A name that ends with `*` is a family (D-150): it stands for itself and for every other guarded
state of the process whose name starts the same (`nav_state*`: `nav_state_pose`,
`nav_state_map`), also those made while it runs. The description says it once, with one
`max_hold` for any of them, and `crom check` counts one wait for each task of less priority.

## Actions

```cpp
#include "crom/example_interfaces/action/fibonacci.hpp"
using crom::example_interfaces::action::Fibonacci;

// A server, one goal at a time: its step asks for the goal and works on it.
auto fibonacci = component.serve_action<Fibonacci>("/fibonacci");
fibonacci.accept_if([](const Fibonacci::Goal & goal) {return goal.order >= 0;});   // optional
component.run(schedule, [&](crom::Cycle &) {
    const auto * goal = fibonacci.goal();
    if (goal == nullptr) {return;}
    if (fibonacci.started()) { /* a new goal: start from scratch */ }
    if (fibonacci.stop_requested()) {
      fibonacci.canceled(so_far);
    } else if (done) {
      fibonacci.succeed(result);
    } else {
      fibonacci.feedback(news);
    }
  });
```

```cpp
auto fibonacci = component.action_client<Fibonacci>("/fibonacci");
// One call, in a program without a cycle:
const auto outcome = fibonacci.ask(goal, 60s, [](const Fibonacci::Feedback & news) { /* ... */ });
// outcome.status (crom::GoalStatus::Succeeded, Canceled or Aborted), outcome.result

// In a step, which must not wait: send, and look in the cycles that follow.
fibonacci.send(goal);
if (auto news = fibonacci.feedback()) { /* the latest news */ }
if (auto outcome = fibonacci.result()) { /* it ended */ }
fibonacci.stop();                          // ask the server to stop
```

`crom::example_interfaces` brings the type of the action
(`example_interfaces/action/fibonacci.hpp`), with its `Goal`, `Result` and `Feedback`. There is nothing to keep track
of: no goal handles, no callbacks, no thread. `goal()` is also what attends whoever asks
for results or asks to stop: call it in every step. A goal that arrives while another is
pursued replaces it (`stop_requested()` tells), waits its turn or is rejected:
`when_busy(crom::WhenBusy::Replace | Queue | Reject)`, the first by default. `ask` throws a
`crom::Error` (`Status::Unanswered`) if nobody serves, the goal is not taken, or it does
not end in time, and is refused inside a step (`Status::WouldBlock`).
`fibonacci_action_server.cpp` and `fibonacci_action_client.cpp` in `crom_examples` are
complete programs.

A server that pursues **several goals at once** has them by name (`crom::GoalId`, 16
bytes): `component.serve_action_goals<A>(name)` gives a `GoalsServer<A>` with
`take_goal()` (the next goal asked for, with its name, to `accept(id)` or `reject(id)`),
`take_cancel()` (the next one asked to stop), `pursued()`, `status(id)`, and
`feedback(id, ..)`, `succeed(id, ..)`, `abort(id, ..)`, `canceled(id, ..)`.

## Time

`component.now()` and, inside a step, `cycle.now()` (the same for the whole step)
are the time of the domain: the clock of the system, or what a simulator or a recording
that is played back say, for every component at once. What is published is stamped with
it, cycles are its instants and freshness is judged by it; nothing has to be set in the
component.

When the time of the domain starts again (another source, or a jump back: a simulator that
restarts, a recording played from its start), `cycle.time_reset()` is true in the next
step: what the step keeps with stamps of the time before is of another time.

## Transforms: TF

```cpp
// Telling where frames are.
auto told = component.tf_broadcaster();
told.send_static("base_link", "laser", crom::Transform::from_translation(0.2, 0.0, 0.3));  // once
told.send("odom", "base_link", cycle.now(), crom::Transform::from_xy_yaw(x, y, yaw));    // in the step

// Asking.
auto tf = component.tf();
component.run(schedule, [&](crom::Cycle & cycle) {
    if (const auto found = tf.at("map", "laser", cycle.now())) {
      // found->transform, found->stamp, found->extrapolated
    } else {
      // tf.why() says what is missing: ask again in the next cycle
    }
  });
```

`tf.at(target, source, when)` is what takes data in `source` to `target` at an instant,
interpolated between the two transforms that surround it, as `tf2` does; `tf.latest(target,
source)` is the latest there is; `tf.at_through(...)` goes through a frame that does not
move, for "where is now what I saw then". They return a `std::optional`: a transform that
is not known is not an exception, and `tf.why()` says what is missing. `crom::Transform`
has `translation` and `rotation` (x, y, z, w), `then`, `inverse`, `apply`, `yaw`,
`from_translation` and `from_xy_yaw`.

A lookup never waits. `run()` takes in what arrived when each cycle begins, and the
picture holds still during the step; a program with a loop of its own calls `tf.update()`.
A little ahead of the latest transform a lookup is answered by going on at the speed the
frames had (`found->extrapolated` tells): 50 ms, or one and a half times the usual interval
between the transforms of the slowest frame on the way if that is further (75 ms for a
frame told at 20 Hz). `tf.set_future_extrapolation(..)` changes the 50 ms, and zero turns
it off; `set_extrapolation_window` is the stretch of the past the speed
is measured over, and `set_cache` how long transforms are kept (ten seconds).
`tf.set(parent, child, stamp, transform)` and `tf.set_static(..)` tell this buffer, and
nobody else, what its component already knows, before it comes back on `/tf`.
`tf_broadcaster.cpp` and `tf_listener.cpp` in `crom_examples` are complete programs.

## Parameters

```cpp
crom::ParamOptions limits;
limits.description = "How fast to go, in m/s";
limits.range = {0.0, 2.0};
auto max_speed = component.param("max_speed", 1.0, limits);
auto label = component.param("label", "Cruising");

component.run(schedule, [&](crom::Cycle &) {
    if (max_speed.updated()) { /* it changed since the last get() */ }
    const double limit = max_speed.get();
    // ...
  });
```

The default fixes the type: `bool`, `std::int64_t` (an `int` works), `double`,
`std::string`, or a `std::vector` of one of them (of `std::uint8_t` for bytes). The value
is the default unless one is given on the command line (`--ros-args -p max_speed:=0.5`, or `--ros-args --params-file robot.yaml` with a parameter file of ROS 2). A
value that breaks what was declared (another type, out of `range`, a change to a
`read_only` parameter) is refused (`required` in the options: no value of its own, one must
be given from outside, as a parameter declared without a default in rclcpp; `crom check`
says what is missing or wrong before anything runs): at the declaration and in `set()` it is a `crom::Error`,
from outside the one who asked is told why. Changes from outside are applied between
cycles by `run()`; a component with a loop of its own calls `component.serve_parameters()`
there. Declaring a parameter again the same way gives another handle of it, with the value
it has now: what a part of a component that is made again gets. `component.param_given(name)`
tells whether a value was given from outside. `component.param_names()` lists what was
declared and `component.param_values()` gives every parameter with its value now (a
`std::map` of `crom::ParamValue`, a `std::variant` of the types of a parameter): the whole
configuration of a component, to show it, save it or sign it.
`component.freeze_parameters(reason)` refuses from then on every change, from outside or
from inside, saying `reason` (parameters are still read, and new ones declared), until
`component.unfreeze_parameters()`: what a system whose configuration was checked does
before it moves. And
`crom::Component(name, ns, {"prog", "--ros-args", "-p", "max_speed:=0.5"})` makes a
component with a command line of its own. `cruise.cpp` in `crom_examples` is a complete
program.

## Messages for people

```cpp
component.info("ready");
component.warn("the map is " + std::to_string(age) + " s old");
```

```cpp
component.warn("%d of %zu readings left in '%s'", lost, total, name.c_str());   // as printf

static crom::Throttle rarely(2s);        // a message a step would repeat in every cycle
if (rarely()) {component.warn("no map yet");}
```

`debug`, `info`, `warn`, `error` and `fatal` (or `log(crom::Level, text)`) print on the
standard error of the program, in the format of ROS 2, and publish on `/rosout`. Messages
below `info` are left out unless `set_log_level` or `CROM_LOG_LEVEL` says otherwise. It
allocates: not for a step that runs in real time.

## Events: outputs that keep their messages

```cpp
crom::Options options;
options.history = 32;
auto events = component.connect_out<Event>("/events", options);
```

With `history`, the output keeps its last messages and `drain` on any input of the topic
delivers every one of them, oldest first. Without it a topic holds its latest value only.

## Services

```cpp
#include "crom/example_interfaces/srv/add_two_ints.hpp"
using crom::example_interfaces::srv::AddTwoInts;

// A server: its step answers what arrived.
auto service = component.serve<AddTwoInts>("/add_two_ints");
component.run(crom::Schedule::hz(100.0), [&](crom::Cycle &) {
    service.serve([](const AddTwoInts::Request & request) {
        AddTwoInts::Response response;
        response.sum = request.a + request.b;
        return response;
      });
  });
```

```cpp
// A client: ask now, look for the answer later.
auto service = component.client<AddTwoInts>("/add_two_ints");
AddTwoInts::Request request;
const std::uint64_t number = service.call(request);
// ...in a later cycle:
if (auto answer = service.take()) { /* answer->first == number, answer->second.sum */ }

// Or, in a program that may block, one call: it waits for the server, asks, and
// returns the answer (a crom::Error with Status::Unanswered says what was missing).
const auto response = service.ask(request);       // crom::service_timeout() (5 s) by default; ask(request, 1s)

// In a step, which must not wait: ask in one cycle, look in the ones that follow.
service.call(request);
if (auto response = service.answer()) { /* the answer to the last request, once */ }
```

Inside a step, `ask`, `call_wait` and `wait` are refused (`crom::Status::WouldBlock`), and
nothing is sent: a step has a pace to keep, and a slow server must not take it away.

`crom::example_interfaces` brings the type of the service
(`example_interfaces/srv/add_two_ints.hpp`), with its `Request` and its `Response`.

There are no callbacks. `Server::serve` answers every request that arrived, in order;
`take` and `reply` do it one at a time, for a server that answers later (the `crom::Ticket`
of a request goes with its answer). If the answer of one request throws, that request
gets no answer, the others are answered, and the exception is thrown at the end.
`Client::server_ready` tells whether somebody serves: a request made while nobody does is
asked to nobody, and a server does not do what was asked before it started. Every client
gets only its own answers. `Options::capacity` is the largest request and the largest
response. A server with no rate of its own waits for its requests:
`while (crom::ok()) { if (service.wait(1s)) { service.serve(add); } }` (refused inside a
step, which looks with `serve`). `add_two_ints_server.cpp` and `add_two_ints_client.cpp` in `crom_examples` are
complete programs.

## Rewiring from outside: `crom::remote`

For a program that rewires others while they run (a GUI, a supervisor), what `crom remap`
does: `crom::remote::ports()` (each component and its ports: declared, current, type,
and `kind`: `in`, `out`, `server`, `client`, `action_server` or `action_client`; a service
or an action moves as one),
`crom::remote::remap(node, {{port, topic}}, when_ready, timeout)` and
`crom::remote::reset(node)`. A component of another machine is reached through the daemons, named `machine:/node` if it is not on this one only. All or nothing; a failure is a `crom::Error` that says why.
`crom::remote::check(node, {{port, topic}})` says what a remap would do, without doing it:
the same checks, where the component runs (`it would not be done: ...` if one fails); a
remap checks again. Example: `switchboard_cpp`, which checks its whole plan before it
changes anything.

## The clock of the domain from outside: `crom::clock`

```cpp
crom::clock::pin("sim");                          // what crom clock pin does
std::optional<std::string> now = crom::clock::pinned();
crom::clock::unpin();
crom::clock::Restarted done = crom::clock::restart();  // crom fault clock reset
```

A pin lasts while the daemon of the domain lives (an error without one): `system`, `sim`, `gazebo` or `gazebo <world>`. Restarting the time is for a clock left behind: refused while a source holds it, and in a domain sealed without `faults: allowed`. The domain is the one of `ROS_DOMAIN_ID` and `CROM_SHM_DIR`. Example: `clock_pin_cpp`.

## Modes of the system: `component.modes()`

`auto modes = component.modes();` before the component runs (`component.modes("robot")` for
another machine). `names()`, `current()`, `status()` and `history()` ask the daemon: outside a
step. `modes.set("degraded")` never waits, inside a step too (`set("degraded", "why")` says
why, for the log): a `crom::ModeRequest`, whose `outcome()` is empty while the change is made
and then a `crom::ModeOutcome` (`reached`, or `now`, `why` and `how`: `crom::ModeHow::Failed`,
`Withdrawn` when a transition will never be made, `InProgress` when it is still being made,
or `Superseded`); `wait(timeout)` outside a step. A step asks `cycle.mode_changed()`, true in
its first step after the system reached another mode; `component.mode_epoch()` outside. Failures are `crom::Status::Mode`. Example:
`mode_manager_cpp`.

## The system as `crom` sees it

```cpp
std::string topics = component.system_view("topic list");        // JSON text
std::string info = component.system_view("topic info", "/scan");
auto top = component.system_watch();                             // `crom top --json`
std::string changed = top.look();
auto map = component.system_watch();                             // a watch for the map
std::string graph = map.graph();                                 // `crom graph --json`, rates
auto costs = component.system_watch();                           // a watch for usage
std::string used = costs.usage();                                // `crom usage --json`, rates
```

What `crom ps`, `crom graph`, `crom topic list`, `crom topic info`, `crom node list`, `crom service list`, `crom action list`, `crom clock` and `crom lifecycle list|get` say, as their `--json` says it (the same text, with its "version"; its types in TypeScript are in `@crom/types`), comes from the core, so that a tool written in any language sees the system as `crom` does. The other machines of the domain are asked: outside a step. `look_around` in `crom_examples` is a complete program. What each machine, process and cycle costs comes the same way, look after look (`crom usage --json`, D-154): rates from the second look, `null` on the first; `usage_watch` in `crom_examples` is a complete program. The text is read with a JSON library of your choice.

A tool that looks without being a component uses the free functions: `crom::system_view("topic list")` and `crom::system_watch()`, of the domain of the environment; one that also changes things, `crom::system_manager()` (transitions, parameters, `system_view("param describe", node)`) and `crom::system_modes()`, audited for its actor (`CROM_ACTOR`) (see [Extending crom](extending.md)).

## Other components, seen and asked

`component.observe("/pilot")` gives a `crom::ComponentView` (its state, cause, whether it is
stuck, its process and its cycles); `component.topic_watch("/scan")` a `crom::TopicWatch`,
whose `look()` gives the writers, age, size and rate since the look before of a topic,
without subscribing. Both outside a step. `component.manager()` (before the component runs)
asks without waiting: `transition("/pilot", crom::Transition::Deactivate)` or
`set_parameters("/pilot", {{"max_speed", 0.3}})` give a `crom::AskedRequest`, whose
`outcome()` is empty while it is made and then a `crom::AskedOutcome` (`done`, or `how` and
`why`); `wait(timeout)` outside a step.
`system_view(what)` of the manager asks what `crom <what> --json` says (`"graph"`, `"node list"`,
`"topic info"` with its topic...) without waiting either (D-151): a step that watches the system
asks in one cycle and looks at the outcome's text in a later one.

## Threads and lifetime

An input, an output or a parameter is used by one thread at a time; different objects (even
of the same topic) may be used from different threads. A component may be used from the
threads of its cycles at once. Inputs and outputs can be moved, and keep working after
their `Component` is destroyed.

### Smart pointers

As in rclcpp, the classes have the names of their pointers: `SharedPtr`, `ConstSharedPtr`,
`WeakPtr`, `ConstWeakPtr` and `UniquePtr`, and `make_shared(...)` and `make_unique(...)`,
which take the arguments of a constructor. That holds for `Component`, `Sequence`, `Rate`,
`Throttle`, `Tf`, `TfBroadcaster`, `In<T>`, `Out<T>`, `Param<T>`, `Server<S>`, `Client<S>`,
`ActionServer<A>` and `ActionClient<A>`. What a component gives is made shared from itself:

```cpp
auto component = crom::Component::make_shared("planner");
auto scan = crom::In<crom::sensor_msgs::msg::LaserScan>::make_shared(component->connect_in<crom::sensor_msgs::msg::LaserScan>("/scan"));
```

A class of yours gets them with `CROM_SMART_PTR_DEFINITIONS` (from `crom/macros.hpp`, which
`crom/crom.hpp` includes). A class derived from `Component` needs it too: otherwise its
`make_shared()` is the one of `Component`, which makes a plain component.

```cpp
class Planner : public crom::Component
{
public:
  CROM_SMART_PTR_DEFINITIONS(Planner)
  Planner() : crom::Component("planner") {}
};

Planner::SharedPtr planner = Planner::make_shared();
```

`CROM_SHARED_PTR_DEFINITIONS`, `CROM_WEAK_PTR_DEFINITIONS` and `CROM_UNIQUE_PTR_DEFINITIONS`
give one kind each, and `CROM_SMART_PTR_ALIASES_ONLY` only the names, for a class that is
not made directly (abstract, or with private constructors).

## `crom::Rate`

`crom::Rate rate(100.0)` (hertz) or `crom::Rate rate(10ms)`. `sleep()` waits until the next
tick without drift; `missed()` counts the ticks it could not keep.

## Who did what

Every change a program asks of a running system (rewiring, transitions, parameters, modes,
the clock, faults) is written where it is asked and where it is made, with the process
that asked: [`crom audit`](cli.md#crom-audit) shows it. A program that acts for somebody
says who with `CROM_ACTOR=crom-web:alice` in its environment.
