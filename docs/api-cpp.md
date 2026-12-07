# C++ API

The `crom_cpp` package: headers only, C++17. Every failure is a `crom::Error` with a
`status()` that says what kind it is.

## A talker and a listener

```cpp
#include "crom/crom.hpp"
#include "example_interfaces/msg/string.hpp"

int main()
{
  crom::Component component("talker");
  auto chatter = component.connect_out<example_interfaces::msg::String>("/chatter");
  crom::Rate rate(1.0);
  example_interfaces::msg::String message;
  for (std::uint64_t count = 1;; ++count) {
    message.data = "Hello World: " + std::to_string(count);
    chatter.set(message);
    rate.sleep();
  }
}
```

```cpp
#include "crom/crom.hpp"
#include "example_interfaces/msg/string.hpp"

int main()
{
  crom::Component component("listener");
  auto chatter = component.connect<example_interfaces::msg::String>("/chatter");
  crom::Rate rate(100.0);
  while (true) {
    chatter.drain(
      [](const example_interfaces::msg::String & message, const crom::SampleInfo &) {
        std::cout << "I heard: [" << message.data << "]" << std::endl;
      });
    rate.sleep();
  }
}
```

These are `talker_cpp` and `listener_cpp` in `crom_examples`. They talk to the Rust ones
and to ROS 2 nodes.

## Building

```cmake
find_package(crom_cpp REQUIRED)

add_executable(my_node src/my_node.cpp)
target_link_libraries(my_node crom_cpp::crom_cpp)
crom_generate_interfaces(my_node sensor_msgs/msg/LaserScan geometry_msgs/msg/Twist)
```

```xml
<depend>crom_cpp</depend>
<depend>sensor_msgs</depend>
<depend>geometry_msgs</depend>
```

## Messages

`crom_generate_interfaces(<target> <type>...)` generates one header per message type, and
per type it contains, from the installed ROS 2 definitions:

```cpp
#include "sensor_msgs/msg/laser_scan.hpp"

sensor_msgs::msg::LaserScan scan;          // a plain struct
scan.header.frame_id = "laser";       // std::string
scan.ranges.resize(360);              // std::vector<float>
```

| In the definition | In C++ |
|---|---|
| `float64 x` | `double x` |
| `string name` | `std::string name` |
| `float64[9] k` | `std::array<double, 9> k` |
| `float32[] ranges`, `int32[<=3] few` | `std::vector<float> ranges`, `std::vector<std::int32_t> few` |
| `geometry_msgs/Point p` | `geometry_msgs::msg::Point p` |
| `uint8 KIND=1` | `static constexpr std::uint8_t KIND = 1` |
| a default value | the initial value of the field |

Each struct also has `TYPE`, `TYPE_HASH`, `==` and `!=`. A field whose name is a C++ keyword
gets a trailing underscore (`class_`). Bounds (`<=N`) are checked when a message is sent and
when it is received.

The types are `<package>::<Name>`, in `<package>/<Name>.hpp`. They are not the ones `rosidl`
generates (`<package>::msg::<Name>`), and both can be used in the same program. They are
the same messages on the wire. `wstring` fields are not supported yet.

## Components

```cpp
crom::Component component("planner");               // root namespace
crom::Component component("planner", "/robot1");
```

| | |
|---|---|
| `connect<T>(topic, options = {})` | open a topic for reading: an `In<T>` |
| `connect_out<T>(topic, options = {})` | open a topic for writing: an `Out<T>` |

`crom::Options`: `capacity` (largest message, 64 KiB by default;
`crom::Options::with_capacity(n)`), `max_readers` (8), and the QoS announced to ROS 2.

## Inputs: `crom::In<T>`

| | |
|---|---|
| `get()` | pointer to the latest value, or `nullptr` if nothing was ever written; valid until the next call |
| `updated()` | whether a value newer than the last one read is available |
| `wait(timeout)` | sleep until there is one; not for a thread that must not block |
| `get_fresh(max_age)` | the value only if it is at most that old |
| `drain(f)` | call `f(const T &, const crom::SampleInfo &)` with the new value of every writer, oldest first |
| `info()` | sequence number, source timestamp and writer of the value last read |
| `has_writer()`, `writers()` | whether the topic has live writers, and how many |
| `remap(topic)`, `remap_when_ready(topic, timeout)` | point the input at another topic |

```cpp
if (const auto * scan = laser.get()) {
  use(*scan);
}
```

## Outputs: `crom::Out<T>`

| | |
|---|---|
| `set(value)` | publish; returns the sequence number. Encoded straight into shared memory |
| `capacity()` | largest message it accepts |
| `remap(topic)` | move the output to another topic |

A message larger than the capacity throws `crom::Error` with `Status::TooLarge`, and
nothing is published.

## A cycle: `Component::run`

For a component that does the same thing at a fixed rate, `run` takes care of the loop:

```cpp
auto scan = component.connect<sensor_msgs::msg::LaserScan>("/scan");
auto cmd = component.connect_out<geometry_msgs::msg::Twist>("/cmd_vel");
scan.set_max_age(150ms);

const auto report = component.run(
  crom::Schedule::hz(100.0), crom::Inputs(scan), [&](crom::Cycle & cycle) {
    const auto * reading = scan.get();      // never null here: the contract says so
    cmd.set(compute(*reading, cycle.now_ns()));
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
- **An orderly end.** The run ends when the step calls `cycle.stop()`, after
  `.max_cycles(n)`, on SIGINT or SIGTERM (the cycle in progress finishes first; a second
  signal terminates the process; `.handle_signals(false)` leaves them alone), or when the
  step throws: the exception leaves `run()`.

- **Real time.** `.realtime(crom::Realtime::Required)` (or `IfPermitted`) runs the cycles
  under real-time scheduling, with the memory of the process kept in RAM. The priority
  follows from the deadline, the shorter the higher (1 ms is 80, 10 ms is 70).
  `.cpu(n)` ties the cycles to one processor, and `report.realtime` is the priority they
  ran with. The system has to allow it (`ulimit -r`, `ulimit -l unlimited`); with
  `Required`, `run()` throws an error that says what is missing. A real-time step must not
  block or run without end.

- **Traces.** Every step is traced without asking. `auto plan = cycle.span("plan");` marks
  a stretch inside the step, until the value is destroyed. `crom trace` shows both.

`cycle.number()`, `cycle.now_ns()` (the same for the whole step) and `cycle.late()` tell
the step about its cycle. `crom::request_shutdown()` ends every run of the process.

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
whoever asked is told. The run ends with `crom::Stop::Finalized` when the component is shut
down. `heater.cpp` in `crom_examples` is a complete program.

A component with code for its transitions, or that does not start active, is a managed
node for ROS 2 as well: `ros2 lifecycle nodes|get|list|set` work on it.

### Several components in a fixed order: `crom::Sequence`

```cpp
crom::Sequence sequence;
sequence.add(sensor, crom::Inputs(), [&](crom::Cycle & cycle) {raw.set(read(cycle));});
sequence.add(filter, crom::Inputs(raw_in), [&](crom::Cycle &) {/* ... */});
sequence.add(controller, crom::Inputs(filtered_in), [&](crom::Cycle &) {/* ... */});
const auto report = sequence.run(crom::Schedule::hz(100.0));
```

Every cycle runs the step of each component in the order they were added, in one thread.
A component takes the picture of its inputs right before its own step: it works on what
the components before it published in this same cycle. Each one keeps its freshness
contracts (its step is held if they do not hold; the others still run), its counters
(`report.stages`, in order), and its line in `crom ps` and `crom trace`. The rate, the
deadline, the real-time scheduling and the end of the run are those of the sequence
(`report.whole`). The components and their inputs must outlive the run. `pipeline.cpp` in
`crom_examples` is a complete program.

## Actions

```cpp
#include "example_interfaces/action/fibonacci.hpp"
using example_interfaces::action::Fibonacci;

// A server, one goal at a time: its step asks for the goal and works on it.
auto fibonacci = component.serve_action<Fibonacci>("/fibonacci");
fibonacci.accept_if([](const Fibonacci::Goal & goal) {return goal.order >= 0;});   // optional
component.run(schedule, crom::Inputs(), [&](crom::Cycle &) {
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

`crom_generate_interfaces(my_node example_interfaces/action/Fibonacci)` generates the type
of the action, with its `Goal`, `Result` and `Feedback`. There is nothing to keep track
of: no goal handles, no callbacks, no thread. `goal()` is also what attends whoever asks
for results or asks to stop: call it in every step. A goal that arrives while another is
pursued replaces it (`stop_requested()` tells), waits its turn or is rejected:
`when_busy(crom::WhenBusy::Replace | Queue | Reject)`, the first by default. `ask` throws a
`crom::Error` (`Status::Unanswered`) if nobody serves, the goal is not taken, or it does
not end in time, and is refused inside a step (`Status::WouldBlock`).
`fibonacci_action_server.cpp` and `fibonacci_action_client.cpp` in `crom_examples` are
complete programs.

## Time

`component.now_ns()` and, inside a step, `cycle.now_ns()` (the same for the whole step)
are the time of the domain: the clock of the system, or what a simulator or a recording
that is played back say, for every component at once. What is published is stamped with
it, cycles are its instants and freshness is judged by it; nothing has to be set in the
component.

## Transforms: TF

```cpp
// Telling where frames are.
auto told = component.tf_broadcaster();
told.send_static("base_link", "laser", crom::Transform::from_translation(0.2, 0.0, 0.3));  // once
told.send("odom", "base_link", cycle.now_ns(), crom::Transform::from_xy_yaw(x, y, yaw));    // in the step

// Asking.
auto tf = component.tf();
component.run(schedule, crom::Inputs(), [&](crom::Cycle & cycle) {
    if (const auto found = tf.at("map", "laser", cycle.now_ns())) {
      // found->transform, found->stamp_ns, found->extrapolated
    } else {
      // tf.why() says what is missing: ask again in the next cycle
    }
  });
```

`tf.at(target, source, when_ns)` is what takes data in `source` to `target` at an instant,
interpolated between the two transforms that surround it, as `tf2` does; `tf.latest(target,
source)` is the latest there is; `tf.at_through(...)` goes through a frame that does not
move, for "where is now what I saw then". They return a `std::optional`: a transform that
is not known is not an exception, and `tf.why()` says what is missing. `crom::Transform`
has `translation` and `rotation` (x, y, z, w), `then`, `inverse`, `apply`, `yaw`,
`from_translation` and `from_xy_yaw`.

A lookup never waits. `run()` takes in what arrived when each cycle begins, and the
picture holds still during the step; a program with a loop of its own calls `tf.update()`.
Up to 50 ms ahead of the latest transform a lookup is answered by going on at the speed
the frames had (`found->extrapolated` tells): `tf.set_future_extrapolation(..)` changes how
far, and zero turns it off; `set_extrapolation_window` is the stretch of the past the speed
is measured over, and `set_cache` how long transforms are kept (ten seconds).
`tf_broadcaster.cpp` and `tf_listener.cpp` in `crom_examples` are complete programs.

## Parameters

```cpp
crom::ParamOptions limits;
limits.description = "How fast to go, in m/s";
limits.range = {0.0, 2.0};
auto max_speed = component.param("max_speed", 1.0, limits);
auto label = component.param("label", "Cruising");

component.run(schedule, crom::Inputs(), [&](crom::Cycle &) {
    if (max_speed.updated()) { /* it changed since the last get() */ }
    const double limit = max_speed.get();
    // ...
  });
```

The default fixes the type: `bool`, `std::int64_t` (an `int` works), `double`,
`std::string`, or a `std::vector` of one of them (of `std::uint8_t` for bytes). The value
is the default unless one is given on the command line (`--ros-args -p max_speed:=0.5`, or `--ros-args --params-file robot.yaml` with a parameter file of ROS 2). A
value that breaks what was declared (another type, out of `range`, a change to a
`read_only` parameter) is refused: at the declaration and in `set()` it is a `crom::Error`,
from outside the one who asked is told why. Changes from outside are applied between
cycles by `run()`; a component with a loop of its own calls `component.serve_parameters()`
there. `cruise.cpp` in `crom_examples` is a complete program.

## Messages for people

```cpp
component.info("ready");
component.warn("the map is " + std::to_string(age) + " s old");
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
#include "example_interfaces/srv/add_two_ints.hpp"
using example_interfaces::srv::AddTwoInts;

// A server: its step answers what arrived.
auto service = component.serve<AddTwoInts>("/add_two_ints");
component.run(crom::Schedule::hz(100.0), crom::Inputs(), [&](crom::Cycle &) {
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
const auto response = service.ask(request);       // 5 s by default; ask(request, 1s)

// In a step, which must not wait: ask in one cycle, look in the ones that follow.
service.call(request);
if (auto response = service.answer()) { /* the answer to the last request, once */ }
```

Inside a step, `ask`, `call_wait` and `wait` are refused (`crom::Status::WouldBlock`), and
nothing is sent: a step has a pace to keep, and a slow server must not take it away.

`crom_generate_interfaces(my_node example_interfaces/srv/AddTwoInts)` generates the type
of the service, with its `Request` and its `Response`.

There are no callbacks. `Server::serve` answers every request that arrived, in order;
`take` and `reply` do it one at a time, for a server that answers later (the `crom::Ticket`
of a request goes with its answer). If the answer of one request throws, that request
gets no answer, the others are answered, and the exception is thrown at the end.
`Client::server_ready` tells whether somebody serves: a request made while nobody does is
asked to nobody, and a server does not do what was asked before it started. Every client
gets only its own answers. `Options::capacity` is the largest request and the largest
response. `add_two_ints_server.cpp` and `add_two_ints_client.cpp` in `crom_examples` are
complete programs.

## Threads and lifetime

An object is used by one thread at a time; different objects (even of the same topic) may
be used from different threads. Inputs and outputs can be moved, and keep working after
their `Component` is destroyed.

## `crom::Rate`

`crom::Rate rate(100.0)` (hertz) or `crom::Rate rate(10ms)`. `sleep()` waits until the next
tick without drift; `missed()` counts the ticks it could not keep.
