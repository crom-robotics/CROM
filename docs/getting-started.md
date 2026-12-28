# Getting started

This guide takes you from a clone to a CROM talker and listener that also talk to ROS 2
nodes, and shows the tools to look at the running system.

The guide has two parts. [Part 1](#part-1-what-you-know-from-ros-2) is what you already do
with ROS 2, done with CROM and the same tools: topics, the ROS 2 graph, a package of your
own, services, parameters, actions, TF, life cycles and recordings.
[Part 2](#part-2-what-crom-adds) is what CROM adds: what happens when things break, cycles
with a contract, real time, the trace of what ran, components in a fixed order, and CROM
inside a ROS 2 program. [From ROS 2 to CROM](ros2-to-crom.md) gives the name of each ROS 2
word here.

## Requirements

- Linux.
- ROS 2 Rolling, Lyrical or Jazzy, with `rosdep` and `colcon`.
- An Ada compiler (`gnat` and `gprbuild`) only for the Ada examples.

## Build

The examples live in their own repository,
[crom_examples](https://github.com/crom-robotics/crom_examples). Clone both into a workspace:

```bash
mkdir -p crom_ws/src && cd crom_ws
git clone https://github.com/crom-robotics/CROM.git src/CROM
git clone https://github.com/crom-robotics/crom_examples.git src/crom_examples
rosdep install --from-paths src --ignore-src -y   # cargo, rmw_zenoh_cpp, the demo nodes...
colcon build --symlink-install
source install/setup.bash
```

Source `install/setup.bash` in every terminal you use below.

> [Pixi](https://pixi.sh) also works for the core: inside the CROM repository, `pixi run test`
> builds it and runs its test suite, and `pixi shell -e pkg` opens a shell with ROS 2 Rolling
> (from RoboStack) and the CROM packages installed, without the examples.

# Part 1: what you know from ROS 2

Several examples hand their loop to CROM: a **step** that CROM runs at a rate, as the
callback of a timer would run. [Section 13](#13-a-component-with-a-cycle) says what that
gives.

## 1. Two CROM components

```bash
ros2 run crom_examples talker
```
```bash
ros2 run crom_examples listener
```

The listener prints what the talker publishes, through shared memory. `talker_cpp`, `listener_cpp`, `talker_py` and
`listener_py` are the same programs in C++ and Python (and `talker_ada` and `listener_ada` in Ada, where the workspace was built with an Ada compiler), and any of them talks to any other. The first component of a domain also starts `cromd`, the CROM daemon, if it is not
running. It is what makes the components visible to ROS 2 and cleans up after the ones that
die. It leaves by itself when the domain has had no components for a while.

A topic holds **its latest value**, not a queue: a listener that looks less often than the
talker writes sees the newest message, not a backlog (a ROS 2 subscription queues 10 by
default). That is what state needs (a scan, a velocity command). For events where every
message counts, an output keeps its last ones and a reader drains them:
[features](features.md#events-that-are-not-lost).

## 2. Join the ROS 2 graph

CROM talks to ROS 2 nodes that use `rmw_zenoh`. In every terminal where a ROS 2 node or a
`ros2` command runs, choose it first (Rolling uses another RMW by default, and its nodes
would not see CROM):

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 daemon stop    # once, if a ros2 daemon was started with another RMW
```

Then start the Zenoh router ROS 2 uses:

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd
```

That is all: `cromd` is already running, and it connects to the router as soon as it is there.

Now the CROM components are ROS 2 nodes for every tool:

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /chatter -v
ros2 topic echo /chatter
```

## 3. Mix CROM and ROS 2

With the CROM talker still running, start a ROS 2 listener; it hears it:

```bash
ros2 run demo_nodes_cpp listener
```

And the other way around: a ROS 2 talker is heard by the CROM listener. If the CROM talker
is still running, `/chatter` now has two writers, and both listeners hear both.

```bash
ros2 run demo_nodes_cpp talker
```

## 4. Look at the system

```bash
crom ps              # components and nodes: where they run, state, inputs and outputs
crom top             # live view of the topics: writers, readers, rate, age, size, lag
crom graph           # who is really connected to whom, and through what
crom why /chatter    # what is going on with a topic
crom topic echo /chatter
crom topic hz /chatter
```

`ps`, `top`, `graph` and `why` read the shared memory of the machine: they do not subscribe
to anything, so looking does not change what you look at. See [the `crom` command](cli.md).

## 5. Your first package

What you write with CROM is what you write with ROS 2: a package, a component that
publishes, one that listens. No configuration file, no option. In a workspace of your own:

```bash
mkdir -p ~/my_ws/src/my_robot/src && cd ~/my_ws
```

**`src/my_robot/package.xml`**

```xml
<?xml version="1.0"?>
<package format="3">
  <name>my_robot</name>
  <version>0.0.1</version>
  <description>My first CROM components</description>
  <maintainer email="me@example.com">Me</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>crom_cpp</depend>
  <depend>crom_std_msgs</depend>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

**`src/my_robot/CMakeLists.txt`**

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_robot)

find_package(ament_cmake REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(crom_std_msgs REQUIRED)

foreach(program talker listener)
  add_executable(${program} src/${program}.cpp)
  target_link_libraries(${program} crom::crom crom::std_msgs)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()

ament_package()
```

**`src/my_robot/src/talker.cpp`**

```cpp
#include <cstdint>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

using crom::std_msgs::msg::String;

class Talker : public crom::Component
{
public:
  Talker()
  : crom::Component("talker")
  {
    chatter_ = connect_out<String>("/chatter");
    schedule(crom::hz(2.0));  // how it runs: its step, twice per second
  }

  void step(crom::Cycle &) override
  {
    message_.data = "Hello from C++: " + std::to_string(++count_);
    std::cout << "Publishing: " << message_.data << std::endl;
    chatter_.set(message_);
  }

private:
  crom::Out<String> chatter_;
  String message_;
  std::uint64_t count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Talker talker;
  talker.run();
}
```

**`src/my_robot/src/listener.cpp`**

```cpp
#include <iostream>

#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

using crom::std_msgs::msg::String;

class Listener : public crom::Component
{
public:
  Listener()
  : crom::Component("listener")
  {
    chatter_ = connect_in<String>("/chatter");
    schedule(crom::on_new_data(chatter_));  // no clock: it runs when /chatter has new data
  }

  void step(crom::Cycle &) override
  {
    chatter_.drain(
      [](const String & message, const crom::SampleInfo &) {
        std::cout << "I heard: " << message.data << std::endl;
      });
  }

private:
  crom::In<String> chatter_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Listener listener;
  listener.run();
}
```

As a node of ROS 2 is a class with a timer or a subscription, a component of CROM is a class
with a step, and says in its constructor how that step runs: by its clock
(`crom::hz(2.0)`), when its inputs have new data (`crom::on_new_data`), or when its server is
asked (`crom::on_request`). `run()` runs it until Ctrl-C. The step of the listener gets every
message that came since its last run, with nothing else running in it.

Build it and run it, as any ROS 2 package:

```bash
colcon build
source install/setup.bash
ros2 run my_robot talker
```
```bash
ros2 run my_robot listener
```

In Python there is nothing to build: a script is a component.

**`talker.py`**

```python
import crom

String = crom.message('std_msgs/msg/String')


class Talker(crom.Component):

    def __init__(self):
        super().__init__('py_talker')
        self.chatter = self.connect_out(String, '/chatter')
        self.count = 0
        self.schedule(hz=2.0)

    def step(self, cycle):
        self.count += 1
        message = String(data=f'Hello from Python: {self.count}')
        print(f'Publishing: {message.data}', flush=True)
        self.chatter.set(message)


crom.init()
Talker().run()
```

**`listener.py`**

```python
import crom

String = crom.message('std_msgs/msg/String')


class Listener(crom.Component):

    def __init__(self):
        super().__init__('py_listener')
        self.chatter = self.connect_in(String, '/chatter')
        self.schedule(on_new_data=self.chatter)

    def step(self, cycle):
        for message, _info in self.chatter.drain():
            print(f'I heard: {message.data}', flush=True)


crom.init()
Listener().run()
```

```bash
python3 talker.py
```
```bash
python3 listener.py
```

Every listener hears every talker, in either language, and `ros2 topic echo /chatter`
hears them too once a Zenoh router runs (section 2). They use `std_msgs/msg/String`; the
programs of `crom_examples`, like the demo nodes of ROS 2, use `example_interfaces/msg/String`
on the same `/chatter`, and a listener of one type does not hear a talker of the other. This section is built and run as it
is written here by the tests of CROM.

## 6. A service

The service of the ROS 2 demos, between CROM components:

```bash
ros2 run crom_examples add_two_ints_server
```
```bash
ros2 run crom_examples add_two_ints_client 2 3
crom service list -t
```
```
Result of add_two_ints: 5
/add_two_ints [example_interfaces/srv/AddTwoInts]
```

The server is one line in its step, and the client one call:

```python
service.serve(lambda request: AddTwoInts.Response(sum=request.a + request.b))   # server
response = service.ask(AddTwoInts.Request(a=2, b=3))                            # client
```

There is no callback in the server. A hundred times per second its step looks at the
requests that arrived and answers them, like it would read any input: when a request is
served is decided by the component, not by whoever happens to ask. `ask` waits for the
server if it is not there yet, sends the request and returns the answer, or says what was
missing.

`ask` is for a program like this client, which has nothing else to do. A component that
runs cycles must not wait for anybody, or a slow server would take its pace away: inside a
step `ask` is refused, and the step does this instead:

```python
def step(cycle):
    if cycle.number == 1:
        service.call(AddTwoInts.Request(a=2, b=3))   # ask, and go on
    response = service.answer()                      # None until the answer is there
    if response is not None:
        ...
```

Requests are not lost when several arrive between two looks of the server, and every
client gets its own answers, on a topic of its own. A client that asks faster than its
server takes is never left waiting in silence: its next `take` says how many of its calls
were lost (`greedy_client` shows it). `add_two_ints_server_cpp`, `add_two_ints_server_py`,
`add_two_ints_client_cpp` and `add_two_ints_client_py` are the same programs in C++ and
Python: any client can ask any server.

With the router of section 2 running, ROS 2 sees the service and can call it, and a CROM
client can ask a ROS 2 server:

```bash
ros2 service list
ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 4, b: 5}"
ros2 run demo_nodes_cpp add_two_ints_client        # asks the CROM server
```
```bash
# Stop the CROM server, then:
ros2 run demo_nodes_cpp add_two_ints_server
ros2 run crom_examples add_two_ints_client 20 22   # answered by the ROS 2 node
```

Between CROM components of one machine the request and the answer never leave shared
memory; `cromd` only takes part when one of the two sides is outside.

## 7. Parameters

A component that says how fast it is going, twice per second. How fast is a parameter:

```bash
ros2 run crom_examples cruise --ros-args -p max_speed:=0.5
```
```
[INFO] [1765112345.123456789] [cruise]: 4 wheels, at most 0.5 m/s
Cycle 1: Cruising at 0.5 m/s
Cycle 2: Cruising at 0.5 m/s
```

The values can also come from a parameter file, as ROS 2 programs take them (the one of
this example is installed with it):

```bash
ros2 run crom_examples cruise --ros-args --params-file \
  $(ros2 pkg prefix crom_examples)/share/crom_examples/params/cruise.params.yaml
```

From another terminal:

```bash
crom param list
crom param describe /cruise max_speed wheels
crom param set /cruise max_speed 1.5
crom param set /cruise max_speed 9
crom param set /cruise wheels 3
```
```
/cruise:
  label
  max_speed
  wheels
max_speed: double, 0 to 2
  How fast to go, in m/s
wheels: integer, read only
/cruise: max_speed = 1.5
crom: /cruise: parameter 'max_speed' must be between 0 and 2: 9 is not
crom: /cruise: parameter 'wheels' cannot be changed: it is read only
```

The component declared `max_speed` with its type (the default says it) and its limits, and
`wheels` as something nobody changes once it runs. There is no callback to check a new
value: what breaks what was declared is refused before it reaches the component, and
whoever asked is told why. A value that is accepted is applied between two steps, never
inside one, and the step reads it like it reads an input:

```
Cycle 7: Cruising at 0.5 m/s
[INFO] [1765112349.623456789] [cruise]: max_speed is now 1.5 m/s
Cycle 8: Cruising at 1.5 m/s
```

A value given at the start that breaks the limits (`-p max_speed:=9`) is an error where the
parameter is declared: the component does not start with it.

With the router of section 2 running, they are the parameters of a ROS 2 node:
`ros2 param list`, `get`, `set`, `describe` and `dump` work on them, and `rqt_reconfigure`
shows them. `cruise_cpp` and `cruise_py` are the same program.

## 8. An action

The action of the ROS 2 tutorials: asked for an order, the server computes that many
numbers of the Fibonacci sequence and tells each one as news.

```bash
ros2 run crom_examples fibonacci_action_server
```
```bash
ros2 run crom_examples fibonacci_action_client 6
crom action list -t
```
```
Sending goal: order 6
Goal accepted
Feedback: 0 1 1
Feedback: 0 1 1 2
...
Result: 0 1 1 2 3 5 8 13
/fibonacci [example_interfaces/action/Fibonacci]
```

The whole server is its step: ask for the goal to work on, move it forward, and say how it
is going or how it ended.

```rust
let Some(goal) = fibonacci.goal()? else { return Ok(()) };
if fibonacci.started() { sequence = vec![0, 1]; }          // a new goal
if fibonacci.stop_requested()? {
    fibonacci.canceled(&so_far)
} else if sequence.len() >= goal.order as usize + 2 {
    fibonacci.succeed(&so_far)
} else {
    sequence.push(next);
    fibonacci.feedback(&so_far)
}
```

There is no callback, no thread, and nothing to keep track of: no goal handles, no
identifiers. The client is one call, `fibonacci.ask(&goal, timeout, |news| ...)`, which
waits for the server, sends the goal, hears the news and returns how it ended.
`fibonacci_action_client 30 3` asks the server to stop after three pieces of news, and
`fibonacci_action_client -1` asks for something the server does not take. (A server that
pursues several goals at once has them by name: `serve_action_goals`.)
`fibonacci_action_server_cpp`, `_py` and the clients with the same endings are the same
programs in C++ and Python: any client asks any server.

With the router of section 2 running it is an action of ROS 2, in both directions:

```bash
ros2 action info /fibonacci
ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 4}" --feedback
```

and `fibonacci_action_client` asks a ROS 2 action server (written with `rclcpp_action` or
`rclpy`) the same way it asks the CROM one.

## 9. Where things are: TF

A planet goes round the origin of `world`, and a moon hangs half a metre from it. One
component tells where they are; another asks where the moon is right now:

```bash
ros2 run crom_examples tf_broadcaster
```
```bash
ros2 run crom_examples tf_listener
```
```
Cycle 2: moon is at (1.12, 1.73, 0.00) in world, turned 2.32 rad (a little ahead of what was told)
Cycle 3: moon is at (0.65, 1.95, 0.00) in world, turned 2.57 rad (a little ahead of what was told)
```

It is the TF of ROS 2: the transforms travel on `/tf` and `/tf_static`, and a lookup
between two transforms is interpolated, as `tf2` does. Two things are different, and both
are about keeping the pace of a component:

- **A lookup never waits.** The transform is there or it is not; when it is not, the step
  is told why (`tf_listener world nowhere`) and asks again in its next cycle.
- **"Now" is always a little ahead** of the last transform that was told. Up to 50 ms
  ahead, or one and a half times the usual interval between transforms when they come
  more slowly, the answer is where the frames would be by going on at the speed they had,
  and it says that it is a guess. Further ahead it is an error, as in `tf2`, and the guessing
  can be turned off.

`tf_broadcaster_cpp`, `tf_broadcaster_py`, `tf_listener_cpp` and `tf_listener_py` are the
same programs in C++ and Python: any listener follows any broadcaster.

Each component that asks keeps its own picture of the frames, fed from those topics:
nothing else has to be running. With the router of section 2, ROS 2 shares them:

```bash
ros2 run tf2_ros tf2_echo world moon
ros2 run tf2_ros static_transform_publisher --x 10 --frame-id galaxy --child-frame-id world
ros2 run crom_examples tf_listener galaxy moon
```

The last one composes a transform told once by a ROS 2 node, before the listener
existed, with the ones the CROM broadcaster tells fifty times per second.

## 10. A life cycle, driven from outside

Every component has the life cycle of a ROS 2 managed node: unconfigured, inactive, active,
finalized. One that does not say otherwise is active from its first cycle. `heater` starts
unconfigured and has code of its own for each change of state:

```bash
ros2 run crom_examples heater
```
```bash
crom lifecycle list
crom lifecycle set /heater configure
crom lifecycle set /heater activate
```
```
COMPONENT  PID      STATE
/heater    1051120  unconfigured
/heater: unconfigured -> inactive
/heater: inactive -> active
```

The heater then prints a temperature twice per second. Its step only runs while it is
active:

```bash
crom lifecycle set /heater deactivate      # the temperature stops moving
crom lifecycle set /heater cleanup
```
```
/heater: active -> inactive
crom: /heater refused to cleanup: it stays inactive
```

The second one is the heater saying no: its code for that transition refuses while it is
hot (`crom::refuse`). Code that fails instead (any other error, an exception) is not a no:
the component goes through the error processing of ROS 2, where its code for `error` says
whether it can be used again (unconfigured) or not (finalized, for good); its run ends with
that error, and the answer says so (`/heater failed to cleanup: its code failed and its run
ends`). A
transition that does not start from the state the component is in is refused before
it reaches the component (`/heater is inactive: it cannot configure from there`).
`crom lifecycle set /heater shutdown` ends it in order. `crom ps` shows the state of every
component next to its cycles.

What the heater says about its life goes through its logger: to the console, in the format
of ROS 2, and to `/rosout`, where `ros2 topic echo /rosout` and `rqt_console` show it.

```
[INFO] [1765112345.123456789] [heater]: Configured: the target is 23.0 degrees
[WARN] [1765112351.987654321] [heater]: Refusing to clean up: still at 21.7 degrees
```

This works on any component that hands its loop to CROM, whether it has code for the
transitions or not: try `crom lifecycle set /relay deactivate` on the relay of section 13.
`heater_cpp` and `heater_py` are the same program.

With the router of section 2 running, the heater is a managed node for ROS 2 too:

```bash
ros2 lifecycle nodes
ros2 lifecycle get /heater
ros2 lifecycle list /heater
ros2 lifecycle set /heater configure
```
```
/heater
unconfigured [1]
- configure [1]
	Start: unconfigured
	Goal: configuring
- shutdown [5]
	Start: unconfigured
	Goal: shuttingdown
Transitioning successful
```

## 11. Record a system, and play it back

With the talker of section 1 running, record what it says for a few seconds, and stop
with Ctrl-C:

```bash
crom bag record -o run.mcap /chatter
```
```
Recording to run.mcap (Ctrl-C to stop)
Recording /chatter [example_interfaces/msg/String]
^C
5 messages of 1 topics written to run.mcap
  /chatter  5
```

Stop the talker, start a listener, and play the recording: the listener hears what the
talker said, with the pace it said it.

```bash
crom bag info run.mcap
crom bag play run.mcap
```

`crom bag record -a` records every topic, also the ones that appear later. The recorder
reads the shared memory of the machine, so it needs no daemon, and a topic that keeps its
last messages ("Events that are not lost" in the [features](features.md)) is recorded without missing one; for a topic
that only holds its latest value, the recorder says at the end how many it could not read
in time.

Played like that, the messages are published now. With `--clock`, the recording is also
the time of the whole domain while it is played: every component lives at the instant
that is being played, with nothing to set in any of them. Record the planet and the moon
of section 9 (`crom bag record -o moon.mcap -a`), stop the broadcaster, and ask where the
moon is "now":

```bash
ros2 run crom_examples tf_listener
```
```bash
crom bag play moon.mcap --clock
crom clock                            # in another terminal: who says what time it is
```

The listener finds the moon where the recording says it is; without `--clock` it would
say that the transforms it gets are of a time long gone.

With `--lockstep` the recording does not just set the time: it waits for the components.
At each instant the cycles that are due run one at a time, always in the same order, and
only then does time go on. Nothing depends on how fast the machine is any more:

```bash
crom bag play moon.mcap --lockstep --rate 1000
```

plays the recording as fast as the listener can follow it (a fraction of a second), the
listener still runs every one of its cycles, and played again it prints the same again,
digit by digit. It is how a failure seen once in a recording is seen again every time.

The file is MCAP, the format `ros2 bag` uses: with the router of section 2, any of these
works on what the other recorded.

```bash
ros2 bag info run.mcap
ros2 bag play run.mcap
ros2 bag record --topics /chatter      # a CROM system, recorded by ROS 2
crom bag play rosbag2_*/*.mcap
```

# Part 2: what CROM adds

## 12. Break things

- Kill the CROM talker with `kill -9` and run `crom ps` and `ros2 node list`: it is gone
  from both within a fraction of a second, and the listeners keep running.
- Stop `cromd` (`crom daemon stop`): the CROM components keep talking to each other; `crom
  ps` tells you that ROS 2 no longer sees them. Start it again (`ros2 run crom cromd`) and
  they are back on the graph.

## 13. A component with a cycle

`relay` hands its loop to CROM. Twice per second it reads `/chatter` and writes what it
heard on `/relay`, and it declares that it only works on data at most 2.5 s old:

```bash
ros2 run crom_examples relay
```
```bash
ros2 run crom_examples talker
```

Stop the talker with Ctrl-C, wait a few seconds, start it again, and then stop the relay
with Ctrl-C:

```
Cycle 4: fresh data after 3 held cycles
Cycle 4: heard 'Hello World: 1' (new)
Cycle 5: heard 'Hello World: 1' (again)
Cycle 6: heard 'Hello World: 2' (new)
...
Cycle 12: heard 'Hello World: 3' (again)
Cycle 18: fresh data after 5 held cycles
Cycle 18: heard 'Hello World: 1' (new)
...
Stopped: 13 steps, 8 held cycles, 0 late
```

- The relay runs at 2 Hz and the talker at 1 Hz: every other cycle sees the same value
  `again`. Within one cycle the value never changes, whatever the talker does meanwhile.
- With no talker, the last value gets older than 2.5 s and the step stops running: the
  cycles are *held*. The program has no check for that; the contract on the input does it.
- Ctrl-C lets the cycle in progress finish, and the relay says what happened and leaves.

While the relay runs, `crom ps` shows what its cycles are doing, without asking the relay
anything:

```
COMPONENT  WHERE  PID     STATE  IN  OUT  SRV  RETRY  LOST  CYCLE
/relay     local  872106  alive  1   1    -    0      0     running: 2.0 Hz, 9 steps, 1 held, 0 late, 0 skipped, step 24 us (max 34 us)
/talker    local  872108  alive  0   1    -    0      0     -
```

With the talker stopped, the same line says `held: 2.0 Hz, 15 steps, 7 held, ...`: the
relay is alive and on schedule, waiting for data that is recent enough.

To see a component that does not keep its rate, give the relay some pretended work per
step, in milliseconds. With 700 ms of work on a period of 500 ms every cycle ends late,
and some never start:

```bash
ros2 run crom_examples relay 700
```
```
/relay     local  872240  alive  1   1    -    0      0     running: 2.0 Hz, 8 steps, 0 held, 8 late, 3 skipped, step 700.2 ms (max 700.2 ms)
```

A step that does not return at all shows as `stalled`. `crom ps --json` gives the same
figures to a program.

A component written as a class says in its constructor how it runs, after its ports: it
overrides `step()` and calls `schedule(crom::hz(2.0))` (C++; `self.schedule(hz=2)` in
Python), or wakes on what it reads, `schedule(crom::on_new_data(chatter_))`, or on the
requests to its server, `schedule(crom::on_request(sum_))`. `relay.run()` runs it, and
`crom::run(talker, listener, relay)` runs several such components in one process, each with
its own schedule in its own thread. A component with several ways of running has
**activities** instead ([section 16](#16-several-components-in-a-fixed-order)).

`relay_cpp`, `relay_py` and `relay_ada` are the same program in the other languages; the
source of each is in [crom_examples](https://github.com/crom-robotics/crom_examples) (`src/bin/relay.rs`,
`cpp/relay.cpp`, `py/relay.py`, `ada/relay.adb`). While it runs, `crom topic echo /relay`
and `ros2 topic echo /relay` show what it writes.

## 14. Real time

`metronome` runs a step that does nothing a thousand times per second, and then says how
late its cycles started. Run it as it is, and asking for real-time scheduling:

```bash
ros2 run crom_examples metronome
ros2 run crom_examples metronome rt
```
```
1000 Hz for 5 s...
Ordinary scheduling
5000 cycles: latest start 1351 us, longest step 0 us, 2 late, 0 skipped
```
```
1000 Hz for 5 s...
Real time, priority 80
5000 cycles: latest start 275 us, longest step 0 us, 0 late, 0 skipped
```

The difference grows when the machine is busy: start a compilation and run both again.
In real time the cycles are not delayed by the ordinary programs of the machine. The
priority is not chosen by hand: it follows from the deadline of the cycle (here its period,
1 ms), the shorter the higher, so that every component of a system is ordered the same way.
While it runs, `crom ps` shows it as `running rt80`.

The system has to allow it. If the second run says `Real time is not allowed here`, check
`ulimit -r` (it must be 90 or more) and `ulimit -l` (it must be `unlimited`); on Ubuntu
they are set in `/etc/security/limits.conf`. The figures above are from a desktop kernel:
a `PREEMPT_RT` kernel bounds them much more tightly.

`metronome_cpp` and `metronome_ada` are the same. `metronome_py` shows what to expect of
Python, which is never real time. A number as argument is how many seconds it runs.

## 15. What ran, and when

Every step of every component that hands its loop to CROM is traced, without writing
anything for it. With the relay working 120 ms per step and a metronome running:

```bash
ros2 run crom_examples talker
ros2 run crom_examples relay 120
ros2 run crom_examples metronome 60
```
```bash
crom trace stats
```
```
SPAN         COUNT  HZ      TIME avg   max        p99        PERIOD avg  min        max        LATE max
/metronome   5002   1000.0  0.1 us     0.8 us     0.2 us     1.00 ms     725.2 us   1.27 ms    327.5 us
/relay       10     2.0     120.12 ms  120.21 ms  120.21 ms  500.01 ms   499.91 ms  500.06 ms  173.2 us
/relay:work  10     2.0     120.09 ms  120.17 ms  120.17 ms  500.01 ms   499.92 ms  500.06 ms  -
```

For each span: how many times it ran and how often, how long it took, how regular its
period was, and for the steps how late they started. `/relay:work` is a stretch the relay
marks inside its step, with one line of code (`ctx.span("work")` in Rust; see
`relay.rs`, `relay.cpp`, `relay.py` and `relay.adb`).

The same along time, and how the times of one span are spread:

```bash
crom trace gantt --seconds 2
crom trace hist /relay:work
crom trace hist /metronome --elapsed
```
```
/metronome   |▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏▏|
/relay       |████▎            ▏████▎            ▏████▎            ▏████▎             |
/relay:work  |████▎            ▏████▎            ▏████▎            ▏████▎             |
             0                                                                   2.00 s
each column is 27.81 ms
```

The components keep the last sixteen thousand spans each in shared memory, so these
commands show what already happened, at once. To keep a trace, record it:

```bash
crom trace record --seconds 10 --out trace.txt
crom trace record --seconds 10 --out trace.json --format perfetto
```

The first file is in the format of [YAETS](https://github.com/fmrico/yaets) (`name start
end` per line): its Gantt and histogram scripts read it, and `crom trace ... --file
trace.txt` reads it back, as it reads the traces YAETS writes. The second one opens in
[Perfetto](https://ui.perfetto.dev).

## 16. Several components, in a fixed order

`pipeline` has three components in one process: a sensor that publishes a reading, a
filter that passes it on and a controller that works on it, ten times per second. They run
one after the other, in the order the program gives, as the steps of one **chain** (an
activity with steps of several components, in one thread):

```bash
ros2 run crom_examples chain_pipeline
```
```
Cycle 1: the controller works on reading 1 (0 cycles old)
Cycle 2: the controller works on reading 2 (0 cycles old)
```

Each component takes the picture of its inputs right before its own step, so what the
sensor reads in a cycle reaches the controller in that same cycle. Nothing here depends on
luck: no executor, no callback queue, no thread that happens to wake up first. Run them the
other way round, and each one works on what the next one left the cycle before:

```bash
ros2 run crom_examples chain_pipeline reverse
```
```
Cycle 3: the controller works on reading 1 (2 cycles old)
Cycle 4: the controller works on reading 2 (2 cycles old)
```

They are still three components for everything else: three nodes for ROS 2, three lines
in `crom ps`, three rows in `crom trace stats`, each with its own counters and its own
freshness contracts.

```
COMPONENT    WHERE  PID      STATE  IN  OUT  SRV  RETRY  LOST  CYCLE
/controller  local  1016078  alive  1   0    -    0      0     running: 10 Hz, 16 steps, 0 held, 0 late, 0 skipped, step 9 us (max 10 us)
/filter      local  1016078  alive  1   1    -    0      0     running: 10 Hz, 16 steps, 0 held, 0 late, 0 skipped, step 3 us (max 6 us)
/sensor      local  1016078  alive  0   1    -    0      0     running: 10 Hz, 16 steps, 0 held, 0 late, 0 skipped, step 6 us (max 8 us)
```

`chain_pipeline_cpp` and `chain_pipeline_py` are the same program. A number as argument is how many
cycles it runs.

### Each one at its rate, and a component with two

A component of a chain does not have to run in every cycle, and a component can have a
fast part and a slow one. `two_rates` has a controller that plans five times per second and
commands fifty times per second, on what a sensor reads a hundred times per second:

```bash
ros2 run crom_examples two_rates
```
```
Plan 11: 100 commands on 200 readings so far
Plan 12: 110 commands on 220 readings so far
```

Nobody writes a thread: the fast part is a **chain** (steps of several components, in
order, in a thread CROM makes) with the sensor and, every other cycle, the cycles `fast` of
the controller; the slow part is an **activity** of the controller, `plan`.
`crom::run(controller, fast)` starts both, and when one ends the other ends with it. Each
line of `crom ps` has its own rate, its own counters, and the chain it runs in (`[chain fast]`):

```
COMPONENT         WHERE  PID      STATE  IN  OUT  SRV  RETRY  LOST  CYCLE
/controller       local  2203454  alive  0   1    5    0      0     running: 100 Hz, 200 steps, 0 held, 0 late, 0 skipped, step 1 us (max 2 us) [drives the life cycle]
/controller:fast  local  2203454  alive  0   0    0    0      0     running: 50 Hz, 99 steps, 0 held, 0 late, 0 skipped, step 0 us (max 0 us) [chain fast]
/controller:plan  local  2203454  alive  0   0    0    0      0     running: 5.0 Hz, 10 steps, 0 held, 0 late, 0 skipped, step 19 us (max 55 us)
/sensor           local  2203454  alive  0   0    0    0      0     running: 100 Hz, 200 steps, 0 held, 0 late, 0 skipped, step 1 us (max 12 us) [chain fast]
```

A rate of its own is kept without drift whatever the two rates are: thirty times per
second in a chain at fifty is thirty times per second. The controller is still one
component, with one life cycle, driven by `crom::run`: deactivate it and both the chain and
the activity stop, with no step in progress while it happens.
`two_rates_cpp` and `two_rates_py` are the same program.

## 17. Inside a ROS 2 program

A ROS 2 node does not have to become a component to use CROM. `ros2_with_crom` is an
`rclcpp` node, with its subscription to `/cmd_vel`, its publisher on `/motor/velocity` and
its parameter `max_accel`; in the same program, with no component, a CROM activity
(`crom::Activity`, of the process) drives a simulated motor at
500 Hz in real time (where the system allows it), with a deadline, and brakes by itself
when the last order is older than 0.2 s. The two sides meet in a `crom::Shared`: no lock,
no thread of your own.

The package `crom_ros2` joins them, with one init and one run:

```cpp
crom::rclcpp::init(argc, argv);                    // CROM and ROS 2: CROM keeps Ctrl-C
auto node = std::make_shared<rclcpp::Node>("motor_bridge");
// ... the activities control and report
crom::rclcpp::run(control, report, node);          // the node's callbacks come as their messages do
```

The node's callbacks run when their messages arrive, in a thread of CROM that `crom ps`
shows `serving`; deactivating the program stops CROM's activities, not ROS 2's callbacks.
`crom::rclcpp::spin_at(node, crom::hz(100.0))` runs them at a rate instead. In Python it is
`from crom_ros2 import rclpy as crom_rclpy`, `crom_rclpy.init()`, `crom_rclpy.run(control,
report, node)` (`ros2_with_crom_py`).

The types of CROM are in `crom::` (`crom::geometry_msgs::msg::TwistStamped`, in
`crom/geometry_msgs/msg/twist_stamped.hpp`), so they live next to those of ROS 2, and
`crom::from_ros` / `crom::to_ros` (in `crom/ros/geometry_msgs/msg/twist_stamped.hpp`)
convert at the border.

With a Zenoh router running and `RMW_IMPLEMENTATION=rmw_zenoh_cpp` (section 2):

```bash
ros2 run crom_examples ros2_with_crom
```
```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.5}}}"
```
```bash
ros2 topic echo /motor/velocity --field twist.linear.x
```

The motor ramps to 0.5 m/s at most at `max_accel`, and brakes to 0 when the publisher
stops. `crom ps` shows `ros2_with_crom` (the program) with its two activities, the rate of
each and how late the control loop ever started, and the thread of ROS 2 serving; ROS 2
sees only the node `motor_bridge`. Ctrl-C stops the activities, then ROS 2, and says how
many control steps missed their deadline.

## Notes

- Everything uses domain 0 unless `ROS_DOMAIN_ID` says otherwise; set it the same in every
  terminal.
- `cromd` looks for the router at `tcp/localhost:7447`; `CROM_ZENOH_ROUTER` changes it.
  A router of another machine (`CROM_ZENOH_ROUTER=tcp/192.168.1.56:7447`, to watch a
  robot from a laptop) is reached as a client: its peers listen only on their machine,
  and could not be reached from this one.
- The clock of a domain follows `/clock` while a ROS 2 node publishes it (a simulator), and
  is the system's otherwise: nothing to set. `crom clock pin system|sim` fixes it while the
  daemon lives; `crom clock` shows the source.
- The shared memory of a domain lives in `/dev/shm/crom-<uid>-<domain>`, private to your
  user; `CROM_SHM_DIR` changes it.
- `CROM_AUTOSTART=0` stops components from starting `cromd`: run it yourself, for example
  as a service. A `cromd` you start does not leave by itself, and there is never more than
  one per domain.

Next: [how it behaves](features.md), and how to [write a component](api-rust.md).
