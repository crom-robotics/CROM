# Ada API

The `crom_ada` package: an Ada 2012 library, built with GNAT and `gprbuild`. Every failure
is an exception of the `Crom` package, with a message that explains it.

Ada is optional in CROM. `crom_ada` is built by `colcon build` where `gprbuild` is
installed (`sudo apt install gnat gprbuild` on Ubuntu), and skipped with a warning where it
is not. The rest of the workspace builds either way. The Pixi packages do not include it.

## A talker and a listener

```ada
with Ada.Strings.Unbounded; use Ada.Strings.Unbounded;
with Example_Interfaces.String_Msg.Topics;

procedure Talker is
   package Strings renames Example_Interfaces.String_Msg.Topics;

   Component : Crom.Component;
   Chatter   : Strings.Output;
   Rate      : Crom.Rate;
   Message   : Example_Interfaces.String_Msg.Message;
   Count     : Natural := 1;
begin
   Crom.Init;
   Crom.Create (Component, "talker");
   Strings.Connect (Chatter, Component, "/chatter");
   Crom.Start (Rate, 1.0);
   while Crom.Ok loop
      Message.data := To_Unbounded_String ("Hello World:" & Natural'Image (Count));
      Strings.Set (Chatter, Message);
      Count := Count + 1;
      Crom.Sleep (Rate);
   end loop;
end Talker;
```

```ada
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Example_Interfaces.String_Msg.Topics;

procedure Listener is
   package Strings renames Example_Interfaces.String_Msg.Topics;

   procedure Print (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Ada.Text_IO.Put_Line ("I heard: [" & Ada.Strings.Unbounded.To_String (Message.data) & "]");
   end Print;

   procedure Drain is new Strings.Drain (Print);

   Component : Crom.Component;
   Chatter   : Strings.Input;
   Rate      : Crom.Rate;
   Count     : Natural;
begin
   Crom.Init;
   Crom.Create (Component, "listener");
   Strings.Connect (Chatter, Component, "/chatter");
   Crom.Start (Rate, 100.0);
   while Crom.Ok loop
      Drain (Chatter, Count);
      Crom.Sleep (Rate);
   end loop;
end Listener;
```

These are `talker_ada` and `listener_ada` in `crom_examples`. They talk to the ones in the
other languages and to ROS 2 nodes.

## Starting, stopping and errors

A program starts and ends as in ROS 2: `Crom.Init` first, then work `while Crom.Ok loop`.

- **`Crom.Init`** takes SIGINT (Ctrl-C) and SIGTERM (what systemd, `crom deploy stop` and
  `kill` send) for an orderly stop. It is optional, and may be called again: without it,
  the first `Crom.Ok` takes the signals. The components read their settings from the
  command line of the program (`--ros-args -r __node:=other`, `-p name:=value`).
- **`Crom.Ok`** is True until something asks the program to stop.
- **What asks for a stop.** The first SIGINT or SIGTERM: the loop sees `Ok` False at its
  next turn, and every wait of CROM (`Crom.Sleep`, a client waiting for its answer, a run
  between two cycles) wakes at once. A **second** signal ends the program at once: the way
  out of a program that does not look at `Ok`. And `Crom.Request_Shutdown ("reason")` from
  the program itself, from any task (`Shutdown` is already a `Crom.Transition`).
- **`Crom.Why`** says what stopped it: a `Crom.Stop_Why` with `Kind` (`Not_Stopped`,
  `By_Signal` or `By_Request`), `Signal` (2 or 15) and `Text`, ready to print:
  `SIGINT (Ctrl-C)`, `SIGTERM`, or the reason given. The first cause stays.
- **Runs.** `Crom.Run` and `Crom.Activities.Run` end in order with the same signals
  (`Report.Reason = Crom.By_Shutdown`) and leave `Ok` False. A step that calls `Crom.Stop`
  ends its run alone: that does not stop the program.

```ada
Crom.Init;
while Crom.Ok loop
   if Battery_Low then
      Crom.Request_Shutdown ("battery low");
   end if;
   Crom.Sleep (Rate);
end loop;
Ada.Text_IO.Put_Line ("stopped: " & Ada.Strings.Unbounded.To_String (Crom.Why.Text));
```

**Errors** are exceptions of the `Crom` package (`Crom.Type_Error`, `Crom.Argument_Error`...)
with a message that explains it. One that nobody handles already ends an Ada program with
its name and message and exit code 1; handle it (`exception when ...`) where you want to
do something about it.

## Building

In a ROS package:

```cmake
find_package(crom_ada REQUIRED)

if(crom_ada_AVAILABLE)   # false where crom_ada was built without an Ada compiler
  crom_ada_add_executable(my_node ada/my_node.adb
    TYPES sensor_msgs/msg/LaserScan geometry_msgs/msg/Twist)
  install(PROGRAMS ${my_node_PROGRAM} DESTINATION lib/${PROJECT_NAME})
endif()
```

```xml
<depend>crom_ada</depend>
<depend>sensor_msgs</depend>
<depend>geometry_msgs</depend>
```

`crom_ada_add_executable(<name> <main.adb> [TYPES <type>...] [SOURCE_DIRS <dir>...]
[WATCH_ALLOCATIONS])` builds the program whose main procedure is in `<main.adb>`, with the
sources next to it and in `SOURCE_DIRS`, and with the packages of the message types;
`WATCH_ALLOCATIONS` links `libcrom_watch`, so that allocations in real-time steps are seen.

With `gprbuild` by hand, in a shell where the workspace is sourced:

```bash
crom generate ada --out generated sensor_msgs/msg/LaserScan
```

```ada
with "crom_ada";

project My_Robot is
   for Source_Dirs use ("src", "generated");
   for Main use ("my_node.adb");
end My_Robot;
```

## Messages

`crom generate ada` writes one package per message type, and per type it contains, from the
installed ROS 2 definitions. The package is `<Package>.<Name>`, and the type in it is
`Message`:

```ada
with Sensor_Msgs.LaserScan;

Scan : Sensor_Msgs.LaserScan.Message;                        --  a plain record
...
Scan.header.frame_id := To_Unbounded_String ("laser");
Scan.ranges.Set_Length (360);                                --  an Ada.Containers vector
```

| In the definition | In Ada |
|---|---|
| `float64 x` | `x : Interfaces.IEEE_Float_64` |
| `int32 n`, `uint8 b` | `Interfaces.Integer_32`, `Interfaces.Unsigned_8` |
| `string name` | `Ada.Strings.Unbounded.Unbounded_String`, in UTF-8 |
| `float64[9] k` | `k_Array`, an `array (1 .. 9)` |
| `float32[] ranges`, `int32[<=3] few` | `ranges_Vectors.Vector`, an instance of `Ada.Containers.Vectors` |
| `uint8[] data` | `Crom.Bytes.Buffer`, copied in one piece (images, point clouds) |
| `geometry_msgs/Point p` | `Geometry_Msgs.Point.Message` |
| `uint8 KIND=1` | `KIND : constant Interfaces.Unsigned_8 := 1` |
| a default value | the initial value of the field |

Each package also has `Type_Name`, `Type_Hash`, `Encode` and `Decode`, and records compare
with `=`. Field names are kept as they are in the definition. A name that Ada reserves, or
that would clash, gets a suffix: `String_Msg` for a type, `_Field` for a field, `_Const`
for a constant. `crom generate ada` prints the package of every type it writes. Bounds
(`<=N`) are checked when a message is sent and when it is received. Floating-point fields
carry infinities and not-a-number as they come. A `wstring` is an `Unbounded_String` of UTF-8 text, as a `string` is; on the wire it is UTF-16, as ROS 2 sends it, and its bound counts UTF-16 units.

They are the same messages on the wire as in the other languages and in ROS 2.

## Components

```ada
Crom.Create (Component, "planner");               --  root namespace
Crom.Create (Component, "planner", "/robot1");
```

`Crom.Name (Component)` and `Crom.Namespace (Component)` say what they are once the
arguments of the program are applied (`--ros-args -r __node:=...`).

`Crom.Topics` is the generic of a message type; `crom generate ada` (and
`crom_ada_add_executable`) gives it already instantiated for each type asked, as
`<Package>.<Type>.Topics`. It gives `Input` and `Output`, and both are connected through a
component:

```ada
Scans.Connect (Laser, Component, "/scan");
Scans.Connect (Laser, Component, "/scan", (Capacity => 1024 * 1024, others => <>));
```

`Crom.Options`: `Capacity` (largest message: by default what its type allows, or a small
start that grows), `Max_Readers` (64), `Fixed` (memory reserved whole and never grown, for
real time), `Wait_Free_Readers`, and the QoS announced to ROS 2 (`Depth`, `Reliable`,
`Transient_Local`). With `Local => True` the topic stays on this machine: an output is
not sent outside, an input is not fed from outside, even when a ROS 2 node publishes it.
With `Integrity => True` an output adds a check to what it writes and an input refuses what does not
match (damaged, of another topic, without a check) as if it had not come; every writer of the
topic must add it ([features](features.md#checked-messages)). With `Valid_For => 0.3` each
message of an output is good for 0.3 s after it is published: older, every reader of CROM
takes it as none, and `Get` says it is not available (`rt_deadman` in the examples)
([features](features.md#messages-that-expire)).
An input of a real-time cycle reads a writer that gives it no help (an elastic one, the gateway's included) in at most 16 tries: a read overtaken at every try is *busy*, counted, and the input keeps what it held (D-177). With `Wait_Free => True` such an input asks for wait-free reads only: an elastic writer
is then refused when its cycle starts, and `crom check` says it as an error.

## Inputs

| | |
|---|---|
| `Get (I, M, Available)` | the latest value; `Available` is `False`, and `M` untouched, if nothing was ever written |
| `Updated (I)` | whether a value newer than the last one read is available |
| `Wait (I, Timeout)` | sleep until there is one; not for a task that must not block |
| `Get_Fresh (I, Max_Age, M, Available)` | the value only if it is at most that old |
| `Age (I, Value, Available)` | how old the last value is, by the clock of the domain |
| `Drain` (generic) | calls `Receive (M, Info)` with the new value of every writer (each in its order, writers merged by when they wrote); one that cannot be decoded is refused (D-166) |
| `Info (I)`, `Has_Value (I)` | sequence number, source timestamp and writer of the value last read |
| `Has_Writer (I)`, `Writers (I)` | whether the topic has live writers, and how many |
| `Crom.Refused (I)`, `Crom.Invalid_Times (I)`, `Crom.Max_Age (I, Value, Has)` | how many messages it refused, how many values it took stamped ahead of the clock, and its freshness contract, as the core keeps them (D-166) |
| `Crom.Lost (I)` | how many messages were lost: overwritten in their writer's history before a drain read them (D-171); a drain says them too, in the `Lost` of the `Sample_Info` of the next message of that writer |
| `Crom.Busy (I)` | how many of its real-time reads found nothing because a writer without help overtook every try (D-177); the cycle judges freshness as for a sample that did not come |
| `Remap (I, Topic)`, `Remap_When_Ready (I, Topic, Timeout)` | point the input at another topic |

```ada
Scans.Get (Laser, Scan, Fresh);
if Fresh then
   Use_It (Scan);
end if;
```

**A value is accepted whole, or not at all** (D-166). The value, its `Info`, its expiry and the
topic it came from always belong to one sample, decided by the core: the binding keeps only
its decoded copy. A sample that cannot be decoded, or whose check or header does not match,
is refused: the input keeps what it had, with its own expiry, and `Crom.Refused` counts it. A
value stamped ahead of the clock of the domain is kept but never fresh (`Crom.Invalid_Times`):
a cycle that asks for freshness is held by it. Durations (`Max_Age`, `Valid_For`, periods,
deadlines) go through the one conversion of the core: a negative one is `Crom.Argument_Error`.

The value handed out is a copy that belongs to the caller.

## Outputs

| | |
|---|---|
| `Set (O, M)`, `Set (O, M, Seq)` | publish, optionally getting the sequence number. Encoded straight into shared memory |
| `Capacity (O)` | largest message it accepts |
| `Readers (O)` | how many inputs read it now (one for the gateway while somebody outside asks for it) |
| `Remap (O, Topic)` | move the output to another topic |

A message larger than the capacity raises `Crom.Too_Large_Error`, and nothing is published.

A component can be a type of its own: `type My_Node is new Crom.Component with record ...`,
with its methods as primitives in a package and `Node.Log_Info (...)`, `Node.Create (...)` in
prefix notation; the step given to `Run` and the handlers of activities and transitions call
them (`run_timer_ada`, `lifecycle_heater_ada`, `run_activities_ada` in
`crom_examples`).

## A cycle: `Crom.Run`

For a component that does the same thing at a fixed rate, `Crom.Run` takes care of the
loop. It is a generic procedure, instantiated with the step:

```ada
procedure Step (Cycle : in out Crom.Cycle) is
   Fresh : Boolean;
begin
   Scans.Get (Laser, Scan, Fresh);       --  always there: the contract says so
   Twists.Set (Command, Compute (Scan, Cycle.Now));
end Step;

procedure Run is new Crom.Run (Step);

Inputs : Crom.Input_Set;
Report : Crom.Run_Report;
...
Crom.Set_Max_Age (Laser, 0.15);
Crom.Watch (Inputs, Laser);
Run (Component, Crom.Hz (100.0), Inputs, Report);
```

- **A picture of the inputs.** What each input of the set held when the cycle began is
  what `Get` gives during the whole step, whatever is published meanwhile. (`Drain` still
  looks at the topic.) A set holds at most 64 inputs, which must outlive it.
- **Freshness as a contract.** An input with `Set_Max_Age` must have a value that recent,
  or the step does not run in that cycle: the cycle is *held* and counted.
- **A fixed schedule.** `Crom.Hz (Rate)`, `Crom.Every (Period)` (both checked by the core:
  `Argument_Error` for a period that is not more than zero and at most a day), or a
  `Crom.Schedule` aggregate with `Period`, `Deadline`, `Max_Cycles` and `Handle_Signals`. The first cycle starts at once and the
  next ones at fixed instants, without drift. Cycles that a long step ran over are
  skipped, not replayed.
- **Monitors.** The `Run_Report` has `Reason`, `Steps`, `Held`, `Withheld`, `Deadline_Misses`,
  `Skipped`, `Max_Step` and `Max_Late`; a broken contract (`Held`) is told apart from a cycle given to the life cycle: a transition, a change of parameters or work in quiet (`Withheld`, D-182).
- **Reactions.** A missed deadline is said, at most every ten seconds. With
  `On_Miss => Crom.Stop, Miss_After => 3, Miss_Within => 5` the run stops after 3 misses
  in the last 5 cycles (at most 64); `Crom.Deactivate` takes the component to inactive,
  and `Crom.Fault` runs the error processing of ROS 2 (the transition `Error`).
  `On_Stale` and `Stale_After` do the same after that many cycles in a row held by a stale
  input. A run stopped this way ends with `By_Deadline_Missed` or `By_Stale`.
- **The daemon gone.** The modes, the restarts, the network and what cleans up after a process
  that died are kept by `cromd`; without it a cycle goes on, and says it once, when the
  daemon has been gone for 3 s (after it was seen: a program without a daemon from the
  start, while developing, says nothing), and once more when it is back. `On_Daemon_Lost => Crom.Stop, Daemon_Lost_After => 2.0` reacts as the others, and
  stops with `By_Daemon_Lost` (`lifecycle_watchdog_ada daemon` in the examples).
- **A budget.** `Budget => 0.005` says the step takes at most that (at most the deadline):
  `crom check` uses it to prove the real-time cycles of a machine fit in its processors,
  and a step that takes longer is counted (`Report.Budget_Overruns`) and said.
- **No allocation in real time.** Built with
  `crom_ada_add_executable(<name> <main.adb> ... WATCH_ALLOCATIONS)`, which links
  `libcrom_watch` ahead of the C library (or run with `LD_PRELOAD=libcrom_watch.so`), every
  allocation made inside a real-time
  step is counted (`Report.Allocations`, `crom ps`) and said at most every ten seconds;
  `On_Alloc => Crom.Stop` ends the run with `By_Allocated` instead.
- **The services of a ROS 2 managed node.** `Lifecycle_Services => Crom.Services_Offered`
  (or `Services_Not_Offered`) says whether the component offers them; by default
  (`Services_By_Rule`), when it has code for its transitions or does not start active.
  `crom lifecycle` drives it either way (D-157).
- **A step that does not end.** A step that is still running after ten times its deadline
  (at least one second) is said, and `crom ps` shows it stuck; when it ends after all, that
  is said too. `Stuck_After => 2.0, On_Stuck => Crom.Stuck_Exit` sets the time and ends
  the process with code 70 instead, for whoever supervises it to start it again
  (`crom deploy` units restart it).
- **An orderly end.** The run ends when the step calls `Cycle.Stop`, after `Max_Cycles`,
  on SIGINT or SIGTERM (the cycle in progress finishes first), or when the step raises:
  the exception leaves `Run`.

- **Real time.** `Realtime => Crom.Required` (or `Crom.If_Permitted`) in the schedule runs
  the cycles under real-time scheduling, with the memory of the program kept in RAM. The
  priority follows from the deadline, the shorter the higher (1 ms is 80, 10 ms is 70).
  `Cpu` ties the cycles to one processor, and `Report.Realtime_Priority` is the priority
  they ran with (zero under ordinary scheduling). The system has to allow it (`ulimit -r`,
  `ulimit -l unlimited`); with `Required`, `Run` raises `Crom.IO_Error` saying what is
  missing. A real-time step must not block or run without end. With `Required`, an input
  refuses a writer that gives it no help (one not fixed: [memory](memory.md#fixed-for-real-time)).

- **Traces.** Every step is traced without asking. A `Crom.Span` marks a stretch inside
  the step, from `Crom.Start (Planning, Cycle, "plan")` to `Crom.Finish (Planning)` or to
  the end of the scope where it is declared. `crom trace` shows both.

With `On_New_Data` (or `Without_Clock`) in its schedule, the step given to `Run` wakes on its
inputs as an activity of one step with the name of the component, run in this task (D-161), as
`Set_Schedule` does; woken by requests, or in the calling task, it names its servers in an
activity (`Set_Schedule`): `Run` raises `Argument_Error` for `On_Request` and
`In_Calling_Thread`.

`Crom.Run_Alone` is the same for a step that reads no inputs. `Cycle.Number`,
`Cycle.Now` (a `Crom.Time`) and `Cycle.Late` tell the step about its cycle. As in
`Ada.Real_Time`, a span between two instants is a `Crom.Time_Span`, with a sign; their arithmetic
saturates, and `Split` / `To_Time` convert to and from `builtin_interfaces`.
`Crom.Milliseconds (Span)` gives the signed span in fractional milliseconds as a `Long_Float`.
`Crom.Request_Shutdown ("reason")` ends every run of the program (see Starting, stopping and
errors).

An Ada component has the same life cycle as the others, and `crom lifecycle` drives it from
outside. Its code for the transitions goes to `Crom.Set_On_Transition` (in a run of its
activities, below), to a component of a chain (`Add ... On_Transition`) or to the followers
of a group (`Follow_With`).

A step sees what its cycles have counted so far, before the one in progress, in
`Crom.Deadline_Misses (Cycle)` and `Crom.Skipped (Cycle)` (those of its chain, for a
component of one).

`Crom.Time_Reset (Cycle)` is true in the first step after the time of the domain started
again (another source, or a jump back: a simulator that restarts, a recording played from
its start): what the step keeps with stamps of the time before is of another time.

## Activities: tasks CROM makes

A component can run more than one step, each at its own pace, in tasks CROM makes. Each one
is an **activity**: a step (a `Step_Handler`), its ports and when it runs, its `Schedule`.
The component keeps every activity made for it, and `Crom.Activities.Run (Node, Reports)`
runs them all (D-161):

```ada
with Crom.Activities;
...
type Follow is new Crom.Activities.Step_Handler with null record;
overriding procedure On_Step (H : in out Follow; C : in out Crom.Cycle);

Follower : aliased Follow;
Planner  : aliased Plan_Step;
Control  : Crom.Activities.Activity;
Plan     : Crom.Activities.Activity;
Ports    : Crom.Activities.Port_Set;
None     : Crom.Activities.Port_Set;
Reports  : Crom.Activities.Report_List (1 .. 2);
...
Crom.Activities.Own (Ports, Pose);       --  inputs, outputs, servers, ends of shared values and mailboxes
Crom.Activities.Own (Ports, Motors);
Control.Create (Base, "control", Crom.Hz (500.0), Ports, Follower'Access);
Plan.Create (Base, "plan", Crom.Hz (10.0), None, Planner'Access);
Crom.Activities.Run (Base, Reports);
```

Nobody writes a task, a lock or a barrier. With a single activity, nothing is named: every input and output of its component is its own; with several, each names the outputs it writes. A mailbox or a shared value is not of a component: the activity that uses it names it. The ports given become the activity's own: while
it runs, its outputs are written from its step only (`Crom.Activity_Error` otherwise), and
its inputs show during each step what their topics held when its cycle began. `Run` runs
them until one ends (the others with `By_Together`); an exception of a step ends the run and
is raised by `Run` once everything stopped. `Reports` gets one report per activity, in the
order they were made, then for each chain its whole and one per step, as many as fit. A
component with no activity lives until the run is stopped, answering its services. The
handlers, the ports and the activities and chains must outlive the run.
`run_activities.adb` in `crom_examples` is a complete program.

**A component that runs in one way** says so with `Set_Schedule` (D-174): the component's one
cycle, named as it (`/talker`), which drives its life cycle itself, between its steps (its
`Set_On_Transition` code is called there); `crom ps`, `crom lifecycle list`, `crom check`, an
order of the system file and the trace see one cycle, `/talker`. It takes every option of the
schedule (rates, `On_New_Data`, `On_Request`, triggers, deadlines,
real time). `Crom.Activities.Run (Node, Report)` runs it in this task; a run of several
components runs each with its schedule in a task of its own:

```ada
Talk.Set_Schedule (Talker, Crom.Hz (2.0), Talker_Ports, Speaker'Access);
Listen.Set_Schedule (Listener, Crom.On_New_Data, Listener_Ports, Hearer'Access);
Crom.Activities.Run
  (Crom.Activities.Component_List'(Talker'Access, Listener'Access), Crom.Activities.No_Sequences, Reports);
```

A second `Set_Schedule` of a component raises `Crom.Argument_Error` at once; a run of a
component with its schedule and activities too raises it, saying to make the step one more
activity. (`Schedule` is the name of the type, hence `Set_Schedule`.)

The task that calls `Run` drives the life cycle of a component with activities, with no step
of it in progress (a declared schedule drives its own, above). Before the run, `Crom.Start_In (Base, Crom.Unconfigured)` says the state it starts
in (active by default) and `Crom.Set_On_Transition (Base, Handler'Access)` its code for the
transitions (a `Crom.Transition_Handler`: `False` refuses, an exception fails: the error
processing of ROS 2 follows, `On_Transition` gets `Error`, accepted unconfigured or else
finalized for good, and the run ends). Several components run in one task with `Run (Nodes, Chains, Reports)`; a list
written in place is qualified:

```ada
Crom.Activities.Run
  (Crom.Activities.Component_List'(Camera'Unchecked_Access, Detector'Unchecked_Access),
   Crom.Activities.No_Sequences, Reports);
```

Each one keeps its own life cycle, or they share one with `Follow` (the leader must be in the
run too).

**Waking on data, on requests and on triggers.** An activity runs by its clock, and can also
run as soon as something happens; its task sleeps until then. `Crom.On_New_Data`,
`Crom.On_Request` and `Crom.On_Trigger` are schedules without a clock; the fields
`On_New_Data`, `On_Request` and `Without_Clock` of a schedule say the same next to a clock,
and `At_Most` is the least time between two runs for them:

```ada
Crom.Activities.Own (Inputs, Node.Chatter);
Node.Listen.Create (Node, "listen", Crom.On_New_Data, Inputs, Node.Listening'Access);
Crom.Activities.Own (Servers, Node.Service);
Node.Answer.Create (Node, "answer", Crom.On_Request, Servers, Node.Answering'Access);
```

A `Crom.Generic_Topics.Generic_Input` is an `Any_Input` and a `Generic_Output` an
`Any_Port`: they are owned, woken on and watched (`Data_Of`) as any other.

A trigger of a component wakes one activity when another raises it, in any task:

```ada
Node.Path_Ready.Create (Node, "path_ready");      --  a Crom.Activities.Trigger of the component
Node.Plan.Create
  (Node, "plan", Crom.Hz (10.0), None, Node.Planning'Access, Raises => (1 => Node.Path_Ready'Unchecked_Access));
Node.Follow.Create
  (Node, "follow", Crom.On_Trigger, None, Node.Following'Access, On => (1 => Node.Path_Ready'Unchecked_Access));
...   --  in the step of plan:
H.Node.Path_Ready.Raise_It;
```

An activity (or `Set_Schedule`) also wakes on inputs it does not own, `Data_Of => Inputs'Access`
(a `Crom.Input_Set`: they go on being read where the program keeps them, and are followed when
they move, D-162), and on topics by name, without reading them, `Topics => (1 =>
To_Unbounded_String ("/scan"))`. `Hz_From => Rate'Access` (a `Rate_Source`) is its rate asked of
the configuration each time the component becomes active, never more often than its schedule
(D-147). A server of one goal at a time (`Crom.Actions.Server`) is a port, as a service server
is: an activity owns it with `Own` and wakes on it with `On_Request`.

Only a step made with the trigger in `Raises` raises it (`Crom.Argument_Error` anywhere
else); `Run` refuses a trigger that nobody raises or nobody runs on. A component of a chain
can raise a trigger of its component too (`Add ... Raises`), and an activity run on it.
`listener_ada`, `add_two_ints_server_ada` and `run_trigger_between_ada` in
`crom_examples` are complete programs.

**In the calling task.** `In_Calling_Thread => True` in the schedule runs the activity in
the task that calls `Run`, which makes the transitions between its steps: for a step that
must run there. A run of a single activity runs it there without asking; two that say it
are refused (`run_calling_thread_ada`).

**Chains.** A chain runs steps of several components one after the other in every cycle, in
one task; its type keeps the name `Sequence` (`loop` is a word of Ada):

```ada
Fast : aliased Crom.Activities.Sequence;
...
Fast.Create ("fast", Crom.Hz (200.0));
Fast.Add (Localizer, Odom_Ports, Predictor'Access, Period => 0.01);
Crom.Activities.Run (Base, (1 => Fast'Unchecked_Access), Reports);
```

`Fast.Run (Whole, Stages)` runs one alone, in the calling task. The run drives the main
cycles of the components it is given, so a step of one of them in a chain runs in cycles
with a name (`Cycle_Name`; `run_reconfigure_ada`).

**Without a component.** `Create (A, Name, S, Ports, Handler)` (no `Node`) makes an activity
of the component of the process, `Run (Activity_List'(Control'Unchecked_Access, Ros'Unchecked_Access),
Reports)` runs them, `Crom.Activities.Set_On_Transition (Handler'Access)` is the code of that
component for its transitions, `Crom.Activities.Start_In (Crom.Inactive)` (before the run;
`Finalized` is refused) the state it starts in, and `Crom.Now` is the clock of the domain. That component is
one per process, called as the program; CROM sees it, ROS 2 does not (`run_process_ada`).

### A component of a chain that also runs when another one asks: triggers

```ada
Fast.Create ("fast", Crom.Hz (200.0));
News.Create (Fast, "news");               --  a Crom.Activities.Trigger, before who names it
Fast.Add (Sensors, Scan_Ports, Reader'Access, Raises => (1 => News'Unchecked_Access));
Fast.Add (Localizer, Odom_Ports, Predictor'Access, Period => 0.02,
          On => (1 => News'Unchecked_Access), At_Most => 0.01);
...   --  in the step of Reader:
News.Raise_It;                            --  `raise` is a word of Ada
```

A component of a chain runs by its rate, or in the cycle in which one before it raises a
trigger it listens to (`On`): in the same cycle, in order, with its next cycle by the clock
a whole period later. `Raise_It` outside the step of a component added with it in `Raises`
is `Crom.Argument_Error`. `At_Most` is the least time between two of its cycles: a trigger
that comes sooner waits for the first cycle that is not. `Run` refuses what cannot work (a
trigger nobody raises or nobody listens to).

```ada
Scans.Create (Fast, "scans", (To_Unbounded_String ("/scan"), To_Unbounded_String ("/imu")));
Fast.Add (Perception, Scan_Ports, Perceiver'Access, On => (1 => Scans'Unchecked_Access), At_Most => 0.02);
Fast.Add (Sensors, Sensor_Ports, Reader'Access, On_New_Data => True);   --  on its own inputs
Fast.Add (Server, Server_Ports, Answerer'Access, On_Request => True);   --  on requests to its servers
...   --  in the step of Perceiver:
if Scans.Has_New ("/scan") then ...       --  or Has_New (1), Fired
```

A stage can also run **as soon as new data comes** (D-156), also between the cycles of its
chain, which wakes up for it: a trigger the core raises when a sample arrives on its
topics, or the data of the stage's own inputs. A cycle woken by data runs only the stages
that listen; the others wait for the clock, whose instants stay where they were. For data,
`At_Most` bounds the runs for data, besides those of the clock (so it may be more often than
the chain); without it, as many runs for data as the chain has cycles. A step woken by requests
without `At_Most` serves each request as it comes (D-181), not once per cycle of the chain;
`crom check` cannot bound it (unknown) until it says `At_Most`. In the step,
`Fired` and `Has_New` say whether, and on which topic, there is data the stage has not had
since its last run. The topics are watched without reading them: a watcher in the slot's
table of readers, which the writer wakes and nobody counts as a reader. `chain_on_data` in
`crom_examples` is a complete program.

**On inputs, not names** (D-162): a trigger on the inputs themselves follows them when they
move to another topic (`crom remap`, or the program), and does not own them: they go on
being read wherever the program keeps them. It may be made with none and be given them
later, from any thread, with `Watch`: for inputs made when a component configures, given
them then, other ones after a new configuration, and none when they go. Its chain takes
their topics between its cycles; the places of `Has_New` are those of the last list.

```ada
Crom.Watch (Inputs, Scan);  Crom.Watch (Inputs, Imu);
Sensor_Data.Create (Fast, "sensor_data", Inputs);   --  on these inputs, not on names
Sensor_Data.Watch (Others);                          --  other ones, from any task
```

`chain_on_ports.adb` in `crom_examples` is a complete program: a step woken by inputs it does
not own, which keeps waking for one the step moves to another topic.

### Configuring again without ending the run

```ada
type Slower is new Crom.Quiet_Work with record ... end record;
overriding procedure Do_Work (W : in out Slower) is
begin
   if Crom.Make_Transition (W.Robot.all, Crom.Deactivate) then
      W.Rate.Hz := 20.0;
      W.Up := Crom.Make_Transition (W.Robot.all, Crom.Activate);
   end if;
end Do_Work;
...
Fast.Add (Planner, Plan_Ports, Plan'Access, Hz_From => Planner_Rate'Access);
...   --  in any step:
Crom.When_Quiet (Robot, Work'Access);
```

`Crom.When_Quiet` leaves work to be done a moment later by the task that drives the life
cycle, with no step in progress in any cycle of the component or of its group; it never waits
and allocates nothing. Inside, the transitions of the group are made by hand
(`Make_Transition`) and parameters set; what is asked from outside meanwhile (`crom lifecycle
set`) waits for it, and nothing is lost. An exception of the work ends the run, and `Run`
raises `Crom.Argument_Error` with it in the message. The work must live until it is done or
the run ends. A rate that is part of the configuration is a `Rate_Source`, whose `Hertz` is
asked each time the component becomes active, before its first step: `Hz_From` instead of
`Period`, and `At_Most_From` (in hertz) instead of `At_Most`. One that cannot be ends the run.
The rate of a chain itself does not change while it runs.

`Crom.In_Quiet (Robot, Work, Timeout)` asks for the work as `When_Quiet` does and waits for it,
from outside the run (D-180): what `Do_Work` leaves in `Work` is the answer, and what it raises
is raised there. The work is code of the transitions of the component that asked for it (D-180): it uses every guarded state the component's activities use, whatever state it is in, and nothing else. While no run drives the group it runs at once in the
calling task. `Closed_Error` if the run ends before it ran; `Unanswered_Error` if it did not
start within `Timeout` (then it never runs; begun, it is waited for to its end);
`Activity_Error` from a step of the group, `Would_Block_Error` from another step or from the
task that does the work of the group while it is busy elsewhere (it could never start). In code
for the transitions of the group, which holds it, it runs at once.

`At_Most` is a duration; `Crom.At_Most_Hz (Crom.On_New_Data, 200.0)` gives it from a rate,
checked by the core. A schedule without a clock (`On_New_Data`, `On_Request`, `On_Trigger`)
has a period of zero: the core keeps its own pace between wake-ups.

Between activities, without locks, in every instance of `Crom.Topics`: `Shared` (`Create`,
as large as the largest message of the type, or with a capacity in bytes for a type without
one; one `Shared_Writer`, whose `Publish` never waits; up to 16
`Shared_Reader`, whose `Get` gives one value for the whole step) and `Mailbox` (`Create` with
how many messages, and of how many bytes when the type has no largest message; any `Mailbox_Sender`, whose `Send` is `False` when it is
full; one `Mailbox_Receiver`, drained with `Drain_Mailbox`). A message that does not fit is
`Crom.Too_Large_Error`. All the buffers of a `Shared`, or all the cells of a `Mailbox`, take 1 GiB at
most: more, or memory the system refuses, is `Crom.Argument_Error` saying why.

The same of any Ada type, never encoded, in `Crom.Values` (D-145): the values stay in the
program as they are and the core only says which one is the latest, which ones are being
looked at and which cell holds the next notice.

```ada
package Poses is new Crom.Values (Pose);
Target : Poses.Shared;
Target.Create ("target");
Target.Writer (W);  Target.Reader (R);
Poses.Publish (W, P);                    --  or Publish_In_Place (W, Seq) with a Fill procedure
Poses.Get (R, P, Available);             --  or Read (R, Available) with a Look procedure, in place
Box.Create ("notices", 8);  Box.Sender (S);  Box.Receiver (Rx);
if not Notices.Send (S, N) then ... end if;   --  full
Notices.Take (Rx, N, Available);             --  or Drain (Rx, Count) with a Receive procedure
```

The ends may outlive what made them: the values go with the last of them.

State too large to copy in every cycle, that one activity changes in parts and another looks
at, is guarded:

```ada
package Costmaps is new Crom.Activities.Guarded_States (Costmap);
Grid : Costmaps.Guarded;
Costmaps.Create (Grid, "costmap", Empty, (Map'Unchecked_Access, Control'Unchecked_Access));
--  A work on it: a type with On_State, used with Use_State (Grid, Work) from a step.
type Paint is new Costmaps.Work with record Cell : Natural; end record;
overriding procedure On_State (W : in out Paint; S : in out Costmap);
```

`Use_State` calls `On_State` holding the state; what it raises leaves `Use_State` once the
state is given back, and poisons it: every later `Use_State` raises `Crom.Poisoned_Error`
until `Recover_State (Grid, Work)` gives the work the state as it was left, to check it or
build it again (said in the log). Only the activities and chains given (created, before they run, of
any component: a state of several components lists those of each) use
it while they run (`Crom.Activity_Error` from anywhere else); before and after, any task. A
`Use_State` inside another one is `Crom.Activity_Error` too: guarded states never lock each
other. Its lock inherits priority, and free it costs one atomic operation. `Set_Max_Hold`,
before its users run, declares the most any `Use_State` holds it: the blocking `crom check`
counts for the activities of more priority; a longer hold is counted
(`Hold_Overruns` in `Statistics`) and said by the cycle of the step. `Set_Max_Hold_Of
(Grid, "/component:activity", 0.000_3)` declares it for one holder (a sequence by its name,
`"/component"` for its own task), 0.0 for one that never holds it: `crom check` counts each
holder's own. The code of the transitions of a component uses what its activities use, also
while they run. A hold outside a real-time step is measured by what its task ran.
`Statistics` gives what it measured. The package may be instantiated anywhere. `shared_costmap.adb` is a complete
program. A name that ends with `*` is a family (D-150): it stands for itself and for every
other guarded state of the process whose name starts the same (`nav_state*`:
`nav_state_pose`, `nav_state_map`), also those made while it runs. The description says it
once, with one `Set_Max_Hold` for any of them. One of a family is used by the users of its
family, and `Create` refuses one of a live family with users of its own.

## Reports, origins, offsets and priorities (D-179)

`Run_Report.Name` says what ran. `Schedule.Priority` (1 to 90, with real time) and
`Schedule.Offset` (within the period, after the origin every periodic activity of the run
shares). Ports and triggers named by an activity or a sequence are found when the run
starts: they may be connected after, and one not connected or finalized then is an
`Argument_Error` that names it. A mailbox receiver among the ports of an activity on data
wakes it on every message.

## Messages for people, and events

```ada
Crom.Log_Info (Component, "ready");
Crom.Log_Warn (Component, "the map is old");
```

`Log_Debug`, `Log_Info`, `Log_Warn`, `Log_Error` and `Log_Fatal` (or `Crom.Log`) print on
the standard error of the program, in the format of ROS 2, and publish on `/rosout`.
`Crom.Set_Log_Level` leaves out the less serious ones; below `Info` they are left out
unless `CROM_LOG_LEVEL` (`debug`, `info`, `warn`, `error`, `fatal`) says otherwise. They
allocate nothing, also in a step that runs in real time (D-186): the text goes to the core as
it is, is handed to the thread of the console and written on `/rosout` without waiting.

`Crom.Log_Info ("...")` without a component (and `Log_Debug`, `Log_Warn`, `Log_Error`,
`Log_Fatal`, `Crom.Log (Level, ...)`, `Crom.Set_Log_Level (Level)`) says it as the component of the process (D-124), for a program without a component of its own: a
step of an activity of the process, a callback, main. The same line with the name of the
program, on the console, in the black box and on `/rosout`, as the node named after the
program (D-189); it allocates nothing in a step either.

An output connected with `History => 32` in its options keeps its last messages, and
`Drain` on any input of the topic delivers every one of them, oldest first.

## Life cycle and groups

A component is in one of the states of a ROS 2 managed node: `Crom.State (C)` is
`Unconfigured`, `Inactive`, `Active` or `Finalized`. Its cycles take it to `Active` when
they start, and it is taken further from outside (`crom lifecycle set`, `ros2 lifecycle set`);
a run ended by a shutdown says `By_Finalized`.

Several components of one process can have one life cycle: `Crom.Follow (Sensors, System)`,
before `Sensors` has any cycle. With `Crom.Follow_With (Arm, Robot, Arm_Code'Access)` the
follower brings its own code: a type derived from `Crom.Transition_Handler` whose
`On_Transition (H, T)` says whether it accepts `T` (an exception fails: the group goes
through its error processing, and the run that drives it ends with that error;
`Make_Transition` raises it). The
handler must live as long as the component. Going up (configure, activate) the leader makes
it first and then its followers, in their order; if one refuses, those that made it are taken
back in reverse order and nobody changes state. Going down (deactivate, cleanup, shutdown) no
step of the group is in progress, in any task, and the followers make it in reverse order,
the leader last; the group goes down whoever refuses. `Crom.Make_Transition (Robot,
Crom.Configure, Robot_Code'Access)` makes a transition by hand while no run drives the group,
and `Crom.Make_Transition (Robot, Crom.Configure)` with its own handler (`Set_On_Transition`).
Made before a run, the run goes on from where they left it, never back down (design 9.11).
`Crom.To_String (Crom.Inactive)` and `Crom.To_String (Crom.Configure)` give the words of the
core. A `Crom.TF.Buffer` of the component read in an activity is taken in when its cycle
begins (`tf_activities_ada`). `lifecycle_group_ada` in `crom_examples` is a complete program.

## Services: `Crom.Services`

A generic over the generated packages of the request and the response of a service, given
already instantiated as `<Package>.<Service>_Service` when both parts are asked:

```ada
with Example_Interfaces.AddTwoInts_Request;
with Example_Interfaces.AddTwoInts_Response;
with Example_Interfaces.AddTwoInts_Service;
...
package Request renames Example_Interfaces.AddTwoInts_Request;
package Response renames Example_Interfaces.AddTwoInts_Response;
package Adders renames Example_Interfaces.AddTwoInts_Service;

--  A server: its step answers every request that arrived.
function Add (R : Request.Message) return Response.Message is ((sum => R.a + R.b));
procedure Answer is new Adders.Answer_All (Add);
Adders.Serve (Service, Component, "/add_two_ints");
...   --  in the step:  Answer (Service);

--  A client: in a step, Call and, in the cycles that follow, Answer; outside, one Ask.
Adders.Connect (Client, Component, "/add_two_ints");
Reply := Adders.Ask (Client, (a => 2, b => 3));   --  Crom.Service_Timeout (5 s) by default
```

There are no callbacks. `Take` and `Reply` answer one request at a time (the `Ticket` of a
request goes with its answer); `Answer_All` answers all, in order, through the core
(`crom_server_serve`): a request that cannot be read, or on which the code raises, is not
answered, the others are, and the first exception is raised at the end; an error of the
library is raised at once. A server with no rate of its own waits for its requests
with `Wait (Server, 1.0)` (`True` when one is there), and an activity that owns the server
(`Own (Ports, Service)`) with `Crom.On_Request` as its schedule runs as soon as it is asked
(`add_two_ints_server_ada`). `Ready` says whether a
server is there. `Ask` waits for a server and for the answer, at most `Timeout`
(`Unanswered_Error` after; zero does not wait, a negative one is `Argument_Error`) and is
refused inside a step (`Would_Block_Error`): a step uses `Call` and `Answer`. Outside a step,
`Call (Client, R, Seq)` gives the number of the request, `Take (Client, A, Seq, Available)`
the next answer that arrived with the number of the request it answers, `Wait (Client,
Timeout)` sleeps until one may have, and `Call_Wait (Client, R, Timeout, A, Available)` sends
and waits for the answer (`Available` false if it did not come in time: `Take` hands it out
if it comes later). A loss is never silent (D-171): answers overwritten before the client
took them, or requests its server lost because it called faster than the server took them,
make `Take` raise `Lost_Error` once for each loss (an answer that came
after it may be given first); `Lost (Server)`
and `Lost (Client)` count them. With `crom_ada_add_executable`, give the parts of the service in `TYPES`
(`example_interfaces/srv/AddTwoInts_Request example_interfaces/srv/AddTwoInts_Response`).
`add_two_ints_server_ada` and `add_two_ints_client_ada` in `crom_examples` are complete
programs; they serve and ask the programs of every other language, and ROS 2 nodes.

## Parameters: `Crom.Parameters`

A parameter is declared with its default, which fixes its type, and with what it admits:

```ada
with Crom.Parameters; use Crom.Parameters;
...
Create (Max_Speed, Component, "max_speed", 1.0,
        (Description => To_Unbounded_String ("How fast to go, in m/s"),
         Has_Range => True, Min => 0.0, Max => 2.0, others => <>));
Create (Label, Component, "label", "Cruising");
Create (Wheels, Component, "wheels", Interfaces.Integer_64'(4), (Read_Only => True, others => <>));
...   --  in the step:
if Updated (Max_Speed) then ... end if;
Speed := Get_Float (Max_Speed);
```

Booleans, 64-bit integers, `Long_Float`, strings, bytes and lists of each
(`Boolean_Array`, `Integer_Array`, `Float_Array`, `Byte_Array`, `String_Lists.Vector`). A
value given when the program starts (`--ros-args -p max_speed:=0.5`, or a parameter file)
takes the place of the default; `Given` says whether one was. A change asked from outside
(`crom param set`, `ros2 param set`) is checked against what was declared and applied
between cycles, never inside a step; one that breaks it is refused before it reaches the
component. There are no callbacks: the step reads the parameter as it reads an input, and
`Updated` says whether it changed since it was last read. `Get_*` of another type than its
own raises `Type_Error`; `Set` from inside the component is checked like a change from
outside (`Argument_Error` says why it was refused). `Param_Names (Component)` lists what was
declared and `Param_Values (Component)` gives every parameter with its value now, by name (a
map of `Param_Value`, a record with the type as its discriminant: `Values
("max_speed").As_Float`): the whole configuration of a component, to show it, save it or
sign it. `Freeze_Parameters (Component, Reason)` refuses from then on every change, from
outside or from inside, saying `Reason` (parameters are still read, and new ones declared),
until `Unfreeze_Parameters (Component)`: what a system whose configuration was checked does
before it moves. The cycles of a component answer what is asked about its parameters from
outside between steps; a component that runs a loop of its own calls `Serve_Parameters
(Component)` there. `params_ada` in `crom_examples` is a
complete program.

## Actions: `Crom.Actions`

A generic over the generated packages of the goal, the result and the news of an action,
given already instantiated as `<Package>.<Action>_Action` when its three parts are asked:

```ada
package Fibonacci renames Example_Interfaces.Fibonacci_Action;

--  A server pursues one goal at a time; its step takes the goals it wants and moves on.
function Fits (G : Goal.Message) return Boolean is (G.order in 0 .. 45);
procedure Take is new Fibonacci.Decide_All (Fits);
...   --  in the step:
Take (Server);
Fibonacci.Current (Server, G, Available, Started);
if Available then
   ...  Fibonacci.Send_Feedback (Server, News);
   ...  or Fibonacci.Finish (Server, Fibonacci.Succeeded, R);
end if;

--  A client sends a goal and looks at its news and at how it ended.
Fibonacci.Send (Client, (order => 10));
Fibonacci.Next_Feedback (Client, News, Available, Latest => False);
Fibonacci.Outcome (Client, Status, R, Available);

--  Or asks and waits, told each news as it comes (in this task, while it waits).
procedure Heard (F : Example_Interfaces.Fibonacci_Feedback.Message) is ...
procedure Ask is new Fibonacci.Ask_With_News (Heard);
Ask (Client, (order => 10), 30.0, Status, R);
```

There are no callbacks and no task per goal. `Decide_All` polls and lets the core decide on
the goals asked for, oldest first, until one is taken (`crom_action_server_accept`): a goal
that cannot be read, or on which the filter raises, is refused, and the first exception is
raised at the end. `Accept_Next (Server)` takes the first goal without reading it.
`Stop_Requested` says whether the goal being
pursued was asked to stop, by its client or by a newer goal (`Set_When_Busy`: `Replace`,
`Queue` or `Reject`). `Wait` waits for something to happen to the goal, outside a step;
`Ask` sends a goal and waits until it ends, at most `Timeout` (`Unanswered_Error` if nobody
serves it, it is rejected or it takes too long; zero does not wait, a negative one is
`Argument_Error`).

A `Goals_Server` pursues several goals at once, each by its `Goal_Id`: `Serve`, then in each
step `Poll`, `Take_Goal (S, Id, G, Available)` and `Decide (S, Id, Take)` for each goal asked
for (one that cannot be decoded is rejected, and its exception raised), `Take_Cancel (S, Id,
Available)` for each one asked to stop, `Send_Feedback (S, Id, F)` and `Finish (S, Id,
Status, R)`; `Status (S, Id)` says where a goal is (`Unknown`, `Accepted`, `Executing`,
`Canceling`) and `Pursued (S)` lists the ones pursued. It is a port: an activity that owns it
runs as soon as it is asked, with `Crom.On_Request`. With `crom_ada_add_executable`, give the
three parts in `TYPES` (`example_interfaces/action/Fibonacci_Goal`, `_Result`,
`_Feedback`). `fibonacci_action_server_ada` and `fibonacci_action_client_ada` in
`crom_examples` are complete programs, tested against every other language and ROS 2.

## Transforms between frames: `Crom.Tf`

```ada
Crom.Tf.Create (Frames, Component);              --  the TF of ROS 2, /tf and /tf_static
...   --  in the step:
Crom.Tf.Lookup (Frames, "world", "moon", Crom.Now (Cycle), Found, Known);
if not Known then Crom.Log_Info (Component, Crom.Tf.Why (Frames)); end if;

Crom.Tf.Create (Teller, Component);               --  a broadcaster
Crom.Tf.Send_Static (Teller, "planet", "moon", Crom.Tf.From_Translation (0.5, 0.0, 0.0));
Crom.Tf.Send (Teller, "world", "planet", Crom.Now (Cycle), Crom.Tf.From_XY_Yaw (X, Y, Yaw));
```

The cycles of the component take in what arrived when each begins, and the picture holds
still during the step. A lookup never waits: `Known` is `False` when the transform is not
there, and `Why` says why. A little ahead of the latest transform the answer is where the
frames would be by going on at the speed they had, and `Extrapolated` says so.
An instant of zero asks for the latest, as in `tf2`. `Lookup_Through` goes through a frame that
does not move; `Then_Apply`, `Inverse`, `Apply` (a point), `Rotate` (a vector: turned, not
moved) and `Yaw` work on transforms. As in `tf2`, `"*"` composes (`A * B` is `A` after `B`) and
moves a point (`T * P`), a `Quaternion`, a `Pose`, a `Wrench` (only turned) and a
`Pose_With_Covariance` (its covariance turned). The generic procedure `Move` gives a stamped
value in another frame, by the transform at the instant of its header (zero: the latest), as
`tf2`'s `Buffer.transform`:

```ada
procedure Move_Pose is new Crom.Tf.Move (Crom.Tf.Pose, Crom.Tf."*");
Move_Pose (Frames, Goal, "base_link", Stamp, "map", Moved, Used, Known);
Crom.Tf.Lookup_Velocity (Frames, "base_link", "odom", Crom.Now (Cycle), Crom.To_Time_Span (0.1), Speed, Known);
```

`Lookup_Velocity` is `tf2`'s `lookupVelocity` (`Reference`, `Point` and `Point_Frame` are its
other arguments), giving what `tf2` documents (design 14.9). With two activities, each sees
what its cycle took when it began, whatever the other takes in meanwhile. `Latest` gives the newest transform there is. `Create_For`
makes the buffer of a named cycle of the component (an activity), which updates it;
`Update` takes in what arrived, for a program without cycles. `Set` tells this buffer alone
where a frame is (`Fixed` for every instant). `Set_Future_Extrapolation` says how far ahead
of the latest transform a lookup is still answered (50 ms by default; zero turns it off),
`Set_Extrapolation_Window` the stretch of the past the speed of the frames is measured over
(50 ms), and `Set_Cache` how long transforms are kept (10 s). `Create (Told, Node, (Capacity => 4096,
Fixed => True, others => <>))` makes a broadcaster whose outputs are fixed, read wait-free by
real-time readers of `/tf` (D-177). `tf_broadcaster_ada` and `tf_listener_ada` in
`crom_examples` are complete programs.

## Rewiring from outside: `Crom.Remote`

For a program that rewires others while they run (a GUI, a supervisor), what `crom remap`
does: `Crom.Remote.Ports` (each component and its ports, with their `Kind`: `in`, `out`,
`server`, `client`, `action_server` or `action_client`; a service or an action moves as one), `Crom.Remote.Remap (Node,
Port, Topic, When_Ready, Timeout)` (or several rules: `(To_Rule (Port, Topic), ...)`) and `Crom.Remote.Reset (Node)`. A component of another machine is reached through the daemons, named `machine:/node` if it is not on this one only. All or nothing; a
failure raises `Name_Error` or `Argument_Error` with the reason. `Crom.Remote.Check` takes
the same arguments as `Remap` and says what it would do, without doing it: the same checks,
where the component runs (`it would not be done: ...` if one fails); a `Remap` checks again.
Example: `system_switchboard_ada`, which checks its whole plan before it changes anything.

## The clock of the domain from outside: `Crom.Clock`

```ada
Crom.Clock.Pin ("sim");                    --  what crom clock pin does
Put_Line (Crom.Clock.Pinned);              --  "sim", or "" if none
Crom.Clock.Unpin;
Crom.Clock.Restart (Before, After);        --  crom fault clock reset: the epochs
```

A pin lasts while the daemon of the domain lives (an error without one): `system`, `sim`, `gazebo` or `gazebo <world>`. Restarting the time is for a clock left behind: refused while a source holds it, and in a domain sealed without `faults: allowed`. The domain is the one of `ROS_DOMAIN_ID` and `CROM_SHM_DIR`. Without a daemon, `Unanswered_Error`. Example: `system_clock_pin_ada`.

## Modes of the system: `Crom.Modes`

`Crom.Modes.Create (Modes, Component)` before the component runs (`Machine => "robot"` for
another machine). `Names`, `Current`, `Get_Status` and `History` ask the daemon: outside a
step. `Modes.Set ("degraded", Request)` never waits, inside a step too (`Reason => "why"`
says why, for the log); `Request.Get_Outcome` says `Ended`, then `Reached`, or `Now`, `Why`
and `How` (`Failed`, `Withdrawn` when a transition will never be made, `In_Progress` when it
is still being made, or `Superseded`). A step asks `Crom.Mode_Changed (C)`, true in its first
step after the system reached another mode; `Crom.Mode_Epoch (Component)` outside. Failures raise `Crom.Mode_Error`. Example:
`system_mode_manager_ada`.

## Topics by the name of their type: `Crom.Generic_Topics`

```ada
Crom.Generic_Topics.Connect (Scan, Component, "/scan", "sensor_msgs/msg/LaserScan");
Crom.Generic_Topics.Connect (Copy, Component, "/scan_copy", "sensor_msgs/msg/LaserScan");
Crom.Generic_Topics.Take (Scan, Bytes, Available);          --  a Crom.Bytes.Buffer
if Available then
   Seq := Crom.Generic_Topics.Set (Copy, Crom.Bytes.To_Array (Bytes));
end if;
```

For a bridge or a recorder: any type installed, without a package generated for it; the
messages are CDR bytes with their header. `Set` refuses bytes that do not start with a
little-endian CDR header (`Argument_Error`, from the core), and `Readers` says how many read
the output. `Wait` sleeps until something new is there,
outside a step. `ros2_raw_relay_ada` in `crom_examples` is a complete program.

`Crom.Generic_Topics.Type_Definition ("sensor_msgs/msg/LaserScan")` is the text of an
installed type with the types it contains, as ROS 2 bags keep it (`Type_Error` if it is not
installed), and `Crom.Generic_Topics.Installed_Types` is what is installed, as JSON:
`{"version":1,"interfaces":[...],"types":[...]}`. Example: `system_type_info_ada`.

## The system as `crom` sees it: `Crom.Manage.System_View`

```ada
Topics : constant String := Crom.Manage.System_View (Component, "topic list");   --  JSON text
Info   : constant String := Crom.Manage.System_View (Component, "topic info", "/scan");
Crom.Manage.Create (Top, Component);                                          --  `crom top --json`
Changed : constant String := Crom.Manage.Look (Top);
Crom.Manage.Create (For_Map, Component);                                      --  a watch for the map
Map : constant String := Crom.Manage.Graph (For_Map);                           --  `crom graph --json`
Crom.Manage.Create (Costs, Component);                                        --  a watch for usage
Used : constant String := Crom.Manage.Usage (Costs);                            --  `crom usage --json`
```

What `crom ps`, `crom graph`, `crom topic list`, `crom topic info`, `crom node list`, `crom service list`, `crom action list`, `crom clock` and `crom lifecycle list|get` say, as their `--json` says it (the same text, with its "version"; its types in TypeScript are in `@crom/types`), comes from the core, so that a tool written in any language sees the system as `crom` does. The other machines of the domain are asked: outside a step. `system_look_around` in `crom_examples` is a complete program. What each machine, process and cycle costs comes the same way, look after look (`crom usage --json`, D-154): rates from the second look, `null` on the first; `system_usage_watch` in `crom_examples` is a complete program. The text is read with a JSON library (GNATCOLL.JSON, for one).

A tool that looks without being a component calls `Crom.Manage.System_View (What)` and `Create (W)` without one: the domain of the environment; one that also changes things makes its `Crom.Manage.Manager` and its `Crom.Modes.Modes` with `Create` and no component, audited for its actor (`CROM_ACTOR`) (see [Extending crom](extending.md)).

## Other components, seen and asked: `Crom.Manage`

`Crom.Manage.Observe (Me, "/pilot")` gives a `Component_View` (`State`, `Cause`, `Stuck`,
`Pid`, `Cycles`); a `Topic_Watch` (`Create (W, Me, "/scan")`, `Look`) the writers, age and
rate of a topic without subscribing. Both outside a step. A `Manager` (`Create (M, Me)`,
before the component runs) asks a transition without waiting: `M.Transition ("/pilot",
Crom.Deactivate, Asked)`, then `Asked.Get_Outcome` (`Ended`, `Done`, or `How` and `Why`);
`Asked.Wait (Timeout)` outside a step. `M.System_View ("graph", Asked)` (or `M.System_View
("topic info", Asked, "/scan")`) asks what the function `System_View` says without waiting
either (D-151): a step that watches the system asks in one cycle and looks at the text, in
`Told` of the outcome, in a later one. `M.Set_Parameters ("/pilot", Values, Asked)` gives a
component parameters in one request (`Values` is a `Crom.Parameters.Value_Maps.Map`, by
name), judged by it as when given any other way.

## Exceptions

`Argument_Error`, `Name_Error`, `Domain_Error`, `Type_Error`, `Type_Mismatch_Error`,
`Too_Large_Error`, `Message_Error` (a message that cannot be encoded or decoded),
`Shm_Error`, `Closed_Error` (not in the seal), `Activity_Error` (a port used outside its
activity), `Mode_Error`, `Unanswered_Error` (no answer in time), `Would_Block_Error` (a wait
inside a step), `Transform_Error`, `IO_Error` and `Internal_Error`, all declared in `Crom`. An exception raised
inside a `Drain` procedure reaches the caller of `Drain` after the remaining values have
been delivered.

## Tasks and lifetime

An object is used by one task at a time; different objects (even of the same topic) may be
used from different tasks. Components, inputs and outputs release what they hold when they
go out of scope, or earlier with `Close`. Inputs and outputs keep working after their
component is closed.

The library is compiled with run-time checks and assertions on, and does not need an
executable stack.

## `Crom.Rate`

`Crom.Start (Rate, 100.0)` (hertz) or `Crom.Start_Every (Rate, 0.01)` (a period).
`Crom.Sleep (Rate)` waits until the next tick without drift; `Crom.Missed (Rate)` counts the
ticks it could not keep, and `Crom.Period (Rate)` is its period.

`Crom.Throttle` lets something through at most once per period (`Start (T, 2.0)`, then
`if Allow (T) then ...`): for a message a step would otherwise repeat in every cycle.

## Who did what

Every change a program asks of a running system (rewiring, transitions, parameters, modes,
the clock, faults) is written where it is asked and where it is made, with the process
that asked: [`crom audit`](cli.md#crom-audit) shows it. A program that acts for somebody
says who with `CROM_ACTOR=crom-web:alice` in its environment.
