--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  CROM for Ada: components that read and write topics.
--
--     Node : Crom.Component;
--     package Strings is new Crom.Topics
--       (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
--        Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);
--     Chatter : Strings.Output;
--     ...
--     Crom.Create (Node, "talker");
--     Strings.Connect (Chatter, Node, "/chatter");
--     Strings.Set (Chatter, Message);
--
--  Message types are generated from the ROS 2 definitions with `crom generate ada`.
--  Every failure is one of the exceptions below, with a text that explains it. An
--  object is used by one task at a time; different objects may be used from different
--  tasks.

with Ada.Exceptions;
with Ada.Finalization;
with Ada.Strings.Unbounded;
with Interfaces;
with System;

package Crom is

   --  A value that makes no sense where it was given.
   Argument_Error : exception;
   --  A node, namespace or topic name breaks the ROS naming rules.
   Name_Error : exception;
   --  Bad ROS_DOMAIN_ID or CROM_SHM_DIR, or a domain directory that is not ours.
   Domain_Error : exception;
   --  The message type is not installed or its definition is invalid.
   Type_Error : exception;
   --  The topic exists with another type.
   Type_Mismatch_Error : exception;
   --  The message does not fit in the buffers of the topic.
   Too_Large_Error : exception;
   --  The message could not be encoded or decoded.
   Message_Error : exception;
   --  Shared memory failure (for example, no reader place left).
   Shm_Error : exception;
   --  The system is sealed (crom seal) and this is not in the seal.
   Closed_Error : exception;
   --  A port used outside the activity it belongs to.
   Activity_Error : exception;
   --  The modes of the system: none, no such mode, nobody to take a change (D-105).
   Mode_Error : exception;
   --  A guarded state left half updated by code that did not finish (D-168): recover it.
   Poisoned_Error : exception;
   --  No answer in time: nobody serves, or the server did not answer.
   Unanswered_Error : exception;
   --  Answers of a client overwritten before it took them: it asked more than its server
   --  keeps for it without looking (D-171).
   Lost_Error : exception;
   --  A call that would wait, where nothing may wait (inside a step).
   Would_Block_Error : exception;
   --  A transform that is not known (where it must be).
   Transform_Error : exception;
   --  File system failure.
   IO_Error : exception;
   --  A defect inside CROM was contained.
   Internal_Error : exception;

   --  Settings of one connection. Default_Options has the values described on the fields.
   type Options is record
      --  Largest message in bytes. Zero (the default): what its type says if it has a
      --  largest size, and otherwise a small start that grows when a message does not
      --  fit. Declared, it is where an elastic topic starts, and all there is in a fixed one.
      Capacity : Natural := 0;
      --  Maximum simultaneous readers per writer. Defaults to 64.
      Max_Readers : Natural := 64;
      --  History depth announced on the ROS graph. Defaults to 10.
      Depth : Natural := 10;
      --  Reliable (default) or best effort, as announced on the ROS graph.
      Reliable : Boolean := True;
      --  Transient local or volatile (default), as announced on the ROS graph.
      Transient_Local : Boolean := False;
      --  For an output: how many of its last messages are kept besides the latest one,
      --  so that a reader that drains the topic misses none. Zero, the default, keeps only the latest.
      History : Natural := 0;
      --  Never leaves this machine: an output is not sent outside, an input is not fed
      --  from outside, even when a node outside publishes the topic. Defaults to False.
      Local : Boolean := False;
      --  How many readers reading at once the writer never waits for. Zero (the
      --  default): a few to start with, more if they are needed; in a fixed topic, eight.
      Wait_Free_Readers : Natural := 0;
      --  The memory of a written topic is reserved whole from the start and never made
      --  again: what does not fit is an error. Defaults to False, allowing growth.
      Fixed : Boolean := False;
      --  Its messages are checked: an output adds a check to each one, an input refuses
      --  what does not match (damaged, of another topic, without a check) as if it had not
      --  come. Every writer of the topic must add it: declare it where it is written too.
      --  Defaults to False.
      Integrity : Boolean := False;
      --  For an output: how long each message is good for after publication, in seconds. Older,
      --  the readers of CROM take it as none: Get gives nothing, and a cycle that reads it
      --  is held, as with a stale input. Zero (the default): for ever.
      Valid_For : Duration := 0.0;
      --  For an input of a real-time cycle: it reads only writers that help it, every read in
      --  a counted number of steps. A writer that gives no help (an elastic one) is then
      --  refused when the cycle starts. False (the default): such a writer is read in a
      --  bounded number of tries, and a read overtaken at every try is busy (Busy, D-177).
      Wait_Free : Boolean := False;
   end record;

   --  Connection options with their default values.
   Default_Options : constant Options := (others => <>);

   --  An instant of the clock of the domain (D-92): nanoseconds since the Unix epoch, on the
   --  clock of the system, of a simulator or of a recording. What Now says. A span between
   --  two is a Time_Span, with a sign, as in Ada.Real_Time. Their arithmetic saturates
   --  instead of overflowing; the rules are the library's (crom_ns_*), the same in every
   --  language.
   type Time is private;
   --  A signed span of time with nanosecond precision.
   type Time_Span is private;

   --  Where a value comes from.
   type Sample_Info is record
      --  Sequence number given by its writer, starting at 1. Each writer counts on its own.
      Seq : Interfaces.Unsigned_64 := 0;
      --  Source timestamp, on the clock of the domain.
      Stamp : Time;
      --  Which writer of the topic it comes from, among those the input has seen.
      Writer : Interfaces.Unsigned_64 := 0;
      --  How many messages of the same writer were lost just before this one: overwritten in
      --  its history before the input read them (D-171). Only a drain says it.
      Lost : Interfaces.Unsigned_64 := 0;
   end record;

   --  A component. It appears on the ROS graph as a node with its name.
   type Component is tagged limited private;

   --  Creates the component in the domain given by the environment
   --  (ROS_DOMAIN_ID, CROM_SHM_DIR).
   procedure Create (C : in out Component; Name : String; Namespace : String := "/");

   --  Creates the component in domain Domain_Id, with its shared memory in Shm_Dir
   --  (empty for the default directory of the domain).
   procedure Create_In
     (C         : in out Component;
      Name      : String;
      Namespace : String;
      Domain_Id : Natural;
      Shm_Dir   : String := "");

   --  Releases it now. Its inputs and outputs keep working. Closing twice is harmless.
   procedure Close (C : in out Component);

   --  Whether the component currently has an open handle.
   function Is_Open (C : Component) return Boolean;

   --  Its name and namespace, as they are once the arguments of the program are applied
   --  (`--ros-args -r __node:=...`); "" for one not created.
   function Name (C : Component) return String;
   --  The component namespace after remapping, or an empty string if no component is open.
   function Namespace (C : Component) return String;

   --  Messages for people: on the standard error of the program, in the format of ROS 2,
   --  and on /rosout. Logging does not fail for lack of /rosout.
   type Log_Level is (Debug, Info, Warn, Error, Fatal);

   --  Logs Message at Level: on the standard error, in the format of ROS 2, and on /rosout.
   --  In a step it never waits and the core allocates nothing: the line goes into the queue
   --  of the console, which a thread of CROM writes (D-186). In a step, say things with it:
   --  never with Ada.Text_IO, which waits for the console.
   procedure Log (C : in out Component; Level : Log_Level; Message : String);
   --  Logs a diagnostic message at Debug severity.
   procedure Log_Debug (C : in out Component; Message : String);
   --  Logs an informational message.
   procedure Log_Info (C : in out Component; Message : String);
   --  Logs a warning.
   procedure Log_Warn (C : in out Component; Message : String);
   --  Logs an error.
   procedure Log_Error (C : in out Component; Message : String);
   --  Logs a message at Fatal severity.
   procedure Log_Fatal (C : in out Component; Message : String);

   --  Leaves out the messages less serious than Level (by default Info, or what the
   --  environment variable CROM_LOG_LEVEL says).
   procedure Set_Log_Level (C : in out Component; Level : Log_Level);

   --  The same as the component of the process (D-124), for a program without a component of
   --  its own: a step of an activity of the process, a callback, the main procedure. On the
   --  standard error and in the black box (not on /rosout: the component of the process is
   --  out of the graph of ROS 2); in a step it never waits and allocates nothing (D-186).
   procedure Log (Level : Log_Level; Message : String);
   --  Logs a diagnostic message of the process.
   procedure Log_Debug (Message : String);
   --  Logs an informational message of the process.
   procedure Log_Info (Message : String);
   --  Logs a warning of the process.
   procedure Log_Warn (Message : String);
   --  Logs an error of the process.
   procedure Log_Error (Message : String);
   --  Logs a message of the process at Fatal severity.
   procedure Log_Fatal (Message : String);
   --  Leaves out the messages of the process less serious than Level.
   procedure Set_Log_Level (Level : Log_Level);

   ----------------
   -- Life cycle --

   --  Where a component is in its life: the states of a ROS 2 managed node.
   type Lifecycle_State is (Unconfigured, Inactive, Active, Finalized);

   --  What its main cycles last made of it (or those of the component it follows).
   function State (C : Component) return Lifecycle_State;

   --  How many times the system reached another mode (D-121): to see, outside a cycle,
   --  whether it moved since an earlier look. A step asks Mode_Changed.
   function Mode_Epoch (C : Component) return Interfaces.Unsigned_32;

   --  The changes of state.
   --  Error is the error processing of ROS 2, after a fault (see Miss): accepted, the
   --  component is unconfigured; refused, finalized. It is never asked for with Make.
   type Transition is (Configure, Cleanup, Activate, Deactivate, Shutdown, Error);

   --  The words of the core for a state ("unconfigured", "inactive", "active", "finalized")
   --  and for a transition ("configure", "cleanup", "activate", "deactivate", "shutdown",
   --  "error").
   function To_String (S : Lifecycle_State) return String;
   --  Returns the CROM name of the lifecycle transition.
   function To_String (T : Transition) return String;

   --  Makes the life cycle of Leader the life cycle of C too: several components of one
   --  process that are configured, activated and shut down as one. Every cycle of C then
   --  follows where the main cycles of Leader take it. Before C has any cycle.
   procedure Follow (C : in out Component; Leader : Component'Class);

   --  Code of a component for the transitions of its group: whether it accepts each one.
   --  An exception is a failure, not a refusal: the transition is not made, the error
   --  processing of ROS 2 follows (Error: accepted, unconfigured; otherwise
   --  finalized, made anew) and the run that drives it ends with that error
   --  (Make_Transition raises it).
   type Transition_Handler is abstract tagged limited null record;

   --  Decides whether to accept the requested lifecycle transition.
   function On_Transition (H : in out Transition_Handler; T : Transition) return Boolean is abstract;

   --  Like Follow, with Handler as the code of C for the transitions of the group.
   --  Going up (configure, activate) the leader makes it first and then its followers,
   --  in the order they followed; if one refuses, those that made it are taken back
   --  (cleanup, deactivate) in reverse order and nobody changes state. Going down
   --  (deactivate, cleanup, shutdown) the group stops starting steps and waits for those
   --  in progress, in every task; then the followers make it in reverse order and the
   --  leader last, and the group goes down whoever refuses. The code runs in the task
   --  that makes the transition, never during a step of the group. Handler must live as
   --  long as C. Before the leader makes any transition.
   procedure Follow_With
     (C : in out Component; Leader : Component'Class; Handler : not null access Transition_Handler'Class);

   --  (D-161) The state a run of its activities starts C in: Active unless said. One that
   --  starts Unconfigured or Inactive waits to be taken further (`crom lifecycle set`) and
   --  offers the services of a ROS 2 managed node.
   procedure Start_In (C : in out Component; State : Lifecycle_State);

   --  (D-161) Handler as the code of C for its transitions in a run of its activities
   --  (Crom.Activities.Run): whether it accepts each, called in the task that calls Run
   --  with no step of C in progress. An exception is a failure: the run ends with it.
   --  Handler must live as long as C; null: they are simply made.
   procedure Set_On_Transition (C : in out Component; Handler : access Transition_Handler'Class);

   --  Makes a transition by hand, with the code of C (its own, Set_On_Transition, which the
   --  core uses; or Handler) and that of its followers, as its main cycles would: before a
   --  run (which then goes on from where they left it), for programs without cycles, and
   --  for tests. Whether it was made: not if it does not start from the state the group is
   --  in, nor if it is refused going up. What its own code raises is raised here.
   --  Argument_Error if C follows another component, or while a run drives its group (but
   --  inside When_Quiet and In_Quiet).
   function Make_Transition (C : in out Component; T : Transition) return Boolean;

   --  Makes a lifecycle transition manually, invoking Handler for this component.
   function Make_Transition
     (C : in out Component; T : Transition; Handler : not null access Transition_Handler'Class) return Boolean;

   --  Work to do with no step in progress: see When_Quiet.
   type Quiet_Work is abstract tagged limited private;

   --  Runs the queued work when the component and its group are outside all steps.
   procedure Do_Work (W : in out Quiet_Work) is abstract;

   --  Leaves Work to be done between cycles, with no step in progress in any cycle of C or of
   --  its group (D-147). Never waits: it can be asked in a step. The task that drives the
   --  life cycle does it a moment later, in the order it was asked. Inside, Make_Transition
   --  makes the transitions of the group and parameters can be set: a program configures
   --  itself again without ending its run. What is asked from outside meanwhile waits for it.
   --  An exception of Do_Work ends the run (Argument_Error says it); what is left when the run
   --  ends is not done. Work must live until it is done or the run ends.
   procedure When_Quiet (C : in out Component; Work : not null access Quiet_Work'Class);

   --  Does Work as When_Quiet does and waits for it (D-180): what Do_Work leaves in Work is
   --  the answer, and what it raises is raised here. It is code of the transitions of C: it
   --  uses every guarded state the activities of C use, active or inactive. While no run
   --  drives the group it runs at once in this task, and so it does in code for the
   --  transitions of the group, which holds it. Closed_Error if the run ends before it ran;
   --  Unanswered_Error if it did not start within Timeout (then it never runs; begun, it is
   --  waited for to its end); Activity_Error from a step of the group; Would_Block_Error from
   --  another step or from the task that does the work of the group, busy elsewhere (it could
   --  never start): there use When_Quiet.
   procedure In_Quiet (C : in out Component; Work : in out Quiet_Work'Class; Timeout : Duration);

   ------------
   -- Cycles --
   ------------

   --  Anything a run of activities and loops can be given as its own (D-87): the inputs
   --  and outputs of topics, and the ends of shared values and mailboxes (Crom.Topics).
   type Any_Port is abstract tagged limited private;

   --  Any input, whatever its message type: every Crom.Topics.Input is one.
   type Any_Input is abstract new Any_Port with private;

   --  The freshness contract of an input: a cycle only runs its step if the input has a
   --  value at most Max_Age old by its source timestamp. By default there is none.
   procedure Set_Max_Age (I : in out Any_Input'Class; Max_Age : Duration);
   --  Removes the input's maximum age constraint.
   procedure Clear_Max_Age (I : in out Any_Input'Class);
   --  The contract, as the core keeps it (D-166): Has is False when there is none.
   procedure Max_Age (I : Any_Input'Class; Value : out Duration; Has : out Boolean);

   --  How many messages of its topic the input refused: a check that did not match, a damaged
   --  header, or bytes that could not be decoded (D-166). They were as if they had not come.
   function Refused (I : Any_Input'Class) return Interfaces.Unsigned_64;
   --  How many values it accepted stamped ahead of the clock of the domain (D-166): kept,
   --  never fresh, and holding a cycle whose input asks for freshness.
   function Invalid_Times (I : Any_Input'Class) return Interfaces.Unsigned_64;
   --  How many messages of its topic were lost: overwritten in their writer's history before
   --  a drain read them (D-171). A drain says them too, in the Lost of the Sample_Info of the
   --  next message of the same writer.
   function Lost (I : Any_Input'Class) return Interfaces.Unsigned_64;
   --  How many of its reads in a real-time cycle found nothing because a writer that gives it
   --  no help (an elastic one) overtook every try (D-177): the input kept what it held, and
   --  the cycle judged freshness as for a sample that did not come.
   function Busy (I : Any_Input'Class) return Interfaces.Unsigned_64;

   --  The inputs whose picture a cycle takes: at most 64.
   type Input_Set is limited private;

   --  Adds an input to the set. The input must outlive the set.
   procedure Watch (Set : in out Input_Set; I : in out Any_Input'Class);

   --  Whether the cycles of a component run under real-time scheduling.
   type Realtime_Mode is
     (Off,           --  ordinary scheduling
      If_Permitted,  --  real time if the system allows it; the report tells
      Required);     --  real time, or Run raises IO_Error and nothing runs

   --  What the cycles do when they keep missing their deadline, or an input keeps being
   --  stale.
   type Miss is
     (Warn,        --  say it, at most every ten seconds, and go on
      Deactivate,  --  go to inactive: the step does not run until something activates it
      Fault,       --  the error processing of ROS 2 (Transition Error)
      Stop);       --  end the run (By_Deadline_Missed, By_Stale)

   --  What a step that does not end makes the process do.
   type Stuck_Mode is
     (Stuck_Warn,  --  say it, once, with the cause in `crom ps`
      Stuck_Exit); --  say it and end the process with code 70 (systemd starts it again)

   --  Whether a component offers the services of a ROS 2 managed node (D-157).
   type Lifecycle_Services_Mode is
     (Services_By_Rule,      --  when it has code for its transitions or does not start active
      Services_Offered,      --  always
      Services_Not_Offered); --  never: `crom lifecycle` still drives it

   --  When the step of a component runs.
   type Schedule is record
      --  Time between two cycles: more than zero, at most a day. Zero only Without_Clock.
      Period : Duration;
      --  How long a cycle may take, from the moment it had to start, before it counts as
      --  late. Zero: the period.
      Deadline : Duration := 0.0;
      --  Stop after this many cycles, counting the ones that were held. Zero: no limit.
      Max_Cycles : Natural := 0;
      --  Whether SIGINT and SIGTERM end the run in order instead of killing the program.
      Handle_Signals : Boolean := True;
      --  In real time the step is not delayed by the ordinary programs of the machine and
      --  the memory of the program stays in RAM. The priority follows from the deadline,
      --  the shorter the higher. The system has to allow it (`ulimit -r`, `ulimit -l`).
      Realtime : Realtime_Mode := Off;
      --  The processor the cycles are tied to, with or without real time; negative for any.
      Cpu : Integer := -1;
      --  What to do when the deadline is missed Miss_After times in the last Miss_Within
      --  cycles (at most 64). Only on the clock of the system.
      On_Miss     : Miss := Warn;
      Miss_After  : Positive := 1;
      Miss_Within : Positive := 1;
      --  What to do when an input is stale Stale_After cycles in a row. Zero: nothing more
      --  than holding the cycles.
      On_Stale    : Miss := Warn;
      Stale_After : Natural := 0;
      --  How long the step takes at most (its budget): what crom check counts on to say
      --  whether the cycles of a machine fit in it; a step that takes longer is counted
      --  and said. Zero: not said. At most the deadline.
      Budget : Duration := 0.0;
      --  How long a step may go on before it is said stuck (its deadline is looked at when it
      --  ends: one that never does would say nothing), and what then. Zero: ten times the
      --  deadline, at least a second.
      Stuck_After : Duration := 0.0;
      On_Stuck    : Stuck_Mode := Stuck_Warn;
      --  What to do when the daemon of the domain (cromd) is gone Daemon_Lost_After, once it
      --  was seen: the modes, the restarts and the network go with it. Warn (the default) says
      --  it once, and once more when it is back; Stop ends with By_Daemon_Lost. Zero: 3 s.
      On_Daemon_Lost    : Miss := Warn;
      Daemon_Lost_After : Duration := 0.0;
      --  What to do when a real-time step allocates, where the program watches it
      --  (crom_watch_allocations in CMake): Warn (the default) counts it in the report and
      --  says it; Stop ends with By_Allocated.
      On_Alloc : Miss := Warn;
      --  Whether it offers the services of a ROS 2 managed node (`ros2 lifecycle`).
      Lifecycle_Services : Lifecycle_Services_Mode := Services_By_Rule;
      --  (D-161, activities) It also runs as soon as one of its own inputs has new data, or a
      --  server among its own ports is asked; Without_Clock: only then, or when one of the
      --  triggers it is on is raised (Period is not used).
      On_New_Data   : Boolean := False;
      On_Request    : Boolean := False;
      Without_Clock : Boolean := False;
      --  (D-161, activities) The least time between two runs for data, requests or
      --  triggers. Zero: none said.
      At_Most : Duration := 0.0;
      --  (D-161, activities) It runs in the task that calls Run, not in one CROM makes: at
      --  most one activity of a run says so.
      In_Calling_Thread : Boolean := False;
      --  (D-179) The real-time priority of its task, from 1 to 90, with Realtime, used as
      --  given and carried by its contract. Zero: the one its deadline gives.
      Priority : Natural := 0;
      --  (D-179) Where its cycles fall in their period: this long after the instants every
      --  periodic activity of the run shares (its start, and a period after each), less than
      --  the period. Activities of the same rate without one run together; with one, staggered.
      Offset : Duration := 0.0;
   end record;

   --  A schedule of Rate cycles per second: a positive number.
   function Hz (Rate : Long_Float) return Schedule;

   --  A schedule of one cycle every Period: more than zero, at most a day (Argument_Error
   --  from the core otherwise).
   function Every (Period : Duration) return Schedule;

   --  S with At_Most set from a rate of runs per second, checked by the core as Hz is.
   function At_Most_Hz (S : Schedule; Rate : Long_Float) return Schedule;

   --  (D-161) Schedules without a clock, for an activity: it runs as soon as one of its own
   --  inputs has new data, a server among its ports is asked, or one of the triggers it is
   --  on is raised.
   function On_New_Data return Schedule;
   --  Schedules a step on an incoming request to a server owned by the activity.
   function On_Request return Schedule;
   --  Schedules a step when one of the activity's triggers fires.
   function On_Trigger return Schedule;

   ----------
   -- Time --
   ----------

   --  Time and Time_Span: declared with Sample_Info, above.

   --  Constructs an instant from nanoseconds since the Unix epoch.
   function To_Time (Nanoseconds : Interfaces.Integer_64) return Time;
   --  Returns nanoseconds since the Unix epoch.
   function Nanoseconds (T : Time) return Interfaces.Integer_64;
   --  Returns seconds since the Unix epoch.
   function Seconds (T : Time) return Long_Float;

   --  Constructs a time span from signed nanoseconds.
   function To_Time_Span (Nanoseconds : Interfaces.Integer_64) return Time_Span;
   --  From Ada's Duration, to the nanosecond.
   function To_Time_Span (D : Duration) return Time_Span;
   --  From seconds, rounded to the nanosecond; NaN is Argument_Error.
   function Seconds_Span (Seconds : Long_Float) return Time_Span;
   --  Returns the signed number of nanoseconds in the span.
   function Nanoseconds (S : Time_Span) return Interfaces.Integer_64;
   --  Returns the span in seconds.
   function Seconds (S : Time_Span) return Long_Float;
   --  Returns signed milliseconds, including the fractional part.
   --  @param S Duration to convert.
   function Milliseconds (S : Time_Span) return Long_Float;
   --  As Ada's Duration, saturated at its limits.
   function To_Duration (S : Time_Span) return Duration;

   --  Adds a span to an instant, saturating at representable limits.
   function "+" (T : Time; S : Time_Span) return Time;
   --  Subtracts a span from an instant, saturating at representable limits.
   function "-" (T : Time; S : Time_Span) return Time;
   --  Returns the signed time between two instants with saturation.
   function "-" (A, B : Time) return Time_Span;
   --  Adds two spans with saturation.
   function "+" (A, B : Time_Span) return Time_Span;
   --  Subtracts two spans with saturation.
   function "-" (A, B : Time_Span) return Time_Span;
   --  Negates the span with saturation.
   function "-" (S : Time_Span) return Time_Span;
   --  Times a factor, rounded to the nanosecond; NaN is Argument_Error.
   function "*" (S : Time_Span; Factor : Long_Float) return Time_Span;
   --  Whether the first instant is earlier than the second.
   function "<" (A, B : Time) return Boolean;
   --  Whether the first instant is earlier than or equal to the second.
   function "<=" (A, B : Time) return Boolean;
   --  Whether the first instant is later than the second.
   function ">" (A, B : Time) return Boolean;
   --  Whether the first instant is later than or equal to the second.
   function ">=" (A, B : Time) return Boolean;
   --  Whether the first span is shorter in signed nanoseconds than the second.
   function "<" (A, B : Time_Span) return Boolean;
   --  Whether the first span is less than or equal to the second.
   function "<=" (A, B : Time_Span) return Boolean;
   --  Whether the first span is greater than the second.
   function ">" (A, B : Time_Span) return Boolean;
   --  Whether the first span is greater than or equal to the second.
   function ">=" (A, B : Time_Span) return Boolean;

   --  As builtin_interfaces/msg/Time and Duration have them: the seconds and the
   --  nanoseconds within the second, never negative.
   procedure Split (T : Time; Sec : out Interfaces.Integer_32; Nanosec : out Interfaces.Unsigned_32);
   --  Splits a span into signed seconds and the nonnegative nanoseconds within that second.
   procedure Split (S : Time_Span; Sec : out Interfaces.Integer_32; Nanosec : out Interfaces.Unsigned_32);
   --  Forms an instant from seconds and nanoseconds since the Unix epoch.
   function To_Time (Sec : Interfaces.Integer_32; Nanosec : Interfaces.Unsigned_32) return Time;
   --  Forms a signed span from seconds and the nanoseconds within the second.
   function To_Time_Span (Sec : Interfaces.Integer_32; Nanosec : Interfaces.Unsigned_32) return Time_Span;

   --  What a step knows about its cycle.
   type Cycle is tagged limited private;

   --  Number of the cycle, starting at 1. Cycles that were held count.
   function Number (C : Cycle) return Interfaces.Unsigned_64;

   --  How long after its scheduled time the cycle started.
   function Late (C : Cycle) return Duration;

   --  The time of the cycle, on the clock of the domain: the same for the whole step.
   function Now (C : Cycle) return Time;

   --  What time it is on the clock of the domain (the system's, a simulator's or a
   --  recording's), for a program without a component (D-124). Inside a step, Now (C).
   function Now return Time;

   --  Whether the time of the domain started again since the step before (another
   --  source, or a jump back): what the step keeps with stamps of the time before is
   --  forgotten here.
   function Time_Reset (C : Cycle) return Boolean;

   --  Whether the system reached another mode since the step before (D-121): what the step
   --  computed for the mode before (a plan, a window of measures) is of another mode.
   function Mode_Changed (C : Cycle) return Boolean;

   --  How many cycles ended after their deadline since the run started, before this one: of
   --  the sequence, for the step of one of its components.
   function Deadline_Misses (C : Cycle) return Interfaces.Unsigned_64;

   --  How many cycles never started because the ones before took too long, since the run
   --  started: of the sequence, for the step of one of its components.
   function Skipped (C : Cycle) return Interfaces.Unsigned_64;

   --  Makes this cycle the last one.
   procedure Stop (C : in out Cycle);

   --  A stretch of a step with a name, in the execution trace of the component. It lasts
   --  from Start to Finish, or to the end of the scope where the Span is declared:
   --
   --     declare
   --        Planning : Crom.Span;
   --     begin
   --        Crom.Start (Planning, Cycle, "plan");
   --        ...
   --     end;
   --
   --  `crom trace` shows these stretches next to the steps themselves, which are traced
   --  without asking.
   type Span is tagged limited private;

   --  Starts a named trace span within the current step.
   procedure Start (S : in out Span; C : Cycle'Class; Name : String);
   --  Finishes the active span and records it in the execution trace.
   procedure Finish (S : in out Span);

   --  The reason a managed execution stopped.
   type Stop_Reason is
     (By_Step,        --  the step called Stop
      By_Shutdown,    --  SIGINT, SIGTERM or Request_Shutdown (see Why)
      By_Max_Cycles,  --  the cycles of the schedule were done
      By_Finalized,   --  the component (its group) was shut down
      By_Deadline_Missed,  --  On_Miss is Stop, and the deadline was missed that often
      By_Stale,            --  On_Stale is Stop, and an input was stale that long
      By_Together,         --  another activity of the same run ended
      By_Daemon_Lost,      --  On_Daemon_Lost is Stop, and the daemon was gone that long
      By_Allocated);       --  On_Alloc is Stop, and a real-time step allocated

   --  What happened during a run.
   type Run_Report is record
      --  (D-179) What ran: an activity, `/namespace/component:activity`; the schedule of a
      --  component, its name; a sequence, `/component:sequence`.
      Name : Ada.Strings.Unbounded.Unbounded_String;
      Reason : Stop_Reason := By_Step;
      --  Cycles in which the step ran.
      Steps : Interfaces.Unsigned_64 := 0;
      --  Cycles in which it did not because a contract broke: an input's freshness, a
      --  mandatory input missing (D-182). A fault, never a cycle given to the life cycle.
      Held : Interfaces.Unsigned_64 := 0;
      --  Cycles that finished after their deadline.
      Deadline_Misses : Interfaces.Unsigned_64 := 0;
      --  Scheduled cycles that never started because the previous ones took too long.
      Skipped : Interfaces.Unsigned_64 := 0;
      --  Longest step.
      Max_Step : Duration := 0.0;
      --  Longest delay between the scheduled start of a cycle and its real start.
      Max_Late : Duration := 0.0;
      --  The real-time priority the cycles ran with; zero under ordinary scheduling.
      Realtime_Priority : Natural := 0;
      --  Steps that took longer than the budget.
      Budget_Overruns : Interfaces.Unsigned_64 := 0;
      --  Allocations inside real-time steps, where the program watches them.
      Allocations : Interfaces.Unsigned_64 := 0;
      --  Cycles in which it did not because they were given to the life cycle: a transition,
      --  a change of parameters or work in quiet under way (D-182). Normal, not Held.
      Withheld : Interfaces.Unsigned_64 := 0;
   end record;

   --  Runs Step, the step of component Node, at the rate of the schedule until it is told
   --  to stop.
   --
   --  Each cycle works on a picture of the inputs: what each of them held when the cycle
   --  began is what Get gives during the whole step, whatever is published meanwhile. The
   --  first cycle starts at once and the next ones at fixed instants, without drift. An
   --  input with a freshness contract must have a value that is recent enough, or the
   --  step does not run in that cycle: the cycle is held, and counted.
   --
   --  The run ends when the step calls Stop, on SIGINT or SIGTERM (the cycle in progress
   --  finishes first), after Max_Cycles, or when the step raises: the exception leaves
   --  Run once the inputs follow their topics again.
   --  While it runs, `crom ps` shows what the cycles of the component are doing.
   --  With S.On_New_Data (or Without_Clock) the step wakes on Inputs as an activity of one
   --  step with the name of Node, run here (D-161); On_Request and In_Calling_Thread are of an
   --  activity (Crom.Activities.Set_Schedule): Argument_Error.
   generic
      with procedure Step (C : in out Cycle);
   --  Runs the component with the supplied schedule and input set and returns its run report.
   procedure Run (Node : in out Component'Class; S : Schedule; Inputs : Input_Set; Report : out Run_Report);

   --  The same, for a step that reads no inputs.
   generic
      with procedure Step (C : in out Cycle);
   --  Runs the component on the calling task at the supplied schedule.
   procedure Run_Alone (Node : in out Component'Class; S : Schedule; Report : out Run_Report);

   --  Starting and stopping a program, as in ROS 2 (D-129):
   --
   --     Crom.Init;
   --     while Crom.Ok loop
   --        ...
   --     end loop;
   --
   --  Init takes SIGINT and SIGTERM: the first asks for an orderly stop, a second ends the
   --  program at once. Optional (Ok takes them on its first call) and may be called again.
   --  An exception nobody handles already ends an Ada program with its message and 1.
   procedure Init;

   --  Whether to go on: no stop was asked (Ctrl-C, SIGTERM, Request_Shutdown).
   function Ok return Boolean;

   --  How long a call to a service waits when no time is given, in every language (5 s).
   function Service_Timeout return Duration;

   --  How long an ask of an action waits when no time is given, in every language (60 s).
   function Action_Timeout return Duration;

   --  Asks the program to stop, saying why: Ok turns False and every wait of CROM wakes.
   --  (Named so because Shutdown is already a Transition.)
   procedure Request_Shutdown (Reason : String := "");

   --  The source of the request to shut the process down.
   type Why_Kind is
     (Not_Stopped,  --  nothing asked
      By_Signal,    --  SIGINT (Ctrl-C) or SIGTERM: Signal says which
      By_Request);  --  Request_Shutdown: Text is what it said

   --  What stopped the program: the first cause, kept.
   type Stop_Why is record
      Kind   : Why_Kind := Not_Stopped;
      Signal : Integer := 0;
      Text   : Ada.Strings.Unbounded.Unbounded_String;  --  ready to print
   end record;

   --  Returns the first shutdown cause, or the empty cause if none was recorded.
   function Why return Stop_Why;

   --  Forgets a stop and its cause: for tests, and a program that handled it and goes on.
   procedure Clear_Shutdown;

   --  Keeps a period without drift: Sleep waits until the next tick, not "what is left".
   --  It is the library's (crom_rate_*): this only adapts it.
   type Rate is tagged limited private;

   --  Starts a rate from a frequency. An invalid frequency raises Argument_Error.
   --  @param R Rate to initialize or restart.
   --  @param Hz Positive, finite number of cycles per second.
   procedure Start (R : in out Rate; Hz : Long_Float);

   --  Starts a rate from its tick interval. An invalid period raises Argument_Error.
   --  @param R Rate to initialize or restart.
   --  @param Period Positive interval between ticks, in seconds.
   procedure Start_Every (R : in out Rate; Period : Duration);

   --  Returns the interval in seconds, or zero for an unstarted rate.
   --  @param R Rate to inspect.
   function Period (R : Rate) return Duration;

   --  Sleeps until the next tick or shutdown. When behind schedule, counts missed ticks
   --  and sets the next tick one period from now. An unstarted rate raises Argument_Error.
   --  @param R Started rate whose schedule and missed-tick count are updated.
   procedure Sleep (R : in out Rate);

   --  Returns the total missed ticks since the last start, capped at Natural'Last.
   --  An unstarted rate returns zero.
   --  @param R Rate to inspect.
   function Missed (R : Rate) return Natural;

   --  Lets something through at most once per period: a message that a loop would otherwise
   --  repeat in every cycle. The first time goes through; real time, from any task.
   type Throttle is tagged limited private;

   --  A throttle of that period: more than zero.
   procedure Start (T : in out Throttle; Period : Duration);

   --  Whether a period went by since the last time it said yes.
   function Allow (T : Throttle) return Boolean;

   --  The layout of the structs this binding gives the C library, as `crom.h` names them:
   --  `name size align` and `name.field offset size`, one per line. A test compares it with
   --  the layout of the header kept under its version (D-118).
   function ABI_Layout return String;

private

   type Time is record
      Ns : Interfaces.Integer_64 := 0;
   end record;

   type Time_Span is record
      Ns : Interfaces.Integer_64 := 0;
   end record;

   --  Code for the transitions, as the library calls it: the handler, and the component
   --  that says what went wrong in it.
   type Handler_Access is access all Transition_Handler'Class;

   type Transition_Code is record
      Handler : Handler_Access;
      Owner   : System.Address := System.Null_Address;
   end record;

   type Quiet_Access is access all Quiet_Work'Class;

   --  What the library calls back: the work itself, kept in it so that asking allocates nothing.
   type Quiet_Code is record
      Work : Quiet_Access;
   end record;

   type Quiet_Work is abstract tagged limited record
      Code : aliased Quiet_Code;
   end record;

   type Component is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      --  Its code for the transitions of its group: outlives its place in the group.
      Code   : aliased Transition_Code;
      --  Its code for the transitions of a run of its activities (D-161).
      Run_Code : aliased Transition_Code;
      --  The state it said to start in (Start_In, as crom_state_t); 0: active.
      Start    : Interfaces.Integer_32 := 0;
   end record;

   overriding procedure Finalize (C : in out Component);

   type Rate is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;
   overriding procedure Finalize (R : in out Rate);

   type Throttle is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;
   overriding procedure Finalize (T : in out Throttle);

   --  Whether an object still exists, for what names it by reference (D-179): an activity or a
   --  sequence finds its ports and triggers when the run starts, and says so if one is gone.
   type Anchor_Cell;
   type Anchor_Access is access Anchor_Cell;

   --  A component of the object named: its finalization, whatever the object's own does,
   --  tells every Anchor_Ref.
   type Anchor is new Ada.Finalization.Limited_Controlled with record
      Cell : Anchor_Access := null;
   end record;
   overriding procedure Finalize (A : in out Anchor);

   --  What names the object: copied freely, it says whether the object is still there.
   type Anchor_Ref is new Ada.Finalization.Controlled with record
      Cell : Anchor_Access := null;
   end record;
   overriding procedure Adjust (R : in out Anchor_Ref);
   overriding procedure Finalize (R : in out Anchor_Ref);

   --  A reference to the object A is a component of.
   function Held (A : in out Anchor'Class) return Anchor_Ref;
   --  Whether that object was not finalized yet.
   function Alive (R : Anchor_Ref) return Boolean;

   type Any_Port is abstract new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      --  Its kind for the C interface (crom_port_kind_t), set when it is opened.
      Kind   : Interfaces.Integer_32 := 0;
      Life   : Anchor;
   end record;

   type Any_Input is abstract new Any_Port with null record;

   type Input_Access is access all Any_Input'Class;
   type Input_List is array (1 .. 64) of Input_Access;

   type Input_Set is limited record
      Count : Natural := 0;
      Items : Input_List := (others => null);
   end record;

   type Span is new Ada.Finalization.Limited_Controlled with record
      Handle   : System.Address := System.Null_Address;
      In_Step  : Boolean := False;
      Name     : String (1 .. 63) := (others => ' ');
      Length   : Natural := 0;
      Start_Ns : Interfaces.Unsigned_64 := 0;
   end record;

   overriding procedure Finalize (S : in out Span);

   type Cycle is tagged limited record
      Handle : System.Address := System.Null_Address;
      --  A step that the core calls (an activity, a stage of a loop): Handle is its
      --  crom_step_t, not a crom_cycle_t.
      In_Step : Boolean := False;
      Number : Interfaces.Unsigned_64 := 0;
      Now_Ns : Interfaces.Integer_64 := 0;
      Late   : Duration := 0.0;
      Reset  : Boolean := False;
      Moved  : Boolean := False;
      --  Counted by the core for a step it calls; for one of Run, its report says them.
      Misses : Interfaces.Unsigned_64 := 0;
      Lost   : Interfaces.Unsigned_64 := 0;
   end record;

   --  For the children of this package: the handle of a component, and the exception
   --  that corresponds to a failed call of the C interface.
   function Handle_Of (C : Component'Class) return System.Address;

   --  The first exception of code a run calls back (a step of an activity a component keeps,
   --  code for its transitions, D-161), kept for the run that ends with it to raise.
   procedure Keep_Failure (Error : Ada.Exceptions.Exception_Occurrence);
   procedure Take_Failure (Failed : out Boolean; Error : out Ada.Exceptions.Exception_Occurrence);
   --  Tells the core that code for a transition failed with Error (crom_transition_fail).
   procedure Fail_Transition (Error : Ada.Exceptions.Exception_Occurrence);
   procedure Check (Status : Integer);

end Crom;
