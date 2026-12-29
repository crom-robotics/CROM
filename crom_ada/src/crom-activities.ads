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

--  Activities and chains (D-87, D-161): CROM runs the work of a component in tasks of its
--  own and calls the code of the program back for each step.
--
--  An activity is one way a component runs: its schedule, its ports and its step. The
--  component keeps every activity made for it, and Run (Node, Reports) runs them all. A
--  chain (a Sequence: `loop` is a word of Ada) runs steps of several components one after
--  the other in every cycle. Run runs everything until one activity ends, the others with
--  it, while the task that calls it drives the life cycles: no step of a component is in
--  progress while a transition of it is made.
--
--     type Follow is new Crom.Activities.Step_Handler with null record;
--     overriding procedure On_Step (H : in out Follow; C : in out Crom.Cycle);
--     ...
--     Crom.Activities.Own (Ports, Pose);
--     Crom.Activities.Own (Ports, Cmd);
--     Control.Create (Robot, "control", Crom.Hz (100.0), Ports, Follower'Access);
--     Crom.Activities.Run (Robot, Reports);
--
--  The ports given become the activity's own: while the run lasts its outputs are written
--  only from its step (Activity_Error otherwise), and its inputs show during each step what
--  their topics held when its cycle began. The ports, the handlers and the activities and
--  sequences must outlive the run. The steps run in tasks the core makes.

with Ada.Strings.Unbounded;
private with Ada.Containers.Vectors;
private with Ada.Exceptions;
private with Ada.Finalization;

package Crom.Activities is

   --  The ports of an activity or of a component of a sequence: at most 32.
   type Port_Set is limited private;

   --  Gives P to the set. P is named, not taken (D-179): the activity or the sequence made
   --  with the set finds what P is connected to when the run starts, so P may be connected
   --  after it is named. One that is not connected then, or was finalized, is Argument_Error
   --  from the run, naming the port and the activity. P must outlive the run.
   procedure Own (Set : in out Port_Set; P : in out Any_Port'Class);


   --  The code of a step. An exception ends the run, and leaves Run once everything stopped.
   type Step_Handler is abstract tagged limited null record;

   --  Runs the component's step with the current cycle.
   procedure On_Step (H : in out Step_Handler; C : in out Cycle) is abstract;

   --  One way a component runs, in a task CROM makes.
   type Activity is tagged limited private;

   --  What a step raises for others to run (D-144, D-161): those after it in the cycle of a
   --  chain, or the activities of its component that are on it, at once, in their tasks.
   type Trigger is tagged limited private;

   --  Reference to a trigger that must outlive the activity or chain using it.
   type Trigger_Access is access all Trigger'Class;
   --  Triggers raised by an activity or used to wake it.
   type Trigger_List is array (Positive range <>) of Trigger_Access;

   --  An empty list of triggers.
   No_Triggers : constant Trigger_List (1 .. 0) := (others => null);

   --  A rate that is part of the configuration, in cycles per second (D-147).
   type Rate_Source is abstract tagged limited null record;

   --  Returns the requested rate in cycles per second between steps.
   function Hertz (R : in out Rate_Source) return Long_Float is abstract;

   --  The topics of a trigger by data (D-156); a relative name as the component of the first
   --  component that listens resolves it.
   type Topic_List is array (Positive range <>) of Ada.Strings.Unbounded.Unbounded_String;

   --  An empty list of topic names.
   No_Topics : constant Topic_List (1 .. 0) := (others => Ada.Strings.Unbounded.Null_Unbounded_String);

   --  An activity of Node called Name (letters, digits and '_'; `/component:name` in
   --  `crom ps`) with its schedule, its ports and its step; Node keeps it, and Run (Node, ...)
   --  runs it. The schedule's Handle_Signals is not used: Run takes the signals. With
   --  S.On_New_Data it also runs as soon as one of its input Ports has new data, with
   --  S.On_Request as soon as a server among them is asked; Raises: the triggers of Node
   --  its step may raise; On: those that make it run (D-161). Hz_From: its rate, asked each
   --  time Node becomes active, never more often than S (D-147); it must outlive the run.
   --  Data_Of: inputs it does not own whose new data wakes it, followed when they move;
   --  Topics: topics by name whose new data wakes it, without reading them (D-162). A has to
   --  outlive the run.
   procedure Create
     (A       : in out Activity;
      Node    : in out Component'Class;
      Name    : String;
      S       : Schedule;
      Ports   : Port_Set;
      Handler : not null access Step_Handler'Class;
      Raises  : Trigger_List := No_Triggers;
      On      : Trigger_List := No_Triggers;
      Hz_From : access Rate_Source'Class := null;
      Data_Of : access constant Input_Set := null;
      Topics  : Topic_List := No_Topics);

   --  How Node runs when it runs in one way (D-174): the one cycle of Node (`/node` in `crom ps`,
   --  `crom check` and the trace), which drives its life cycle itself, with every option of S
   --  (rates, On_New_Data, On_Request, triggers, deadlines, real time). Run (Node, Report) runs
   --  it in this task; Run with several components runs each with its schedule in a task of
   --  its own. A component that also has activities is refused by the run: its step is then
   --  one more activity. S.Lifecycle_Services says whether Node offers the services of a ROS 2
   --  managed node. Hz_From, Data_Of and Topics as in Create. A has to outlive the run.
   procedure Set_Schedule
     (A       : in out Activity;
      Node    : in out Component'Class;
      S       : Schedule;
      Ports   : Port_Set;
      Handler : not null access Step_Handler'Class;
      Raises  : Trigger_List := No_Triggers;
      On      : Trigger_List := No_Triggers;
      Hz_From : access Rate_Source'Class := null;
      Data_Of : access constant Input_Set := null;
      Topics  : Topic_List := No_Topics);

   --  A trigger of Node called Name (D-161), for its activities: one that names it in Raises
   --  raises it in its step, and those that name it in On wake at once, whatever task they
   --  are in.
   procedure Create (T : in out Trigger; Node : in out Component'Class; Name : String);

   --  An activity of the component of the process (D-124): for a program of ROS 2 that
   --  takes from CROM a schedule, a deadline, reactions, real time and `crom ps` without
   --  making a component. That component is called as the program; ROS 2 sees only its
   --  /rosout (D-189), CROM all of it (`/program:name`). Run it with the Run that takes no Node.
   procedure Create
     (A       : in out Activity;
      Name    : String;
      S       : Schedule;
      Ports   : Port_Set;
      Handler : not null access Step_Handler'Class);

   --  Several components that run one after the other, in a fixed order, in every cycle.
   type Sequence is tagged limited private;

   --  A sequence called Name with the rate, deadline and real time of S.
   procedure Create (Q : in out Sequence; Name : String; S : Schedule);

   --  A trigger of Q called Name, made before the components that name it are added.
   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String);

   --  Raises it, never waiting (`raise` is a word of Ada): only in the step of a component
   --  or an activity made with it in Raises, Argument_Error anywhere else.
   procedure Raise_It (T : Trigger);

   --  A trigger of Q called Name that the core raises when new data comes on Topics (at most
   --  64), made before the components that name it are added (D-156). A component added with
   --  it in On runs as soon as there is data, also between the cycles of the sequence, which
   --  wakes up for it; the components that do not listen wait for the clock, whose instants
   --  stay where they were. No step raises it: Raise_It refuses. For data, At_Most bounds the
   --  runs for data, besides those of its own rate.
   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String; Topics : Topic_List);

   --  The same on what Inputs read (at most 64), not on names (D-162): it follows them when
   --  they move to another topic (Remap, crom remap), and does not own them, so they go on
   --  being read wherever they are. The places of Has_New are those of Inputs.
   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String; Inputs : Input_Set);

   --  Of a trigger on inputs: watches Inputs from now on instead, from any task (D-162). For
   --  inputs made later than the trigger, as a component that makes them when it configures:
   --  given them then, other ones after a new configuration, and none when they go. Its
   --  sequence takes their topics between its cycles. Argument_Error for another trigger.
   procedure Watch (T : in out Trigger; Inputs : Input_Set);

   --  In the step of a component that listens to a trigger by data: whether one of its topics
   --  has data the component has not had since its last run, and whether the topic at Index
   --  of its list (from 1), or called Topic, has. Never waiting; False outside such a step.
   function Fired (T : Trigger) return Boolean;
   --  Whether the indexed topic of this data trigger was marked new for this step.
   function Has_New (T : Trigger; Index : Positive) return Boolean;
   --  Whether the named topic of this data trigger was marked new for this step.
   function Has_New (T : Trigger; Topic : String) return Boolean;

   --  Adds a component at the end, with its ports and its step. Cycle_Name: not its main
   --  cycles but others with that name. Period: a rate of its own (not shorter than the
   --  sequence's; zero for the sequence's). Deadline: zero for the sequence's.
   --  On_Transition: its code for the transitions of its life cycle; null, they are made.
   --  Hz_From: its rate, instead of Period, asked each time the component becomes active,
   --  before its first step; one that cannot be ends the run (Argument_Error says why), and
   --  so does an exception, which Run raises. It must outlive the run.
   --  Raises: the triggers its step may raise. On: those that make it run besides its own
   --  rate, its next cycle by the clock a whole period later. At_Most: with On, the least
   --  time between two of its cycles (zero: none), a trigger that comes sooner waits for the
   --  first cycle that is not; At_Most_From: the most often, in hertz, asked as Hz_From is.
   --  On_New_Data: it also runs as soon as one of its own Ports has new data (D-156);
   --  On_Request: as soon as a server among them is asked (D-161). At most 32 components.
   procedure Add
     (Q             : in out Sequence;
      Node          : in out Component'Class;
      Ports         : Port_Set;
      Handler       : not null access Step_Handler'Class;
      Cycle_Name    : String := "";
      Period        : Duration := 0.0;
      Deadline      : Duration := 0.0;
      On_Transition : access Transition_Handler'Class := null;
      Hz_From       : access Rate_Source'Class := null;
      Raises        : Trigger_List := No_Triggers;
      On            : Trigger_List := No_Triggers;
      At_Most       : Duration := 0.0;
      At_Most_From  : access Rate_Source'Class := null;
      On_New_Data   : Boolean := False;
      On_Request    : Boolean := False);

   --  How many components it has.
   function Length (Q : Sequence) return Natural;

   --  Run reports for the activities or stages driven together.
   type Report_List is array (Positive range <>) of Run_Report;

   --  Runs it alone, in this task, until it is told to stop: its report, and one per
   --  component in Stages (as many as fit). The sequence is used up.
   procedure Run (Q : in out Sequence; Whole : out Run_Report; Stages : out Report_List);

   --  Reference to an activity, which must live for the duration of the run.
   type Activity_Access is access all Activity'Class;
   --  Reference to a sequence, which must live for the duration of the run.
   type Sequence_Access is access all Sequence'Class;
   --  Activities to run together.
   type Activity_List is array (Positive range <>) of Activity_Access;
   --  Sequences to run alongside activities.
   type Sequence_List is array (Positive range <>) of Sequence_Access;

   --  An empty list of activities.
   No_Activities : constant Activity_List (1 .. 0) := (others => null);
   --  An empty list of sequences.
   No_Sequences  : constant Sequence_List (1 .. 0) := (others => null);

   --  Reference to a component, which must live for the duration of the run.
   type Component_Access is access all Component'Class;
   --  Components whose declared activities will be run together.
   type Component_List is array (Positive range <>) of Component_Access;

   --  Runs every activity Node keeps, and Chains, each in a task CROM makes (or the one
   --  that says In_Calling_Thread in this one; a run of one activity runs it here), until
   --  one of them ends: the others end with it (By_Together). This task drives the life
   --  cycle of Node, from the state it says (Start_In) and with its code (Set_On_Transition).
   --  SIGINT and SIGTERM end the run. Reports: one per activity, in the order they were
   --  made, then for each chain one for the whole and one per step (as many as fit). What
   --  ran is used up. With no activity and no chain, Node lives until the run is stopped.
   procedure Run (Node : in out Component'Class; Reports : out Report_List);
   --  Runs the component's activities together with the supplied sequences.
   procedure Run (Node : in out Component'Class; Chains : Sequence_List; Reports : out Report_List);

   --  Runs the schedule Node declared (Set_Schedule, D-174), as Run (Node, Reports): its report.
   procedure Run (Node : in out Component'Class; Report : out Run_Report);

   --  The same with several components (D-161), in this task. A list written in place is
   --  qualified, as Run (Component_List'(Camera'Access, Driver'Access), No_Sequences, Reports).
   procedure Run (Nodes : Component_List; Chains : Sequence_List; Reports : out Report_List);

   --  Runs activities and chains of the process (D-124), as above: this task drives the life
   --  cycle of the component of the process, which `crom lifecycle set /program ...` drives
   --  too, with the code of Set_On_Transition. A list written in place is qualified, as
   --  Run (Activity_List'(1 => Tick'Unchecked_Access), Reports).
   procedure Run (Activities : Activity_List; Reports : out Report_List);
   --  Runs the activities and sequences together and fills Reports at the end.
   procedure Run (Activities : Activity_List; Chains : Sequence_List; Reports : out Report_List);

   --  The code of the component of the process for its transitions in its runs; null: they
   --  are simply made. Handler must outlive them.
   procedure Set_On_Transition (Handler : access Transition_Handler'Class);

   --  The state the runs of the process start its component in: Active unless said; one that
   --  starts Unconfigured or Inactive waits to be taken further (`crom lifecycle set`).
   procedure Start_In (State : Lifecycle_State);

private

   Max_Ports  : constant := 32;
   Max_Stages : constant := 32;

   type Port_Access is access all Any_Port'Class;

   --  A port named by an activity or a stage, found when the run starts (D-179).
   type Port_Ref is record
      Port : Port_Access;
      Life : Anchor_Ref;
      --  What it is, for an error.
      What : Ada.Strings.Unbounded.Unbounded_String;
   end record;

   package Port_Refs is new Ada.Containers.Vectors (Positive, Port_Ref);

   --  A trigger named by an activity or a stage, found when the run starts.
   type Trigger_Ref is record
      Trigger : Trigger_Access;
      Life    : Anchor_Ref;
   end record;

   package Trigger_Refs is new Ada.Containers.Vectors (Positive, Trigger_Ref);

   type Port_Set is limited record
      Items : Port_Refs.Vector;
   end record;

   type Step_Access is access all Step_Handler'Class;
   type Transition_Access is access all Transition_Handler'Class;
   type Rate_Access is access all Rate_Source'Class;

   --  What the core calls back, and the first exception it raised.
   type Code is limited record
      Step       : Step_Access;
      Transition : Transition_Access;
      Rate       : Rate_Access;
      At_Most    : Rate_Access;
      Failed     : Boolean := False;
      Failure    : Ada.Exceptions.Exception_Occurrence;
      --  Of an activity its component keeps (D-161).
      Kept       : Boolean := False;
   end record;

   type Code_Array is array (1 .. Max_Stages) of aliased Code;

   type Activity is new Ada.Finalization.Limited_Controlled with record
      Handle    : System.Address := System.Null_Address;
      Code      : aliased Activities.Code;
      --  Its component (Null_Address: of the process), and what an error calls it.
      Component : System.Address := System.Null_Address;
      Whose     : Ada.Strings.Unbounded.Unbounded_String;
      --  What it names, given to the core with its step when the run starts (D-179).
      Ports     : Port_Refs.Vector;
      Data_Of   : Port_Refs.Vector;
      Raises    : Trigger_Refs.Vector;
      On        : Trigger_Refs.Vector;
      Bound     : Boolean := False;
   end record;

   overriding procedure Finalize (A : in out Activity);

   --  A component of a sequence as Add was told it, added to the core when the run starts.
   type Stage_Plan is record
      Component   : System.Address := System.Null_Address;
      Whose       : Ada.Strings.Unbounded.Unbounded_String;
      Cycle_Name  : Ada.Strings.Unbounded.Unbounded_String;
      Period      : Duration := 0.0;
      Deadline    : Duration := 0.0;
      At_Most     : Duration := 0.0;
      On_New_Data : Boolean := False;
      On_Request  : Boolean := False;
      Ports       : Port_Refs.Vector;
      Raises      : Trigger_Refs.Vector;
      On          : Trigger_Refs.Vector;
   end record;

   type Plan_Array is array (1 .. Max_Stages) of Stage_Plan;

   type Sequence is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Name   : Ada.Strings.Unbounded.Unbounded_String;
      Count  : Natural := 0;
      --  How many of its components the core has.
      Added  : Natural := 0;
      Codes  : Code_Array;
      Plans  : Plan_Array;
   end record;

   overriding procedure Finalize (Q : in out Sequence);

   --  Its topics, and which have news, are the core's (crom_trigger_has_new_topic, D-163).
   type Trigger is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Life   : Anchor;
   end record;

   overriding procedure Finalize (T : in out Trigger);

   --  The work on a guarded state (Crom.Activities.Guarded_States), called back by the core
   --  from here, at library level: the generic may be instantiated anywhere.
   type Guarded_Call is abstract tagged limited record
      Raised  : Boolean := False;
      Failure : Ada.Exceptions.Exception_Occurrence;
      Handle  : System.Address := System.Null_Address;
   end record;

   procedure Call (K : in out Guarded_Call) is abstract;

   --  Calls K.Call holding the guarded state Handle; what it raised leaves here after, and
   --  poisons the state (D-168). With Recover, the state is brought back after K.Call.
   procedure Use_Guarded (Handle : System.Address; K : in out Guarded_Call'Class; Recover : Boolean := False);

end Crom.Activities;
