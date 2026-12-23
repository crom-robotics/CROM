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

--  Activities and loops (D-87): CROM runs the work of a component in tasks of its own and
--  calls the code of the program back for each step.
--
--  An activity is one way a component runs: its schedule, its ports and its step. A
--  sequence (a loop: `loop` is a word of Ada) runs several components one after the
--  other in every cycle. Run runs them all until one ends, the others with it, while the
--  task that calls it drives the life cycle: no step of any of them is in progress while
--  a transition is made.
--
--     type Follow is new Crom.Activities.Step_Handler with null record;
--     overriding procedure On_Step (H : in out Follow; C : in out Crom.Cycle);
--     ...
--     Crom.Activities.Own (Ports, Pose);
--     Crom.Activities.Own (Ports, Cmd);
--     Control.Create (Robot, "control", Crom.Hz (100.0), Ports, Follower'Access);
--     Crom.Activities.Run (Robot, (1 => Control'Unchecked_Access), Crom.Activities.No_Sequences, Reports);
--
--  The ports given become the activity's own: while the run lasts its outputs are written
--  only from its step (Activity_Error otherwise), and its inputs show during each step what
--  their topics held when its cycle began. The ports, the handlers and the activities and
--  sequences must outlive the run. The steps run in tasks the core makes.

with Ada.Strings.Unbounded;
private with Ada.Exceptions;
private with Ada.Finalization;
private with Crom.C;

package Crom.Activities is

   --  The ports of an activity or of a component of a sequence: at most 32.
   type Port_Set is limited private;

   --  Gives P to the set. P must outlive it.
   procedure Own (Set : in out Port_Set; P : in out Any_Port'Class);

   --  The code of a step. An exception ends the run, and leaves Run once everything stopped.
   type Step_Handler is abstract tagged limited null record;

   procedure On_Step (H : in out Step_Handler; C : in out Cycle) is abstract;

   --  One way a component runs, in a task CROM makes.
   type Activity is tagged limited private;

   --  An activity of Node called Name (letters, digits and '_'; `/component:name` in
   --  `crom ps`) with its schedule, its ports and its step. The schedule's Handle_Signals
   --  is not used: Run takes the signals.
   procedure Create
     (A       : in out Activity;
      Node    : in out Component'Class;
      Name    : String;
      S       : Schedule;
      Ports   : Port_Set;
      Handler : not null access Step_Handler'Class);

   --  An activity of the component of the process (D-124): for a program of ROS 2 that
   --  takes from CROM a schedule, a deadline, reactions, real time and `crom ps` without
   --  making a component. That component is called as the program and ROS 2 does not see it;
   --  CROM does (`/program:name`). Run it with the Run that takes no Node.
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

   --  A rate that is part of the configuration, in cycles per second (D-147).
   type Rate_Source is abstract tagged limited null record;

   function Hertz (R : in out Rate_Source) return Long_Float is abstract;

   --  What a component of a sequence raises in its step for others after it to run in that
   --  same cycle, whatever their own rate says (D-144). Nothing else raises it.
   type Trigger is tagged limited private;

   --  A trigger of Q called Name, made before the components that name it are added.
   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String);

   --  Raises it for the cycle in progress, never waiting (`raise` is a word of Ada): only in
   --  the step of a component added with it in Raises, Argument_Error anywhere else.
   procedure Raise_It (T : Trigger);

   --  The topics of a trigger by data (D-156); a relative name as the component of the first
   --  component that listens resolves it.
   type Topic_List is array (Positive range <>) of Ada.Strings.Unbounded.Unbounded_String;

   --  A trigger of Q called Name that the core raises when new data comes on Topics (at most
   --  64), made before the components that name it are added (D-156). A component added with
   --  it in On runs as soon as there is data, also between the cycles of the sequence, which
   --  wakes up for it; the components that do not listen wait for the clock, whose instants
   --  stay where they were. No step raises it: Raise_It refuses. For data, At_Most bounds the
   --  runs for data, besides those of its own rate.
   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String; Topics : Topic_List);

   --  In the step of a component that listens to a trigger by data: whether one of its topics
   --  has data the component has not had since its last run, and whether the topic at Index
   --  of its list (from 1), or called Topic, has. Never waiting; False outside such a step.
   function Fired (T : Trigger) return Boolean;
   function Has_New (T : Trigger; Index : Positive) return Boolean;
   function Has_New (T : Trigger; Topic : String) return Boolean;

   type Trigger_Access is access all Trigger'Class;
   type Trigger_List is array (Positive range <>) of Trigger_Access;

   No_Triggers : constant Trigger_List (1 .. 0) := (others => null);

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
   --  On_New_Data: it also runs as soon as one of its own Ports has new data (D-156).
   --  At most 32 components.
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
      On_New_Data   : Boolean := False);

   --  How many components it has.
   function Length (Q : Sequence) return Natural;

   type Report_List is array (Positive range <>) of Run_Report;

   --  Runs it alone, in this task, until it is told to stop: its report, and one per
   --  component in Stages (as many as fit). The sequence is used up.
   procedure Run (Q : in out Sequence; Whole : out Run_Report; Stages : out Report_List);

   type Activity_Access is access all Activity'Class;
   type Sequence_Access is access all Sequence'Class;
   type Activity_List is array (Positive range <>) of Activity_Access;
   type Sequence_List is array (Positive range <>) of Sequence_Access;

   No_Activities : constant Activity_List (1 .. 0) := (others => null);
   No_Sequences  : constant Sequence_List (1 .. 0) := (others => null);

   --  How many reports a run of these gives: one per activity, then for each sequence one
   --  for the whole and one per component.
   function Report_Count (Activities : Activity_List; Loops : Sequence_List) return Natural;

   --  Runs Activities and Loops, each in a task CROM makes, until one of them ends: the
   --  others end with it (By_Together). This task drives the life cycle of Node: it starts
   --  in Start, and On_Transition (if given) is called for each transition with no step of
   --  any of them in progress. SIGINT and SIGTERM end the run. Reports: see Report_Count
   --  (as many as fit). The activities and sequences are used up.
   procedure Run
     (Node          : in out Component'Class;
      Activities    : Activity_List;
      Loops         : Sequence_List;
      Reports       : out Report_List;
      Start         : Lifecycle_State := Active;
      On_Transition : access Transition_Handler'Class := null);

   --  Runs activities of the process (D-124), as above: this task drives the life cycle of
   --  the component of the process, which `crom lifecycle set /program ...` drives too.
   procedure Run
     (Activities    : Activity_List;
      Reports       : out Report_List;
      Start         : Lifecycle_State := Active;
      On_Transition : access Transition_Handler'Class := null);

private

   Max_Ports  : constant := 32;
   Max_Stages : constant := 32;

   type Port_Set is limited record
      Count : Natural := 0;
      Items : Crom.C.Port_Array (1 .. Max_Ports) := (others => (0, System.Null_Address));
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
   end record;

   type Code_Array is array (1 .. Max_Stages) of aliased Code;

   type Activity is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Code   : aliased Activities.Code;
   end record;

   overriding procedure Finalize (A : in out Activity);

   type Sequence is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Count  : Natural := 0;
      Codes  : Code_Array;
   end record;

   overriding procedure Finalize (Q : in out Sequence);

   type Topic_List_Access is access Topic_List;

   type Trigger is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      --  Of a trigger by data: its topics, to find one by its name.
      Topics : Topic_List_Access := null;
   end record;

   overriding procedure Finalize (T : in out Trigger);

   --  The work on a guarded state (Crom.Activities.Guarded_States), called back by the core
   --  from here, at library level: the generic may be instantiated anywhere.
   type Guarded_Call is abstract tagged limited record
      Raised  : Boolean := False;
      Failure : Ada.Exceptions.Exception_Occurrence;
   end record;

   procedure Call (K : in out Guarded_Call) is abstract;

   --  Calls K.Call holding the guarded state Handle; what it raised leaves here after.
   procedure Use_Guarded (Handle : System.Address; K : in out Guarded_Call'Class);

end Crom.Activities;
