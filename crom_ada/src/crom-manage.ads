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

--  Other components seen from a program, and asked things without waiting (D-123): what
--  `crom ps` and `crom top` read, and what `crom lifecycle set` asks. Observe and Look ask
--  the domain: outside a step. What a Manager is asked and Get_Outcome never wait, also
--  inside a step.
--
--     Seen := Crom.Manage.Observe (Me, "/pilot");          --  its life and its cycles
--     W.Create (Me, "/scan");  View := W.Look;              --  a topic, without subscribing
--     M.Create (Me);  M.Transition ("/pilot", Crom.Deactivate, Asked);
--     Answer := Asked.Get_Outcome;                           --  Ended, then Done, or How, Why

with Ada.Containers.Vectors;
with Ada.Finalization;
with Ada.Strings.Unbounded;
with Crom.Modes;
with Crom.Parameters;
with Interfaces;
with System;

package Crom.Manage is

   use Ada.Strings.Unbounded;

   --  One cycle of a component: its page in `crom ps`.
   type Cycle_View is record
      Name, Role      : Unbounded_String;
      Period          : Duration := 0.0;
      Deadline        : Duration := 0.0;
      Cycle           : Interfaces.Unsigned_64 := 0;
      Steps           : Interfaces.Unsigned_64 := 0;
      Held            : Interfaces.Unsigned_64 := 0;
      Deadline_Misses : Interfaces.Unsigned_64 := 0;
      Skipped         : Interfaces.Unsigned_64 := 0;
      Last_Step       : Duration := 0.0;
      Max_Step        : Duration := 0.0;
      Max_Late        : Duration := 0.0;
      Rt_Priority     : Natural := 0;
      Lock_Waits      : Interfaces.Unsigned_64 := 0;
      Lock_Max_Wait   : Duration := 0.0;
      Lock_Max_Hold   : Duration := 0.0;
      --  Cycles given to the life cycle: a transition, a change of parameters, work in quiet
      --  (D-182).
      Withheld        : Interfaces.Unsigned_64 := 0;
   end record;

   --  A collection of cycle observations indexed by position.
   package Cycle_Vectors is new Ada.Containers.Vectors (Positive, Cycle_View);

   --  A component as its pages say it. Managed is False if it says nothing of its life.
   type Component_View is record
      Node    : Unbounded_String;
      Managed : Boolean := False;
      State   : Lifecycle_State := Unconfigured;
      Cause   : Unbounded_String;
      Stuck   : Boolean := False;
      Stuck_For : Duration := 0.0;
      Pid     : Interfaces.Unsigned_32 := 0;
      Cycles  : Cycle_Vectors.Vector;
   end record;

   --  The live component Node (its full name) of the domain of C. Argument_Error if no such
   --  component runs here.
   function Observe (C : Component'Class; Node : String) return Component_View;

   --  A topic as its slots say it here; Has_Hz is False at the first look.
   type Topic_View is record
      Writers : Natural := 0;
      Has_Hz  : Boolean := False;
      Hz      : Long_Float := 0.0;
      Has_Age : Boolean := False;
      Age     : Duration := 0.0;
      Size    : Integer := -1;
      Memory  : Interfaces.Unsigned_64 := 0;
   end record;

   --  A topic looked at again and again without subscribing.
   type Topic_Watch is tagged limited private;

   --  Begins observing Topic in the domain of C without subscribing to it.
   procedure Create (W : in out Topic_Watch; C : Component'Class; Topic : String);

   --  The topic now; its rate since the look before.
   function Look (W : in out Topic_Watch) return Topic_View;

   --  What `crom <What> --json` says of the domain of C, as the same JSON text (D-125):
   --  "ps", "graph", "topic list", "topic info" (of the topic Argument), "clock",
   --  "lifecycle list", "lifecycle get" (of the component Argument), "node list", "service list",
   --  "action list" (with where each comes from: crom or ros2), "mode", "mode log", "audit"
   --  and "blackbox" (how far back in Argument), "blackbox incidents", "blackbox show" (an
   --  incident), "trace stats" and "trace spans" (how long to follow). "param describe" asks the node: a Manager's System_View. The other machines
   --  of the domain are asked: outside a step. Argument_Error for a What it does not know or a
   --  wrong Argument.
   function System_View (C : Component'Class; What : String; Argument : String := "") return String;

   --  The same of the domain of the environment (ROS_DOMAIN_ID, CROM_SHM_DIR), without being a
   --  component: for a tool, as `crom` itself.
   function System_View (What : String; Argument : String := "") return String;

   --  `crom top --json` of the domain of C, look after look.
   type System_Watch is tagged limited private;

   --  Takes the first observation of the domain of C.
   procedure Create (W : in out System_Watch; C : Component'Class);
   --  Of the domain of the environment, without being a component.
   procedure Create (W : in out System_Watch);

   --  What changed since the look before, as `crom top --json` says it.
   function Look (W : in out System_Watch) return String;

   --  The map since the look before, as `crom graph --json` says it, with its rates (D-149);
   --  All_Of keeps the topics and services every node has. One watch for top, another for
   --  the map.
   function Graph (W : in out System_Watch; All_Of : Boolean := False) return String;

   --  What each machine, process and cycle costs, as `crom usage --json` says it (D-154):
   --  the rates since the look of usage before, null on the first.
   function Usage (W : in out System_Watch) return String;

   --  How a request went: Ended is False while it is made; then Done, or How and Why. Told is
   --  what was asked to be told, once Done (the JSON text of a System_View).
   type Asked_Outcome is record
      Ended : Boolean := False;
      Done  : Boolean := False;
      How   : Crom.Modes.Failure := Crom.Modes.None;
      Why   : Unbounded_String;
      Told  : Unbounded_String;
   end record;

   --  Asks other components without waiting, each to answer within Timeout. Made before
   --  the component runs (a thread of its own).
   type Manager is tagged limited private;
   --  A pending or completed asynchronous request to the domain.
   type Asked is tagged limited private;

   --  Creates a manager for the domain of C with a timeout in seconds per request.
   procedure Create (M : in out Manager; C : Component'Class; Timeout : Duration := 5.0);
   --  Of the domain of the environment, without being a component (a tool, a console;
   --  D-149): what it changes is audited for its actor (CROM_ACTOR).
   procedure Create (M : in out Manager; Timeout : Duration := 5.0);

   --  Takes Node through T, never waiting: A follows it.
   procedure Transition (M : Manager; Node : String; T : Crom.Transition; A : in out Asked'Class);

   --  Gives Node the parameters in Values (by name) in one request, never waiting: judged by
   --  it as when given any other way. A follows it.
   procedure Set_Parameters
     (M : Manager; Node : String; Values : Crom.Parameters.Value_Maps.Map; A : in out Asked'Class);

   --  Asks what the function System_View gives, never waiting (D-151): A follows it, and its
   --  outcome has the text in Told. A step asks in one cycle and looks in a later one.
   --  Argument_Error for a What it does not know or a wrong Argument.
   procedure System_View (M : Manager; What : String; A : in out Asked'Class; Argument : String := "");

   --  How it went, never waiting.
   function Get_Outcome (A : Asked) return Asked_Outcome;

   --  Waits at most Timeout for how it went: outside a step.
   function Wait (A : Asked; Timeout : Duration) return Asked_Outcome;

private

   type Topic_Watch is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;
   overriding procedure Finalize (W : in out Topic_Watch);

   type System_Watch is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (W : in out System_Watch);

   type Manager is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;
   overriding procedure Finalize (M : in out Manager);

   type Asked is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;
   overriding procedure Finalize (A : in out Asked);

end Crom.Manage;
