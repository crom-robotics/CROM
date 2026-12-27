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

--  The modes of the system, for a program that manages them (D-105): see them, follow
--  them, change them; of this machine or of another, through the daemons. Create before
--  the component runs. Set and Outcome never wait, also inside a step; Names, Current,
--  Get_Status and History ask the daemon: outside a step.

with Ada.Containers.Indefinite_Vectors;
with Ada.Finalization;
with Ada.Strings.Unbounded;
with Interfaces;
with System;

package Crom.Modes is

   use Ada.Strings.Unbounded;

   --  An ordered collection of text values returned by the mode API.
   package Text_Vectors is new Ada.Containers.Indefinite_Vectors (Positive, String);

   --  Where a change stands, or how it ended.
   type Phase is (Changing, Reached, Failed);

   --  What the daemon says. Reached_Mode is "" when no mode was reached.
   type Status is record
      Number       : Interfaces.Unsigned_64 := 0;
      Asked        : Unbounded_String;
      Reached_Mode : Unbounded_String;
      Now          : Phase := Changing;
      Cause        : Unbounded_String;
      Missing      : Text_Vectors.Vector;
   end record;

   --  A change in the history. From is "" when it was in no mode.
   type Event is record
      Wall_Ns, Domain_Ns : Interfaces.Integer_64 := 0;
      From, To, Cause    : Unbounded_String;
      How                : Phase := Changing;
      Took               : Duration := 0.0;
      Detail             : Text_Vectors.Vector;
   end record;

   --  An ordered collection of mode change events.
   package Event_Vectors is new Ada.Containers.Indefinite_Vectors (Positive, Event);

   --  How a change ended: Ended is False while it changes; then reached, or not, with
   --  the mode it is in ("" for none) and why.
   --  Why a change did not reach its mode (D-121): a component refused, failed or was not
   --  there; a transition not taken in time was withdrawn (it will never be made); one taken
   --  did not finish in time (it is being made); or another change came.
   type Failure is (None, Failed, Withdrawn, In_Progress, Superseded);

   --  The outcome of a mode change request.
   type Outcome is record
      Ended   : Boolean := False;
      Reached : Boolean := False;
      Now     : Unbounded_String;
      Why     : Unbounded_String;
      How     : Failure := None;
   end record;

   --  A handle for inspecting and changing modes in a domain.
   type Modes is tagged limited private;
   --  An asynchronous mode change request that can be inspected later.
   type Request is tagged limited private;

   --  The modes for Node: of Machine if not "", otherwise of this machine, or of the
   --  only one that has them.
   procedure Create (M : in out Modes; Node : Crom.Component'Class; Machine : String := "");
   --  Of the domain of the environment, without being a component (a tool, a console;
   --  D-149): a change is asked in the name of the actor (CROM_ACTOR).
   procedure Create (M : in out Modes; Machine : String := "");

   --  The modes, from the most capable to the safest.
   function Names (M : Modes) return Text_Vectors.Vector;

   --  The mode reached last, "" for none.
   function Current (M : Modes) return String;

   --  What the daemon says; Has is False while it said nothing.
   procedure Get_Status (M : Modes; S : out Status; Has : out Boolean);

   --  The last Last changes, oldest first.
   function History (M : Modes; Last : Natural := 20) return Event_Vectors.Vector;

   --  Asks for Mode, never waiting: R follows it. Reason (at most 256 bytes) goes into
   --  the cause of the change and `crom mode log`.
   procedure Set (M : Modes; Mode : String; R : in out Request'Class; Reason : String := "");

   --  How it ended, never waiting.
   function Get_Outcome (R : Request) return Outcome;

   --  Waits at most Timeout for how it ended: outside a step. Mode_Error if no answer came.
   function Wait (R : Request; Timeout : Duration) return Outcome;

private

   type Modes is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (M : in out Modes);

   type Request is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (R : in out Request);

end Crom.Modes;
