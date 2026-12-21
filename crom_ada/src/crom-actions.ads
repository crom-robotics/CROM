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

--  Actions (D-126): a goal that takes time, news while it is pursued, and how it ended. A
--  generic over the generated packages of the goal, the result and the news of an action
--  (`<action>_Goal`, `_Result`, `_Feedback`). There are no callbacks and no task per goal: a
--  server pursues one goal at a time and its step looks at it; a client sends a goal and
--  looks at its news and at how it ended.
--
--     package Fibonacci is new Crom.Actions
--       ("example_interfaces/action/Fibonacci",
--        Goal.Message, Goal.Encode, Goal.Decode, Result.Message, Result.Encode, Result.Decode,
--        Feedback.Message, Feedback.Encode, Feedback.Decode);

with Ada.Finalization;
with Crom.CDR;
private with System;

generic
   --  The action, as ROS 2 names it: "example_interfaces/action/Fibonacci".
   Type_Name : String;
   type Goal is private;
   with procedure Encode_Goal (M : Goal; W : in out Crom.CDR.Writer);
   with procedure Decode_Goal (M : out Goal; R : in out Crom.CDR.Reader);
   type Result is private;
   with procedure Encode_Result (M : Result; W : in out Crom.CDR.Writer);
   with procedure Decode_Result (M : out Result; R : in out Crom.CDR.Reader);
   type Feedback is private;
   with procedure Encode_Feedback (M : Feedback; W : in out Crom.CDR.Writer);
   with procedure Decode_Feedback (M : out Feedback; R : in out Crom.CDR.Reader);
package Crom.Actions is

   --  How a goal ended.
   type Goal_Status is (Succeeded, Canceled, Aborted);

   --  What a server does with a goal that arrives while it pursues another: the newer one
   --  comes next and the server is told to stop (Replace), it waits its turn (Queue), or it
   --  is rejected (Reject).
   type When_Busy is (Replace, Queue, Reject);

   ----------------
   -- A server --
   ----------------

   type Server is new Ada.Finalization.Limited_Controlled with private;

   --  Serves action Name of C, one goal at a time.
   procedure Serve (S : in out Server; C : in out Component'Class; Name : String; Opt : Options := Default_Options);

   procedure Set_When_Busy (S : in out Server; Busy : When_Busy);

   --  Looks at what arrived. Once per step, before the calls below.
   procedure Poll (S : in out Server);

   --  While no goal is pursued: the next goal asked for, to be taken or not with Decide.
   procedure Offer (S : in out Server; G : out Goal; Available : out Boolean);
   procedure Decide (S : in out Server; Take : Boolean);

   --  Polls, and decides on every goal offered by what Wanted says of it.
   generic
      with function Wanted (G : Goal) return Boolean;
   procedure Decide_All (S : in out Server);

   --  The goal being pursued, if any, and whether it was taken in this step: the moment to
   --  start from scratch.
   procedure Current (S : in out Server; G : out Goal; Available : out Boolean; Started : out Boolean);

   --  Whether the goal being pursued was asked to stop.
   function Stop_Requested (S : in out Server) return Boolean;

   --  Says how the goal being pursued is going.
   procedure Send_Feedback (S : in out Server; F : Feedback);

   --  Says how the goal being pursued ended, with its result: the server is free again.
   procedure Finish (S : in out Server; Status : Goal_Status; R : Result);

   procedure Close (S : in out Server);

   ----------------
   -- A client --
   ----------------

   type Client is new Ada.Finalization.Limited_Controlled with private;

   --  Asks action Name. It does not need to be served yet.
   procedure Connect (Cl : in out Client; C : in out Component'Class; Name : String; Opt : Options := Default_Options);

   --  Whether a server of the action is there.
   function Ready (Cl : in out Client) return Boolean;

   --  Sends a goal, which becomes the one this client follows. It does not wait.
   procedure Send (Cl : in out Client; G : Goal);

   --  News of the goal it follows, once: the latest, or with Latest false the next in order.
   procedure Next_Feedback
     (Cl : in out Client; F : out Feedback; Available : out Boolean; Latest : Boolean := True);

   --  How the goal it follows ended, once, when it has. A goal the server did not take is an
   --  Unanswered_Error that says so.
   procedure Outcome (Cl : in out Client; Status : out Goal_Status; R : out Result; Available : out Boolean);

   --  Whether the goal it follows has not ended yet.
   function Busy (Cl : in out Client) return Boolean;

   --  Asks the server to stop pursuing the goal it follows.
   procedure Stop (Cl : in out Client);

   --  Waits until something may have happened to the goal, at most Timeout: whether it did.
   --  Refused inside a step (Would_Block_Error).
   function Wait (Cl : in out Client; Timeout : Duration) return Boolean;

   --  Asks for a goal and waits until it ends, at most Timeout in all (then the server is
   --  asked to stop): Unanswered_Error if nobody serves it, it is rejected or it takes too
   --  long. Refused inside a step: a step uses Send, Next_Feedback and Outcome.
   procedure Ask (Cl : in out Client; G : Goal; Timeout : Duration; Status : out Goal_Status; R : out Result);
   --  The same within Crom.Action_Timeout (60 s), as in every language.
   procedure Ask (Cl : in out Client; G : Goal; Status : out Goal_Status; R : out Result);

   procedure Close (Cl : in out Client);

private

   type Server is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (S : in out Server);

   type Client is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (Cl : in out Client);

end Crom.Actions;
