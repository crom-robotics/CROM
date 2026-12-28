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
with Interfaces;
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

   --  A port (D-161): an activity that owns it (Crom.Activities.Own) answers through it, and
   --  one woken by requests (On_Request) wakes on its goals, cancels and results.
   type Server is new Any_Port with private;

   --  Serves action Name of C, one goal at a time.
   procedure Serve (S : in out Server; C : in out Component'Class; Name : String; Opt : Options := Default_Options);

   --  Sets how the server handles a new goal while pursuing another.
   procedure Set_When_Busy (S : in out Server; Busy : When_Busy);

   --  Looks at what arrived. Once per step, before the calls below.
   procedure Poll (S : in out Server);

   --  While no goal is pursued: the next goal asked for, to be taken or not with Decide.
   procedure Offer (S : in out Server; G : out Goal; Available : out Boolean);
   --  Accepts or rejects the goal most recently offered by Take_Goal.
   procedure Decide (S : in out Server; Take : Boolean);

   --  Polls, and decides on the goals offered, oldest first, by what Wanted says of each,
   --  until one is taken. A goal that cannot be read, or on which Wanted raises, is refused,
   --  and the first exception is raised at the end.
   generic
      with function Wanted (G : Goal) return Boolean;
   --  Tests pending goals with Wanted in arrival order until a goal is accepted.
   procedure Decide_All (S : in out Server);

   --  Polls, and takes the first goal offered without reading it: whether one was taken.
   function Accept_Next (S : in out Server) return Boolean;

   --  The goal being pursued, if any, and whether it was taken in this step: the moment to
   --  start from scratch.
   procedure Current (S : in out Server; G : out Goal; Available : out Boolean; Started : out Boolean);

   --  Whether the goal being pursued was asked to stop.
   function Stop_Requested (S : in out Server) return Boolean;

   --  Says how the goal being pursued is going.
   procedure Send_Feedback (S : in out Server; F : Feedback);

   --  Says how the goal being pursued ended, with its result: the server is free again.
   procedure Finish (S : in out Server; Status : Goal_Status; R : Result);

   --  Releases the single-goal server and its port.
   procedure Close (S : in out Server);

   ------------------------------------------
   -- A server of several goals at once --
   ------------------------------------------

   --  The name of a goal (unique_identifier_msgs/UUID).
   type Goal_Id is array (1 .. 16) of Interfaces.Unsigned_8;
   --  A list of action goal identifiers.
   type Goal_Id_List is array (Positive range <>) of Goal_Id;

   --  Where a goal is: not known, accepted and not pursued yet, pursued, or pursued and asked
   --  to stop.
   type Goal_State is (Unknown, Accepted, Executing, Canceling);

   --  Each goal has a name. In each step the server looks at what arrived, decides on the
   --  goals asked for, learns which ones were asked to stop, and says how each one it pursues
   --  is going or how it ended. A port (D-161): an activity that owns it runs as soon as it
   --  is asked, with Schedule.On_Request.
   type Goals_Server is new Any_Port with private;

   --  Connects a server that can pursue several goals for the named action.
   procedure Serve
     (S : in out Goals_Server; C : in out Component'Class; Name : String; Opt : Options := Default_Options);

   --  Looks at what arrived. Every other call does it too.
   procedure Poll (S : in out Goals_Server);

   --  The next goal asked for and not looked at yet, with its name: it must be decided with
   --  Decide. One that cannot be decoded is rejected here, and its exception raised.
   procedure Take_Goal (S : in out Goals_Server; Id : out Goal_Id; G : out Goal; Available : out Boolean);

   --  Accepts the goal (the server pursues it until Finish) or rejects it.
   procedure Decide (S : in out Goals_Server; Id : Goal_Id; Take : Boolean);

   --  Returns the current state of Id, or Unknown if the server does not know it.
   function Status (S : in out Goals_Server; Id : Goal_Id) return Goal_State;

   --  The next goal asked to stop that the step was not told about yet. The server keeps
   --  pursuing it until the step says how it ended.
   procedure Take_Cancel (S : in out Goals_Server; Id : out Goal_Id; Available : out Boolean);

   --  The goals being pursued now.
   function Pursued (S : in out Goals_Server) return Goal_Id_List;

   --  Publishes feedback for the goal identified by Id.
   procedure Send_Feedback (S : in out Goals_Server; Id : Goal_Id; F : Feedback);

   --  Says how a goal ended, with its result.
   procedure Finish (S : in out Goals_Server; Id : Goal_Id; Status : Goal_Status; R : Result);

   --  Releases the multi-goal server and its port.
   procedure Close (S : in out Goals_Server);

   ----------------
   -- A client --
   ----------------

   --  Sends goals or cancellation requests and reads feedback and results for an action.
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
   --  long. Zero: it does not wait; negative: Argument_Error. Refused inside a step: a step
   --  uses Send, Next_Feedback and Outcome.
   procedure Ask (Cl : in out Client; G : Goal; Timeout : Duration; Status : out Goal_Status; R : out Result);
   --  The same within Crom.Action_Timeout (60 s), as in every language.
   procedure Ask (Cl : in out Client; G : Goal; Status : out Goal_Status; R : out Result);

   --  Ask, handing each news of the goal (its feedback) to News, in this task, while it
   --  waits, as ask with news in the other languages. What News raises stops the news and
   --  leaves here once the goal ended.
   generic
      with procedure News (F : Feedback);
   procedure Ask_With_News
     (Cl : in out Client; G : Goal; Timeout : Duration; Status : out Goal_Status; R : out Result);

   --  Releases the action client and its port.
   procedure Close (Cl : in out Client);

private

   type Server is new Any_Port with null record;

   overriding procedure Finalize (S : in out Server);

   type Goals_Server is new Any_Port with null record;

   overriding procedure Finalize (S : in out Goals_Server);

   type Client is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (Cl : in out Client);

end Crom.Actions;
