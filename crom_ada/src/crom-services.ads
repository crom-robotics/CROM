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


--  Services of one type (D-126). Instantiate it with the generated packages of its request
--  and its response:
--
--     package Adders is new Crom.Services
--       ("example_interfaces/srv/AddTwoInts",
--        Example_Interfaces.AddTwoInts_Request.Message, Example_Interfaces.AddTwoInts_Request.Encode,
--        Example_Interfaces.AddTwoInts_Request.Decode,
--        Example_Interfaces.AddTwoInts_Response.Message, Example_Interfaces.AddTwoInts_Response.Encode,
--        Example_Interfaces.AddTwoInts_Response.Decode);
--
--  There are no callbacks: a server answers what arrived in its step, and a client in a step
--  asks in one cycle and looks for the answer in the ones that follow. Nothing in a step waits.

with Ada.Finalization;
with Crom.CDR;
with Interfaces;
private with System;
private with Crom.C;

generic
   Type_Name : String;
   type Request is private;
   with procedure Encode_Request (M : Request; W : in out Crom.CDR.Writer);
   with procedure Decode_Request (M : out Request; R : in out Crom.CDR.Reader);
   type Response is private;
   with procedure Encode_Response (M : Response; W : in out Crom.CDR.Writer);
   with procedure Decode_Response (M : out Response; R : in out Crom.CDR.Reader);
package Crom.Services is

   --  A request a server took: given back with its answer.
   type Ticket is private;

   ----------------
   -- A server --
   ----------------

   --  A port (D-161): an activity that owns it runs as soon as it is asked, with
   --  Schedule.On_Request (Crom.On_Request).
   type Server is new Any_Port with private;

   --  Serves service Name. A server does not get what was asked before it started.
   procedure Serve
     (S    : in out Server;
      C    : in out Component'Class;
      Name : String;
      Opt  : Options := Default_Options);

   --  The next request not taken yet, oldest first; Available is False if there is none.
   --  Never waits.
   procedure Take (S : in out Server; R : out Request; T : out Ticket; Available : out Boolean);

   --  Answers a request taken. Never waits.
   procedure Reply (S : in out Server; T : Ticket; A : Response);

   --  Answers every request that arrived, in order, with Answer. A request that cannot be
   --  read, or on which Answer raises, is not answered; the others are, and the first
   --  exception is raised at the end. An error of the library is raised at once.
   generic
      with function Answer (R : Request) return Response;
   --  Answers pending service requests in order using the generic handler.
   procedure Answer_All (S : in out Server);

   --  Sleeps until a request is there, for at most Timeout; False after it. With it a server
   --  serves without a rate of its own: while Crom.Ok loop if Wait (S, 1.0) then Answer_All.
   --  Not for a step (Would_Block_Error there).
   function Wait (S : in out Server; Timeout : Duration) return Boolean;

   --  How many requests it lost: overwritten in their clients' histories before it took them
   --  (D-171). Each client is told which: its Take raises Lost_Error.
   function Lost (S : Server) return Interfaces.Unsigned_64;

   --  Releases it now; closing twice is harmless.
   procedure Close (S : in out Server);

   ----------------
   -- A client --
   ----------------

   --  A service client that sends requests and reads the corresponding responses.
   type Client is new Ada.Finalization.Limited_Controlled with private;

   --  Asks service Name.
   procedure Connect
     (Cl   : in out Client;
      C    : in out Component'Class;
      Name : String;
      Opt  : Options := Default_Options);

   --  Whether a server of the service is there.
   function Ready (Cl : Client) return Boolean;

   --  How many of its calls it was told were lost (D-171): answers overwritten before it took
   --  them, and requests its server lost.
   function Lost (Cl : Client) return Interfaces.Unsigned_64;

   --  Sends a request without waiting: for a step, which looks at Answer in later cycles.
   procedure Call (Cl : in out Client; R : Request);
   --  The same, with the number of the request, which its answer carries (see Take).
   procedure Call (Cl : in out Client; R : Request; Seq : out Interfaces.Unsigned_64);

   --  The next answer that arrived, with the number of the request it answers; Available is
   --  False if there is none. Never waits. Lost_Error once for each loss: answers
   --  overwritten before they were taken, requests its server lost, or answers lost on the
   --  link between machines; its message says which (D-171). An answer that came after a loss
   --  may be given before it is told.
   procedure Take
     (Cl : in out Client; A : out Response; Seq : out Interfaces.Unsigned_64; Available : out Boolean);

   --  Sleeps until an answer may have arrived, for at most Timeout (zero: does not wait).
   --  Not for a step (Would_Block_Error there).
   function Wait (Cl : in out Client; Timeout : Duration) return Boolean;

   --  Sends a request and waits for its answer, for at most Timeout: Available is False if it
   --  did not arrive in time (it may still: Take hands it out then). Not for a step.
   procedure Call_Wait
     (Cl : in out Client; R : Request; Timeout : Duration; A : out Response; Available : out Boolean);

   --  The answer to the last request sent with Call, once, when it has arrived.
   procedure Answer (Cl : in out Client; A : out Response; Available : out Boolean);

   --  Asks and waits for the answer: waits for a server if there is none yet, and for at most
   --  Timeout in all (Unanswered_Error after; zero: does not wait, negative: Argument_Error).
   --  Not for a step (Would_Block_Error there).
   function Ask
     (Cl : in out Client; R : Request; Timeout : Duration := Service_Timeout) return Response;

   --  Releases it now; closing twice is harmless.
   procedure Close (Cl : in out Client);

private

   type Ticket is record
      Value : Crom.C.Ticket := (0, 0);
   end record;

   type Server is new Any_Port with null record;

   overriding procedure Finalize (S : in out Server);

   type Client is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (Cl : in out Client);

end Crom.Services;
