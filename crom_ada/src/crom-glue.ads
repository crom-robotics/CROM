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


--  What every package of this binding needs to talk to the C interface: one place for it.

with Ada.Exceptions;
with Ada.Streams;
with Interfaces.C;
with Interfaces.C.Strings;
with System;
with Crom.C;
with Crom.CDR;

private package Crom.Glue is

   --  Text for C: Argument_Error if it holds a NUL, which C would cut it at.
   function To_C (Text : String; What : String) return Interfaces.C.char_array;

   --  How long something lasts (Valid_For, Max_Age, periods, deadlines), in the nanoseconds
   --  of the library: converted and judged by the core, as in every language (D-166).
   function Lasting (D : Duration; What : String) return Interfaces.Integer_64;

   --  The options of a connection, as the C interface takes them.
   function To_C (Opt : Options) return Crom.C.Options;

   --  A text the library gave, freed here; "" for none.
   function Taken (P : Interfaces.C.Strings.chars_ptr) return String;

   --  Nanoseconds of the library as a Duration, saturated at Duration'Last.
   function To_Duration (Ns : Interfaces.Integer_64) return Duration;

   --  A report of the core as the binding gives it, its name included (D-179).
   function To_Report (R : Crom.C.Run_Report) return Run_Report;

   --  Handle, or Argument_Error if it was never made or was closed.
   function Checked (Handle : System.Address; What : String) return System.Address;

   --  A message in CDR, header included, in memory of its own: measured first, then written.
   generic
      type Message is private;
      with procedure Encode (M : Message; W : in out Crom.CDR.Writer);
   function Encoded (M : Message) return Ada.Streams.Stream_Element_Array;

   --  A message from bytes the library lent: valid until its next call, so decoded at once.
   generic
      type Message is private;
      with procedure Decode (M : out Message; R : in out Crom.CDR.Reader);
   procedure Decoded (Data : System.Address; Len : Interfaces.C.size_t; M : out Message);

   --  Code the core calls back while it goes through requests or goals (D-163). The C
   --  callbacks are here, at library level, and reach the code of a generic by dispatching:
   --  a nested callback would need a trampoline, and an executable stack.

   --  Statuses such code returns: it could not read the bytes, or it failed.
   Status_Message : constant Interfaces.C.int := 7;
   Status_Failed  : constant Interfaces.C.int := 10;

   type Callback_Code is abstract tagged limited record
      Failed  : Boolean := False;
      Failure : Ada.Exceptions.Exception_Occurrence;
   end record;

   --  Keeps Error if it is the first; raises the one kept, if any.
   procedure Keep (Code : in out Callback_Code'Class; Error : Ada.Exceptions.Exception_Occurrence);
   procedure Reraise (Code : Callback_Code'Class);

   --  Answers a request (crom_server_serve): reads it (Status_Message if it cannot) and sets
   --  the response with crom_reply_set.
   type Answer_Code is abstract new Callback_Code with null record;
   function Answer
     (Code : in out Answer_Code; Data : System.Address; Len : Interfaces.C.size_t; Reply : System.Address)
      return Interfaces.C.int is abstract;

   --  crom_server_serve with Code; the first exception of Code raised, then the status checked.
   procedure Serve (Server : System.Address; Code : in out Answer_Code'Class);

   --  Decides on a goal (crom_action_server_accept): reads it (Status_Message if it cannot).
   type Decide_Code is abstract new Callback_Code with null record;
   function Decide
     (Code : in out Decide_Code; Data : System.Address; Len : Interfaces.C.size_t; Take : out Boolean)
      return Interfaces.C.int is abstract;

   --  crom_action_server_accept with Code, or without it (null: the first is taken unread):
   --  whether one was taken.
   function Accept_Goal (Server : System.Address; Code : access Decide_Code'Class) return Boolean;

   --  Decodes one sample of a drain (crom_in_drain_each, D-166): Status_Message refuses it.
   type Decode_Code is abstract new Callback_Code with null record;
   function Decode
     (Code : in out Decode_Code; Data : System.Address; Len : Interfaces.C.size_t; Info : Crom.C.Sample_Info)
      return Interfaces.C.int is abstract;

   --  crom_in_drain_each with Code: how many it accepted; the first exception of Code raised.
   function Drain_Each (Input : System.Address; Code : in out Decode_Code'Class) return Natural;

   --  News of a goal asked with Ask (crom_action_client_ask): Heard is called with each, in the
   --  task that asks, while it waits; the first exception stops the news and is kept.
   type News_Code is abstract new Callback_Code with null record;
   procedure Heard (Code : in out News_Code; Data : System.Address; Len : Interfaces.C.size_t) is abstract;

   --  crom_action_client_ask with Code for the news.
   function Ask_With_News
     (Client : System.Address; Goal : System.Address; Len : Interfaces.C.size_t; Timeout_Ns : Interfaces.Integer_64;
      Code   : in out News_Code'Class; Status : access Interfaces.Integer_32; Result : access System.Address;
      Result_Len : access Interfaces.C.size_t) return Interfaces.C.int;

end Crom.Glue;
