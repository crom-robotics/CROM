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

--  A component that hands its loop to CROM: `ros2 run crom_examples relay_ada`.
--
--  Twice per second it reads /chatter and writes what it heard on /relay. It asks for
--  data at most 2.5 s old: start it with a talker, stop the talker, and the step stops
--  running (the cycles are held) until a talker is back. Ctrl-C ends it in order.
--
--  `crom ps` shows what its cycles are doing while it runs. With a number of milliseconds
--  as argument, every step takes that long: `relay_ada 700` is always late.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Topics;
with Example_Interfaces.String_Msg;
with Interfaces;

procedure Relay is

   use Ada.Strings.Unbounded;
   use type Interfaces.Unsigned_64;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Image (Value : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Value), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   Component : Crom.Component;
   Chatter   : Strings.Input;
   Relayed   : Strings.Output;
   Inputs    : Crom.Input_Set;
   Report    : Crom.Run_Report;
   Previous  : Interfaces.Unsigned_64 := 0;
   --  Pretended work per step, to see what a step that takes too long looks like.
   Work      : Duration := 0.0;

   procedure Step (Cycle : in out Crom.Cycle) is
      Held    : constant Interfaces.Unsigned_64 := Cycle.Number - Previous - 1;
      News    : constant Boolean := Strings.Updated (Chatter);
      Message : Example_Interfaces.String_Msg.Message;
      Found   : Boolean;
   begin
      Previous := Cycle.Number;
      if Held > 0 then
         Say ("Cycle " & Image (Cycle.Number) & ": fresh data after " & Image (Held) & " held cycles");
      end if;
      --  Whatever is published from here on is for the next cycle.
      Strings.Get (Chatter, Message, Found);
      if Found then
         Say
           ("Cycle " & Image (Cycle.Number) & ": heard '" & To_String (Message.data) & "' ("
            & (if News then "new" else "again") & ")");
         Strings.Set (Relayed, (data => "Relayed: " & Message.data));
      end if;
      if Work > 0.0 then
         --  A stretch with a name: `crom trace` shows it under `/relay:work`.
         declare
            Working : Crom.Span;
         begin
            Crom.Start (Working, Cycle, "work");
            delay Work;
         end;
      end if;
   end Step;

   procedure Run is new Crom.Run (Step);

begin
   if Ada.Command_Line.Argument_Count >= 1 then
      Work := Duration (Natural'Value (Ada.Command_Line.Argument (1))) / 1000.0;
   end if;
   Crom.Create (Component, "relay");
   Strings.Connect (Chatter, Component, "/chatter");
   Strings.Connect (Relayed, Component, "/relay");
   --  The contract: the step only runs on data this recent.
   Crom.Set_Max_Age (Chatter, 2.5);
   Crom.Watch (Inputs, Chatter);
   Run (Component, Crom.Hz (2.0), Inputs, Report);
   Say
     ("Stopped: " & Image (Report.Steps) & " steps, " & Image (Report.Held) & " held cycles, "
      & Image (Report.Deadline_Misses) & " late");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "relay: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Relay;
