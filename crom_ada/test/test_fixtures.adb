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

--  The generated message code against messages serialized by ROS 2 itself, for every
--  installed interface.
--
--     test_fixtures <cdr_fixtures.txt>

with Ada.Command_Line;
with Ada.Directories;
with Ada.Environment_Variables;
with Ada.Exceptions;
with Ada.Streams;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Bytes;
with Dispatch;
with Interfaces;

procedure Test_Fixtures is

   use Ada.Streams;
   use type Interfaces.Unsigned_32;

   Failures : Natural := 0;

   procedure Check (Condition : Boolean; What : String) is
   begin
      if not Condition then
         Failures := Failures + 1;
         if Failures <= 20 then
            Ada.Text_IO.Put_Line ("FAILED: " & What);
         end if;
      end if;
   end Check;

   function Hex (C : Character) return Stream_Element is
     (case C is
         when '0' .. '9' => Character'Pos (C) - Character'Pos ('0'),
         when 'a' .. 'f' => Character'Pos (C) - Character'Pos ('a') + 10,
         when 'A' .. 'F' => Character'Pos (C) - Character'Pos ('A') + 10,
         when others => raise Constraint_Error with "not a hexadecimal digit");

   function Unhex (Text : String) return Stream_Element_Array is
      Result : Stream_Element_Array (1 .. Text'Length / 2);
   begin
      for I in Result'Range loop
         Result (I) :=
           Hex (Text (Text'First + 2 * Natural (I - 1))) * 16 + Hex (Text (Text'First + 2 * Natural (I - 1) + 1));
      end loop;
      return Result;
   end Unhex;

   --  A small generator of our own: the same sequence in every run.
   Seed : Interfaces.Unsigned_32 := 20261207;

   function Random return Natural is
   begin
      Seed := Seed * 1664525 + 1013904223;
      return Natural (Interfaces.Shift_Right (Seed, 8));
   end Random;

   --  What decoding Data as Type_Name does: 'M' a message, 'E' a Crom.Message_Error,
   --  'X' any other exception (a defect), '?' a type that was not generated.
   function Outcome (Type_Name : String; Data : Stream_Element_Array; Output : out Crom.Bytes.Buffer; Same : out Boolean) return Character is
      Known : Boolean;
      --  An exact copy on the heap, so that reading past its end is caught by the checks.
      Copy  : Crom.Bytes.Buffer;
   begin
      Same := False;
      Crom.Bytes.Assign (Copy, Data);
      Dispatch.Round_Trip (Type_Name, Crom.Bytes.Address (Copy), Data'Length, Output, Known, Same);
      return (if Known then 'M' else '?');
   exception
      when Crom.Message_Error =>
         return 'E';
      when Error : others =>
         Ada.Text_IO.Put_Line (Type_Name & ": " & Ada.Exceptions.Exception_Information (Error));
         return 'X';
   end Outcome;

   --  Not generated in Ada by design: the parts of the protocol of an action, which the core
   --  encodes, and a type ROS 2 defines only in IDL (keyed types), which CROM does not read.
   function Not_Generated_By_Design (Type_Name : String) return Boolean is
      function Ends_With (Suffix : String) return Boolean is
        (Type_Name'Length > Suffix'Length
         and then Type_Name (Type_Name'Last - Suffix'Length + 1 .. Type_Name'Last) = Suffix);
      First  : constant Natural := Ada.Strings.Fixed.Index (Type_Name, "/");
      Second : constant Natural :=
        (if First = 0 then 0 else Ada.Strings.Fixed.Index (Type_Name, "/", First + 1));
   begin
      if Ends_With ("_SendGoal_Request") or else Ends_With ("_SendGoal_Response")
        or else Ends_With ("_GetResult_Request") or else Ends_With ("_GetResult_Response")
        or else Ends_With ("_FeedbackMessage")
      then
         return True;
      end if;
      if Second = 0 or else Type_Name (First + 1 .. Second - 1) /= "msg"
        or else not Ada.Environment_Variables.Exists ("AMENT_PREFIX_PATH")
      then
         return False;
      end if;
      declare
         Paths : constant String := Ada.Environment_Variables.Value ("AMENT_PREFIX_PATH") & ":";
         Start : Positive := Paths'First;
         Idl   : Boolean := False;
      begin
         for At_Colon in Paths'Range loop
            if Paths (At_Colon) = ':' then
               declare
                  Base : constant String :=
                    Paths (Start .. At_Colon - 1) & "/share/" & Type_Name (Type_Name'First .. First - 1)
                    & "/msg/" & Type_Name (Second + 1 .. Type_Name'Last);
               begin
                  if Ada.Directories.Exists (Base & ".msg") then
                     return False;
                  end if;
                  Idl := Idl or else Ada.Directories.Exists (Base & ".idl");
               end;
               Start := At_Colon + 1;
            end if;
         end loop;
         return Idl;
      end;
   end Not_Generated_By_Design;

   File      : Ada.Text_IO.File_Type;
   Checked   : Natural := 0;
   Skipped   : Natural := 0;
   By_Design : Natural := 0;
   Cuts      : Natural := 0;
   Accepted  : Natural := 0;
   Refused   : Natural := 0;
   Line_No   : Natural := 0;

begin
   if Ada.Command_Line.Argument_Count /= 1 then
      Ada.Text_IO.Put_Line ("usage: test_fixtures <cdr_fixtures.txt>");
      Ada.Command_Line.Set_Exit_Status (2);
      return;
   end if;
   Ada.Text_IO.Open (File, Ada.Text_IO.In_File, Ada.Command_Line.Argument (1));
   while not Ada.Text_IO.End_Of_File (File) loop
      declare
         Line   : constant String := Ada.Text_IO.Get_Line (File);
         Tab    : constant Natural := Ada.Strings.Fixed.Index (Line, (1 => ASCII.HT));
         Second : constant Natural :=
           (if Tab = 0 then 0 else Ada.Strings.Fixed.Index (Line, (1 => ASCII.HT), Tab + 1));
         Last   : constant Natural := (if Second = 0 then Line'Last else Second - 1);
      begin
         Line_No := Line_No + 1;
         if Tab /= 0 then
            declare
               Type_Name : constant String := Line (Line'First .. Tab - 1);
               Ros       : constant Stream_Element_Array := Unhex (Line (Tab + 1 .. Last));
               Ours      : Crom.Bytes.Buffer;
               Same      : Boolean;
               Where     : constant String := "line" & Natural'Image (Line_No) & ": " & Type_Name;
               Result    : constant Character := Outcome (Type_Name, Ros, Ours, Same);
            begin
               if Result = '?' and then Not_Generated_By_Design (Type_Name) then
                  By_Design := By_Design + 1;
               elsif Result = '?' then
                  Skipped := Skipped + 1;
               else
                  Check (Result = 'M', Where & ": a message written by ROS 2 was refused");
                  if Result = 'M' then
                     Checked := Checked + 1;
                     Check (Same, Where & ": decoding what was encoded gives another message");
                     --  Alignment padding aside (ROS does not zero it), what ROS wrote.
                     declare
                        Mine : constant Stream_Element_Array := Crom.Bytes.To_Array (Ours);
                     begin
                        Check (Mine'Length <= Ros'Length, Where & ": longer than what ROS wrote");
                        if Mine'Length <= Ros'Length then
                           for I in Mine'Range loop
                              if Mine (I) /= Ros (Ros'First + (I - Mine'First)) and then Mine (I) /= 0 then
                                 Check (False, Where & ": byte" & Stream_Element_Offset'Image (I) & " differs from ROS");
                                 exit;
                              end if;
                           end loop;
                        end if;

                        --  Every shortening of the message is a Message_Error, and nothing else.
                        for Size in 0 .. Mine'Length - 1 loop
                           declare
                              Out_2  : Crom.Bytes.Buffer;
                              Same_2 : Boolean;
                              Cut    : constant Character :=
                                Outcome (Type_Name, Mine (Mine'First .. Mine'First + Stream_Element_Offset (Size) - 1), Out_2, Same_2);
                           begin
                              Cuts := Cuts + 1;
                              Check (Cut = 'E', Where & " cut to" & Natural'Image (Size) & ": outcome " & Cut);
                           end;
                        end loop;
                     end;

                     --  Corrupted copies: a message or a Message_Error, never another exception.
                     if Ros'Length > 4 then
                        for Round in 1 .. 20 loop
                           declare
                              Bad    : Stream_Element_Array := Ros;
                              Out_2  : Crom.Bytes.Buffer;
                              Same_2 : Boolean;
                              Got    : Character;
                           begin
                              for K in 1 .. 3 loop
                                 Bad (Bad'First + 4 + Stream_Element_Offset (Random mod (Ros'Length - 4))) :=
                                   Stream_Element (Random mod 256);
                              end loop;
                              Got := Outcome (Type_Name, Bad, Out_2, Same_2);
                              Check (Got = 'M' or else Got = 'E', Where & " corrupted: outcome " & Got);
                              if Got = 'M' then
                                 Accepted := Accepted + 1;
                              else
                                 Refused := Refused + 1;
                              end if;
                           end;
                        end loop;
                     end if;
                  end if;
               end if;
            end;
         end if;
      end;
   end loop;
   Ada.Text_IO.Close (File);

   Ada.Text_IO.Put_Line
     ("fixtures checked:" & Natural'Image (Checked) & "; without generated type:" & Natural'Image (Skipped)
      & "; not generated by design:" & Natural'Image (By_Design) & "; shortened:" & Natural'Image (Cuts) & "; corrupted:" & Natural'Image (Accepted) & " still valid,"
      & Natural'Image (Refused) & " refused; types generated:" & Natural'Image (Dispatch.Generated));
   Check (Checked >= 700, "too few fixtures checked");
   --  At most one in twenty without a type here: another distribution lacks a few.
   Check (Skipped * 20 <= Line_No, "too many fixtures without a generated type");
   Check (Cuts >= 10_000, "too few shortened messages");
   Check (Accepted > 0 and then Refused > 0, "corrupted messages were all accepted or all refused");
   pragma Warnings (Off, "condition is always*");
   Check (Dispatch.Generated >= 300, "too few types generated");
   pragma Warnings (On, "condition is always*");

   --  A type nobody generated is reported as such.
   declare
      Out_2  : Crom.Bytes.Buffer;
      Same_2 : Boolean;
   begin
      Check (Outcome ("nowhere/msg/Nothing", (0, 1, 0, 0), Out_2, Same_2) = '?', "an unknown type was known");
   end;

   if Failures = 0 then
      Ada.Text_IO.Put_Line ("ok");
   else
      Ada.Text_IO.Put_Line (Natural'Image (Failures) & " failures");
      Ada.Command_Line.Set_Exit_Status (1);
   end if;
end Test_Fixtures;
