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

with Ada.Strings.Fixed;
with Interfaces.C;
with Interfaces.C.Strings;
with Crom.C;

package body Crom.Remote is

   use Interfaces;
   use type Interfaces.C.Strings.chars_ptr;

   type Field_Array is array (1 .. 5) of Unbounded_String;

   --  A text of the library, taken and freed.
   function Taken (Text : Interfaces.C.Strings.chars_ptr) return String is
   begin
      if Text = Interfaces.C.Strings.Null_Ptr then
         return "";
      end if;
      declare
         Said : constant String := Interfaces.C.Strings.Value (Text);
      begin
         Crom.C.String_Free (Text);
         return Said;
      end;
   end Taken;

   --  The fields of a line, split at tabs; how many there are.
   procedure Split (Line : String; Fields : out Field_Array; Count : out Natural) is
      Start : Positive := Line'First;
   begin
      Count := 0;
      Fields := (others => Null_Unbounded_String);
      for I in Line'Range loop
         if Line (I) = ASCII.HT then
            Count := Count + 1;
            if Count <= Fields'Last then
               Fields (Count) := To_Unbounded_String (Line (Start .. I - 1));
            end if;
            Start := I + 1;
         end if;
      end loop;
      Count := Count + 1;
      if Count <= Fields'Last then
         Fields (Count) := To_Unbounded_String (Line (Start .. Line'Last));
      end if;
   end Split;

   --  Calls Each for every line of Text.
   generic
      with procedure Each (Line : String);
   procedure For_Lines (Text : String);

   procedure For_Lines (Text : String) is
      Start : Positive := Text'First;
   begin
      for I in Text'Range loop
         if Text (I) = ASCII.LF then
            Each (Text (Start .. I - 1));
            Start := I + 1;
         end if;
      end loop;
   end For_Lines;

   function Nanoseconds (D : Duration; What : String) return Integer_64 is
   begin
      if D < 0.0 then
         raise Argument_Error with What & " cannot be negative";
      end if;
      return Integer_64 (Long_Float (D) * 1.0E9);
   end Nanoseconds;

   function To_C (Text : String; What : String) return Interfaces.C.char_array is
   begin
      if Ada.Strings.Fixed.Index (Text, String'(1 => ASCII.NUL)) /= 0 then
         raise Argument_Error with What & " contains a NUL character";
      end if;
      return Interfaces.C.To_C (Text);
   end To_C;

   function Remapped_Of (Text : String) return Remapped_Vectors.Vector is
      Result : Remapped_Vectors.Vector;
      procedure One (Line : String) is
         F : Field_Array;
         N : Natural;
      begin
         Split (Line, F, N);
         if N = 4 then
            Result.Append ((Output => F (1) = "out", Port => F (2), Before => F (3), Now => F (4), Kind => F (1)));
         end if;
      end One;
      procedure Each is new For_Lines (One);
   begin
      Each (Text);
      return Result;
   end Remapped_Of;

   function Ports return Component_Vectors.Vector is
      Result : Component_Vectors.Vector;
      Text   : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      procedure One (Line : String) is
         F : Field_Array;
         N : Natural;
      begin
         Split (Line, F, N);
         if N = 3 then
            Result.Append ((Node => F (1), Pid => Natural'Value (To_String (F (2))), Ports => <>, Machine => F (3)));
         elsif N = 5 and then not Result.Is_Empty then
            declare
               Last : Component_Ports := Result.Last_Element;
            begin
               Last.Ports.Append
                 ((Output => F (2) = "out", Declared => F (3), Current => F (4), Ros_Type => F (5),
                   Kind => F (2)));
               Result.Replace_Element (Result.Last_Index, Last);
            end;
         end if;
      end One;
      procedure Each is new For_Lines (One);
   begin
      Check (Integer (Crom.C.Remote_Ports (Text'Access)));
      Each (Taken (Text));
      return Result;
   end Ports;

   function Remap
     (Node       : String;
      Rules      : String;
      When_Ready : Duration := 0.0;
      Timeout    : Duration := 5.0) return Remapped_Vectors.Vector
   is
      Text : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      Wait : constant Integer_64 := Nanoseconds (When_Ready, "When_Ready");
      Limit : constant Integer_64 := Nanoseconds (Timeout, "Timeout");
   begin
      Check
        (Integer
           (Crom.C.Remote_Remap
              (To_C (Node, "the component"), To_C (Rules, "the rules"), Wait, Limit, Text'Access)));
      return Remapped_Of (Taken (Text));
   end Remap;

   function Reset (Node : String; Timeout : Duration := 5.0) return Remapped_Vectors.Vector is
      Text  : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      Limit : constant Integer_64 := Nanoseconds (Timeout, "Timeout");
   begin
      Check (Integer (Crom.C.Remote_Reset (To_C (Node, "the component"), Limit, Text'Access)));
      return Remapped_Of (Taken (Text));
   end Reset;

end Crom.Remote;
