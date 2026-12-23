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

with Crom.Glue;
with Ada.Strings.Fixed;
with Interfaces.C;
with Interfaces.C.Strings;
with Crom.C;
with System;

package body Crom.Remote is

   use Interfaces;
   use type Interfaces.C.size_t;

   type Change_Array is array (Positive range <>) of Crom.C.Remote_Change with Convention => C;
   type Component_Array is array (Positive range <>) of Crom.C.Remote_Component with Convention => C;
   type Port_Array is array (Positive range <>) of Crom.C.Remote_Port with Convention => C;
   function Change_List is new Crom.C.Listed (Crom.C.Remote_Change, Change_Array);
   function Component_List is new Crom.C.Listed (Crom.C.Remote_Component, Component_Array);
   function Port_List is new Crom.C.Listed (Crom.C.Remote_Port, Port_Array);

   function Text (P : Interfaces.C.Strings.chars_ptr) return Unbounded_String is
     (To_Unbounded_String (Interfaces.C.Strings.Value (P)));

   --  Durations as they are: whether they make sense is the core's to say.
   function Nanoseconds (D : Duration) return Integer_64 is (Integer_64 (Long_Float (D) * 1.0E9));

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;

   --  What changed, copied from the core's answer, which is freed.
   function Remapped_Of
     (Answer : System.Address; Changes : System.Address; Count : Interfaces.C.size_t)
      return Remapped_Vectors.Vector
   is
      Result : Remapped_Vectors.Vector;
   begin
      if Count > 0 then
         declare
            Items : constant Change_Array := Change_List (Changes, Natural (Count));
         begin
            for C of Items loop
               Result.Append
                 ((Output => Text (C.Kind) = "out", Port => Text (C.Port), Before => Text (C.Before),
                   Now => Text (C.Now), Kind => Text (C.Kind)));
            end loop;
         end;
      end if;
      Crom.C.Remote_Free (Answer);
      return Result;
   exception
      when others =>
         Crom.C.Remote_Free (Answer);
         raise;
   end Remapped_Of;

   function Ports return Component_Vectors.Vector is
      Result     : Component_Vectors.Vector;
      Answer     : aliased System.Address := System.Null_Address;
      Components : aliased System.Address := System.Null_Address;
      Count      : aliased Interfaces.C.size_t := 0;
   begin
      Check (Integer (Crom.C.Remote_Ports (Answer'Access, Components'Access, Count'Access)));
      begin
         if Count > 0 then
            declare
               Items : constant Component_Array := Component_List (Components, Natural (Count));
            begin
               for C of Items loop
                  declare
                     One : Component_Ports :=
                       (Node => Text (C.Node), Pid => Natural (C.Pid), Ports => <>, Machine => Text (C.Machine));
                  begin
                     if C.Port_Count > 0 then
                        declare
                           Its : constant Port_Array := Port_List (C.Ports, Natural (C.Port_Count));
                        begin
                           for P of Its loop
                              One.Ports.Append
                                ((Output => Text (P.Kind) = "out", Declared => Text (P.Declared),
                                  Current => Text (P.Current), Ros_Type => Text (P.Ros_Type), Kind => Text (P.Kind)));
                           end loop;
                        end;
                     end if;
                     Result.Append (One);
                  end;
               end loop;
            end;
         end if;
      exception
         when others =>
            Crom.C.Remote_Free (Answer);
            raise;
      end;
      Crom.C.Remote_Free (Answer);
      return Result;
   end Ports;

   --  The rules as the C interface takes them, for Remap and Check.
   function Ruled
     (Node       : String;
      Rules      : Rule_Array;
      When_Ready : Duration;
      Timeout    : Duration;
      Checking   : Boolean) return Remapped_Vectors.Vector
   is
      Given   : Crom.C.Remote_Rules (1 .. Rules'Length) :=
        (others => (Interfaces.C.Strings.Null_Ptr, Interfaces.C.Strings.Null_Ptr));
      Answer  : aliased System.Address := System.Null_Address;
      Changes : aliased System.Address := System.Null_Address;
      Count   : aliased Interfaces.C.size_t := 0;
      Status  : Integer;

      procedure Free_Given is
      begin
         for G of Given loop
            Interfaces.C.Strings.Free (G.Port);
            Interfaces.C.Strings.Free (G.Topic);
         end loop;
      end Free_Given;
   begin
      for I in Rules'Range loop
         declare
            Port  : constant String := To_String (Rules (I).Port);
            Topic : constant String := To_String (Rules (I).Topic);
            Into  : Crom.C.Remote_Rule renames Given (I - Rules'First + 1);
         begin
            if Ada.Strings.Fixed.Index (Port & Topic, String'(1 => ASCII.NUL)) /= 0 then
               Free_Given;
               raise Argument_Error with "a rule contains a NUL character";
            end if;
            Into := (Interfaces.C.Strings.New_String (Port), Interfaces.C.Strings.New_String (Topic));
         end;
      end loop;
      declare
         Name   : constant Interfaces.C.char_array := To_C (Node, "the component");
         Array_Of : constant System.Address :=
           (if Given'Length = 0 then System.Null_Address else Given'Address);
      begin
         if Checking then
            Status := Integer
              (Crom.C.Remote_Check
                 (Name, Array_Of, Interfaces.C.size_t (Given'Length), Nanoseconds (When_Ready),
                  Nanoseconds (Timeout), Answer'Access, Changes'Access, Count'Access));
         else
            Status := Integer
              (Crom.C.Remote_Remap
                 (Name, Array_Of, Interfaces.C.size_t (Given'Length), Nanoseconds (When_Ready),
                  Nanoseconds (Timeout), Answer'Access, Changes'Access, Count'Access));
         end if;
      end;
      Free_Given;
      Check (Status);
      return Remapped_Of (Answer, Changes, Count);
   end Ruled;

   function Remap
     (Node       : String;
      Rules      : Rule_Array;
      When_Ready : Duration := 0.0;
      Timeout    : Duration := 5.0) return Remapped_Vectors.Vector
   is (Ruled (Node, Rules, When_Ready, Timeout, Checking => False));

   function Check
     (Node       : String;
      Rules      : Rule_Array;
      When_Ready : Duration := 0.0;
      Timeout    : Duration := 5.0) return Remapped_Vectors.Vector
   is (Ruled (Node, Rules, When_Ready, Timeout, Checking => True));

   function Reset (Node : String; Timeout : Duration := 5.0) return Remapped_Vectors.Vector is
      Answer  : aliased System.Address := System.Null_Address;
      Changes : aliased System.Address := System.Null_Address;
      Count   : aliased Interfaces.C.size_t := 0;
   begin
      Check
        (Integer
           (Crom.C.Remote_Reset
              (To_C (Node, "the component"), Nanoseconds (Timeout), Answer'Access, Changes'Access, Count'Access)));
      return Remapped_Of (Answer, Changes, Count);
   end Reset;

end Crom.Remote;
