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
with Interfaces.C;
with Interfaces.C.Strings;
with Crom.C;

package body Crom.Modes is

   use Interfaces;
   use type Interfaces.C.size_t;
   use type Interfaces.C.Strings.chars_ptr;
   use type System.Address;

   type Chars_Array is array (Positive range <>) of Interfaces.C.Strings.chars_ptr with Convention => C;
   type Event_Array is array (Positive range <>) of Crom.C.Mode_Event with Convention => C;
   function Event_List is new Crom.C.Listed (Crom.C.Mode_Event, Event_Array);

   function Text (P : Interfaces.C.Strings.chars_ptr) return Unbounded_String is
     (if P = Interfaces.C.Strings.Null_Ptr then Null_Unbounded_String
      else To_Unbounded_String (Interfaces.C.Strings.Value (P)));

   function Texts (Items : System.Address; Count : Interfaces.C.size_t) return Text_Vectors.Vector is
      Result : Text_Vectors.Vector;
   begin
      if Count > 0 then
         declare
            List : constant Chars_Array (1 .. Natural (Count)) with Import, Address => Items;
         begin
            for P of List loop
               Result.Append (Interfaces.C.Strings.Value (P));
            end loop;
         end;
      end if;
      return Result;
   end Texts;

   --  A NUL inside the text would cut it short in C without anybody noticing.
   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;

   function Phase_Of (Code : Integer_32) return Phase is
     (case Code is when 1 => Reached, when 2 => Failed, when others => Changing);

   --  The modes asked as Component (Null_Address: of the environment).
   procedure Made (M : in out Modes; Component : System.Address; Machine : String) is
      Handle : aliased System.Address := System.Null_Address;
      Name   : Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      if Machine /= "" then
         Name := Interfaces.C.Strings.New_String (Machine);
      end if;
      declare
         Status : constant Integer := Integer (Crom.C.Modes_Create (Component, Name, Handle'Access));
      begin
         Interfaces.C.Strings.Free (Name);
         Check (Status);
      end;
      if M.Handle /= System.Null_Address then
         Crom.C.Modes_Destroy (M.Handle);
      end if;
      M.Handle := Handle;
   end Made;

   procedure Create (M : in out Modes; Node : Crom.Component'Class; Machine : String := "") is
   begin
      Made (M, Handle_Of (Node), Machine);
   end Create;

   procedure Create (M : in out Modes; Machine : String := "") is
   begin
      Made (M, System.Null_Address, Machine);
   end Create;

   --  The names and what the daemon says, copied from the core's answer, which is freed.
   procedure Looked (M : Modes; Names : out Text_Vectors.Vector; S : out Status; Has : out Boolean) is
      Answer : aliased System.Address := System.Null_Address;
      Said   : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Modes_Status (M.Handle, Answer'Access, Said'Access)));
      declare
         C : constant Crom.C.Mode_Status with Import, Address => Said;
      begin
         Names := Texts (C.Names, C.Name_Count);
         S :=
           (Number => C.Number, Asked => Text (C.Asked), Reached_Mode => Text (C.Reached),
            Now => Phase_Of (C.Phase), Cause => Text (C.Cause), Missing => Texts (C.Missing, C.Missing_Count));
         Has := C.Number /= 0 or else Length (S.Asked) > 0;
      end;
      Crom.C.Modes_Answer_Free (Answer);
   exception
      when others =>
         Crom.C.Modes_Answer_Free (Answer);
         raise;
   end Looked;

   function Names (M : Modes) return Text_Vectors.Vector is
      N   : Text_Vectors.Vector;
      S   : Status;
      Has : Boolean;
   begin
      Looked (M, N, S, Has);
      return N;
   end Names;

   function Current (M : Modes) return String is
      N   : Text_Vectors.Vector;
      S   : Status;
      Has : Boolean;
   begin
      Looked (M, N, S, Has);
      return (if Has then To_String (S.Reached_Mode) else "");
   end Current;

   procedure Get_Status (M : Modes; S : out Status; Has : out Boolean) is
      N : Text_Vectors.Vector;
   begin
      Looked (M, N, S, Has);
   end Get_Status;

   function History (M : Modes; Last : Natural := 20) return Event_Vectors.Vector is
      Result : Event_Vectors.Vector;
      Answer : aliased System.Address := System.Null_Address;
      Events : aliased System.Address := System.Null_Address;
      Count  : aliased Interfaces.C.size_t := 0;
   begin
      Check (Integer (Crom.C.Modes_History (M.Handle, Interfaces.C.size_t (Last), Answer'Access, Events'Access,
                                            Count'Access)));
      if Count > 0 then
         declare
            Items : constant Event_Array := Event_List (Events, Natural (Count));
         begin
            for E of Items loop
               Result.Append
                 ((Wall_Ns => E.Wall_Ns, Domain_Ns => E.Domain_Ns, From => Text (E.From), To => Text (E.To),
                   Cause => Text (E.Cause), How => Phase_Of (E.Phase), Took => Duration (Long_Float (E.Took_Ns) / 1.0E9),
                   Detail => Texts (E.Detail, E.Detail_Count)));
            end loop;
         end;
      end if;
      Crom.C.Modes_Answer_Free (Answer);
      return Result;
   exception
      when others =>
         Crom.C.Modes_Answer_Free (Answer);
         raise;
   end History;

   procedure Set (M : Modes; Mode : String; R : in out Request'Class; Reason : String := "") is
      Handle : aliased System.Address := System.Null_Address;
      Why    : aliased Interfaces.C.char_array := To_C (Reason, "reason");
   begin
      Check
        (Integer
           (Crom.C.Modes_Set
              (M.Handle, To_C (Mode, "mode"), (if Reason = "" then System.Null_Address else Why'Address),
               Handle'Access)));
      if R.Handle /= System.Null_Address then
         Crom.C.Mode_Request_Destroy (R.Handle);
      end if;
      R.Handle := Handle;
   end Set;

   --  Asks the library how a change ended (now, or waiting up to Wait_Ns) and reads it.
   function Said (R : Request; Wait_Ns : Integer_64; Waiting : Boolean) return Outcome is
      Code : aliased Integer_32 := 0;
      Now  : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      Why  : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      How  : aliased Integer_32 := 0;
   begin
      if Waiting then
         Check
           (Integer (Crom.C.Mode_Request_Wait (R.Handle, Wait_Ns, Code'Access, Now'Access, Why'Access, How'Access)));
      else
         Check (Integer (Crom.C.Mode_Request_Outcome (R.Handle, Code'Access, Now'Access, Why'Access, How'Access)));
      end if;
      declare
         Kind   : constant Failure := (if How in 0 .. 4 then Failure'Val (Integer (How)) else Failed);
         Result : constant Outcome :=
           (Ended => Code /= 0, Reached => Code = 1, Now => Text (Now), Why => Text (Why), How => Kind);
      begin
         if Now /= Interfaces.C.Strings.Null_Ptr then
            Crom.C.String_Free (Now);
         end if;
         if Why /= Interfaces.C.Strings.Null_Ptr then
            Crom.C.String_Free (Why);
         end if;
         return Result;
      end;
   end Said;

   function Get_Outcome (R : Request) return Outcome is (Said (R, 0, Waiting => False));

   function Wait (R : Request; Timeout : Duration) return Outcome is
     (Said (R, Crom.C.To_Ns (Timeout), Waiting => True));

   overriding procedure Finalize (M : in out Modes) is
   begin
      if M.Handle /= System.Null_Address then
         Crom.C.Modes_Destroy (M.Handle);
         M.Handle := System.Null_Address;
      end if;
   end Finalize;

   overriding procedure Finalize (R : in out Request) is
   begin
      if R.Handle /= System.Null_Address then
         Crom.C.Mode_Request_Destroy (R.Handle);
         R.Handle := System.Null_Address;
      end if;
   end Finalize;

end Crom.Modes;
