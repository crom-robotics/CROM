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

with Ada.Calendar;
with Ada.Calendar.Conversions;
with Crom.C;
with Interfaces.C;
with Interfaces.C.Strings;

package body Crom is

   use type System.Address;
   use type Interfaces.Integer_64;
   use type Ada.Real_Time.Time;
   use type Ada.Real_Time.Time_Span;

   ABI_Version : constant := 1;

   procedure Check (Status : Integer) is
      Text : constant String := Interfaces.C.Strings.Value (Crom.C.Last_Error);
   begin
      case Status is
         when 0 => null;
         when 1 => raise Argument_Error with Text;
         when 2 => raise Name_Error with Text;
         when 3 => raise Domain_Error with Text;
         when 4 => raise Type_Error with Text;
         when 5 => raise Type_Mismatch_Error with Text;
         when 6 => raise Too_Large_Error with Text;
         when 7 => raise Message_Error with Text;
         when 8 => raise Shm_Error with Text;
         when 9 => raise IO_Error with Text;
         when others => raise Internal_Error with Text;
      end case;
   end Check;

   --  The library in use must speak the interface this binding was written for.
   procedure Check_Library is
      use type Interfaces.C.unsigned;
   begin
      if Crom.C.Abi_Version /= ABI_Version then
         raise Internal_Error with
           "libcrom_c implements interface" & Interfaces.C.unsigned'Image (Crom.C.Abi_Version)
           & ", but this program was built for interface" & Integer'Image (ABI_Version);
      end if;
   end Check_Library;

   --  A NUL inside the text would cut it short in C without anybody noticing.
   function To_C (Text : String; What : String) return Interfaces.C.char_array is
   begin
      for Ch of Text loop
         if Ch = ASCII.NUL then
            raise Argument_Error with What & " contains a NUL character";
         end if;
      end loop;
      return Interfaces.C.To_C (Text);
   end To_C;

   function Age (Info : Sample_Info) return Duration is
      Now : constant Interfaces.Integer_64 :=
        Interfaces.Integer_64 (Ada.Calendar.Conversions.To_Unix_Nano_Time (Ada.Calendar.Clock));
   begin
      if Now <= Info.Stamp_Ns then
         return 0.0;
      end if;
      return Duration (Long_Float (Now - Info.Stamp_Ns) / 1.0E9);
   exception
      when Constraint_Error => return Duration'Last;
   end Age;

   procedure Create (C : in out Component; Name : String; Namespace : String := "/") is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check_Library;
      Close (C);
      Check
        (Integer
           (Crom.C.Component_Create
              (To_C (Name, "the name"), To_C (Namespace, "the namespace"), Handle'Access)));
      C.Handle := Handle;
   end Create;

   procedure Create_In
     (C         : in out Component;
      Name      : String;
      Namespace : String;
      Domain_Id : Natural;
      Shm_Dir   : String := "")
   is
      Handle : aliased System.Address := System.Null_Address;
      Dir    : aliased Interfaces.C.char_array := To_C (Shm_Dir, "the directory");
   begin
      Check_Library;
      Close (C);
      Check
        (Integer
           (Crom.C.Component_Create_In
              (To_C (Name, "the name"), To_C (Namespace, "the namespace"),
               Interfaces.Unsigned_32 (Domain_Id),
               (if Shm_Dir = "" then System.Null_Address else Dir'Address),
               Handle'Access)));
      C.Handle := Handle;
   exception
      when Constraint_Error =>
         raise Domain_Error with "invalid domain id" & Natural'Image (Domain_Id);
   end Create_In;

   procedure Close (C : in out Component) is
      Handle : constant System.Address := C.Handle;
   begin
      C.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Component_Destroy (Handle);
      end if;
   end Close;

   function Is_Open (C : Component) return Boolean is (C.Handle /= System.Null_Address);

   overriding procedure Finalize (C : in out Component) is
   begin
      Close (C);
   exception
      when Error : others =>
         --  Nothing may escape a finalization.
         pragma Unreferenced (Error);
         null;
   end Finalize;

   function Handle_Of (C : Component'Class) return System.Address is
   begin
      if C.Handle = System.Null_Address then
         raise Argument_Error with "the component was not created, or was closed";
      end if;
      return C.Handle;
   end Handle_Of;

   procedure Start (R : in out Rate; Hz : Long_Float) is
   begin
      --  Written so that NaN fails the test too.
      if not (Hz > 0.0) or else not (Hz <= 1.0E9) then
         raise Argument_Error with "a rate must be a positive number of hertz, at most 1e9";
      end if;
      R.Period := Ada.Real_Time.Nanoseconds (Integer'Max (1, Integer (1.0E9 / Hz)));
      R.Next := Ada.Real_Time.Clock + R.Period;
      R.Missed := 0;
   end Start;

   procedure Sleep (R : in out Rate) is
      Now : constant Ada.Real_Time.Time := Ada.Real_Time.Clock;
   begin
      if R.Period = Ada.Real_Time.Time_Span_Zero then
         raise Argument_Error with "the rate was not started";
      end if;
      if Now >= R.Next then
         R.Missed := R.Missed + Natural ((Now - R.Next) / R.Period) + 1;
         R.Next := Now + R.Period;
         return;
      end if;
      delay until R.Next;
      R.Next := R.Next + R.Period;
   end Sleep;

   function Missed (R : Rate) return Natural is (R.Missed);


end Crom;
