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

with Interfaces.C;
with Interfaces.C.Strings;
with Crom.C;
with Crom.Glue;

package body Crom.Generic_Topics is

   use type System.Address;
   use type Interfaces.C.unsigned_char;
   use type Ada.Streams.Stream_Element;
   use type Ada.Streams.Stream_Element_Offset;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;
   function Type_Definition (Type_Name : String) return String is
      Text : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      Check (Integer (Crom.C.Type_Definition (To_C (Type_Name, "the type"), Text'Access)));
      return Crom.Glue.Taken (Text);
   end Type_Definition;

   function Installed_Types return String is
      Json : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      Check (Integer (Crom.C.Types_Installed (Json'Access)));
      return Crom.Glue.Taken (Json);
   end Installed_Types;

   function Checked (Handle : System.Address; What : String) return System.Address renames Crom.Glue.Checked;

   procedure Connect
     (I : in out Generic_Input; C : in out Component'Class; Topic, Type_Name : String;
      Opt : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := Crom.Glue.To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Connect_In
              (Handle_Of (C), To_C (Topic, "the topic"), To_C (Type_Name, "the type"), C_Opt'Access, Handle'Access)));
      Close (I);
      I.Handle := Handle;
   end Connect;

   procedure Take (I : in out Generic_Input; Data : out Crom.Bytes.Buffer; Available : out Boolean) is
      Where  : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Info   : aliased Crom.C.Sample_Info := (Crom.C.Sample_Info_Size, 0, 0, 0);
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.In_Take (Checked (I.Handle, "input"), Where'Access, Len'Access, Info'Access, Is_One'Access)));
      Available := Is_One /= 0;
      if Available then
         declare
            Lent : constant Ada.Streams.Stream_Element_Array (1 .. Ada.Streams.Stream_Element_Offset (Len))
              with Import, Address => Where;
         begin
            Crom.Bytes.Assign (Data, Lent);
         end;
      end if;
   end Take;

   function Wait (I : in out Generic_Input; Timeout : Duration) return Boolean is
      Updated : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.In_Wait (Checked (I.Handle, "input"), Crom.C.To_Ns (Timeout), Updated'Access)));
      return Updated /= 0;
   end Wait;

   function Has_Writer (I : Generic_Input) return Boolean is
     (Crom.C.In_Has_Writer (Checked (I.Handle, "input")) /= 0);

   procedure Close (I : in out Generic_Input) is
      Handle : constant System.Address := I.Handle;
   begin
      I.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.In_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (I : in out Generic_Input) is
   begin
      Close (I);
   end Finalize;

   procedure Connect
     (O : in out Generic_Output; C : in out Component'Class; Topic, Type_Name : String;
      Opt : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := Crom.Glue.To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Connect_Out
              (Handle_Of (C), To_C (Topic, "the topic"), To_C (Type_Name, "the type"), C_Opt'Access, Handle'Access)));
      Close (O);
      O.Handle := Handle;
   end Connect;

   function Set (O : in out Generic_Output; Data : Ada.Streams.Stream_Element_Array) return Interfaces.Unsigned_64 is
      Seq : aliased Interfaces.Unsigned_64 := 0;
   begin
      if Data'Length < 4 or else Data (Data'First) /= 0 or else Data (Data'First + 1) /= 1 then
         raise Argument_Error with "not a little-endian CDR message (its header)";
      end if;
      Check
        (Integer
           (Crom.C.Out_Set
              (Checked (O.Handle, "output"), Data'Address, Interfaces.C.size_t (Data'Length), Seq'Access)));
      return Seq;
   end Set;

   procedure Close (O : in out Generic_Output) is
      Handle : constant System.Address := O.Handle;
   begin
      O.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Out_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (O : in out Generic_Output) is
   begin
      Close (O);
   end Finalize;

end Crom.Generic_Topics;
