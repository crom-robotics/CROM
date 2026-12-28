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


with System.Address_To_Access_Conversions;

package body Crom.Glue is

   use type System.Address;

   function To_C (Text : String; What : String) return Interfaces.C.char_array is
   begin
      for Ch of Text loop
         if Ch = ASCII.NUL then
            raise Argument_Error with What & " contains a NUL character";
         end if;
      end loop;
      return Interfaces.C.To_C (Text);
   end To_C;

   function Taken (P : Interfaces.C.Strings.chars_ptr) return String is
      use type Interfaces.C.Strings.chars_ptr;
   begin
      if P = Interfaces.C.Strings.Null_Ptr then
         return "";
      end if;
      declare
         Said : constant String := Interfaces.C.Strings.Value (P);
      begin
         Crom.C.String_Free (P);
         return Said;
      end;
   end Taken;

   function To_C (Opt : Options) return Crom.C.Options is
   begin
      return
        (Size            => Crom.C.Options_Size,
         Capacity        => Interfaces.C.size_t (Opt.Capacity),
         Max_Readers     => Interfaces.Unsigned_32 (Opt.Max_Readers),
         Depth           => Interfaces.Unsigned_32 (Opt.Depth),
         Reliable        => Boolean'Pos (Opt.Reliable),
         Transient_Local => Boolean'Pos (Opt.Transient_Local),
         Local           => Boolean'Pos (Opt.Local),
         History         => Interfaces.Unsigned_32 (Opt.History),
         Wait_Free       => Interfaces.Unsigned_32 (Opt.Wait_Free_Readers),
         Fixed           => Boolean'Pos (Opt.Fixed),
         Integrity       => Boolean'Pos (Opt.Integrity),
         Valid_For_Ns    => Interfaces.Unsigned_64 (Lasting (Opt.Valid_For, "options: valid_for")),
         Wait_Free_Reads => Boolean'Pos (Opt.Wait_Free));
   end To_C;

   function Lasting (D : Duration; What : String) return Interfaces.Integer_64 is
      Ns : aliased Interfaces.Integer_64 := 0;
   begin
      Check (Integer (Crom.C.Duration_Ns (Interfaces.C.double (D), To_C (What, "what"), Ns'Access)));
      return Ns;
   end Lasting;

   function To_Duration (Ns : Interfaces.Integer_64) return Duration is
   begin
      return Duration (Long_Float (Ns) / 1.0E9);
   exception
      when Constraint_Error => return Duration'Last;
   end To_Duration;

   function To_Report (R : Crom.C.Run_Report) return Run_Report is
      use type Interfaces.C.char;
      Last : Natural := 0;
   begin
      --  Up to its NUL, which the core always writes.
      for Index in R.Name'Range loop
         exit when R.Name (Index) = Interfaces.C.nul;
         Last := Last + 1;
      end loop;
      return
        (Name              =>
           Ada.Strings.Unbounded.To_Unbounded_String
             (if Last = 0 then "" else Interfaces.C.To_Ada (R.Name (0 .. Interfaces.C.size_t (Last - 1)), False)),
         Reason            => Stop_Reason'Val (Integer (R.Stop)),
         Steps             => R.Steps,
         Held              => R.Held,
         Deadline_Misses   => R.Deadline_Misses,
         Skipped           => R.Skipped,
         Max_Step          => To_Duration (R.Max_Step_Ns),
         Max_Late          => To_Duration (R.Max_Late_Ns),
         Realtime_Priority => Natural (Integer'Max (Integer (R.Realtime), 0)),
         Budget_Overruns   => R.Budget_Overruns,
         Allocations       => R.Allocations,
         Withheld          => R.Withheld);
   end To_Report;

   function Checked (Handle : System.Address; What : String) return System.Address is
   begin
      if Handle = System.Null_Address then
         raise Argument_Error with "this " & What & " is not connected, or was closed";
      end if;
      return Handle;
   end Checked;

   function Encoded (M : Message) return Ada.Streams.Stream_Element_Array is
      Measure : Crom.CDR.Writer;
   begin
      Crom.CDR.Open (Measure, System.Null_Address, 0);
      Encode (M, Measure);
      declare
         Bytes : aliased Ada.Streams.Stream_Element_Array
           (1 .. Ada.Streams.Stream_Element_Offset (Crom.CDR.Size (Measure)));
         W     : Crom.CDR.Writer;
      begin
         Crom.CDR.Open (W, Bytes'Address, Bytes'Length);
         Encode (M, W);
         return Bytes;
      end;
   end Encoded;

   procedure Decoded (Data : System.Address; Len : Interfaces.C.size_t; M : out Message) is
      R : Crom.CDR.Reader;
   begin
      Crom.CDR.Open (R, Data, Natural (Len));
      Decode (M, R);
   end Decoded;

   procedure Keep (Code : in out Callback_Code'Class; Error : Ada.Exceptions.Exception_Occurrence) is
   begin
      if not Code.Failed then
         Code.Failed := True;
         Ada.Exceptions.Save_Occurrence (Code.Failure, Error);
      end if;
   end Keep;

   procedure Reraise (Code : Callback_Code'Class) is
   begin
      if Code.Failed then
         Ada.Exceptions.Reraise_Occurrence (Code.Failure);
      end if;
   end Reraise;

   package Answer_Codes is new System.Address_To_Access_Conversions (Answer_Code'Class);
   package Decide_Codes is new System.Address_To_Access_Conversions (Decide_Code'Class);
   package Decode_Codes is new System.Address_To_Access_Conversions (Decode_Code'Class);

   type Decode_Access is access function
     (Data : System.Address; Len : Interfaces.C.size_t; Info : access constant Crom.C.Sample_Info;
      User : System.Address) return Interfaces.C.int
     with Convention => C;

   function In_Drain_Each
     (Input : System.Address; Decode : Decode_Access; User : System.Address; Count : access Interfaces.C.size_t)
      return Interfaces.C.int
     with Import, Convention => C, External_Name => "crom_in_drain_each";

   function On_Decode_C
     (Data : System.Address; Len : Interfaces.C.size_t; Info : access constant Crom.C.Sample_Info;
      User : System.Address) return Interfaces.C.int
     with Convention => C;

   --  No exception crosses into C: one the code let out refuses the sample.
   function On_Decode_C
     (Data : System.Address; Len : Interfaces.C.size_t; Info : access constant Crom.C.Sample_Info;
      User : System.Address) return Interfaces.C.int
   is
      Code : constant Decode_Codes.Object_Pointer := Decode_Codes.To_Pointer (User);
   begin
      return Code.Decode (Data, Len, Info.all);
   exception
      when Error : others =>
         Keep (Code.all, Error);
         return Status_Message;
   end On_Decode_C;

   function Drain_Each (Input : System.Address; Code : in out Decode_Code'Class) return Natural is
      Count  : aliased Interfaces.C.size_t := 0;
      Status : constant Interfaces.C.int := In_Drain_Each (Input, On_Decode_C'Access, Code'Address, Count'Access);
   begin
      Reraise (Code);
      Check (Integer (Status));
      return Natural (Count);
   end Drain_Each;

   type Answer_Access is access function
     (User : System.Address; Data : System.Address; Len : Interfaces.C.size_t; Reply : System.Address)
      return Interfaces.C.int
     with Convention => C;

   type Decide_Access is access function
     (User : System.Address; Data : System.Address; Len : Interfaces.C.size_t; Take : access Interfaces.C.C_bool)
      return Interfaces.C.int
     with Convention => C;

   function Server_Serve
     (Server : System.Address; Answer : Answer_Access; User : System.Address; Served : System.Address;
      Error  : System.Address) return Interfaces.C.int
     with Import, Convention => C, External_Name => "crom_server_serve";

   function Action_Server_Accept
     (Server : System.Address; Decide : Decide_Access; User : System.Address; Taken : access Interfaces.C.C_bool;
      Error  : System.Address) return Interfaces.C.int
     with Import, Convention => C, External_Name => "crom_action_server_accept";

   function On_Answer_C
     (User : System.Address; Data : System.Address; Len : Interfaces.C.size_t; Reply : System.Address)
      return Interfaces.C.int
     with Convention => C;

   --  No exception crosses into C: one the code let out is a failure.
   function On_Answer_C
     (User : System.Address; Data : System.Address; Len : Interfaces.C.size_t; Reply : System.Address)
      return Interfaces.C.int
   is
      Code : constant Answer_Codes.Object_Pointer := Answer_Codes.To_Pointer (User);
   begin
      return Code.Answer (Data, Len, Reply);
   exception
      when Error : others =>
         Keep (Code.all, Error);
         return Status_Failed;
   end On_Answer_C;

   function On_Decide_C
     (User : System.Address; Data : System.Address; Len : Interfaces.C.size_t; Take : access Interfaces.C.C_bool)
      return Interfaces.C.int
     with Convention => C;

   function On_Decide_C
     (User : System.Address; Data : System.Address; Len : Interfaces.C.size_t; Take : access Interfaces.C.C_bool)
      return Interfaces.C.int
   is
      Code   : constant Decide_Codes.Object_Pointer := Decide_Codes.To_Pointer (User);
      Wanted : Boolean := False;
      Status : Interfaces.C.int;
   begin
      Status := Code.Decide (Data, Len, Wanted);
      Take.all := Interfaces.C.C_bool (Wanted);
      return Status;
   exception
      when Error : others =>
         Keep (Code.all, Error);
         return Status_Failed;
   end On_Decide_C;

   procedure Serve (Server : System.Address; Code : in out Answer_Code'Class) is
      Status : constant Interfaces.C.int :=
        Server_Serve (Server, On_Answer_C'Access, Code'Address, System.Null_Address, System.Null_Address);
   begin
      Reraise (Code);
      Check (Integer (Status));
   end Serve;

   function Accept_Goal (Server : System.Address; Code : access Decide_Code'Class) return Boolean is
      Taken  : aliased Interfaces.C.C_bool := Interfaces.C.C_bool (False);
      Status : Interfaces.C.int;
   begin
      if Code = null then
         Status := Action_Server_Accept (Server, null, System.Null_Address, Taken'Access, System.Null_Address);
      else
         Status := Action_Server_Accept (Server, On_Decide_C'Access, Code.all'Address, Taken'Access, System.Null_Address);
         Reraise (Code.all);
      end if;
      Check (Integer (Status));
      return Boolean (Taken);
   end Accept_Goal;

   package News_Codes is new System.Address_To_Access_Conversions (News_Code'Class);

   type News_Access is access procedure (Data : System.Address; Len : Interfaces.C.size_t; User : System.Address)
     with Convention => C;

   function Action_Client_Ask
     (Client : System.Address; Goal : System.Address; Len : Interfaces.C.size_t; Timeout_Ns : Interfaces.Integer_64;
      News   : News_Access; User : System.Address; Status : access Interfaces.Integer_32;
      Result : access System.Address; Result_Len : access Interfaces.C.size_t; Error : System.Address)
      return Interfaces.C.int
     with Import, Convention => C, External_Name => "crom_action_client_ask";

   procedure On_News_C (Data : System.Address; Len : Interfaces.C.size_t; User : System.Address)
     with Convention => C;

   --  No exception crosses into C: the first is kept, and the news after it are not given.
   procedure On_News_C (Data : System.Address; Len : Interfaces.C.size_t; User : System.Address) is
      Code : constant News_Codes.Object_Pointer := News_Codes.To_Pointer (User);
   begin
      if not Code.Failed then
         Code.Heard (Data, Len);
      end if;
   exception
      when Error : others =>
         Keep (Code.all, Error);
   end On_News_C;

   function Ask_With_News
     (Client : System.Address; Goal : System.Address; Len : Interfaces.C.size_t; Timeout_Ns : Interfaces.Integer_64;
      Code   : in out News_Code'Class; Status : access Interfaces.Integer_32; Result : access System.Address;
      Result_Len : access Interfaces.C.size_t) return Interfaces.C.int
   is
   begin
      return Action_Client_Ask
          (Client, Goal, Len, Timeout_Ns, On_News_C'Access, Code'Address, Status, Result, Result_Len,
           System.Null_Address);
   end Ask_With_News;

end Crom.Glue;
