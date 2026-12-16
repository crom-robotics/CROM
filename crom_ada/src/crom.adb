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

with GNAT.Threads;
with System.Address_To_Access_Conversions;
with Crom.C;
with Interfaces.C;
with Interfaces.C.Strings;

package body Crom is

   use type System.Address;
   use type Interfaces.Integer_64;

   ABI_Version : constant := 17;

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
         when 14 => raise Closed_Error with Text;
         when 15 => raise Activity_Error with Text;
         when 16 => raise Mode_Error with Text;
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

   Level_Codes : constant array (Log_Level) of Interfaces.Integer_32 := (10, 20, 30, 40, 50);

   procedure Log (C : in out Component; Level : Log_Level; Message : String) is
   begin
      if C.Handle = System.Null_Address then
         raise Argument_Error with "this component was not created, or was closed";
      end if;
      --  The bytes as they are: the core has the one rule for NUL and what is not UTF-8.
      Check
        (Integer
           (Crom.C.Log_N
              (C.Handle,
               Level_Codes (Level),
               (if Message'Length = 0 then System.Null_Address else Message'Address),
               Interfaces.C.size_t (Message'Length))));
   end Log;

   procedure Log_Debug (C : in out Component; Message : String) is
   begin
      Log (C, Debug, Message);
   end Log_Debug;

   procedure Log_Info (C : in out Component; Message : String) is
   begin
      Log (C, Info, Message);
   end Log_Info;

   procedure Log_Warn (C : in out Component; Message : String) is
   begin
      Log (C, Warn, Message);
   end Log_Warn;

   procedure Log_Error (C : in out Component; Message : String) is
   begin
      Log (C, Error, Message);
   end Log_Error;

   procedure Log_Fatal (C : in out Component; Message : String) is
   begin
      Log (C, Fatal, Message);
   end Log_Fatal;

   procedure Set_Log_Level (C : in out Component; Level : Log_Level) is
   begin
      if C.Handle = System.Null_Address then
         raise Argument_Error with "this component was not created, or was closed";
      end if;
      Check (Integer (Crom.C.Log_Set_Level (C.Handle, Level_Codes (Level))));
   end Set_Log_Level;

   ------------
   -- Cycles --
   ------------

   Day : constant Duration := 86_400.0;

   function To_Ns (D : Duration) return Interfaces.Integer_64 is
     (Interfaces.Integer_64 (Long_Float (D) * 1.0E9));

   function To_Duration (Ns : Interfaces.Integer_64) return Duration is
   begin
      return Duration (Long_Float (Ns) / 1.0E9);
   exception
      when Constraint_Error => return Duration'Last;
   end To_Duration;

   function Open_Handle (I : Any_Input'Class) return System.Address is
   begin
      if I.Handle = System.Null_Address then
         raise Argument_Error with "this input is not connected, or was closed";
      end if;
      return I.Handle;
   end Open_Handle;

   procedure Set_Max_Age (I : in out Any_Input'Class; Max_Age : Duration) is
   begin
      if Max_Age < 0.0 then
         raise Argument_Error with "the largest age of an input cannot be negative";
      end if;
      --  More than this is no contract at all.
      Check (Integer (Crom.C.In_Set_Max_Age (Open_Handle (I), To_Ns (Duration'Min (Max_Age, 3650.0 * Day)))));
   end Set_Max_Age;

   procedure Clear_Max_Age (I : in out Any_Input'Class) is
   begin
      Check (Integer (Crom.C.In_Set_Max_Age (Open_Handle (I), -1)));
   end Clear_Max_Age;

   procedure Watch (Set : in out Input_Set; I : in out Any_Input'Class) is
   begin
      if Set.Count = Set.Items'Last then
         raise Argument_Error with "a cycle takes the picture of at most 32 inputs";
      end if;
      Set.Count := Set.Count + 1;
      Set.Items (Set.Count) := I'Unchecked_Access;
   end Watch;

   --  The period as the library computes it from the hertz (crom_schedule_hz).
   function Hz (Rate : Long_Float) return Schedule is
      Settings : aliased Crom.C.Schedule;
   begin
      Check (Integer (Crom.C.Schedule_Hz (Interfaces.C.double (Rate), Settings'Access)));
      return (Period => To_Duration (Settings.Period_Ns), others => <>);
   end Hz;

   function Number (C : Cycle) return Interfaces.Unsigned_64 is (C.Number);


   function Late (C : Cycle) return Duration is (C.Late);

   function Now (C : Cycle) return Time is ((Ns => C.Now_Ns));

   function Time_Reset (C : Cycle) return Boolean is (C.Reset);

   ----------
   -- Time --
   ----------


   function To_Time (Nanoseconds : Interfaces.Integer_64) return Time is ((Ns => Nanoseconds));
   function Nanoseconds (T : Time) return Interfaces.Integer_64 is (T.Ns);
   function Seconds (T : Time) return Long_Float is (Long_Float (T.Ns) / 1.0E9);

   function To_Time_Span (Nanoseconds : Interfaces.Integer_64) return Time_Span is ((Ns => Nanoseconds));

   function Seconds_Span (Seconds : Long_Float) return Time_Span is
      Ns : aliased Interfaces.Integer_64 := 0;
   begin
      Check (Integer (Crom.C.Ns_From_Seconds (Interfaces.C.double (Seconds), Ns'Access)));
      return (Ns => Ns);
   end Seconds_Span;

   function To_Time_Span (D : Duration) return Time_Span is (Seconds_Span (Long_Float (D)));
   function Nanoseconds (S : Time_Span) return Interfaces.Integer_64 is (S.Ns);
   function Seconds (S : Time_Span) return Long_Float is (Long_Float (S.Ns) / 1.0E9);

   function To_Duration (S : Time_Span) return Duration is
      Value : constant Long_Float := Long_Float (S.Ns) / 1.0E9;
   begin
      if Value >= Long_Float (Duration'Last) then
         return Duration'Last;
      elsif Value <= Long_Float (Duration'First) then
         return Duration'First;
      end if;
      return Duration (Value);
   end To_Duration;

   function "+" (T : Time; S : Time_Span) return Time is ((Ns => Crom.C.Ns_Add (T.Ns, S.Ns)));
   function "-" (T : Time; S : Time_Span) return Time is ((Ns => Crom.C.Ns_Sub (T.Ns, S.Ns)));
   function "-" (A, B : Time) return Time_Span is ((Ns => Crom.C.Ns_Sub (A.Ns, B.Ns)));
   function "+" (A, B : Time_Span) return Time_Span is ((Ns => Crom.C.Ns_Add (A.Ns, B.Ns)));
   function "-" (A, B : Time_Span) return Time_Span is ((Ns => Crom.C.Ns_Sub (A.Ns, B.Ns)));
   function "-" (S : Time_Span) return Time_Span is ((Ns => Crom.C.Ns_Sub (0, S.Ns)));

   function "*" (S : Time_Span; Factor : Long_Float) return Time_Span is
      Ns : aliased Interfaces.Integer_64 := 0;
   begin
      Check (Integer (Crom.C.Ns_Scale (S.Ns, Interfaces.C.double (Factor), Ns'Access)));
      return (Ns => Ns);
   end "*";

   function "<" (A, B : Time) return Boolean is (A.Ns < B.Ns);
   function "<=" (A, B : Time) return Boolean is (A.Ns <= B.Ns);
   function ">" (A, B : Time) return Boolean is (A.Ns > B.Ns);
   function ">=" (A, B : Time) return Boolean is (A.Ns >= B.Ns);
   function "<" (A, B : Time_Span) return Boolean is (A.Ns < B.Ns);
   function "<=" (A, B : Time_Span) return Boolean is (A.Ns <= B.Ns);
   function ">" (A, B : Time_Span) return Boolean is (A.Ns > B.Ns);
   function ">=" (A, B : Time_Span) return Boolean is (A.Ns >= B.Ns);

   procedure Split_Ns
     (Ns : Interfaces.Integer_64; Sec : out Interfaces.Integer_32; Nanosec : out Interfaces.Unsigned_32)
   is
      S : aliased Interfaces.Integer_32 := 0;
      N : aliased Interfaces.Unsigned_32 := 0;
   begin
      Check (Integer (Crom.C.Ns_To_Msg (Ns, S'Access, N'Access)));
      Sec := S;
      Nanosec := N;
   end Split_Ns;

   procedure Split (T : Time; Sec : out Interfaces.Integer_32; Nanosec : out Interfaces.Unsigned_32) is
   begin
      Split_Ns (T.Ns, Sec, Nanosec);
   end Split;

   procedure Split (S : Time_Span; Sec : out Interfaces.Integer_32; Nanosec : out Interfaces.Unsigned_32) is
   begin
      Split_Ns (S.Ns, Sec, Nanosec);
   end Split;

   function To_Time (Sec : Interfaces.Integer_32; Nanosec : Interfaces.Unsigned_32) return Time is
     ((Ns => Crom.C.Ns_From_Msg (Sec, Nanosec)));
   function To_Time_Span (Sec : Interfaces.Integer_32; Nanosec : Interfaces.Unsigned_32) return Time_Span is
     ((Ns => Crom.C.Ns_From_Msg (Sec, Nanosec)));

   procedure Stop (C : in out Cycle) is
   begin
      if C.In_Step then
         Check (Integer (Crom.C.Step_Stop (C.Handle)));
      else
         Check (Integer (Crom.C.Cycle_Stop (C.Handle)));
      end if;
   end Stop;

   procedure Run (Node : in out Component'Class; S : Schedule; Inputs : Input_Set; Report : out Run_Report) is
      use type Interfaces.Integer_32;
      Handles  : aliased array (Inputs.Items'Range) of System.Address := (others => System.Null_Address);
      Count    : constant Interfaces.C.size_t := Interfaces.C.size_t (Inputs.Count);
      Settings : aliased Crom.C.Schedule;
      Handle   : aliased System.Address := System.Null_Address;
      Tick     : aliased Crom.C.Tick := (0, 0, 0, 0, 0, 0);
      Result   : aliased Crom.C.Run_Report := (0, 0, 0, 0, 0, 0, 0, 0, 0);
   begin
      --  Whether it makes sense is the library's to say (crom_schedule_check, below).
      Settings :=
        (Period_Ns      => To_Ns (S.Period),
         Deadline_Ns    => To_Ns (S.Deadline),
         Max_Cycles     => Interfaces.Unsigned_64 (S.Max_Cycles),
         Handle_Signals => Boolean'Pos (S.Handle_Signals),
         Pin_Cpu        => Boolean'Pos (S.Cpu >= 0),
         Realtime       => Realtime_Mode'Pos (S.Realtime),
         Cpu            => Interfaces.Unsigned_32 (Integer'Max (S.Cpu, 0)),
         Start_State    => 0,
         Managed        => 0,
         On_Miss        => Miss'Pos (S.On_Miss),
         Miss_After     => Interfaces.Unsigned_32 (S.Miss_After),
         Miss_Within    => Interfaces.Unsigned_32 (S.Miss_Within),
         On_Stale       => Miss'Pos (S.On_Stale),
         Stale_After    => Interfaces.Unsigned_32 (S.Stale_After),
         Budget_Ns      => To_Ns (S.Budget),
         Stuck_After_Ns => To_Ns (S.Stuck_After),
         On_Stuck       => Stuck_Mode'Pos (S.On_Stuck));
      Check (Integer (Crom.C.Schedule_Check (Settings'Access)));
      for Index in 1 .. Inputs.Count loop
         Handles (Index) := Open_Handle (Inputs.Items (Index).all);
      end loop;
      Check_Library;
      if Node.Handle = System.Null_Address then
         raise Argument_Error with "this component was not created, or was closed";
      end if;
      Check (Integer (Crom.C.Cycle_Create (Node.Handle, Settings'Access, Handle'Access)));
      begin
         loop
            Check (Integer (Crom.C.Cycle_Begin (Handle, Handles'Address, Count, Tick'Access)));
            exit when Tick.Kind = Crom.C.Tick_Stop;
            if Tick.Kind = Crom.C.Tick_Step then
               declare
                  Context : Cycle :=
                    (Handle  => Handle,
                     In_Step => False,
                     Number  => Tick.Cycle,
                     Now_Ns  => Tick.Now_Ns,
                     Late    => To_Duration (Tick.Late_Ns),
                     Reset   => Tick.Time_Reset /= 0);
                  Ignored : Interfaces.C.int;
               begin
                  Step (Context);
                  Check (Integer (Crom.C.Cycle_End (Handle, Handles'Address, Count)));
               exception
                  when others =>
                     --  The inputs follow their topics again, whatever the step did.
                     Ignored := Crom.C.Cycle_End (Handle, Handles'Address, Count);
                     raise;
               end;
            end if;
         end loop;
         Check (Integer (Crom.C.Cycle_Report (Handle, Result'Access)));
      exception
         when others =>
            Crom.C.Cycle_Destroy (Handle);
            raise;
      end;
      Crom.C.Cycle_Destroy (Handle);
      Report :=
        (Reason            => Stop_Reason'Val (Integer (Result.Stop)),
         Steps             => Result.Steps,
         Held              => Result.Held,
         Deadline_Misses   => Result.Deadline_Misses,
         Skipped           => Result.Skipped,
         Max_Step          => To_Duration (Result.Max_Step_Ns),
         Max_Late          => To_Duration (Result.Max_Late_Ns),
         Realtime_Priority => Natural (Integer'Max (Integer (Result.Realtime), 0)),
         Budget_Overruns   => Result.Budget_Overruns);
   end Run;

   procedure Run_Alone (Node : in out Component'Class; S : Schedule; Report : out Run_Report) is
      procedure Run_It is new Run (Step);
      Nothing : Input_Set;
   begin
      Run_It (Node, S, Nothing, Report);
   end Run_Alone;

   procedure Start (S : in out Span; C : Cycle'Class; Name : String) is
   begin
      if Name'Length = 0 then
         raise Argument_Error with "the name of a span cannot be empty";
      end if;
      for Ch of Name loop
         if Ch = ASCII.NUL then
            raise Argument_Error with "the name of a span contains a NUL character";
         end if;
      end loop;
      --  One span at a time: starting again ends the one in progress.
      Finish (S);
      S.Length := Natural'Min (Name'Length, S.Name'Length);
      S.Name (1 .. S.Length) := Name (Name'First .. Name'First + S.Length - 1);
      S.Handle := C.Handle;
      S.In_Step := C.In_Step;
      S.Start_Ns := Crom.C.Monotonic_Ns;
   end Start;

   procedure Finish (S : in out Span) is
      Handle  : constant System.Address := S.Handle;
      Ignored : Interfaces.C.int;
   begin
      S.Handle := System.Null_Address;
      if Handle /= System.Null_Address and then S.In_Step then
         Ignored :=
           Crom.C.Step_Trace (Handle, Interfaces.C.To_C (S.Name (1 .. S.Length)), S.Start_Ns, Crom.C.Monotonic_Ns);
      elsif Handle /= System.Null_Address then
         Ignored :=
           Crom.C.Cycle_Trace
             (Handle, Interfaces.C.To_C (S.Name (1 .. S.Length)), S.Start_Ns, Crom.C.Monotonic_Ns);
      end if;
   end Finish;

   overriding procedure Finalize (S : in out Span) is
   begin
      Finish (S);
   exception
      when others => null;
   end Finalize;

   function Shutdown_Requested return Boolean is
      use type Interfaces.C.unsigned_char;
   begin
      return Crom.C.Shutdown_Requested /= 0;
   end Shutdown_Requested;

   procedure Request_Shutdown is
   begin
      Crom.C.Shutdown_Request;
   end Request_Shutdown;

   procedure Clear_Shutdown is
   begin
      Crom.C.Shutdown_Clear;
   end Clear_Shutdown;

   ----------------
   -- Life cycle --

   Transition_Codes : constant array (Transition) of Interfaces.Integer_32 :=
     (Configure => 1, Cleanup => 2, Activate => 3, Deactivate => 4, Shutdown => 5, Error => 60);

   function State (C : Component) return Lifecycle_State is
      Now : aliased Interfaces.Integer_32 := 0;
   begin
      Check (Integer (Crom.C.Component_State (Handle_Of (C), Now'Access)));
      case Now is
         when 1 => return Unconfigured;
         when 2 => return Inactive;
         when 3 => return Active;
         when 4 => return Finalized;
         when others => raise Internal_Error with "unknown state" & Interfaces.Integer_32'Image (Now);
      end case;
   end State;

   procedure Follow (C : in out Component; Leader : Component'Class) is
   begin
      Check (Integer (Crom.C.Component_Follow (Handle_Of (C), Handle_Of (Leader))));
   end Follow;

   package Code_Pointers is new System.Address_To_Access_Conversions (Transition_Code);

   procedure Fail_Transition (Error : Ada.Exceptions.Exception_Occurrence) is
      Text : constant String :=
        Ada.Exceptions.Exception_Name (Error) & ": " & Ada.Exceptions.Exception_Message (Error);
      Safe : String := Text;
      Ignored : Interfaces.C.int;
   begin
      --  A NUL would cut it short in C.
      for Ch of Safe loop
         if Ch = ASCII.NUL then
            Ch := ' ';
         end if;
      end loop;
      Ignored := Crom.C.Transition_Fail (Interfaces.C.To_C (Safe));
   end Fail_Transition;

   --  Called by the library: an exception does not cross it. It is a failure, not a
   --  refusal: the core is told, and the run that drives the transition ends with it.
   function Call_Code (Context : System.Address; T : Interfaces.Integer_32) return Interfaces.C.C_bool
     with Convention => C;

   function Call_Code (Context : System.Address; T : Interfaces.Integer_32) return Interfaces.C.C_bool is
      use type Interfaces.Integer_32;
      Code    : constant Code_Pointers.Object_Pointer := Code_Pointers.To_Pointer (Context);
      --  It may come from a thread the core made (a loop): one the Ada run time knows.
      Ignored : constant System.Address := GNAT.Threads.Register_Thread;
   begin
      for Kind in Transition loop
         if Transition_Codes (Kind) = T then
            return Interfaces.C.C_bool (Code.Handler.On_Transition (Kind));
         end if;
      end loop;
      return Interfaces.C.False;
   exception
      when Error : others =>
         Fail_Transition (Error);
         return Interfaces.C.False;
   end Call_Code;

   procedure Follow_With
     (C : in out Component; Leader : Component'Class; Handler : not null access Transition_Handler'Class)
   is
      Previous : constant Transition_Code := C.Code;
   begin
      C.Code := (Handler => Handler.all'Unchecked_Access, Owner => Handle_Of (C));
      Check
        (Integer
           (Crom.C.Component_Follow_With
              (Handle_Of (C), Handle_Of (Leader), Call_Code'Access, C.Code'Address)));
   exception
      when others =>
         C.Code := Previous;
         raise;
   end Follow_With;

   function Make (C : in out Component; T : Transition; Code : access Transition_Code) return Boolean is
      Made : aliased Interfaces.C.C_bool := Interfaces.C.False;
   begin
      Check
        (Integer
           (Crom.C.Component_Transition
              (Handle_Of (C), Transition_Codes (T), (if Code = null then null else Call_Code'Access),
               (if Code = null then System.Null_Address else Code.all'Address), Made'Access)));
      return Boolean (Made);
   end Make;

   function Make_Transition (C : in out Component; T : Transition) return Boolean is
   begin
      return Make (C, T, null);
   end Make_Transition;

   function Make_Transition
     (C : in out Component; T : Transition; Handler : not null access Transition_Handler'Class) return Boolean
   is
      Code : aliased Transition_Code := (Handler => Handler.all'Unchecked_Access, Owner => Handle_Of (C));
   begin
      return Make (C, T, Code'Access);
   end Make_Transition;

   function Handle_Of (C : Component'Class) return System.Address is
   begin
      if C.Handle = System.Null_Address then
         raise Argument_Error with "the component was not created, or was closed";
      end if;
      return C.Handle;
   end Handle_Of;

   procedure Start (R : in out Rate; Hz : Long_Float) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Rate_Create_Hz (Interfaces.C.double (Hz), Handle'Access)));
      Finalize (R);
      R.Handle := Handle;
   end Start;

   procedure Sleep (R : in out Rate) is
   begin
      if R.Handle = System.Null_Address then
         raise Argument_Error with "the rate was not started";
      end if;
      Check (Integer (Crom.C.Rate_Sleep (R.Handle)));
   end Sleep;

   function Missed (R : Rate) return Natural is
     (Natural (Interfaces.Unsigned_64'Min (Crom.C.Rate_Missed (R.Handle),
                                           Interfaces.Unsigned_64 (Natural'Last))));

   overriding procedure Finalize (R : in out Rate) is
   begin
      if R.Handle /= System.Null_Address then
         Crom.C.Rate_Destroy (R.Handle);
         R.Handle := System.Null_Address;
      end if;
   end Finalize;

   procedure Start (T : in out Throttle; Period : Duration) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Throttle_Create (To_Ns (Period), Handle'Access)));
      Finalize (T);
      T.Handle := Handle;
   end Start;

   function Allow (T : Throttle) return Boolean is
     (T.Handle /= System.Null_Address and then Interfaces.C."/=" (Crom.C.Throttle_Allow (T.Handle), 0));

   overriding procedure Finalize (T : in out Throttle) is
   begin
      if T.Handle /= System.Null_Address then
         Crom.C.Throttle_Destroy (T.Handle);
         T.Handle := System.Null_Address;
      end if;
   end Finalize;


end Crom;
