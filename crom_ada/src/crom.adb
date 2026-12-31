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

with Ada.Unchecked_Deallocation;
with Crom.Activities;
with Crom.Glue;
with GNAT.Threads;
with System.Address_To_Access_Conversions;
with Crom.C;
with Interfaces.C;
with Interfaces.C.Strings;

package body Crom is

   use type System.Address;
   use type Interfaces.Integer_64;

   -------------
   -- Anchors --
   -------------

   --  The object an anchor is part of, and what names it: freed by the last of them.
   protected type Anchor_Cell is
      procedure Hold;
      procedure Release (Last : out Boolean);
      procedure Kill;
      function Is_Alive return Boolean;
   private
      Users : Natural := 1;
      Gone  : Boolean := False;
   end Anchor_Cell;

   protected body Anchor_Cell is
      procedure Hold is
      begin
         Users := Users + 1;
      end Hold;

      procedure Release (Last : out Boolean) is
      begin
         Users := Users - 1;
         Last := Users = 0;
      end Release;

      procedure Kill is
      begin
         Gone := True;
      end Kill;

      function Is_Alive return Boolean is (not Gone);
   end Anchor_Cell;

   procedure Free is new Ada.Unchecked_Deallocation (Anchor_Cell, Anchor_Access);

   procedure Drop (Cell : in out Anchor_Access) is
      Last : Boolean;
   begin
      if Cell /= null then
         Cell.Release (Last);
         if Last then
            Free (Cell);
         end if;
         Cell := null;
      end if;
   end Drop;

   overriding procedure Finalize (A : in out Anchor) is
   begin
      if A.Cell /= null then
         A.Cell.Kill;
         Drop (A.Cell);
      end if;
   end Finalize;

   overriding procedure Adjust (R : in out Anchor_Ref) is
   begin
      if R.Cell /= null then
         R.Cell.Hold;
      end if;
   end Adjust;

   overriding procedure Finalize (R : in out Anchor_Ref) is
   begin
      Drop (R.Cell);
   end Finalize;

   function Held (A : in out Anchor'Class) return Anchor_Ref is
   begin
      if A.Cell = null then
         A.Cell := new Anchor_Cell;
      end if;
      A.Cell.Hold;
      return (Ada.Finalization.Controlled with Cell => A.Cell);
   end Held;

   function Alive (R : Anchor_Ref) return Boolean is (R.Cell /= null and then R.Cell.Is_Alive);

   --  The interface this binding is written for (Aud-23): a library 1.M, M >= 0, speaks it.
   ABI_Major : constant := 1;
   ABI_Minor : constant := 15;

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
         when 11 => raise Unanswered_Error with Text;
         when 12 => raise Would_Block_Error with Text;
         when 13 => raise Transform_Error with Text;
         when 14 => raise Closed_Error with Text;
         when 15 => raise Activity_Error with Text;
         when 16 => raise Mode_Error with Text;
         when 17 => raise Poisoned_Error with Text;
         when 18 => raise Lost_Error with Text;
         when others => raise Internal_Error with Text;
      end case;
   end Check;

   --  The library in use must speak the interface this binding was written for.
   procedure Check_Library is
      use type Interfaces.C.unsigned;
   begin
      if Crom.C.Abi_Major /= ABI_Major or else Natural (Crom.C.Abi_Minor) + 1 <= ABI_Minor then
         raise Internal_Error with
           "libcrom_c implements interface" & Interfaces.C.unsigned'Image (Crom.C.Abi_Major) & "."
           & Interfaces.C.unsigned'Image (Crom.C.Abi_Minor) & ", but this program was built for interface"
           & Integer'Image (ABI_Major) & "." & Integer'Image (ABI_Minor);
      end if;
      --  The defaults of a connection are the core's (D-118): Default_Options says them too.
      declare
         use type Interfaces.Unsigned_32;
         use type Interfaces.Unsigned_64;
         use type Interfaces.C.size_t;
         use type Interfaces.C.unsigned_char;
         Core : aliased Crom.C.Options;
         D    : Options renames Default_Options;
         function B (V : Interfaces.C.unsigned_char) return Boolean is (V /= 0);
      begin
         Check (Integer (Crom.C.Options_Default (Core'Access)));
         if Core.Capacity /= Interfaces.C.size_t (D.Capacity)
           or else Core.Max_Readers /= Interfaces.Unsigned_32 (D.Max_Readers)
           or else Core.Depth /= Interfaces.Unsigned_32 (D.Depth)
           or else B (Core.Reliable) /= D.Reliable
           or else B (Core.Transient_Local) /= D.Transient_Local
           or else B (Core.Local) /= D.Local
           or else Core.History /= Interfaces.Unsigned_32 (D.History)
           or else Core.Wait_Free /= Interfaces.Unsigned_32 (D.Wait_Free_Readers)
           or else B (Core.Fixed) /= D.Fixed
           or else B (Core.Integrity) /= D.Integrity
           or else Core.Valid_For_Ns /= 0 or else D.Valid_For /= 0.0
           or else B (Core.Wait_Free_Reads) /= D.Wait_Free
         then
            raise Internal_Error with "Crom.Default_Options are not the defaults of libcrom_c";
         end if;
      end;
   end Check_Library;

   --  A NUL inside the text would cut it short in C without anybody noticing.
   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;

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

   function Name (C : Component) return String is
     (Interfaces.C.Strings.Value (Crom.C.Component_Name (C.Handle)));

   function Namespace (C : Component) return String is
     (Interfaces.C.Strings.Value (Crom.C.Component_Namespace (C.Handle)));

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

   procedure Log (Level : Log_Level; Message : String) is
   begin
      --  A null component: the component of the process says it.
      Check
        (Integer
           (Crom.C.Log_N
              (System.Null_Address,
               Level_Codes (Level),
               (if Message'Length = 0 then System.Null_Address else Message'Address),
               Interfaces.C.size_t (Message'Length))));
   end Log;

   procedure Log_Debug (Message : String) is
   begin
      Log (Debug, Message);
   end Log_Debug;

   procedure Log_Info (Message : String) is
   begin
      Log (Info, Message);
   end Log_Info;

   procedure Log_Warn (Message : String) is
   begin
      Log (Warn, Message);
   end Log_Warn;

   procedure Log_Error (Message : String) is
   begin
      Log (Error, Message);
   end Log_Error;

   procedure Log_Fatal (Message : String) is
   begin
      Log (Fatal, Message);
   end Log_Fatal;

   procedure Set_Log_Level (Level : Log_Level) is
   begin
      Check (Integer (Crom.C.Log_Set_Level (System.Null_Address, Level_Codes (Level))));
   end Set_Log_Level;

   ------------
   -- Cycles --
   ------------

   function To_Ns (D : Duration) return Interfaces.Integer_64 renames Crom.C.To_Ns;

   function To_Duration (Ns : Interfaces.Integer_64) return Duration renames Crom.Glue.To_Duration;

   function Open_Handle (I : Any_Input'Class) return System.Address is
   begin
      if I.Handle = System.Null_Address then
         raise Argument_Error with "this input is not connected, or was closed";
      end if;
      return I.Handle;
   end Open_Handle;

   procedure Set_Max_Age (I : in out Any_Input'Class; Max_Age : Duration) is
   begin
      Check (Integer (Crom.C.In_Set_Max_Age (Open_Handle (I), Crom.Glue.Lasting (Max_Age, "max_age"))));
   end Set_Max_Age;

   procedure Clear_Max_Age (I : in out Any_Input'Class) is
   begin
      Check (Integer (Crom.C.In_Set_Max_Age (Open_Handle (I), -1)));
   end Clear_Max_Age;

   procedure Max_Age (I : Any_Input'Class; Value : out Duration; Has : out Boolean) is
      Ns : constant Interfaces.Integer_64 := Crom.C.In_Max_Age (Open_Handle (I));
   begin
      Has := Ns >= 0;
      Value := (if Has then Duration (Long_Float (Ns) / 1.0E9) else 0.0);
   end Max_Age;

   function Refused (I : Any_Input'Class) return Interfaces.Unsigned_64 is (Crom.C.In_Refused (Open_Handle (I)));

   function Invalid_Times (I : Any_Input'Class) return Interfaces.Unsigned_64 is
     (Crom.C.In_Invalid_Times (Open_Handle (I)));

   function Lost (I : Any_Input'Class) return Interfaces.Unsigned_64 is (Crom.C.In_Lost (Open_Handle (I)));
   function Busy (I : Any_Input'Class) return Interfaces.Unsigned_64 is (Crom.C.In_Busy (Open_Handle (I)));

   procedure Watch (Set : in out Input_Set; I : in out Any_Input'Class) is
   begin
      if Set.Count = Set.Items'Last then
         raise Argument_Error with "a cycle takes the picture of at most 64 inputs";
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

   --  The period checked by the library (crom_schedule_every).
   function Every (Period : Duration) return Schedule is
      Settings : aliased Crom.C.Schedule;
   begin
      Check (Integer (Crom.C.Schedule_Every (Crom.Glue.Lasting (Period, "the period"), Settings'Access)));
      return (Period => To_Duration (Settings.Period_Ns), others => <>);
   end Every;

   function At_Most_Hz (S : Schedule; Rate : Long_Float) return Schedule is
      Settings : aliased Crom.C.Schedule;
   begin
      Check (Integer (Crom.C.Schedule_At_Most_Hz (Settings'Access, Interfaces.C.double (Rate))));
      return Result : Schedule := S do
         Result.At_Most := To_Duration (Settings.At_Most_Ns);
      end return;
   end At_Most_Hz;

   --  Without a clock, a period of zero: the core looks between wake-ups at a pace of its own.
   function On_New_Data return Schedule is
     (Period => 0.0, On_New_Data => True, Without_Clock => True, others => <>);

   function On_Request return Schedule is
     (Period => 0.0, On_Request => True, Without_Clock => True, others => <>);

   function On_Trigger return Schedule is
     (Period => 0.0, Without_Clock => True, others => <>);

   function Number (C : Cycle) return Interfaces.Unsigned_64 is (C.Number);


   function Late (C : Cycle) return Duration is (C.Late);

   function Now (C : Cycle) return Time is ((Ns => C.Now_Ns));

   function Now return Time is
      Ns : aliased Interfaces.Integer_64 := 0;
   begin
      Check (Integer (Crom.C.Now_Ns (System.Null_Address, Ns'Access)));
      return (Ns => Ns);
   end Now;

   function Time_Reset (C : Cycle) return Boolean is (C.Reset);

   function Mode_Changed (C : Cycle) return Boolean is (C.Moved);

   function Deadline_Misses (C : Cycle) return Interfaces.Unsigned_64 is (C.Misses);

   function Skipped (C : Cycle) return Interfaces.Unsigned_64 is (C.Lost);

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
   function Milliseconds (S : Time_Span) return Long_Float is (Long_Float (S.Ns) / 1.0E6);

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

   --  The numbers of the transitions in the C interface (crom_transition_t).
   Transition_Codes : constant array (Transition) of Interfaces.Integer_32 :=
     (Configure => 1, Cleanup => 2, Activate => 3, Deactivate => 4, Shutdown => 5, Error => 60);

   procedure Run (Node : in out Component'Class; S : Schedule; Inputs : Input_Set; Report : out Run_Report) is
      use type Interfaces.Integer_32;
      Handles  : aliased array (Inputs.Items'Range) of System.Address := (others => System.Null_Address);
      Count    : constant Interfaces.C.size_t := Interfaces.C.size_t (Inputs.Count);
      Settings : aliased Crom.C.Schedule;
      Handle   : aliased System.Address := System.Null_Address;
      Tick     : aliased Crom.C.Tick := (Crom.C.Tick_Size, 0, 0, 0, 0, 0, 0, 0, 0, 0);
      Result   : aliased Crom.C.Run_Report := Crom.C.Empty_Run_Report;
      --  The first exception of code for a transition, kept to leave Run once its run ends.
      Failed   : Boolean := False;
      Failure  : Ada.Exceptions.Exception_Occurrence;
      --  Read only once Failed says it was saved.
      pragma Warnings (Off, Failure);

      --  Woken by its inputs too: an activity of one step with the name of Node, run here
      --  (D-161, D-167), as in every language; cycles the program drives run by their clock.
      type Woken_Step is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Woken_Step; C : in out Cycle);
      overriding procedure On_Step (H : in out Woken_Step; C : in out Cycle) is
         pragma Unreferenced (H);
      begin
         Step (C);
      end On_Step;

      procedure As_Activity is
         Code  : aliased Woken_Step;
         Ports : Crom.Activities.Port_Set;
         Made  : Crom.Activities.Activity;
      begin
         for Index in 1 .. Inputs.Count loop
            Crom.Activities.Own (Ports, Inputs.Items (Index).all);
         end loop;
         Made.Set_Schedule (Node, S, Ports, Code'Access);
         Crom.Activities.Run (Node, Report);
      end As_Activity;
   begin
      if S.On_Request or else S.In_Calling_Thread then
         raise Argument_Error with
           "a step given to Run runs by its clock and its inputs: woken by requests, or in the calling task, it is "
           & "an activity (Crom.Activities.Set_Schedule) with its servers among its ports";
      end if;
      if S.On_New_Data or else S.Without_Clock then
         As_Activity;
         return;
      end if;
      --  Whether it makes sense is the library's to say (crom_schedule_check, below).
      Settings :=
        (Size           => Crom.C.Schedule_Size,
         Period_Ns      => Crom.Glue.Lasting (S.Period, "the period"),
         Deadline_Ns    => Crom.Glue.Lasting (S.Deadline, "the deadline"),
         Max_Cycles     => Interfaces.Unsigned_64 (S.Max_Cycles),
         Handle_Signals => Boolean'Pos (S.Handle_Signals),
         Pin_Cpu        => Boolean'Pos (S.Cpu >= 0),
         Realtime       => Realtime_Mode'Pos (S.Realtime),
         Cpu            => Interfaces.Unsigned_32 (Integer'Max (S.Cpu, 0)),
         --  Where the component says it starts, and its code for the transitions (D-161).
         Start_State    => Node.Start,
         Managed        => Boolean'Pos (Node.Run_Code.Handler /= null),
         On_Miss        => Miss'Pos (S.On_Miss),
         Miss_After     => Interfaces.Unsigned_32 (S.Miss_After),
         Miss_Within    => Interfaces.Unsigned_32 (S.Miss_Within),
         On_Stale       => Miss'Pos (S.On_Stale),
         Stale_After    => Interfaces.Unsigned_32 (S.Stale_After),
         Budget_Ns      => Crom.Glue.Lasting (S.Budget, "the budget"),
         Stuck_After_Ns => Crom.Glue.Lasting (S.Stuck_After, "the time a step may go on"),
         On_Stuck       => Stuck_Mode'Pos (S.On_Stuck),
         On_Daemon_Lost       => Miss'Pos (S.On_Daemon_Lost),
         Daemon_Lost_After_Ns => Crom.Glue.Lasting (S.Daemon_Lost_After, "the time the daemon may be gone"),
         On_Alloc             => Miss'Pos (S.On_Alloc),
         Lifecycle_Services   => Lifecycle_Services_Mode'Pos (S.Lifecycle_Services),
         Run_Flags            => 0,
         At_Most_Ns           => 0,
         Priority             => Interfaces.Integer_32 (S.Priority),
         Offset_Ns            => Crom.C.To_Ns (S.Offset));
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
            declare
               Begun : constant Integer := Integer (Crom.C.Cycle_Begin (Handle, Handles'Address, Count, Tick'Access));
            begin
               --  The run ends with the failure of a transition: its exception leaves Run.
               if Begun /= 0 and then Failed then
                  Ada.Exceptions.Reraise_Occurrence (Failure);
               end if;
               Check (Begun);
            end;
            exit when Tick.Kind = Crom.C.Tick_Stop;
            if Tick.Kind = Crom.C.Tick_Transition then
               --  The code of the component for it: no step in progress.
               declare
                  Accepted : Boolean := False;
                  Ignored  : Interfaces.C.int;
               begin
                  for Kind in Transition loop
                     if Transition_Codes (Kind) = Tick.Stop then
                        Accepted := Node.Run_Code.Handler.On_Transition (Kind);
                     end if;
                  end loop;
                  Check (Integer (Crom.C.Cycle_Transition_Done (Handle, Interfaces.C.C_bool (Accepted))));
               exception
                  when Error : others =>
                     --  A failure, not a refusal: told to the core, which runs the error
                     --  processing; the first one leaves Run when the run ends with it.
                     if not Failed then
                        Ada.Exceptions.Save_Occurrence (Failure, Error);
                        Failed := True;
                     end if;
                     Fail_Transition (Error);
                     Ignored := Crom.C.Cycle_Transition_Done (Handle, Interfaces.C.False);
               end;
            elsif Tick.Kind = Crom.C.Tick_Step then
               declare
                  Context : Cycle :=
                    (Handle  => Handle,
                     In_Step => False,
                     Number  => Tick.Cycle,
                     Now_Ns  => Tick.Now_Ns,
                     Late    => To_Duration (Tick.Late_Ns),
                     Reset   => Tick.Time_Reset /= 0,
                     Moved   => Tick.Mode_Changed /= 0,
                     Misses  => Tick.Deadline_Misses,
                     Lost    => Tick.Skipped);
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
         if Failed then
            Ada.Exceptions.Reraise_Occurrence (Failure);
         end if;
         Check (Integer (Crom.C.Cycle_Report (Handle, Result'Access)));
      exception
         when others =>
            Crom.C.Cycle_Destroy (Handle);
            raise;
      end;
      Crom.C.Cycle_Destroy (Handle);
      Report := Crom.Glue.To_Report (Result);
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

   procedure Init is
   begin
      Check (Integer (Crom.C.Init (0, System.Null_Address)));
   end Init;

   function Ok return Boolean is
      use type Interfaces.C.unsigned_char;
   begin
      return Crom.C.Ok /= 0;
   end Ok;

   function Service_Timeout return Duration is
     (Duration (Long_Float (Crom.C.Service_Timeout) / 1.0E9));

   function Action_Timeout return Duration is
     (Duration (Long_Float (Crom.C.Action_Timeout) / 1.0E9));

   procedure Request_Shutdown (Reason : String := "") is
   begin
      Check (Integer (Crom.C.Shutdown (To_C (Reason, "the reason"))));
   end Request_Shutdown;

   function Why return Stop_Why is
      Kind, Signal : aliased Interfaces.Integer_32 := 0;
      Text         : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      Said         : Stop_Why;
   begin
      Check (Integer (Crom.C.Why (Kind'Access, Signal'Access, Text'Access)));
      Said.Kind := (case Kind is when 1 => By_Signal, when 2 => By_Request, when others => Not_Stopped);
      Said.Signal := Integer (Signal);
      Said.Text := Ada.Strings.Unbounded.To_Unbounded_String (Crom.Glue.Taken (Text));
      return Said;
   end Why;

   procedure Clear_Shutdown is
   begin
      Crom.C.Shutdown_Clear;
   end Clear_Shutdown;

   ----------------
   -- Life cycle --

   function Mode_Epoch (C : Component) return Interfaces.Unsigned_32 is
     (Crom.C.Component_Mode_Epoch (Handle_Of (C)));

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
      --  It may come from a thread the core made (a chain): one the Ada run time knows.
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

   protected First_Failure is
      procedure Keep (Error : Ada.Exceptions.Exception_Occurrence);
      procedure Take (Failed : out Boolean; Error : out Ada.Exceptions.Exception_Occurrence);
   private
      Has     : Boolean := False;
      Failure : Ada.Exceptions.Exception_Occurrence;
   end First_Failure;

   protected body First_Failure is
      procedure Keep (Error : Ada.Exceptions.Exception_Occurrence) is
      begin
         if not Has then
            Has := True;
            Ada.Exceptions.Save_Occurrence (Failure, Error);
         end if;
      end Keep;

      procedure Take (Failed : out Boolean; Error : out Ada.Exceptions.Exception_Occurrence) is
      begin
         Failed := Has;
         if Has then
            Ada.Exceptions.Save_Occurrence (Error, Failure);
            Has := False;
         end if;
      end Take;
   end First_Failure;

   procedure Keep_Failure (Error : Ada.Exceptions.Exception_Occurrence) is
   begin
      First_Failure.Keep (Error);
   end Keep_Failure;

   procedure Take_Failure (Failed : out Boolean; Error : out Ada.Exceptions.Exception_Occurrence) is
   begin
      First_Failure.Take (Failed, Error);
   end Take_Failure;

   --  The code of a component for the transitions of a run of its activities (D-161): an
   --  exception is a failure the run ends with, and Run raises it as it was raised.
   function Call_Run_Code (Context : System.Address; T : Interfaces.Integer_32) return Interfaces.C.C_bool
     with Convention => C;

   function Call_Run_Code (Context : System.Address; T : Interfaces.Integer_32) return Interfaces.C.C_bool is
      use type Interfaces.Integer_32;
      Code    : constant Code_Pointers.Object_Pointer := Code_Pointers.To_Pointer (Context);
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
         First_Failure.Keep (Error);
         Fail_Transition (Error);
         return Interfaces.C.False;
   end Call_Run_Code;

   procedure Start_In (C : in out Component; State : Lifecycle_State) is
      use type Interfaces.Integer_32;
   begin
      Check (Integer (Crom.C.Component_Start_In (Handle_Of (C), Lifecycle_State'Pos (State) + 1)));
      C.Start := Lifecycle_State'Pos (State) + 1;
   end Start_In;

   procedure Set_On_Transition (C : in out Component; Handler : access Transition_Handler'Class) is
   begin
      if Handler = null then
         Check (Integer (Crom.C.Component_On_Transition (Handle_Of (C), null, System.Null_Address)));
         C.Run_Code := (Handler => null, Owner => System.Null_Address);
      else
         C.Run_Code := (Handler => Handler.all'Unchecked_Access, Owner => Handle_Of (C));
         Check
           (Integer (Crom.C.Component_On_Transition (Handle_Of (C), Call_Run_Code'Access, C.Run_Code'Address)));
      end if;
   end Set_On_Transition;

   function Make (C : in out Component; T : Transition; Code : access Transition_Code) return Boolean is
      Made   : aliased Interfaces.C.C_bool := Interfaces.C.False;
      Failed : Boolean;
      Error  : Ada.Exceptions.Exception_Occurrence;
      Status : constant Integer :=
        Integer
          (Crom.C.Component_Transition
             (Handle_Of (C), Transition_Codes (T), (if Code = null then null else Call_Code'Access),
              (if Code = null then System.Null_Address else Code.all'Address), Made'Access));
   begin
      if Code = null then
         --  Its own code (Set_On_Transition), which the core used: what it raised, as raised.
         First_Failure.Take (Failed, Error);
         if Failed then
            Ada.Exceptions.Reraise_Occurrence (Error);
         end if;
      end if;
      Check (Status);
      return Boolean (Made);
   end Make;

   function To_String (S : Lifecycle_State) return String is
      use type Interfaces.Integer_32;
   begin
      return Interfaces.C.Strings.Value (Crom.C.State_Name (Lifecycle_State'Pos (S) + 1));
   end To_String;

   function To_String (T : Transition) return String is
   begin
      return Interfaces.C.Strings.Value (Crom.C.Transition_Name (Transition_Codes (T)));
   end To_String;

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

   package Quiet_Pointers is new System.Address_To_Access_Conversions (Quiet_Code);

   Status_Failed : constant := 10;

   --  Called by the library in the task that drives the life cycle: an exception ends the run.
   function Do_Quiet_C (Context : System.Address) return Interfaces.C.int
     with Convention => C;

   function Do_Quiet_C (Context : System.Address) return Interfaces.C.int is
      Code    : constant Quiet_Pointers.Object_Pointer := Quiet_Pointers.To_Pointer (Context);
      Ignored : constant System.Address := GNAT.Threads.Register_Thread;
   begin
      Code.Work.Do_Work;
      return 0;
   exception
      when Error : others =>
         Fail_Transition (Error);
         return Status_Failed;
   end Do_Quiet_C;

   procedure When_Quiet (C : in out Component; Work : not null access Quiet_Work'Class) is
   begin
      Work.Code.Work := Work.all'Unchecked_Access;
      Check
        (Integer
           (Crom.C.Component_When_Quiet
              (Handle_Of (C), Do_Quiet_C'Access, System.Null_Address, Work.Code'Address)));
   end When_Quiet;

   --  What a work waited for left: what it raised, if it raised.
   type Waited_Code is limited record
      Work   : Quiet_Access;
      Failed : Boolean := False;
      Raised : Ada.Exceptions.Exception_Occurrence;
   end record;

   package Waited_Pointers is new System.Address_To_Access_Conversions (Waited_Code);

   --  Called by the library, in the task that drives the life cycle or in the caller's.
   function Do_Waited_C (Context : System.Address) return Interfaces.C.int
     with Convention => C;

   function Do_Waited_C (Context : System.Address) return Interfaces.C.int is
      Code    : constant Waited_Pointers.Object_Pointer := Waited_Pointers.To_Pointer (Context);
      Ignored : constant System.Address := GNAT.Threads.Register_Thread;
   begin
      Code.Work.Do_Work;
      return 0;
   exception
      when Error : others =>
         Ada.Exceptions.Save_Occurrence (Code.Raised, Error);
         Code.Failed := True;
         return Status_Failed;
   end Do_Waited_C;

   procedure In_Quiet (C : in out Component; Work : in out Quiet_Work'Class; Timeout : Duration) is
      Code   : aliased Waited_Code;
      Status : Interfaces.C.int;
   begin
      Code.Work := Work'Unchecked_Access;
      --  Never called once the library returns: Code may live here.
      Status := Crom.C.Component_In_Quiet (Handle_Of (C), Do_Waited_C'Access, Code'Address, To_Ns (Timeout));
      if Code.Failed then
         Ada.Exceptions.Reraise_Occurrence (Code.Raised);
      end if;
      Check (Integer (Status));
   end In_Quiet;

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

   procedure Start_Every (R : in out Rate; Period : Duration) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Rate_Create (To_Ns (Period), Handle'Access)));
      Finalize (R);
      R.Handle := Handle;
   end Start_Every;

   function Period (R : Rate) return Duration is (To_Duration (Crom.C.Rate_Period_Ns (R.Handle)));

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


   function ABI_Layout return String is
      use Ada.Strings.Unbounded;
      Out_Text : Unbounded_String;
      procedure Size (Name : String; Bytes, Align : Natural) is
      begin
         Append (Out_Text, Name & Natural'Image (Bytes) & Natural'Image (Align) & ASCII.LF);
      end Size;
      procedure Field (Name : String; Offset, Bytes : Natural) is
      begin
         Append (Out_Text, Name & Natural'Image (Offset) & Natural'Image (Bytes) & ASCII.LF);
      end Field;
      pragma Warnings (Off, "*is read but never assigned*");
      pragma Warnings (Off, "*never assigned a value*");
      R0 : C.Options;
      R1 : C.Sample_Info;
      R2 : C.Remote_Port;
      R3 : C.Remote_Component;
      R4 : C.Remote_Change;
      R5 : C.Remote_Rule;
      R6 : C.Mode_Status;
      R7 : C.Mode_Event;
      R8 : C.Schedule;
      R9 : C.Tick;
      R10 : C.Run_Report;
      R11 : C.Port;
      R12 : C.Stage;
      R13 : C.Guarded_Stats;
      V3 : C.Vector3;
      Q4 : C.Quaternion;
      Wr : C.Wrench;
      Cv : C.Covariance;
      Pc : C.Pose_With_Covariance;
      Ve : C.Velocity;
      R14 : C.Cycle_View;
      R15 : C.Component_View;
      R16 : C.Topic_View;
      pragma Warnings (On, "*is read but never assigned*");
      pragma Warnings (On, "*never assigned a value*");
   begin
      Size ("crom_options_t", C.Options'Object_Size / 8, C.Options'Alignment);
      Field ("crom_options_t.size", R0.Size'Position, R0.Size'Size / 8);
      Field ("crom_options_t.capacity", R0.Capacity'Position, R0.Capacity'Size / 8);
      Field ("crom_options_t.max_readers", R0.Max_Readers'Position, R0.Max_Readers'Size / 8);
      Field ("crom_options_t.depth", R0.Depth'Position, R0.Depth'Size / 8);
      Field ("crom_options_t.reliable", R0.Reliable'Position, R0.Reliable'Size / 8);
      Field ("crom_options_t.transient_local", R0.Transient_Local'Position, R0.Transient_Local'Size / 8);
      Field ("crom_options_t.local", R0.Local'Position, R0.Local'Size / 8);
      Field ("crom_options_t.history", R0.History'Position, R0.History'Size / 8);
      Field ("crom_options_t.wait_free_readers", R0.Wait_Free'Position, R0.Wait_Free'Size / 8);
      Field ("crom_options_t.fixed", R0.Fixed'Position, R0.Fixed'Size / 8);
      Field ("crom_options_t.integrity", R0.Integrity'Position, R0.Integrity'Size / 8);
      Field ("crom_options_t.valid_for_ns", R0.Valid_For_Ns'Position, R0.Valid_For_Ns'Size / 8);
      Field ("crom_options_t.wait_free", R0.Wait_Free_Reads'Position, R0.Wait_Free_Reads'Size / 8);
      Size ("crom_sample_info_t", C.Sample_Info'Object_Size / 8, C.Sample_Info'Alignment);
      Field ("crom_sample_info_t.size", R1.Size'Position, R1.Size'Size / 8);
      Field ("crom_sample_info_t.seq", R1.Seq'Position, R1.Seq'Size / 8);
      Field ("crom_sample_info_t.stamp_ns", R1.Stamp_Ns'Position, R1.Stamp_Ns'Size / 8);
      Field ("crom_sample_info_t.writer", R1.Writer'Position, R1.Writer'Size / 8);
      Field ("crom_sample_info_t.generation", R1.Generation'Position, R1.Generation'Size / 8);
      Field ("crom_sample_info_t.lost", R1.Lost'Position, R1.Lost'Size / 8);
      Size ("crom_remote_port_t", C.Remote_Port'Object_Size / 8, C.Remote_Port'Alignment);
      Field ("crom_remote_port_t.size", R2.Size'Position, R2.Size'Size / 8);
      Field ("crom_remote_port_t.kind", R2.Kind'Position, R2.Kind'Size / 8);
      Field ("crom_remote_port_t.declared", R2.Declared'Position, R2.Declared'Size / 8);
      Field ("crom_remote_port_t.current", R2.Current'Position, R2.Current'Size / 8);
      Field ("crom_remote_port_t.ros_type", R2.Ros_Type'Position, R2.Ros_Type'Size / 8);
      Size ("crom_remote_component_t", C.Remote_Component'Object_Size / 8, C.Remote_Component'Alignment);
      Field ("crom_remote_component_t.size", R3.Size'Position, R3.Size'Size / 8);
      Field ("crom_remote_component_t.node", R3.Node'Position, R3.Node'Size / 8);
      Field ("crom_remote_component_t.pid", R3.Pid'Position, R3.Pid'Size / 8);
      Field ("crom_remote_component_t.machine", R3.Machine'Position, R3.Machine'Size / 8);
      Field ("crom_remote_component_t.ports", R3.Ports'Position, R3.Ports'Size / 8);
      Field ("crom_remote_component_t.port_count", R3.Port_Count'Position, R3.Port_Count'Size / 8);
      Size ("crom_remote_change_t", C.Remote_Change'Object_Size / 8, C.Remote_Change'Alignment);
      Field ("crom_remote_change_t.size", R4.Size'Position, R4.Size'Size / 8);
      Field ("crom_remote_change_t.kind", R4.Kind'Position, R4.Kind'Size / 8);
      Field ("crom_remote_change_t.port", R4.Port'Position, R4.Port'Size / 8);
      Field ("crom_remote_change_t.before", R4.Before'Position, R4.Before'Size / 8);
      Field ("crom_remote_change_t.now", R4.Now'Position, R4.Now'Size / 8);
      Size ("crom_remote_rule_t", C.Remote_Rule'Object_Size / 8, C.Remote_Rule'Alignment);
      Field ("crom_remote_rule_t.port", R5.Port'Position, R5.Port'Size / 8);
      Field ("crom_remote_rule_t.topic", R5.Topic'Position, R5.Topic'Size / 8);
      Size ("crom_mode_status_t", C.Mode_Status'Object_Size / 8, C.Mode_Status'Alignment);
      Field ("crom_mode_status_t.size", R6.Size'Position, R6.Size'Size / 8);
      Field ("crom_mode_status_t.number", R6.Number'Position, R6.Number'Size / 8);
      Field ("crom_mode_status_t.asked", R6.Asked'Position, R6.Asked'Size / 8);
      Field ("crom_mode_status_t.reached", R6.Reached'Position, R6.Reached'Size / 8);
      Field ("crom_mode_status_t.phase", R6.Phase'Position, R6.Phase'Size / 8);
      Field ("crom_mode_status_t.cause", R6.Cause'Position, R6.Cause'Size / 8);
      Field ("crom_mode_status_t.missing", R6.Missing'Position, R6.Missing'Size / 8);
      Field ("crom_mode_status_t.missing_count", R6.Missing_Count'Position, R6.Missing_Count'Size / 8);
      Field ("crom_mode_status_t.names", R6.Names'Position, R6.Names'Size / 8);
      Field ("crom_mode_status_t.name_count", R6.Name_Count'Position, R6.Name_Count'Size / 8);
      Size ("crom_mode_event_t", C.Mode_Event'Object_Size / 8, C.Mode_Event'Alignment);
      Field ("crom_mode_event_t.size", R7.Size'Position, R7.Size'Size / 8);
      Field ("crom_mode_event_t.wall_ns", R7.Wall_Ns'Position, R7.Wall_Ns'Size / 8);
      Field ("crom_mode_event_t.domain_ns", R7.Domain_Ns'Position, R7.Domain_Ns'Size / 8);
      Field ("crom_mode_event_t.from", R7.From'Position, R7.From'Size / 8);
      Field ("crom_mode_event_t.to", R7.To'Position, R7.To'Size / 8);
      Field ("crom_mode_event_t.cause", R7.Cause'Position, R7.Cause'Size / 8);
      Field ("crom_mode_event_t.phase", R7.Phase'Position, R7.Phase'Size / 8);
      Field ("crom_mode_event_t.took_ns", R7.Took_Ns'Position, R7.Took_Ns'Size / 8);
      Field ("crom_mode_event_t.detail", R7.Detail'Position, R7.Detail'Size / 8);
      Field ("crom_mode_event_t.detail_count", R7.Detail_Count'Position, R7.Detail_Count'Size / 8);
      Size ("crom_schedule_t", C.Schedule'Object_Size / 8, C.Schedule'Alignment);
      Field ("crom_schedule_t.size", R8.Size'Position, R8.Size'Size / 8);
      Field ("crom_schedule_t.period_ns", R8.Period_Ns'Position, R8.Period_Ns'Size / 8);
      Field ("crom_schedule_t.deadline_ns", R8.Deadline_Ns'Position, R8.Deadline_Ns'Size / 8);
      Field ("crom_schedule_t.max_cycles", R8.Max_Cycles'Position, R8.Max_Cycles'Size / 8);
      Field ("crom_schedule_t.handle_signals", R8.Handle_Signals'Position, R8.Handle_Signals'Size / 8);
      Field ("crom_schedule_t.pin_cpu", R8.Pin_Cpu'Position, R8.Pin_Cpu'Size / 8);
      Field ("crom_schedule_t.realtime", R8.Realtime'Position, R8.Realtime'Size / 8);
      Field ("crom_schedule_t.cpu", R8.Cpu'Position, R8.Cpu'Size / 8);
      Field ("crom_schedule_t.start_state", R8.Start_State'Position, R8.Start_State'Size / 8);
      Field ("crom_schedule_t.managed", R8.Managed'Position, R8.Managed'Size / 8);
      Field ("crom_schedule_t.on_miss", R8.On_Miss'Position, R8.On_Miss'Size / 8);
      Field ("crom_schedule_t.miss_after", R8.Miss_After'Position, R8.Miss_After'Size / 8);
      Field ("crom_schedule_t.miss_within", R8.Miss_Within'Position, R8.Miss_Within'Size / 8);
      Field ("crom_schedule_t.on_stale", R8.On_Stale'Position, R8.On_Stale'Size / 8);
      Field ("crom_schedule_t.stale_after", R8.Stale_After'Position, R8.Stale_After'Size / 8);
      Field ("crom_schedule_t.budget_ns", R8.Budget_Ns'Position, R8.Budget_Ns'Size / 8);
      Field ("crom_schedule_t.stuck_after_ns", R8.Stuck_After_Ns'Position, R8.Stuck_After_Ns'Size / 8);
      Field ("crom_schedule_t.on_stuck", R8.On_Stuck'Position, R8.On_Stuck'Size / 8);
      Field ("crom_schedule_t.on_daemon_lost", R8.On_Daemon_Lost'Position, R8.On_Daemon_Lost'Size / 8);
      Field
        ("crom_schedule_t.daemon_lost_after_ns", R8.Daemon_Lost_After_Ns'Position, R8.Daemon_Lost_After_Ns'Size / 8);
      Field ("crom_schedule_t.on_alloc", R8.On_Alloc'Position, R8.On_Alloc'Size / 8);
      Field
        ("crom_schedule_t.lifecycle_services", R8.Lifecycle_Services'Position, R8.Lifecycle_Services'Size / 8);
      Field ("crom_schedule_t.run_flags", R8.Run_Flags'Position, R8.Run_Flags'Size / 8);
      Field ("crom_schedule_t.at_most_ns", R8.At_Most_Ns'Position, R8.At_Most_Ns'Size / 8);
      Field ("crom_schedule_t.priority", R8.Priority'Position, R8.Priority'Size / 8);
      Field ("crom_schedule_t.offset_ns", R8.Offset_Ns'Position, R8.Offset_Ns'Size / 8);
      Size ("crom_tick_t", C.Tick'Object_Size / 8, C.Tick'Alignment);
      Field ("crom_tick_t.size", R9.Size'Position, R9.Size'Size / 8);
      Field ("crom_tick_t.kind", R9.Kind'Position, R9.Kind'Size / 8);
      Field ("crom_tick_t.stop", R9.Stop'Position, R9.Stop'Size / 8);
      Field ("crom_tick_t.cycle", R9.Cycle'Position, R9.Cycle'Size / 8);
      Field ("crom_tick_t.now_ns", R9.Now_Ns'Position, R9.Now_Ns'Size / 8);
      Field ("crom_tick_t.late_ns", R9.Late_Ns'Position, R9.Late_Ns'Size / 8);
      Field ("crom_tick_t.time_reset", R9.Time_Reset'Position, R9.Time_Reset'Size / 8);
      Field ("crom_tick_t.mode_changed", R9.Mode_Changed'Position, R9.Mode_Changed'Size / 8);
      Field ("crom_tick_t.deadline_misses", R9.Deadline_Misses'Position, R9.Deadline_Misses'Size / 8);
      Field ("crom_tick_t.skipped", R9.Skipped'Position, R9.Skipped'Size / 8);
      Size ("crom_run_report_t", C.Run_Report'Object_Size / 8, C.Run_Report'Alignment);
      Field ("crom_run_report_t.size", R10.Size'Position, R10.Size'Size / 8);
      Field ("crom_run_report_t.stop", R10.Stop'Position, R10.Stop'Size / 8);
      Field ("crom_run_report_t.steps", R10.Steps'Position, R10.Steps'Size / 8);
      Field ("crom_run_report_t.held", R10.Held'Position, R10.Held'Size / 8);
      Field ("crom_run_report_t.deadline_misses", R10.Deadline_Misses'Position, R10.Deadline_Misses'Size / 8);
      Field ("crom_run_report_t.skipped", R10.Skipped'Position, R10.Skipped'Size / 8);
      Field ("crom_run_report_t.max_step_ns", R10.Max_Step_Ns'Position, R10.Max_Step_Ns'Size / 8);
      Field ("crom_run_report_t.max_late_ns", R10.Max_Late_Ns'Position, R10.Max_Late_Ns'Size / 8);
      Field ("crom_run_report_t.realtime_priority", R10.Realtime'Position, R10.Realtime'Size / 8);
      Field ("crom_run_report_t.budget_overruns", R10.Budget_Overruns'Position, R10.Budget_Overruns'Size / 8);
      Field ("crom_run_report_t.allocations", R10.Allocations'Position, R10.Allocations'Size / 8);
      Field ("crom_run_report_t.name", R10.Name'Position, R10.Name'Size / 8);
      Field ("crom_run_report_t.withheld", R10.Withheld'Position, R10.Withheld'Size / 8);
      Size ("crom_cycle_view_t", C.Cycle_View'Object_Size / 8, C.Cycle_View'Alignment);
      Field ("crom_cycle_view_t.size", R14.Size'Position, R14.Size'Size / 8);
      Field ("crom_cycle_view_t.name", R14.Name'Position, R14.Name'Size / 8);
      Field ("crom_cycle_view_t.role", R14.Role'Position, R14.Role'Size / 8);
      Field ("crom_cycle_view_t.period_ns", R14.Period_Ns'Position, R14.Period_Ns'Size / 8);
      Field ("crom_cycle_view_t.deadline_ns", R14.Deadline_Ns'Position, R14.Deadline_Ns'Size / 8);
      Field ("crom_cycle_view_t.cycle", R14.Cycle'Position, R14.Cycle'Size / 8);
      Field ("crom_cycle_view_t.steps", R14.Steps'Position, R14.Steps'Size / 8);
      Field ("crom_cycle_view_t.held", R14.Held'Position, R14.Held'Size / 8);
      Field ("crom_cycle_view_t.deadline_misses", R14.Deadline_Misses'Position, R14.Deadline_Misses'Size / 8);
      Field ("crom_cycle_view_t.skipped", R14.Skipped'Position, R14.Skipped'Size / 8);
      Field ("crom_cycle_view_t.last_step_ns", R14.Last_Step_Ns'Position, R14.Last_Step_Ns'Size / 8);
      Field ("crom_cycle_view_t.max_step_ns", R14.Max_Step_Ns'Position, R14.Max_Step_Ns'Size / 8);
      Field ("crom_cycle_view_t.max_late_ns", R14.Max_Late_Ns'Position, R14.Max_Late_Ns'Size / 8);
      Field ("crom_cycle_view_t.rt_priority", R14.Rt_Priority'Position, R14.Rt_Priority'Size / 8);
      Field ("crom_cycle_view_t.lock_waits", R14.Lock_Waits'Position, R14.Lock_Waits'Size / 8);
      Field ("crom_cycle_view_t.lock_max_wait_ns", R14.Lock_Max_Wait_Ns'Position, R14.Lock_Max_Wait_Ns'Size / 8);
      Field ("crom_cycle_view_t.lock_max_hold_ns", R14.Lock_Max_Hold_Ns'Position, R14.Lock_Max_Hold_Ns'Size / 8);
      Field ("crom_cycle_view_t.withheld", R14.Withheld'Position, R14.Withheld'Size / 8);
      Size ("crom_component_view_t", C.Component_View'Object_Size / 8, C.Component_View'Alignment);
      Field ("crom_component_view_t.size", R15.Size'Position, R15.Size'Size / 8);
      Field ("crom_component_view_t.node", R15.Node'Position, R15.Node'Size / 8);
      Field ("crom_component_view_t.state", R15.State'Position, R15.State'Size / 8);
      Field ("crom_component_view_t.cause", R15.Cause'Position, R15.Cause'Size / 8);
      Field ("crom_component_view_t.stuck_ns", R15.Stuck_Ns'Position, R15.Stuck_Ns'Size / 8);
      Field ("crom_component_view_t.pid", R15.Pid'Position, R15.Pid'Size / 8);
      Field ("crom_component_view_t.cycles", R15.Cycles'Position, R15.Cycles'Size / 8);
      Field ("crom_component_view_t.cycle_count", R15.Cycle_Count'Position, R15.Cycle_Count'Size / 8);
      Size ("crom_topic_view_t", C.Topic_View'Object_Size / 8, C.Topic_View'Alignment);
      Field ("crom_topic_view_t.size", R16.Size'Position, R16.Size'Size / 8);
      Field ("crom_topic_view_t.writers", R16.Writers'Position, R16.Writers'Size / 8);
      Field ("crom_topic_view_t.hz", R16.Hz'Position, R16.Hz'Size / 8);
      Field ("crom_topic_view_t.age_ns", R16.Age_Ns'Position, R16.Age_Ns'Size / 8);
      Field ("crom_topic_view_t.message_size", R16.Message_Size'Position, R16.Message_Size'Size / 8);
      Field ("crom_topic_view_t.memory", R16.Memory'Position, R16.Memory'Size / 8);
      Field ("crom_topic_view_t.lag", R16.Lag'Position, R16.Lag'Size / 8);
      Size ("crom_port_t", C.Port'Object_Size / 8, C.Port'Alignment);
      Field ("crom_port_t.kind", R11.Kind'Position, R11.Kind'Size / 8);
      Field ("crom_port_t.handle", R11.Handle'Position, R11.Handle'Size / 8);
      Size ("crom_stage_t", C.Stage'Object_Size / 8, C.Stage'Alignment);
      Field ("crom_stage_t.size", R12.Size'Position, R12.Size'Size / 8);
      Field ("crom_stage_t.component", R12.Component'Position, R12.Component'Size / 8);
      Field ("crom_stage_t.cycle", R12.Cycle'Position, R12.Cycle'Size / 8);
      Field ("crom_stage_t.period_ns", R12.Period_Ns'Position, R12.Period_Ns'Size / 8);
      Field ("crom_stage_t.deadline_ns", R12.Deadline_Ns'Position, R12.Deadline_Ns'Size / 8);
      Field ("crom_stage_t.start_state", R12.Start_State'Position, R12.Start_State'Size / 8);
      Field ("crom_stage_t.ports", R12.Ports'Position, R12.Ports'Size / 8);
      Field ("crom_stage_t.port_count", R12.Port_Count'Position, R12.Port_Count'Size / 8);
      Field ("crom_stage_t.step", R12.Step'Position, R12.Step'Size / 8);
      Field ("crom_stage_t.transition", R12.Transition'Position, R12.Transition'Size / 8);
      Field ("crom_stage_t.user", R12.User'Position, R12.User'Size / 8);
      Field ("crom_stage_t.raises", R12.Raises'Position, R12.Raises'Size / 8);
      Field ("crom_stage_t.raises_count", R12.Raises_Count'Position, R12.Raises_Count'Size / 8);
      Field ("crom_stage_t.on", R12.On'Position, R12.On'Size / 8);
      Field ("crom_stage_t.on_count", R12.On_Count'Position, R12.On_Count'Size / 8);
      Field ("crom_stage_t.at_most_every_ns", R12.At_Most_Every_Ns'Position, R12.At_Most_Every_Ns'Size / 8);
      Field ("crom_stage_t.rate", R12.Rate'Position, R12.Rate'Size / 8);
      Field ("crom_stage_t.at_most_rate", R12.At_Most_Rate'Position, R12.At_Most_Rate'Size / 8);
      Field ("crom_stage_t.on_new_data", R12.On_New_Data'Position, R12.On_New_Data'Size / 8);
      Size ("crom_guarded_stats_t", C.Guarded_Stats'Object_Size / 8, C.Guarded_Stats'Alignment);
      Field ("crom_guarded_stats_t.size", R13.Size'Position, R13.Size'Size / 8);
      Field ("crom_guarded_stats_t.uses", R13.Uses'Position, R13.Uses'Size / 8);
      Field ("crom_guarded_stats_t.waits", R13.Waits'Position, R13.Waits'Size / 8);
      Field ("crom_guarded_stats_t.max_wait_ns", R13.Max_Wait_Ns'Position, R13.Max_Wait_Ns'Size / 8);
      Field ("crom_guarded_stats_t.max_hold_ns", R13.Max_Hold_Ns'Position, R13.Max_Hold_Ns'Size / 8);
      Field ("crom_guarded_stats_t.hold_overruns", R13.Hold_Overruns'Position, R13.Hold_Overruns'Size / 8);
      Size ("crom_vector3_t", C.Vector3'Object_Size / 8, C.Vector3'Alignment);
      Field ("crom_vector3_t.x", V3.X'Position, V3.X'Size / 8);
      Field ("crom_vector3_t.y", V3.Y'Position, V3.Y'Size / 8);
      Field ("crom_vector3_t.z", V3.Z'Position, V3.Z'Size / 8);
      Size ("crom_quaternion_t", C.Quaternion'Object_Size / 8, C.Quaternion'Alignment);
      Field ("crom_quaternion_t.x", Q4.X'Position, Q4.X'Size / 8);
      Field ("crom_quaternion_t.y", Q4.Y'Position, Q4.Y'Size / 8);
      Field ("crom_quaternion_t.z", Q4.Z'Position, Q4.Z'Size / 8);
      Field ("crom_quaternion_t.w", Q4.W'Position, Q4.W'Size / 8);
      Size ("crom_wrench_t", C.Wrench'Object_Size / 8, C.Wrench'Alignment);
      Field ("crom_wrench_t.force", Wr.Force'Position, Wr.Force'Size / 8);
      Field ("crom_wrench_t.torque", Wr.Torque'Position, Wr.Torque'Size / 8);
      Size ("crom_covariance_t", C.Covariance'Object_Size / 8, C.Covariance'Alignment);
      Field ("crom_covariance_t.values", Cv.Values'Position, Cv.Values'Size / 8);
      Size ("crom_pose_with_covariance_t", C.Pose_With_Covariance'Object_Size / 8, C.Pose_With_Covariance'Alignment);
      Field ("crom_pose_with_covariance_t.pose", Pc.Pose'Position, Pc.Pose'Size / 8);
      Field ("crom_pose_with_covariance_t.covariance", Pc.Covariance'Position, Pc.Covariance'Size / 8);
      Size ("crom_velocity_t", C.Velocity'Object_Size / 8, C.Velocity'Alignment);
      Field ("crom_velocity_t.linear", Ve.Linear'Position, Ve.Linear'Size / 8);
      Field ("crom_velocity_t.angular", Ve.Angular'Position, Ve.Angular'Size / 8);
      Field ("crom_velocity_t.stamp_ns", Ve.Stamp_Ns'Position, Ve.Stamp_Ns'Size / 8);
      return To_String (Out_Text);
   end ABI_Layout;

end Crom;
