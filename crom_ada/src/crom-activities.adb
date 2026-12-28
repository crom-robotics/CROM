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

with Ada.Containers.Doubly_Linked_Lists;
with Ada.Strings.Fixed;
with Ada.Tags;
with Crom.C;
with Crom.Glue;
with GNAT.Threads;
with Interfaces.C;
with Interfaces.C.Strings;
with System.Address_To_Access_Conversions;

package body Crom.Activities is

   use type Interfaces.Integer_32;
   use type Interfaces.Unsigned_32;
   use type System.Address;

   package Codes is new System.Address_To_Access_Conversions (Code);

   Status_Failed : constant := 10;

   function To_Ns (D : Duration) return Interfaces.Integer_64 renames Crom.C.To_Ns;

   function To_Duration (Ns : Interfaces.Integer_64) return Duration renames Crom.Glue.To_Duration;

   function To_C (S : Schedule) return Crom.C.Schedule is
     (Size           => Crom.C.Schedule_Size,
      Period_Ns      => To_Ns (S.Period),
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
      On_Stuck       => Stuck_Mode'Pos (S.On_Stuck),
      On_Daemon_Lost       => Miss'Pos (S.On_Daemon_Lost),
      Daemon_Lost_After_Ns => To_Ns (S.Daemon_Lost_After),
      On_Alloc             => Miss'Pos (S.On_Alloc),
      Lifecycle_Services   => Lifecycle_Services_Mode'Pos (S.Lifecycle_Services),
      Run_Flags            =>
        (if S.On_New_Data then Crom.C.Run_On_New_Data else 0)
        + (if S.On_Request then Crom.C.Run_On_Request else 0)
        + (if S.Without_Clock then Crom.C.Run_Without_Clock else 0)
        + (if S.In_Calling_Thread then Crom.C.Run_In_Calling_Thread else 0),
      At_Most_Ns           => To_Ns (S.At_Most),
      Priority             => Interfaces.Integer_32 (S.Priority),
      Offset_Ns            => To_Ns (S.Offset));

   function To_Report (R : Crom.C.Run_Report) return Run_Report renames Crom.Glue.To_Report;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;

   --  The first exception of the code, kept to be raised once the run is over.
   procedure Keep (K : in out Code; Error : Ada.Exceptions.Exception_Occurrence) is
   begin
      if not K.Failed then
         K.Failed := True;
         Ada.Exceptions.Save_Occurrence (K.Failure, Error);
         --  An activity its component keeps: the run that ends with it has no list of it.
         if K.Kept then
            Keep_Failure (Error);
         end if;
      end if;
   end Keep;

   procedure Reraise (K : Code) is
   begin
      if K.Failed then
         Ada.Exceptions.Reraise_Occurrence (K.Failure);
      end if;
   end Reraise;

   --  A step, called by the core from a task (a thread) it made: one the Ada run time
   --  knows from here on, so that exceptions and tasking work in it.
   function On_Step_C
     (User : System.Address; Step : System.Address; T : access constant Crom.C.Tick) return Interfaces.C.int
     with Convention => C;

   function On_Step_C
     (User : System.Address; Step : System.Address; T : access constant Crom.C.Tick) return Interfaces.C.int
   is
      K       : constant Codes.Object_Pointer := Codes.To_Pointer (User);
      Ignored : constant System.Address := GNAT.Threads.Register_Thread;
   begin
      declare
         Context : Cycle :=
           (Handle  => Step,
            In_Step => True,
            Number  => T.Cycle,
            Now_Ns  => T.Now_Ns,
            Late    => To_Duration (T.Late_Ns),
            Reset   => T.Time_Reset /= 0,
            Moved   => T.Mode_Changed /= 0,
            Misses  => T.Deadline_Misses,
            Lost    => T.Skipped);
      begin
         K.Step.On_Step (Context);
      end;
      return 0;
   exception
      --  Nothing may propagate through the C interface: kept, and the run ends.
      when Error : others =>
         Keep (K.all, Error);
         return Status_Failed;
   end On_Step_C;

   function To_Transition (T : Interfaces.Integer_32) return Transition is
     (case T is
        when 1 => Configure,
        when 2 => Cleanup,
        when 3 => Activate,
        when 4 => Deactivate,
        when 5 => Shutdown,
        when others => Error);

   function On_Transition_C (User : System.Address; T : Interfaces.Integer_32) return Interfaces.C.C_bool
     with Convention => C;

   function On_Transition_C (User : System.Address; T : Interfaces.Integer_32) return Interfaces.C.C_bool is
      K       : constant Codes.Object_Pointer := Codes.To_Pointer (User);
      Ignored : constant System.Address := GNAT.Threads.Register_Thread;
   begin
      return Interfaces.C.C_bool (K.Transition.On_Transition (To_Transition (T)));
   exception
      --  Refused, and raised once the run is over.
      when Error : others =>
         Keep (K.all, Error);
         Fail_Transition (Error);
         return Interfaces.C.False;
   end On_Transition_C;

   --  What raises is no rate: the run ends, and the exception leaves it.
   function Asked (K : in out Code; Rate : Rate_Access) return Interfaces.C.double is
      Ignored : constant System.Address := GNAT.Threads.Register_Thread;
   begin
      return Interfaces.C.double (Rate.Hertz);
   exception
      when Error : others =>
         Keep (K, Error);
         return 0.0;
   end Asked;

   function On_Rate_C (User : System.Address) return Interfaces.C.double
     with Convention => C;

   function On_Rate_C (User : System.Address) return Interfaces.C.double is
      K : constant Codes.Object_Pointer := Codes.To_Pointer (User);
   begin
      return Asked (K.all, K.Rate);
   end On_Rate_C;

   function On_At_Most_C (User : System.Address) return Interfaces.C.double
     with Convention => C;

   function On_At_Most_C (User : System.Address) return Interfaces.C.double is
      K : constant Codes.Object_Pointer := Codes.To_Pointer (User);
   begin
      return Asked (K.all, K.At_Most);
   end On_At_Most_C;

   function Stage_Of (K : not null access Code; Ports : Crom.C.Port_Array) return Crom.C.Stage is
     (Size        => Crom.C.Stage_Size,
      Component   => System.Null_Address,
      Cycle       => System.Null_Address,
      Period_Ns   => 0,
      Deadline_Ns => 0,
      Start_State => 0,
      Ports       => (if Ports'Length = 0 then System.Null_Address else Ports (Ports'First)'Address),
      Port_Count  => Interfaces.C.size_t (Ports'Length),
      Step        => On_Step_C'Access,
      Transition  => (if K.Transition = null then null else On_Transition_C'Access),
      User        => K.all'Address,
      Raises           => System.Null_Address,
      Raises_Count     => 0,
      On               => System.Null_Address,
      On_Count         => 0,
      At_Most_Every_Ns => 0,
      Rate             => (if K.Rate = null then null else On_Rate_C'Access),
      At_Most_Rate     => (if K.At_Most = null then null else On_At_Most_C'Access),
      On_New_Data      => Interfaces.C.C_bool (False));

   ---------------
   -- Port sets --
   ---------------

   function Image (N : Natural) return String is (Ada.Strings.Fixed.Trim (Natural'Image (N), Ada.Strings.Left));

   --  P by reference: what it is connected to is looked at when the run starts.
   function Ref_Of (P : in out Any_Port'Class) return Port_Ref is
     (Port => P'Unchecked_Access,
      Life => Held (P.Life),
      What => Ada.Strings.Unbounded.To_Unbounded_String (Ada.Tags.Expanded_Name (P'Tag)));

   procedure Own (Set : in out Port_Set; P : in out Any_Port'Class) is
   begin
      if Natural (Set.Items.Length) = Max_Ports then
         raise Argument_Error with "at most" & Integer'Image (Max_Ports) & " ports";
      end if;
      Set.Items.Append (Ref_Of (P));
   end Own;

   --  The ports Refs name now, for Whose: one finalized or not connected says which and why.
   function Resolve (Refs : Port_Refs.Vector; Whose : String; Role : String) return Crom.C.Port_Array is
      use Ada.Strings.Unbounded;
      Count : constant Natural := Natural (Refs.Length);
   begin
      return Ports : Crom.C.Port_Array (1 .. Count) do
         for Index in 1 .. Count loop
            declare
               R     : constant Port_Ref := Refs (Index);
               Which : constant String :=
                 Whose & ": " & Role & " " & Image (Index) & " of the " & Image (Count) & " it names (a "
                 & To_String (R.What) & ")";
            begin
               if not Alive (R.Life) then
                  raise Argument_Error with
                    Which & " was finalized before the run: a port a run names lives while it runs";
               end if;
               if R.Port.Handle = System.Null_Address or else R.Port.Kind = 0 then
                  raise Argument_Error with Which & " is not connected, or was closed: connect it before the run";
               end if;
               Ports (Index) := (Kind => R.Port.Kind, Handle => R.Port.Handle);
            end;
         end loop;
      end return;
   end Resolve;

   ----------------
   -- Activities --
   ----------------

   type Handle_List is array (Positive range <>) of aliased System.Address with Convention => C;

   --  Triggers by reference, each made already.
   function Refs_Of (Triggers : Trigger_List) return Trigger_Refs.Vector is
   begin
      return Refs : Trigger_Refs.Vector do
         for T of Triggers loop
            if T = null or else T.Handle = System.Null_Address then
               raise Argument_Error with "a trigger is null, or was not created";
            end if;
            Refs.Append ((Trigger => T, Life => Held (T.Life)));
         end loop;
      end return;
   end Refs_Of;

   --  The triggers Refs name now, for Whose.
   function Handles_Of (Refs : Trigger_Refs.Vector; Whose : String) return Handle_List is
   begin
      return Handles : Handle_List (1 .. Natural (Refs.Length)) do
         for Index in Handles'Range loop
            if not Alive (Refs (Index).Life) or else Refs (Index).Trigger.Handle = System.Null_Address then
               raise Argument_Error with Whose & ": a trigger it names was finalized or closed before the run";
            end if;
            Handles (Index) := Refs (Index).Trigger.Handle;
         end loop;
      end return;
   end Handles_Of;

   package Activity_Lists is new Ada.Containers.Doubly_Linked_Lists (Activity_Access);

   --  The activities components keep, to be given their steps when their run starts.
   protected Registry is
      procedure Add (A : Activity_Access);
      procedure Remove (A : Activity_Access);
      function Kept_By (Component : System.Address) return Activity_List;
   private
      Items : Activity_Lists.List;
   end Registry;

   protected body Registry is
      procedure Add (A : Activity_Access) is
      begin
         Items.Append (A);
      end Add;

      procedure Remove (A : Activity_Access) is
         Where : Activity_Lists.Cursor := Items.Find (A);
      begin
         if Activity_Lists.Has_Element (Where) then
            Items.Delete (Where);
         end if;
      end Remove;

      function Kept_By (Component : System.Address) return Activity_List is
         Count : Natural := 0;
      begin
         for A of Items loop
            if A.Component = Component then
               Count := Count + 1;
            end if;
         end loop;
         return Result : Activity_List (1 .. Count) do
            Count := 0;
            for A of Items loop
               if A.Component = Component then
                  Count := Count + 1;
                  Result (Count) := A;
               end if;
            end loop;
         end return;
      end Kept_By;
   end Registry;

   --  Gives the core what A names, found now, and its step (D-179): told what else wakes it,
   --  then given its step (D-162). Once.
   procedure Bind (A : in out Activity'Class) is
      Whose : constant String := Ada.Strings.Unbounded.To_String (A.Whose);
   begin
      if A.Bound or else A.Handle = System.Null_Address then
         return;
      end if;
      declare
         Ports  : aliased constant Crom.C.Port_Array := Resolve (A.Ports, Whose, "port");
         Inputs : aliased constant Crom.C.Port_Array := Resolve (A.Data_Of, Whose, "input whose data wakes it");
         Raised : aliased constant Handle_List := Handles_Of (A.Raises, Whose);
         Waking : aliased constant Handle_List := Handles_Of (A.On, Whose);
         Data   : aliased Handle_List (1 .. Natural'Max (Inputs'Length, 1)) := (others => System.Null_Address);
         Stage  : aliased Crom.C.Stage := Stage_Of (A.Code'Access, Ports);
      begin
         if Raised'Length > 0 then
            Stage.Raises := Raised'Address;
            Stage.Raises_Count := Interfaces.C.size_t (Raised'Length);
         end if;
         if Waking'Length > 0 then
            Stage.On := Waking'Address;
            Stage.On_Count := Interfaces.C.size_t (Waking'Length);
         end if;
         if Inputs'Length > 0 then
            for Index in Inputs'Range loop
               Data (Index) := Inputs (Index).Handle;
            end loop;
            Check
              (Integer
                 (Crom.C.Activity_On_New_Data_Of (A.Handle, Data'Address, Interfaces.C.size_t (Inputs'Length))));
         end if;
         Check (Integer (Crom.C.Activity_Set_Step (A.Handle, Stage'Access)));
      end;
      A.Bound := True;
   end Bind;

   function Component_Name (Handle : System.Address) return String is
     (Interfaces.C.Strings.Value (Crom.C.Component_Name (Handle)));

   --  An activity of the component of Handle_C (Null_Address: of the process, D-124), or its
   --  declared schedule (Declared, D-174: Name is not used).
   procedure Create_Of
     (A        : in out Activity;
      Handle_C : System.Address;
      Name     : String;
      S        : Schedule;
      Ports    : Port_Set;
      Handler  : not null access Step_Handler'Class;
      Raises   : Trigger_List := No_Triggers;
      On       : Trigger_List := No_Triggers;
      Declared : Boolean := False;
      Hz_From  : access Rate_Source'Class := null;
      Data_Of  : access constant Input_Set := null;
      Topics   : Topic_List := No_Topics)
   is
      use Ada.Strings.Unbounded;
      type Text_Array is array (Positive range <>) of Interfaces.C.Strings.chars_ptr with Convention => C;
      Settings : aliased constant Crom.C.Schedule := To_C (S);
      Handle   : aliased System.Address := System.Null_Address;
      Raised   : constant Trigger_Refs.Vector := Refs_Of (Raises);
      Waking   : constant Trigger_Refs.Vector := Refs_Of (On);
      Given    : Text_Array (1 .. Topics'Length) := (others => Interfaces.C.Strings.Null_Ptr);
      Status   : Integer := 0;
   begin
      Finalize (A);
      A.Code.Step := Handler.all'Unchecked_Access;
      A.Code.Transition := null;
      A.Code.Rate := (if Hz_From = null then null else Hz_From.all'Unchecked_Access);
      A.Code.Failed := False;
      A.Code.Kept := Handle_C /= System.Null_Address;
      A.Component := Handle_C;
      A.Ports := Ports.Items;
      A.Raises := Raised;
      A.On := Waking;
      A.Data_Of.Clear;
      if Data_Of /= null then
         for Index in 1 .. Data_Of.Count loop
            A.Data_Of.Append (Ref_Of (Data_Of.Items (Index).all));
         end loop;
      end if;
      A.Bound := False;
      --  Made now, given its ports and its step when the run starts (D-179).
      if Declared then
         Check (Integer (Crom.C.Component_Schedule (Handle_C, Settings'Access, null, Handle'Access)));
      else
         Check
           (Integer
              (Crom.C.Activity_Create
                 (Handle_C, To_C (Name, "the name of the activity"), Settings'Access, null, Handle'Access)));
      end if;
      A.Handle := Handle;
      A.Whose :=
        To_Unbounded_String
          ((if Handle_C = System.Null_Address then "activity '" & Name & "' of the process"
            elsif Declared then "component '" & Component_Name (Handle_C) & "' (its schedule)"
            else "activity '" & Name & "' of component '" & Component_Name (Handle_C) & "'"));
      if Handle_C /= System.Null_Address then
         Registry.Add (A'Unchecked_Access);
      end if;
      if Topics'Length > 0 then
         for Index in Topics'Range loop
            Given (Index - Topics'First + 1) := Interfaces.C.Strings.New_String (To_String (Topics (Index)));
         end loop;
         Status := Integer (Crom.C.Activity_On_Topics (Handle, Given'Address, Interfaces.C.size_t (Given'Length)));
         for Text of Given loop
            Interfaces.C.Strings.Free (Text);
         end loop;
         Check (Status);
      end if;
   end Create_Of;

   procedure Create
     (A       : in out Activity;
      Node    : in out Component'Class;
      Name    : String;
      S       : Schedule;
      Ports   : Port_Set;
      Handler : not null access Step_Handler'Class;
      Raises  : Trigger_List := No_Triggers;
      On      : Trigger_List := No_Triggers;
      Hz_From : access Rate_Source'Class := null;
      Data_Of : access constant Input_Set := null;
      Topics  : Topic_List := No_Topics) is
   begin
      Create_Of (A, Handle_Of (Node), Name, S, Ports, Handler, Raises, On, False, Hz_From, Data_Of, Topics);
   end Create;

   procedure Set_Schedule
     (A       : in out Activity;
      Node    : in out Component'Class;
      S       : Schedule;
      Ports   : Port_Set;
      Handler : not null access Step_Handler'Class;
      Raises  : Trigger_List := No_Triggers;
      On      : Trigger_List := No_Triggers;
      Hz_From : access Rate_Source'Class := null;
      Data_Of : access constant Input_Set := null;
      Topics  : Topic_List := No_Topics) is
   begin
      Create_Of (A, Handle_Of (Node), "", S, Ports, Handler, Raises, On, True, Hz_From, Data_Of, Topics);
   end Set_Schedule;

   procedure Create (T : in out Trigger; Node : in out Component'Class; Name : String) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check
        (Integer (Crom.C.Component_Trigger (Handle_Of (Node), To_C (Name, "the name of the trigger"), Handle'Access)));
      Finalize (T);
      T.Handle := Handle;
   end Create;

   procedure Create
     (A       : in out Activity;
      Name    : String;
      S       : Schedule;
      Ports   : Port_Set;
      Handler : not null access Step_Handler'Class) is
   begin
      Create_Of (A, System.Null_Address, Name, S, Ports, Handler);
   end Create;

   overriding procedure Finalize (A : in out Activity) is
      Handle : constant System.Address := A.Handle;
   begin
      A.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         if A.Component /= System.Null_Address then
            Registry.Remove (A'Unchecked_Access);
         end if;
         Crom.C.Activity_Destroy (Handle);
      end if;
   end Finalize;

   ---------------
   -- Sequences --
   ---------------

   procedure Create (Q : in out Sequence; Name : String; S : Schedule) is
      Settings : aliased constant Crom.C.Schedule := To_C (S);
      Handle   : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Chain_Create (To_C (Name, "the name of the sequence"), Settings'Access, Handle'Access)));
      Finalize (Q);
      Q.Handle := Handle;
      Q.Name := Ada.Strings.Unbounded.To_Unbounded_String (Name);
      Q.Count := 0;
      Q.Added := 0;
   end Create;

   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      if Q.Handle = System.Null_Address then
         raise Argument_Error with "this sequence was not created, or already ran";
      end if;
      Check (Integer (Crom.C.Chain_Trigger (Q.Handle, To_C (Name, "the name of the trigger"), Handle'Access)));
      Finalize (T);
      T.Handle := Handle;
   end Create;

   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String; Topics : Topic_List) is
      use Ada.Strings.Unbounded;
      type Text_Array is array (Positive range <>) of Interfaces.C.Strings.chars_ptr with Convention => C;
      Handle : aliased System.Address := System.Null_Address;
      Given  : Text_Array (1 .. Topics'Length) := (others => Interfaces.C.Strings.Null_Ptr);
      Status : Integer;
   begin
      if Q.Handle = System.Null_Address then
         raise Argument_Error with "this sequence was not created, or already ran";
      end if;
      for Index in Topics'Range loop
         Given (Index - Topics'First + 1) := Interfaces.C.Strings.New_String (To_String (Topics (Index)));
      end loop;
      Status := Integer
        (Crom.C.Chain_Trigger_On
           (Q.Handle, To_C (Name, "the name of the trigger"),
            (if Given'Length = 0 then System.Null_Address else Given'Address),
            Interfaces.C.size_t (Given'Length), Handle'Access));
      for Text of Given loop
         Interfaces.C.Strings.Free (Text);
      end loop;
      Check (Status);
      Finalize (T);
      T.Handle := Handle;
   end Create;

   procedure Create (T : in out Trigger; Q : in out Sequence'Class; Name : String; Inputs : Input_Set) is
      Handle  : aliased System.Address := System.Null_Address;
      Handles : array (1 .. Natural'Max (Inputs.Count, 1)) of System.Address := (others => System.Null_Address);
   begin
      if Q.Handle = System.Null_Address then
         raise Argument_Error with "this sequence was not created, or already ran";
      end if;
      for Index in 1 .. Inputs.Count loop
         Handles (Index) := Inputs.Items (Index).Handle;
      end loop;
      Check (Integer
        (Crom.C.Chain_Trigger_On_Ports
           (Q.Handle, To_C (Name, "the name of the trigger"),
            (if Inputs.Count = 0 then System.Null_Address else Handles'Address),
            Interfaces.C.size_t (Inputs.Count), Handle'Access)));
      Finalize (T);
      T.Handle := Handle;
   end Create;

   procedure Watch (T : in out Trigger; Inputs : Input_Set) is
      Handles : array (1 .. Natural'Max (Inputs.Count, 1)) of System.Address := (others => System.Null_Address);
   begin
      if T.Handle = System.Null_Address then
         raise Argument_Error with "this trigger was not created";
      end if;
      for Index in 1 .. Inputs.Count loop
         Handles (Index) := Inputs.Items (Index).Handle;
      end loop;
      Check (Integer
        (Crom.C.Trigger_Watch
           (T.Handle, (if Inputs.Count = 0 then System.Null_Address else Handles'Address),
            Interfaces.C.size_t (Inputs.Count))));
   end Watch;

   function Fired (T : Trigger) return Boolean is
      Result : aliased Interfaces.C.C_bool := Interfaces.C.C_bool (False);
   begin
      if T.Handle /= System.Null_Address then
         Check (Integer (Crom.C.Trigger_Fired (T.Handle, Result'Access)));
      end if;
      return Boolean (Result);
   end Fired;

   function Has_New (T : Trigger; Index : Positive) return Boolean is
      Result : aliased Interfaces.C.C_bool := Interfaces.C.C_bool (False);
   begin
      if T.Handle /= System.Null_Address then
         Check (Integer (Crom.C.Trigger_Has_New (T.Handle, Interfaces.C.size_t (Index - 1), Result'Access)));
      end if;
      return Boolean (Result);
   end Has_New;

   function Has_New (T : Trigger; Topic : String) return Boolean is
      Result : aliased Interfaces.C.C_bool := Interfaces.C.C_bool (False);
   begin
      if T.Handle /= System.Null_Address then
         Check (Integer
           (Crom.C.Trigger_Has_New_Topic (T.Handle, To_C (Topic, "the topic"), Result'Access)));
      end if;
      return Boolean (Result);
   end Has_New;

   procedure Raise_It (T : Trigger) is
   begin
      if T.Handle = System.Null_Address then
         raise Argument_Error with "this trigger was not created";
      end if;
      Check (Integer (Crom.C.Trigger_Raise (T.Handle)));
   end Raise_It;

   overriding procedure Finalize (T : in out Trigger) is
      Handle : constant System.Address := T.Handle;
   begin
      T.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Trigger_Destroy (Handle);
      end if;
   end Finalize;


   procedure Add
     (Q             : in out Sequence;
      Node          : in out Component'Class;
      Ports         : Port_Set;
      Handler       : not null access Step_Handler'Class;
      Cycle_Name    : String := "";
      Period        : Duration := 0.0;
      Deadline      : Duration := 0.0;
      On_Transition : access Transition_Handler'Class := null;
      Hz_From       : access Rate_Source'Class := null;
      Raises        : Trigger_List := No_Triggers;
      On            : Trigger_List := No_Triggers;
      At_Most       : Duration := 0.0;
      At_Most_From  : access Rate_Source'Class := null;
      On_New_Data   : Boolean := False;
      On_Request    : Boolean := False)
   is
      use Ada.Strings.Unbounded;
      Checked_Name : constant Interfaces.C.char_array := To_C (Cycle_Name, "the name of the cycle");
      Raised       : constant Trigger_Refs.Vector := Refs_Of (Raises);
      Heard        : constant Trigger_Refs.Vector := Refs_Of (On);
      pragma Unreferenced (Checked_Name);
   begin
      if Q.Handle = System.Null_Address then
         raise Argument_Error with "this sequence was not created, or already ran";
      end if;
      if Q.Count = Max_Stages then
         raise Argument_Error with "at most" & Integer'Image (Max_Stages) & " components in a sequence";
      end if;
      declare
         K : Code renames Q.Codes (Q.Count + 1);
         P : Stage_Plan renames Q.Plans (Q.Count + 1);
      begin
         K.Step := Handler.all'Unchecked_Access;
         K.Transition := (if On_Transition = null then null else On_Transition.all'Unchecked_Access);
         K.Rate := (if Hz_From = null then null else Hz_From.all'Unchecked_Access);
         K.At_Most := (if At_Most_From = null then null else At_Most_From.all'Unchecked_Access);
         K.Failed := False;
         --  Added to the core with its ports when the run starts (D-179).
         P :=
           (Component   => Handle_Of (Node),
            Whose       =>
              To_Unbounded_String
                ("sequence '" & To_String (Q.Name) & "', step" & Positive'Image (Q.Count + 1) & " (component '"
                 & Name (Node) & "')"),
            Cycle_Name  => To_Unbounded_String (Cycle_Name),
            Period      => Period,
            Deadline    => Deadline,
            At_Most     => At_Most,
            On_New_Data => On_New_Data,
            On_Request  => On_Request,
            Ports       => Ports.Items,
            Raises      => Raised,
            On          => Heard);
      end;
      Q.Count := Q.Count + 1;
   end Add;

   --  Gives the core the components of Q not given yet, their ports found now (D-179).
   procedure Bind (Q : in out Sequence'Class) is
      use Ada.Strings.Unbounded;
   begin
      if Q.Handle = System.Null_Address then
         raise Argument_Error with "this sequence was not created, or already ran";
      end if;
      while Q.Added < Q.Count loop
         declare
            P      : Stage_Plan renames Q.Plans (Q.Added + 1);
            Whose  : constant String := To_String (P.Whose);
            Name   : aliased Interfaces.C.char_array := To_C (To_String (P.Cycle_Name), "the name of the cycle");
            Ports  : aliased constant Crom.C.Port_Array := Resolve (P.Ports, Whose, "port");
            Raised : aliased constant Handle_List := Handles_Of (P.Raises, Whose);
            Heard  : aliased constant Handle_List := Handles_Of (P.On, Whose);
            Stage  : aliased Crom.C.Stage := Stage_Of (Q.Codes (Q.Added + 1)'Access, Ports);
         begin
            Stage.Component := P.Component;
            Stage.Cycle := (if Length (P.Cycle_Name) = 0 then System.Null_Address else Name'Address);
            Stage.Period_Ns := To_Ns (P.Period);
            Stage.Deadline_Ns := To_Ns (P.Deadline);
            Stage.Raises := Raised'Address;
            Stage.Raises_Count := Raised'Length;
            Stage.On := Heard'Address;
            Stage.On_Count := Heard'Length;
            Stage.At_Most_Every_Ns := To_Ns (P.At_Most);
            Stage.On_New_Data := Interfaces.C.C_bool (P.On_New_Data);
            if P.On_Request then
               Check (Integer (Crom.C.Chain_Add_On_Request (Q.Handle, Stage'Access)));
            else
               Check (Integer (Crom.C.Chain_Add (Q.Handle, Stage'Access)));
            end if;
         end;
         Q.Added := Q.Added + 1;
      end loop;
   end Bind;

   function Length (Q : Sequence) return Natural is (Q.Count);

   procedure Run (Q : in out Sequence; Whole : out Run_Report; Stages : out Report_List) is
      Total  : aliased Crom.C.Run_Report := Crom.C.Empty_Run_Report;
      Each   : array (1 .. Natural'Max (Q.Count, 1)) of aliased Crom.C.Run_Report :=
        (others => Crom.C.Empty_Run_Report);
      Status : Interfaces.C.int;
   begin
      Bind (Q);
      Status := Crom.C.Chain_Run (Q.Handle, Total'Access, Each'Address, Interfaces.C.size_t (Q.Count));
      for Index in 1 .. Q.Count loop
         Reraise (Q.Codes (Index));
      end loop;
      Check (Integer (Status));
      Whole := To_Report (Total);
      for Index in Stages'Range loop
         exit when Index - Stages'First + 1 > Q.Count;
         Stages (Index) := To_Report (Each (Index - Stages'First + 1));
      end loop;
   end Run;

   overriding procedure Finalize (Q : in out Sequence) is
      Handle : constant System.Address := Q.Handle;
   begin
      Q.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Chain_Destroy (Handle);
      end if;
   end Finalize;

   ---------
   -- Run --
   ---------

   --  The code of the component of the process for the transitions of its runs.
   Process_Code : aliased Code;

   procedure Set_On_Transition (Handler : access Transition_Handler'Class) is
   begin
      Process_Code.Transition := (if Handler = null then null else Handler.all'Unchecked_Access);
   end Set_On_Transition;

   --  The state the runs of the process start in (crom_state_t); 0: active.
   Process_Start : Interfaces.Integer_32 := 0;

   procedure Start_In (State : Lifecycle_State) is
   begin
      if State = Finalized then
         raise Argument_Error with "the process starts unconfigured, inactive or active";
      end if;
      Process_Start := Lifecycle_State'Pos (State) + 1;
   end Start_In;

   type Address_List is array (Positive range <>) of aliased System.Address with Convention => C;

   --  Runs them: the components of Nodes (none: the component of the process, D-124) with
   --  every activity each keeps, Activities (of the process) and Chains.
   procedure Run_Of
     (Nodes      : Component_List;
      Activities : Activity_List;
      Chains     : Sequence_List;
      Reports    : out Report_List)
   is
      Node_Handles     : Address_List (1 .. Natural'Max (Nodes'Length, 1)) := (others => System.Null_Address);
      Activity_Handles : Address_List (1 .. Natural'Max (Activities'Length, 1)) := (others => System.Null_Address);
      Chain_Handles    : Address_List (1 .. Natural'Max (Chains'Length, 1)) := (others => System.Null_Address);
      Each             : array (1 .. Natural'Max (Reports'Length, 1)) of aliased Crom.C.Run_Report :=
        (others => Crom.C.Empty_Run_Report);
      Status           : Interfaces.C.int;
      Failed           : Boolean;
      Failure          : Ada.Exceptions.Exception_Occurrence;
   begin
      for Index in Nodes'Range loop
         if Nodes (Index) = null then
            raise Argument_Error with "a component is null";
         end if;
         Node_Handles (Index - Nodes'First + 1) := Handle_Of (Nodes (Index).all);
      end loop;
      for Index in Activities'Range loop
         if Activities (Index) = null then
            raise Argument_Error with "an activity is null";
         end if;
         Activity_Handles (Index - Activities'First + 1) := Activities (Index).Handle;
      end loop;
      for Index in Chains'Range loop
         if Chains (Index) = null then
            raise Argument_Error with "a chain is null";
         end if;
         Chain_Handles (Index - Chains'First + 1) := Chains (Index).Handle;
      end loop;
      --  What each names is found now, whatever the order things were made in (D-179).
      for Handle of Node_Handles (1 .. Nodes'Length) loop
         for A of Registry.Kept_By (Handle) loop
            Bind (A.all);
         end loop;
      end loop;
      for A of Activities loop
         Bind (A.all);
      end loop;
      for Q of Chains loop
         if Q.Handle /= System.Null_Address then
            Bind (Q.all);
         end if;
      end loop;
      Process_Code.Failed := False;
      if Nodes'Length > 0 then
         Status :=
           Crom.C.Run_Components
             (Node_Handles'Address, Interfaces.C.size_t (Nodes'Length), Activity_Handles'Address,
              Interfaces.C.size_t (Activities'Length), Chain_Handles'Address, Interfaces.C.size_t (Chains'Length),
              Each'Address, Interfaces.C.size_t (Reports'Length));
      else
         Status :=
           Crom.C.Run
             (System.Null_Address, Process_Start,
              (if Process_Code.Transition = null then null else On_Transition_C'Access), Process_Code'Address,
              Activity_Handles'Address, Interfaces.C.size_t (Activities'Length), Chain_Handles'Address,
              Interfaces.C.size_t (Chains'Length), Each'Address, Interfaces.C.size_t (Reports'Length));
      end if;
      --  What the code raised first, before what the core says of it.
      Take_Failure (Failed, Failure);
      for A of Activities loop
         Reraise (A.Code);
      end loop;
      for Q of Chains loop
         for Index in 1 .. Q.Count loop
            Reraise (Q.Codes (Index));
         end loop;
      end loop;
      Reraise (Process_Code);
      if Failed then
         Ada.Exceptions.Reraise_Occurrence (Failure);
      end if;
      Check (Integer (Status));
      for Index in Reports'Range loop
         Reports (Index) := To_Report (Each (Index - Reports'First + 1));
      end loop;
   end Run_Of;

   procedure Run (Node : in out Component'Class; Reports : out Report_List) is
   begin
      Run_Of ((1 => Node'Unchecked_Access), No_Activities, No_Sequences, Reports);
   end Run;

   procedure Run (Node : in out Component'Class; Report : out Run_Report) is
      Reports : Report_List (1 .. 1);
   begin
      Run (Node, Reports);
      Report := Reports (1);
   end Run;

   procedure Run (Node : in out Component'Class; Chains : Sequence_List; Reports : out Report_List) is
   begin
      Run_Of ((1 => Node'Unchecked_Access), No_Activities, Chains, Reports);
   end Run;

   procedure Run (Nodes : Component_List; Chains : Sequence_List; Reports : out Report_List) is
   begin
      if Nodes'Length = 0 then
         raise Argument_Error with "a run of components takes one at least";
      end if;
      Run_Of (Nodes, No_Activities, Chains, Reports);
   end Run;

   procedure Run (Activities : Activity_List; Reports : out Report_List) is
   begin
      Run_Of ((1 .. 0 => null), Activities, No_Sequences, Reports);
   end Run;

   procedure Run (Activities : Activity_List; Chains : Sequence_List; Reports : out Report_List) is
   begin
      Run_Of ((1 .. 0 => null), Activities, Chains, Reports);
   end Run;

   ----------------------
   -- Guarded states --
   ----------------------

   type Guarded_Box is record
      Target : access Guarded_Call'Class;
   end record;

   package Boxes is new System.Address_To_Access_Conversions (Guarded_Box);

   --  Called back in the task that asked, holding the state.
   procedure On_Guarded_C (User : System.Address)
     with Convention => C;

   procedure On_Guarded_C (User : System.Address) is
      B : constant Boxes.Object_Pointer := Boxes.To_Pointer (User);
   begin
      B.Target.Call;
   exception
      --  Nothing may propagate through the C interface: kept, raised once given back.
      when Error : others =>
         B.Target.Raised := True;
         Ada.Exceptions.Save_Occurrence (B.Target.Failure, Error);
         --  It did not finish: the state may be half updated.
         declare
            Ignored : constant Interfaces.C.int := Crom.C.Guarded_Poison (B.Target.Handle);
         begin
            null;
         end;
   end On_Guarded_C;

   procedure Use_Guarded (Handle : System.Address; K : in out Guarded_Call'Class; Recover : Boolean := False) is
      B : aliased Guarded_Box := (Target => K'Unchecked_Access);
      User : constant System.Address := Boxes.To_Address (B'Unchecked_Access);
   begin
      K.Handle := Handle;
      if Recover then
         Check (Integer (Crom.C.Guarded_Recover (Handle, On_Guarded_C'Access, User)));
      else
         Check (Integer (Crom.C.Guarded_With (Handle, On_Guarded_C'Access, User)));
      end if;
      if K.Raised then
         Ada.Exceptions.Reraise_Occurrence (K.Failure);
      end if;
   end Use_Guarded;

end Crom.Activities;
