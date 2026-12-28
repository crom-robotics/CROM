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


with Ada.Unchecked_Conversion;
with Crom.Glue;
with Interfaces.C;
with Interfaces.C.Strings;
with Crom.C;

package body Crom.Manage is

   use type System.Address;
   use type Interfaces.Integer_32;
   use type Interfaces.Integer_64;
   use type Interfaces.C.Strings.chars_ptr;

   function Text (P : Interfaces.C.Strings.chars_ptr) return Unbounded_String is
     (if P = Interfaces.C.Strings.Null_Ptr then Null_Unbounded_String
      else To_Unbounded_String (Interfaces.C.Strings.Value (P)));

   function Span (Ns : Interfaces.Integer_64) return Duration is
     (Duration (Long_Float (Ns) / 1.0E9));

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;

   --  A text for C that may not hold a NUL, as To_C says.
   function To_C_Name (Text : String) return String is
     (Interfaces.C.To_Ada (To_C (Text, "a parameter's name or text")));

   function To_Address is new Ada.Unchecked_Conversion (Interfaces.C.Strings.chars_ptr, System.Address);

   function Observe (C : Component'Class; Node : String) return Component_View is
      Answer : aliased System.Address := System.Null_Address;
      View   : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Observe_Component (Handle_Of (C), To_C (Node, "the node"), Answer'Access, View'Access)));
      declare
         V : Crom.C.Component_View
           with Import, Address => View;
         type Cycle_Array is array (Positive range <>) of Crom.C.Cycle_View
           with Convention => C;
         function Cycle_List is new Crom.C.Listed (Crom.C.Cycle_View, Cycle_Array);
         Cycles : constant Cycle_Array := Cycle_List (V.Cycles, Natural (V.Cycle_Count));
         Result : Component_View;
      begin
         Result.Node := Text (V.Node);
         Result.Managed := V.State in 1 .. 4;
         if Result.Managed then
            Result.State := Lifecycle_State'Val (Integer (V.State) - 1);
         end if;
         Result.Cause := Text (V.Cause);
         Result.Stuck := V.Stuck_Ns >= 0;
         Result.Stuck_For := (if Result.Stuck then Span (V.Stuck_Ns) else 0.0);
         Result.Pid := V.Pid;
         for K of Cycles loop
            Result.Cycles.Append
              ((Name => Text (K.Name), Role => Text (K.Role), Period => Span (K.Period_Ns),
                Deadline => Span (K.Deadline_Ns), Cycle => K.Cycle, Steps => K.Steps, Held => K.Held,
                Deadline_Misses => K.Deadline_Misses, Skipped => K.Skipped, Last_Step => Span (K.Last_Step_Ns),
                Max_Step => Span (K.Max_Step_Ns), Max_Late => Span (K.Max_Late_Ns),
                Rt_Priority => Natural (Interfaces.Integer_32'Max (K.Rt_Priority, 0)), Lock_Waits => K.Lock_Waits,
                Lock_Max_Wait => Span (K.Lock_Max_Wait_Ns), Lock_Max_Hold => Span (K.Lock_Max_Hold_Ns),
                Withheld => K.Withheld));
         end loop;
         Crom.C.Observed_Free (Answer);
         return Result;
      end;
   end Observe;

   procedure Create (W : in out Topic_Watch; C : Component'Class; Topic : String) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Topic_Watch_Create (Handle_Of (C), To_C (Topic, "the topic"), Handle'Access)));
      if W.Handle /= System.Null_Address then
         Crom.C.Topic_Watch_Destroy (W.Handle);
      end if;
      W.Handle := Handle;
   end Create;

   function Look (W : in out Topic_Watch) return Topic_View is
      V : aliased Crom.C.Topic_View := (Crom.C.Topic_View_Size, 0, 0.0, 0, 0, 0, 0);
   begin
      if W.Handle = System.Null_Address then
         raise Argument_Error with "this topic watch was not created";
      end if;
      Check (Integer (Crom.C.Topic_Watch_Look (W.Handle, V'Access)));
      return
        (Writers => Natural (V.Writers), Has_Hz => Long_Float (V.Hz) >= 0.0,
         Hz      => Long_Float'Max (Long_Float (V.Hz), 0.0), Has_Age => V.Age_Ns >= 0,
         Age     => (if V.Age_Ns >= 0 then Span (V.Age_Ns) else 0.0),
         Size    => (if V.Message_Size >= 0
                     then Integer (Interfaces.Integer_64'Min (V.Message_Size, Interfaces.Integer_64 (Integer'Last)))
                     else -1),
         Memory  => V.Memory);
   end Look;

   overriding procedure Finalize (W : in out Topic_Watch) is
   begin
      if W.Handle /= System.Null_Address then
         Crom.C.Topic_Watch_Destroy (W.Handle);
         W.Handle := System.Null_Address;
      end if;
   end Finalize;

   --  A text the library gave, taken and freed.
   function Taken (P : Interfaces.C.Strings.chars_ptr) return String renames Crom.Glue.Taken;

   --  With a component, or without one (Null_Address: the domain of the environment).
   function View_Of (Handle : System.Address; What : String; Argument : String) return String is
      Json  : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      Arg   : aliased constant Interfaces.C.char_array := To_C (Argument, "the argument");
      Given : constant System.Address := (if Argument = "" then System.Null_Address else Arg'Address);
   begin
      Check (Integer (Crom.C.System_View (Handle, To_C (What, "what"), Given, Json'Access)));
      return Taken (Json);
   end View_Of;

   function System_View (C : Component'Class; What : String; Argument : String := "") return String is
     (View_Of (Handle_Of (C), What, Argument));

   function System_View (What : String; Argument : String := "") return String is
     (View_Of (System.Null_Address, What, Argument));

   procedure Watch_Of (W : in out System_Watch; Of_Handle : System.Address) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.System_Watch_Create (Of_Handle, Handle'Access)));
      if W.Handle /= System.Null_Address then
         Crom.C.System_Watch_Destroy (W.Handle);
      end if;
      W.Handle := Handle;
   end Watch_Of;

   procedure Create (W : in out System_Watch; C : Component'Class) is
   begin
      Watch_Of (W, Handle_Of (C));
   end Create;

   procedure Create (W : in out System_Watch) is
   begin
      Watch_Of (W, System.Null_Address);
   end Create;

   function Look (W : in out System_Watch) return String is
      Json : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      if W.Handle = System.Null_Address then
         raise Argument_Error with "this system watch was not created";
      end if;
      Check (Integer (Crom.C.System_Watch_Look (W.Handle, Json'Access)));
      return Taken (Json);
   end Look;

   function Graph (W : in out System_Watch; All_Of : Boolean := False) return String is
      Json : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      if W.Handle = System.Null_Address then
         raise Argument_Error with "this system watch was not created";
      end if;
      Check
        (Integer
           (Crom.C.System_Watch_Graph (W.Handle, Interfaces.C.C_bool (All_Of), Json'Access)));
      return Taken (Json);
   end Graph;

   function Usage (W : in out System_Watch) return String is
      Json : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      if W.Handle = System.Null_Address then
         raise Argument_Error with "this system watch was not created";
      end if;
      Check (Integer (Crom.C.System_Watch_Usage (W.Handle, Json'Access)));
      return Taken (Json);
   end Usage;

   overriding procedure Finalize (W : in out System_Watch) is
   begin
      if W.Handle /= System.Null_Address then
         Crom.C.System_Watch_Destroy (W.Handle);
         W.Handle := System.Null_Address;
      end if;
   end Finalize;

   --  The manager asking as Component (Null_Address: of the environment).
   procedure Made (M : in out Manager; Component : System.Address; Timeout : Duration) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Manager_Create (Component, Crom.C.To_Ns (Timeout), Handle'Access)));
      if M.Handle /= System.Null_Address then
         Crom.C.Manager_Destroy (M.Handle);
      end if;
      M.Handle := Handle;
   end Made;

   procedure Create (M : in out Manager; C : Component'Class; Timeout : Duration := 5.0) is
   begin
      Made (M, Handle_Of (C), Timeout);
   end Create;

   procedure Create (M : in out Manager; Timeout : Duration := 5.0) is
   begin
      Made (M, System.Null_Address, Timeout);
   end Create;

   function Code (T : Crom.Transition) return Interfaces.Integer_32 is
     (case T is
        when Configure => 1,
        when Cleanup => 2,
        when Activate => 3,
        when Deactivate => 4,
        when Shutdown => 5,
        when Error => 60);

   --  A follows the request of Handle from now on: the one before is let go.
   procedure Follow (A : in out Asked'Class; Handle : System.Address) is
   begin
      if A.Handle /= System.Null_Address then
         Crom.C.Asked_Destroy (A.Handle);
      end if;
      A.Handle := Handle;
   end Follow;

   procedure Transition (M : Manager; Node : String; T : Crom.Transition; A : in out Asked'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      if M.Handle = System.Null_Address then
         raise Argument_Error with "this manager was not created";
      end if;
      Check (Integer (Crom.C.Manager_Transition (M.Handle, To_C (Node, "the node"), Code (T), Handle'Access)));
      Follow (A, Handle);
   end Transition;

   procedure Set_Parameters
     (M : Manager; Node : String; Values : Crom.Parameters.Value_Maps.Map; A : in out Asked'Class)
   is
      use Crom.Parameters;
      type C_Values is array (Positive range <>) of aliased Crom.C.Param_Value with Convention => C;
      type C_Texts is array (Positive range <>) of aliased Interfaces.C.Strings.chars_ptr with Convention => C;
      type C_Bytes is array (Positive range <>) of aliased Interfaces.Unsigned_8 with Convention => C;
      type C_Integers is array (Positive range <>) of aliased Interfaces.Integer_64 with Convention => C;
      type C_Doubles is array (Positive range <>) of aliased Interfaces.C.double with Convention => C;

      Count  : constant Natural := Natural (Values.Length);
      Names  : C_Texts (1 .. Natural'Max (Count, 1)) := (others => Interfaces.C.Strings.Null_Ptr);
      Given  : C_Values (1 .. Natural'Max (Count, 1));
      --  Every text made for C, freed whatever happens.
      Texts  : C_Texts (1 .. Natural'Max (Count, 1)) := (others => Interfaces.C.Strings.Null_Ptr);
      Handle : aliased System.Address := System.Null_Address;

      procedure Free_All is
      begin
         for K in 1 .. Count loop
            Interfaces.C.Strings.Free (Names (K));
            Interfaces.C.Strings.Free (Texts (K));
         end loop;
      end Free_All;

      function Scalar (T : Param_Type) return Crom.C.Param_Value is
        (Kind => Interfaces.C.unsigned_char (Param_Type'Pos (T) + 1), Bool_Value => 0, Integer_Value => 0,
         Double_Value => 0.0, String_Value => System.Null_Address, List => System.Null_Address, Count => 0);

      --  Value K and those after it: the lists of each live on the stack until the request is
      --  made, at the end.
      procedure Fill (K : Positive; Position : Value_Maps.Cursor) is
         procedure Next is
         begin
            if K = Count then
               Check
                 (Integer
                    (Crom.C.Manager_Set_Parameters
                       (M.Handle, To_C (Node, "the node"), Names (1)'Address, Given (1)'Address,
                        Interfaces.C.size_t (Count), Handle'Access)));
            else
               Fill (K + 1, Value_Maps.Next (Position));
            end if;
         end Next;

         V : Param_Value renames Value_Maps.Element (Position);
      begin
         Names (K) := Interfaces.C.Strings.New_String (To_C_Name (Value_Maps.Key (Position)));
         Given (K) := Scalar (V.Of_Type);
         case V.Of_Type is
            when Boolean_Param =>
               Given (K).Bool_Value := Boolean'Pos (V.As_Boolean);
               Next;
            when Integer_Param =>
               Given (K).Integer_Value := V.As_Integer;
               Next;
            when Float_Param =>
               Given (K).Double_Value := Interfaces.C.double (V.As_Float);
               Next;
            when String_Param =>
               Texts (K) := Interfaces.C.Strings.New_String (To_C_Name (V.As_String));
               Given (K).String_Value := To_Address (Texts (K));
               Next;
            when Bytes_Param | Booleans_Param =>
               declare
                  List : C_Bytes (1 .. Natural'Max (V.Count, 1)) := (others => 0);
               begin
                  for I in 1 .. V.Count loop
                     List (I) :=
                       (if V.Of_Type = Bytes_Param then V.As_Bytes (I) else Boolean'Pos (V.As_Booleans (I)));
                  end loop;
                  Given (K).List := List (1)'Address;
                  Given (K).Count := Interfaces.C.size_t (V.Count);
                  Next;
               end;
            when Integers_Param =>
               declare
                  List : C_Integers (1 .. Natural'Max (V.Count, 1)) := (others => 0);
               begin
                  for I in 1 .. V.Count loop
                     List (I) := V.As_Integers (I);
                  end loop;
                  Given (K).List := List (1)'Address;
                  Given (K).Count := Interfaces.C.size_t (V.Count);
                  Next;
               end;
            when Floats_Param =>
               declare
                  List : C_Doubles (1 .. Natural'Max (V.Count, 1)) := (others => 0.0);
               begin
                  for I in 1 .. V.Count loop
                     List (I) := Interfaces.C.double (V.As_Floats (I));
                  end loop;
                  Given (K).List := List (1)'Address;
                  Given (K).Count := Interfaces.C.size_t (V.Count);
                  Next;
               end;
            when Strings_Param =>
               declare
                  Words : constant Natural := Natural (V.As_Strings.Length);
                  List  : C_Texts (1 .. Natural'Max (Words, 1)) := (others => Interfaces.C.Strings.Null_Ptr);
               begin
                  for I in 1 .. Words loop
                     List (I) := Interfaces.C.Strings.New_String (To_C_Name (V.As_Strings (I)));
                  end loop;
                  Given (K).List := List (1)'Address;
                  Given (K).Count := Interfaces.C.size_t (Words);
                  Next;
                  for I in 1 .. Words loop
                     Interfaces.C.Strings.Free (List (I));
                  end loop;
               exception
                  when others =>
                     for I in 1 .. Words loop
                        Interfaces.C.Strings.Free (List (I));
                     end loop;
                     raise;
               end;
         end case;
      end Fill;
   begin
      if M.Handle = System.Null_Address then
         raise Argument_Error with "this manager was not created";
      end if;
      if Count = 0 then
         raise Argument_Error with "no parameters to give";
      end if;
      Fill (1, Values.First);
      Free_All;
      Follow (A, Handle);
   exception
      when others =>
         Free_All;
         raise;
   end Set_Parameters;

   procedure System_View (M : Manager; What : String; A : in out Asked'Class; Argument : String := "") is
      Handle : aliased System.Address := System.Null_Address;
      Arg    : aliased constant Interfaces.C.char_array := To_C (Argument, "the argument");
      Given  : constant System.Address := (if Argument = "" then System.Null_Address else Arg'Address);
   begin
      if M.Handle = System.Null_Address then
         raise Argument_Error with "this manager was not created";
      end if;
      Check (Integer (Crom.C.Manager_System_View (M.Handle, To_C (What, "what"), Given, Handle'Access)));
      Follow (A, Handle);
   end System_View;

   function Said (A : Asked; Wait_Ns : Interfaces.Integer_64; Waiting : Boolean) return Asked_Outcome is
      Phase : aliased Interfaces.Integer_32 := 0;
      How   : aliased Interfaces.Integer_32 := 0;
      Why   : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      if A.Handle = System.Null_Address then
         raise Argument_Error with "nothing was asked";
      end if;
      if Waiting then
         Check (Integer (Crom.C.Asked_Wait (A.Handle, Wait_Ns, Phase'Access, How'Access, Why'Access)));
      else
         Check (Integer (Crom.C.Asked_Outcome (A.Handle, Phase'Access, How'Access, Why'Access)));
      end if;
      declare
         --  What was told, once done; why not, otherwise.
         Said : constant Unbounded_String := To_Unbounded_String (Taken (Why));
      begin
         return
           (Ended => Phase /= 0, Done => Phase = 1,
            How   => (if How in 0 .. 4 then Crom.Modes.Failure'Val (Integer (How)) else Crom.Modes.Failed),
            Why   => (if Phase = 1 then Null_Unbounded_String else Said),
            Told  => (if Phase = 1 then Said else Null_Unbounded_String));
      end;
   end Said;

   function Get_Outcome (A : Asked) return Asked_Outcome is (Said (A, 0, Waiting => False));

   function Wait (A : Asked; Timeout : Duration) return Asked_Outcome is
     (Said (A, Crom.C.To_Ns (Timeout), Waiting => True));

   overriding procedure Finalize (M : in out Manager) is
   begin
      if M.Handle /= System.Null_Address then
         Crom.C.Manager_Destroy (M.Handle);
         M.Handle := System.Null_Address;
      end if;
   end Finalize;

   overriding procedure Finalize (A : in out Asked) is
   begin
      if A.Handle /= System.Null_Address then
         Crom.C.Asked_Destroy (A.Handle);
         A.Handle := System.Null_Address;
      end if;
   end Finalize;

end Crom.Manage;
