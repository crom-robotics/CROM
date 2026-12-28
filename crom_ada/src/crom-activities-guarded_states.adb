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
with Crom.C;


with Ada.Unchecked_Deallocation;
with Interfaces.C;

package body Crom.Activities.Guarded_States is

   use type System.Address;

   overriding procedure Call (K : in out Work_Call) is
   begin
      K.W.On_State (K.Value.all);
   end Call;

   procedure Create
     (G          : in out Guarded;
      Name       : String;
      Initial    : State;
      Activities : Activity_List := No_Activities;
      Chains      : Sequence_List := No_Sequences)
   is
      Handle           : aliased System.Address := System.Null_Address;
      Activity_Handles : array (1 .. Natural'Max (Activities'Length, 1)) of System.Address :=
        (others => System.Null_Address);
      Chain_Handles     : array (1 .. Natural'Max (Chains'Length, 1)) of System.Address :=
        (others => System.Null_Address);
   begin
      if G.Handle /= System.Null_Address then
         raise Argument_Error with "this guarded state was already created";
      end if;
      for Ch of Name loop
         if Ch = ASCII.NUL then
            raise Argument_Error with "the name of a guarded state contains a NUL character";
         end if;
      end loop;
      for Index in Activities'Range loop
         if Activities (Index) = null or else Activities (Index).Handle = System.Null_Address then
            raise Argument_Error with "an activity of " & Name & " is null, not created or already ran";
         end if;
         Activity_Handles (Index - Activities'First + 1) := Activities (Index).Handle;
      end loop;
      for Index in Chains'Range loop
         if Chains (Index) = null or else Chains (Index).Handle = System.Null_Address then
            raise Argument_Error with "a sequence of " & Name & " is null, not created or already ran";
         end if;
         Chain_Handles (Index - Chains'First + 1) := Chains (Index).Handle;
      end loop;
      Check (Integer (Crom.C.Guarded_Create (Interfaces.C.To_C (Name), Handle'Access)));
      G.Handle := Handle;
      G.Value := new State'(Initial);
      Check
        (Integer
           (Crom.C.Guarded_Share
              (G.Handle, Activity_Handles'Address, Interfaces.C.size_t (Activities'Length), Chain_Handles'Address,
               Interfaces.C.size_t (Chains'Length))));
   end Create;

   procedure Use_State (G : Guarded; W : in out Work'Class) is
      K : Work_Call;
   begin
      if G.Handle = System.Null_Address then
         raise Argument_Error with "this guarded state was not created";
      end if;
      K.W := W'Unchecked_Access;
      K.Value := G.Value;
      Use_Guarded (G.Handle, K);
   end Use_State;

   procedure Recover_State (G : Guarded; W : in out Work'Class) is
      K : Work_Call;
   begin
      if G.Handle = System.Null_Address then
         raise Argument_Error with "this guarded state was not created";
      end if;
      K.W := W'Unchecked_Access;
      K.Value := G.Value;
      Use_Guarded (G.Handle, K, Recover => True);
   end Recover_State;

   function To_Duration (Ns : Interfaces.Integer_64) return Duration is
   begin
      return Duration (Long_Float (Ns) / 1.0E9);
   exception
      when Constraint_Error => return Duration'Last;
   end To_Duration;

   function Statistics (G : Guarded) return Stats is
      S : aliased Crom.C.Guarded_Stats := (Crom.C.Guarded_Stats_Size, 0, 0, 0, 0, 0);
   begin
      if G.Handle = System.Null_Address then
         raise Argument_Error with "this guarded state was not created";
      end if;
      Check (Integer (Crom.C.Guarded_Stats_Of (G.Handle, S'Access)));
      return (S.Uses, S.Waits, To_Duration (S.Max_Wait_Ns), To_Duration (S.Max_Hold_Ns), S.Hold_Overruns);
   end Statistics;

   procedure Set_Max_Hold (G : Guarded; Most : Duration) is
   begin
      if G.Handle = System.Null_Address then
         raise Argument_Error with "this guarded state was not created";
      end if;
      if Most <= 0.0 then
         raise Argument_Error with "the most a guarded state is held must be more than zero";
      end if;
      Check
        (Integer
           (Crom.C.Guarded_Set_Max_Hold
              (G.Handle,
               (if Most >= 9.0E9 then Interfaces.Integer_64'Last
                else Interfaces.Integer_64 (Long_Float (Most) * 1.0E9)))));
   end Set_Max_Hold;

   procedure Set_Max_Hold_Of (G : Guarded; Holder : String; Most : Duration) is
   begin
      if G.Handle = System.Null_Address then
         raise Argument_Error with "this guarded state was not created";
      end if;
      Check
        (Integer
           (Crom.C.Guarded_Set_Max_Hold_Of
              (G.Handle, Interfaces.C.To_C (Holder),
               (if Most >= 9.0E9 then Interfaces.Integer_64'Last
                elsif Most < 0.0 then Interfaces.Integer_64'First
                else Interfaces.Integer_64 (Long_Float (Most) * 1.0E9)))));
   end Set_Max_Hold_Of;

   procedure Free is new Ada.Unchecked_Deallocation (State, State_Access);

   overriding procedure Finalize (G : in out Guarded) is
      Handle : constant System.Address := G.Handle;
   begin
      G.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Guarded_Destroy (Handle);
      end if;
      Free (G.Value);
   end Finalize;

end Crom.Activities.Guarded_States;
