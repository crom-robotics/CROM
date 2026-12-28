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


--  Large state that activities share and change in parts (D-98): a costmap, a particle
--  filter. Reached only through Use_State, which holds it: no other activity reaches it
--  meanwhile, and one of higher priority that waits raises the holder to its priority until
--  it is done. Only the activities and sequences given use it while they run (Activity_Error
--  otherwise); before and after, any task. Use_State inside another one (of this state or
--  of another) raises Activity_Error: guarded states never lock each other.
--
--     package Costmaps is new Crom.Activities.Guarded_States (Costmap);
--     Grid : Costmaps.Guarded;
--     Costmaps.Create (Grid, "costmap", Empty, (Map'Unchecked_Access, Control'Unchecked_Access));
--
--     type Paint is new Costmaps.Work with record Cell : Natural; end record;
--     overriding procedure On_State (W : in out Paint; S : in out Costmap);
--     ...
--     Costmaps.Use_State (Grid, P);   --  in the step of Map
--
--  The activities and sequences are given once they are created, before they run.

private with Ada.Finalization;

generic
   type State is private;
package Crom.Activities.Guarded_States is

   --  A caller-owned state that activities access through a priority-inheriting lock.
   type Guarded is tagged limited private;

   --  What is done with the state, holding it.
   type Work is abstract tagged limited null record;

   --  Runs application code on S while the guarded state is locked.
   procedure On_State (W : in out Work; S : in out State) is abstract;

   --  Makes it, called Name (letters, digits and '_'), with its first value and who uses it.
   procedure Create
     (G          : in out Guarded;
      Name       : String;
      Initial    : State;
      Activities : Activity_List := No_Activities;
      Chains      : Sequence_List := No_Sequences);

   --  Calls W.On_State with the state, holding it. What On_State raises leaves here, once
   --  the state is given back, and poisons it (D-168): from then on Use_State raises
   --  Poisoned_Error until Recover_State.
   procedure Use_State (G : Guarded; W : in out Work'Class);

   --  Brings back a state that an exception in Use_State poisoned: W.On_State gets it as it
   --  was left, to check it or build it again; then Use_State reaches it as before. Said in
   --  the log.
   procedure Recover_State (G : Guarded; W : in out Work'Class);

   --  Declares the most any Use_State holds it, more than zero, before its users run: the
   --  blocking crom check counts on (D-139). A longer hold is counted and said.
   procedure Set_Max_Hold (G : Guarded; Most : Duration);

   --  Declares the most Holder holds it (0.0: it never holds it), over Set_Max_Hold for that
   --  holder, before its users run: an activity "/component:activity", a sequence by its name,
   --  or a component "/component" for its own thread (D-139). What crom check counts for it.
   procedure Set_Max_Hold_Of (G : Guarded; Holder : String; Most : Duration);

   --  Counts of lock use and contention and the longest observed wait and hold.
   type Stats is record
      Uses          : Interfaces.Unsigned_64 := 0;
      Waits         : Interfaces.Unsigned_64 := 0;
      Max_Wait      : Duration := 0.0;
      Max_Hold      : Duration := 0.0;
      Hold_Overruns : Interfaces.Unsigned_64 := 0;
   end record;

   --  What it measured: times used, times it waited, the longest wait and hold, and the
   --  holds longer than its declared most.
   function Statistics (G : Guarded) return Stats;

private

   type State_Access is access State;

   type Guarded is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Value  : State_Access;
   end record;

   overriding procedure Finalize (G : in out Guarded);

   --  One call of Use_State: its work and the state.
   type Work_Call is new Guarded_Call with record
      W     : access Work'Class;
      Value : State_Access;
   end record;

   overriding procedure Call (K : in out Work_Call);

end Crom.Activities.Guarded_States;
