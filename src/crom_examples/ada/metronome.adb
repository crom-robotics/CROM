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

--  How steady a cycle is, with and without real time: `ros2 run crom_examples metronome_ada`.
--
--  A step that does nothing, a thousand times per second for five seconds, and then how
--  late the cycles started. With `rt` it asks for real-time scheduling:
--
--      metronome_ada            ordinary scheduling
--      metronome_ada rt         real time, if the system allows it
--      metronome_ada rt 20      the same, for 20 seconds
--
--  Try both while the machine is busy (a compilation, for instance).

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom;

procedure Metronome is

   function Image (Value : Long_Long_Integer) return String is
     (Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (Value), Ada.Strings.Left));

   function Microseconds (D : Duration) return String is
     (Image (Long_Long_Integer (Long_Float (D) * 1.0E6)));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   procedure Step (Cycle : in out Crom.Cycle) is null;

   procedure Run is new Crom.Run_Alone (Step);

   Component : Crom.Component;
   Schedule  : Crom.Schedule := Crom.Hz (1000.0);
   Report    : Crom.Run_Report;
   Real_Time : Boolean := False;
   Seconds   : Positive := 5;

begin
   for Index in 1 .. Ada.Command_Line.Argument_Count loop
      declare
         Argument : constant String := Ada.Command_Line.Argument (Index);
      begin
         if Argument = "rt" then
            Real_Time := True;
         else
            Seconds := Positive'Value (Argument);
         end if;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Component, "metronome");
   Schedule.Max_Cycles := Seconds * 1000;
   Schedule.Realtime := (if Real_Time then Crom.If_Permitted else Crom.Off);
   Say ("1000 Hz for " & Image (Long_Long_Integer (Seconds)) & " s...");
   Run (Component, Schedule, Report);

   if Report.Realtime_Priority > 0 then
      Say ("Real time, priority " & Image (Long_Long_Integer (Report.Realtime_Priority)));
   elsif Real_Time then
      Say ("Real time is not allowed here (see `ulimit -r` and `ulimit -l`): ordinary scheduling");
   else
      Say ("Ordinary scheduling");
   end if;
   Say
     (Image (Long_Long_Integer (Report.Steps)) & " cycles: latest start " & Microseconds (Report.Max_Late)
      & " us, longest step " & Microseconds (Report.Max_Step) & " us, "
      & Image (Long_Long_Integer (Report.Deadline_Misses)) & " late, "
      & Image (Long_Long_Integer (Report.Skipped)) & " skipped");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "metronome: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Metronome;
