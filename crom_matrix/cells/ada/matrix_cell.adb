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

--  A cell of the matrix of D-173 in Ada: `matrix_ada <feature> <model>`.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Long_Float_Text_IO;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Crom.Modes;
with Crom.Parameters;
with Crom.Tf;
with Example_Interfaces.AddTwoInts_Request;
with Example_Interfaces.AddTwoInts_Response;
with Example_Interfaces.AddTwoInts_Service;
with Example_Interfaces.Fibonacci_Action;
with Example_Interfaces.Fibonacci_Feedback;
with Example_Interfaces.Fibonacci_Goal;
with Example_Interfaces.Fibonacci_Result;
with Interfaces;
with Matrix_Table;
with Std_Msgs.String_Msg;
with Std_Msgs.String_Msg.Topics;

procedure Matrix_Cell is

   use Ada.Strings.Unbounded;
   use Matrix_Table;
   use type Interfaces.Integer_32;
   use type Interfaces.Integer_64;
   use type Crom.Time;

   package Strings renames Std_Msgs.String_Msg.Topics;
   package Adders renames Example_Interfaces.AddTwoInts_Service;
   package Fibonacci renames Example_Interfaces.Fibonacci_Action;
   package Fib_Goal renames Example_Interfaces.Fibonacci_Goal;
   package Fib_Result renames Example_Interfaces.Fibonacci_Result;
   package Fib_News renames Example_Interfaces.Fibonacci_Feedback;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));
   function Image (N : Interfaces.Integer_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Integer_64'Image (N), Ada.Strings.Left));
   function Image (N : Natural) return String is (Ada.Strings.Fixed.Trim (Natural'Image (N), Ada.Strings.Left));

   function Fixed (Value : Long_Float; Aft : Natural) return String is
      Text : String (1 .. 40);
   begin
      Ada.Long_Float_Text_IO.Put (Text, Value, Aft => Aft, Exp => 0);
      return Ada.Strings.Fixed.Trim (Text, Ada.Strings.Left);
   end Fixed;

   procedure Print (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Print;

   --  What the cell is: its feature, its model, and how the feature asks to be run.
   Feature   : Feature_Name;
   Model     : Model_Name;
   Clock     : Long_Float := 20.0;
   Data      : Boolean := False;      --  woken by its own inputs
   Requests  : Boolean := False;      --  woken by requests to its server
   Named     : Boolean := False;      --  woken by a trigger the second step raises
   Of_Ports  : Boolean := False;      --  woken by an input it does not own
   By_Name   : Boolean := False;      --  woken by a topic, by name
   Asks_Rate : Boolean := False;      --  its rate asked of a parameter
   Steps     : Natural := 0;
   Count     : Natural := 0;

   Cell, Head : aliased Crom.Component;
   Report_Out : Strings.Output;
   Tick, Data_In : Strings.Input;
   Add_Server : Adders.Server;
   Fib_Server : Fibonacci.Server;
   Sequence   : Fib_News.sequence_Vectors.Vector;
   Gain, Rate : Crom.Parameters.Param;
   Frames     : Crom.Tf.Buffer;
   Modes      : Crom.Modes.Modes;
   Asked      : Crom.Modes.Request;
   State      : Strings.Shared;
   Writer     : Strings.Shared_Writer;
   Reader     : Strings.Shared_Reader;
   Notices    : Strings.Mailbox;
   Sender     : Strings.Mailbox_Sender;
   Receiver   : Strings.Mailbox_Receiver;
   News, Watched : aliased Crom.Activities.Trigger;

   Pictured : Crom.Input_Set;                   --  of a step given to Run
   Unowned  : aliased Crom.Input_Set;           --  inputs it does not own
   Ports, Helper_Ports : Crom.Activities.Port_Set;

   procedure Say (Text : String) is
   begin
      Strings.Set (Report_Out, (data => To_Unbounded_String (Text)));
   end Say;

   function Text_Of (Available : Boolean; M : Std_Msgs.String_Msg.Message) return String is
     (if Available then To_String (M.data) else "None");

   --  The transitions, said; a failing configure for lifecycle_error.
   type Saying is new Crom.Transition_Handler with null record;
   overriding function On_Transition (H : in out Saying; T : Crom.Transition) return Boolean;
   overriding function On_Transition (H : in out Saying; T : Crom.Transition) return Boolean is
      pragma Unreferenced (H);
      use type Crom.Transition;
   begin
      Print ("T " & Crom.To_String (T));
      if Feature = F_lifecycle_error and then T = Crom.Configure then
         raise Program_Error with "no device";
      end if;
      return True;
   end On_Transition;

   Code : aliased Saying;

   type Rate_Of is new Crom.Activities.Rate_Source with null record;
   overriding function Hertz (R : in out Rate_Of) return Long_Float;
   overriding function Hertz (R : in out Rate_Of) return Long_Float is
      pragma Unreferenced (R);
   begin
      return Crom.Parameters.Get_Float (Rate);
   end Hertz;

   Asked_Rate : aliased Rate_Of;

   function Add (R : Example_Interfaces.AddTwoInts_Request.Message)
                 return Example_Interfaces.AddTwoInts_Response.Message is (sum => R.a + R.b);
   procedure Answer_All is new Adders.Answer_All (Add);

   function Any_Goal (G : Fib_Goal.Message) return Boolean is (G.order >= 0);
   procedure Take_Goals is new Fibonacci.Decide_All (Any_Goal);

   procedure Said_Got (M : Std_Msgs.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Say ("got " & To_String (M.data));
   end Said_Got;
   procedure Drain_Got is new Strings.Drain (Said_Got);

   procedure Said_Seen (M : Std_Msgs.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Say ("seen " & To_String (M.data));
   end Said_Seen;
   procedure Drain_Seen is new Strings.Drain (Said_Seen);

   procedure Said_Notice (M : Std_Msgs.String_Msg.Message) is
   begin
      Say ("notice " & To_String (M.data));
   end Said_Notice;
   procedure Drain_Notices is new Strings.Drain_Mailbox (Said_Notice);

   procedure Action_Step is
      G                  : Fib_Goal.Message;
      Available, Started : Boolean;
   begin
      Take_Goals (Fib_Server);
      Fibonacci.Current (Fib_Server, G, Available, Started);
      if not Available then
         return;
      end if;
      if Started then
         Sequence.Clear;
         Sequence.Append (0);
         Sequence.Append (1);
      end if;
      if Integer (Sequence.Length) > Integer (G.order) then
         declare
            Done : Fib_Result.Message;
         begin
            for Index in 0 .. Integer (G.order) loop
               Done.sequence.Append (Sequence.Element (Sequence.First_Index + Index));
            end loop;
            Fibonacci.Finish (Fib_Server, Fibonacci.Succeeded, Done);
         end;
      else
         Fibonacci.Send_Feedback (Fib_Server, (sequence => Sequence));
         Sequence.Append (Sequence.Last_Element + Sequence.Element (Sequence.Last_Index - 1));
      end if;
   end Action_Step;

   function X_Of (Found : Crom.Tf.Stamped_Transform) return String is (Fixed (Found.Value.Translation.X, 3));

   --  The step of the feature, whatever model runs it.
   procedure Step (C : in out Crom.Cycle) is
      M         : Std_Msgs.String_Msg.Message;
      Available : Boolean;
      Drained   : Natural;
   begin
      case Feature is
         when F_topic =>
            Strings.Get (Data_In, M, Available);
            if Available then
               Say ("echo " & To_String (M.data));
            end if;
         when F_drain =>
            Drain_Got (Data_In, Drained);
         when F_service | F_trigger_request =>
            Answer_All (Add_Server);
         when F_action =>
            Action_Step;
         when F_parameter =>
            Say ("gain " & Fixed (Crom.Parameters.Get_Float (Gain), 1));
         when F_rate_param =>
            Say ("tick " & Image (Crom.Nanoseconds (Crom.Now (C))));
         when F_tf =>
            declare
               Found : Crom.Tf.Stamped_Transform;
               Known : Boolean;
            begin
               Crom.Tf.Latest (Frames, "odom", "base", Found, Known);
               if Known then
                  Say ("tf " & X_Of (Found));
               end if;
            end;
         when F_tf_view =>
            declare
               First, Second : Crom.Tf.Stamped_Transform;
               Known_1, Known_2 : Boolean;
            begin
               Crom.Tf.Latest (Frames, "odom", "base", First, Known_1);
               delay 0.12;
               Crom.Tf.Latest (Frames, "odom", "base", Second, Known_2);
               if Known_1 and Known_2 then
                  Say ("view " & X_Of (First) & " " & X_Of (Second));
               end if;
            end;
         when F_lifecycle =>
            Steps := Steps + 1;
            Say ("active " & Image (Steps));
         when F_lifecycle_error =>
            Say ("stepped");
         when F_modes =>
            Steps := Steps + 1;
            if Steps = 5 then
               Modes.Set ("degraded", Asked, Reason => "the matrix");
               Say ("asked degraded");
            end if;
            if Steps > 5 and then Crom.Mode_Changed (C) then
               Say ("mode_changed");
            end if;
         when F_shared =>
            Strings.Get (Reader, M, Available);
            if Available then
               Say ("shared " & To_String (M.data));
            end if;
            Drain_Notices (Receiver, Drained);
         when F_trigger_data =>
            Strings.Get (Data_In, M, Available);
            if Available then
               Say ("seen " & To_String (M.data));
            end if;
         when F_trigger_port | F_trigger_topic =>
            Drain_Seen (Data_In, Drained);
         when F_trigger_named =>
            Count := Count + 1;
            Say ("woken " & Image (Count));
         when F_max_age =>
            Strings.Get (Data_In, M, Available);
            Say ("fresh " & Text_Of (Available, M) & " "
                 & (if Strings.Has_Value (Data_In)
                    then Image (Crom.Nanoseconds (Crom.Now (C) - Strings.Info (Data_In).Stamp) / 1_000_000)
                    else "-1"));
         when F_valid_for =>
            --  Held once the message expired: a step never sees it after that.
            Strings.Get (Data_In, M, Available);
            Say ("valid " & Text_Of (Available, M) & " " & Image (Crom.Nanoseconds (Crom.Now (C))));
         when F_integrity =>
            Strings.Get (Data_In, M, Available);
            Say ("integrity " & Text_Of (Available, M) & " " & Image (Crom.Refused (Data_In)));
         when F_acceptance =>
            Strings.Get (Data_In, M, Available);
            if Available then
               Say ("accept " & To_String (M.data) & " " & Image (Crom.Refused (Data_In)) & " "
                    & Image (Strings.Info (Data_In).Seq));
            end if;
      end case;
   end Step;

   --  The second step: what the feature needs from another step.
   procedure Helper is
      Sent : Boolean;
      pragma Unreferenced (Sent);
   begin
      case Feature is
         when F_shared =>
            Count := Count + 1;
            Strings.Publish (Writer, (data => To_Unbounded_String ("s" & Image (Count))));
            --  Full: the peer sees the notice missing, nothing waits.
            Sent := Strings.Send (Sender, (data => To_Unbounded_String ("n" & Image (Count))));
         when F_trigger_named =>
            News.Raise_It;
         when others =>
            null;
      end case;
   end Helper;

   type Work_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Work_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Work_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
   begin
      Step (C);
   end On_Step;

   type Helper_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Helper_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Helper_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
   begin
      Helper;
   end On_Step;

   Working : aliased Work_Step;
   Helping : aliased Helper_Step;

   --  The ports of the feature: in the set of the step and, for Run, in its picture.
   procedure Picture (I : in out Strings.Input) is
   begin
      Crom.Activities.Own (Ports, I);
      Crom.Watch (Pictured, I);
   end Picture;

   procedure Make_Ports is
      Kept : Crom.Options := Crom.Default_Options;
   begin
      Kept.History := 64;
      Strings.Connect (Report_Out, Cell, "/m/out", Kept);
      Crom.Activities.Own (Ports, Report_Out);
      case Feature is
         when F_topic | F_drain | F_valid_for | F_acceptance =>
            Strings.Connect (Data_In, Cell, "/m/in");
            Picture (Data_In);
         when F_integrity =>
            declare
               Checked : Crom.Options := Crom.Default_Options;
            begin
               Checked.Integrity := True;
               Strings.Connect (Data_In, Cell, "/m/in", Checked);
            end;
            Picture (Data_In);
         when F_max_age =>
            Strings.Connect (Data_In, Cell, "/m/in");
            Crom.Set_Max_Age (Data_In, 0.2);
            Picture (Data_In);
         when F_trigger_data =>
            Clock := 1.0;
            Data := True;
            Strings.Connect (Data_In, Cell, "/m/in");
            Picture (Data_In);
         when F_trigger_port | F_trigger_topic =>
            Clock := 1.0;
            Of_Ports := Feature = F_trigger_port;
            By_Name := Feature = F_trigger_topic;
            Strings.Connect (Data_In, Cell, "/m/in");
            Crom.Watch (Unowned, Data_In);
         when F_service | F_trigger_request =>
            Adders.Serve (Add_Server, Cell, "/m/add");
            Crom.Activities.Own (Ports, Add_Server);
            if Feature = F_trigger_request then
               Clock := 1.0;
               Requests := True;
            end if;
         when F_action =>
            Fibonacci.Serve (Fib_Server, Cell, "/m/fib");
            Crom.Activities.Own (Ports, Fib_Server);
         when F_parameter =>
            Crom.Parameters.Create (Gain, Cell, "gain", Long_Float'(1.0));
         when F_rate_param =>
            Clock := 50.0;
            Asks_Rate := True;
            Crom.Parameters.Create (Rate, Cell, "rate", Long_Float'(5.0));
         when F_tf | F_tf_view =>
            Crom.Tf.Create (Frames, Cell);
         when F_modes =>
            Crom.Modes.Create (Modes, Cell);
         when F_shared =>
            State.Create ("state", 64);
            State.Writer (Writer);
            State.Reader (Reader);
            Notices.Create ("notices", 64, 64);
            Notices.Sender (Sender);
            Notices.Receiver (Receiver);
            Crom.Activities.Own (Ports, Reader);
            Crom.Activities.Own (Ports, Receiver);
            Crom.Activities.Own (Helper_Ports, Writer);
            Crom.Activities.Own (Helper_Ports, Sender);
         when F_trigger_named =>
            Clock := 1.0;
            Named := True;
         when F_lifecycle | F_lifecycle_error =>
            null;
      end case;
   end Make_Ports;

   --  What wakes the step of the feature besides the base of the model.
   function With_Wakes (Base : Crom.Schedule) return Crom.Schedule is
      S : Crom.Schedule := Base;
   begin
      S.On_New_Data := S.On_New_Data or Data;
      S.On_Request := S.On_Request or Requests;
      --  What wakes it besides a slow clock wakes it at most 20 times a second.
      if Clock < 20.0 then
         S := Crom.At_Most_Hz (S, 20.0);
      end if;
      return S;
   end With_Wakes;

   function Rate_Source return access Crom.Activities.Rate_Source'Class is
     (if Asks_Rate then Asked_Rate'Access else null);

   function Data_Of return access constant Crom.Input_Set is (if Of_Ports then Unowned'Access else null);

   function Topics return Crom.Activities.Topic_List is
     (if By_Name then (1 => To_Unbounded_String ("/m/in")) else Crom.Activities.No_Topics);

   function Triggers return Crom.Activities.Trigger_List is
     (if Named then (1 => News'Unchecked_Access) else Crom.Activities.No_Triggers);

   procedure Model_Run is
      procedure Run is new Crom.Run (Step);
      Report : Crom.Run_Report;
   begin
      Run (Cell, With_Wakes (Crom.Hz (Clock)), Pictured, Report);
      Print ("REPORT steps " & Image (Report.Steps));
   end Model_Run;

   --  Set_Schedule (D-174): one way of running, the step of the component.
   procedure Model_Schedule (Tick_Base : Boolean) is
      Declared : Crom.Activities.Activity;
      Report   : Crom.Run_Report;
      Base     : Crom.Schedule := Crom.Hz (Clock);
   begin
      if Tick_Base then
         Strings.Connect (Tick, Cell, "/m/tick");
         Crom.Activities.Own (Ports, Tick);
         Base := Crom.On_New_Data;
      end if;
      Declared.Set_Schedule
        (Cell, With_Wakes (Base), Ports, Working'Access, Hz_From => Rate_Source, Data_Of => Data_Of,
         Topics => Topics);
      Crom.Activities.Run (Cell, Report);
      Print ("REPORT steps " & Image (Report.Steps));
   end Model_Schedule;

   procedure Two_Activities (Calling, Tick_Base : Boolean) is
      Work, Beat : Crom.Activities.Activity;
      Reports    : Crom.Activities.Report_List (1 .. 2);
      Base       : Crom.Schedule := Crom.Hz (Clock);
   begin
      if Named then
         News.Create (Cell, "news");
      end if;
      if Tick_Base then
         Strings.Connect (Tick, Cell, "/m/tick");
         Crom.Activities.Own (Ports, Tick);
         Base := Crom.On_New_Data;
      end if;
      Base := With_Wakes (Base);
      Base.In_Calling_Thread := Calling;
      Work.Create
        (Cell, "work", Base, Ports, Working'Access, On => Triggers, Hz_From => Rate_Source, Data_Of => Data_Of,
         Topics => Topics);
      Beat.Create (Cell, "beat", Crom.Hz (10.0), Helper_Ports, Helping'Access, Raises => Triggers);
      Crom.Activities.Run (Cell, Reports);
      Print ("REPORT steps " & Image (Reports (1).Steps));
   end Two_Activities;

   procedure Model_Chain is
      Line    : aliased Crom.Activities.Sequence;
      Reports : Crom.Activities.Report_List (1 .. 3);
      Rate    : constant Long_Float := Long_Float'Max (Clock, 10.0);
   begin
      Line.Create ("line", Crom.Hz (Rate));
      if Named then
         News.Create (Line, "news");
      end if;
      if Of_Ports then
         Watched.Create (Line, "data", Unowned);
      elsif By_Name then
         Watched.Create (Line, "data", Topics);
      end if;
      --  A component of the run has its main cycles there: its steps in the chain have a name.
      Line.Add (Head, Helper_Ports, Helping'Access, Cycle_Name => "line", Raises => Triggers);
      Line.Add
        (Cell, Ports, Working'Access, Cycle_Name => "line",
         Period => (if Asks_Rate or else Clock >= Rate then 0.0 else Duration (1.0 / Clock)),
         Hz_From => Rate_Source,
         On => (if Named then Triggers
                elsif Of_Ports or By_Name then (1 => Watched'Unchecked_Access)
                else Crom.Activities.No_Triggers),
         On_New_Data => Data, On_Request => Requests);
      Crom.Activities.Run
        (Crom.Activities.Component_List'(Cell'Unchecked_Access, Head'Unchecked_Access),
         (1 => Line'Unchecked_Access), Reports);
      Print ("REPORT steps " & Image (Reports (2).Steps));
   end Model_Chain;

begin
   if Ada.Command_Line.Argument_Count /= 2 then
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "usage: matrix_ada <feature> <model>");
      Ada.Command_Line.Set_Exit_Status (2);
      return;
   end if;
   --  Every feature and model of matrix.yaml is a value of Matrix_Table: the cases above have
   --  them all, or this does not build.
   Feature := Feature_Name'Value ("F_" & Ada.Command_Line.Argument (1));
   Model := Model_Name'Value ("M_" & Ada.Command_Line.Argument (2));
   Crom.Init;
   Cell.Create ("cell");
   Head.Create ("head");
   Make_Ports;
   Crom.Set_On_Transition (Cell, Code'Access);
   if Feature = F_lifecycle then
      Crom.Start_In (Cell, Crom.Inactive);
      --  By hand, before the run: the component's own code makes it.
      if not Crom.Make_Transition (Cell, Crom.Configure) then
         raise Program_Error with "configure by hand was not made";
      end if;
   end if;
   begin
      case Model is
         when M_run => Model_Run;
         when M_schedule => Model_Schedule (Tick_Base => False);
         when M_on_data_calling => Model_Schedule (Tick_Base => True);
         when M_activity => Two_Activities (Calling => False, Tick_Base => False);
         when M_calling_thread => Two_Activities (Calling => True, Tick_Base => False);
         when M_on_data => Two_Activities (Calling => False, Tick_Base => True);
         when M_chain => Model_Chain;
      end case;
   exception
      when Error : others =>
         if Feature /= F_lifecycle_error then
            raise;
         end if;
         --  The run ends with the failure: how, and in which state.
         Print ("END " & Ada.Exceptions.Exception_Message (Error));
         Print ("STATE " & Crom.To_String (Crom.State (Cell)));
   end;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "matrix_ada: " & Ada.Exceptions.Exception_Information (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Matrix_Cell;
