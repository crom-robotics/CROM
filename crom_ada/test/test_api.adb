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

--  The Ada API: components that read and write topics through shared memory.
--
--  The test domains live in a directory of their own under /dev/shm.

with Ada.Calendar;
with Ada.Characters.Handling;
with Ada.Command_Line;
with Ada.Directories;
with Ada.Environment_Variables;
with Ada.Exceptions;
with Ada.Real_Time;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Task_Identification;
with Ada.Text_IO;
with Ada.Unchecked_Conversion;
with Crom.Activities;
with Crom.Activities.Guarded_States;
with Crom.Manage;
with Crom.Clock;
with Crom.Generic_Topics;
with Crom.Bytes;
with Crom.Modes;
with Crom.Remote;
with Crom.CDR;
with Crom.Topics;
with Crom.Actions;
with Crom.Parameters;
with Crom.Services;
with Crom.TF;
with Crom.Values;
with Example_Interfaces.AddTwoInts_Request;
with Example_Interfaces.Fibonacci_Feedback;
with Example_Interfaces.Fibonacci_Goal;
with Example_Interfaces.Fibonacci_Result;
with Example_Interfaces.AddTwoInts_Response;
with Interfaces;
with Interfaces.C;
with Rcl_Interfaces.Log;
with Sensor_Msgs.Image;
with Std_Msgs.Empty;
with Std_Msgs.Float64;
with Std_Msgs.String_Msg;

procedure Test_Api is

   use Ada.Strings.Unbounded;
   use type Ada.Calendar.Time;
   use type Interfaces.Unsigned_8;
   use type Interfaces.Integer_64;
   use type Crom.Stop_Reason;
   use type Interfaces.Unsigned_32;
   use type Interfaces.Unsigned_64;
   use type Sensor_Msgs.Image.Message;
   use type Std_Msgs.String_Msg.Message;

   package Strings is new Crom.Topics
     (Std_Msgs.String_Msg.Message, Std_Msgs.String_Msg.Type_Name,
      Std_Msgs.String_Msg.Encode, Std_Msgs.String_Msg.Decode);

   package Logs is new Crom.Topics
     (Rcl_Interfaces.Log.Message, Rcl_Interfaces.Log.Type_Name, Rcl_Interfaces.Log.Encode, Rcl_Interfaces.Log.Decode);

   package Empties is new Crom.Topics
     (Std_Msgs.Empty.Message, Std_Msgs.Empty.Type_Name, Std_Msgs.Empty.Encode, Std_Msgs.Empty.Decode);

   package Images is new Crom.Topics
     (Sensor_Msgs.Image.Message, Sensor_Msgs.Image.Type_Name,
      Sensor_Msgs.Image.Encode, Sensor_Msgs.Image.Decode);

   --  A writer of strings that puts on the wire bytes that are not a string: what a
   --  faulty program in any language could do.
   procedure Encode_Garbage (M : Std_Msgs.String_Msg.Message; W : in out Crom.CDR.Writer) is
      pragma Unreferenced (M);
   begin
      Crom.CDR.Put (W, Interfaces.Unsigned_32'(16#7FFF_FFFF#));
      Crom.CDR.Put (W, Interfaces.Unsigned_8'(120));
   end Encode_Garbage;

   package Garbled is new Crom.Topics
     (Std_Msgs.String_Msg.Message, Std_Msgs.String_Msg.Type_Name, Encode_Garbage, Std_Msgs.String_Msg.Decode);

   function Getpid return Interfaces.C.int
     with Import, Convention => C, External_Name => "getpid";

   Failures : Natural := 0;
   Current  : Unbounded_String;
   Root     : Unbounded_String;
   Domains  : Natural := 0;

   procedure Check (Condition : Boolean; What : String) is
   begin
      if not Condition then
         Failures := Failures + 1;
         Ada.Text_IO.Put_Line ("FAILED in " & To_String (Current) & ": " & What);
      end if;
   end Check;

   function Text (S : String) return Std_Msgs.String_Msg.Message is
     (data => To_Unbounded_String (S));

   --  A private domain directory per test.
   function New_Domain return String is
   begin
      Domains := Domains + 1;
      return To_String (Root) & "/d" & Ada.Strings.Fixed.Trim (Natural'Image (Domains), Ada.Strings.Left);
   end New_Domain;

   procedure Create (C : in out Crom.Component; Dir : String; Name : String; Namespace : String := "/") is
   begin
      Crom.Create_In (C, Name, Namespace, 12, Dir);
   end Create;

   generic
      with procedure Run;
   procedure Test (Name : String);

   procedure Test (Name : String) is
   begin
      --  CROM_TEST_ONLY runs only the tests whose name contains it.
      if Ada.Environment_Variables.Exists ("CROM_TEST_ONLY")
        and then Ada.Strings.Fixed.Index (Name, Ada.Environment_Variables.Value ("CROM_TEST_ONLY")) = 0
      then
         return;
      end if;
      Current := To_Unbounded_String (Name);
      Run;
   exception
      when Error : others =>
         Check (False, "unexpected " & Ada.Exceptions.Exception_Information (Error));
   end Test;

   ------------------------------------------------------------------

   procedure Set_Then_Get is
      Node  : Crom.Component;
      Out_1 : Strings.Output;
      In_1  : Strings.Input;
      M     : Std_Msgs.String_Msg.Message := Text ("untouched");
      Fresh : Boolean;
      Seq   : Interfaces.Unsigned_64;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (Out_1, Node, "/chatter");
      Strings.Connect (In_1, Node, "chatter");
      Check (Strings.Topic (Out_1) = "/chatter" and then Strings.Topic (In_1) = "/chatter", "topic names");
      --  A string has no largest size: a small start, which grows.
      Check (Strings.Capacity (Out_1) = 4096, "default capacity");
      --  Nothing to read before anyone writes.
      Strings.Get (In_1, M, Fresh);
      Check (not Fresh and then M = Text ("untouched"), "nothing before anyone writes");
      Check (not Strings.Updated (In_1) and then not Strings.Has_Value (In_1), "not updated");
      Check (Strings.Has_Writer (In_1), "the writer is seen");

      Strings.Set (Out_1, Text ("hello"), Seq);
      Check (Seq = 1, "first sequence number");
      Check (Strings.Updated (In_1), "updated after a publication");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("hello"), "the value arrives");
      Check (not Strings.Updated (In_1), "taken");
      Check (Strings.Info (In_1).Seq = 1, "its information");
      declare
         Old   : Duration;
         Known : Boolean;
      begin
         Strings.Age (In_1, Old, Known);
         Check (Known and then Old < 10.0, "its age, by the clock of the domain");
      end;
      M := Text ("");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("hello"), "without news, the same value again");
      Strings.Set (Out_1, Text ("ñandú €"), Seq);
      Strings.Get (In_1, M, Fresh);
      Check (Seq = 2 and then M = Text ("ñandú €") and then Strings.Info (In_1).Seq = 2, "text beyond ASCII");
   end Set_Then_Get;

   procedure Values_Outlive_Their_Writer is
      Node  : Crom.Component;
      In_1  : Strings.Input;
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (In_1, Node, "/t");
      declare
         Out_1 : Strings.Output;
      begin
         Strings.Connect (Out_1, Node, "/t");
         Check (not Strings.Updated (In_1), "looked at the topic");
         Strings.Set (Out_1, Text ("last words"));
         Strings.Get (In_1, M, Fresh);
         Check (Fresh and then Strings.Writers (In_1) = 1, "read while the writer lives");
      end;
      Check (not Strings.Updated (In_1) and then not Strings.Has_Writer (In_1), "the writer is gone");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("last words"), "the value outlives its writer");
      Strings.Get_Fresh (In_1, 3600.0, M, Fresh);
      Check (Fresh, "fresh enough for an hour");
      delay 0.002;
      Strings.Get_Fresh (In_1, 0.000_001, M, Fresh);
      Check (not Fresh, "not fresh enough for a microsecond");
   end Values_Outlive_Their_Writer;

   Seen       : Unbounded_String;
   Seen_Count : Natural := 0;
   Writers_Seen : array (1 .. 8) of Interfaces.Unsigned_64 := (others => 0);
   Boom       : exception;

   procedure Collect (M : Std_Msgs.String_Msg.Message; Info : Crom.Sample_Info) is
   begin
      if M.data = "boom" then
         raise Boom with "the user's own exception";
      end if;
      Append (Seen, M.data);
      Append (Seen, ",");
      Seen_Count := Seen_Count + 1;
      Writers_Seen (Seen_Count) := Info.Writer;
   end Collect;

   procedure Drain is new Strings.Drain (Collect);

   procedure Several_Writers_And_Drain is
      Node  : Crom.Component;
      In_1  : Strings.Input;
      Outs  : array (1 .. 3) of Strings.Output;
      Count : Natural;
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (In_1, Node, "/tf");
      Seen := Null_Unbounded_String;
      Seen_Count := 0;
      Drain (In_1, Count);
      Check (Count = 0, "nothing before anyone writes");
      for O of Outs loop
         Strings.Connect (O, Node, "/tf");
      end loop;
      Strings.Set (Outs (2), Text ("b1"));
      Strings.Set (Outs (1), Text ("a1"));
      Strings.Set (Outs (2), Text ("b2"));
      Strings.Set (Outs (3), Text ("c1"));
      Drain (In_1, Count);
      Check (Count = 3 and then Seen = "a1,b2,c1,", "one per writer, oldest first: " & To_String (Seen));
      Check
        (Writers_Seen (1) /= Writers_Seen (2) and then Writers_Seen (2) /= Writers_Seen (3)
         and then Writers_Seen (1) /= Writers_Seen (3), "each sample says its writer");
      Check (Strings.Writers (In_1) = 3 and then not Strings.Updated (In_1), "all taken");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("c1"), "get holds the last one");
      --  Get is the value published last, whoever wrote it.
      Strings.Set (Outs (3), Text ("c2"));
      Strings.Set (Outs (1), Text ("a2"));
      Strings.Get (In_1, M, Fresh);
      Check (M = Text ("a2"), "the last publication wins");
      --  Get and Drain are two readings: what Get read, a drain still brings, once.
      Seen := Null_Unbounded_String;
      Seen_Count := 0;
      Drain (In_1, Count);
      Check (Count = 2 and then Seen = "c2,a2,", "a drain brings what get read: " & To_String (Seen));
      Drain (In_1, Count);
      Check (Count = 0, "once");

      --  An exception in the callback does not cross the library, and the rest is delivered.
      Seen := Null_Unbounded_String;
      Seen_Count := 0;
      Strings.Set (Outs (1), Text ("one"));
      Strings.Set (Outs (2), Text ("boom"));
      Strings.Set (Outs (3), Text ("three"));
      begin
         Drain (In_1, Count);
         Check (False, "the exception was swallowed");
      exception
         when Error : Boom =>
            Check (Ada.Exceptions.Exception_Message (Error) = "the user's own exception", "the exception itself");
      end;
      Check (Seen = "one,three,", "the others were delivered: " & To_String (Seen));
      Drain (In_1, Count);
      Check (Count = 0, "everything counts as taken");
      Strings.Set (Outs (1), Text ("after"));
      Strings.Get (In_1, M, Fresh);
      Check (M = Text ("after"), "the input keeps working");
   end Several_Writers_And_Drain;

   procedure Waiting is
      Dir   : constant String := New_Domain;
      Node  : Crom.Component;
      In_1  : Strings.Input;
      Start : Ada.Calendar.Time := Ada.Calendar.Clock;
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;

      task Writer is
         entry Go;
      end Writer;

      task body Writer is
         Other : Crom.Component;
         Out_1 : Strings.Output;
      begin
         accept Go;
         delay 0.05;
         Create (Other, Dir, "writer");
         Strings.Connect (Out_1, Other, "/t");
         Strings.Set (Out_1, Text ("woken"));
         delay 0.3;
      exception
         when Error : others =>
            Check (False, "writer task: " & Ada.Exceptions.Exception_Information (Error));
      end Writer;
   begin
      Create (Node, Dir, "node");
      Strings.Connect (In_1, Node, "/t");
      Check (not Strings.Wait (In_1, 0.06), "nothing comes");
      Check (Ada.Calendar.Clock - Start >= 0.05, "it really waited");
      Check (not Strings.Wait (In_1, 0.0), "a zero timeout");
      --  A negative wait is a mistake (D-118), not "do not wait".
      begin
         Check (Strings.Wait (In_1, -5.0) and False, "a negative timeout was taken");
      exception
         when Crom.Argument_Error => null;
      end;
      --  A writer that appears and publishes while we wait wakes us.
      Start := Ada.Calendar.Clock;
      Writer.Go;
      Check (Strings.Wait (In_1, 20.0), "woken by the publication");
      Check (Ada.Calendar.Clock - Start < 5.0, "woken promptly");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("woken"), "the value that woke us");
   end Waiting;

   procedure Remapping is
      Node  : Crom.Component;
      Out_1 : Strings.Output;
      In_1  : Strings.Input;
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;
      Seq   : Interfaces.Unsigned_64;
   begin
      Create (Node, New_Domain, "driver", "/robot");
      Strings.Connect (Out_1, Node, "cmd");
      Strings.Connect (In_1, Node, "/other");
      Check (Strings.Topic (Out_1) = "/robot/cmd", "relative names resolve against the namespace");
      Strings.Set (Out_1, Text ("one"));
      Check (not Strings.Remap_When_Ready (In_1, "/nothing", 0.02), "no data there: no switch");
      Check (Strings.Topic (In_1) = "/other", "nothing changed");
      Check (Strings.Remap_When_Ready (In_1, "/robot/cmd", 5.0), "data there: switched");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("one"), "reads the new topic");

      Strings.Remap (Out_1, "/moved");
      Strings.Set (Out_1, Text ("two"), Seq);
      Check (Strings.Topic (Out_1) = "/moved" and then Seq = 1, "the output moved");
      Strings.Remap (In_1, "/moved");
      Strings.Get (In_1, M, Fresh);
      Check (M = Text ("two"), "the input follows by name");
      Strings.Remap (In_1, "/empty");
      Strings.Get (In_1, M, Fresh);
      Check (not Fresh and then not Strings.Has_Value (In_1), "the old value is forgotten");
      begin
         Strings.Remap (Out_1, "bad name");
         Check (False, "a bad name was accepted");
      exception
         when Crom.Name_Error => null;
      end;
      Check (Strings.Topic (Out_1) = "/moved" and then Strings.Topic (In_1) = "/empty", "nothing moved");
   end Remapping;

   procedure Failures_Are_Exceptions is
      Dir     : constant String := New_Domain;
      Node    : Crom.Component;
      Out_1   : Strings.Output;
      Small   : Strings.Output;
      In_1    : Strings.Input;
      M       : Std_Msgs.String_Msg.Message;
      Fresh   : Boolean;
      Seq     : Interfaces.Unsigned_64;
      Closed  : Strings.Output;
      Missing : Crom.Component;

      generic
         with procedure Action;
      function Raised return String;

      function Raised return String is
      begin
         Action;
         return "nothing";
      exception
         when Error : others =>
            --  Every failure explains itself.
            Check (Ada.Exceptions.Exception_Message (Error) /= "", "an exception without text");
            return Ada.Exceptions.Exception_Name (Error);
      end Raised;

      procedure Bad_Node is
         C : Crom.Component;
      begin
         Create (C, Dir, "bad name");
      end Bad_Node;
      procedure Bad_Namespace is
         C : Crom.Component;
      begin
         Create (C, Dir, "node", "no_slash");
      end Bad_Namespace;
      procedure Bad_Domain is
         C : Crom.Component;
      begin
         Crom.Create_In (C, "node", "/", 999, Dir);
      end Bad_Domain;
      procedure Bad_Dir is
         C : Crom.Component;
      begin
         Crom.Create_In (C, "node", "/", 1, "relative");
      end Bad_Dir;
      procedure Foreign_Dir is
         C : Crom.Component;
      begin
         Crom.Create_In (C, "node", "/", 1, "/dev/shm");
      end Foreign_Dir;
      procedure Nul_In_Name is
         C : Crom.Component;
      begin
         Create (C, Dir, "a" & ASCII.NUL & "b");
      end Nul_In_Name;
      procedure Bad_Topic is
         I : Strings.Input;
      begin
         Strings.Connect (I, Node, "/a b");
      end Bad_Topic;
      procedure Other_Type is
         I : Empties.Input;
      begin
         Empties.Connect (I, Node, "/typed");
      end Other_Type;
      procedure Too_Large is
      begin
         Strings.Set (Small, Text ("this text does not fit in sixteen bytes"), Seq);
      end Too_Large;
      procedure One_Too_Many is
      begin
         Strings.Set (Small, Text ("12345678"), Seq);
      end One_Too_Many;
      procedure Nul_In_Text is
      begin
         Strings.Set (Out_1, Text ("a" & ASCII.NUL & "b"), Seq);
      end Nul_In_Text;
      procedure Not_Connected is
      begin
         Strings.Set (Closed, Text ("x"));
      end Not_Connected;
      procedure Not_Created is
         I : Strings.Input;
      begin
         Strings.Connect (I, Missing, "/t");
      end Not_Created;
      procedure No_Place is
         Narrow : Strings.Output;
         First  : Strings.Input;
         Second : Strings.Input;
      begin
         Strings.Connect (Narrow, Node, "/narrow", (Max_Readers => 1, others => <>));
         Strings.Connect (First, Node, "/narrow");
         Strings.Connect (Second, Node, "/narrow");
      end No_Place;

      function R1 is new Raised (Bad_Node);
      function R2 is new Raised (Bad_Namespace);
      function R3 is new Raised (Bad_Domain);
      function R4 is new Raised (Bad_Dir);
      function R5 is new Raised (Foreign_Dir);
      function R6 is new Raised (Nul_In_Name);
      function R7 is new Raised (Bad_Topic);
      function R8 is new Raised (Other_Type);
      function R9 is new Raised (Too_Large);
      function R10 is new Raised (One_Too_Many);
      function R11 is new Raised (Nul_In_Text);
      function R12 is new Raised (Not_Connected);
      function R13 is new Raised (Not_Created);
      function R14 is new Raised (No_Place);
   begin
      Create (Node, Dir, "node");
      Strings.Connect (Out_1, Node, "/typed");
      Strings.Connect (Small, Node, "/small", (Capacity => 16, Fixed => True, others => <>));
      Strings.Connect (In_1, Node, "/small");
      Check (R1 = "CROM.NAME_ERROR", "bad node name: " & R1);
      Check (R2 = "CROM.NAME_ERROR", "bad namespace: " & R2);
      Check (R3 = "CROM.DOMAIN_ERROR", "bad domain: " & R3);
      Check (R4 = "CROM.DOMAIN_ERROR", "relative directory: " & R4);
      Check (R5 = "CROM.DOMAIN_ERROR", "a directory that is not ours: " & R5);
      Check (R6 = "CROM.ARGUMENT_ERROR", "NUL in a name: " & R6);
      Check (R7 = "CROM.NAME_ERROR", "bad topic: " & R7);
      Check (R8 = "CROM.TYPE_MISMATCH_ERROR", "another type: " & R8);
      Seq := 77;
      Check (R9 = "CROM.TOO_LARGE_ERROR" and then Seq = 77, "too large, and nothing touched: " & R9);
      Strings.Get (In_1, M, Fresh);
      Check (not Fresh, "nothing was published");
      --  Exactly the capacity fits: header 4 + length 4 + 7 characters + terminator.
      Strings.Set (Small, Text ("1234567"), Seq);
      Check (Seq = 1, "exactly the capacity fits");
      Check (R10 = "CROM.TOO_LARGE_ERROR", "one byte more does not: " & R10);
      Check (R11 = "CROM.MESSAGE_ERROR", "a message that cannot be encoded: " & R11);
      --  An elastic topic (the default) makes room instead, with no gap in the numbering.
      declare
         Roomy  : Strings.Output;
         Reader : Strings.Input;
         Long   : constant String (1 .. 5000) := (others => 'z');
      begin
         Strings.Connect (Roomy, Node, "/roomy", (Capacity => 16, others => <>));
         Strings.Connect (Reader, Node, "/roomy");
         Strings.Set (Roomy, Text ("short"), Seq);
         Check (Seq = 1, "the first message");
         Strings.Set (Roomy, Text (Long), Seq);
         Check (Seq = 2, "a long one, with no gap");
         Strings.Get (Reader, M, Fresh);
         Check (Fresh and then To_String (M.data) = Long, "the long one arrives whole");
      end;
      Strings.Set (Out_1, Text ("fine"), Seq);
      Check (Seq = 1, "the output keeps working");
      Check (R12 = "CROM.ARGUMENT_ERROR", "an output that was never connected: " & R12);
      Check (R13 = "CROM.ARGUMENT_ERROR", "a component that was never created: " & R13);
      Check (R14 = "CROM.SHM_ERROR", "no reader place left: " & R14);
   end Failures_Are_Exceptions;

   procedure Collect_Quietly (M : Std_Msgs.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Append (Seen, M.data);
      Append (Seen, ",");
   end Collect_Quietly;

   procedure Drain_Quietly is new Strings.Drain (Collect_Quietly);

   procedure A_Bad_Message_Is_Reported_Once is
      Node  : Crom.Component;
      Good  : Strings.Output;
      Bad   : Garbled.Output;
      In_1  : Strings.Input;
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;
      Count : Natural;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (In_1, Node, "/garbled");
      Strings.Connect (Good, Node, "/garbled");
      Garbled.Connect (Bad, Node, "/garbled");
      Strings.Set (Good, Text ("fine"));
      Strings.Get (In_1, M, Fresh);
      Garbled.Set (Bad, Text ("ignored"));
      Check (Strings.Updated (In_1), "the bad sample is there");
      begin
         Strings.Get (In_1, M, Fresh);
         Check (False, "garbage was decoded");
      exception
         when Crom.Message_Error => null;
      end;
      Check (not Strings.Updated (In_1), "it counts as taken");
      M := Text ("");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("fine"), "the value read before is still there");
      --  In a drain, the good ones are delivered and the bad one is reported at the end.
      Garbled.Set (Bad, Text ("ignored"));
      Strings.Set (Good, Text ("good again"));
      Seen := Null_Unbounded_String;
      begin
         Drain_Quietly (In_1, Count);
         Check (False, "garbage was decoded in a drain");
      exception
         when Crom.Message_Error => null;
      end;
      Check (Seen = "good again,", "the good one was delivered: " & To_String (Seen));
   end A_Bad_Message_Is_Reported_Once;

   procedure Images_Travel_Whole is
      Node  : Crom.Component;
      Opt   : constant Crom.Options := (Capacity => 4 * 1024 * 1024, others => <>);
      Out_1 : Images.Output;
      In_1  : Images.Input;
      Image : Sensor_Msgs.Image.Message;
      Got   : Sensor_Msgs.Image.Message;
      Fresh : Boolean;
      Seq   : Interfaces.Unsigned_64;
      Size  : constant := 720 * 1280 * 3;
   begin
      Create (Node, New_Domain, "camera");
      Images.Connect (Out_1, Node, "/image", Opt);
      Images.Connect (In_1, Node, "/image", Opt);
      Image.header.frame_id := To_Unbounded_String ("camera");
      Image.header.stamp.sec := 12;
      Image.height := 720;
      Image.width := 1280;
      Image.encoding := To_Unbounded_String ("rgb8");
      Image.step := 1280 * 3;
      Crom.Bytes.Set_Length (Image.data, Size);
      for I in 1 .. Size loop
         if I mod 997 = 0 then
            Crom.Bytes.Replace_Element (Image.data, I, Interfaces.Unsigned_8 (I mod 251));
         end if;
      end loop;
      for Round in 1 .. 3 loop
         Image.header.stamp.nanosec := Interfaces.Unsigned_32 (Round);
         Images.Set (Out_1, Image, Seq);
         Images.Get (In_1, Got, Fresh);
         Check (Fresh and then Seq = Interfaces.Unsigned_64 (Round) and then Got = Image, "the image arrives whole");
      end loop;
      --  The value handed out is ours: it does not change when the next one arrives.
      Image.encoding := To_Unbounded_String ("bgr8");
      Images.Set (Out_1, Image);
      Check (Got.encoding = "rgb8" and then Crom.Bytes.Length (Got.data) = Size, "a copy, not a view");
   end Images_Travel_Whole;

   procedure Closing_And_Lifetime is
      Dir   : constant String := New_Domain;
      Out_1 : Strings.Output;
      In_1  : Strings.Input;
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;

      function Slots return Natural is
         Search : Ada.Directories.Search_Type;
         Item   : Ada.Directories.Directory_Entry_Type;
         Count  : Natural := 0;
      begin
         Ada.Directories.Start_Search (Search, Dir, "*.data");
         while Ada.Directories.More_Entries (Search) loop
            Ada.Directories.Get_Next_Entry (Search, Item);
            --  Every component opens its /rosout (D-179): not a slot of these ports.
            if Ada.Strings.Fixed.Index (Ada.Directories.Simple_Name (Item), "%2Frosout") /= 1 then
               Count := Count + 1;
            end if;
         end loop;
         Ada.Directories.End_Search (Search);
         return Count;
      end Slots;
   begin
      declare
         Node : Crom.Component;
      begin
         Create (Node, Dir, "node");
         Check (Crom.Is_Open (Node), "created");
         Strings.Connect (Out_1, Node, "/t");
         Strings.Connect (In_1, Node, "/t");
         Crom.Close (Node);
         Crom.Close (Node);
         Check (not Crom.Is_Open (Node), "closed, twice without harm");
      end;
      --  Inputs and outputs outlive their component.
      Strings.Set (Out_1, Text ("still here"));
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("still here"), "endpoints outlive their component");
      Check (Slots = 1, "one slot");
      Strings.Close (In_1);
      Strings.Close (Out_1);
      Strings.Close (Out_1);
      Check (Slots = 0, "closing releases the shared memory");
      begin
         Strings.Get (In_1, M, Fresh);
         Check (False, "a closed input was used");
      exception
         when Crom.Argument_Error => null;
      end;
      --  Leaving a scope releases too.
      declare
         Node   : Crom.Component;
         Scoped : Strings.Output;
      begin
         Create (Node, Dir, "scoped");
         Strings.Connect (Scoped, Node, "/s");
         Strings.Set (Scoped, Text ("x"));
         Check (Slots = 1, "a slot while in scope");
      end;
      Check (Slots = 0, "released at the end of the scope");
   end Closing_And_Lifetime;

   --  Not-a-number and the infinities are values like any other: laser scans carry them.
   procedure Numbers_That_Are_Not_Numbers is
      function Bits is new Ada.Unchecked_Conversion (Interfaces.IEEE_Float_64, Interfaces.Unsigned_64);
      function Number is new Ada.Unchecked_Conversion (Interfaces.Unsigned_64, Interfaces.IEEE_Float_64);
      package Floats is new Crom.Topics
        (Std_Msgs.Float64.Message, Std_Msgs.Float64.Type_Name, Std_Msgs.Float64.Encode, Std_Msgs.Float64.Decode);
      type Patterns is array (Positive range <>) of Interfaces.Unsigned_64;
      --  Infinity, minus infinity, quiet and signalling NaN, minus zero, the smallest denormal.
      Special : constant Patterns :=
        (16#7FF0_0000_0000_0000#, 16#FFF0_0000_0000_0000#, 16#7FF8_0000_0000_0001#,
         16#7FF0_0000_0000_0001#, 16#8000_0000_0000_0000#, 16#0000_0000_0000_0001#);
      Node  : Crom.Component;
      Out_1 : Floats.Output;
      In_1  : Floats.Input;
      M     : Std_Msgs.Float64.Message;
      Fresh : Boolean;
   begin
      Create (Node, New_Domain, "node");
      Floats.Connect (Out_1, Node, "/f");
      Floats.Connect (In_1, Node, "/f");
      for Pattern of Special loop
         Floats.Set (Out_1, (data => Number (Pattern)));
         Floats.Get (In_1, M, Fresh);
         Check (Fresh and then Bits (M.data) = Pattern, "bit pattern" & Interfaces.Unsigned_64'Image (Pattern));
      end loop;
   end Numbers_That_Are_Not_Numbers;

   procedure Rates is
      type Bad_Rates is array (1 .. 3) of Long_Float;
      Rate  : Crom.Rate;
      Start : constant Ada.Calendar.Time := Ada.Calendar.Clock;
   begin
      Crom.Start (Rate, 200.0);
      for I in 1 .. 10 loop
         Crom.Sleep (Rate);
      end loop;
      Check (Ada.Calendar.Clock - Start >= 0.045 and then Ada.Calendar.Clock - Start < 2.0, "ten ticks of 5 ms");
      Check (Crom.Missed (Rate) = 0, "none missed");
      delay 0.022;
      Crom.Sleep (Rate);
      Check (Crom.Missed (Rate) >= 4, "ticks that passed are counted, not caught up in a burst");
      for Bad of Bad_Rates'(0.0, -1.0, 1.0E12) loop
         begin
            Crom.Start (Rate, Bad);
            Check (False, "a bad rate was accepted");
         exception
            when Crom.Argument_Error => null;
         end;
      end loop;
      declare
         Unset : Crom.Rate;
      begin
         Crom.Sleep (Unset);
         Check (False, "a rate that was not started slept");
      exception
         when Crom.Argument_Error => null;
      end;
      --  A slow rate is one too (it was not: a 32-bit count of nanoseconds).
      declare
         Slow : Crom.Rate;
      begin
         Crom.Start (Slow, 0.1);
      end;
      declare
         Rarely : Crom.Throttle;
         Unset  : Crom.Throttle;
      begin
         Crom.Start (Rarely, 0.05);
         Check (Crom.Allow (Rarely) and then not Crom.Allow (Rarely), "the first goes through, then none");
         delay 0.06;
         Check (Crom.Allow (Rarely) and then not Crom.Allow (Rarely), "one per period");
         Check (not Crom.Allow (Unset), "a throttle that was not started lets nothing through");
         begin
            Crom.Start (Unset, 0.0);
            Check (False, "a throttle of no period was accepted");
         exception
            when Crom.Argument_Error => null;
         end;
      end;
   end Rates;

   ------------------------------------------------------------------
   --  Cycles. Signals are left alone here.

   function Every (Period : Duration; Max_Cycles : Natural := 0) return Crom.Schedule is
     (Period => Period, Max_Cycles => Max_Cycles, Handle_Signals => False, others => <>);

   procedure Schedules_That_Make_No_Sense_Are_Refused is
      Node   : Crom.Component;
      type Rates is array (Positive range <>) of Long_Float;
      function Not_A_Number is new Ada.Unchecked_Conversion (Interfaces.Unsigned_64, Long_Float);
      Report : Crom.Run_Report;
      Ran    : Natural := 0;

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Ran := Ran + 1;
      end Step;

      procedure Run is new Crom.Run_Alone (Step);
   begin
      Create (Node, New_Domain, "node");
      for Bad of Rates'(0.0, -1.0, 1.0E12, 1.0E-9, Not_A_Number (16#7FF8_0000_0000_0001#)) loop
         declare
            S : Crom.Schedule;
         begin
            S := Crom.Hz (Bad);
            Check (False, "a bad rate was accepted:" & Duration'Image (S.Period));
         exception
            when Crom.Argument_Error => null;
         end;
      end loop;
      Check (Crom.Hz (100.0).Period = 0.01, "the period of 100 Hz");
      for Index in 1 .. 4 loop
         declare
            S : Crom.Schedule := Every (0.001, 1);
         begin
            case Index is
               when 1 => S.Period := 0.0;
               when 2 => S.Period := -1.0;
               when 3 => S.Period := 86_401.0;
               when others => S.Deadline := -0.001;
            end case;
            Run (Node, S, Report);
            Check (False, "a bad schedule was accepted:" & Integer'Image (Index));
         exception
            when Crom.Argument_Error => null;
         end;
      end loop;
      Check (Ran = 0, "a step ran on a bad schedule");
   end Schedules_That_Make_No_Sense_Are_Refused;

   procedure The_Step_Runs_On_A_Picture_Of_Its_Inputs is
      Node   : Crom.Component;
      Out_1  : Strings.Output;
      In_1   : Strings.Input;
      Other  : Strings.Input;
      Inputs : Crom.Input_Set;
      Report : Crom.Run_Report;
      Start  : constant Ada.Calendar.Time := Ada.Calendar.Clock;
      Log    : Unbounded_String;
      Last   : Interfaces.Unsigned_64 := 0;

      procedure Step (C : in out Crom.Cycle) is
         M, Again : Std_Msgs.String_Msg.Message;
         Fresh    : Boolean;
         New_One  : constant Boolean := Strings.Updated (In_1);
         Now      : constant Crom.Time := C.Now;
      begin
         Strings.Get (In_1, M, Fresh);
         --  What is published during the step is for the next cycle.
         Strings.Set (Out_1, Text ("from" & Interfaces.Unsigned_64'Image (C.Number)));
         Strings.Get (In_1, Again, Fresh);
         Check (Fresh and then Again = M, "the picture changed during the step");
         Check (New_One, "the cycle began without news");
         Strings.Get (Other, Again, Fresh);
         Check (not Fresh and then not Strings.Updated (Other), "an input nobody writes");
         Check (C.Number = Last + 1 and then Crom."=" (C.Now, Now) and then C.Late >= 0.0, "what the cycle knows");
         Last := C.Number;
         if C.Number <= 2 then
            Append (Log, M.data);
            Append (Log, ",");
         end if;
      end Step;

      procedure Run is new Crom.Run (Step);
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (Out_1, Node, "/t");
      Strings.Connect (In_1, Node, "/t");
      Strings.Connect (Other, Node, "/other");
      Crom.Watch (Inputs, In_1);
      Crom.Watch (Inputs, Other);
      Strings.Set (Out_1, Text ("zero"));
      Run (Node, Every (0.005, 20), Inputs, Report);
      Check (Ada.Calendar.Clock - Start >= 0.095 and then Ada.Calendar.Clock - Start < 2.0, "twenty cycles of 5 ms");
      Check (Log = "zero,from 1,", "what the first cycles saw: " & To_String (Log));
      Check
        (Report.Reason = Crom.By_Max_Cycles and then Report.Steps = 20 and then Report.Held = 0
         and then Report.Max_Step > 0.0, "the report");
      --  Outside a cycle the input follows its topic again.
      Check (Strings.Updated (In_1), "news after the run");
      Strings.Get (In_1, M, Fresh);
      Check (M = Text ("from 20"), "the last value");
   end The_Step_Runs_On_A_Picture_Of_Its_Inputs;

   procedure A_Step_Never_Sees_A_Stale_Input is
      Node      : Crom.Component;
      Out_1     : Strings.Output;
      In_1      : Strings.Input;
      Unset     : Strings.Input;
      Inputs    : Crom.Input_Set;
      Report    : Crom.Run_Report;
      Published : Ada.Calendar.Time := Ada.Calendar.Clock;
      Ran       : Natural := 0;

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
         M     : Std_Msgs.String_Msg.Message;
         Fresh : Boolean;
      begin
         Ran := Ran + 1;
         Check (Ada.Calendar.Clock - Published < 0.06, "a stale value reached the step");
         Strings.Get (In_1, M, Fresh);
         Check (Fresh and then M = Text ("reading"), "the value of the step");
      end Step;

      procedure Run is new Crom.Run (Step);
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (Out_1, Node, "/sensor");
      Strings.Connect (In_1, Node, "/sensor");
      Crom.Watch (Inputs, In_1);
      Crom.Set_Max_Age (In_1, 0.03);
      --  Nothing was ever written: every cycle is held.
      Run (Node, Every (0.002, 5), Inputs, Report);
      Check (Ran = 0 and then Report.Steps = 0 and then Report.Held = 5, "held while there is nothing");
      Check (Report.Withheld = 0, "a broken contract is not a cycle given to the life cycle");
      Strings.Set (Out_1, Text ("reading"));
      Published := Ada.Calendar.Clock;
      Run (Node, Every (0.005, 20), Inputs, Report);
      Check
        (Report.Steps >= 3 and then Report.Held >= 10 and then Report.Steps + Report.Held = 20,
         "runs while fresh, held afterwards:" & Interfaces.Unsigned_64'Image (Report.Steps));
      Crom.Clear_Max_Age (In_1);
      Published := Ada.Calendar.Clock;
      Run (Node, Every (0.001, 2), Inputs, Report);
      Check (Report.Steps = 2, "without a contract an old value is as good as any");
      begin
         Crom.Set_Max_Age (In_1, -1.0);
         Check (False, "a negative age was accepted");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Crom.Set_Max_Age (Unset, 1.0);
         Check (False, "an input that is not connected took a contract");
      exception
         when Crom.Argument_Error => null;
      end;
      declare
         Bad : Crom.Input_Set;
      begin
         Crom.Watch (Bad, Unset);
         Run (Node, Every (0.001, 1), Bad, Report);
         Check (False, "a run took an input that is not connected");
      exception
         when Crom.Argument_Error => null;
      end;
      declare
         Full : Crom.Input_Set;
      begin
         for Index in 1 .. 65 loop
            Crom.Watch (Full, In_1);
         end loop;
         Check (False, "more inputs than a cycle takes");
      exception
         when Crom.Argument_Error => null;
      end;
   end A_Step_Never_Sees_A_Stale_Input;

   Step_Failed : exception;

   procedure Stopping_Deadlines_And_Exceptions is
      Node   : Crom.Component;
      Out_1  : Strings.Output;
      In_1   : Strings.Input;
      Inputs : Crom.Input_Set;
      Report : Crom.Run_Report;
      Steps  : Natural := 0;

      procedure Slow_Then_Stop (C : in out Crom.Cycle) is
      begin
         --  The time of the system never starts again by itself.
         Check (not Crom.Time_Reset (C), "no reset of time on the clock of the system");
         if C.Number = 2 then
            delay 0.05;
         elsif C.Number = 3 then
            C.Stop;
         end if;
      end Slow_Then_Stop;

      procedure Failing (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
         M     : Std_Msgs.String_Msg.Message;
         Fresh : Boolean;
      begin
         Steps := Steps + 1;
         Strings.Get (In_1, M, Fresh);
         raise Step_Failed with "the step failed";
      end Failing;

      procedure Run_Slow is new Crom.Run_Alone (Slow_Then_Stop);
      procedure Run_Failing is new Crom.Run (Failing);
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (Out_1, Node, "/t");
      Strings.Connect (In_1, Node, "/t");
      Crom.Watch (Inputs, In_1);
      Run_Slow
        (Node,
         (Period      => 0.02, Deadline => 0.005, Budget => 0.002, Handle_Signals => False,
          Stuck_After => 5.0, On_Stuck => Crom.Stuck_Warn, others => <>),
         Report);
      Check
        (Report.Reason = Crom.By_Step and then Report.Steps = 3 and then Report.Skipped = 1
         and then Report.Deadline_Misses = 2 and then Report.Max_Step >= 0.05 and then Report.Max_Late >= 0.005,
         "the report of a slow run");
      --  The long step for sure; a short one too when a busy machine holds it over 2 ms.
      Check (Report.Budget_Overruns in 1 .. 3, "the long step was over its budget");
      --  An exception of the step leaves the run, and the input is not left with the picture.
      Strings.Set (Out_1, Text ("one"));
      begin
         Run_Failing (Node, Every (0.001), Inputs, Report);
         Check (False, "the exception was swallowed");
      exception
         when Error : Step_Failed =>
            Check (Ada.Exceptions.Exception_Message (Error) = "the step failed", "the exception itself");
      end;
      Check (Steps = 1, "one step ran");
      Strings.Set (Out_1, Text ("two"));
      Check (Strings.Updated (In_1), "the input follows its topic again");
      Strings.Get (In_1, M, Fresh);
      Check (M = Text ("two"), "and reads it");
   end Stopping_Deadlines_And_Exceptions;

   procedure A_Request_To_Shut_Down_Ends_The_Run is
      Node   : Crom.Component;
      Report : Crom.Run_Report;
      Steps  : Natural := 0;
      Start  : constant Ada.Calendar.Time := Ada.Calendar.Clock;

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Steps := Steps + 1;
      end Step;

      procedure Run is new Crom.Run_Alone (Step);

      task Asker;

      task body Asker is
      begin
         delay 0.1;
         Crom.Request_Shutdown ("the test is over");
      end Asker;
   begin
      Create (Node, New_Domain, "node");
      Run (Node, Every (5.0), Report);
      Check (Report.Reason = Crom.By_Shutdown and then Steps = 1, "ended by the request");
      Check (Ada.Calendar.Clock - Start < 2.0, "the request did not wait for the next cycle");
      Check (not Crom.Ok, "the request stands");
      declare
         use type Crom.Why_Kind;
         Why : constant Crom.Stop_Why := Crom.Why;
      begin
         Check (Why.Kind = Crom.By_Request
                and then Ada.Strings.Unbounded.To_String (Why.Text) = "the test is over", "what it said");
      end;
      Crom.Request_Shutdown ("another");
      Check (Ada.Strings.Unbounded.To_String (Crom.Why.Text) = "the test is over", "the first stays");
      Crom.Clear_Shutdown;
      Check (Crom.Ok, "until it is cleared");
      declare
         use type Crom.Why_Kind;
      begin
         Check (Crom.Why.Kind = Crom.Not_Stopped, "nothing to say");
      end;
   end A_Request_To_Shut_Down_Ends_The_Run;

   procedure Real_Time_When_Asked_For is
      Node   : Crom.Component;
      Report : Crom.Run_Report;
      Ran    : Natural := 0;

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Ran := Ran + 1;
      end Step;

      procedure Run is new Crom.Run_Alone (Step);
      Asked : Crom.Schedule := Every (0.005, 3);
   begin
      Create (Node, New_Domain, "node");
      Run (Node, Every (0.001, 2), Report);
      Check (Report.Realtime_Priority = 0, "ordinary scheduling by default");
      Asked.Deadline := 0.001;
      Asked.Realtime := Crom.If_Permitted;
      Run (Node, Asked, Report);
      --  Where the machine allows it, a deadline of 1 ms is priority 80.
      Check (Report.Steps = 3 and then Report.Realtime_Priority in 0 | 80, "real time if permitted");
      --  Tied to a processor that is not there: nothing runs.
      Ran := 0;
      Asked.Realtime := Crom.Required;
      Asked.Cpu := 1023;
      begin
         Run (Node, Asked, Report);
         Check (False, "a run on a processor that does not exist");
      exception
         when Crom.IO_Error => null;
      end;
      Check (Ran = 0, "nothing ran");
   end Real_Time_When_Asked_For;

   procedure Stretches_Of_A_Step_With_A_Name is
      Node   : Crom.Component;
      Report : Crom.Run_Report;
      Steps  : Natural := 0;

      procedure Step (C : in out Crom.Cycle) is
         Outer : Crom.Span;
         Unused : Crom.Span;
      begin
         Crom.Start (Outer, C, "plan");
         declare
            Inner : Crom.Span;
            Long  : constant String (1 .. 200) := (others => 'x');
         begin
            Crom.Start (Inner, C, Long);
            --  Starting again ends the one in progress.
            Crom.Start (Inner, C, "again");
         end;
         Crom.Finish (Outer);
         Crom.Finish (Outer);
         Crom.Finish (Unused);
         begin
            Crom.Start (Outer, C, "");
            Check (False, "an empty name was accepted");
         exception
            when Crom.Argument_Error => null;
         end;
         begin
            Crom.Start (Outer, C, "a" & ASCII.NUL & "b");
            Check (False, "a NUL in a name was accepted");
         exception
            when Crom.Argument_Error => null;
         end;
         Steps := Steps + 1;
      end Step;

      procedure Run is new Crom.Run_Alone (Step);
   begin
      Create (Node, New_Domain, "node");
      Run (Node, Every (0.001, 3), Report);
      Check (Steps = 3 and then Report.Steps = 3, "three steps with their stretches");
   end Stretches_Of_A_Step_With_A_Name;

   procedure Messages_For_People_And_Kept_Messages is
      Node    : Crom.Component;
      Unmade  : Crom.Component;
      Events  : Strings.Output;
      Reader  : Strings.Input;
      Count   : Natural;
   begin
      Create (Node, New_Domain, "node", "/robot");
      Crom.Set_Log_Level (Node, Crom.Warn);
      Crom.Log_Info (Node, "left out");
      Crom.Log_Warn (Node, "the map is old (said by the Ada test, on purpose)");
      Crom.Log (Node, Crom.Error, "a" & ASCII.NUL & "b");
      begin
         Crom.Log_Info (Unmade, "nobody");
         Check (False, "a component that was never created spoke");
      exception
         when Crom.Argument_Error => null;
      end;
      --  An output that keeps its last messages: a drain gets every one of them.
      Strings.Connect (Events, Node, "/events", (Capacity => 256, History => 8, others => <>));
      Strings.Connect (Reader, Node, "/events");
      Seen := Null_Unbounded_String;
      Seen_Count := 0;
      for N in 1 .. 5 loop
         Strings.Set (Events, Text ("e" & Character'Val (Character'Pos ('0') + N)));
      end loop;
      Drain (Reader, Count);
      Check (Count = 5 and then Seen = "e1,e2,e3,e4,e5,", "every message of a burst: " & To_String (Seen));
   end Messages_For_People_And_Kept_Messages;

   --  A member of a group that says what it was asked in Said ("who:transition ").
   Said : Unbounded_String;

   type Member is new Crom.Transition_Handler with record
      Who    : Unbounded_String;
      Refuse : Unbounded_String;
      Raises : Boolean := False;
   end record;

   overriding function On_Transition (M : in out Member; T : Crom.Transition) return Boolean;

   overriding function On_Transition (M : in out Member; T : Crom.Transition) return Boolean is
      use type Crom.Transition;
      Entry_Text : constant String := To_String (M.Who) & ":" & Ada.Characters.Handling.To_Lower (T'Image);
   begin
      Append (Said, Entry_Text & " ");
      --  Its error processing recovers it.
      if M.Raises and then T /= Crom.Error then
         raise Constraint_Error with "the code of " & To_String (M.Who);
      end if;
      return Entry_Text /= To_String (M.Refuse);
   end On_Transition;

   function Take return String is
      Result : constant String := Ada.Strings.Fixed.Trim (To_String (Said), Ada.Strings.Right);
   begin
      Said := Null_Unbounded_String;
      return Result;
   end Take;

   procedure A_Group_Runs_The_Code_Of_Each_Member_In_Order is
      use type Crom.Lifecycle_State;
      Dir     : constant String := New_Domain;
      Leader  : Crom.Component;
      A, B    : Crom.Component;
      Late    : Crom.Component;
      System  : aliased Member;
      Code_A  : aliased Member;
      Code_B  : aliased Member;
      Refused : Natural := 0;
      Report  : Crom.Run_Report;

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         if not Crom.Make_Transition (Leader, Crom.Deactivate) then
            Check (False, "made by hand while cycles run");
         end if;
      exception
         when Crom.Argument_Error => Refused := Refused + 1;
      end Step;

      procedure Run is new Crom.Run_Alone (Step);
   begin
      Create (Leader, Dir, "system");
      Create (A, Dir, "a");
      Create (B, Dir, "b");
      Create (Late, Dir, "late");
      System.Who := To_Unbounded_String ("system");
      Code_A.Who := To_Unbounded_String ("a");
      Code_B.Who := To_Unbounded_String ("b");
      Crom.Follow_With (A, Leader, Code_A'Access);
      Crom.Follow_With (B, Leader, Code_B'Access);
      Said := Null_Unbounded_String;

      --  Up: the leader first, then its followers in their order; all or none.
      Check (Crom.Make_Transition (Leader, Crom.Configure, System'Access), "configured");
      Check (Take = "system:configure a:configure b:configure", "in order");
      Code_B.Refuse := To_Unbounded_String ("b:activate");
      Check (not Crom.Make_Transition (Leader, Crom.Activate, System'Access), "refused by b");
      Check
        (Take = "system:activate a:activate b:activate a:deactivate system:deactivate",
         "undone in reverse order");
      Check (Crom.State (B) = Crom.Inactive and then Crom.State (Leader) = Crom.Inactive, "nobody moved");
      --  An exception is a failure: nothing is undone, the group goes to its error
      --  processing (followers first), which recovers it: unconfigured, and an error.
      Code_B.Refuse := Null_Unbounded_String;
      Code_A.Raises := True;
      begin
         Check (not Crom.Make_Transition (Leader, Crom.Activate, System'Access), "refused by an exception");
         Check (False, "an exception was taken for a refusal");
      exception
         when Error : others =>
            Check
              (Ada.Strings.Fixed.Index
                 (Ada.Exceptions.Exception_Message (Error),
                  "its code for activate failed: CONSTRAINT_ERROR: the code of a") > 0,
               "the failure says what: " & Ada.Exceptions.Exception_Message (Error));
      end;
      Check (Take = "system:activate a:activate b:error a:error system:error", "a raised");
      Check (Crom.State (Leader) = Crom.Unconfigured, "recovered by its error processing");
      Code_A.Raises := False;
      Check (Crom.Make_Transition (Leader, Crom.Configure, System'Access), "configured again");
      Said := Null_Unbounded_String;
      Check (Crom.Make_Transition (Leader, Crom.Activate, System'Access), "activated");
      Said := Null_Unbounded_String;

      --  Down: the followers first, in reverse order; refused or not, it is made.
      System.Refuse := To_Unbounded_String ("system:deactivate");
      Code_B.Refuse := To_Unbounded_String ("b:deactivate");
      Check (Crom.Make_Transition (Leader, Crom.Deactivate, System'Access), "deactivated");
      Check (Take = "b:deactivate a:deactivate system:deactivate", "the leader last");
      Check (Crom.State (A) = Crom.Inactive, "everybody went down");
      Check (Crom.Make_Transition (Leader, Crom.Cleanup), "without code of the leader");
      Check (Take = "b:cleanup a:cleanup", "the followers' code still runs");
      Check (not Crom.Make_Transition (Leader, Crom.Activate), "not from unconfigured");
      Check (Take = "", "nobody was asked");

      --  The life cycle is the leader's; and not by hand while cycles of the group exist.
      begin
         Check (not Crom.Make_Transition (A, Crom.Configure), "a follower made it");
         Check (False, "a follower made a transition");
      exception
         when Crom.Argument_Error => null;
      end;
      Run (Leader, Every (0.001, 2), Report);
      Check (Refused = 2 and then Report.Steps = 2, "refused inside the cycles");
      Check (Take = "a:configure b:configure a:activate b:activate", "the cycles run the followers' code");
      Check (Crom.State (B) = Crom.Active, "active");
      --  Shut down by hand once the cycles are over: the followers' code, in reverse order.
      --  (A run ended by a shutdown from outside says By_Finalized: see the group example.)
      Check (Crom.Make_Transition (Leader, Crom.Shutdown), "shut down");
      Check (Take = "b:shutdown a:shutdown", "in reverse order");
      Check (Crom.State (A) = Crom.Finalized, "finalized");
      begin
         Crom.Follow_With (Late, Leader, System'Access);
         Check (False, "code joined a group past unconfigured");
      exception
         when Crom.Argument_Error => null;
      end;
   end A_Group_Runs_The_Code_Of_Each_Member_In_Order;

   --  Integrity (D-110): what a writer that adds a check publishes is read; what one that does not
   --  publishes, refused as if it had not come.
   procedure Only_What_Is_Signed_Is_Read is
      Node   : Crom.Component;
      Checked : Strings.Output;
      Plain  : Strings.Output;
      In_1   : Strings.Input;
      M      : Std_Msgs.String_Msg.Message := Text ("untouched");
      Fresh  : Boolean;
      Seq    : Interfaces.Unsigned_64;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (In_1, Node, "/cmd", (Integrity => True, others => <>));
      Strings.Connect (Plain, Node, "/cmd");
      Strings.Set (Plain, Text ("without a check"), Seq);
      Strings.Get (In_1, M, Fresh);
      Check (not Fresh and then M = Text ("untouched"), "a message without a check is refused");
      Strings.Connect (Checked, Node, "/cmd", (Integrity => True, others => <>));
      Strings.Set (Checked, Text ("checked"), Seq);
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("checked"), "a checked message is read");
   end Only_What_Is_Signed_Is_Read;

   --  Aud-8: past what its writer said, a message is as none, whatever its reader asks.
   procedure A_Message_Is_Good_For_What_Its_Writer_Says is
      Node  : Crom.Component;
      Out_1 : Strings.Output;
      In_1  : Strings.Input;
      M     : Std_Msgs.String_Msg.Message := Text ("untouched");
      Good  : Boolean;
      Seq   : Interfaces.Unsigned_64;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (Out_1, Node, "/cmd", (Valid_For => 0.04, others => <>));
      Strings.Connect (In_1, Node, "/cmd");
      Strings.Set (Out_1, Text ("go"), Seq);
      Strings.Get (In_1, M, Good);
      Check (Good and then M = Text ("go"), "just published");
      delay 0.07;
      M := Text ("untouched");
      Strings.Get (In_1, M, Good);
      Check (not Good and then M = Text ("untouched"), "past its 40 ms");
      Strings.Set (Out_1, Text ("again"), Seq);
      Strings.Get (In_1, M, Good);
      Check (Good and then M = Text ("again"), "a new one is good again");
   end A_Message_Is_Good_For_What_Its_Writer_Says;


   procedure T1 is new Test (Set_Then_Get);
   procedure T2 is new Test (Values_Outlive_Their_Writer);
   procedure T3 is new Test (Several_Writers_And_Drain);
   procedure T4 is new Test (Waiting);
   procedure T5 is new Test (Remapping);
   procedure T6 is new Test (Failures_Are_Exceptions);
   procedure T7 is new Test (A_Bad_Message_Is_Reported_Once);
   procedure T8 is new Test (Images_Travel_Whole);
   procedure T9 is new Test (Closing_And_Lifetime);
   procedure T10 is new Test (Rates);
   procedure T11 is new Test (Numbers_That_Are_Not_Numbers);
   procedure T12 is new Test (Schedules_That_Make_No_Sense_Are_Refused);
   procedure T13 is new Test (The_Step_Runs_On_A_Picture_Of_Its_Inputs);
   procedure T14 is new Test (A_Step_Never_Sees_A_Stale_Input);
   procedure T15 is new Test (Stopping_Deadlines_And_Exceptions);
   procedure T16 is new Test (A_Request_To_Shut_Down_Ends_The_Run);
   procedure T17 is new Test (Real_Time_When_Asked_For);
   procedure T18 is new Test (Stretches_Of_A_Step_With_A_Name);
   procedure T19 is new Test (Messages_For_People_And_Kept_Messages);
   procedure T20 is new Test (A_Group_Runs_The_Code_Of_Each_Member_In_Order);

   --  Rewiring from outside: Crom.Remote looks at the domain of the variables of the process.
   procedure Components_Are_Rewired_From_Outside is
      Dir  : constant String := New_Domain;
      Node : Crom.Component;
      In_1 : Strings.Input;
      Stop : Boolean := False
        with Atomic;
      use type Crom.Remote.Remapped_Vectors.Vector;
   begin
      Ada.Environment_Variables.Set ("CROM_SHM_DIR", Dir);
      Ada.Environment_Variables.Set ("ROS_DOMAIN_ID", "12");
      Create (Node, Dir, "listener");
      Strings.Connect (In_1, Node, "/chatter");
      declare
         --  The program reads it all the time, as a listener does.
         task Reader;
         task body Reader is
         begin
            while not Stop loop
               if Strings.Updated (In_1) then
                  null;
               end if;
               delay 0.001;
            end loop;
         end Reader;
         All_Of : constant Crom.Remote.Component_Vectors.Vector := Crom.Remote.Ports;
      begin
         Check (Natural (All_Of.Length) = 1 and then To_String (All_Of.First_Element.Node) = "/listener"
                  and then Length (All_Of.First_Element.Machine) > 0, "seen, with its machine");
         declare
            P : constant Crom.Remote.Port := All_Of.First_Element.Ports.First_Element;
         begin
            Check (not P.Output and then To_String (P.Declared) = "/chatter" and then To_String (P.Current) = "/chatter"
                     and then To_String (P.Ros_Type) = "std_msgs/msg/String", "its port");
         end;
         --  Checked first (D-149): what would change, and nothing changed.
         declare
            Would : constant Crom.Remote.Remapped_Vectors.Vector := Crom.Remote.Check ("/listener", "/chatter", "/other");
         begin
            Check (Natural (Would.Length) = 1 and then To_String (Would.First_Element.Now) = "/other"
                     and then To_String (Would.First_Element.Before) = "/chatter", "checked");
         end;
         Check (To_String (Crom.Remote.Ports.First_Element.Ports.First_Element.Current) = "/chatter",
                "a check changes nothing");
         begin
            Check (Crom.Remote.Check ("/listener", "/nothing", "/x").Is_Empty and False, "a bad rule was taken");
         exception
            when E : Crom.Name_Error =>
               Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (E), "it would not be done") > 0,
                      "the reason: " & Ada.Exceptions.Exception_Message (E));
         end;
         Check (Crom.Remote.Check ("/listener", Crom.Remote.Rule_Array'(1 .. 0 => <>)).Is_Empty, "no rules to check");
         declare
            Done : constant Crom.Remote.Remapped_Vectors.Vector := Crom.Remote.Remap ("/listener", "/chatter", "/other");
         begin
            Check (Natural (Done.Length) = 1 and then To_String (Done.First_Element.Now) = "/other"
                     and then To_String (Done.First_Element.Before) = "/chatter", "remapped");
         end;
         Check (To_String (Crom.Remote.Ports.First_Element.Ports.First_Element.Current) = "/other", "seen moved");
         Check (Natural (Crom.Remote.Reset ("/listener").Length) = 1, "reset");
         Check (Crom.Remote.Reset ("/listener") = Crom.Remote.Remapped_Vectors.Empty_Vector, "nothing more to reset");
         begin
            Check (Crom.Remote.Remap ("/listener", "/nothing", "/x").Is_Empty, "no exception");
         exception
            when E : Crom.Name_Error =>
               Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (E), "has no port /nothing") > 0,
                      "the reason: " & Ada.Exceptions.Exception_Message (E));
         end;
         --  Whether a name makes sense, the core says; and a negative wait is a mistake.
         begin
            Check (Crom.Remote.Remap ("/listener", "/chatter", "/a b").Is_Empty and False, "a bad topic was taken");
         exception
            when E : Crom.Name_Error =>
               Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (E), "is not a name") > 0,
                      "the reason: " & Ada.Exceptions.Exception_Message (E));
         end;
         begin
            Check (Crom.Remote.Remap ("/listener", "/chatter", "/x", When_Ready => -1.0).Is_Empty and False,
                   "a negative wait was taken");
         exception
            when Crom.Argument_Error => null;
         end;
         begin
            Check (Crom.Remote.Reset ("/listener", Timeout => -1.0).Is_Empty and False, "a negative timeout was taken");
         exception
            when Crom.Argument_Error => null;
         end;
         Check (Crom.Remote.Remap ("/listener", Crom.Remote.Rule_Array'(1 .. 0 => <>)).Is_Empty, "no rules");
         Stop := True;
      exception
         when others =>
            --  The reader ends before the failure goes on.
            Stop := True;
            raise;
      end;
      Ada.Environment_Variables.Clear ("CROM_SHM_DIR");
      Ada.Environment_Variables.Clear ("ROS_DOMAIN_ID");
   end Components_Are_Rewired_From_Outside;

   procedure T21 is new Test (Components_Are_Rewired_From_Outside);

   procedure Reactions_To_Missed_Deadlines_And_Stale_Inputs is
      Node   : Crom.Component;
      Sensor : Crom.Component;
      Out_1  : Strings.Output;
      In_1   : Strings.Input;
      Inputs : Crom.Input_Set;
      Report : Crom.Run_Report;
      Steps  : Natural := 0;
      --  What each step was told of the misses of the cycles before it.
      Before : array (1 .. 200) of Interfaces.Unsigned_64 := (others => 0);

      procedure Slow_Every_Other (C : in out Crom.Cycle) is
      begin
         Steps := Steps + 1;
         Before (Steps) := Crom.Deadline_Misses (C);
         if Steps mod 2 = 0 then
            delay 0.060;
         end if;
      end Slow_Every_Other;

      --  Whether cycle K missed its deadline: told by the next step, or by the report for the
      --  last. A loaded machine misses more than the slow steps, and those are as real (16.18).
      function Missed (K : Positive) return Boolean is
        (Interfaces."<" (Before (K), (if K < Steps then Before (K + 1) else Report.Deadline_Misses)));

      procedure Count (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Steps := Steps + 1;
      end Count;

      procedure Run_Slow is new Crom.Run_Alone (Slow_Every_Other);
      procedure Run_Count is new Crom.Run (Count);
      Made : Boolean;
      Dir  : constant String := New_Domain;
   begin
      Create (Node, Dir, "node");
      --  Reactions that make no sense are refused.
      begin
         Run_Slow
           (Node, (Period => 0.005, Handle_Signals => False, On_Miss => Crom.Stop, Miss_After => 2,
                   Miss_Within => 1, others => <>), Report);
         Check (False, "more misses than cycles");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Run_Slow
           (Node, (Period => 0.005, Handle_Signals => False, On_Miss => Crom.Stop, Miss_Within => 65,
                   others => <>), Report);
         Check (False, "a window over 64");
      exception
         when Crom.Argument_Error => null;
      end;
      --  The error processing is not asked for from outside.
      begin
         Made := Crom.Make_Transition (Node, Crom.Error);
         Check (False, "error made from outside" & Boolean'Image (Made));
      exception
         when Crom.Argument_Error => null;
      end;
      --  Stop after two misses in the last three cycles. Long enough for a busy machine to
      --  make no other cycle late.
      Steps := 0;
      Run_Slow
        (Node, (Period => 0.050, Deadline => 0.030, Max_Cycles => 200, Handle_Signals => False,
                On_Miss => Crom.Stop, Miss_After => 2, Miss_Within => 3, others => <>), Report);
      Check (Report.Reason = Crom.By_Deadline_Missed, "stopped by its misses");
      declare
         --  The cycle of the second miss in the last three (D-82): the last one.
         function Reaction_At return Natural is
         begin
            for K in 1 .. Steps loop
               declare
                  Count : Natural := 0;
               begin
                  for J in Integer'Max (1, K - 2) .. K loop
                     Count := Count + (if Missed (J) then 1 else 0);
                  end loop;
                  if Count >= 2 then
                     return K;
                  end if;
               end;
            end loop;
            return 0;
         end Reaction_At;
      begin
         for K in 1 .. Steps loop
            Check (K mod 2 = 1 or else Missed (K), "a slow step is a miss:" & Natural'Image (K));
         end loop;
         Check (Reaction_At = Steps, "it stopped at the second miss:" & Natural'Image (Reaction_At));
      end;
      --  An input that keeps being stale stops the cycles, which never ran the step.
      Create (Sensor, Dir, "sensor");
      Strings.Connect (Out_1, Sensor, "/scan");
      Strings.Set (Out_1, Text ("old"));
      delay 0.02;
      Strings.Connect (In_1, Node, "/scan");
      Crom.Set_Max_Age (In_1, 0.005);
      Crom.Watch (Inputs, In_1);
      Steps := 0;
      Run_Count
        (Node, (Period => 0.005, Handle_Signals => False, On_Stale => Crom.Stop, Stale_After => 3, others => <>),
         Inputs, Report);
      Check (Report.Reason = Crom.By_Stale and then Report.Held = 3 and then Steps = 0, "stopped by a stale input");
      --  The daemon gone (Aud-9): shorter than its beat can tell, refused.
      begin
         Run_Count
           (Node,
            (Period => 0.005, Handle_Signals => False, On_Daemon_Lost => Crom.Stop, Daemon_Lost_After => 0.1,
             others => <>),
            Inputs, Report);
         Check (False, "a daemon lost after 100 ms is refused");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (Crom.Stop_Reason'Pos (Crom.By_Daemon_Lost) = 7, "the reason of a daemon gone is the one of C");
      Check (Crom.Stop_Reason'Pos (Crom.By_Allocated) = 8, "the reason of an allocation is the one of C");
   end Reactions_To_Missed_Deadlines_And_Stale_Inputs;

   procedure T22 is new Test (Reactions_To_Missed_Deadlines_And_Stale_Inputs);

   ------------------------------------------------------------------
   --  Activities and sequences (D-87)

   Speed_Writer    : Strings.Shared_Writer;
   Speed_Reader    : Strings.Shared_Reader;
   Notice_Sender   : Strings.Mailbox_Sender;
   Notice_Receiver : Strings.Mailbox_Receiver;
   Owned_Out       : Strings.Output;
   Braked          : Natural := 0 with Atomic;

   type Planner is new Crom.Activities.Step_Handler with record
      Planned : Natural := 0;
   end record;

   overriding procedure On_Step (H : in out Planner; C : in out Crom.Cycle);

   overriding procedure On_Step (H : in out Planner; C : in out Crom.Cycle) is
   begin
      Strings.Publish (Speed_Writer, Text (Interfaces.Unsigned_64'Image (Crom.Number (C))));
      if Crom.Number (C) = 3 then
         Check (Strings.Send (Notice_Sender, Text ("brake")), "a notice sent");
      end if;
      H.Planned := H.Planned + 1;
      if H.Planned >= 30 then
         Crom.Stop (C);
      end if;
   end On_Step;

   procedure Notice (M : Std_Msgs.String_Msg.Message) is
   begin
      Check (M = Text ("brake"), "the notice that was sent");
      Braked := Braked + 1;
   end Notice;

   procedure Drain_Notices is new Strings.Drain_Mailbox (Notice);

   type Controller is new Crom.Activities.Step_Handler with record
      Controlled, Changed_Inside : Natural := 0;
   end record;

   overriding procedure On_Step (H : in out Controller; C : in out Crom.Cycle);

   overriding procedure On_Step (H : in out Controller; C : in out Crom.Cycle) is
      pragma Unreferenced (C);
      First, Again : Std_Msgs.String_Msg.Message;
      Had, Has     : Boolean;
      Count        : Natural;
   begin
      Drain_Notices (Notice_Receiver, Count);
      Strings.Get (Speed_Reader, First, Had);
      delay 0.0002;
      Strings.Get (Speed_Reader, Again, Has);
      if Had /= Has or else (Had and then First /= Again) then
         H.Changed_Inside := H.Changed_Inside + 1;
      end if;
      H.Controlled := H.Controlled + 1;
   end On_Step;

   type Recorder is new Crom.Transition_Handler with record
      Said : Unbounded_String;
   end record;

   overriding function On_Transition (H : in out Recorder; T : Crom.Transition) return Boolean;

   overriding function On_Transition (H : in out Recorder; T : Crom.Transition) return Boolean is
   begin
      Append (H.Said, Crom.Transition'Image (T) & " ");
      return True;
   end On_Transition;

   procedure Activities_Sequences_Shared_Values_And_Mailboxes is
      use type Crom.Lifecycle_State;
      Dir      : constant String := New_Domain;
      System   : Crom.Component;
      Worker   : Crom.Component;
      Speed    : Strings.Shared;
      Notices  : Strings.Mailbox;
      Plan     : aliased Crom.Activities.Activity;
      Control  : aliased Crom.Activities.Sequence;
      Planning : aliased Planner;
      Steering : aliased Controller;
      Said     : aliased Recorder;
      To_Plan  : Crom.Activities.Port_Set;
      To_Steer : Crom.Activities.Port_Set;
      Reports  : Crom.Activities.Report_List (1 .. 3);
   begin
      Create (System, Dir, "system");
      Create (Worker, Dir, "worker");
      Crom.Follow (Worker, System);
      Strings.Create (Speed, "speed", Capacity => 64);
      Strings.Writer (Speed, Speed_Writer);
      Strings.Reader (Speed, Speed_Reader);
      Strings.Create (Notices, "notices", Capacity => 4, Size => 64);
      Strings.Sender (Notices, Notice_Sender);
      Strings.Receiver (Notices, Notice_Receiver);
      Braked := 0;
      Crom.Activities.Own (To_Plan, Speed_Writer);
      Crom.Activities.Own (To_Plan, Notice_Sender);
      Crom.Activities.Own (To_Steer, Speed_Reader);
      Crom.Activities.Own (To_Steer, Notice_Receiver);
      Plan.Create (System, "plan", Every (0.005), To_Plan, Planning'Access);
      Control.Create ("control", Every (0.001));
      Control.Add (Worker, To_Steer, Steering'Access);
      Check (Control.Length = 1, "one component in the sequence");
      Crom.Set_On_Transition (System, Said'Access);
      Crom.Activities.Run (System, (1 => Control'Unchecked_Access), Reports);
      Check (Reports (1).Reason = Crom.By_Step, "the activity stopped itself");
      Check (Reports (2).Reason = Crom.By_Together, "the sequence ended with it");
      Check (Reports (3).Steps = Interfaces.Unsigned_64 (Steering.Controlled), "its component's steps");
      Check (Planning.Planned = 30 and then Steering.Controlled > 30, "both ran");
      Check (Braked = 1, "the notice arrived once");
      Check (Steering.Changed_Inside = 0, "a shared value changed inside a step");
      Check (To_String (Said.Said) = "CONFIGURE ACTIVATE ", "the transitions: " & To_String (Said.Said));
      Check (Crom.State (System) = Crom.Active, "left active");
   end Activities_Sequences_Shared_Values_And_Mailboxes;

   --  D-124: activities of the component of the process, without a component.
   type Ticker is new Crom.Activities.Step_Handler with record
      Ticks : Natural := 0;
   end record;

   overriding procedure On_Step (H : in out Ticker; C : in out Crom.Cycle);

   overriding procedure On_Step (H : in out Ticker; C : in out Crom.Cycle) is
   begin
      H.Ticks := H.Ticks + 1;
      --  Nothing in hand: it says things as the process.
      Crom.Log_Info ("a tick of the process");
      if H.Ticks >= 5 then
         Crom.Stop (C);
      end if;
   end On_Step;

   --  The lines the process said on /rosout (D-189), as "name level text;".
   Process_Lines : Unbounded_String;

   procedure Collect_Line (M : Rcl_Interfaces.Log.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Append (Process_Lines, To_String (M.name) & Interfaces.Unsigned_8'Image (M.level) & " " & To_String (M.msg) & ";");
   end Collect_Line;

   procedure Drain_Lines is new Logs.Drain (Collect_Line);

   procedure Activities_Of_The_Process is
      Dir     : constant String := New_Domain;
      Watcher : Crom.Component;
      Rosout  : Logs.Input;
      Deep    : Crom.Options := Crom.Default_Options;
      Lines   : Natural;
      Node    : Crom.Component;
      Tick    : aliased Crom.Activities.Activity;
      Loose   : aliased Crom.Activities.Activity;
      Counter : aliased Ticker;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 1);
   begin
      Ada.Environment_Variables.Set ("CROM_SHM_DIR", Dir);
      Ada.Environment_Variables.Set ("ROS_DOMAIN_ID", "12");
      Ada.Environment_Variables.Set ("CROM_AUTOSTART", "0");
      Check (Crom.Nanoseconds (Crom.Now) > 0, "the clock of the domain without a component");
      --  Whoever reads /rosout, there before the process says anything (D-189).
      Create (Watcher, Dir, "watcher");
      Deep.Depth := 100;
      Logs.Connect (Rosout, Watcher, "/rosout", Deep);
      Tick.Create ("tick", Every (0.002), None, Counter'Access);
      Crom.Activities.Run (Crom.Activities.Activity_List'(1 => Tick'Unchecked_Access), Reports);
      Check (Reports (1).Reason = Crom.By_Step, "the activity stopped itself");
      Check (Reports (1).Steps = 5 and then Counter.Ticks = 5, "five steps");
      --  What the steps said reached /rosout, as the node called as the program.
      Drain_Lines (Rosout, Lines);
      Check (Lines = 5 and then Process_Lines = 5 * "test_api 20 a tick of the process;",
             "the lines of the process on /rosout: " & To_String (Process_Lines));
      --  A component with nothing to run is not a run of the process: and a run of no
      --  component at all is refused.
      Create (Node, Dir, "node");
      Loose.Create ("loose", Every (0.002), None, Counter'Access);
      begin
         Crom.Activities.Run (Crom.Activities.Component_List'(1 .. 0 => null), Crom.Activities.No_Sequences, Reports);
         Check (False, "a run of no component ran");
      exception
         when Crom.Argument_Error =>
            null;
      end;
      --  The process starts unconfigured, inactive or active (D-161).
      begin
         Crom.Activities.Start_In (Crom.Finalized);
         Check (False, "the process started finalized");
      exception
         when Crom.Argument_Error => null;
      end;
      Ada.Environment_Variables.Clear ("CROM_AUTOSTART");
   end Activities_Of_The_Process;

   --  Reads a buffer of frames in the step of an activity: nothing to update by hand.
   type Frame_Reader is new Crom.Activities.Step_Handler with record
      Frames : access Crom.TF.Buffer;
      Found  : Long_Float := 0.0;
      Steps  : Natural := 0;
   end record;

   overriding procedure On_Step (H : in out Frame_Reader; C : in out Crom.Cycle);

   overriding procedure On_Step (H : in out Frame_Reader; C : in out Crom.Cycle) is
      Seen  : Crom.TF.Stamped_Transform;
      Known : Boolean;
   begin
      H.Steps := H.Steps + 1;
      Crom.TF.Latest (H.Frames.all, "world", "robot", Seen, Known);
      if Known then
         H.Found := Seen.Value.Translation.X;
         Crom.Stop (C);
      elsif H.Steps >= 300 then
         Crom.Stop (C);
      end if;
   end On_Step;

   procedure Life_Cycle_By_Hand_Words_And_Frames_In_An_Activity is
      Dir     : constant String := New_Domain;
      Node    : Crom.Component;
      Said    : aliased Recorder;
      Report  : Crom.Run_Report;
      Ran     : Natural := 0;
      Teller  : Crom.Component;
      Asker   : Crom.Component;
      Told    : Crom.TF.Broadcaster;
      Frames  : aliased Crom.TF.Buffer;
      Reader  : aliased Frame_Reader;
      Read    : aliased Crom.Activities.Activity;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 1);

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Ran := Ran + 1;
      end Step;

      procedure Run is new Crom.Run_Alone (Step);
   begin
      --  Taken to work by its program before its run, with its own code: the run goes on
      --  from there (9.11).
      Create (Node, Dir, "blinker");
      Crom.Start_In (Node, Crom.Unconfigured);
      Crom.Set_On_Transition (Node, Said'Access);
      Check (Crom.Make_Transition (Node, Crom.Configure), "configured by hand");
      Check (Crom.Make_Transition (Node, Crom.Activate), "activated by hand");
      Run (Node, Every (0.001, 3), Report);
      Check (Ran = 3 and then Report.Steps = 3, "active from the start");
      Check (To_String (Said.Said) = "CONFIGURE ACTIVATE ", "its own code, once: " & To_String (Said.Said));
      --  The words of the core.
      Check (Crom.To_String (Crom.Inactive) = "inactive", "a state says its word");
      Check (Crom.To_String (Crom.Error) = "error", "a transition says its word");
      --  A buffer of the component, read in an activity.
      Create (Teller, Dir, "teller");
      Create (Asker, Dir, "asker");
      Crom.TF.Create (Told, Teller);
      Crom.TF.Create (Frames, Asker);
      Crom.TF.Send_Static (Told, "world", "robot", Crom.TF.From_Translation (1.0, 0.0, 0.0));
      Reader.Frames := Frames'Unchecked_Access;
      Read.Create (Asker, "read", Every (0.002), None, Reader'Access);
      Crom.Activities.Run (Asker, Reports);
      Check (Reader.Found = 1.0, "the frame, read in an activity:" & Long_Float'Image (Reader.Found));
   end Life_Cycle_By_Hand_Words_And_Frames_In_An_Activity;

   --  D-126: services in Ada, what they refuse and say (the examples ask across languages).
   package Adders is new Crom.Services
     ("example_interfaces/srv/AddTwoInts",
      Example_Interfaces.AddTwoInts_Request.Message, Example_Interfaces.AddTwoInts_Request.Encode,
      Example_Interfaces.AddTwoInts_Request.Decode,
      Example_Interfaces.AddTwoInts_Response.Message, Example_Interfaces.AddTwoInts_Response.Encode,
      Example_Interfaces.AddTwoInts_Response.Decode);

   package Fibonaccis is new Crom.Actions
     ("example_interfaces/action/Fibonacci",
      Example_Interfaces.Fibonacci_Goal.Message, Example_Interfaces.Fibonacci_Goal.Encode,
      Example_Interfaces.Fibonacci_Goal.Decode,
      Example_Interfaces.Fibonacci_Result.Message, Example_Interfaces.Fibonacci_Result.Encode,
      Example_Interfaces.Fibonacci_Result.Decode,
      Example_Interfaces.Fibonacci_Feedback.Message, Example_Interfaces.Fibonacci_Feedback.Encode,
      Example_Interfaces.Fibonacci_Feedback.Decode);

   procedure Services_Say_What_They_Cannot_Do is
      Node      : Crom.Component;
      Server    : Adders.Server;
      Client    : Adders.Client;
      Asked     : Example_Interfaces.AddTwoInts_Request.Message;
      Answer    : Example_Interfaces.AddTwoInts_Response.Message;
      Ticket    : Adders.Ticket;
      Available : Boolean;
      Started   : Ada.Calendar.Time;
   begin
      Create (Node, New_Domain, "node");
      Adders.Connect (Client, Node, "/nobody_serves");
      Check (not Adders.Ready (Client), "nobody serves it");
      Adders.Answer (Client, Answer, Available);
      Check (not Available, "no answer to nothing asked");
      Started := Ada.Calendar.Clock;
      begin
         Answer := Adders.Ask (Client, (a => 1, b => 2), Timeout => 0.3);
         Check (False, "an ask with nobody to answer returned");
      exception
         when Crom.Unanswered_Error => null;
      end;
      Check (Ada.Calendar."-" (Ada.Calendar.Clock, Started) < 3.0, "unanswered in about its time");
      --  Zero does not wait (D-118); negative is refused.
      Started := Ada.Calendar.Clock;
      begin
         Answer := Adders.Ask (Client, (a => 1, b => 2), Timeout => 0.0);
         Check (False, "an ask with no time to wait");
      exception
         when Crom.Unanswered_Error => null;
      end;
      Check (Ada.Calendar."-" (Ada.Calendar.Clock, Started) < 0.2, "zero did not wait");
      begin
         Answer := Adders.Ask (Client, (a => 1, b => 2), Timeout => -1.0);
         Check (False, "an ask with a negative time");
      exception
         when Crom.Argument_Error => null;
      end;
      --  A server with nothing asked of it has nothing to take.
      Adders.Serve (Server, Node, "/adds");
      Adders.Take (Server, Asked, Ticket, Available);
      Check (not Available, "nothing taken");
      Adders.Close (Server);
      Adders.Close (Server);
      begin
         Adders.Take (Server, Asked, Ticket, Available);
         Check (False, "a closed server took");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (Answer.sum = 0, "nothing was answered");
   end Services_Say_What_They_Cannot_Do;

   --  D-136: a server that serves without a rate of its own waits for its requests.
   function Add (R : Example_Interfaces.AddTwoInts_Request.Message)
     return Example_Interfaces.AddTwoInts_Response.Message is (sum => R.a + R.b);

   procedure Servers_Wait_For_Requests is
      procedure Answer_All is new Adders.Answer_All (Add);
      Node      : Crom.Component;
      Server    : Adders.Server;
      Client    : Adders.Client;
      Answer    : Example_Interfaces.AddTwoInts_Response.Message;
      Available : Boolean;
      Started   : Ada.Calendar.Time;
   begin
      Check (Crom.Service_Timeout = 5.0, "a call without a time waits 5 s");
      Check (Crom.Action_Timeout = 60.0, "an ask of an action without a time waits 60 s");
      Create (Node, New_Domain, "node");
      Adders.Serve (Server, Node, "/waited");
      Adders.Connect (Client, Node, "/waited");
      --  Nothing asked: it waits its time; zero does not wait.
      Started := Ada.Calendar.Clock;
      Check (not Adders.Wait (Server, 0.05), "nothing asked");
      Check (Ada.Calendar."-" (Ada.Calendar.Clock, Started) >= 0.05, "it waited its time");
      Check (not Adders.Wait (Server, 0.0), "zero does not wait");
      begin
         Available := Adders.Wait (Server, -1.0);
         Check (False, "a negative wait");
      exception
         when Crom.Argument_Error => null;
      end;
      --  Something asked: at once, until answered.
      Adders.Call (Client, (a => 2, b => 3));
      Check (Adders.Wait (Server, 5.0), "a request is there");
      Check (Adders.Wait (Server, 0.0), "still there until answered");
      Answer_All (Server);
      Check (not Adders.Wait (Server, 0.01), "answered: nothing more");
      Started := Ada.Calendar.Clock;
      loop
         Adders.Answer (Client, Answer, Available);
         exit when Available or else Ada.Calendar."-" (Ada.Calendar.Clock, Started) > 5.0;
         delay 0.001;
      end loop;
      Check (Available and then Answer.sum = 5, "the answer arrived");
      Adders.Close (Server);
      begin
         Available := Adders.Wait (Server, 0.0);
         Check (False, "a closed server waited");
      exception
         when Crom.Argument_Error => null;
      end;
   end Servers_Wait_For_Requests;

   --  Parameters of every type: their defaults come back as they were given, a change is
   --  checked against what was declared, and what cannot be done is said.
   procedure Parameters_Keep_Their_Type_And_Limits is
      use Crom.Parameters;
      Node    : Crom.Component;
      Speed   : Param;
      Count   : Param;
      Flag    : Param;
      Name    : Param;
      Raw     : Param;
      Flags   : Param;
      Numbers : Param;
      Gains   : Param;
      Words   : Param;
      Empty   : Param;
      Fixed   : Param;
      Bad     : Param;
      Listed  : String_Lists.Vector;
   begin
      Create (Node, New_Domain, "params");
      Create
        (Speed, Node, "speed", 1.0,
         (Description => Ada.Strings.Unbounded.To_Unbounded_String ("m/s"), Has_Range => True, Min => 0.0,
          Max => 2.0, others => <>));
      Create (Count, Node, "count", Interfaces.Integer_64'(-7));
      Create (Flag, Node, "flag", True);
      Create (Name, Node, "name", "héroe");
      Create (Raw, Node, "raw", Byte_Array'(0, 255, 7));
      Create (Flags, Node, "flags", Boolean_Array'(True, False));
      Create (Numbers, Node, "numbers", Integer_Array'(Interfaces.Integer_64'First, 0, Interfaces.Integer_64'Last));
      Create (Gains, Node, "gains", Float_Array'(0.5, -1.25));
      Listed.Append ("a");
      Listed.Append ("");
      Listed.Append ("tres palabras");
      Create (Words, Node, "words", Listed);
      Create (Empty, Node, "empty", Integer_Array'(1 .. 0 => 0));
      Create (Fixed, Node, "fixed", Interfaces.Integer_64'(4), (Read_Only => True, others => <>));
      --  What was given comes back, each by its type.
      Check (Kind (Speed) = Float_Param and then Get_Float (Speed) = 1.0, "speed");
      Check (Kind (Count) = Integer_Param and then Get_Integer (Count) = -7, "count");
      Check (Kind (Flag) = Boolean_Param and then Get_Boolean (Flag), "flag");
      Check (Kind (Name) = String_Param and then Get_String (Name) = "héroe", "name");
      Check (Kind (Raw) = Bytes_Param and then Get_Bytes (Raw) = Byte_Array'(0, 255, 7), "raw");
      Check (Get_Booleans (Flags) = Boolean_Array'(True, False), "flags");
      Check
        (Get_Integers (Numbers) = Integer_Array'(Interfaces.Integer_64'First, 0, Interfaces.Integer_64'Last),
         "numbers at their limits");
      Check (Get_Floats (Gains) = Float_Array'(0.5, -1.25), "gains");
      declare
         Got : constant String_Lists.Vector := Get_Strings (Words);
      begin
         Check (String_Lists."=" (Got, Listed), "words, an empty one among them");
      end;
      Check (Get_Integers (Empty)'Length = 0, "an empty list");
      --  Read by another type: refused.
      begin
         Check (Get_Float (Count) = 0.0 and False, "an integer read as a float");
      exception
         when Crom.Type_Error => null;
      end;
      --  Read: nothing new. Changed by the component itself, within its limits: it knows.
      Check (not Updated (Speed), "nothing changed yet");
      Set (Speed, 1.5);
      Check (Get_Float (Speed) = 1.5 and then not Updated (Speed), "its own change is not news");
      Set (Name, "otro");
      Check (Get_String (Name) = "otro", "a text changed");
      --  Out of its limits, of another type or read only: refused, and it stays as it was.
      begin
         Set (Speed, 9.0);
         Check (False, "a speed out of its limits");
      exception
         when Error : Crom.Argument_Error =>
            Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (Error), "between 0 and 2") > 0,
                   "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      Check (Get_Float (Speed) = 1.5 and then not Updated (Speed), "out of limits changed nothing");
      begin
         Set (Speed, "fast");
         Check (False, "a text for a number");
      exception
         when Crom.Argument_Error | Crom.Type_Error | Crom.Type_Mismatch_Error => null;
      end;
      begin
         Set (Fixed, Interfaces.Integer_64'(3));
         Check (False, "a read-only parameter changed");
      exception
         when Error : Crom.Argument_Error =>
            Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (Error), "read only") > 0,
                   "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      Check (Get_Integer (Fixed) = 4, "still 4");
      --  A default out of its own limits, a name twice, a name C would cut: not declared.
      begin
         Create (Bad, Node, "bad", 5.0, (Has_Range => True, Min => 0.0, Max => 2.0, others => <>));
         Check (False, "a default out of its limits");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Create (Bad, Node, "speed", 1.0);
         Check (False, "a parameter declared twice");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Create (Bad, Node, "cut" & ASCII.NUL & "here", 1.0);
         Check (False, "a name with a NUL");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Check (Kind (Bad) = Float_Param and False, "a parameter never declared has a type");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (not Given (Node, "speed"), "nothing given from outside");
      --  Closed (twice is harmless): no more reading.
      Close (Speed);
      Close (Speed);
      begin
         Check (Get_Float (Speed) = 0.0 and False, "a closed parameter read");
      exception
         when Crom.Argument_Error => null;
      end;
   end Parameters_Keep_Their_Type_And_Limits;

   --  Actions with nobody at the other side, and closed: what cannot be done is said.
   procedure Actions_Say_What_They_Cannot_Do is
      Node      : Crom.Component;
      Server    : Fibonaccis.Server;
      Client    : Fibonaccis.Client;
      G         : Example_Interfaces.Fibonacci_Goal.Message;
      R         : Example_Interfaces.Fibonacci_Result.Message;
      F         : Example_Interfaces.Fibonacci_Feedback.Message;
      Status    : Fibonaccis.Goal_Status;
      Available : Boolean;
      Started   : Boolean;
      Begun     : Ada.Calendar.Time;
   begin
      Create (Node, New_Domain, "node");
      Fibonaccis.Connect (Client, Node, "/nobody_serves");
      Check (not Fibonaccis.Ready (Client) and then not Fibonaccis.Busy (Client), "nobody serves it, nothing asked");
      Fibonaccis.Next_Feedback (Client, F, Available);
      Check (not Available, "no news of nothing");
      Fibonaccis.Outcome (Client, Status, R, Available);
      Check (not Available, "no end of nothing");
      Begun := Ada.Calendar.Clock;
      begin
         Fibonaccis.Ask (Client, (order => 3), 0.3, Status, R);
         Check (False, "an ask with nobody to answer returned");
      exception
         when Crom.Unanswered_Error => null;
      end;
      Check (Ada.Calendar."-" (Ada.Calendar.Clock, Begun) < 3.0, "unanswered in about its time");
      --  Zero does not wait (D-118); negative is refused.
      Begun := Ada.Calendar.Clock;
      begin
         Fibonaccis.Ask (Client, (order => 3), 0.0, Status, R);
         Check (False, "an ask with no time to wait");
      exception
         when Crom.Unanswered_Error => null;
      end;
      Check (Ada.Calendar."-" (Ada.Calendar.Clock, Begun) < 0.2, "zero did not wait");
      begin
         Fibonaccis.Ask (Client, (order => 3), -1.0, Status, R);
         Check (False, "an ask with a negative time");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (not Fibonaccis.Wait (Client, 0.05), "nothing happens to nothing");
      --  A server nobody asks: nothing offered, nothing pursued.
      Fibonaccis.Serve (Server, Node, "/fibonacci");
      Fibonaccis.Set_When_Busy (Server, Fibonaccis.Queue);
      Fibonaccis.Poll (Server);
      Fibonaccis.Offer (Server, G, Available);
      Check (not Available, "nothing offered");
      Fibonaccis.Current (Server, G, Available, Started);
      Check (not Available and then not Started, "nothing pursued");
      Fibonaccis.Close (Server);
      Fibonaccis.Close (Server);
      begin
         Fibonaccis.Poll (Server);
         Check (False, "a closed server looked");
      exception
         when Crom.Argument_Error => null;
      end;
      Fibonaccis.Close (Client);
      begin
         Check (Fibonaccis.Ready (Client) and False, "a closed client looked");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (Interfaces."=" (G.order, 0) and then R.sequence.Is_Empty, "nothing came");
   end Actions_Say_What_They_Cannot_Do;

   --  What the commands of crom say, as their --json says it (D-125).
   procedure The_Answers_Of_Crom is
      Node  : Crom.Component;
      Out_T : Strings.Output;
      Watch : Crom.Manage.System_Watch;
   begin
      Create (Node, New_Domain, "asker");
      Strings.Connect (Out_T, Node, "/chatter");
      Strings.Set (Out_T, Text ("hi"));
      declare
         Topics : constant String := Crom.Manage.System_View (Node, "topic list");
      begin
         Check (Ada.Strings.Fixed.Index (Topics, """/chatter""") > 0, "the topic: " & Topics);
         Check (Ada.Strings.Fixed.Index (Topics, """version""") > 0, "its version: " & Topics);
      end;
      Check
        (Ada.Strings.Fixed.Index (Crom.Manage.System_View (Node, "topic info", "/chatter"), "std_msgs") > 0,
         "the topic info");
      begin
         Check (Crom.Manage.System_View (Node, "tops") = "" and False, "an answer that is not there");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Check (Crom.Manage.System_View (Node, "topic info") = "" and False, "an argument missing");
      exception
         when Crom.Argument_Error => null;
      end;
      Crom.Manage.Create (Watch, Node);
      for I in 1 .. 2 loop
         Strings.Set (Out_T, Text ("again"));
         Check (Ada.Strings.Fixed.Index (Crom.Manage.Look (Watch), """version""") > 0, "top looks");
      end loop;
      --  The map, look after look (D-149).
      declare
         Map : Crom.Manage.System_Watch;
      begin
         Crom.Manage.Create (Map, Node);
         for All_Of in Boolean loop
            declare
               Said : constant String := Crom.Manage.Graph (Map, All_Of);
            begin
               Check (Ada.Strings.Fixed.Index (Said, """boxes""") > 0
                        and then Ada.Strings.Fixed.Index (Said, """/asker""") > 0, "the map: " & Said);
            end;
         end loop;
      end;
      --  What it costs, look after look (D-154): rates only from the second look.
      declare
         Used : Crom.Manage.System_Watch;
      begin
         Crom.Manage.Create (Used, Node);
         declare
            First  : constant String := Crom.Manage.Usage (Used);
            Second : constant String := Crom.Manage.Usage (Used);
         begin
            Check (Ada.Strings.Fixed.Index (First, """interval"":null") > 0, "the first usage: " & First);
            Check (Ada.Strings.Fixed.Index (Second, """local"":true") > 0, "the second usage: " & Second);
         end;
      end;
   end The_Answers_Of_Crom;

   --  Ports by the name of their type, with CDR bytes (D-94, D-125).
   procedure Generic_Ports_Carry_Bytes is
      Node      : Crom.Component;
      Typed_Out : Strings.Output;
      Raw_In    : Crom.Generic_Topics.Generic_Input;
      Raw_Out   : Crom.Generic_Topics.Generic_Output;
      Typed_In  : Strings.Input;
      Bytes     : Crom.Bytes.Buffer;
      Available : Boolean;
      Got       : Std_Msgs.String_Msg.Message;
      Has       : Boolean;
   begin
      Create (Node, New_Domain, "bridge");
      Strings.Connect (Typed_Out, Node, "/typed");
      Crom.Generic_Topics.Connect (Raw_In, Node, "/typed", "std_msgs/msg/String");
      Strings.Set (Typed_Out, Text ("hola"));
      Crom.Generic_Topics.Take (Raw_In, Bytes, Available);
      Check (Available and then Crom.Bytes.Length (Bytes) > 4, "the bytes came");
      Crom.Generic_Topics.Take (Raw_In, Bytes, Available);
      Check (not Available, "taken once");
      Crom.Generic_Topics.Connect (Raw_Out, Node, "/raw", "std_msgs/msg/String");
      Strings.Connect (Typed_In, Node, "/raw");
      Check (Interfaces."=" (Crom.Generic_Topics.Set (Raw_Out, Crom.Bytes.To_Array (Bytes)), 1), "published");
      Strings.Get (Typed_In, Got, Has);
      Check (Has and then Ada.Strings.Unbounded.To_String (Got.data) = "hola", "read typed");
      Check (Crom.Generic_Topics.Readers (Raw_Out) = 1, "one input reads it");
      --  Not CDR, or big-endian CDR: refused by the core (D-163), nothing published.
      begin
         Check (Interfaces."=" (Crom.Generic_Topics.Set (Raw_Out, (1 .. 2 => 0)), 0) and False, "too short");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Check (Interfaces."=" (Crom.Generic_Topics.Set (Raw_Out, (0, 0, 0, 0, 1, 0, 0, 0)), 0) and False,
                "big-endian");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (not Strings.Updated (Typed_In), "nothing refused was published");
   end Generic_Ports_Carry_Bytes;

   procedure The_Clock_From_Outside is
      Dir           : constant String := New_Domain;
      Node          : Crom.Component;
      Before, After : Interfaces.Unsigned_32;
      Tool          : Crom.Manage.Manager;
      Asked         : Crom.Manage.Asked;
      Answer        : Crom.Manage.Asked_Outcome;
      Modes         : Crom.Modes.Modes;
      Status        : Crom.Modes.Status;
      Has           : Boolean;
   begin
      Ada.Environment_Variables.Set ("CROM_SHM_DIR", Dir);
      Ada.Environment_Variables.Set ("ROS_DOMAIN_ID", "13");
      Create (Node, Dir, "clock_user");
      begin
         Crom.Clock.Pin ("sim");
         Check (False, "a pin without a daemon");
      exception
         when Crom.Unanswered_Error => null;
      end;
      begin
         Crom.Clock.Pin ("gazebo 2w");
         Check (False, "a bad world");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (Crom.Clock.Pinned = "", "no pin");
      Crom.Clock.Restart (Before, After);
      Check (After > Before, "the epoch goes on");
      --  A tool sees the domain without being a component (D-125).
      Check (Ada.Strings.Fixed.Index (Crom.Manage.System_View ("topic list"), """version"":1") > 0, "a view");
      --  And manages it (D-149, ABI 1.6): what it changes is audited for its actor.
      Ada.Environment_Variables.Set ("CROM_ACTOR", "crom-manager:ada");
      Tool.Create (Timeout => 3.0);
      Tool.Transition ("/nobody", Crom.Activate, Asked);
      Answer := Asked.Wait (5.0);
      Check (Answer.Ended and then not Answer.Done, "nobody to activate");
      Check (Ada.Strings.Fixed.Index (Crom.Manage.System_View ("audit", "1h"), """actor"":""crom-manager:ada""") > 0,
             "audited for the actor");
      Modes.Create;
      begin
         Modes.Get_Status (Status, Has);
         Check (False, "no modes here");
      exception
         when Crom.Mode_Error => null;
      end;
      Ada.Environment_Variables.Clear ("CROM_ACTOR");
      Ada.Environment_Variables.Clear ("CROM_SHM_DIR");
      Ada.Environment_Variables.Clear ("ROS_DOMAIN_ID");
   end The_Clock_From_Outside;

   procedure Installed_Types_And_Definitions is
      use Ada.Strings.Fixed;
      Text : constant String := Crom.Generic_Topics.Type_Definition ("std_msgs/msg/Header");
      Json : constant String := Crom.Generic_Topics.Installed_Types;
   begin
      Check (Index (Text, "string frame_id") > 0 and then Index (Text, "MSG: builtin_interfaces/Time") > 0, "text");
      Check (Index (Json, """std_srvs/srv/SetBool_Request""") > 0, "installed");
      begin
         Check (Crom.Generic_Topics.Type_Definition ("std_msgs/msg/NoSuchType") = "", "not installed");
      exception
         when Crom.Type_Error => null;
      end;
      begin
         Check (Crom.Generic_Topics.Type_Definition ("std_srvs/srv/SetBool_Request") = "", "a part");
      exception
         when Crom.Argument_Error => null;
      end;
   end Installed_Types_And_Definitions;

   Refused : Natural := 0 with Atomic;

   type Writes_Its_Own is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Writes_Its_Own; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Writes_Its_Own; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
   begin
      Strings.Set (Owned_Out, Text ("mine"));
   end On_Step;

   type Writes_Another is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Writes_Another; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Writes_Another; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
   begin
      begin
         Strings.Set (Owned_Out, Text ("not mine"));
      exception
         when Crom.Activity_Error => Refused := Refused + 1;
      end;
      if Refused >= 3 then
         Crom.Stop (C);
      end if;
   end On_Step;

   type Fails is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Fails; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Fails; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
   begin
      raise Program_Error with "on purpose";
   end On_Step;

   type Counts is new Crom.Activities.Step_Handler with record
      Steps : Natural := 0;
   end record;
   overriding procedure On_Step (H : in out Counts; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Counts; C : in out Crom.Cycle) is
      pragma Unreferenced (C);
   begin
      H.Steps := H.Steps + 1;
   end On_Step;

   type No_Map is new Crom.Transition_Handler with null record;
   overriding function On_Transition (H : in out No_Map; T : Crom.Transition) return Boolean;
   overriding function On_Transition (H : in out No_Map; T : Crom.Transition) return Boolean is
      pragma Unreferenced (H);
      use type Crom.Transition;
   begin
      if T = Crom.Configure then
         raise Constraint_Error with "no map";
      end if;
      return True;
   end On_Transition;

   procedure Outputs_Belong_To_Their_Activity_And_Exceptions_Leave_Run is
      Robot   : Crom.Component;
      Owner   : aliased Crom.Activities.Activity;
      Other   : aliased Crom.Activities.Activity;
      Failing : aliased Crom.Activities.Activity;
      Mine    : aliased Writes_Its_Own;
      Theirs  : aliased Writes_Another;
      Broken  : aliased Fails;
      Ports   : Crom.Activities.Port_Set;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 2);
      Pair    : aliased Crom.Activities.Sequence;
      A, B    : aliased Counts;
      Whole   : Crom.Run_Report;
      Stages  : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (Robot, New_Domain, "robot");
      Strings.Connect (Owned_Out, Robot, "/owned");
      Crom.Activities.Own (Ports, Owned_Out);
      Owner.Create (Robot, "owner", Every (0.001), Ports, Mine'Access);
      Other.Create (Robot, "other", Every (0.002), None, Theirs'Access);
      Refused := 0;
      Crom.Activities.Run (Robot, Reports);
      Check (Refused = 3, "another activity cannot write what is not its own");
      Check (Reports (2).Reason = Crom.By_Step and then Reports (1).Reason = Crom.By_Together, "the reports");
      --  What a step raises ends the run and leaves it as it was raised.
      Failing.Create (Robot, "failing", Every (0.001), None, Broken'Access);
      begin
         Crom.Activities.Run (Robot, Reports);
         Check (False, "the exception of a step was lost");
      exception
         when Error : Program_Error =>
            Check (Ada.Exceptions.Exception_Message (Error) = "on purpose", "the same exception");
      end;
      --  Code for a transition that raises: the run ends at once with that exception
      --  (refusing would leave it waiting, unconfigured).
      declare
         Fresh   : Crom.Component;
         Lost    : aliased No_Map;
         Calm    : aliased Counts;
         Waiting : aliased Crom.Activities.Activity;
         Started : constant Ada.Calendar.Time := Ada.Calendar.Clock;
      begin
         --  A component still unconfigured: the robot above was left active.
         Create (Fresh, New_Domain, "lost");
         Waiting.Create (Fresh, "waiting", Every (0.001), None, Calm'Access);
         Crom.Set_On_Transition (Fresh, Lost'Access);
         Crom.Activities.Run (Fresh, Reports);
         Check (False, "the exception of a transition was lost");
      exception
         when Error : Constraint_Error =>
            Check (Ada.Exceptions.Exception_Message (Error) = "no map", "the same exception");
            Check (Ada.Calendar.Clock - Started < 5.0 and then Calm.Steps = 0, "at once, no step");
            Check (Crom."=" (Crom.State (Fresh), Crom.Unconfigured), "recovered by its error processing");
      end;
      --  A name the core does not take, and nothing to run: refused.
      begin
         Owner.Create (Robot, "no spaces", Every (0.001), None, Mine'Access);
         Check (False, "a bad name was taken");
      exception
         when Crom.Argument_Error => null;
      end;
      --  (No activities and no sequences runs what the component keeps, D-161.)
      --  A sequence alone, in this task: each component at its rate.
      Pair.Create ("pair", Every (0.001, 5));
      Pair.Add (Robot, None, A'Access);
      Pair.Add (Robot, None, B'Access, Cycle_Name => "half", Period => 0.002);
      Pair.Run (Whole, Stages);
      Check (Whole.Reason = Crom.By_Max_Cycles and then Whole.Steps = 5, "five cycles");
      Check (A.Steps = 5 and then B.Steps = 3 and then Stages (2).Steps = 3, "the second at half the rate");
      begin
         Pair.Run (Whole, Stages);
         Check (False, "a sequence ran twice");
      exception
         when Crom.Argument_Error => null;
      end;
   end Outputs_Belong_To_Their_Activity_And_Exceptions_Leave_Run;

   Arrived : Unbounded_String;

   procedure Arrival (M : Std_Msgs.String_Msg.Message) is
   begin
      Append (Arrived, To_String (M.data) & ",");
   end Arrival;

   procedure Drain_Arrivals is new Strings.Drain_Mailbox (Arrival);

   procedure Shared_Values_And_Mailboxes_Say_What_Does_Not_Fit is
      Small     : Strings.Shared;
      W, W2     : Strings.Shared_Writer;
      R         : Strings.Shared_Reader;
      Box       : Strings.Mailbox;
      S         : Strings.Mailbox_Sender;
      Rx, Rx2   : Strings.Mailbox_Receiver;
      M         : Std_Msgs.String_Msg.Message;
      Available : Boolean;
      Seq       : Interfaces.Unsigned_64;
      Count     : Natural;
   begin
      Strings.Create (Small, "small", Capacity => 16);
      Strings.Writer (Small, W);
      Strings.Reader (Small, R);
      Strings.Get (R, M, Available);
      Check (not Available, "nothing before the first");
      Strings.Publish (W, Text ("xyz"), Seq);
      Strings.Get (R, M, Available);
      Check (Available and then Seq = 1 and then M = Text ("xyz"), "the value published");
      begin
         Strings.Publish (W, Text ("far longer than sixteen bytes"));
         Check (False, "a value too large was published");
      exception
         when Crom.Too_Large_Error => null;
      end;
      Strings.Get (R, M, Available);
      Check (M = Text ("xyz"), "the value before stays");
      begin
         Strings.Writer (Small, W2);
         Check (False, "a second writer");
      exception
         when Crom.Argument_Error => null;
      end;
      Strings.Create (Box, "box", Capacity => 2, Size => 16);
      Strings.Sender (Box, S);
      Strings.Receiver (Box, Rx);
      Check (Strings.Send (S, Text ("one")) and then Strings.Send (S, Text ("two")), "two fit");
      Check (not Strings.Send (S, Text ("six")), "full: nothing sent, nothing waited");
      Arrived := Null_Unbounded_String;
      Drain_Arrivals (Rx, Count);
      Check (Count = 2 and then To_String (Arrived) = "one,two,", "both taken, in order: " & To_String (Arrived));
      Drain_Arrivals (Rx, Count);
      Check (Count = 0, "each once");
      begin
         Strings.Receiver (Box, Rx2);
         Check (False, "a second receiver");
      exception
         when Crom.Argument_Error => null;
      end;
      --  A type with a largest message needs no size; one without needs it, and is told so.
      declare
         Nothing : Empties.Shared;
         Texts   : Strings.Shared;
         Notes   : Strings.Mailbox;
      begin
         Empties.Create (Nothing, "nothing");
         begin
            Strings.Create (Texts, "texts");
            Check (False, "a shared string without a size");
         exception
            when E : Crom.Argument_Error =>
               Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (E), "give the size") > 0,
                      "it says to give the size");
         end;
         begin
            Strings.Create (Notes, "notes", Capacity => 2);
            Check (False, "a mailbox of strings without a size");
         exception
            when Crom.Argument_Error => null;
         end;
      end;
   end Shared_Values_And_Mailboxes_Say_What_Does_Not_Fit;

   procedure Time_Follows_The_Rules_Of_The_Core is
      use type Crom.Time;
      use type Crom.Time_Span;
      use type Interfaces.Integer_32;
      T       : constant Crom.Time := Crom.To_Time (Interfaces.Integer_64'(1_000_000_000));
      Half    : constant Crom.Time_Span := Crom.To_Time_Span (0.5);
      Latest  : constant Crom.Time := Crom.To_Time (Interfaces.Integer_64'Last);
      Sec     : Interfaces.Integer_32;
      Nanosec : Interfaces.Unsigned_32;
   begin
      Check (Crom.Nanoseconds (T + Half) = 1_500_000_000 and then Crom.Seconds (T + Half) = 1.5, "an instant moves");
      Check (Crom.Nanoseconds ((T - Half) - T) = -500_000_000, "a span with a sign");
      Check (Crom.Nanoseconds (Half * 3.0) = 1_500_000_000 and then -Half < Half and then T < T + Half, "ordered");
      Check (Crom.To_Duration (Half * 3.0) = 1.5, "as Ada's Duration");
      --  Saturated, never wrapped.
      Check (Crom.Nanoseconds (Latest + Half) = Interfaces.Integer_64'Last, "saturated");
      --  Messages: the nanoseconds within the second, never negative.
      Crom.Split (Crom.Seconds_Span (-1.5), Sec, Nanosec);
      Check (Sec = -2 and then Nanosec = 500_000_000, "split as ROS 2 does");
      Check (Crom.Nanoseconds (Crom.To_Time_Span (Sec, Nanosec)) = -1_500_000_000, "and joined back");
      Crom.Split (T, Sec, Nanosec);
      Check (Crom.To_Time (Sec, Nanosec) = T, "an instant too");
   end Time_Follows_The_Rules_Of_The_Core;

   procedure T26 is new Test (Time_Follows_The_Rules_Of_The_Core);

   --  Large state shared by activities (D-98): only through Use_State, only by those declared.
   type Cells is array (1 .. 256) of Interfaces.Unsigned_64;
   package Grids is new Crom.Activities.Guarded_States (Cells);
   Grid : Grids.Guarded;

   type Paint is new Grids.Work with record
      Value : Interfaces.Unsigned_64 := 0;
   end record;
   overriding procedure On_State (W : in out Paint; S : in out Cells);
   overriding procedure On_State (W : in out Paint; S : in out Cells) is
   begin
      S := (others => W.Value);
   end On_State;

   type Look is new Grids.Work with record
      Whole : Boolean := False;
      First : Interfaces.Unsigned_64 := 0;
   end record;
   overriding procedure On_State (W : in out Look; S : in out Cells);
   overriding procedure On_State (W : in out Look; S : in out Cells) is
   begin
      W.First := S (1);
      W.Whole := (for all C of S => C = S (1));
   end On_State;

   type Inside is new Grids.Work with record
      Refused : Boolean := False;
   end record;
   overriding procedure On_State (W : in out Inside; S : in out Cells);
   overriding procedure On_State (W : in out Inside; S : in out Cells) is
      pragma Unreferenced (S);
      Again : Look;
   begin
      Grids.Use_State (Grid, Again);
   exception
      when Crom.Activity_Error => W.Refused := True;
   end On_State;

   type Raises is new Grids.Work with null record;
   overriding procedure On_State (W : in out Raises; S : in out Cells);
   overriding procedure On_State (W : in out Raises; S : in out Cells) is
      pragma Unreferenced (W);
   begin
      S (1) := 7;
      raise Program_Error with "on purpose";
   end On_State;

   Torn, Grid_Refused : Natural := 0 with Atomic;

   type Mapper is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Mapper; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Mapper; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      P : Paint;
   begin
      P.Value := Crom.Number (C);
      Grids.Use_State (Grid, P);
      if Crom.Number (C) >= 30 then
         Crom.Stop (C);
      end if;
   end On_Step;

   type Checker is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Checker; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Checker; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
      L : Look;
   begin
      Grids.Use_State (Grid, L);
      if not L.Whole then
         Torn := Torn + 1;
      end if;
   end On_Step;

   type Intruder is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Intruder; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Intruder; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
      L : Look;
   begin
      Grids.Use_State (Grid, L);
   exception
      when Crom.Activity_Error => Grid_Refused := Grid_Refused + 1;
   end On_Step;

   procedure A_Guarded_State_Is_Shared_By_The_Activities_Declared_Only is
      Base     : Crom.Component;
      Map      : aliased Crom.Activities.Activity;
      Control  : aliased Crom.Activities.Activity;
      Other    : aliased Crom.Activities.Activity;
      M        : aliased Mapper;
      K        : aliased Checker;
      X        : aliased Intruder;
      None     : Crom.Activities.Port_Set;
      Reports  : Crom.Activities.Report_List (1 .. 3);
      Nested   : Inside;
      Bad      : Raises;
      L        : Look;
      Stats    : Grids.Stats;
   begin
      Create (Base, New_Domain, "base");
      Map.Create (Base, "map", Every (0.002), None, M'Access);
      Control.Create (Base, "control", Every (0.001), None, K'Access);
      Other.Create (Base, "other", Every (0.001), None, X'Access);
      Grids.Create (Grid, "grid", (others => 1), (Map'Unchecked_Access, Control'Unchecked_Access));
      --  The most it is held, before they run: more than zero, and every longer hold counted.
      begin
         Grids.Set_Max_Hold (Grid, 0.0);
         Check (False, "a most of zero was taken");
      exception
         when Crom.Argument_Error => null;
      end;
      Grids.Set_Max_Hold (Grid, 0.000_000_001);
      --  Per holder (D-139): named as crom ps names it, of its users, zero for one that never
      --  holds it; the core says what it does not take.
      declare
         type Holder_Names is array (Positive range <>) of String (1 .. 9);
      begin
         for Bad_Holder of Holder_Names'("two words", "/other:x ") loop
            begin
               Grids.Set_Max_Hold_Of (Grid, Ada.Strings.Fixed.Trim (Bad_Holder, Ada.Strings.Right), 0.001);
               Check (False, "a holder that is not one of its users was taken");
            exception
               when Crom.Argument_Error => null;
            end;
         end loop;
      end;
      begin
         Grids.Set_Max_Hold_Of (Grid, "/base:map", -1.0);
         Check (False, "a negative most was taken");
      exception
         when Crom.Argument_Error => null;
      end;
      Grids.Set_Max_Hold_Of (Grid, "/base:control", 0.0);
      Grids.Set_Max_Hold_Of (Grid, "/base", 0.000_2);
      --  Before they run, anybody; never nested, and nothing runs inside.
      Grids.Use_State (Grid, Nested);
      Check (Nested.Refused, "a guarded state inside another is refused");
      --  What On_State raises leaves Use_State and poisons the state (D-168): refused until
      --  Recover_State, which sees it as it was left.
      begin
         Grids.Use_State (Grid, Bad);
         Check (False, "the exception of the work was lost");
      exception
         when Error : Program_Error =>
            Check (Ada.Exceptions.Exception_Message (Error) = "on purpose", "the same exception");
      end;
      begin
         Grids.Use_State (Grid, L);
         Check (False, "a poisoned state was reached");
      exception
         when Crom.Poisoned_Error => null;
      end;
      Grids.Recover_State (Grid, L);
      Check (L.First = 7, "recovered as it was left");
      Grids.Use_State (Grid, L);
      Check (L.First = 7, "reached again once recovered");
      --  Whole again before the run: the reader checks that it stays so.
      declare
         Clean : Paint;
      begin
         Grids.Use_State (Grid, Clean);
      end;
      Torn := 0;
      Grid_Refused := 0;
      Crom.Activities.Run (Base, Reports);
      Check (Torn = 0, "a reader saw the state half written");
      Check (Grid_Refused >= 3, "an activity not declared is refused");
      Grids.Use_State (Grid, L);
      Check (L.Whole and then L.First = 30, "the last cycle of map painted it");
      Stats := Grids.Statistics (Grid);
      Check (Stats.Uses > 30 and then Stats.Max_Hold > 0.0, "it measured");
      Check (Stats.Hold_Overruns > 30, "every hold longer than the most declared is counted");
      --  A name the core does not take.
      declare
         Wrong : Grids.Guarded;
      begin
         Grids.Create (Wrong, "no spaces", (others => 0));
         Check (False, "a bad name was taken");
      exception
         when Crom.Argument_Error => null;
      end;
   end A_Guarded_State_Is_Shared_By_The_Activities_Declared_Only;

   procedure T30 is new Test (A_Guarded_State_Is_Shared_By_The_Activities_Declared_Only);

   --  Another component seen with its cycles, a topic watched, and asked without waiting
   --  (D-123).
   Pilot_Stop : Boolean := False with Atomic;

   procedure Pilot_Step (C : in out Crom.Cycle) is
   begin
      if Pilot_Stop then
         Crom.Stop (C);
      end if;
   end Pilot_Step;

   procedure Run_Pilot is new Crom.Run_Alone (Pilot_Step);

   procedure Other_Components_Are_Seen_And_Asked is
      use type Crom.Lifecycle_State;
      use type Crom.Modes.Failure;
      Dir    : constant String := New_Domain;
      Pilot  : Crom.Component;
      Me     : Crom.Component;
      Seen   : Crom.Manage.Component_View;
      Watch  : Crom.Manage.Topic_Watch;
      View   : Crom.Manage.Topic_View;
      M      : Crom.Manage.Manager;
      Asked  : Crom.Manage.Asked;
      Answer : Crom.Manage.Asked_Outcome;
   begin
      Create (Pilot, Dir, "pilot");
      Create (Me, Dir, "manager");
      Pilot_Stop := False;
      declare
         task Runner;
         task body Runner is
            Report : Crom.Run_Report;
         begin
            Run_Pilot (Pilot, Every (0.02), Report);
         end Runner;
      begin
         for Attempt in 1 .. 500 loop
            begin
               Seen := Crom.Manage.Observe (Me, "/pilot");
               exit when Seen.Managed and then Seen.State = Crom.Active;
            exception
               when Crom.Argument_Error => null;
            end;
            delay 0.02;
         end loop;
         Check (To_String (Seen.Node) = "/pilot" and then Seen.State = Crom.Active, "the pilot is seen active");
         Check (Natural (Seen.Cycles.Length) = 1 and then Seen.Cycles.First_Element.Period = 0.02, "its cycle");
         Check (not Seen.Stuck, "not stuck");
         begin
            Seen := Crom.Manage.Observe (Me, "/nobody");
            Check (False, "a component that is not there was seen");
         exception
            when Crom.Argument_Error => null;
         end;
         --  A topic nobody writes: nothing, and no rate.
         Watch.Create (Me, "/silence");
         View := Watch.Look;
         Check (View.Writers = 0 and then not View.Has_Hz, "an empty topic, first look");
         View := Watch.Look;
         Check (View.Writers = 0 and then not View.Has_Hz and then not View.Has_Age, "an empty topic");
         --  Asked without waiting.
         M.Create (Me, Timeout => 3.0);
         M.Transition ("/pilot", Crom.Deactivate, Asked);
         Answer := Asked.Wait (5.0);
         Check (Answer.Ended and then Answer.Done, "deactivated");
         Check (Crom.Manage.Observe (Me, "/pilot").State = Crom.Inactive, "seen inactive");
         M.Transition ("/pilot", Crom.Deactivate, Asked);
         Answer := Asked.Wait (5.0);
         Check (Answer.Ended and then not Answer.Done and then Answer.How = Crom.Modes.Failed, "not twice");
         M.Transition ("/pilot", Crom.Activate, Asked);
         Answer := Asked.Wait (5.0);
         Check (Answer.Done, "active again");
         Pilot_Stop := True;
      end;
   end Other_Components_Are_Seen_And_Asked;

   procedure T31 is new Test (Other_Components_Are_Seen_And_Asked);
   procedure T32 is new Test (Activities_Of_The_Process);
   procedure T33 is new Test (Services_Say_What_They_Cannot_Do);
   procedure T33b is new Test (Servers_Wait_For_Requests);
   procedure T34 is new Test (Parameters_Keep_Their_Type_And_Limits);
   procedure T35 is new Test (Actions_Say_What_They_Cannot_Do);
   procedure T36 is new Test (The_Answers_Of_Crom);
   procedure T37 is new Test (Generic_Ports_Carry_Bytes);
   procedure T38 is new Test (Installed_Types_And_Definitions);
   procedure T39 is new Test (The_Clock_From_Outside);

   procedure T23 is new Test (Activities_Sequences_Shared_Values_And_Mailboxes);
   procedure T24 is new Test (Outputs_Belong_To_Their_Activity_And_Exceptions_Leave_Run);
   procedure T25 is new Test (Shared_Values_And_Mailboxes_Say_What_Does_Not_Fit);

   --  The modes of the system from a program, without a daemon: what the domain has is
   --  read; what is asked waits for one; a mode there is not is said by its request.
   procedure The_Modes_From_A_Program is
      Dir   : constant String := New_Domain;
      C     : Crom.Component;
      M     : Crom.Modes.Modes;
      R     : Crom.Modes.Request;
      Wrong : Crom.Modes.Request;
      Table : Ada.Text_IO.File_Type;
      Said  : Crom.Modes.Status;
      Has   : Boolean;
   begin
      Ada.Environment_Variables.Set ("CROM_AUTOSTART", "0");
      Create (C, Dir, "manager");
      Crom.Modes.Create (M, C);
      begin
         declare
            N : constant Crom.Modes.Text_Vectors.Vector := M.Names;
         begin
            Check (False, "names without modes:" & Natural'Image (Natural (N.Length)));
         end;
      exception
         when Crom.Mode_Error => null;
      end;
      Ada.Directories.Create_Path (Dir);
      Ada.Text_IO.Create (Table, Ada.Text_IO.Out_File, Dir & "/.modes");
      Ada.Text_IO.Put (Table, "mode" & ASCII.HT & "nominal" & ASCII.LF & "mode" & ASCII.HT & "safe_stop" & ASCII.LF);
      Ada.Text_IO.Close (Table);
      declare
         N : constant Crom.Modes.Text_Vectors.Vector := M.Names;
      begin
         Check (Natural (N.Length) = 2 and then N (1) = "nominal" and then N (2) = "safe_stop", "the names");
      end;
      M.Get_Status (Said, Has);
      Check (not Has and then M.Current = "", "nothing said yet");
      M.Set ("safe_stop", R);
      delay 0.3;
      --  No daemon takes it: it fails at once, saying so (Aud-9), and waiting says the same.
      begin
         Check (R.Wait (0.2).Ended and False, "an answer without a daemon");
      exception
         when Error : Crom.Mode_Error =>
            Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (Error), "no daemon to take it") > 0,
                   "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      M.Set ("flying", Wrong);
      begin
         --  Waiting raises once the core knows it could not be asked.
         Check (Wrong.Wait (5.0).Ended and False, "a mode there is not is said");
      exception
         when Error : Crom.Mode_Error =>
            Check (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (Error), "no mode 'flying'") > 0,
                   "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      Check (Natural (M.History.Length) = 0, "no history");
      Ada.Environment_Variables.Clear ("CROM_AUTOSTART");
   end The_Modes_From_A_Program;

   procedure T27 is new Test (The_Modes_From_A_Program);
   procedure T28 is new Test (Only_What_Is_Signed_Is_Read);
   procedure T40 is new Test (A_Message_Is_Good_For_What_Its_Writer_Says);

   --  The records given to the C library are laid out as the header says (D-118): what the
   --  binding says of each is the layout kept under the version of the interface, line by line.
   procedure Records_Are_Laid_Out_As_The_Header_Says is
      use Ada.Text_IO;
      Ours : constant String := Crom.ABI_Layout;
      Kept : Unbounded_String;
      File : File_Type;
      --  Whether a line of the kept layout is of a struct this binding has.
      function Ours_Has (Line : String) return Boolean is
         Last : Natural := Line'First;
      begin
         while Last <= Line'Last and then Line (Last) /= ' ' and then Line (Last) /= '.' loop
            Last := Last + 1;
         end loop;
         return Ada.Strings.Fixed.Index (Ours, Line (Line'First .. Last - 1) & " ") > 0;
      end Ours_Has;
   begin
      if Ada.Command_Line.Argument_Count < 1 then
         Check (False, "the layout kept is given as the first argument");
         return;
      end if;
      Open (File, In_File, Ada.Command_Line.Argument (1));
      Skip_Line (File);  --  abi <version>
      while not End_Of_File (File) loop
         declare
            Line : constant String := Get_Line (File);
         begin
            if Line'Length > 0 and then Ours_Has (Line) then
               Append (Kept, Line & ASCII.LF);
            end if;
         end;
      end loop;
      Close (File);
      Check (To_String (Kept) = Ours, "the layout of the records is the header's:" & ASCII.LF & Ours);
      Check (Length (Kept) > 0, "some records are checked");
   end Records_Are_Laid_Out_As_The_Header_Says;

   procedure T29 is new Test (Records_Are_Laid_Out_As_The_Header_Says);

   -------------------------------------------------------------------
   --  Configuring again (D-146, D-147), families (D-150) and views asked in a step (D-151).

   type Component_Access is access all Crom.Component;

   --  Whether the message of Error has What in it.
   function Says (Error : Ada.Exceptions.Exception_Occurrence; What : String) return Boolean is
     (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (Error), What) > 0);

   procedure The_Whole_Configuration_Is_Read_And_Frozen is
      use Crom.Parameters;
      Node   : Crom.Component;
      Closed : Crom.Component;
      Speed, Count, Flag, Name, Raw, Flags, Numbers, Gains, Words, Empty, Late : Param;
      Listed : String_Lists.Vector;
      Values : Value_Maps.Map;
   begin
      Create (Node, New_Domain, "configured");
      Check (Param_Names (Node).Is_Empty and then Param_Values (Node).Is_Empty, "nothing declared yet");
      Create (Speed, Node, "speed", 1.0);
      Create (Count, Node, "count", Interfaces.Integer_64'First);
      Create (Flag, Node, "flag", True);
      Create (Name, Node, "name", "héroe");
      Create (Raw, Node, "raw", Byte_Array'(0, 255));
      Create (Flags, Node, "flags", Boolean_Array'(False, True));
      Create (Numbers, Node, "numbers", Integer_Array'(1, -2, 3));
      Create (Gains, Node, "gains", Float_Array'(0.5, -1.25));
      Listed.Append ("a");
      Listed.Append ("");
      Create (Words, Node, "words", Listed);
      Create (Empty, Node, "empty", Integer_Array'(1 .. 0 => 0));
      declare
         Names : constant String_Lists.Vector := Param_Names (Node);
      begin
         Check (Natural (Names.Length) = 10 and then Names.Contains ("speed") and then Names.Contains ("empty"),
                "every name");
         Check ((for all K in 2 .. Names.Last_Index => Names (K - 1) < Names (K)), "in order");
      end;
      Set (Speed, 1.5);
      Values := Param_Values (Node);
      Check (Natural (Values.Length) = 10, "every value");
      Check (Values ("speed") = (Float_Param, 0, 1.5), "its value now, not its default");
      Check (not Updated (Speed), "reading them all takes nothing from a handle");
      Check (Values ("count") = (Integer_Param, 0, Interfaces.Integer_64'First), "an integer at its limit");
      Check (Values ("flag") = (Boolean_Param, 0, True), "a boolean");
      Check (Values ("name").As_String = "héroe", "a text");
      Check (Values ("raw").As_Bytes = Byte_Array'(0, 255), "bytes");
      Check (Values ("flags").As_Booleans = Boolean_Array'(False, True), "booleans");
      Check (Values ("numbers").As_Integers = Integer_Array'(1, -2, 3), "integers");
      Check (Values ("gains").As_Floats = Float_Array'(0.5, -1.25), "floats");
      Check (String_Lists."=" (Values ("words").As_Strings, Listed), "texts, an empty one among them");
      Check (Values ("empty").Of_Type = Integers_Param and then Values ("empty").Count = 0, "an empty list");
      --  Frozen: read, declared, never changed; and it says why.
      Freeze_Parameters (Node, "it is signed");
      begin
         Set (Speed, 0.5);
         Check (False, "a frozen parameter changed");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "speed") and then Says (Error, "it is signed"),
                   "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      Check (Get_Float (Speed) = 1.5, "still read, as it was");
      Create (Late, Node, "late", 7.0);
      Check (Param_Values (Node) ("late") = (Float_Param, 0, 7.0), "declared while frozen");
      begin
         Set (Late, 8.0);
         Check (False, "one declared while frozen changed");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Freeze_Parameters (Node, "cut" & ASCII.NUL & "here");
         Check (False, "a reason with a NUL");
      exception
         when Crom.Argument_Error => null;
      end;
      Unfreeze_Parameters (Node);
      Unfreeze_Parameters (Node);
      Set (Speed, 0.5);
      Check (Get_Float (Speed) = 0.5, "it changes again");
      --  A component never created has none.
      begin
         Check (Param_Names (Closed).Is_Empty and False, "names of nobody");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Check (Param_Values (Closed).Is_Empty and False, "values of nobody");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Freeze_Parameters (Closed, "nobody");
         Check (False, "nobody was frozen");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Unfreeze_Parameters (Closed);
         Check (False, "nobody was unfrozen");
      exception
         when Crom.Argument_Error => null;
      end;
   end The_Whole_Configuration_Is_Read_And_Frozen;

   procedure T41 is new Test (The_Whole_Configuration_Is_Read_And_Frozen);

   --  A rate that is part of the configuration.
   type Given_Rate is new Crom.Activities.Rate_Source with record
      Hz    : Long_Float := 0.0;
      Asked : Natural := 0;
      Fail  : Boolean := False;
   end record;
   overriding function Hertz (R : in out Given_Rate) return Long_Float;
   overriding function Hertz (R : in out Given_Rate) return Long_Float is
   begin
      R.Asked := R.Asked + 1;
      if R.Fail then
         raise Program_Error with "no rate on purpose";
      end if;
      return R.Hz;
   end Hertz;

   type Given_Rate_Access is access all Given_Rate;

   --  Down, another rate and up again, as a program that configures itself does.
   type Configure_Again is new Crom.Quiet_Work with record
      Node : Component_Access;
      Rate : Given_Rate_Access;
      Done : Natural := 0;
   end record;
   overriding procedure Do_Work (W : in out Configure_Again);
   overriding procedure Do_Work (W : in out Configure_Again) is
   begin
      Check (Crom.Make_Transition (W.Node.all, Crom.Deactivate), "down in the work");
      Check (Crom.Make_Transition (W.Node.all, Crom.Cleanup), "cleaned up in the work");
      W.Rate.Hz := 100.0;
      Check (Crom.Make_Transition (W.Node.all, Crom.Configure), "configured in the work");
      Check (Crom.Make_Transition (W.Node.all, Crom.Activate), "up in the work");
      W.Done := W.Done + 1;
   end Do_Work;

   type Quiet_Work_Access is access all Crom.Quiet_Work'Class;

   --  Leaves its works in cycle Ask_At, and stops in cycle Last.
   type Asks_For_Quiet is new Crom.Activities.Step_Handler with record
      Node          : Component_Access;
      First, Second : Quiet_Work_Access;
      Ask_At        : Interfaces.Unsigned_64 := 3;
      Last          : Interfaces.Unsigned_64 := 0;
      Refused       : Natural := 0;
   end record;
   overriding procedure On_Step (H : in out Asks_For_Quiet; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Asks_For_Quiet; C : in out Crom.Cycle) is
   begin
      if Crom.Number (C) = H.Ask_At then
         begin
            --  By hand it is refused while cycles exist: only the work may.
            Check (Crom.Make_Transition (H.Node.all, Crom.Deactivate) and False, "a transition in a step");
         exception
            when others => H.Refused := H.Refused + 1;
         end;
         Crom.When_Quiet (H.Node.all, H.First);
         if H.Second /= null then
            Crom.When_Quiet (H.Node.all, H.Second);
         end if;
      end if;
      if Crom.Number (C) = H.Last then
         Crom.Stop (C);
      end if;
   end On_Step;

   type Fails_In_Quiet is new Crom.Quiet_Work with null record;
   overriding procedure Do_Work (W : in out Fails_In_Quiet);
   overriding procedure Do_Work (W : in out Fails_In_Quiet) is
      pragma Unreferenced (W);
   begin
      raise Constraint_Error with "the device is gone";
   end Do_Work;

   type Counts_In_Quiet is new Crom.Quiet_Work with record
      Done : Natural := 0;
   end record;
   overriding procedure Do_Work (W : in out Counts_In_Quiet);
   overriding procedure Do_Work (W : in out Counts_In_Quiet) is
   begin
      W.Done := W.Done + 1;
   end Do_Work;

   procedure A_Program_Configures_Itself_Again_In_One_Run is
      use type Crom.Lifecycle_State;
      Dir     : constant String := New_Domain;
      System  : aliased Crom.Component;
      Planner : Crom.Component;
      Nobody  : Crom.Component;
      Rate    : aliased Given_Rate := (Crom.Activities.Rate_Source with Hz => 20.0, others => <>);
      Work    : aliased Configure_Again;
      Asker   : aliased Asks_For_Quiet;
      Plan    : aliased Counts;
      Rt      : aliased Crom.Activities.Sequence;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 3);
   begin
      Create (System, Dir, "system");
      Create (Planner, Dir, "planner");
      Crom.Follow (Planner, System);
      Work.Node := System'Unchecked_Access;
      Work.Rate := Rate'Unchecked_Access;
      Asker.Node := System'Unchecked_Access;
      Asker.First := Work'Unchecked_Access;
      Asker.Ask_At := 100;
      Asker.Last := 200;
      Rt.Create ("rt", Every (0.002));
      Rt.Add (System, None, Asker'Access, Cycle_Name => "rt");
      Rt.Add (Planner, None, Plan'Access, Hz_From => Rate'Access);
      Crom.Activities.Run (System, (1 => Rt'Unchecked_Access), Reports);
      Check (Work.Done = 1 and then Asker.Refused = 1, "done once, and only there");
      Check (Crom.State (System) = Crom.Active, "active again");
      Check (Reports (1).Reason = Crom.By_Step and then Reports (1).Steps >= 199, "one run, not two");
      --  200 ms at 20 Hz and 200 ms at 100 Hz, asked once each time it was active.
      Check (Rate.Asked = 2, "asked" & Natural'Image (Rate.Asked) & " times");
      Check (Plan.Steps in 16 .. 29, "at its new rate:" & Natural'Image (Plan.Steps));
      begin
         Crom.When_Quiet (Nobody, Work'Access);
         Check (False, "work for a component never created");
      exception
         when Crom.Argument_Error => null;
      end;
   end A_Program_Configures_Itself_Again_In_One_Run;

   procedure T42 is new Test (A_Program_Configures_Itself_Again_In_One_Run);

   type Goes_Down_And_Up is new Crom.Quiet_Work with record
      Node : Component_Access;
      Done : Boolean := False;
   end record;
   overriding procedure Do_Work (W : in out Goes_Down_And_Up);
   overriding procedure Do_Work (W : in out Goes_Down_And_Up) is
   begin
      W.Done :=
        Crom.Make_Transition (W.Node.all, Crom.Deactivate) and then Crom.Make_Transition (W.Node.all, Crom.Activate);
   end Do_Work;

   procedure Work_That_Fails_Ends_The_Run is
      Node    : aliased Crom.Component;
      Bad     : aliased Fails_In_Quiet;
      After   : aliased Counts_In_Quiet;
      Asker   : aliased Asks_For_Quiet;
      Again   : aliased Asks_For_Quiet;
      Rt      : aliased Crom.Activities.Sequence;
      Next    : aliased Crom.Activities.Sequence;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (Node, New_Domain, "node");
      Asker.Node := Node'Unchecked_Access;
      Asker.First := Bad'Unchecked_Access;
      Asker.Second := After'Unchecked_Access;
      Rt.Create ("rt", Every (0.002, 2000));
      Rt.Add (Node, None, Asker'Access, Cycle_Name => "rt");
      begin
         Crom.Activities.Run (Node, (1 => Rt'Unchecked_Access), Reports);
         Check (False, "the exception of the work was lost");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "its work between cycles failed: CONSTRAINT_ERROR: the device is gone"),
                   "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      Check (After.Done = 0, "what was left is not done");
      --  Nor by the run after it, where the same work may be asked twice.
      Again.Node := Node'Unchecked_Access;
      Again.First := After'Unchecked_Access;
      Again.Second := After'Unchecked_Access;
      Again.Last := 50;
      Next.Create ("next", Every (0.002));
      Next.Add (Node, None, Again'Access, Cycle_Name => "next");
      Crom.Activities.Run (Node, (1 => Next'Unchecked_Access), Reports);
      Check (After.Done = 2, "done twice, asked twice:" & Natural'Image (After.Done));
      --  The main cycles of a component of its own, with no activity: the same.
      declare
         Lone : aliased Crom.Component;
         Down : aliased Goes_Down_And_Up;
         procedure Step (C : in out Crom.Cycle);
         procedure Step (C : in out Crom.Cycle) is
         begin
            if Crom.Number (C) = 2 then
               Crom.When_Quiet (Lone, Down'Unchecked_Access);
            elsif Down.Done then
               Crom.Stop (C);
            end if;
         end Step;
         procedure Run is new Crom.Run_Alone (Step);
         Report : Crom.Run_Report;
      begin
         Create (Lone, New_Domain, "lone");
         Down.Node := Lone'Unchecked_Access;
         Run (Lone, Every (0.002, 2000), Report);
         Check (Down.Done and then Report.Reason = Crom.By_Step, "Crom.Run goes on after its work");
      end;
   end Work_That_Fails_Ends_The_Run;

   procedure T43 is new Test (Work_That_Fails_Ends_The_Run);

   --  Make_Transition inside When_Quiet runs the component's own code during the run: a
   --  deactivate's brake is never skipped because a run drives the component.
   procedure Transitions_In_Quiet_Run_The_Code_Of_The_Component is
      use type Crom.Lifecycle_State;
      Node    : aliased Crom.Component;
      Said    : aliased Recorder;
      Down    : aliased Goes_Down_And_Up;
      Asker   : aliased Asks_For_Quiet;
      Rt      : aliased Crom.Activities.Sequence;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (Node, New_Domain, "braking");
      Crom.Set_On_Transition (Node, Said'Access);
      Down.Node := Node'Unchecked_Access;
      Asker.Node := Node'Unchecked_Access;
      Asker.First := Down'Unchecked_Access;
      Asker.Second := null;
      Asker.Last := 20;
      Rt.Create ("rt", Every (0.002, 2000));
      Rt.Add (Node, None, Asker'Access, Cycle_Name => "rt");
      Crom.Activities.Run (Node, (1 => Rt'Unchecked_Access), Reports);
      Check (Down.Done, "the transitions by hand were made");
      Check (Ada.Strings.Unbounded.Index (Said.Said, "DEACTIVATE ACTIVATE ") > 0,
             "its code ran for them: " & To_String (Said.Said));
      Check (Crom.State (Node) = Crom.Active, "left active");
   end Transitions_In_Quiet_Run_The_Code_Of_The_Component;

   procedure T80 is new Test (Transitions_In_Quiet_Run_The_Code_Of_The_Component);

   --  D-180: In_Quiet does the work in the task of the run, as code of the transitions of the
   --  component, active and inactive, and waits for it; at once before and after the run.
   Quiet_Stop  : Boolean := False with Atomic;
   Quiet_Steps : Natural := 0 with Atomic;

   procedure Quiet_Step (C : in out Crom.Cycle) is
   begin
      Quiet_Steps := Quiet_Steps + 1;
      if Quiet_Stop then
         Crom.Stop (C);
      end if;
   end Quiet_Step;

   procedure Run_Quiet is new Crom.Run_Alone (Quiet_Step);

   type Notes_Where is new Crom.Quiet_Work with record
      Node     : Component_Access;
      Where    : Ada.Task_Identification.Task_Id;
      State    : Crom.Lifecycle_State := Crom.Unconfigured;
      Raise_It : Boolean := False;
   end record;
   overriding procedure Do_Work (W : in out Notes_Where);
   overriding procedure Do_Work (W : in out Notes_Where) is
   begin
      W.Where := Ada.Task_Identification.Current_Task;
      W.State := Crom.State (W.Node.all);
      if W.Raise_It then
         raise Constraint_Error with "not now";
      end if;
   end Do_Work;

   procedure Work_Waited_For_In_Quiet is
      use type Ada.Task_Identification.Task_Id;
      use type Crom.Lifecycle_State;
      Dir   : constant String := New_Domain;
      Here  : constant Ada.Task_Identification.Task_Id := Ada.Task_Identification.Current_Task;
      Node  : aliased Crom.Component;
      Me    : Crom.Component;
      Where : Notes_Where;
      Down  : Goes_Down_And_Up;
      M     : Crom.Manage.Manager;
      Asked : Crom.Manage.Asked;
   begin
      Create (Node, Dir, "quiet");
      Create (Me, Dir, "manager");
      Where.Node := Node'Unchecked_Access;
      Down.Node := Node'Unchecked_Access;
      Crom.In_Quiet (Node, Where, 1.0);
      Check (Where.Where = Here, "at once before the run");
      Quiet_Stop := False;
      Quiet_Steps := 0;
      declare
         task Runner;
         task body Runner is
            Report : Crom.Run_Report;
         begin
            Run_Quiet (Node, Every (0.002), Report);
         end Runner;
      begin
         for Attempt in 1 .. 5000 loop
            exit when Quiet_Steps > 5;
            delay 0.002;
         end loop;
         Check (Quiet_Steps > 5, "it runs");
         Crom.In_Quiet (Node, Where, 10.0);
         Check (Where.Where /= Here and then Where.State = Crom.Active, "in the run, active");
         M.Create (Me, Timeout => 3.0);
         M.Transition ("/quiet", Crom.Deactivate, Asked);
         Check (Asked.Wait (5.0).Done, "deactivated");
         Crom.In_Quiet (Node, Where, 10.0);
         Check (Where.State = Crom.Inactive, "in the run, inactive");
         Where.Raise_It := True;
         begin
            Crom.In_Quiet (Node, Where, 10.0);
            Check (False, "what the work raised was lost");
         exception
            when Error : Constraint_Error =>
               Check (Ada.Exceptions.Exception_Message (Error) = "not now", "raised as it was raised");
         end;
         Where.Raise_It := False;
         M.Transition ("/quiet", Crom.Activate, Asked);
         Check (Asked.Wait (5.0).Done, "active again");
         --  Transitions inside the work.
         Crom.In_Quiet (Node, Down, 10.0);
         Check (Down.Done, "down and up inside");
         Quiet_Stop := True;
      end;
      Crom.In_Quiet (Node, Where, 1.0);
      Check (Where.Where = Here, "at once after the run");
      begin
         Crom.In_Quiet (Node, Where, 0.0);
         Check (False, "a timeout of zero was taken");
      exception
         when Crom.Argument_Error => null;
      end;
   end Work_Waited_For_In_Quiet;

   procedure T43b is new Test (Work_Waited_For_In_Quiet);

   --  D-182: the cycles due during work in quiet are withheld, never held: no contract broke.
   Withheld_Stop  : Boolean := False with Atomic;
   Withheld_Steps : Natural := 0 with Atomic;

   type Counts_Steps is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Counts_Steps; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Counts_Steps; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
   begin
      Withheld_Steps := Withheld_Steps + 1;
      if Withheld_Stop then
         Crom.Stop (C);
      end if;
   end On_Step;

   --  Long enough for several cycles of the activities to be due meanwhile.
   type Waits_A_Bit is new Crom.Quiet_Work with null record;
   overriding procedure Do_Work (W : in out Waits_A_Bit);
   overriding procedure Do_Work (W : in out Waits_A_Bit) is
      pragma Unreferenced (W);
   begin
      delay 0.005;
   end Do_Work;

   procedure Reads_In_Quiet_Withhold_Cycles is
      Node    : aliased Crom.Component;
      A, B    : aliased Crom.Activities.Activity;
      Steps   : aliased Counts_Steps;
      None    : Crom.Activities.Port_Set;
      Work    : Waits_A_Bit;
      Reports : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (Node, New_Domain, "withheld");
      --  Two activities: whichever does not drive the life cycle has cycles due during the work.
      A.Create (Node, "a", Every (0.001), None, Steps'Access);
      B.Create (Node, "b", Every (0.001), None, Steps'Access);
      Withheld_Stop := False;
      Withheld_Steps := 0;
      declare
         task Runner;
         task body Runner is
         begin
            Crom.Activities.Run (Node, Reports);
         end Runner;
      begin
         for Attempt in 1 .. 5000 loop
            exit when Withheld_Steps > 5;
            delay 0.002;
         end loop;
         Check (Withheld_Steps > 5, "it runs");
         for Read in 1 .. 3 loop
            Crom.In_Quiet (Node, Work, 10.0);
         end loop;
         Withheld_Stop := True;
      end;
      Check (Reports (1).Held = 0 and then Reports (2).Held = 0, "no contract broke");
      Check (Reports (1).Withheld + Reports (2).Withheld > 0, "the cycles due during the work were withheld");
   end Reads_In_Quiet_Withhold_Cycles;

   procedure T43c is new Test (Reads_In_Quiet_Withhold_Cycles);

   type Trigger_Pointer is access all Crom.Activities.Trigger;

   --  Raises its trigger in every cycle.
   type Rings is new Crom.Activities.Step_Handler with record
      News : Trigger_Pointer;
   end record;
   overriding procedure On_Step (H : in out Rings; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Rings; C : in out Crom.Cycle) is
      pragma Unreferenced (C);
   begin
      H.News.Raise_It;
   end On_Step;

   --  A sequence of 100 cycles of 2 ms: "a" raises in each, "b" listens at its own rate.
   procedure Listen
     (Own     : Long_Float;
      At_Most : Duration;
      Most    : access Given_Rate;
      Steps   : out Natural)
   is
      Dir    : constant String := New_Domain;
      A, B   : Crom.Component;
      News   : aliased Crom.Activities.Trigger;
      Ring   : aliased Rings;
      Heard  : aliased Counts;
      Rate   : aliased Given_Rate := (Crom.Activities.Rate_Source with Hz => Own, others => <>);
      Q      : Crom.Activities.Sequence;
      None   : Crom.Activities.Port_Set;
      Whole  : Crom.Run_Report;
      Stages : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (A, Dir, "a");
      Create (B, Dir, "b");
      Q.Create ("news", Every (0.002, 100));
      News.Create (Q, "news");
      Ring.News := News'Unchecked_Access;
      Q.Add (A, None, Ring'Access, Raises => (1 => News'Unchecked_Access));
      Q.Add
        (B, None, Heard'Access, Hz_From => Rate'Access, On => (1 => News'Unchecked_Access), At_Most => At_Most,
         At_Most_From => Most);
      Q.Run (Whole, Stages);
      Steps := Heard.Steps;
   end Listen;

   procedure Rates_Are_Asked_And_Triggers_Raised is
      Node  : Crom.Component;
      Steps : Natural;
      Most  : aliased Given_Rate := (Crom.Activities.Rate_Source with Hz => 50.0, others => <>);

      --  A component of a sequence of 2 ms that goes at Rate: what it raises leaves here.
      procedure Go (Rate : in out Given_Rate; Heard : in out Counts; Period : Duration := 0.0) is
         Q      : Crom.Activities.Sequence;
         None   : Crom.Activities.Port_Set;
         Whole  : Crom.Run_Report;
         Stages : Crom.Activities.Report_List (1 .. 1);
      begin
         Q.Create ("asked", Every (0.002, 20));
         Q.Add (Node, None, Heard'Unchecked_Access, Period => Period, Hz_From => Rate'Unchecked_Access);
         Q.Run (Whole, Stages);
      end Go;
   begin
      Create (Node, New_Domain, "node");
      declare
         Same  : aliased Given_Rate := (Crom.Activities.Rate_Source with Hz => 500.0, others => <>);
         Heard : aliased Counts;
      begin
         Go (Same, Heard);
         Check (Heard.Steps = 20 and then Same.Asked = 1, "the rate of its sequence: every cycle");
      end;
      --  Rates that cannot be: the run ends with why, and no step is made.
      for Wrong of Crom.Parameters.Float_Array'(0.0, -1.0, 1000.0) loop
         declare
            Rate  : aliased Given_Rate := (Crom.Activities.Rate_Source with Hz => Wrong, others => <>);
            Heard : aliased Counts;
         begin
            Go (Rate, Heard);
            Check (False, "a rate that cannot be:" & Long_Float'Image (Wrong));
         exception
            when Error : Crom.Argument_Error =>
               Check (Says (Error, "is not a rate for a stage") or else Says (Error, "more often than its sequence"),
                      "why: " & Ada.Exceptions.Exception_Message (Error));
               Check (Heard.Steps = 0, "no step at a rate that cannot be");
         end;
      end loop;
      --  What the rate raises leaves Run as it was raised.
      declare
         Rate  : aliased Given_Rate := (Crom.Activities.Rate_Source with Fail => True, others => <>);
         Heard : aliased Counts;
      begin
         Go (Rate, Heard);
         Check (False, "the exception of a rate was lost");
      exception
         when Error : Program_Error =>
            Check (Says (Error, "no rate on purpose") and then Heard.Steps = 0, "the same exception");
      end;
      declare
         Rate  : aliased Given_Rate := (Crom.Activities.Rate_Source with Hz => 100.0, others => <>);
         Heard : aliased Counts;
      begin
         Go (Rate, Heard, Period => 0.01);
         Check (False, "a rate given twice");
      exception
         when Crom.Argument_Error => null;
      end;
      --  Raised in every cycle, its own clock never comes: always, then at most every 20 ms.
      Listen (0.01, 0.0, null, Steps);
      Check (Steps = 100, "in every cycle it is raised:" & Natural'Image (Steps));
      Listen (0.01, 0.02, null, Steps);
      Check (Steps in 9 .. 11, "at most every 20 ms:" & Natural'Image (Steps));
      Listen (0.01, 0.0, Most'Access, Steps);
      Check (Steps in 9 .. 11 and then Most.Asked = 1, "at most 50 Hz, asked:" & Natural'Image (Steps));
      Most.Hz := 1000.0;
      begin
         Listen (0.01, 0.0, Most'Access, Steps);
         Check (False, "more often than its sequence");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "at_most is more often than its sequence"),
                   "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      Most.Fail := True;
      begin
         Listen (0.01, 0.0, Most'Access, Steps);
         Check (False, "the exception of at_most was lost");
      exception
         when Program_Error => null;
      end;
   end Rates_Are_Asked_And_Triggers_Raised;

   procedure T44 is new Test (Rates_Are_Asked_And_Triggers_Raised);

   procedure Triggers_That_Cannot_Work_Are_Refused is
      Node   : Crom.Component;
      News   : aliased Crom.Activities.Trigger;
      Never  : aliased Crom.Activities.Trigger;
      Lost   : Crom.Activities.Trigger;
      Ring   : aliased Rings;
      Heard  : aliased Counts;
      Q      : Crom.Activities.Sequence;
      None   : Crom.Activities.Port_Set;
      Whole  : Crom.Run_Report;
      Stages : Crom.Activities.Report_List (1 .. 1);
   begin
      Create (Node, New_Domain, "node");
      begin
         News.Create (Q, "news");
         Check (False, "a trigger of a sequence never created");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Lost.Raise_It;
         Check (False, "a trigger never created was raised");
      exception
         when Crom.Argument_Error => null;
      end;
      Q.Create ("q", Every (0.002, 5));
      News.Create (Q, "news");
      begin
         News.Raise_It;
         Check (False, "raised outside a step");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "only in the step"), "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
      for Wrong of Crom.Activities.Trigger_List'(null, Never'Unchecked_Access) loop
         begin
            Q.Add (Node, None, Heard'Access, Raises => (1 => Wrong));
            Check (False, "a trigger that is not one, to raise");
         exception
            when Crom.Argument_Error => null;
         end;
         begin
            Q.Add (Node, None, Heard'Access, On => (1 => Wrong));
            Check (False, "a trigger that is not one, to listen to");
         exception
            when Crom.Argument_Error => null;
         end;
      end loop;
      Check (Q.Length = 0, "nothing was added");
      --  One raised and heard by nobody.
      Ring.News := News'Unchecked_Access;
      Q.Add (Node, None, Ring'Access, Raises => (1 => News'Unchecked_Access));
      begin
         Q.Run (Whole, Stages);
         Check (False, "a trigger nobody listens to");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "news"), "why: " & Ada.Exceptions.Exception_Message (Error));
      end;
   end Triggers_That_Cannot_Work_Are_Refused;

   procedure T45 is new Test (Triggers_That_Cannot_Work_Are_Refused);

   --  D-156: publishes in the cycles of the sequence in its list.
   type Publishes is new Crom.Activities.Step_Handler with record
      Out_Port : access Strings.Output;
      Count    : Natural := 0;
   end record;
   overriding procedure On_Step (H : in out Publishes; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Publishes; C : in out Crom.Cycle) is
      pragma Unreferenced (C);
   begin
      H.Count := H.Count + 1;
      if H.Count in 3 | 7 then
         Strings.Set (H.Out_Port.all, Text ("news"));
      end if;
   end On_Step;

   --  Counts its runs for data, and what it is told of them.
   type Hears is new Crom.Activities.Step_Handler with record
      Data      : access Crom.Activities.Trigger;
      In_Port   : access Strings.Input;
      Fired     : Natural := 0;
      Told_Well : Boolean := True;
   end record;
   overriding procedure On_Step (H : in out Hears; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Hears; C : in out Crom.Cycle) is
      pragma Unreferenced (C);
   begin
      if H.Data.Fired then
         H.Fired := H.Fired + 1;
         H.Told_Well := H.Told_Well and then H.Data.Has_New (1) and then H.Data.Has_New ("/news")
           and then not H.Data.Has_New (2) and then not H.Data.Has_New ("/nowhere");
      end if;
   end On_Step;

   procedure Runs_On_Data is
      Dir      : constant String := New_Domain;
      A, B     : Crom.Component;
      Data     : aliased Crom.Activities.Trigger;
      Out_Port : aliased Strings.Output;
      In_Port  : aliased Strings.Input;
      Writer   : aliased Publishes;
      Listener : aliased Hears;
      Q        : Crom.Activities.Sequence;
      Own_A    : Crom.Activities.Port_Set;
      Own_B    : Crom.Activities.Port_Set;
      Whole    : Crom.Run_Report;
      Stages   : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (A, Dir, "a");
      Create (B, Dir, "b");
      Strings.Connect (Out_Port, A, "/news");
      Strings.Connect (In_Port, B, "/news");
      Q.Create ("on_data", Every (0.02, 10));
      Data.Create (Q, "data", (To_Unbounded_String ("/news"), To_Unbounded_String ("/other")));
      begin
         Data.Raise_It;
         Check (False, "a trigger by data is raised by the core only");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (not Data.Fired and then not Data.Has_New (1), "nothing before it runs");
      Writer.Out_Port := Out_Port'Unchecked_Access;
      Listener.Data := Data'Unchecked_Access;
      Listener.In_Port := In_Port'Unchecked_Access;
      Crom.Activities.Own (Own_A, Out_Port);
      Crom.Activities.Own (Own_B, In_Port);
      Q.Add (A, Own_A, Writer'Access);
      Q.Add (B, Own_B, Listener'Access, Period => 3600.0, On => (1 => Data'Unchecked_Access), At_Most => 0.001);
      Q.Run (Whole, Stages);
      --  What the writer published in a cycle woke a cycle for the listener at once.
      Check (Listener.Fired = 2, "runs for data:" & Natural'Image (Listener.Fired));
      Check (Listener.Told_Well, "told which topic brought data");
      Check (Writer.Count = 10, "the clock kept its cycles:" & Natural'Image (Writer.Count));
   end Runs_On_Data;

   procedure T45b is new Test (Runs_On_Data);

   --  D-162: the same on an input the listener does not own, through a trigger on inputs.
   procedure Runs_On_Data_Of_Inputs is
      Dir      : constant String := New_Domain;
      A, B     : Crom.Component;
      Data     : aliased Crom.Activities.Trigger;
      Out_Port : aliased Strings.Output;
      In_Port  : aliased Strings.Input;
      Watched  : Crom.Input_Set;
      Writer   : aliased Publishes;
      Listener : aliased Hears;
      Q        : Crom.Activities.Sequence;
      Own_A    : Crom.Activities.Port_Set;
      None     : Crom.Activities.Port_Set;
      Whole    : Crom.Run_Report;
      Stages   : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (A, Dir, "a");
      Create (B, Dir, "b");
      Strings.Connect (Out_Port, A, "/news");
      Strings.Connect (In_Port, B, "/news");
      Q.Create ("on_inputs", Every (0.02, 10));
      Crom.Watch (Watched, In_Port);
      Data.Create (Q, "data", Watched);
      Writer.Out_Port := Out_Port'Unchecked_Access;
      Listener.Data := Data'Unchecked_Access;
      Listener.In_Port := In_Port'Unchecked_Access;
      Crom.Activities.Own (Own_A, Out_Port);
      Q.Add (A, Own_A, Writer'Access);
      Q.Add (B, None, Listener'Access, Period => 3600.0, On => (1 => Data'Unchecked_Access), At_Most => 0.001);
      Q.Run (Whole, Stages);
      Check (Listener.Fired = 2, "runs for data:" & Natural'Image (Listener.Fired));
      Check (Listener.Told_Well, "told which input brought data, by place and by its topic");
      --  Watch: none, then the input again; refused for a trigger by names.
      declare
         Empty  : Crom.Input_Set;
         Names  : Crom.Activities.Trigger;
         Other  : Crom.Activities.Sequence;
      begin
         Data.Watch (Empty);
         Data.Watch (Watched);
         Other.Create ("names", Every (0.02, 1));
         Names.Create (Other, "names", (1 => To_Unbounded_String ("/n")));
         Names.Watch (Watched);
         Check (False, "a trigger by names watches no inputs");
      exception
         when Crom.Argument_Error => null;
      end;
   end Runs_On_Data_Of_Inputs;

   procedure T45c is new Test (Runs_On_Data_Of_Inputs);

   type Count_List is array (1 .. 4) of Interfaces.Unsigned_64;

   --  What each of four cycles of 20 ms sees; the second takes 65 ms.
   type Sees_Counts is new Crom.Activities.Step_Handler with record
      Late, Lost : Count_List := (others => 99);
   end record;
   overriding procedure On_Step (H : in out Sees_Counts; C : in out Crom.Cycle);

   procedure See (H : in out Sees_Counts; C : Crom.Cycle) is
      N : constant Positive := Positive (Crom.Number (C));
   begin
      if N <= 4 then
         H.Late (N) := Crom.Deadline_Misses (C);
         H.Lost (N) := Crom.Skipped (C);
      end if;
      if N = 2 then
         delay 0.065;
      end if;
   end See;
   overriding procedure On_Step (H : in out Sees_Counts; C : in out Crom.Cycle) is
   begin
      See (H, C);
   end On_Step;

   procedure A_Step_Sees_What_Was_Counted_So_Far is
      Node   : Crom.Component;
      Seen   : aliased Sees_Counts;
      Alone  : Sees_Counts;
      Q      : Crom.Activities.Sequence;
      None   : Crom.Activities.Port_Set;
      Whole  : Crom.Run_Report;
      Stages : Crom.Activities.Report_List (1 .. 1);

      procedure Step (C : in out Crom.Cycle);
      procedure Step (C : in out Crom.Cycle) is
      begin
         See (Alone, C);
      end Step;
      procedure Run is new Crom.Run_Alone (Step);

      --  Numbers go on over the skipped cycles or not: what counts is before and after.
      procedure Look (H : Sees_Counts; R : Crom.Run_Report; What : String) is
      begin
         Check (H.Late (1) = 0 and then H.Late (2) = 0 and then H.Lost (2) = 0, What & ": nothing before");
         Check (H.Late (3) = 1 and then H.Late (4) = 1, What & ": one late cycle");
         Check (H.Lost (3) >= 2 and then H.Lost (4) >= H.Lost (3) and then R.Skipped >= H.Lost (4),
                What & ": those skipped" & Interfaces.Unsigned_64'Image (H.Lost (3)));
      end Look;
   begin
      Create (Node, New_Domain, "node");
      Q.Create ("counted", Every (0.02, 4));
      Q.Add (Node, None, Seen'Access);
      Q.Run (Whole, Stages);
      Look (Seen, Whole, "a sequence");
      Run (Node, Every (0.02, 4), Whole);
      Look (Alone, Whole, "Crom.Run");
   end A_Step_Sees_What_Was_Counted_So_Far;

   procedure T46 is new Test (A_Step_Sees_What_Was_Counted_So_Far);

   type Name_List is array (Positive range <>) of Unbounded_String;

   Family, One_Of_Them : Grids.Guarded;

   --  Uses one of the family, made while it runs.
   type Makes_A_Member is new Crom.Activities.Step_Handler with record
      Seen : Interfaces.Unsigned_64 := 0;
   end record;
   overriding procedure On_Step (H : in out Makes_A_Member; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Makes_A_Member; C : in out Crom.Cycle) is
      L : Look;
   begin
      if Crom.Number (C) = 2 then
         Grids.Create (One_Of_Them, "nav_state_pose", (others => 5));
         Grids.Use_State (One_Of_Them, L);
         H.Seen := L.First;
      end if;
      Grids.Use_State (Family, L);
   end On_Step;

   procedure A_Family_Of_Guarded_States_Is_Declared is
      Base    : Crom.Component;
      Nav     : aliased Crom.Activities.Activity;
      Maker   : aliased Makes_A_Member;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 1);
      L       : Look;
   begin
      Create (Base, New_Domain, "base");
      Nav.Create (Base, "nav", Every (0.002, 5), None, Maker'Access);
      --  A name with a last * stands for every state whose name starts the same (D-150).
      Grids.Create (Family, "nav_state*", (others => 3), (1 => Nav'Unchecked_Access));
      Grids.Set_Max_Hold (Family, 0.001);
      Grids.Use_State (Family, L);
      Check (L.First = 3, "it is a state as any other");
      Crom.Activities.Run (Base, Reports);
      Check (Maker.Seen = 5, "one of the family, made while it runs");
      Check (Grids.Statistics (Family).Uses = 6, "used in every step");
      for Wrong of Name_List'(To_Unbounded_String ("*"), To_Unbounded_String ("nav*state"),
                              To_Unbounded_String ("nav**"))
      loop
         declare
            Bad : Grids.Guarded;
         begin
            Grids.Create (Bad, To_String (Wrong), (others => 0));
            Check (False, "taken as a family: " & To_String (Wrong));
         exception
            when Crom.Argument_Error => null;
         end;
      end loop;
   end A_Family_Of_Guarded_States_Is_Declared;

   procedure T47 is new Test (A_Family_Of_Guarded_States_Is_Declared);

   procedure A_View_Of_The_System_Is_Asked_In_A_Step is
      use type Crom.Modes.Failure;
      Watcher : Crom.Component;
      M       : Crom.Manage.Manager;
      Nobody  : Crom.Manage.Manager;
      View    : Crom.Manage.Asked;
      Asked   : Crom.Manage.Asked;
      Answer  : Crom.Manage.Asked_Outcome;
      Asked_In, Told_In : Interfaces.Unsigned_64 := 0;

      procedure Step (C : in out Crom.Cycle);
      procedure Step (C : in out Crom.Cycle) is
      begin
         if Asked_In = 0 then
            M.System_View ("ps", View);
            Asked_In := Crom.Number (C);
         else
            Answer := View.Get_Outcome;
            if Answer.Ended then
               Told_In := Crom.Number (C);
               Crom.Stop (C);
            end if;
         end if;
      end Step;
      procedure Run is new Crom.Run_Alone (Step);
      Report : Crom.Run_Report;

      function Has (Text : Unbounded_String; What : String) return Boolean is (Index (Text, What) > 0);
   begin
      Create (Watcher, New_Domain, "watcher");
      M.Create (Watcher, Timeout => 3.0);
      Run (Watcher, Every (0.005, 2000), Report);
      Check (Told_In > Asked_In and then Answer.Done, "looked at in a later step");
      Check (Has (Answer.Told, "/watcher") and then Length (Answer.Why) = 0, "told: " & To_String (Answer.Told));
      --  The same again, and with an argument.
      Check (View.Get_Outcome.Told = Answer.Told, "it stays told");
      M.System_View ("lifecycle get", Asked, "/nobody");
      Answer := Asked.Wait (5.0);
      Check (Answer.Ended and then not Answer.Done and then Answer.How /= Crom.Modes.None, "not done");
      Check (Has (Answer.Why, "/nobody") and then Length (Answer.Told) = 0, "why: " & To_String (Answer.Why));
      --  What is not a view is refused at once, and the request before is kept.
      begin
         M.System_View ("nothing", Asked);
         Check (False, "a view there is not");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         M.System_View ("topic info", Asked);
         Check (False, "a view without its argument");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         M.System_View ("ps", Asked, "cut" & ASCII.NUL & "here");
         Check (False, "an argument with a NUL");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (Asked.Get_Outcome.Why = Answer.Why, "the request before");
      begin
         Nobody.System_View ("ps", Asked);
         Check (False, "a manager never created");
      exception
         when Crom.Argument_Error => null;
      end;
      --  A transition has nothing to tell.
      M.Transition ("/nobody", Crom.Activate, Asked);
      Answer := Asked.Wait (5.0);
      Check (not Answer.Done and then Length (Answer.Told) = 0, "nothing told by a transition");
   end A_View_Of_The_System_Is_Asked_In_A_Step;


   --  D-161: activities woken by data and by triggers of their component, in the calling
   --  task, and runs of several components.
   type Counts_Runs is new Crom.Activities.Step_Handler with record
      Runs    : Natural := 0;
      Stop_At : Natural := 0;
      Here    : Natural := 0;
      Main    : Ada.Task_Identification.Task_Id := Ada.Task_Identification.Null_Task_Id;
      Raises  : Crom.Activities.Trigger_Access := null;
   end record;

   overriding procedure On_Step (H : in out Counts_Runs; C : in out Crom.Cycle);

   overriding procedure On_Step (H : in out Counts_Runs; C : in out Crom.Cycle) is
      use type Ada.Task_Identification.Task_Id;
      use type Crom.Activities.Trigger_Access;
   begin
      H.Runs := H.Runs + 1;
      if Ada.Task_Identification.Current_Task = H.Main then
         H.Here := H.Here + 1;
      end if;
      if H.Raises /= null and then H.Runs mod 2 = 0 then
         H.Raises.Raise_It;
      end if;
      if H.Stop_At > 0 and then H.Runs >= H.Stop_At then
         Crom.Stop (C);
      end if;
   end On_Step;

   task type Late_Writer is
      entry Start (Node : Component_Access; After : Duration);
   end Late_Writer;

   procedure An_Activity_Runs_On_New_Data_Without_A_Clock is
      Dir      : constant String := New_Domain;
      Listener : Crom.Component;
      Writer   : aliased Crom.Component;
      News     : Strings.Input;
      Listen   : aliased Crom.Activities.Activity;
      Heard    : aliased Counts_Runs;
      Ports    : Crom.Activities.Port_Set;
      Reports  : Crom.Activities.Report_List (1 .. 1);
      Started  : Ada.Calendar.Time;
   begin
      Create (Listener, Dir, "listener");
      Create (Writer, Dir, "writer");
      Strings.Connect (News, Listener, "/news161");
      Crom.Activities.Own (Ports, News);
      Heard.Stop_At := 1;
      Listen.Create (Listener, "listen", Crom.On_New_Data, Ports, Heard'Access);
      Started := Ada.Calendar.Clock;
      declare
         Later : Late_Writer;
      begin
         Later.Start (Writer'Unchecked_Access, 0.2);
         Crom.Activities.Run (Listener, Reports);
      end;
      Check (Heard.Runs = 1 and then Reports (1).Steps = 1, "once, for the data");
      Check (Ada.Calendar.Clock - Started >= 0.15, "not before the data came");
   end An_Activity_Runs_On_New_Data_Without_A_Clock;

   task body Late_Writer is
      Node  : Component_Access;
      Wait  : Duration;
      Out_1 : Strings.Output;
      Seq   : Interfaces.Unsigned_64;
   begin
      accept Start (Node : Component_Access; After : Duration) do
         Late_Writer.Node := Node;
         Wait := After;
      end Start;
      Strings.Connect (Out_1, Node.all, "/news161");
      delay Wait;
      Strings.Set (Out_1, Text ("news"), Seq);
   end Late_Writer;

   procedure Activities_Of_A_Component_Share_Its_Triggers is
      Robot    : Crom.Component;
      Other    : Crom.Component;
      Ready    : aliased Crom.Activities.Trigger;
      Theirs   : aliased Crom.Activities.Trigger;
      Plan     : aliased Crom.Activities.Activity;
      Follow   : aliased Crom.Activities.Activity;
      Planning : aliased Counts_Runs;
      Follower : aliased Counts_Runs;
      None     : Crom.Activities.Port_Set;
      Reports  : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (Robot, New_Domain, "robot");
      Ready.Create (Robot, "path_ready");
      Planning.Raises := Ready'Unchecked_Access;
      Planning.Stop_At := 10;
      Plan.Create (Robot, "plan", Every (0.005), None, Planning'Access, Raises => (1 => Ready'Unchecked_Access));
      Follow.Create (Robot, "follow", Crom.On_Trigger, None, Follower'Access, On => (1 => Ready'Unchecked_Access));
      Crom.Activities.Run (Robot, Reports);
      Check (Planning.Runs = 10, "ten plans");
      Check (Follower.Runs in 4 .. 5, "once for each raise:" & Natural'Image (Follower.Runs));
      Check (Reports (2).Steps = Interfaces.Unsigned_64 (Follower.Runs), "its report");
      --  A trigger of another component is not one of its own: refused when it runs.
      Create (Other, New_Domain, "other");
      Theirs.Create (Other, "theirs");
      Follow.Create (Robot, "foreign", Crom.On_Trigger, None, Follower'Access, On => (1 => Theirs'Unchecked_Access));
      begin
         Crom.Activities.Run (Robot, Reports);
         Check (False, "a trigger of another component was taken");
      exception
         when Crom.Argument_Error => null;
      end;
      begin
         Ready.Create (Robot, "no spaces");
         Check (False, "a bad name was taken");
      exception
         when Crom.Argument_Error => null;
      end;
   end Activities_Of_A_Component_Share_Its_Triggers;

   procedure An_Activity_Runs_In_The_Calling_Task_When_It_Says_So is
      Viewer  : Crom.Component;
      Twice   : Crom.Component;
      Draw    : aliased Crom.Activities.Activity;
      Record_It : aliased Crom.Activities.Activity;
      One, Two  : aliased Crom.Activities.Activity;
      Drawing : aliased Counts_Runs;
      Writing : aliased Counts_Runs;
      None    : Crom.Activities.Port_Set;
      Here    : Crom.Schedule := Every (0.002);
      Reports : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (Viewer, New_Domain, "viewer");
      Here.In_Calling_Thread := True;
      Drawing.Main := Ada.Task_Identification.Current_Task;
      Writing.Main := Ada.Task_Identification.Current_Task;
      Drawing.Stop_At := 5;
      Draw.Create (Viewer, "draw", Here, None, Drawing'Access);
      Record_It.Create (Viewer, "record", Every (0.002), None, Writing'Access);
      Crom.Activities.Run (Viewer, Reports);
      Check (Drawing.Runs = 5 and then Drawing.Here = 5, "every step of draw in this task");
      Check (Writing.Runs > 0 and then Writing.Here = 0, "record in a task of CROM");
      --  One at most asks for it.
      Create (Twice, New_Domain, "twice");
      One.Create (Twice, "one", Here, None, Drawing'Access);
      Two.Create (Twice, "two", Here, None, Drawing'Access);
      begin
         Crom.Activities.Run (Twice, Reports);
         Check (False, "two activities in the calling task");
      exception
         when Crom.Argument_Error => null;
      end;
   end An_Activity_Runs_In_The_Calling_Task_When_It_Says_So;

   procedure Several_Components_Run_Each_From_Its_State is
      use type Crom.Lifecycle_State;
      Dir     : constant String := New_Domain;
      Camera  : aliased Crom.Component;
      Driver  : aliased Crom.Component;
      Grab    : aliased Crom.Activities.Activity;
      Drive   : aliased Crom.Activities.Activity;
      Grabbed : aliased Counts_Runs;
      Driven  : aliased Counts_Runs;
      Seen    : aliased Recorder;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 2);
   begin
      Create (Camera, Dir, "camera");
      Create (Driver, Dir, "driver");
      Crom.Start_In (Camera, Crom.Unconfigured);
      Crom.Set_On_Transition (Driver, Seen'Access);
      Grab.Create (Camera, "grab", Every (0.002), None, Grabbed'Access);
      Driven.Stop_At := 10;
      Drive.Create (Driver, "drive", Every (0.002), None, Driven'Access);
      Crom.Activities.Run
        (Crom.Activities.Component_List'(Camera'Unchecked_Access, Driver'Unchecked_Access),
         Crom.Activities.No_Sequences, Reports);
      Check (Driven.Runs = 10 and then Grabbed.Runs = 0, "the camera waited, unconfigured");
      Check (Crom.State (Camera) = Crom.Unconfigured, "and stays so");
      Check (To_String (Seen.Said) = "CONFIGURE ACTIVATE ", "the driver's code: " & To_String (Seen.Said));
      Check (Reports (1).Steps = 0 and then Reports (2).Steps = 10, "the reports, in order");
   end Several_Components_Run_Each_From_Its_State;


   --  D-161: an activity woken by the requests of its server.
   Answered : Natural := 0 with Atomic;
   --  Steps of Answers_Three, whatever they served.
   Answer_Steps : Natural := 0 with Atomic;

   function Count_And_Add (R : Example_Interfaces.AddTwoInts_Request.Message)
     return Example_Interfaces.AddTwoInts_Response.Message is
   begin
      Answered := Answered + 1;
      return (sum => R.a + R.b);
   end Count_And_Add;

   procedure Answer_Counting is new Adders.Answer_All (Count_And_Add);

   type Answers is new Crom.Activities.Step_Handler with record
      Server : access Adders.Server;
      Runs   : Natural := 0;
   end record;

   overriding procedure On_Step (H : in out Answers; C : in out Crom.Cycle);

   overriding procedure On_Step (H : in out Answers; C : in out Crom.Cycle) is
   begin
      H.Runs := H.Runs + 1;
      Answer_Counting (H.Server.all);
      if Answered >= 3 then
         Crom.Stop (C);
      end if;
   end On_Step;

   task type Asker is
      entry Start (Node : Component_Access);
      entry Done (Sums : out Natural);
   end Asker;

   task body Asker is
      Asking : Component_Access;
      Client : Adders.Client;
      Total  : Natural := 0;
   begin
      accept Start (Node : Component_Access) do
         Asking := Node;
      end Start;
      Adders.Connect (Client, Asking.all, "/asked161");
      for N in 1 .. 3 loop
         Total := Total + Natural (Adders.Ask (Client, (a => Interfaces.Integer_64 (N), b => 1)).sum);
      end loop;
      accept Done (Sums : out Natural) do
         Sums := Total;
      end Done;
   end Asker;

   procedure An_Activity_Answers_Requests_As_They_Come is
      Dir     : constant String := New_Domain;
      Node    : Crom.Component;
      Asking  : aliased Crom.Component;
      Server  : aliased Adders.Server;
      Answer  : aliased Crom.Activities.Activity;
      Code    : aliased Answers;
      Ports   : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 1);
      Sums    : Natural;
   begin
      Create (Node, Dir, "server");
      Create (Asking, Dir, "asker");
      Adders.Serve (Server, Node, "/asked161");
      Crom.Activities.Own (Ports, Server);
      Code.Server := Server'Unchecked_Access;
      Answered := 0;
      Answer.Create (Node, "answer", Crom.On_Request, Ports, Code'Access);
      declare
         Client : Asker;
      begin
         Client.Start (Asking'Unchecked_Access);
         Crom.Activities.Run (Node, Reports);
         Client.Done (Sums);
      end;
      Check (Sums = 9, "the answers: 2 + 3 + 4");
      Check (Answered = 3 and then Code.Runs in 1 .. 3, "woken by the requests only");
   end An_Activity_Answers_Requests_As_They_Come;


   --  D-161: the run of one step starts where its component says, with its code.
   procedure A_Run_Of_One_Step_Follows_Its_Component is
      Node   : Crom.Component;
      Said   : aliased Recorder;
      Report : Crom.Run_Report;
      Ran    : Natural := 0;

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Ran := Ran + 1;
      end Step;

      procedure Run is new Crom.Run_Alone (Step);
   begin
      Create (Node, New_Domain, "node");
      Crom.Set_On_Transition (Node, Said'Access);
      Run (Node, Every (0.001, 3), Report);
      Check (Ran = 3 and then Report.Steps = 3, "three steps");
      Check (To_String (Said.Said) = "CONFIGURE ACTIVATE ", "its code: " & To_String (Said.Said));
      --  Started finalized, it is over before it starts.
      Said.Said := Null_Unbounded_String;
      Crom.Start_In (Node, Crom.Finalized);
      Run (Node, Every (0.001, 3), Report);
      Check (Ran = 3 and then Report.Reason = Crom.By_Finalized, "over before it starts");
      --  Its code raises: the error processing (recovered), and the exception leaves Run.
      declare
         Lost  : aliased No_Map;
         Other : Crom.Component;
      begin
         Create (Other, New_Domain, "lost_alone");
         Crom.Set_On_Transition (Other, Lost'Access);
         begin
            Run (Other, Every (0.001, 3), Report);
            Check (False, "the exception of a transition was lost");
         exception
            when Error : Constraint_Error =>
               Check (Ada.Exceptions.Exception_Message (Error) = "no map", "the same exception");
         end;
         Check (Crom."=" (Crom.State (Other), Crom.Unconfigured), "recovered by its error processing");
      end;
   end A_Run_Of_One_Step_Follows_Its_Component;

   procedure T48 is new Test (A_View_Of_The_System_Is_Asked_In_A_Step);

   --  Whether Node offers the services of a ROS 2 managed node, by the records of Dir.
   function Offers_Lifecycle (Dir, Node : String) return Boolean is
      use Ada.Directories;
      Endpoints : constant String := Dir & "/endpoints";
      Search    : Search_Type;
      Item      : Directory_Entry_Type;
      Found     : Boolean := False;
   begin
      if not Exists (Endpoints) then
         return False;
      end if;
      Start_Search (Search, Endpoints, "*", (Ordinary_File => True, others => False));
      while not Found and then More_Entries (Search) loop
         Get_Next_Entry (Search, Item);
         declare
            File : Ada.Text_IO.File_Type;
         begin
            Ada.Text_IO.Open (File, Ada.Text_IO.In_File, Full_Name (Item));
            while not Found and then not Ada.Text_IO.End_Of_File (File) loop
               Found := Ada.Strings.Fixed.Index (Ada.Text_IO.Get_Line (File), Node & "/get_state") > 0;
            end loop;
            Ada.Text_IO.Close (File);
         exception
            when others => null;
         end;
      end loop;
      End_Search (Search);
      return Found;
   end Offers_Lifecycle;

   --  The services of a managed node as the schedule says (D-157).
   procedure The_Schedule_Says_Whether_The_Lifecycle_Services_Are_Offered is
      Dir    : constant String := New_Domain;
      Node   : Crom.Component;
      Plain  : Crom.Component;
      Seen   : Boolean := False;
      Report : Crom.Run_Report;

      procedure Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Seen := Seen or else Offers_Lifecycle (Dir, "/offered");
      end Step;

      procedure Plain_Step (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Seen := Seen or else Offers_Lifecycle (Dir, "/plain");
      end Plain_Step;

      procedure Run is new Crom.Run_Alone (Step);
      procedure Run_Plain is new Crom.Run_Alone (Plain_Step);
      Asked : Crom.Schedule := Every (0.002, 20);
   begin
      Create (Node, Dir, "offered");
      Create (Plain, Dir, "plain");
      Asked.Lifecycle_Services := Crom.Services_Offered;
      Run (Node, Asked, Report);
      Check (Seen, "offered when asked");
      Seen := False;
      Run_Plain (Plain, Every (0.002, 20), Report);
      Check (not Seen, "a plain run offers none");
   end The_Schedule_Says_Whether_The_Lifecycle_Services_Are_Offered;

   procedure T49 is new Test (The_Schedule_Says_Whether_The_Lifecycle_Services_Are_Offered);
   procedure T50 is new Test (An_Activity_Runs_On_New_Data_Without_A_Clock);
   procedure T51 is new Test (Activities_Of_A_Component_Share_Its_Triggers);
   procedure T52 is new Test (An_Activity_Runs_In_The_Calling_Task_When_It_Says_So);
   procedure T53 is new Test (Several_Components_Run_Each_From_Its_State);
   procedure T54 is new Test (An_Activity_Answers_Requests_As_They_Come);
   procedure T55 is new Test (A_Run_Of_One_Step_Follows_Its_Component);

   ------------------------------------------------------------------
   --  D-163: what the binding did by itself is the core's, and what was missing.

   --  A writer of requests too short to be read.
   procedure Encode_Short (M : Example_Interfaces.AddTwoInts_Request.Message; W : in out Crom.CDR.Writer) is
      pragma Unreferenced (M);
   begin
      Crom.CDR.Put (W, Interfaces.Unsigned_8'(1));
   end Encode_Short;

   package Short_Adders is new Crom.Services
     ("example_interfaces/srv/AddTwoInts",
      Example_Interfaces.AddTwoInts_Request.Message, Encode_Short,
      Example_Interfaces.AddTwoInts_Request.Decode,
      Example_Interfaces.AddTwoInts_Response.Message, Example_Interfaces.AddTwoInts_Response.Encode,
      Example_Interfaces.AddTwoInts_Response.Decode);

   Refused_Here : exception;

   function Careful_Add (R : Example_Interfaces.AddTwoInts_Request.Message)
     return Example_Interfaces.AddTwoInts_Response.Message is
   begin
      if R.a < 0 then
         raise Refused_Here with "a negative number";
      end if;
      return (sum => R.a + R.b);
   end Careful_Add;

   --  The next answer, waited for at most 5 s.
   procedure Next_Answer
     (Client    : in out Adders.Client;
      Answer    : out Example_Interfaces.AddTwoInts_Response.Message;
      Seq       : out Interfaces.Unsigned_64;
      Available : out Boolean)
   is
      Started : constant Ada.Calendar.Time := Ada.Calendar.Clock;
   begin
      loop
         Adders.Take (Client, Answer, Seq, Available);
         exit when Available or else Ada.Calendar.Clock - Started > 5.0;
         Available := Adders.Wait (Client, 0.05);
      end loop;
   end Next_Answer;

   procedure Servers_Answer_What_They_Can is
      procedure Answer_All is new Adders.Answer_All (Careful_Add);
      Node      : Crom.Component;
      Server    : Adders.Server;
      Client    : Adders.Client;
      Short     : Short_Adders.Client;
      Answer    : Example_Interfaces.AddTwoInts_Response.Message;
      Failing, Good, Late, Got : Interfaces.Unsigned_64 := 0;
      Available : Boolean;
      Started   : Ada.Calendar.Time;
   begin
      Create (Node, New_Domain, "careful");
      Adders.Serve (Server, Node, "/careful");
      Adders.Connect (Client, Node, "/careful");
      Short_Adders.Connect (Short, Node, "/careful");
      Started := Ada.Calendar.Clock;
      while not Adders.Ready (Client) and then Ada.Calendar.Clock - Started < 5.0 loop
         delay 0.01;
      end loop;
      Check (not Adders.Wait (Client, 0.0), "no answer to wait for: zero does not wait");
      --  Code that fails gets no answer; the others do, and the exception comes at the end.
      Adders.Call (Client, (a => -1, b => 0), Failing);
      Adders.Call (Client, (a => 2, b => 3), Good);
      Check (Good = Failing + 1, "requests are numbered in order");
      Check (Adders.Wait (Server, 5.0), "asked");
      delay 0.05;
      begin
         Answer_All (Server);
         Check (False, "a failure of the code was kept quiet");
      exception
         when Refused_Here => null;
      end;
      Next_Answer (Client, Answer, Got, Available);
      Check (Available and then Got = Good and then Answer.sum = 5, "the good one answered, by its number");
      Adders.Take (Client, Answer, Got, Available);
      Check (not Available, "the failed one never answered");
      --  A request that cannot be read is not answered either; the one after it is.
      Short_Adders.Call (Short, (a => 1, b => 1));
      delay 0.05;
      Adders.Call (Client, (a => 4, b => 5), Late);
      Check (Adders.Wait (Server, 5.0), "asked again");
      delay 0.05;
      begin
         Answer_All (Server);
         Check (False, "an unreadable request was kept quiet");
      exception
         when Refused_Here => Check (False, "the wrong failure");
         when others => null;
      end;
      Next_Answer (Client, Answer, Got, Available);
      Check (Available and then Got = Late and then Answer.sum = 9, "answered after the unreadable one");
      --  A call that waits: nobody answers in time, and the answer comes later by Take.
      Adders.Call_Wait (Client, (a => 1, b => 1), 0.05, Answer, Available);
      Check (not Available, "no answer in time");
      Answer_All (Server);
      Next_Answer (Client, Answer, Got, Available);
      Check (Available and then Answer.sum = 2 and then Got = Late + 1, "the late answer, taken");
      --  Answered by a task while the call waits.
      declare
         task Helper;
         task body Helper is
         begin
            for I in 1 .. 100 loop
               if Adders.Wait (Server, 0.05) then
                  Answer_All (Server);
                  exit;
               end if;
            end loop;
         exception
            when others => null;
         end Helper;
      begin
         Adders.Call_Wait (Client, (a => 20, b => 22), 5.0, Answer, Available);
         Check (Available and then Answer.sum = 42, "answered while it waited");
      end;
      begin
         Adders.Call_Wait (Client, (a => 1, b => 1), -1.0, Answer, Available);
         Check (False, "a negative wait");
      exception
         when Crom.Argument_Error => null;
      end;
      Adders.Close (Client);
      begin
         Check (Adders.Wait (Client, 0.0) and False, "a closed client waited");
      exception
         when Crom.Argument_Error => null;
      end;
   end Servers_Answer_What_They_Can;

   --  Goals sent from clients of their own, oldest first.
   type Goal_Clients is array (1 .. 4) of Fibonaccis.Client;

   Looked_At : Natural := 0;

   function Wanted (G : Example_Interfaces.Fibonacci_Goal.Message) return Boolean is
      use type Interfaces.Integer_32;
   begin
      Looked_At := Looked_At + 1;
      if G.order < 0 then
         raise Refused_Here with "a negative order";
      end if;
      return G.order > 0;
   end Wanted;

   procedure Single_Goal_Servers_Take_The_First_Wanted is
      use type Interfaces.Integer_32;
      procedure Decide_All is new Fibonaccis.Decide_All (Wanted);
      Node      : Crom.Component;
      Server    : Fibonaccis.Server;
      Clients   : Goal_Clients;
      Orders    : constant array (Goal_Clients'Range) of Interfaces.Integer_32 := (-1, 0, 5, 7);
      G         : Example_Interfaces.Fibonacci_Goal.Message;
      R         : Example_Interfaces.Fibonacci_Result.Message;
      Status    : Fibonaccis.Goal_Status;
      Available : Boolean;
      Started   : Boolean;
      Begun     : Ada.Calendar.Time;
   begin
      Create (Node, New_Domain, "deciding");
      Fibonaccis.Serve (Server, Node, "/fib");
      Fibonaccis.Set_When_Busy (Server, Fibonaccis.Queue);
      for K in Clients'Range loop
         Fibonaccis.Connect (Clients (K), Node, "/fib");
         Begun := Ada.Calendar.Clock;
         while not Fibonaccis.Ready (Clients (K)) and then Ada.Calendar.Clock - Begun < 5.0 loop
            Fibonaccis.Poll (Server);
            delay 0.01;
         end loop;
         Fibonaccis.Send (Clients (K), (order => Orders (K)));
         delay 0.05;
      end loop;
      Fibonaccis.Poll (Server);
      delay 0.1;
      Looked_At := 0;
      begin
         Decide_All (Server);
         Check (False, "a failure of Wanted was kept quiet");
      exception
         when Refused_Here => null;
      end;
      Check (Looked_At = 3, "it stopped at the first taken:" & Natural'Image (Looked_At));
      Fibonaccis.Current (Server, G, Available, Started);
      Check (Available and then Started and then Interfaces."=" (G.order, 5), "the first wanted is pursued");
      Fibonaccis.Finish (Server, Fibonaccis.Succeeded, R);
      --  Without a filter the next is taken unread.
      Check (Fibonaccis.Accept_Next (Server), "the next taken");
      Fibonaccis.Current (Server, G, Available, Started);
      Check (Available and then Interfaces."=" (G.order, 7), "the one left");
      Fibonaccis.Finish (Server, Fibonaccis.Aborted, R);
      Check (not Fibonaccis.Accept_Next (Server), "nothing more");
      --  The refused ones are told so.
      for K in 1 .. 2 loop
         Begun := Ada.Calendar.Clock;
         loop
            begin
               Fibonaccis.Outcome (Clients (K), Status, R, Available);
            exception
               when Crom.Unanswered_Error => Available := True;
            end;
            exit when Available or else Ada.Calendar.Clock - Begun > 5.0;
            Fibonaccis.Poll (Server);
            delay 0.01;
         end loop;
         Check (Available and then not Fibonaccis.Busy (Clients (K)), "refused:" & Integer'Image (K));
      end loop;
   end Single_Goal_Servers_Take_The_First_Wanted;

   procedure Goals_Servers_Pursue_Several is
      use type Fibonaccis.Goal_Id;
      use type Fibonaccis.Goal_State;
      use type Fibonaccis.Goal_Status;
      Node      : Crom.Component;
      Server    : Fibonaccis.Goals_Server;
      First     : Fibonaccis.Client;
      Second    : Fibonaccis.Client;
      Id_1, Id_2, Id : Fibonaccis.Goal_Id;
      G         : Example_Interfaces.Fibonacci_Goal.Message;
      R         : Example_Interfaces.Fibonacci_Result.Message;
      F         : Example_Interfaces.Fibonacci_Feedback.Message;
      Status    : Fibonaccis.Goal_Status;
      Available : Boolean;
      Begun     : Ada.Calendar.Time;

      procedure Next_Goal (Id : out Fibonaccis.Goal_Id) is
      begin
         Begun := Ada.Calendar.Clock;
         loop
            Fibonaccis.Take_Goal (Server, Id, G, Available);
            exit when Available or else Ada.Calendar.Clock - Begun > 5.0;
            delay 0.01;
         end loop;
      end Next_Goal;
   begin
      Create (Node, New_Domain, "goals");
      Fibonaccis.Serve (Server, Node, "/goals");
      Fibonaccis.Poll (Server);
      Fibonaccis.Take_Goal (Server, Id, G, Available);
      Check (not Available and then Fibonaccis.Pursued (Server)'Length = 0, "nothing asked, nothing pursued");
      Check (Fibonaccis.Status (Server, (others => 1)) = Fibonaccis.Unknown, "a goal it does not know");
      Fibonaccis.Connect (First, Node, "/goals");
      Fibonaccis.Connect (Second, Node, "/goals");
      Begun := Ada.Calendar.Clock;
      while not (Fibonaccis.Ready (First) and then Fibonaccis.Ready (Second))
        and then Ada.Calendar.Clock - Begun < 5.0
      loop
         Fibonaccis.Poll (Server);
         delay 0.01;
      end loop;
      Fibonaccis.Send (First, (order => 3));
      Next_Goal (Id_1);
      Check (Available and then Interfaces."=" (G.order, 3), "the first goal");
      Fibonaccis.Send (Second, (order => 4));
      Next_Goal (Id_2);
      Check (Available and then Interfaces."=" (G.order, 4) and then Id_1 /= Id_2, "the second, named apart");
      Fibonaccis.Decide (Server, Id_1, True);
      Fibonaccis.Decide (Server, Id_2, True);
      Check (Fibonaccis.Status (Server, Id_1) in Fibonaccis.Accepted | Fibonaccis.Executing, "accepted");
      Check (Fibonaccis.Pursued (Server)'Length = 2, "both pursued");
      --  News of one, and its end.
      F.sequence.Append (1);
      Fibonaccis.Send_Feedback (Server, Id_1, F);
      R.sequence.Append (2);
      Fibonaccis.Finish (Server, Id_1, Fibonaccis.Succeeded, R);
      Begun := Ada.Calendar.Clock;
      loop
         Fibonaccis.Poll (Server);
         Fibonaccis.Outcome (First, Status, R, Available);
         exit when Available or else Ada.Calendar.Clock - Begun > 5.0;
         delay 0.01;
      end loop;
      Check (Available and then Status = Fibonaccis.Succeeded and then Natural (R.sequence.Length) = 1, "it ended");
      --  The other is asked to stop: the server is told, and says how it ended.
      Fibonaccis.Stop (Second);
      Begun := Ada.Calendar.Clock;
      loop
         Fibonaccis.Take_Cancel (Server, Id, Available);
         exit when Available or else Ada.Calendar.Clock - Begun > 5.0;
         delay 0.01;
      end loop;
      Check (Available and then Id = Id_2, "asked to stop");
      Check (Fibonaccis.Status (Server, Id_2) = Fibonaccis.Canceling, "being stopped");
      Fibonaccis.Finish (Server, Id_2, Fibonaccis.Canceled, R);
      Check (Fibonaccis.Pursued (Server)'Length = 0, "none left");
      begin
         Fibonaccis.Finish (Server, Id_2, Fibonaccis.Canceled, R);
         Check (False, "a goal ended twice");
      exception
         when Crom.Argument_Error | Crom.Message_Error => null;
      end;
      Fibonaccis.Close (Server);
      Fibonaccis.Close (Server);
      begin
         Fibonaccis.Poll (Server);
         Check (False, "a closed server looked");
      exception
         when Crom.Argument_Error => null;
      end;
   end Goals_Servers_Pursue_Several;

   type Pose is record
      X, Y : Long_Float := 0.0;
   end record;

   package Poses is new Crom.Values (Pose);
   package Notices is new Crom.Values (Unbounded_String);

   procedure Values_Are_Shared_Without_A_Copy is
      W         : Poses.Shared_Writer;
      R1, R2    : Poses.Shared_Reader;
      P         : Pose;
      Seq       : Interfaces.Unsigned_64;
      Available : Boolean;
      Seen      : Pose := (-1.0, -1.0);
      Sender_1, Sender_2 : Notices.Mailbox_Sender;
      Receiver  : Notices.Mailbox_Receiver;
      Text_Got  : Unbounded_String;
      Count     : Natural;
      Heard     : Unbounded_String;

      procedure Look (V : Pose) is
      begin
         Seen := V;
      end Look;
      procedure Read is new Poses.Read (Look);

      procedure Far (V : in out Pose) is
      begin
         V := (100.0, 200.0);
      end Far;
      procedure Publish_Far is new Poses.Publish_In_Place (Far);

      procedure Hear (V : Unbounded_String) is
      begin
         Append (Heard, V);
      end Hear;
      procedure Drain is new Notices.Drain (Hear);
   begin
      --  The ends outlive what made them: the values go with the last.
      declare
         Target : Poses.Shared;
         Box    : Notices.Mailbox;
         Second : Poses.Shared_Writer;
         Other  : Notices.Mailbox_Receiver;
      begin
         Target.Create ("target");
         Target.Writer (W);
         Target.Reader (R1);
         Target.Reader (R2);
         begin
            Target.Writer (Second);
            Check (False, "a second writer");
         exception
            when Crom.Argument_Error => null;
         end;
         Box.Create ("notices", 2);
         Box.Sender (Sender_1);
         Box.Sender (Sender_2);
         Box.Receiver (Receiver);
         begin
            Box.Receiver (Other);
            Check (False, "a second receiver");
         exception
            when Crom.Argument_Error => null;
         end;
      end;
      Poses.Get (R1, P, Available);
      Check (not Available and then Poses.Seq (R1) = 0, "nothing before the first");
      Poses.Publish (W, (1.0, 2.0), Seq);
      Poses.Get (R1, P, Available);
      Check (Available and then P = (1.0, 2.0) and then Poses.Seq (R1) = Seq, "the latest, by its number");
      Publish_Far (W, Seq);
      Read (R2, Available);
      Check (Available and then Seen = (100.0, 200.0) and then Poses.Seq (R2) = Seq, "filled in place, read in place");
      for I in 1 .. 40 loop
         Poses.Publish (W, (Long_Float (I), 0.0));
      end loop;
      Poses.Get (R1, P, Available);
      Check (Available and then P.X = 40.0, "the last of many");
      --  Notices, in order, each once; a full mailbox refuses.
      Check (Notices.Send (Sender_1, To_Unbounded_String ("a")), "sent");
      Check (Notices.Send (Sender_2, To_Unbounded_String ("b")), "sent by another");
      Check (not Notices.Send (Sender_1, To_Unbounded_String ("c")), "full");
      Notices.Take (Receiver, Text_Got, Available);
      Check (Available and then Text_Got = "a", "the oldest first");
      Check (Notices.Send (Sender_1, To_Unbounded_String ("c")), "room again");
      Drain (Receiver, Count);
      Check (Count = 2 and then Heard = "bc", "the rest, in order: " & To_String (Heard));
      Notices.Take (Receiver, Text_Got, Available);
      Check (not Available, "none left");
   end Values_Are_Shared_Without_A_Copy;

   procedure The_Core_Checks_What_The_Binding_Did is
      type Duration_List is array (Positive range <>) of Duration;
      type Rate_List is array (Positive range <>) of Long_Float;
      Dir       : constant String := New_Domain;
      Never     : Crom.Component;
      Node      : Crom.Component;
      Asker     : Crom.Component;
      Out_1     : Strings.Output;
      In_1      : Strings.Input;
      Rate      : Crom.Rate;
      Speed     : Crom.Parameters.Param;
      M         : Crom.Manage.Manager;
      Asked     : Crom.Manage.Asked;
      Answer    : Crom.Manage.Asked_Outcome;
      Values    : Crom.Parameters.Value_Maps.Map;
      Buffer    : Crom.TF.Buffer;
      S         : Crom.Schedule;
      Begun     : Ada.Calendar.Time;
   begin
      --  Schedules: periods and rates checked by the core.
      Check (Crom.Every (0.25).Period = 0.25, "a period");
      for Bad of Duration_List'(0.0, -1.0, 86_401.0) loop
         begin
            S := Crom.Every (Bad);
            Check (False, "a bad period:" & Duration'Image (S.Period));
         exception
            when Crom.Argument_Error => null;
         end;
      end loop;
      Check (Crom.At_Most_Hz (Crom.On_New_Data, 100.0).At_Most = 0.01, "at most 100 Hz");
      Check (Crom.At_Most_Hz (Crom.On_New_Data, 100.0).On_New_Data, "the rest kept");
      for Bad of Rate_List'(0.0, -1.0, 1.0E12) loop
         begin
            S := Crom.At_Most_Hz (Crom.On_Request, Bad);
            Check (False, "a bad rate:" & Duration'Image (S.At_Most));
         exception
            when Crom.Argument_Error => null;
         end;
      end loop;
      Check (Crom.On_New_Data.Period = 0.0 and then Crom.On_Trigger.Without_Clock, "no clock, no period");
      --  A rate by its period.
      Crom.Start_Every (Rate, 0.004);
      Check (Crom.Period (Rate) = 0.004, "its period");
      Crom.Sleep (Rate);
      begin
         Crom.Start_Every (Rate, 0.0);
         Check (False, "a rate of no period");
      exception
         when Crom.Argument_Error => null;
      end;
      --  The component's name, and how many read an output.
      Create (Node, Dir, "pilot", "/robot");
      Check (Crom.Name (Node) = "pilot" and then Crom.Namespace (Node) = "/robot", "name and namespace");
      Strings.Connect (Out_1, Node, "/speed");
      Check (Strings.Readers (Out_1) = 0, "nobody reads it");
      Strings.Connect (In_1, Node, "/speed");
      Check (Strings.Readers (Out_1) = 1, "one reads it");
      Crom.Set_Max_Age (In_1, Duration'Last);
      --  The window of the speed of the frames.
      Crom.TF.Create (Buffer, Node);
      Crom.TF.Set_Extrapolation_Window (Buffer, Crom.To_Time_Span (Interfaces.Integer_64'(100_000_000)));
      --  Parameters given from another component, served by a loop of its own.
      Crom.Parameters.Create
        (Speed, Node, "max_speed", 1.0, (Has_Range => True, Min => 0.0, Max => 2.0, others => <>));
      Create (Asker, Dir, "asker");
      M.Create (Asker, Timeout => 3.0);
      Values.Insert ("max_speed", (Crom.Parameters.Float_Param, 0, 0.5));
      M.Set_Parameters ("/robot/pilot", Values, Asked);
      Begun := Ada.Calendar.Clock;
      loop
         Crom.Parameters.Serve_Parameters (Node);
         Answer := Asked.Get_Outcome;
         exit when Answer.Ended or else Ada.Calendar.Clock - Begun > 5.0;
         delay 0.01;
      end loop;
      Check (Answer.Done, "given: " & To_String (Answer.Why));
      Check (Crom.Parameters.Get_Float (Speed) = 0.5, "the new value");
      Values.Replace ("max_speed", (Crom.Parameters.Float_Param, 0, 9.0));
      M.Set_Parameters ("/robot/pilot", Values, Asked);
      Begun := Ada.Calendar.Clock;
      loop
         Crom.Parameters.Serve_Parameters (Node);
         Answer := Asked.Get_Outcome;
         exit when Answer.Ended or else Ada.Calendar.Clock - Begun > 5.0;
         delay 0.01;
      end loop;
      Check (Answer.Ended and then not Answer.Done, "out of its limits: refused");
      Check (Crom.Parameters.Get_Float (Speed) = 0.5, "unchanged");
      begin
         M.Set_Parameters ("/robot/pilot", Crom.Parameters.Value_Maps.Empty_Map, Asked);
         Check (False, "nothing to give");
      exception
         when Crom.Argument_Error => null;
      end;
      Check (Crom.Name (Never) = "" and then Crom.Namespace (Never) = "", "one not created has no name");
      begin
         Crom.Parameters.Serve_Parameters (Never);
         Check (False, "a closed component served");
      exception
         when Crom.Argument_Error => null;
      end;
   end The_Core_Checks_What_The_Binding_Did;

   --  D-166: a value is accepted whole, or not at all; the core keeps what the input holds.
   procedure A_Value_Is_Accepted_Whole is
      Node  : Crom.Component;
      Good  : Strings.Output;
      Bad   : Garbled.Output;
      Neg   : Strings.Output;
      In_1  : Strings.Input;
      M     : Std_Msgs.String_Msg.Message;
      Fresh : Boolean;
      First : Interfaces.Unsigned_64;
   begin
      Create (Node, New_Domain, "node");
      Strings.Connect (In_1, Node, "/cmd");
      Strings.Connect (Good, Node, "/cmd", (Valid_For => 0.1, others => <>));
      Garbled.Connect (Bad, Node, "/cmd");
      Strings.Set (Good, Text ("A"));
      Strings.Get (In_1, M, Fresh);
      First := Strings.Info (In_1).Seq;
      Check (Fresh and then M = Text ("A"), "A");
      --  Garbage from a writer without validity: A kept until its own expiry.
      Garbled.Set (Bad, Text ("ignored"));
      begin
         Strings.Get (In_1, M, Fresh);
         Check (False, "garbage was decoded");
      exception
         when Crom.Message_Error => null;
      end;
      M := Text ("");
      Strings.Get (In_1, M, Fresh);
      Check (Fresh and then M = Text ("A"), "A kept");
      Check (Strings.Info (In_1).Seq = First, "with its own information");
      delay 0.16;
      Strings.Get (In_1, M, Fresh);
      Check (not Fresh, "A expires when its writer said");
      --  Expired, then garbage: never back.
      Garbled.Set (Bad, Text ("ignored"));
      begin
         Strings.Get (In_1, M, Fresh);
         Check (False, "garbage was decoded");
      exception
         when Crom.Message_Error => null;
      end;
      Strings.Get (In_1, M, Fresh);
      Check (not Fresh, "a stale value never comes back");
      --  Counted by the core, which keeps the state of the input (D-166).
      Check (Crom.Refused (In_1) = 2, "two refused:" & Interfaces.Unsigned_64'Image (Crom.Refused (In_1)));
      Check (Crom.Invalid_Times (In_1) = 0, "no invalid time");
      declare
         Limit : Duration;
         Has   : Boolean;
      begin
         Crom.Max_Age (In_1, Limit, Has);
         Check (not Has, "no contract yet");
         Crom.Set_Max_Age (In_1, 0.25);
         Crom.Max_Age (In_1, Limit, Has);
         Check (Has and then Limit = 0.25, "the contract the core keeps");
         Crom.Clear_Max_Age (In_1);
         Crom.Max_Age (In_1, Limit, Has);
         Check (not Has, "no contract again");
      end;
      --  TIME-01: a stamp 10 s ahead is invalid time, kept, never fresh, and counted.
      declare
         function System_Call (Command : Interfaces.C.char_array) return Interfaces.C.int
           with Import, Convention => C, External_Name => "system";
         Dir    : constant String := New_Domain;
         Future : Crom.Component;
         Out_F  : Strings.Output;
         In_F   : Strings.Input;
      begin
         Ada.Environment_Variables.Set ("CROM_FAULTS", "1");
         Create (Future, Dir, "future");
         Strings.Connect (Out_F, Future, "/f");
         Strings.Connect (In_F, Future, "/f");
         Check
           (Integer
              (System_Call
                 (Interfaces.C.To_C
                    ("CROM_SHM_DIR=" & Dir & " ROS_DOMAIN_ID=12 crom fault /f stamp +10s > /dev/null"))) = 0,
            "crom fault");
         Strings.Set (Out_F, Text ("future"));
         Strings.Get (In_F, M, Fresh);
         Check (M = Text ("future"), "kept, as a value");
         Check (Crom.Invalid_Times (In_F) = 1, "an invalid time, counted");
         Ada.Environment_Variables.Clear ("CROM_FAULTS");
      end;
      --  A remap: what the old topic gave is forgotten.
      Strings.Remap (In_1, "/empty");
      Check (not Strings.Has_Value (In_1), "nothing after a remap");
      --  I20: the core judges every duration: a negative one is an error, never "none".
      begin
         Strings.Connect (Neg, Node, "/neg", (Valid_For => -1.0, others => <>));
         Check (False, "a negative validity");
      exception
         when Crom.Argument_Error => null;
      end;
   end A_Value_Is_Accepted_Whole;

   --  TF against what tf2 answers: the fixtures of crom (tools/tf2_fixtures.py), given as the
   --  second argument.
   function Fixture_Lines return Unbounded_String is
      use Ada.Text_IO;
      File : File_Type;
      All_Text : Unbounded_String;
   begin
      Open (File, In_File, Ada.Command_Line.Argument (2));
      while not End_Of_File (File) loop
         declare
            Line : constant String := Get_Line (File);
         begin
            if Line'Length > 0 and then Line (Line'First) /= '#' then
               Append (All_Text, Line & ASCII.LF);
            end if;
         end;
      end loop;
      Close (File);
      return All_Text;
   end Fixture_Lines;

   --  The words of a line: its kind, and its words from the second on.
   type Words is array (1 .. 128) of Unbounded_String;

   procedure Split (Line : String; W : out Words; Count : out Natural) is
      Start : Positive := Line'First;
   begin
      Count := 0;
      W := (others => Null_Unbounded_String);
      for I in Line'Range loop
         if Line (I) = ' ' or else I = Line'Last then
            Count := Count + 1;
            W (Count) := To_Unbounded_String (Line (Start .. (if Line (I) = ' ' then I - 1 else I)));
            Start := I + 1;
         end if;
      end loop;
   end Split;

   function Number (W : Unbounded_String) return Long_Float is (Long_Float'Value (To_String (W)));

   function Near (A, B : Long_Float; Tolerance : Long_Float := 1.0E-9) return Boolean is
     (abs (A - B) <= Tolerance * Long_Float'Max (abs B, 1.0));

   function Near (A : Crom.TF.Vector3; X, Y, Z : Long_Float) return Boolean is
     (Near (A.X, X) and then Near (A.Y, Y) and then Near (A.Z, Z));

   --  A rotation is the same as its opposite quaternion.
   function Near (Q : Crom.TF.Quaternion; X, Y, Z, W : Long_Float) return Boolean is
     ((Near (Q.X, X) and then Near (Q.Y, Y) and then Near (Q.Z, Z) and then Near (Q.W, W))
      or else (Near (Q.X, -X) and then Near (Q.Y, -Y) and then Near (Q.Z, -Z) and then Near (Q.W, -W)));

   function Transform_At (W : Words; From : Positive) return Crom.TF.Transform is
     (Translation => (Number (W (From)), Number (W (From + 1)), Number (W (From + 2))),
      Rotation    => (Number (W (From + 3)), Number (W (From + 4)), Number (W (From + 5)), Number (W (From + 6))));

   procedure Every_Kind_Moves_As_Tf2_Moves_It is
      use type Crom.TF.Transform;
      Text_All : constant String := To_String (Fixture_Lines);
      Start    : Positive := Text_All'First;
      Seen     : Natural := 0;
      W        : Words;
      Count    : Natural;
   begin
      for I in Text_All'Range loop
         if Text_All (I) = ASCII.LF then
            Split (Text_All (Start .. I - 1), W, Count);
            Start := I + 1;
            declare
               Kind : constant String := To_String (W (1));
               T    : Crom.TF.Transform;
               V    : Natural;
            begin
               if Kind /= "set" and then Kind /= "velocity"
                 and then (Kind'Length < 8 or else Kind (Kind'First .. Kind'First + 7) /= "stamped_")
               then
                  begin
                     T := Transform_At (W, 2);
                     V := 9;
                     if Kind = "point" then
                        Check (Near (T * Crom.TF.Vector3'(Number (W (V)), Number (W (V + 1)), Number (W (V + 2))),
                               Number (W (V + 3)), Number (W (V + 4)), Number (W (V + 5))), "point");
                     elsif Kind = "vector" then
                        Check (Near (Crom.TF.Rotate (T, (Number (W (V)), Number (W (V + 1)), Number (W (V + 2)))),
                               Number (W (V + 3)), Number (W (V + 4)), Number (W (V + 5))), "vector");
                     elsif Kind = "quaternion" then
                        declare
                           Q : constant Crom.TF.Quaternion :=
                             T * Crom.TF.Quaternion'(Number (W (V)), Number (W (V + 1)), Number (W (V + 2)),
                                                     Number (W (V + 3)));
                        begin
                           Check (Near (Q.X, Number (W (V + 4))) and then Near (Q.W, Number (W (V + 7))), "quaternion");
                        end;
                     elsif Kind = "pose" then
                        declare
                           Given : constant Crom.TF.Transform := Transform_At (W, V);
                           P     : constant Crom.TF.Pose := T * Crom.TF.Pose'(Given.Translation, Given.Rotation);
                        begin
                           Check (Near (P.Position, Number (W (V + 7)), Number (W (V + 8)), Number (W (V + 9)))
                                  and then Near (P.Orientation, Number (W (V + 10)), Number (W (V + 11)),
                                                 Number (W (V + 12)), Number (W (V + 13))), "pose");
                        end;
                     elsif Kind = "transform" or else Kind = "compose" then
                        declare
                           P : constant Crom.TF.Transform := T * Transform_At (W, V);
                        begin
                           Check (Near (P.Translation, Number (W (V + 7)), Number (W (V + 8)), Number (W (V + 9)))
                                  and then Near (P.Rotation, Number (W (V + 10)), Number (W (V + 11)),
                                                 Number (W (V + 12)), Number (W (V + 13))), Kind);
                        end;
                     elsif Kind = "inverse" then
                        declare
                           P : constant Crom.TF.Transform := Crom.TF.Inverse (T);
                        begin
                           Check (Near (P.Translation, Number (W (V)), Number (W (V + 1)), Number (W (V + 2)))
                                  and then Near (P.Rotation, Number (W (V + 3)), Number (W (V + 4)),
                                                 Number (W (V + 5)), Number (W (V + 6))), "inverse");
                        end;
                     elsif Kind = "wrench" then
                        declare
                           R : constant Crom.TF.Wrench :=
                             T * Crom.TF.Wrench'((Number (W (V)), Number (W (V + 1)), Number (W (V + 2))),
                                                 (Number (W (V + 3)), Number (W (V + 4)), Number (W (V + 5))));
                        begin
                           Check (Near (R.Force, Number (W (V + 6)), Number (W (V + 7)), Number (W (V + 8)))
                                  and then Near (R.Torque, Number (W (V + 9)), Number (W (V + 10)),
                                                 Number (W (V + 11))), "wrench");
                        end;
                     else
                        Check (Kind = "pose_cov", "a known kind: " & Kind);
                        declare
                           Given : constant Crom.TF.Transform := Transform_At (W, V);
                           P     : Crom.TF.Pose_With_Covariance;
                           R     : Crom.TF.Pose_With_Covariance;
                           Same  : Boolean := True;
                        begin
                           P.Mean := (Given.Translation, Given.Rotation);
                           for K in 1 .. 36 loop
                              P.Spread (K) := Number (W (V + 6 + K));
                           end loop;
                           R := T * P;
                           for K in 1 .. 36 loop
                              Same := Same and then Near (R.Spread (K), Number (W (V + 49 + K)));
                           end loop;
                           Check (Same and then Near (R.Mean.Position, Number (W (V + 43)), Number (W (V + 44)),
                                  Number (W (V + 45))), "pose with covariance");
                        end;
                     end if;
                     Seen := Seen + 1;
                  end;
               end if;
            end;
         end if;
      end loop;
      Check (Seen = 15 * 9, "every case:" & Natural'Image (Seen));
   end Every_Kind_Moves_As_Tf2_Moves_It;

   --  Reads the buffer in the step of a slow activity while a fast one takes in more.
   type Still_Reader is new Crom.Activities.Step_Handler with record
      Frames : access Crom.TF.Buffer;
      Fast   : access Natural;
      Still  : Boolean := True;
      Rising : Boolean := True;
      Last   : Interfaces.Integer_64 := 0;
      Steps  : Natural := 0;
   end record;

   overriding procedure On_Step (H : in out Still_Reader; C : in out Crom.Cycle);

   function Latest_Ns (Frames : in out Crom.TF.Buffer) return Interfaces.Integer_64 is
      Seen  : Crom.TF.Stamped_Transform;
      Known : Boolean;
   begin
      Crom.TF.Latest (Frames, "odom", "base", Seen, Known);
      return (if Known then Crom.Nanoseconds (Seen.Stamp) else 0);
   end Latest_Ns;

   overriding procedure On_Step (H : in out Still_Reader; C : in out Crom.Cycle) is
      Before : constant Interfaces.Integer_64 := Latest_Ns (H.Frames.all);
      From   : constant Natural := H.Fast.all;
      Tries  : Natural := 0;
   begin
      while H.Fast.all < From + 3 and then Tries < 5_000 loop
         delay 0.001;
         Tries := Tries + 1;
      end loop;
      H.Still := H.Still and then Latest_Ns (H.Frames.all) = Before and then H.Fast.all >= From + 3;
      H.Rising := H.Rising and then Before > H.Last;
      H.Last := Before;
      H.Steps := H.Steps + 1;
      if H.Steps >= 3 then
         Crom.Stop (C);
      end if;
   end On_Step;

   type Fast_Teller is new Crom.Activities.Step_Handler with record
      Told  : access Crom.TF.Broadcaster;
      Steps : access Natural;
   end record;

   overriding procedure On_Step (H : in out Fast_Teller; C : in out Crom.Cycle);

   overriding procedure On_Step (H : in out Fast_Teller; C : in out Crom.Cycle) is
   begin
      H.Steps.all := H.Steps.all + 1;
      Crom.TF.Send
        (H.Told.all, "odom", "base", Crom.To_Time (1_000_000_000_000 + Interfaces.Integer_64 (H.Steps.all) * 1_000_000),
         Crom.TF.Identity);
   end On_Step;

   procedure Stamped_Velocities_And_A_View_Per_Activity is
      Dir     : constant String := New_Domain;
      Asker   : Crom.Component;
      Frames  : aliased Crom.TF.Buffer;
      Text_All : constant String := To_String (Fixture_Lines);
      Start   : Positive := Text_All'First;
      W       : Words;
      Count   : Natural;
      Taken   : Boolean;
      Points  : Natural := 0;
      Speeds  : Natural := 0;
      procedure Move_Point is new Crom.TF.Move (Crom.TF.Vector3, Crom.TF."*");
      procedure Move_Pose is new Crom.TF.Move (Crom.TF.Pose, Crom.TF."*");
   begin
      Create (Asker, Dir, "asker");
      Crom.TF.Create (Frames, Asker);
      for I in Text_All'Range loop
         if Text_All (I) = ASCII.LF then
            Split (Text_All (Start .. I - 1), W, Count);
            Start := I + 1;
            declare
               Kind : constant String := To_String (W (1));
               Used : Crom.TF.Stamped_Transform;
               Known : Boolean;
            begin
               if Kind = "set" then
                  declare
                     Stamp : constant Interfaces.Integer_64 := Interfaces.Integer_64'Value (To_String (W (4)));
                  begin
                     Crom.TF.Set
                       (Frames, To_String (W (2)), To_String (W (3)), Crom.To_Time (Interfaces.Integer_64'Max (Stamp, 0)),
                        Transform_At (W, 5), Stamp < 0, Taken);
                     Check (Taken, "told");
                  end;
               elsif Kind = "stamped_point" then
                  declare
                     Moved : Crom.TF.Vector3;
                  begin
                     Move_Point
                       (Frames, (Number (W (5)), Number (W (6)), Number (W (7))), To_String (W (3)),
                        Crom.To_Time (Interfaces.Integer_64'Value (To_String (W (4)))), To_String (W (2)), Moved, Used,
                        Known);
                     Check (Known and then Near (Moved, Number (W (8)), Number (W (9)), Number (W (10)))
                            and then Crom.Nanoseconds (Used.Stamp) = Interfaces.Integer_64'Value (To_String (W (11))),
                            "stamped point " & Crom.TF.Why (Frames));
                     Points := Points + 1;
                  end;
               elsif Kind = "stamped_pose" then
                  declare
                     Given : constant Crom.TF.Transform := Transform_At (W, 5);
                     Moved : Crom.TF.Pose;
                  begin
                     Move_Pose
                       (Frames, (Given.Translation, Given.Rotation), To_String (W (3)),
                        Crom.To_Time (Interfaces.Integer_64'Value (To_String (W (4)))), To_String (W (2)), Moved, Used,
                        Known);
                     Check (Known and then Near (Moved.Position, Number (W (12)), Number (W (13)), Number (W (14)))
                            and then Near (Moved.Orientation, Number (W (15)), Number (W (16)), Number (W (17)),
                                           Number (W (18))), "stamped pose");
                     Points := Points + 1;
                  end;
               elsif Kind = "velocity" then
                  declare
                     V : Crom.TF.Velocity;
                     Stamp : constant Interfaces.Integer_64 := Interfaces.Integer_64'Value (To_String (W (12)));
                  begin
                     Crom.TF.Lookup_Velocity
                       (Frames, To_String (W (2)), To_String (W (3)),
                        Crom.To_Time (Interfaces.Integer_64'Value (To_String (W (4)))),
                        Crom.To_Time_Span (Interfaces.Integer_64'Value (To_String (W (5)))), V, Known);
                     Check (Known and then Near (V.Linear.X, Number (W (6)), 1.0E-7)
                            and then Near (V.Linear.Y, Number (W (7)), 1.0E-7)
                            and then Near (V.Angular.Z, Number (W (11)), 1.0E-7)
                            and then (Stamp < 0 or else Crom.Nanoseconds (V.Stamp) = Stamp), "velocity");
                     Speeds := Speeds + 1;
                  end;
               end if;
            end;
         end if;
      end loop;
      Check (Points = 12 and then Speeds = 7, "every stamped case and velocity");
      --  Of a point of the frame, in another frame; what cannot be told.
      declare
         V     : Crom.TF.Velocity;
         Known : Boolean;
      begin
         Crom.TF.Lookup_Velocity
           (Frames, "spinner", "odom", Crom.To_Time (1_100_000_000), Crom.To_Time_Span (Interfaces.Integer_64'(100_000_000)),
            V, Known, Reference => "map", Point => (1.0, 0.0, 0.0), Point_Frame => "spinner");
         Check (Known and then Near (V.Angular.Z, 0.8, 1.0E-7) and then Near (V.Linear.Y, 0.8 * 0.9968017063026194, 1.0E-7),
                "the velocity of a point");
         Crom.TF.Lookup_Velocity
           (Frames, "base", "nowhere", Crom.To_Time (1_500_000_000), Crom.To_Time_Span (Interfaces.Integer_64'(100_000_000)),
            V, Known);
         Check (not Known and then Ada.Strings.Fixed.Index (Crom.TF.Why (Frames), "nowhere") > 0, "nowhere");
      end;
      --  Two activities share the buffer of their component (8.25, case 16).
      declare
         Teller  : Crom.Component;
         Planner : Crom.Component;
         Told    : aliased Crom.TF.Broadcaster;
         Shared_Frames : aliased Crom.TF.Buffer;
         Fast_Steps : aliased Natural := 0;
         Fast    : aliased Fast_Teller;
         Slow    : aliased Still_Reader;
         A, B    : aliased Crom.Activities.Activity;
         None    : Crom.Activities.Port_Set;
         Reports : Crom.Activities.Report_List (1 .. 2);
      begin
         Create (Teller, Dir, "teller");
         Create (Planner, Dir, "planner");
         Crom.TF.Create (Told, Teller);
         Crom.TF.Create (Shared_Frames, Planner);
         Crom.TF.Send (Told, "odom", "base", Crom.To_Time (1_000_000_000_000), Crom.TF.Identity);
         Fast.Told := Told'Unchecked_Access;
         Fast.Steps := Fast_Steps'Unchecked_Access;
         Slow.Frames := Shared_Frames'Unchecked_Access;
         Slow.Fast := Fast_Steps'Unchecked_Access;
         A.Create (Planner, "fast", Every (0.001), None, Fast'Access);
         B.Create (Planner, "slow", Every (0.005), None, Slow'Access);
         Crom.Activities.Run (Planner, Reports);
         Check (Slow.Steps >= 3 and then Slow.Still, "still during the step of the slow activity");
         Check (Slow.Rising, "each step saw more, taken in when it began");
      end;
   end Stamped_Velocities_And_A_View_Per_Activity;

   --  D-171: a loss is never silent; D-166: the core checks what a cycle with a contract accepts.
   procedure Losses_Are_Never_Silent is
      Node    : Crom.Component;
      Out_1   : Strings.Output;
      In_1    : Strings.Input;
      Count   : Natural;
      Firsts  : array (1 .. 64) of Crom.Sample_Info;
      Got     : Natural := 0;
      Said    : Interfaces.Unsigned_64 := 0;

      procedure Keep (M : Std_Msgs.String_Msg.Message; Info : Crom.Sample_Info) is
         pragma Unreferenced (M);
      begin
         Got := Got + 1;
         if Got <= Firsts'Last then
            Firsts (Got) := Info;
         end if;
         Said := Said + Info.Lost;
      end Keep;

      procedure Drain_Keeping is new Strings.Drain (Keep);
      procedure Answer_All is new Adders.Answer_All (Add);

      Steps : Natural := 0;
      procedure Count_Steps (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Steps := Steps + 1;
      end Count_Steps;
      procedure Run_Count is new Crom.Run (Count_Steps);

      Server    : Adders.Server;
      Client    : Adders.Client;
      Answer    : Example_Interfaces.AddTwoInts_Response.Message;
      Seq       : Interfaces.Unsigned_64;
      Available : Boolean;
      Kept      : Interfaces.Unsigned_64 := 0;
      Told      : Boolean := False;
      Bad       : Garbled.Output;
      Checked   : Strings.Input;
      Inputs    : Crom.Input_Set;
      Report    : Crom.Run_Report;
      M         : Std_Msgs.String_Msg.Message;
      Fresh     : Boolean;
   begin
      Create (Node, New_Domain, "node");
      --  A history of about four of its largest messages, read late: the drain says the loss.
      Strings.Connect (Out_1, Node, "/events", (History => 4, Capacity => 32, Fixed => True, others => <>));
      Strings.Connect (In_1, Node, "/events");
      Strings.Set (Out_1, Text ("m1"));
      Drain_Keeping (In_1, Count);
      Check (Count = 1 and then Firsts (1).Lost = 0, "nothing lost yet");
      Got := 0;
      Said := 0;
      for N in 2 .. 31 loop
         Strings.Set (Out_1, Text ("m" & Ada.Strings.Fixed.Trim (Integer'Image (N), Ada.Strings.Left)));
      end loop;
      Drain_Keeping (In_1, Count);
      Check (Said > 0 and then Firsts (1).Lost = Said, "the first after the gap says it");
      Check (Firsts (1).Seq = 2 + Said, "lost just before it");
      Check (Interfaces.Unsigned_64 (Got) + Said = 30, "every message delivered or counted");
      Check (Crom.Lost (In_1) = Said, "the input counts it");

      --  A client that calls faster than its server takes is told which requests were lost.
      Adders.Serve (Server, Node, "/add");
      Adders.Connect (Client, Node, "/add", (History => 4, others => <>));
      Answer_All (Server);
      Check (Adders.Ready (Client), "the server is there");
      for N in 1 .. 40 loop
         Adders.Call (Client, (a => Interfaces.Integer_64 (N), b => 0), Seq);
      end loop;
      Answer_All (Server);
      Check (Adders.Lost (Server) > 0, "the server lost requests");
      loop
         begin
            Adders.Take (Client, Answer, Seq, Available);
            exit when not Available;
            Kept := Kept + 1;
            Check (Answer.sum = Interfaces.Integer_64 (Seq), "the answer of its request");
         exception
            when Crom.Lost_Error =>
               Told := True;
         end;
      end loop;
      Check (Told, "the client was told");
      Check (Kept + Adders.Lost (Server) = 40, "every request answered or told lost");
      Check (Adders.Lost (Client) = Adders.Lost (Server), "what it was told is what the server lost");

      --  A cycle with a freshness contract does not run on what cannot be decoded.
      Garbled.Connect (Bad, Node, "/checked");
      Strings.Connect (Checked, Node, "/checked");
      Crom.Set_Max_Age (Checked, 0.05);
      Crom.Watch (Inputs, Checked);
      Garbled.Set (Bad, Text ("ignored"));
      Run_Count (Node, (Period => 0.001, Max_Cycles => 2, Handle_Signals => False, others => <>), Inputs, Report);
      Check (Steps = 0 and then Report.Held = 2, "held: the core refused the sample");
      Check (Crom.Refused (Checked) = 1, "counted");
      Strings.Get (Checked, M, Fresh);
      Check (not Fresh, "no value");
   end Losses_Are_Never_Silent;

   --  D-162 "an activity too": woken by the data of inputs it does not own, a generic one
   --  too; and a generic input is a port of a schedule as any other.
   procedure An_Activity_Wakes_On_Inputs_It_Does_Not_Own is
      Dir      : constant String := New_Domain;
      Listener : Crom.Component;
      Writer   : aliased Crom.Component;
      News     : Strings.Input;
      Raw      : Crom.Generic_Topics.Generic_Input;
      Sink     : Crom.Generic_Topics.Generic_Output;
      Sense    : aliased Crom.Activities.Activity;
      Heard    : aliased Counts_Runs;
      Ports    : Crom.Activities.Port_Set;
      Watched  : aliased Crom.Input_Set;
      Reports  : Crom.Activities.Report_List (1 .. 1);
      Started  : Ada.Calendar.Time;
      --  Lives until the end: a writer gone before the input looks is never seen (5.6).
      Teller   : Strings.Output;
   begin
      Create (Listener, Dir, "watcher");
      Create (Writer, Dir, "writer");
      Strings.Connect (News, Listener, "/news161");
      Strings.Connect (Teller, Writer, "/news161");
      Crom.Generic_Topics.Connect (Raw, Listener, "/raw162", "std_msgs/msg/String");
      Crom.Generic_Topics.Connect (Sink, Listener, "/raw162_out", "std_msgs/msg/String");
      Crom.Watch (Watched, News);
      Crom.Watch (Watched, Raw);
      Crom.Activities.Own (Ports, Sink);
      Heard.Stop_At := 1;
      Sense.Create (Listener, "sense", Crom.On_Trigger, Ports, Heard'Access, Data_Of => Watched'Access);
      Started := Ada.Calendar.Clock;
      declare
         --  Tells the news once the run waits on it; the output stays the procedure's.
         task Telling;
         task body Telling is
            Seq : Interfaces.Unsigned_64;
         begin
            delay 0.2;
            Strings.Set (Teller, Text ("news"), Seq);
         exception
            when Error : others =>
               Check (False, "teller: " & Ada.Exceptions.Exception_Information (Error));
         end Telling;
      begin
         Crom.Activities.Run (Listener, Reports);
      end;
      Check (Heard.Runs = 1 and then Reports (1).Steps = 1, "once, for the data of an input it does not own");
      Check (Ada.Calendar.Clock - Started >= 0.15, "not before the data came");
      --  Not its own: read where it is, after the run as before.
      Check (Strings.Updated (News), "the input is still the program's to read");
      --  A generic input owned and woken on, as any input.
      declare
         Relay   : aliased Crom.Activities.Activity;
         Relayed : aliased Counts_Runs;
         Owned   : Crom.Activities.Port_Set;
         Again   : Crom.Activities.Report_List (1 .. 1);
         Done    : Boolean := False with Volatile;
         --  Writes until the run ended (at most 4 s): data that comes while it runs.
         task Raw_Writer;
         task body Raw_Writer is
            Out_Raw : Strings.Output;
            Seq     : Interfaces.Unsigned_64;
         begin
            Strings.Connect (Out_Raw, Writer, "/raw162");
            for K in 1 .. 200 loop
               exit when Done;
               delay 0.02;
               Strings.Set (Out_Raw, Text ("raw"), Seq);
            end loop;
         exception
            when Error : others =>
               Check (False, "raw writer: " & Ada.Exceptions.Exception_Information (Error));
         end Raw_Writer;
      begin
         Crom.Activities.Own (Owned, Raw);
         Relayed.Stop_At := 1;
         Relay.Create (Listener, "relay", Crom.On_New_Data, Owned, Relayed'Access);
         Crom.Activities.Run (Listener, Again);
         Done := True;
         Check (Relayed.Runs = 1, "a generic input wakes the activity that owns it");
      end;
   end An_Activity_Wakes_On_Inputs_It_Does_Not_Own;

   --  Ask with its news, as in the other languages.
   procedure An_Ask_Is_Told_The_News is
      Node   : aliased Crom.Component;
      Client : Fibonaccis.Client;
      R      : Example_Interfaces.Fibonacci_Result.Message;
      Status : Fibonaccis.Goal_Status;
      Told   : Natural := 0;
      Last   : Integer := -1;

      procedure Heard (F : Example_Interfaces.Fibonacci_Feedback.Message) is
      begin
         Told := Told + 1;
         Last := Integer (F.sequence.Length);
      end Heard;

      procedure Ask is new Fibonaccis.Ask_With_News (Heard);

      task Serving is
         entry Go;
      end Serving;
      task body Serving is
         Server : Fibonaccis.Server;
         F      : Example_Interfaces.Fibonacci_Feedback.Message;
         Done   : Example_Interfaces.Fibonacci_Result.Message;
         Begun  : Ada.Calendar.Time;
      begin
         accept Go;
         Begun := Ada.Calendar.Clock;
         Fibonaccis.Serve (Server, Node, "/fib_news");
         while not Fibonaccis.Accept_Next (Server) and then Ada.Calendar.Clock - Begun < 10.0 loop
            delay 0.01;
         end loop;
         for K in 1 .. 3 loop
            F.sequence.Append (Interfaces.Integer_32 (K));
            Fibonaccis.Send_Feedback (Server, F);
            delay 0.05;
         end loop;
         Done.sequence.Append (Interfaces.Integer_32'(7));
         Fibonaccis.Finish (Server, Fibonaccis.Succeeded, Done);
         delay 0.3;
         Fibonaccis.Close (Server);
      exception
         when Error : others =>
            Check (False, "server task: " & Ada.Exceptions.Exception_Information (Error));
      end Serving;
   begin
      Create (Node, New_Domain, "asker_news");
      Serving.Go;
      Fibonaccis.Connect (Client, Node, "/fib_news");
      Ask (Client, (order => 3), 10.0, Status, R);
      Check (Fibonaccis."=" (Status, Fibonaccis.Succeeded) and then Integer (R.sequence.Length) = 1, "the result");
      Check (Told >= 1 and then Last >= 1, "the news were told:" & Natural'Image (Told));
   end An_Ask_Is_Told_The_News;

   procedure T66 is new Test (Losses_Are_Never_Silent);
   procedure T70 is new Test (An_Activity_Wakes_On_Inputs_It_Does_Not_Own);
   procedure T71 is new Test (An_Ask_Is_Told_The_News);

   procedure A_Real_Time_Input_Of_A_Writer_That_Grows is
      Node     : Crom.Component;
      Out_1    : Strings.Output;
      Strict   : Strings.Input;
      Plain    : Strings.Input;
      Inputs   : Crom.Input_Set;
      Report   : Crom.Run_Report;
      Told     : Crom.TF.Broadcaster;
      M        : Std_Msgs.String_Msg.Message;
      Fresh    : Boolean;
      Refused  : Boolean := False;
      Steps    : Natural := 0;
      RT       : constant Crom.Schedule :=
        (Period => 0.005, Max_Cycles => 3, Handle_Signals => False, Realtime => Crom.If_Permitted, others => <>);

      procedure Count_Steps (C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         Steps := Steps + 1;
      end Count_Steps;
      procedure Run_Count is new Crom.Run (Count_Steps);
   begin
      Create (Node, New_Domain, "node");
      Check (not Crom.Default_Options.Wait_Free, "not asked by default");
      --  An elastic writer: an input that asks for wait-free reads refuses it in real time (D-177).
      Strings.Connect (Out_1, Node, "/grows");
      Strings.Set (Out_1, Text ("grows"));
      Strings.Connect (Strict, Node, "/grows", (Wait_Free => True, others => <>));
      Crom.Watch (Inputs, Strict);
      begin
         Run_Count (Node, RT, Inputs, Report);
      exception
         when Crom.Argument_Error =>
            Refused := True;
      end;
      Check (Refused and then Steps = 0, "refused: the writer gives it no help");
      --  Without it the same writer is read, bounded; a read is busy only when overtaken.
      declare
         Bounded : Crom.Input_Set;
      begin
         Strings.Connect (Plain, Node, "/grows");
         Crom.Watch (Bounded, Plain);
         Run_Count (Node, RT, Bounded, Report);
      end;
      Strings.Get (Plain, M, Fresh);
      Check (Steps = 3 and then Fresh, "read in real time");
      Check (Crom.Busy (Plain) = 0 and then Crom.Busy (Strict) = 0, "nothing busy");
      --  A TF broadcaster takes options: fixed, it is read wait-free.
      Crom.TF.Create (Told, Node, (Capacity => 2048, Fixed => True, others => <>));
      Crom.TF.Send (Told, "odom", "base", Crom.To_Time (1), Crom.TF.Identity);
   end A_Real_Time_Input_Of_A_Writer_That_Grows;

   procedure T69 is new Test (A_Real_Time_Input_Of_A_Writer_That_Grows);


   procedure T63 is new Test (Every_Kind_Moves_As_Tf2_Moves_It);
   procedure T64 is new Test (Stamped_Velocities_And_A_View_Per_Activity);

   procedure T56 is new Test (Servers_Answer_What_They_Can);
   procedure T57 is new Test (Single_Goal_Servers_Take_The_First_Wanted);
   procedure T58 is new Test (Goals_Servers_Pursue_Several);
   procedure T59 is new Test (Values_Are_Shared_Without_A_Copy);
   procedure T60 is new Test (The_Core_Checks_What_The_Binding_Did);
   procedure T61 is new Test (A_Value_Is_Accepted_Whole);
   procedure T62 is new Test (Life_Cycle_By_Hand_Words_And_Frames_In_An_Activity);

   ------------------------------------------------------------------
   --  D-174: a component says how it runs.

   procedure A_Component_Says_How_It_Runs is
      Dir      : constant String := New_Domain;
      Talker   : aliased Crom.Component;
      Fast     : aliased Crom.Component;
      Middle   : aliased Crom.Component;
      Slow     : aliased Crom.Component;
      Listener : aliased Crom.Component;
      Writer   : aliased Crom.Component;
      Node     : aliased Crom.Component;
      Asking   : aliased Crom.Component;
      Both     : aliased Crom.Component;
      Planner  : aliased Crom.Component;
      Follower : aliased Crom.Component;
      Talk, F, M, S, Listen, Answer, Own, Other, Plan, Follow : aliased Crom.Activities.Activity;
      Talked, Fasts, Middles, Slows, Heard, Planned, Followed : aliased Counts_Runs;
      Code     : aliased Answers;
      Server   : aliased Adders.Server;
      News     : Strings.Input;
      Ready    : aliased Crom.Activities.Trigger;
      None     : Crom.Activities.Port_Set;
      Heard_P  : Crom.Activities.Port_Set;
      Served_P : Crom.Activities.Port_Set;
      Report   : Crom.Run_Report;
      Reports  : Crom.Activities.Report_List (1 .. 3);
      Sums     : Natural;
   begin
      --  By its clock, run here alone.
      Create (Talker, Dir, "talker");
      Talked.Main := Ada.Task_Identification.Current_Task;
      Talked.Stop_At := 5;
      Talk.Set_Schedule (Talker, Every (0.002), None, Talked'Access);
      Crom.Activities.Run (Talker, Report);
      Check (Report.Steps = 5 and then Report.Reason = Crom.By_Step, "five steps by its clock");
      Check (Talked.Here = 5, "every step in this task");
      --  Declared twice: said at once.
      begin
         Own.Set_Schedule (Talker, Every (0.002), None, Talked'Access);
         Other.Set_Schedule (Talker, Every (0.003), None, Talked'Access);
         Check (False, "a component declared its schedule twice");
      exception
         when Crom.Argument_Error => null;
      end;
      --  Several components, each at its rate in its task.
      Create (Fast, Dir, "fast");
      Create (Middle, Dir, "middle");
      Create (Slow, Dir, "slow");
      Fasts.Stop_At := 50;
      F.Set_Schedule (Fast, Every (0.01), None, Fasts'Access);
      M.Set_Schedule (Middle, Every (0.025), None, Middles'Access);
      S.Set_Schedule (Slow, Every (0.1), None, Slows'Access);
      Crom.Activities.Run
        (Crom.Activities.Component_List'(Fast'Unchecked_Access, Middle'Unchecked_Access, Slow'Unchecked_Access),
         Crom.Activities.No_Sequences, Reports);
      Check (Reports (1).Steps = 50, "50 at 100 Hz");
      Check (Middles.Runs in 14 .. 26, "about 20 at 40 Hz:" & Natural'Image (Middles.Runs));
      Check (Slows.Runs in 3 .. 7, "about 5 at 10 Hz:" & Natural'Image (Slows.Runs));
      --  On new data.
      Create (Listener, Dir, "listener");
      Create (Writer, Dir, "writer");
      Strings.Connect (News, Listener, "/news161");
      Crom.Activities.Own (Heard_P, News);
      Heard.Stop_At := 1;
      Listen.Set_Schedule (Listener, Crom.On_New_Data, Heard_P, Heard'Access);
      declare
         Later : Late_Writer;
      begin
         Later.Start (Writer'Unchecked_Access, 0.2);
         Crom.Activities.Run (Listener, Report);
      end;
      Check (Heard.Runs = 1 and then Report.Steps = 1, "once, for the data");
      --  On requests.
      Create (Node, Dir, "server");
      Create (Asking, Dir, "asker");
      Adders.Serve (Server, Node, "/asked161");
      Crom.Activities.Own (Served_P, Server);
      Code.Server := Server'Unchecked_Access;
      Answered := 0;
      Answer.Set_Schedule (Node, Crom.On_Request, Served_P, Code'Access);
      declare
         Client : Asker;
      begin
         Client.Start (Asking'Unchecked_Access);
         Crom.Activities.Run (Node, Report);
         Client.Done (Sums);
      end;
      Check (Sums = 9 and then Answered = 3, "the answers: 2 + 3 + 4");
      --  On a trigger another component raises.
      Create (Planner, Dir, "planner");
      Create (Follower, Dir, "follower");
      Ready.Create (Planner, "ready");
      Planned.Raises := Ready'Unchecked_Access;
      Planned.Stop_At := 9;
      Plan.Set_Schedule (Planner, Every (0.005), None, Planned'Access, Raises => (1 => Ready'Unchecked_Access));
      Follow.Set_Schedule (Follower, Crom.On_Trigger, None, Followed'Access, On => (1 => Ready'Unchecked_Access));
      Crom.Activities.Run
        (Crom.Activities.Component_List'(Planner'Unchecked_Access, Follower'Unchecked_Access),
         Crom.Activities.No_Sequences, Reports);
      Check (Followed.Runs in 3 .. 4, "woken by each raise:" & Natural'Image (Followed.Runs));
      --  Its schedule and an activity: the run refuses both.
      Create (Both, Dir, "both");
      Own.Set_Schedule (Both, Every (0.002), None, Talked'Access);
      Other.Create (Both, "report", Every (0.002), None, Talked'Access);
      begin
         Crom.Activities.Run (Both, Report);
         Check (False, "a component with its schedule and an activity ran");
      exception
         when E : Crom.Argument_Error =>
            Check
              (Ada.Strings.Fixed.Index (Ada.Exceptions.Exception_Message (E), "one more activity") > 0,
               Ada.Exceptions.Exception_Message (E));
      end;
   end A_Component_Says_How_It_Runs;

   procedure T65 is new Test (A_Component_Says_How_It_Runs);

   ------------------------------------------------------------------
   --  D-173: what the matrix found missing in Ada, through the core.

   --  A rate asked of the configuration, and how many times it was asked.
   type Twenty is new Crom.Activities.Rate_Source with record
      Asked : Natural := 0;
   end record;
   overriding function Hertz (R : in out Twenty) return Long_Float;
   overriding function Hertz (R : in out Twenty) return Long_Float is
   begin
      R.Asked := R.Asked + 1;
      return 20.0;
   end Hertz;

   --  Answers what came and ends the run after the third answer.
   type Answers_Three is new Crom.Activities.Step_Handler with record
      Server : access Adders.Server;
   end record;
   overriding procedure On_Step (H : in out Answers_Three; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Answers_Three; C : in out Crom.Cycle) is
   begin
      Answer_Steps := Answer_Steps + 1;
      Answer_Counting (H.Server.all);
      if Answered >= 3 then
         Crom.Stop (C);
      end if;
   end On_Step;

   --  Asks three sums of a server; its client is there once Start returns.
   task type Connected_Asker is
      entry Start (Node : Component_Access; Name : String);
      entry Done (Sums : out Natural);
   end Connected_Asker;

   task body Connected_Asker is
      Client : Adders.Client;
      Total  : Natural := 0;
   begin
      accept Start (Node : Component_Access; Name : String) do
         Adders.Connect (Client, Node.all, Name);
      end Start;
      for N in 1 .. 3 loop
         Total := Total + Natural (Adders.Ask (Client, (a => Interfaces.Integer_64 (N), b => 1)).sum);
      end loop;
      accept Done (Sums : out Natural) do
         Sums := Total;
      end Done;
   exception
      when others =>
         accept Done (Sums : out Natural) do
            Sums := Total;
         end Done;
   end Connected_Asker;

   procedure What_Wakes_An_Activity_And_Its_Rate is
      Dir     : constant String := New_Domain;
      Node    : aliased Crom.Component;
      Chained : aliased Crom.Component;
      Writer  : aliased Crom.Component;
      Asking  : aliased Crom.Component;
      Paced   : aliased Counts_Runs;
      Woken   : aliased Counts_Runs;
      Rate    : aliased Twenty;
      Code    : aliased Answers_Three;
      Server  : aliased Adders.Server;
      News    : Strings.Input;
      Unowned : aliased Crom.Input_Set;
      Served  : Crom.Activities.Port_Set;
      None    : Crom.Activities.Port_Set;
      Started : Ada.Calendar.Time;
      Reports : Crom.Activities.Report_List (1 .. 1);
      Report  : Crom.Run_Report;
      Sums    : Natural;
   begin
      Create (Node, Dir, "node173");
      Create (Writer, Dir, "writer173");
      Create (Asking, Dir, "asker173");
      --  Its rate asked when it becomes active: 20 Hz under a schedule of at most 500 Hz.
      declare
         A : Crom.Activities.Activity;
      begin
         Paced.Stop_At := 4;
         A.Create (Node, "paced", Every (0.002), None, Paced'Access, Hz_From => Rate'Access);
         Started := Ada.Calendar.Clock;
         Crom.Activities.Run (Node, Reports);
         Check (Rate.Asked >= 1, "the rate was asked");
         Check (Ada.Calendar.Clock - Started >= 0.14, "four steps at 20 Hz, not at 500 Hz");
      end;
      --  Woken by an input it does not own: it goes on being where the program keeps it.
      Strings.Connect (News, Node, "/news161");
      Crom.Watch (Unowned, News);
      for By_Name in Boolean loop
         declare
            A     : Crom.Activities.Activity;
            Later : Late_Writer;
         begin
            Woken.Runs := 0;
            Woken.Stop_At := 1;
            if By_Name then
               A.Create (Node, "by_name", Crom.On_Trigger, None, Woken'Access,
                         Topics => (1 => To_Unbounded_String ("/news161")));
            else
               A.Create (Node, "of_ports", Crom.On_Trigger, None, Woken'Access, Data_Of => Unowned'Access);
            end if;
            Started := Ada.Calendar.Clock;
            Later.Start (Writer'Unchecked_Access, 0.2);
            Crom.Activities.Run (Node, Reports);
            Check (Woken.Runs = 1, "woken once by the data" & Boolean'Image (By_Name));
            Check (Ada.Calendar.Clock - Started >= 0.15, "not before the data came" & Boolean'Image (By_Name));
         end;
      end loop;
      --  A step of a chain woken by requests besides a clock of 30 s: the three in well under a
      --  second.
      declare
         Q      : Crom.Activities.Sequence;
         Whole  : Crom.Run_Report;
         Stages : Crom.Activities.Report_List (1 .. 1);
         Client : Connected_Asker;
      begin
         Create (Chained, Dir, "chained173");
         Adders.Serve (Server, Chained, "/asked173");
         Crom.Activities.Own (Served, Server);
         Code.Server := Server'Unchecked_Access;
         Answered := 0;
         Q.Create ("on_requests", Every (30.0));
         --  Woken by requests besides a clock of 30 s: each request as it comes (D-181).
         Q.Add (Chained, Served, Code'Access, On_Request => True);
         Started := Ada.Calendar.Clock;
         Client.Start (Asking'Unchecked_Access, "/asked173");
         Q.Run (Whole, Stages);
         Client.Done (Sums);
         Check (Sums = 9 and then Answered = 3, "answered as asked, between the cycles of the chain");
         --  Not a latency (16.18): with the old rule the second waited for the clock, 30 s.
         Check (Ada.Calendar.Clock - Started < 10.0, "each request as it comes, not once a cycle of 30 s");
      end;
      --  A step given to Run woken by its inputs: an activity of one step, run here.
      declare
         Heard : Natural := 0;
         procedure Step (C : in out Crom.Cycle) is
         begin
            Heard := Heard + 1;
            Crom.Stop (C);
         end Step;
         procedure Run is new Crom.Run (Step);
         Inputs : Crom.Input_Set;
         Later  : Late_Writer;
         S      : Crom.Schedule := Crom.On_New_Data;
      begin
         Crom.Watch (Inputs, News);
         Later.Start (Writer'Unchecked_Access, 0.2);
         Run (Node, S, Inputs, Report);
         Check (Heard = 1 and then Report.Steps = 1, "Run woke for the data");
         --  Woken by requests or in the calling task: an activity, said at once.
         S.On_Request := True;
         begin
            Run (Node, S, Inputs, Report);
            Check (False, "Run took a wake by requests it has no server for");
         exception
            when Crom.Argument_Error => null;
         end;
      end;
   end What_Wakes_An_Activity_And_Its_Rate;

   --  With At_Most a step of a chain on requests waits for its gap, never for its clock of 30 s:
   --  the chain wakes for it when the gap ends (D-181). On any load (16.18) its runs are its
   --  first, by the clock, and at most one per gap among the instants that passed (a run serves
   --  every request there, also those that come while it serves).
   procedure A_Step_On_Requests_With_At_Most_Waits_For_Its_Gap is
      Dir     : constant String := New_Domain;
      Chained : aliased Crom.Component;
      Asking  : aliased Crom.Component;
      Code    : aliased Answers_Three;
      Server  : aliased Adders.Server;
      Served  : Crom.Activities.Port_Set;
      Q       : Crom.Activities.Sequence;
      Whole   : Crom.Run_Report;
      Stages  : Crom.Activities.Report_List (1 .. 1);
      Client  : Connected_Asker;
      Sums    : Natural;
      Took    : Duration;
      Started : Ada.Calendar.Time;
   begin
      Create (Chained, Dir, "limited181");
      Create (Asking, Dir, "asker181");
      Adders.Serve (Server, Chained, "/asked181");
      Crom.Activities.Own (Served, Server);
      Code.Server := Server'Unchecked_Access;
      Answered := 0;
      Answer_Steps := 0;
      Q.Create ("on_requests", Every (30.0));
      Q.Add (Chained, Served, Code'Access, At_Most => 0.2, On_Request => True);
      Client.Start (Asking'Unchecked_Access, "/asked181");
      Started := Ada.Calendar.Clock;
      Q.Run (Whole, Stages);
      Took := Ada.Calendar.Clock - Started;
      Client.Done (Sums);
      Check (Sums = 9 and then Answered = 3, "answered as asked");
      Check (Answer_Steps <= 2 + Natural (Float'Floor (Float (Took) / 0.2)),
             "at most one run per gap:" & Natural'Image (Answer_Steps) & " in" & Duration'Image (Took));
      Check (Took < 10.0, "never for the clock:" & Duration'Image (Took));
   end A_Step_On_Requests_With_At_Most_Waits_For_Its_Gap;

   --  A server of one goal at a time is a port: an activity owns it, and one closed before the
   --  run is said by the run (D-179).
   procedure A_Single_Goal_Server_Is_A_Port is
      Dir     : constant String := New_Domain;
      Node    : Crom.Component;
      Server  : Fibonaccis.Server;
      Ports   : Crom.Activities.Port_Set;
      Serving : Crom.Activities.Activity;
      Steps   : aliased Counts;
      Reports : Crom.Activities.Report_List (1 .. 1);
   begin
      Create (Node, Dir, "goals173");
      Fibonaccis.Serve (Server, Node, "/fib173");
      Crom.Activities.Own (Ports, Server);
      Serving.Create (Node, "serve", Crom.On_Request, Ports, Steps'Access);
      Fibonaccis.Close (Server);
      begin
         Crom.Activities.Run (Node, Reports);
         Check (False, "a closed server was owned");
      exception
         when Error : Crom.Argument_Error =>
            Check
              (Says (Error, "activity 'serve' of component 'goals173': port 1 of the 1"),
               Ada.Exceptions.Exception_Message (Error));
            Check (Says (Error, "is not connected, or was closed"), Ada.Exceptions.Exception_Message (Error));
      end;
   end A_Single_Goal_Server_Is_A_Port;

   ------------------------------------------------------------------
   --  D-179: hand-written programs.

   --  Every run report says what ran.
   procedure A_Report_Carries_The_Name_Of_What_Ran is
      Dir     : constant String := New_Domain;
      Node    : Crom.Component;
      Sensor  : Crom.Component;
      Main    : Crom.Activities.Activity;
      Aux     : Crom.Activities.Activity;
      Rt      : aliased Crom.Activities.Sequence;
      Steps   : aliased Counts;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 4);
   begin
      Create (Node, Dir, "reporter");
      Create (Sensor, Dir, "sensor");
      Main.Create (Node, "main", Every (0.005, 2), None, Steps'Access);
      Aux.Create (Node, "aux", Every (0.005, 5), None, Steps'Access);
      Rt.Create ("rt", Every (0.005, 5));
      Rt.Add (Sensor, None, Steps'Access);
      Crom.Activities.Run (Node, (1 => Rt'Unchecked_Access), Reports);
      Check (To_String (Reports (1).Name) = "/reporter:main", "the first: " & To_String (Reports (1).Name));
      Check (To_String (Reports (2).Name) = "/reporter:aux", "the second: " & To_String (Reports (2).Name));
      Check (Index (Reports (3).Name, "rt") > 0, "the sequence: " & To_String (Reports (3).Name));
      --  The cycles of a component run by Run: its name.
      declare
         procedure Step (C : in out Crom.Cycle) is null;
         procedure Run is new Crom.Run_Alone (Step);
         Report : Crom.Run_Report;
      begin
         Run (Sensor, Every (0.002, 2), Report);
         Check (Index (Report.Name, "sensor") > 0, "a cycle of a component: " & To_String (Report.Name));
      end;
   end A_Report_Carries_The_Name_Of_What_Ran;

   procedure T72 is new Test (A_Report_Carries_The_Name_Of_What_Ran);

   --  A priority given is used as it is, and checked by the core; so is an offset.
   procedure A_Priority_Given_Is_The_One_Used_And_Checked is
      Node  : Crom.Component;
      Steps : aliased Counts;
      None  : Crom.Activities.Port_Set;
      Made  : Crom.Activities.Activity;

      function Refused (Name : String; S : Crom.Schedule) return Boolean is
         A : Crom.Activities.Activity;
      begin
         A.Create (Node, Name, S, None, Steps'Access);
         return False;
      exception
         when Crom.Argument_Error => return True;
      end Refused;

      S : Crom.Schedule := Crom.Hz (10.0);
   begin
      Create (Node, New_Domain, "prio");
      S.Priority := 40;
      Check (Refused ("a", S), "a priority without real time");
      S.Realtime := Crom.If_Permitted;
      S.Priority := 91;
      Check (Refused ("b", S), "a priority above 90");
      S := Crom.Hz (10.0);
      S.Offset := 0.1;
      Check (Refused ("c", S), "an offset of a whole period");
      S.Offset := -0.001;
      Check (Refused ("d", S), "a negative offset");
      S := Crom.Hz (10.0);
      S.Realtime := Crom.If_Permitted;
      S.Priority := 42;
      S.Offset := 0.05;
      Made.Create (Node, "e", S, None, Steps'Access);
      --  The cycles of a run by Run: checked as well.
      declare
         procedure Step (C : in out Crom.Cycle) is null;
         procedure Run is new Crom.Run_Alone (Step);
         Report : Crom.Run_Report;
         Bad    : Crom.Schedule := Every (0.002, 1);
      begin
         Bad.Priority := 40;
         Run (Node, Bad, Report);
         Check (False, "Run took a priority without real time");
      exception
         when Crom.Argument_Error => null;
      end;
   end A_Priority_Given_Is_The_One_Used_And_Checked;

   procedure T73 is new Test (A_Priority_Given_Is_The_One_Used_And_Checked);

   --  The periodic activities of a run share its origin: an offset staggers one. When a cycle
   --  starts is the machine's out of real time (16.18); the instant it was due (its time less
   --  how late it began) is the core's, as it tells each step.
   type Stamps is array (1 .. 64) of Long_Float;
   type Stamps_Steps is new Crom.Activities.Step_Handler with record
      Due   : Stamps;
      Count : Natural := 0;
   end record;
   overriding procedure On_Step (H : in out Stamps_Steps; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Stamps_Steps; C : in out Crom.Cycle) is
   begin
      if H.Count < Stamps'Last then
         H.Count := H.Count + 1;
         H.Due (H.Count) := Long_Float (Crom.Nanoseconds (Crom.Now (C))) / 1.0e9 - Long_Float (Crom.Late (C));
      end if;
   end On_Step;

   procedure Offsets_Stagger_Activities_Of_One_Rate is
      Node    : Crom.Component;
      A, B    : Crom.Activities.Activity;
      Ran_A   : aliased Stamps_Steps;
      Ran_B   : aliased Stamps_Steps;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 2);
      Later   : Crom.Schedule := Crom.Hz (20.0);
      Gaps    : array (1 .. 64 * 64) of Long_Float;
      Count   : Natural := 0;
   begin
      Create (Node, New_Domain, "stagger");
      A.Create (Node, "a", Every (0.05, 5), None, Ran_A'Access);
      Later.Offset := 0.02;
      B.Create (Node, "b", Later, None, Ran_B'Access);
      Crom.Activities.Run (Node, Reports);
      Check (Ran_A.Count = 5 and then Ran_B.Count >= 3, "b ran:" & Natural'Image (Ran_B.Count));
      --  Where b's instants fall after a's in the period, by phase (a thread that came late
      --  begins a period later, on the same instants): the median of every pair.
      for I in 1 .. Ran_A.Count loop
         for J in 1 .. Ran_B.Count loop
            declare
               D : constant Long_Float := Ran_B.Due (J) - Ran_A.Due (I);
            begin
               Count := Count + 1;
               Gaps (Count) := D - 0.05 * Long_Float'Floor (D / 0.05);
            end;
         end loop;
      end loop;
      for I in 2 .. Count loop
         declare
            V : constant Long_Float := Gaps (I);
            K : Natural := I - 1;
         begin
            while K >= 1 and then Gaps (K) > V loop
               Gaps (K + 1) := Gaps (K);
               K := K - 1;
            end loop;
            Gaps (K + 1) := V;
         end;
      end loop;
      Check
        (Gaps (Count / 2 + 1) > 0.018 and then Gaps (Count / 2 + 1) < 0.022,
         "b 20 ms after a, by phase:" & Long_Float'Image (Gaps (Count / 2 + 1)));
   end Offsets_Stagger_Activities_Of_One_Rate;

   procedure T74 is new Test (Offsets_Stagger_Activities_Of_One_Rate);

   --  A mailbox end is declared empty, given its mailbox later, and wakes an activity.
   type Sender_Access is access all Strings.Mailbox_Sender;
   task type Mail_Speaker is
      entry Start (Sender : Sender_Access);
   end Mail_Speaker;

   task body Mail_Speaker is
      To : Sender_Access;
   begin
      accept Start (Sender : Sender_Access) do
         To := Sender;
      end Start;
      for I in 1 .. 3 loop
         delay 0.03;
         if not Strings.Send (To.all, Text (Ada.Strings.Fixed.Trim (Integer'Image (I), Ada.Strings.Left))) then
            Ada.Text_IO.Put_Line ("the mailbox was full");
         end if;
      end loop;
   end Mail_Speaker;

   Mailed : Unbounded_String;
   procedure Mailed_One (M : Std_Msgs.String_Msg.Message) is
   begin
      Append (Mailed, M.data);
   end Mailed_One;
   procedure Drain_Mailed is new Strings.Drain_Mailbox (Mailed_One);

   type Mail_Reader is new Crom.Activities.Step_Handler with record
      From : access Strings.Mailbox_Receiver;
   end record;
   overriding procedure On_Step (H : in out Mail_Reader; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Mail_Reader; C : in out Crom.Cycle) is
      pragma Unreferenced (C);
      Count : Natural;
   begin
      Drain_Mailed (H.From.all, Count);
   end On_Step;

   procedure A_Mailbox_Is_Declared_Empty_And_Wakes_An_Activity is
      Node     : Crom.Component;
      Box      : Strings.Mailbox;
      Sender   : aliased Strings.Mailbox_Sender;
      Receiver : aliased Strings.Mailbox_Receiver;
      Second   : Strings.Mailbox_Receiver;
      Listen   : Crom.Activities.Activity;
      Reading  : aliased Mail_Reader;
      Ports    : Crom.Activities.Port_Set;
      Reports  : Crom.Activities.Report_List (1 .. 1);
      Count    : Natural;
      S        : Crom.Schedule := Crom.On_New_Data;
   begin
      Create (Node, New_Domain, "boxed");
      begin
         Check (not Strings.Send (Sender, Text ("x")), "sent");
         Check (False, "an empty sender sent");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "mailbox sender is not connected"), Ada.Exceptions.Exception_Message (Error));
      end;
      begin
         Drain_Mailed (Receiver, Count);
         Check (False, "an empty receiver was drained");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "mailbox receiver is not connected"), Ada.Exceptions.Exception_Message (Error));
      end;
      --  Named before it is given its mailbox: found when the run starts.
      Crom.Activities.Own (Ports, Receiver);
      Reading.From := Receiver'Unchecked_Access;
      S.Max_Cycles := 3;
      Listen.Create (Node, "listen", S, Ports, Reading'Access);
      Strings.Create (Box, "numbers", Capacity => 8, Size => 64);
      Strings.Sender (Box, Sender);
      Strings.Receiver (Box, Receiver);
      --  A second receiver: the core says why not.
      begin
         Strings.Receiver (Box, Second);
         Check (False, "a second receiver");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "take it once"), Ada.Exceptions.Exception_Message (Error));
      end;
      Mailed := Null_Unbounded_String;
      declare
         Speaker : Mail_Speaker;
      begin
         Speaker.Start (Sender'Unchecked_Access);
         Crom.Activities.Run (Node, Reports);
      end;
      Check (Reports (1).Steps = 3, "a step per notice:" & Interfaces.Unsigned_64'Image (Reports (1).Steps));
      Check (To_String (Mailed) = "123", "the notices in order: " & To_String (Mailed));
   end A_Mailbox_Is_Declared_Empty_And_Wakes_An_Activity;

   procedure T75 is new Test (A_Mailbox_Is_Declared_Empty_And_Wakes_An_Activity);

   --  Item 15: what an activity, a schedule or a sequence names is found when the run starts,
   --  whatever the order; a port not connected, or gone, is an error that names it, never a crash.
   type Writes is new Crom.Activities.Step_Handler with record
      To    : access Strings.Output;
      Steps : Natural := 0;
   end record;
   overriding procedure On_Step (H : in out Writes; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Writes; C : in out Crom.Cycle) is
      pragma Unreferenced (C);
   begin
      Strings.Set (H.To.all, Text ("v"));
      H.Steps := H.Steps + 1;
   end On_Step;

   procedure Ports_Are_Found_When_The_Run_Starts is
      Dir   : constant String := New_Domain;
      Node  : Crom.Component;
      Steps : aliased Counts;

      --  The message of the Argument_Error of Run (N), "" if it ran.
      function Error_Of (N : in out Crom.Component) return String is
         Reports : Crom.Activities.Report_List (1 .. 2);
      begin
         Crom.Activities.Run (N, Reports);
         return "";
      exception
         when Error : Crom.Argument_Error => return Ada.Exceptions.Exception_Message (Error);
      end Error_Of;
   begin
      Create (Node, Dir, "late");
      --  Named, then connected: the run uses it.
      declare
         Out_1   : aliased Strings.Output;
         Ports   : Crom.Activities.Port_Set;
         Talk    : Crom.Activities.Activity;
         Writing : aliased Writes;
         Reports : Crom.Activities.Report_List (1 .. 1);
      begin
         Crom.Activities.Own (Ports, Out_1);
         Writing.To := Out_1'Unchecked_Access;
         Talk.Create (Node, "talk", Every (0.002, 3), Ports, Writing'Access);
         Strings.Connect (Out_1, Node, "/late_chatter");
         Crom.Activities.Run (Node, Reports);
         Check (Writing.Steps = 3 and then Reports (1).Steps = 3, "it ran with the port connected later");
      end;
      --  Never connected: said with its activity and component.
      declare
         Never   : Crom.Component;
         Out_1   : Strings.Output;
         Ports   : Crom.Activities.Port_Set;
         Main    : Crom.Activities.Activity;
      begin
         Create (Never, Dir, "never");
         Crom.Activities.Own (Ports, Out_1);
         Main.Create (Never, "main", Every (0.002, 1), Ports, Steps'Access);
         declare
            Said : constant String := Error_Of (Never);
         begin
            Check (Ada.Strings.Fixed.Index (Said, "activity 'main' of component 'never': port 1 of the 1") > 0,
                   "who: " & Said);
            Check (Ada.Strings.Fixed.Index (Said, "OUTPUT") > 0, "what: " & Said);
            Check (Ada.Strings.Fixed.Index (Said, "is not connected, or was closed: connect it before the run") > 0,
                   "how: " & Said);
         end;
      end;
      --  Finalized before the run: an error, never a crash (the core kept no handle of it).
      declare
         Gone    : Crom.Component;
         Ports   : Crom.Activities.Port_Set;
         Main    : Crom.Activities.Activity;
      begin
         Create (Gone, Dir, "gone");
         declare
            Out_1 : Strings.Output;
         begin
            Strings.Connect (Out_1, Gone, "/gone");
            Crom.Activities.Own (Ports, Out_1);
            Main.Create (Gone, "main", Every (0.002, 1), Ports, Steps'Access);
         end;
         declare
            Said : constant String := Error_Of (Gone);
         begin
            Check (Ada.Strings.Fixed.Index (Said, "activity 'main' of component 'gone'") > 0, "who: " & Said);
            Check (Ada.Strings.Fixed.Index (Said, "was finalized before the run") > 0, "why: " & Said);
         end;
      end;
      --  The schedule of a component, an input whose data wakes it, a trigger: the same.
      declare
         Own_S   : Crom.Component;
         In_1    : Strings.Input;
         Ports   : Crom.Activities.Port_Set;
         Declared : Crom.Activities.Activity;
      begin
         Create (Own_S, Dir, "never2");
         Crom.Activities.Own (Ports, In_1);
         Declared.Set_Schedule (Own_S, Crom.On_New_Data, Ports, Steps'Access);
         declare
            Said : constant String := Error_Of (Own_S);
         begin
            Check (Ada.Strings.Fixed.Index (Said, "component 'never2' (its schedule): port 1") > 0, "who: " & Said);
         end;
      end;
      declare
         Woken   : Crom.Component;
         None    : Crom.Activities.Port_Set;
         Main    : Crom.Activities.Activity;
         Inputs  : aliased Crom.Input_Set;
      begin
         Create (Woken, Dir, "woken");
         declare
            In_1 : Strings.Input;
         begin
            Strings.Connect (In_1, Woken, "/woken");
            Crom.Watch (Inputs, In_1);
            Main.Create (Woken, "main", Every (0.002, 1), None, Steps'Access, Data_Of => Inputs'Access);
         end;
         declare
            Said : constant String := Error_Of (Woken);
         begin
            Check (Ada.Strings.Fixed.Index (Said, "input whose data wakes it 1 of the 1") > 0, "which: " & Said);
            Check (Ada.Strings.Fixed.Index (Said, "was finalized before the run") > 0, "why: " & Said);
         end;
      end;
      declare
         Ringing : Crom.Component;
         None    : Crom.Activities.Port_Set;
         Main    : Crom.Activities.Activity;
      begin
         Create (Ringing, Dir, "ringing");
         declare
            Bell : aliased Crom.Activities.Trigger;
         begin
            Bell.Create (Ringing, "bell");
            Main.Create (Ringing, "main", Every (0.002, 1), None, Steps'Access, On => (1 => Bell'Unchecked_Access));
         end;
         declare
            Said : constant String := Error_Of (Ringing);
         begin
            Check (Ada.Strings.Fixed.Index (Said, "activity 'main' of component 'ringing': a trigger") > 0,
                   "which: " & Said);
         end;
      end;
      --  A sequence: named before connected, and gone before the run.
      declare
         Sensor  : Crom.Component;
         Out_1   : aliased Strings.Output;
         Ports   : Crom.Activities.Port_Set;
         Q       : Crom.Activities.Sequence;
         Writing : aliased Writes;
         Whole   : Crom.Run_Report;
         Stages  : Crom.Activities.Report_List (1 .. 1);
      begin
         Create (Sensor, Dir, "late_sensor");
         Crom.Activities.Own (Ports, Out_1);
         Writing.To := Out_1'Unchecked_Access;
         Q.Create ("rt", Every (0.002, 3));
         Q.Add (Sensor, Ports, Writing'Access);
         Strings.Connect (Out_1, Sensor, "/late_chain");
         Q.Run (Whole, Stages);
         Check (Writing.Steps = 3, "the sequence ran with the port connected later");
      end;
      declare
         Sensor : Crom.Component;
         Ports  : Crom.Activities.Port_Set;
         Q      : Crom.Activities.Sequence;
         Whole  : Crom.Run_Report;
         Stages : Crom.Activities.Report_List (1 .. 1);
      begin
         Create (Sensor, Dir, "gone_sensor");
         Q.Create ("rt", Every (0.002, 3));
         declare
            Out_1 : Strings.Output;
         begin
            Strings.Connect (Out_1, Sensor, "/gone_chain");
            Crom.Activities.Own (Ports, Out_1);
            Q.Add (Sensor, Ports, Steps'Access);
         end;
         Q.Run (Whole, Stages);
         Check (False, "a sequence ran with a port gone");
      exception
         when Error : Crom.Argument_Error =>
            Check (Says (Error, "sequence 'rt', step 1 (component 'gone_sensor'): port 1 of the 1"),
                   Ada.Exceptions.Exception_Message (Error));
            Check (Says (Error, "was finalized before the run"), Ada.Exceptions.Exception_Message (Error));
      end;
   end Ports_Are_Found_When_The_Run_Starts;

   procedure T76 is new Test (Ports_Are_Found_When_The_Run_Starts);

   --  One run of several components and sequences; activities of the process run apart: the
   --  core refuses them in a run of components.
   procedure A_Run_Mixes_Components_And_Sequences is
      Dir     : constant String := New_Domain;
      A, B    : aliased Crom.Component;
      Sensor  : Crom.Component;
      Of_A    : Crom.Activities.Activity;
      Of_B    : Crom.Activities.Activity;
      Rt      : aliased Crom.Activities.Sequence;
      Steps   : aliased Counts;
      None    : Crom.Activities.Port_Set;
      Reports : Crom.Activities.Report_List (1 .. 4);
   begin
      Create (A, Dir, "mixed_a");
      Create (B, Dir, "mixed_b");
      Create (Sensor, Dir, "mixed_sensor");
      Of_A.Create (A, "main", Every (0.005, 3), None, Steps'Access);
      Of_B.Create (B, "main", Every (0.005, 30), None, Steps'Access);
      Rt.Create ("rt", Every (0.005, 30));
      Rt.Add (Sensor, None, Steps'Access);
      Crom.Activities.Run
        (Crom.Activities.Component_List'(A'Unchecked_Access, B'Unchecked_Access),
         Crom.Activities.Sequence_List'(1 => Rt'Unchecked_Access), Reports);
      Check (To_String (Reports (1).Name) = "/mixed_a:main", "first the activities of the components: "
             & To_String (Reports (1).Name));
      Check (To_String (Reports (2).Name) = "/mixed_b:main", "in order: " & To_String (Reports (2).Name));
      Check (Index (Reports (3).Name, "rt") > 0, "then the sequences: " & To_String (Reports (3).Name));
      Check (Reports (1).Reason = Crom.By_Max_Cycles and then Reports (2).Reason = Crom.By_Together,
             "all ran, until one ended");
   end A_Run_Mixes_Components_And_Sequences;

   procedure T77 is new Test (A_Run_Mixes_Components_And_Sequences);

   procedure T67 is new Test (What_Wakes_An_Activity_And_Its_Rate);
   procedure T68 is new Test (A_Single_Goal_Server_Is_A_Port);

   --  D-174: a declared schedule is one cycle, its component's, which makes its transitions
   --  between its steps; alone in its run it keeps its place in an order.

   type Placed_Steps is new Crom.Activities.Step_Handler with record
      Status  : Unbounded_String;
      Runs    : Natural := 0;
      Off     : Long_Long_Integer := 0;
      Pages   : Natural := 0;
      Task_Of : Ada.Task_Identification.Task_Id := Ada.Task_Identification.Null_Task_Id;
   end record;

   overriding procedure On_Step (H : in out Placed_Steps; C : in out Crom.Cycle);

   --  The monotonic clock of the machine, in nanoseconds.
   function Monotonic_Ns return Long_Long_Integer is
      Seconds : Ada.Real_Time.Seconds_Count;
      Rest    : Ada.Real_Time.Time_Span;
   begin
      Ada.Real_Time.Split (Ada.Real_Time.Clock, Seconds, Rest);
      return Long_Long_Integer (Seconds) * 1_000_000_000
        + Long_Long_Integer (Ada.Real_Time.To_Duration (Rest) * 1_000_000_000);
   end Monotonic_Ns;

   --  How far past +7 ms in its period of 20 ms an instant is, the nearer way round.
   function Off_Place (At_Ns : Long_Long_Integer) return Long_Long_Integer is
      Past : constant Long_Long_Integer := (At_Ns - 7_000_000) mod 20_000_000;
   begin
      return Long_Long_Integer'Min (Past, 20_000_000 - Past);
   end Off_Place;

   overriding procedure On_Step (H : in out Placed_Steps; C : in out Crom.Cycle) is
      Due   : constant Long_Long_Integer := Monotonic_Ns - Long_Long_Integer (Crom.Late (C) * 1_000_000_000);
      Found : Ada.Directories.Search_Type;
      Item  : Ada.Directories.Directory_Entry_Type;
      Pages : Natural := 0;
   begin
      H.Runs := H.Runs + 1;
      H.Off := Long_Long_Integer'Max (H.Off, Off_Place (Due));
      H.Task_Of := Ada.Task_Identification.Current_Task;
      Ada.Directories.Start_Search (Found, To_String (H.Status), "*.status");
      while Ada.Directories.More_Entries (Found) loop
         Ada.Directories.Get_Next_Entry (Found, Item);
         Pages := Pages + 1;
      end loop;
      Ada.Directories.End_Search (Found);
      H.Pages := Natural'Max (H.Pages, Pages);
   end On_Step;

   type Placed_Code is new Crom.Transition_Handler with record
      Said    : Unbounded_String;
      Task_Of : Ada.Task_Identification.Task_Id := Ada.Task_Identification.Null_Task_Id;
      Mixed   : Boolean := False;
   end record;

   overriding function On_Transition (H : in out Placed_Code; T : Crom.Transition) return Boolean;

   overriding function On_Transition (H : in out Placed_Code; T : Crom.Transition) return Boolean is
      use type Ada.Task_Identification.Task_Id;
   begin
      Append (H.Said, Crom.Transition'Image (T) & " ");
      if H.Task_Of /= Ada.Task_Identification.Null_Task_Id and then H.Task_Of /= Ada.Task_Identification.Current_Task
      then
         H.Mixed := True;
      end if;
      H.Task_Of := Ada.Task_Identification.Current_Task;
      return True;
   end On_Transition;

   procedure A_Declared_Schedule_Is_One_Cycle_In_Its_Place is
      use type Ada.Task_Identification.Task_Id;
      Dir    : constant String := New_Domain;
      Placed : aliased Crom.Component;
      Own    : aliased Crom.Activities.Activity;
      Steps  : aliased Placed_Steps;
      Code   : aliased Placed_Code;
      None   : Crom.Activities.Port_Set;
      Report : Crom.Run_Report;
      Table  : Ada.Text_IO.File_Type;
      Tab    : constant Character := Character'Val (9);
      When_It_Runs : constant Crom.Schedule := Every (0.05, Max_Cycles => 10);
   begin
      --  An order of one place, at +7 ms of 20 ms, as `crom schedule set` writes it.
      Ada.Directories.Create_Path (Dir);
      Ada.Text_IO.Create (Table, Ada.Text_IO.Out_File, Dir & "/.schedule");
      Ada.Text_IO.Put_Line (Table, "crom-schedule" & Tab & "1");
      Ada.Text_IO.Put_Line
        (Table, "order" & Tab & "c" & Tab & "0" & Tab & "/placed" & Tab & "20000000" & Tab & "7000000");
      Ada.Text_IO.Close (Table);
      Create (Placed, Dir, "placed");
      Crom.Set_On_Transition (Placed, Code'Unchecked_Access);
      Steps.Status := To_Unbounded_String (Dir & "/status");
      Own.Set_Schedule (Placed, When_It_Runs, None, Steps'Access);
      --  Half a period away from its place when it starts.
      delay Duration ((30_000_000 - (Monotonic_Ns - 7_000_000) mod 20_000_000) mod 20_000_000) / 1_000_000_000;
      Crom.Activities.Run (Placed, Report);
      Check (Report.Steps = 10, "ten steps:" & Interfaces.Unsigned_64'Image (Report.Steps));
      --  Each cycle due at its place, give or take the time between its start and its step.
      Check (Steps.Off < 1_000_000, "at its place, worst" & Long_Long_Integer'Image (Steps.Off) & " ns away");
      --  One page while it ran: the component's, no cycle that only drives it.
      Check (Steps.Pages = 1, "one page:" & Natural'Image (Steps.Pages));
      --  Its transitions made by its own cycle, in the task of its steps.
      Check (To_String (Code.Said) = "CONFIGURE ACTIVATE ", "its transitions: " & To_String (Code.Said));
      Check (not Code.Mixed and then Code.Task_Of = Steps.Task_Of, "transitions in the task of its steps");
   end A_Declared_Schedule_Is_One_Cycle_In_Its_Place;

   procedure T78 is new Test (A_Declared_Schedule_Is_One_Cycle_In_Its_Place);
   procedure T79 is new Test (A_Step_On_Requests_With_At_Most_Waits_For_Its_Gap);

begin
   --  Our own directory in shared memory, removed at the end.
   Root :=
     To_Unbounded_String
       ("/dev/shm/crom-ada-test-" & Ada.Strings.Fixed.Trim (Interfaces.C.int'Image (Getpid), Ada.Strings.Left));
   Ada.Directories.Create_Path (To_String (Root));
   T1 ("set then get");
   T2 ("values outlive their writer");
   T3 ("several writers and drain");
   T4 ("waiting");
   T5 ("remapping");
   T6 ("failures are exceptions");
   T7 ("a bad message is reported once");
   T8 ("images travel whole");
   T9 ("closing and lifetime");
   T10 ("rates");
   T11 ("numbers that are not numbers");
   T12 ("schedules that make no sense are refused");
   T13 ("the step runs on a picture of its inputs");
   T14 ("a step never sees a stale input");
   T15 ("stopping, deadlines and exceptions");
   T16 ("a request to shut down ends the run");
   T17 ("real time when asked for");
   T18 ("stretches of a step with a name");
   T19 ("messages for people and kept messages");
   T20 ("a group runs the code of each member in order");
   T21 ("components are rewired from outside");
   T22 ("reactions to missed deadlines and stale inputs");
   T23 ("activities, sequences, shared values and mailboxes");
   T24 ("outputs belong to their activity and exceptions leave run");
   T25 ("shared values and mailboxes say what does not fit");
   T26 ("time follows the rules of the core");
   T27 ("the modes of the system from a program");
   T28 ("only what is checked is read");
   T29 ("records are laid out as the header says");
   T30 ("a guarded state is shared by the activities declared only");
   T31 ("other components are seen and asked");
   T32 ("activities of the process, without a component");
   T33 ("services say what they cannot do");
   T33b ("servers wait for requests");
   T34 ("parameters keep their type and limits");
   T35 ("actions say what they cannot do");
   T36 ("the answers of crom, as their json");
   T37 ("generic ports carry bytes");
   T38 ("installed types and their definitions");
   T39 ("the clock from outside");
   T40 ("a message is good for what its writer says");
   T41 ("the whole configuration is read and frozen");
   T42 ("a program configures itself again in one run");
   T43 ("work that fails ends the run");
   T43b ("work waited for in quiet");
   T43c ("reads in quiet withhold cycles and hold none");
   T44 ("rates are asked and triggers raised");
   T45 ("triggers that cannot work are refused");
   T45b ("a stage on a trigger by data runs as soon as data comes");
   T45c ("a stage on a trigger on inputs it does not own runs as soon as data comes");
   T46 ("a step sees what was counted so far");
   T47 ("a family of guarded states is declared");
   T48 ("a view of the system is asked in a step");
   T49 ("the schedule says whether the lifecycle services are offered");
   T50 ("an activity runs on new data, without a clock");
   T51 ("activities of a component share its triggers");
   T52 ("an activity runs in the calling task when it says so");
   T53 ("several components run, each from its state");
   T54 ("an activity answers requests as they come");
   T55 ("a run of one step follows its component");
   T56 ("servers answer what they can");
   T57 ("a single-goal server takes the first goal wanted");
   T58 ("a goals server pursues several");
   T59 ("values are shared without a copy");
   T60 ("the core checks what the binding did");
   T61 ("a value is accepted whole, or not at all");
   T62 ("by hand before the run with its own code; the words of the core; frames in an activity");
   T63 ("every kind of value moves as tf2 moves it");
   T64 ("stamped values, velocities, and a view of the frames per activity");
   T65 ("a component says how it runs");
   T66 ("a loss is never silent, and the core checks what a cycle with a contract accepts");
   T67 ("what wakes an activity, its rate, a chain step on requests, Run on its inputs");
   T68 ("a single-goal server is a port");
   T69 ("a real-time input reads a writer that grows bounded, unless it asks for wait-free reads");
   T70 ("an activity wakes on inputs it does not own; generic inputs are ports");
   T71 ("an ask is told the news of its goal");
   T72 ("a report carries the name of what ran");
   T73 ("a priority given is the one used, and checked with the offset");
   T74 ("offsets stagger activities of one rate");
   T75 ("a mailbox end is declared empty, given later, and wakes an activity");
   T76 ("ports, inputs and triggers are found when the run starts, whatever the order");
   T77 ("a run mixes components and sequences");
   T78 ("a declared schedule is one cycle, in its place in an order");
   T79 ("a step on requests with At_Most waits for its gap, not for its clock");
   T80 ("transitions by hand in quiet run the code of the component");
   Ada.Directories.Delete_Tree (To_String (Root));
   if Failures = 0 then
      Ada.Text_IO.Put_Line ("ok");
   else
      Ada.Text_IO.Put_Line (Natural'Image (Failures) & " failures");
      Ada.Command_Line.Set_Exit_Status (1);
   end if;
end Test_Api;
