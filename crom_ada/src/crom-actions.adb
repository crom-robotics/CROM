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

with Ada.Streams;
with Interfaces.C;
with Crom.C;
with Crom.Glue;

package body Crom.Actions is

   use type System.Address;
   use type Interfaces.C.unsigned_char;
   use type Interfaces.Integer_32;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;
   function Checked (Handle : System.Address; What : String) return System.Address renames Crom.Glue.Checked;

   function Goal_Bytes is new Crom.Glue.Encoded (Goal, Encode_Goal);
   function Result_Bytes is new Crom.Glue.Encoded (Result, Encode_Result);
   function Feedback_Bytes is new Crom.Glue.Encoded (Feedback, Encode_Feedback);
   procedure Goal_Of is new Crom.Glue.Decoded (Goal, Decode_Goal);
   procedure Result_Of is new Crom.Glue.Decoded (Result, Decode_Result);
   procedure Feedback_Of is new Crom.Glue.Decoded (Feedback, Decode_Feedback);

   --  The codes of the C interface (CROM_GOAL_*, CROM_BUSY_*).
   Codes : constant array (Goal_Status) of Interfaces.Integer_32 := (Succeeded => 4, Canceled => 5, Aborted => 6);
   Busy_Codes : constant array (When_Busy) of Interfaces.Integer_32 := (Replace => 0, Queue => 1, Reject => 2);

   function Status_Of (Code : Interfaces.Integer_32) return Goal_Status is
   begin
      for S in Goal_Status loop
         if Codes (S) = Code then
            return S;
         end if;
      end loop;
      raise Internal_Error with "a goal ended in a way this binding does not know:" & Interfaces.Integer_32'Image (Code);
   end Status_Of;

   ----------------
   -- A server --
   ----------------

   procedure Serve (S : in out Server; C : in out Component'Class; Name : String; Opt : Options := Default_Options) is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := Crom.Glue.To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Serve_Action
              (Handle_Of (C), To_C (Name, "the name of the action"), Interfaces.C.To_C (Type_Name), C_Opt'Access,
               Handle'Access)));
      Close (S);
      S.Handle := Handle;
      --  crom_port_kind_t: a server of one goal at a time.
      S.Kind := 8;
   end Serve;

   procedure Set_When_Busy (S : in out Server; Busy : When_Busy) is
   begin
      Check (Integer (Crom.C.Action_Server_When_Busy (Checked (S.Handle, "action server"), Busy_Codes (Busy))));
   end Set_When_Busy;

   procedure Poll (S : in out Server) is
   begin
      Check (Integer (Crom.C.Action_Server_Poll (Checked (S.Handle, "action server"))));
   end Poll;

   procedure Offer (S : in out Server; G : out Goal; Available : out Boolean) is
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Action_Server_Offer (Checked (S.Handle, "action server"), Data'Access, Len'Access, Is_One'Access)));
      Available := Is_One /= 0;
      if Available then
         Goal_Of (Data, Len, G);
      end if;
   end Offer;

   procedure Decide (S : in out Server; Take : Boolean) is
   begin
      Check
        (Integer
           (Crom.C.Action_Server_Decide (Checked (S.Handle, "action server"), Interfaces.C.unsigned_char (Boolean'Pos (Take)))));
   end Decide;

   --  The loop is the core's (crom_action_server_accept, D-163).
   function Accept_Next (S : in out Server) return Boolean is
   begin
      Poll (S);
      return Crom.Glue.Accept_Goal (Checked (S.Handle, "action server"), null);
   end Accept_Next;

   procedure Decide_All (S : in out Server) is
      type Code is new Crom.Glue.Decide_Code with null record;

      overriding function Decide
        (C : in out Code; Data : System.Address; Len : Interfaces.C.size_t; Take : out Boolean)
         return Interfaces.C.int;

      overriding function Decide
        (C : in out Code; Data : System.Address; Len : Interfaces.C.size_t; Take : out Boolean)
         return Interfaces.C.int
      is
         G : Goal;
      begin
         Take := False;
         begin
            Goal_Of (Data, Len, G);
         exception
            when Error : others =>
               Crom.Glue.Keep (C, Error);
               return Crom.Glue.Status_Message;
         end;
         Take := Wanted (G);
         return 0;
      end Decide;

      Deciding : aliased Code;
      Ignored  : Boolean;
   begin
      Poll (S);
      Ignored := Crom.Glue.Accept_Goal (Checked (S.Handle, "action server"), Deciding'Access);
   end Decide_All;

   procedure Current (S : in out Server; G : out Goal; Available : out Boolean; Started : out Boolean) is
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
      Is_New : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Action_Server_Goal
              (Checked (S.Handle, "action server"), Data'Access, Len'Access, Is_One'Access, Is_New'Access)));
      Available := Is_One /= 0;
      Started := Available and then Is_New /= 0;
      if Available then
         Goal_Of (Data, Len, G);
      end if;
   end Current;

   function Stop_Requested (S : in out Server) return Boolean is
      Asked : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Action_Server_Stop_Requested (Checked (S.Handle, "action server"), Asked'Access)));
      return Asked /= 0;
   end Stop_Requested;

   procedure Send_Feedback (S : in out Server; F : Feedback) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Feedback_Bytes (F);
   begin
      Check
        (Integer
           (Crom.C.Action_Server_Feedback
              (Checked (S.Handle, "action server"), Bytes'Address, Interfaces.C.size_t (Bytes'Length))));
   end Send_Feedback;

   procedure Finish (S : in out Server; Status : Goal_Status; R : Result) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Result_Bytes (R);
   begin
      Check
        (Integer
           (Crom.C.Action_Server_Finish
              (Checked (S.Handle, "action server"), Codes (Status), Bytes'Address,
               Interfaces.C.size_t (Bytes'Length))));
   end Finish;

   procedure Close (S : in out Server) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      S.Kind := 0;
      if Handle /= System.Null_Address then
         Crom.C.Action_Server_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (S : in out Server) is
   begin
      Close (S);
   end Finalize;

   ------------------------------------------
   -- A server of several goals at once --
   ------------------------------------------

   function To_C (Id : Goal_Id) return Crom.C.Goal_Id is
      Made : Crom.C.Goal_Id;
   begin
      for K in Id'Range loop
         Made (K) := Id (K);
      end loop;
      return Made;
   end To_C;

   function To_Id (C_Id : Crom.C.Goal_Id) return Goal_Id is
      Made : Goal_Id;
   begin
      for K in Made'Range loop
         Made (K) := C_Id (K);
      end loop;
      return Made;
   end To_Id;

   procedure Serve
     (S : in out Goals_Server; C : in out Component'Class; Name : String; Opt : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := Crom.Glue.To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Serve_Action_Goals
              (Handle_Of (C), To_C (Name, "the name of the action"), Interfaces.C.To_C (Type_Name), C_Opt'Access,
               Handle'Access)));
      Close (S);
      S.Handle := Handle;
      --  crom_port_kind_t: a server of several goals.
      S.Kind := 9;
   end Serve;

   procedure Poll (S : in out Goals_Server) is
   begin
      Check (Integer (Crom.C.Goals_Server_Poll (Checked (S.Handle, "goals server"))));
   end Poll;

   procedure Decide (S : in out Goals_Server; Id : Goal_Id; Take : Boolean) is
      Given : aliased constant Crom.C.Goal_Id := To_C (Id);
   begin
      Check
        (Integer
           (Crom.C.Goals_Server_Decide
              (Checked (S.Handle, "goals server"), Given'Access, Interfaces.C.unsigned_char (Boolean'Pos (Take)))));
   end Decide;

   procedure Take_Goal (S : in out Goals_Server; Id : out Goal_Id; G : out Goal; Available : out Boolean) is
      Taken  : aliased Crom.C.Goal_Id := (others => 0);
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Goals_Server_Take_Goal
              (Checked (S.Handle, "goals server"), Taken'Access, Data'Access, Len'Access, Is_One'Access)));
      Available := Is_One /= 0;
      Id := To_Id (Taken);
      if Available then
         begin
            Goal_Of (Data, Len, G);
         exception
            when others =>
               Decide (S, Id, False);
               raise;
         end;
      end if;
   end Take_Goal;

   function Status (S : in out Goals_Server; Id : Goal_Id) return Goal_State is
      Given : aliased constant Crom.C.Goal_Id := To_C (Id);
      Code  : aliased Interfaces.Integer_32 := 0;
   begin
      Check (Integer (Crom.C.Goals_Server_Status (Checked (S.Handle, "goals server"), Given'Access, Code'Access)));
      if Code not in 0 .. 3 then
         raise Internal_Error with "a goal is where this binding does not know:" & Interfaces.Integer_32'Image (Code);
      end if;
      return Goal_State'Val (Integer (Code));
   end Status;

   procedure Take_Cancel (S : in out Goals_Server; Id : out Goal_Id; Available : out Boolean) is
      Taken  : aliased Crom.C.Goal_Id := (others => 0);
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer (Crom.C.Goals_Server_Take_Cancel (Checked (S.Handle, "goals server"), Taken'Access, Is_One'Access)));
      Available := Is_One /= 0;
      Id := To_Id (Taken);
   end Take_Cancel;

   function Pursued (S : in out Goals_Server) return Goal_Id_List is
      Count : aliased Interfaces.C.size_t := 0;
   begin
      Check
        (Integer
           (Crom.C.Goals_Server_Pursued (Checked (S.Handle, "goals server"), System.Null_Address, 0, Count'Access)));
      declare
         type C_Ids is array (Positive range <>) of aliased Crom.C.Goal_Id with Convention => C;
         Ids : C_Ids (1 .. Natural (Count) + 1) := (others => (others => 0));
      begin
         Check
           (Integer
              (Crom.C.Goals_Server_Pursued
                 (S.Handle, Ids (1)'Address, Interfaces.C.size_t (Ids'Length), Count'Access)));
         return List : Goal_Id_List (1 .. Natural (Interfaces.C.size_t'Min (Count, Interfaces.C.size_t (Ids'Length)))) do
            for K in List'Range loop
               List (K) := To_Id (Ids (K));
            end loop;
         end return;
      end;
   end Pursued;

   procedure Send_Feedback (S : in out Goals_Server; Id : Goal_Id; F : Feedback) is
      Given : aliased constant Crom.C.Goal_Id := To_C (Id);
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Feedback_Bytes (F);
   begin
      Check
        (Integer
           (Crom.C.Goals_Server_Feedback
              (Checked (S.Handle, "goals server"), Given'Access, Bytes'Address, Interfaces.C.size_t (Bytes'Length))));
   end Send_Feedback;

   procedure Finish (S : in out Goals_Server; Id : Goal_Id; Status : Goal_Status; R : Result) is
      Given : aliased constant Crom.C.Goal_Id := To_C (Id);
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Result_Bytes (R);
   begin
      Check
        (Integer
           (Crom.C.Goals_Server_Finish
              (Checked (S.Handle, "goals server"), Given'Access, Codes (Status), Bytes'Address,
               Interfaces.C.size_t (Bytes'Length))));
   end Finish;

   procedure Close (S : in out Goals_Server) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      S.Kind := 0;
      if Handle /= System.Null_Address then
         Crom.C.Goals_Server_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (S : in out Goals_Server) is
   begin
      Close (S);
   end Finalize;

   ----------------
   -- A client --
   ----------------

   procedure Connect
     (Cl : in out Client; C : in out Component'Class; Name : String; Opt : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := Crom.Glue.To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Action_Client_Create
              (Handle_Of (C), To_C (Name, "the name of the action"), Interfaces.C.To_C (Type_Name), C_Opt'Access,
               Handle'Access)));
      Close (Cl);
      Cl.Handle := Handle;
   end Connect;

   function Ready (Cl : in out Client) return Boolean is
      Is_Ready : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Action_Client_Ready (Checked (Cl.Handle, "action client"), Is_Ready'Access)));
      return Is_Ready /= 0;
   end Ready;

   procedure Send (Cl : in out Client; G : Goal) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Goal_Bytes (G);
   begin
      Check
        (Integer
           (Crom.C.Action_Client_Send
              (Checked (Cl.Handle, "action client"), Bytes'Address, Interfaces.C.size_t (Bytes'Length))));
   end Send;

   procedure Next_Feedback
     (Cl : in out Client; F : out Feedback; Available : out Boolean; Latest : Boolean := True)
   is
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Action_Client_Feedback
              (Checked (Cl.Handle, "action client"), Interfaces.C.unsigned_char (Boolean'Pos (Latest)), Data'Access,
               Len'Access, Is_One'Access)));
      Available := Is_One /= 0;
      if Available then
         Feedback_Of (Data, Len, F);
      end if;
   end Next_Feedback;

   procedure Outcome (Cl : in out Client; Status : out Goal_Status; R : out Result; Available : out Boolean) is
      Code   : aliased Interfaces.Integer_32 := 0;
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Action_Client_Result
              (Checked (Cl.Handle, "action client"), Code'Access, Data'Access, Len'Access, Is_One'Access)));
      Available := Is_One /= 0;
      Status := Aborted;
      if Available then
         Status := Status_Of (Code);
         Result_Of (Data, Len, R);
      end if;
   end Outcome;

   function Busy (Cl : in out Client) return Boolean is
      Is_Busy : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Action_Client_Busy (Checked (Cl.Handle, "action client"), Is_Busy'Access)));
      return Is_Busy /= 0;
   end Busy;

   procedure Stop (Cl : in out Client) is
   begin
      Check (Integer (Crom.C.Action_Client_Stop (Checked (Cl.Handle, "action client"))));
   end Stop;

   function Wait (Cl : in out Client; Timeout : Duration) return Boolean is
      Happened : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Action_Client_Wait (Checked (Cl.Handle, "action client"), Crom.C.To_Ns (Timeout), Happened'Access)));
      return Happened /= 0;
   end Wait;

   procedure Ask (Cl : in out Client; G : Goal; Status : out Goal_Status; R : out Result) is
   begin
      Ask (Cl, G, Action_Timeout, Status, R);
   end Ask;

   procedure Ask (Cl : in out Client; G : Goal; Timeout : Duration; Status : out Goal_Status; R : out Result) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Goal_Bytes (G);
      Code  : aliased Interfaces.Integer_32 := 0;
      Data  : aliased System.Address := System.Null_Address;
      Len   : aliased Interfaces.C.size_t := 0;
   begin
      Check
        (Integer
           (Crom.C.Action_Client_Ask
              (Checked (Cl.Handle, "action client"), Bytes'Address, Interfaces.C.size_t (Bytes'Length),
               Crom.C.To_Ns (Timeout), System.Null_Address, System.Null_Address, Code'Access, Data'Access,
               Len'Access, System.Null_Address)));
      Status := Status_Of (Code);
      Result_Of (Data, Len, R);
   end Ask;

   procedure Ask_With_News
     (Cl : in out Client; G : Goal; Timeout : Duration; Status : out Goal_Status; R : out Result)
   is
      type Told is new Crom.Glue.News_Code with null record;
      overriding procedure Heard (Code : in out Told; Data : System.Address; Len : Interfaces.C.size_t);
      overriding procedure Heard (Code : in out Told; Data : System.Address; Len : Interfaces.C.size_t) is
         pragma Unreferenced (Code);
         F : Feedback;
      begin
         Feedback_Of (Data, Len, F);
         News (F);
      end Heard;
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Goal_Bytes (G);
      Code  : aliased Interfaces.Integer_32 := 0;
      Data  : aliased System.Address := System.Null_Address;
      Len   : aliased Interfaces.C.size_t := 0;
      Heard_All : Told;
      Asked : constant Interfaces.C.int :=
        Crom.Glue.Ask_With_News
          (Checked (Cl.Handle, "action client"), Bytes'Address, Interfaces.C.size_t (Bytes'Length),
           Crom.C.To_Ns (Timeout), Heard_All, Code'Access, Data'Access, Len'Access);
   begin
      Crom.Glue.Reraise (Heard_All);
      Check (Integer (Asked));
      Status := Status_Of (Code);
      Result_Of (Data, Len, R);
   end Ask_With_News;

   procedure Close (Cl : in out Client) is
      Handle : constant System.Address := Cl.Handle;
   begin
      Cl.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Action_Client_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (Cl : in out Client) is
   begin
      Close (Cl);
   end Finalize;

end Crom.Actions;
