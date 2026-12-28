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

--  The C interface of CROM (libcrom_c), declaration by declaration. See crom/crom.h.

with Interfaces.C;
with System;
with Interfaces.C.Strings;

private package Crom.C is

   --  A list the library gives, copied: stepped by the size of its first (Aud-23), which may
   --  be larger than the record this binding knows.
   generic
      type Element is private;
      type List is array (Positive range <>) of Element;
   function Listed (First : System.Address; Count : Natural) return List;

   use Interfaces;
   use Interfaces.C;

   --  Nanoseconds of a duration for the C interface, never overflowing (a billion seconds and
   --  more is CROM_WAIT_FOREVER). A negative one goes as it is: what it means, the core says.
   function To_Ns (D : Duration) return Integer_64 is
     (if Long_Float (D) >= 1.0E9 then Integer_64'Last
      elsif Long_Float (D) <= -1.0E9 then Integer_64'First
      else Integer_64 (Long_Float (D) * 1.0E9));

   --  Its size in bytes, set when one is made (Aud-23).
   function Options_Size return size_t;

   type Options is record
      Size : size_t := Options_Size;
      Capacity        : size_t;
      Max_Readers     : Unsigned_32;
      Depth           : Unsigned_32;
      Reliable        : unsigned_char;
      Transient_Local : unsigned_char;
      Local           : unsigned_char;
      History         : Unsigned_32;
      Wait_Free       : Unsigned_32;
      Fixed           : unsigned_char;
      Integrity       : unsigned_char;
      Valid_For_Ns    : Unsigned_64;
      --  For an input of a real-time cycle: reads only writers that help it (1.14, D-177).
      Wait_Free_Reads : unsigned_char;
   end record
     with Convention => C;

   function Options_Default (O : access Options) return int
     with Import, Convention => C, External_Name => "crom_options_default";

   --  Its size in bytes, set when one is made (Aud-23).
   function Sample_Info_Size return size_t;

   type Sample_Info is record
      Size : size_t := Sample_Info_Size;
      Seq      : Unsigned_64;
      Stamp_Ns : Integer_64;
      Writer   : Unsigned_64;
      --  What the input was bound to when it gave it (1.14, D-166).
      Generation : Unsigned_64;
      --  Messages of the same writer lost just before it (1.14, D-171).
      Lost : Unsigned_64;
   end record
     with Convention => C;

   type Fill_Fn is access function
     (Buffer : System.Address; Capacity : size_t; User : System.Address) return Integer_64
     with Convention => C;

   type Sample_Fn is access procedure
     (Data : System.Address; Len : size_t; Info : access constant Sample_Info; User : System.Address)
     with Convention => C;

   function Abi_Major return unsigned
     with Import, Convention => C, External_Name => "crom_abi_major";
   function Abi_Minor return unsigned
     with Import, Convention => C, External_Name => "crom_abi_minor";

   function Last_Error return Strings.chars_ptr
     with Import, Convention => C, External_Name => "crom_last_error";

   function CDR_Text (Data : System.Address; Size : size_t; Characters : access size_t) return int
     with Import, Convention => C, External_Name => "crom_cdr_text";

   function Component_Create
     (Name : char_array; Node_Namespace : char_array; Component : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_create";

   function Component_Create_In
     (Name           : char_array;
      Node_Namespace : char_array;
      Domain_Id      : Unsigned_32;
      Shm_Dir        : System.Address;
      Component      : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_create_in";

   procedure Component_Destroy (Component : System.Address)
     with Import, Convention => C, External_Name => "crom_component_destroy";

   type Transition_Fn is access function (Context : System.Address; Transition : Integer_32) return C_bool
     with Convention => C;

   function Component_Follow (Component : System.Address; Leader : System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_follow";

   function Component_Follow_With
     (Component     : System.Address;
      Leader        : System.Address;
      On_Transition : Transition_Fn;
      Context       : System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_follow_with";

   function Component_Transition
     (Component     : System.Address;
      Transition    : Integer_32;
      On_Transition : Transition_Fn;
      Context       : System.Address;
      Made          : access C_bool) return int
     with Import, Convention => C, External_Name => "crom_component_transition";

   --  (1.4) Work with no step in progress (D-147). Free_Context: null, none.
   type Quiet_Fn is access function (Context : System.Address) return int with Convention => C;

   function Component_When_Quiet
     (Component    : System.Address;
      Work         : Quiet_Fn;
      Free_Context : System.Address;
      Context      : System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_when_quiet";

   --  (1.14) Work with no step in progress, waited for (D-180): its status.
   function Component_In_Quiet
     (Component  : System.Address;
      Work       : Quiet_Fn;
      Context    : System.Address;
      Timeout_Ns : Integer_64) return int
     with Import, Convention => C, External_Name => "crom_component_in_quiet";

   function Component_State (Component : System.Address; State : access Integer_32) return int
     with Import, Convention => C, External_Name => "crom_component_state";

   function Component_Mode_Epoch (Component : System.Address) return Unsigned_32
     with Import, Convention => C, External_Name => "crom_component_mode_epoch";

   function Connect_In
     (Component : System.Address;
      Topic     : char_array;
      Ros_Type  : char_array;
      Opts      : access constant Options;
      Input     : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_connect_in";

   function Connect_Out
     (Component : System.Address;
      Topic     : char_array;
      Ros_Type  : char_array;
      Opts      : access constant Options;
      Output    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_connect_out";

   procedure In_Destroy (Input : System.Address)
     with Import, Convention => C, External_Name => "crom_in_destroy";

   procedure Out_Destroy (Output : System.Address)
     with Import, Convention => C, External_Name => "crom_out_destroy";

   function In_Topic (Input : System.Address) return Strings.chars_ptr
     with Import, Convention => C, External_Name => "crom_in_topic";

   function Out_Topic (Output : System.Address) return Strings.chars_ptr
     with Import, Convention => C, External_Name => "crom_out_topic";

   function In_Updated (Input : System.Address; Updated : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_in_updated";

   function Rate_Create_Hz (Hz : double; Rate : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_rate_create_hz";
   function Rate_Sleep (Rate : System.Address) return int
     with Import, Convention => C, External_Name => "crom_rate_sleep";
   function Rate_Missed (Rate : System.Address) return Unsigned_64
     with Import, Convention => C, External_Name => "crom_rate_missed";
   procedure Rate_Destroy (Rate : System.Address)
     with Import, Convention => C, External_Name => "crom_rate_destroy";
   function Throttle_Create (Period_Ns : Integer_64; Throttle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_throttle_create";
   --  A C bool, read as a byte.
   function Throttle_Allow (Throttle : System.Address) return unsigned_char
     with Import, Convention => C, External_Name => "crom_throttle_allow";
   procedure Throttle_Destroy (Throttle : System.Address)
     with Import, Convention => C, External_Name => "crom_throttle_destroy";

   function In_Age
     (Input : System.Address; Age_Ns : access Integer_64; Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_in_age";

   function In_Wait
     (Input : System.Address; Timeout_Ns : Integer_64; Updated : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_in_wait";

   function In_Fresh (Input : System.Address; Max_Age_Ns : Integer_64; Fresh : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_in_fresh";

   function In_Expired (Input : System.Address; Expired : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_in_expired";

   function In_Take
     (Input     : System.Address;
      Data      : access System.Address;
      Len       : access size_t;
      Info      : access Sample_Info;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_in_take";

   function In_Drain
     (Input : System.Address; Receive : Sample_Fn; User : System.Address; Count : access size_t)
      return int
     with Import, Convention => C, External_Name => "crom_in_drain";

   --  Ends what crom_in_take handed out (refusing it if Refuse), and what the input holds (1.14).
   function In_Settle
     (Input : System.Address; Refuse : unsigned_char; Info : access Sample_Info; Available : access unsigned_char)
      return int
     with Import, Convention => C, External_Name => "crom_in_settle";

   --  How long something lasts, from seconds, judged by the core (1.14, D-166).
   function Duration_Ns (Seconds : double; What : char_array; Ns : access Integer_64) return int
     with Import, Convention => C, External_Name => "crom_duration_ns";

   function In_Remap
     (Input : System.Address; Topic : char_array; Wait_Ns : Integer_64; Switched : access unsigned_char)
      return int
     with Import, Convention => C, External_Name => "crom_in_remap";

   function In_Has_Writer (Input : System.Address) return unsigned_char
     with Import, Convention => C, External_Name => "crom_in_has_writer";

   function In_Writers (Input : System.Address) return size_t
     with Import, Convention => C, External_Name => "crom_in_writers";

   --  (1.14, D-166) The state of an input, as the core keeps it.
   function In_Refused (Input : System.Address) return Unsigned_64
     with Import, Convention => C, External_Name => "crom_in_refused";

   function In_Invalid_Times (Input : System.Address) return Unsigned_64
     with Import, Convention => C, External_Name => "crom_in_invalid_times";

   function In_Lost (Input : System.Address) return Unsigned_64
     with Import, Convention => C, External_Name => "crom_in_lost";

   function In_Busy (Input : System.Address) return Unsigned_64
     with Import, Convention => C, External_Name => "crom_in_busy";

   function In_Max_Age (Input : System.Address) return Integer_64
     with Import, Convention => C, External_Name => "crom_in_max_age";

   function Out_Capacity (Output : System.Address) return size_t
     with Import, Convention => C, External_Name => "crom_out_capacity";

   function Out_Set (Output : System.Address; Data : System.Address; Len : size_t; Seq : access Unsigned_64) return int
     with Import, Convention => C, External_Name => "crom_out_set";

   function Out_Set_With
     (Output : System.Address; Fill : Fill_Fn; User : System.Address; Seq : access Unsigned_64)
      return int
     with Import, Convention => C, External_Name => "crom_out_set_with";

   function Out_Remap (Output : System.Address; Topic : char_array) return int
     with Import, Convention => C, External_Name => "crom_out_remap";

   --  Cycles.

   --  Its size in bytes, set when one is made (Aud-23).
   function Schedule_Size return size_t;

   type Schedule is record
      Size : size_t := Schedule_Size;
      Period_Ns      : Integer_64;
      Deadline_Ns    : Integer_64;
      Max_Cycles     : Unsigned_64;
      Handle_Signals : unsigned_char;
      Pin_Cpu        : unsigned_char;
      Realtime       : Integer_32;
      Cpu            : Unsigned_32;
      Start_State    : Integer_32;
      Managed        : unsigned_char;
      On_Miss        : Integer_32;
      Miss_After     : Unsigned_32;
      Miss_Within    : Unsigned_32;
      On_Stale       : Integer_32;
      Stale_After    : Unsigned_32;
      Budget_Ns      : Integer_64;
      Stuck_After_Ns : Integer_64;
      On_Stuck       : Integer_32;
      On_Daemon_Lost       : Integer_32;
      Daemon_Lost_After_Ns : Integer_64;
      On_Alloc             : Integer_32;
      Lifecycle_Services   : Integer_32;
      --  1.10 (D-161): when it runs besides its clock, and where; at most how often for that.
      Run_Flags            : Unsigned_32;
      At_Most_Ns           : Integer_64;
      --  1.14 (D-179): its real-time priority as given (0: from the deadline), and where its
      --  cycles fall in their period after the origin of the run.
      Priority             : Integer_32;
      Offset_Ns            : Integer_64;
   end record
     with Convention => C;

   Tick_Step       : constant := 0;
   Tick_Stop       : constant := 2;
   Tick_Transition : constant := 3;

   function Cycle_Transition_Done (Cycle : System.Address; Accepted : C_bool) return int
     with Import, Convention => C, External_Name => "crom_cycle_transition_done";

   --  Its size in bytes, set when one is made (Aud-23).
   function Tick_Size return size_t;

   type Tick is record
      Size : size_t := Tick_Size;
      Kind    : Integer_32;
      Stop    : Integer_32;
      Cycle   : Unsigned_64;
      Now_Ns  : Integer_64;
      Late_Ns : Integer_64;
      Time_Reset : Integer_32;
      Mode_Changed : Integer_32;
      Deadline_Misses : Unsigned_64;
      Skipped         : Unsigned_64;
   end record
     with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Run_Report_Size return size_t;

   --  The room for the name of a run report, its NUL included (CROM_RUN_REPORT_NAME_SIZE).
   Run_Report_Name_Size : constant := 256;

   type Run_Report is record
      Size : size_t := Run_Report_Size;
      Stop            : Integer_32;
      Steps           : Unsigned_64;
      Held            : Unsigned_64;
      Deadline_Misses : Unsigned_64;
      Skipped         : Unsigned_64;
      Max_Step_Ns     : Integer_64;
      Max_Late_Ns     : Integer_64;
      Realtime        : Integer_32;
      Budget_Overruns : Unsigned_64;
      Allocations     : Unsigned_64;
      --  1.14 (D-179): what ran, NUL-terminated.
      Name            : char_array (0 .. Run_Report_Name_Size - 1);
      --  1.14 (D-182): cycles given to the life cycle.
      Withheld        : Unsigned_64;
   end record
     with Convention => C;

   --  A report for the core to fill.
   function Empty_Run_Report return Run_Report is
     (Size => Run_Report_Size, Stop => 0, Steps => 0, Held => 0, Deadline_Misses => 0, Skipped => 0,
      Max_Step_Ns => 0, Max_Late_Ns => 0, Realtime => 0, Budget_Overruns => 0, Allocations => 0,
      Name => (others => nul), Withheld => 0);

   function In_Set_Max_Age (Input : System.Address; Max_Age_Ns : Integer_64) return int
     with Import, Convention => C, External_Name => "crom_in_set_max_age";

   function Schedule_Hz (Hz : double; S : access Schedule) return int
     with Import, Convention => C, External_Name => "crom_schedule_hz";

   function Schedule_Every (Period_Ns : Integer_64; S : access Schedule) return int
     with Import, Convention => C, External_Name => "crom_schedule_every";

   function Schedule_Check (S : access Schedule) return int
     with Import, Convention => C, External_Name => "crom_schedule_check";

   function Cycle_Create
     (Component : System.Address; S : access constant Schedule; Cycle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_cycle_create";

   procedure Cycle_Destroy (Cycle : System.Address)
     with Import, Convention => C, External_Name => "crom_cycle_destroy";

   function Cycle_Begin
     (Cycle : System.Address; Inputs : System.Address; Count : size_t; T : access Tick) return int
     with Import, Convention => C, External_Name => "crom_cycle_begin";

   function Cycle_End (Cycle : System.Address; Inputs : System.Address; Count : size_t) return int
     with Import, Convention => C, External_Name => "crom_cycle_end";

   function Cycle_Stop (Cycle : System.Address) return int
     with Import, Convention => C, External_Name => "crom_cycle_stop";

   function Cycle_Report (Cycle : System.Address; Report : access Run_Report) return int
     with Import, Convention => C, External_Name => "crom_cycle_report";

   function Log (Component : System.Address; Level : Integer_32; Message : char_array) return int
     with Import, Convention => C, External_Name => "crom_log";

   function Log_N
     (Component : System.Address; Level : Integer_32; Message : System.Address; Length : size_t)
      return int
     with Import, Convention => C, External_Name => "crom_log_n";

   function Log_Set_Level (Component : System.Address; Level : Integer_32) return int
     with Import, Convention => C, External_Name => "crom_log_set_level";

   function Monotonic_Ns return Unsigned_64
     with Import, Convention => C, External_Name => "crom_monotonic_ns";

   function Cycle_Trace
     (Cycle : System.Address; Name : char_array; Start_Ns : Unsigned_64; End_Ns : Unsigned_64) return int
     with Import, Convention => C, External_Name => "crom_cycle_trace";

   function Now_Ns (Component : System.Address; Now : access Integer_64) return int
     with Import, Convention => C, External_Name => "crom_now_ns";

   --  Services (crom_serve, crom_client_*).
   type Ticket is record
      Client : Unsigned_64;
      Seq    : Unsigned_64;
   end record
     with Convention => C;

   function Serve
     (Component : System.Address; Name : char_array; Service_Type : char_array; Opt : access constant Options;
      Server    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_serve";

   procedure Server_Destroy (Server : System.Address)
     with Import, Convention => C, External_Name => "crom_server_destroy";

   function Server_Take
     (Server    : System.Address; Data : access System.Address; Len : access size_t; T : access Ticket;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_server_take";

   function Server_Reply
     (Server : System.Address; T : access constant Ticket; Data : System.Address; Len : size_t) return int
     with Import, Convention => C, External_Name => "crom_server_reply";

   function Server_Wait (Server : System.Address; Timeout_Ns : Integer_64; Pending : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_server_wait";

   function Server_Lost (Server : System.Address) return Unsigned_64
     with Import, Convention => C, External_Name => "crom_server_lost";

   function Client_Lost (Client : System.Address) return Unsigned_64
     with Import, Convention => C, External_Name => "crom_client_lost";

   function Client_Create
     (Component : System.Address; Name : char_array; Service_Type : char_array; Opt : access constant Options;
      Client    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_client_create";

   procedure Client_Destroy (Client : System.Address)
     with Import, Convention => C, External_Name => "crom_client_destroy";

   function Client_Ready (Client : System.Address; Ready : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_client_ready";

   function Client_Call
     (Client : System.Address; Data : System.Address; Len : size_t; Seq : access Unsigned_64) return int
     with Import, Convention => C, External_Name => "crom_client_call";

   function Client_Answer
     (Client : System.Address; Data : access System.Address; Len : access size_t;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_client_answer";

   function Client_Ask
     (Client : System.Address; Data : System.Address; Len : size_t; Timeout_Ns : Integer_64;
      Answer : access System.Address; Answer_Len : access size_t; Error : System.Address) return int
     with Import, Convention => C, External_Name => "crom_client_ask";

   function Init (Argc : int; Argv : System.Address) return int
     with Import, Convention => C, External_Name => "crom_init";

   function Ok return unsigned_char
     with Import, Convention => C, External_Name => "crom_ok";

   function Service_Timeout return Integer_64
     with Import, Convention => C, External_Name => "crom_service_timeout";

   function Action_Timeout return Integer_64
     with Import, Convention => C, External_Name => "crom_action_timeout";

   function Shutdown (Reason : char_array) return int
     with Import, Convention => C, External_Name => "crom_shutdown";

   function Why (Kind, Signal : access Integer_32; Text : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_why";

   procedure Shutdown_Clear
     with Import, Convention => C, External_Name => "crom_shutdown_clear";

   procedure String_Free (Text : Strings.chars_ptr)
     with Import, Convention => C, External_Name => "crom_string_free";

   --  Activities and chains (D-87).
   type Port is record
      Kind   : Integer_32;
      Handle : System.Address;
   end record
     with Convention => C;

   type Port_Array is array (Positive range <>) of Port with Convention => C;

   type Step_Fn is access function (User : System.Address; Step : System.Address; T : access constant Tick) return int
     with Convention => C;

   --  (1.4) A rate, in cycles per second.
   type Rate_Fn is access function (User : System.Address) return double with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Stage_Size return size_t;

   type Stage is record
      Size : size_t := Stage_Size;
      Component   : System.Address;
      Cycle       : System.Address;
      Period_Ns   : Integer_64;
      Deadline_Ns : Integer_64;
      Start_State : Integer_32;
      Ports       : System.Address;
      Port_Count  : size_t;
      Step        : Step_Fn;
      Transition  : Transition_Fn;
      User        : System.Address;
      Raises           : System.Address;
      Raises_Count     : size_t;
      On               : System.Address;
      On_Count         : size_t;
      At_Most_Every_Ns : Integer_64;
      Rate             : Rate_Fn;
      At_Most_Rate     : Rate_Fn;
      On_New_Data      : C_bool := False;
   end record
     with Convention => C;

   function Chain_Create (Name : char_array; S : access constant Schedule; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_chain_create";

   function Chain_Add (Handle : System.Address; S : access constant Stage) return int
     with Import, Convention => C, External_Name => "crom_chain_add";

   --  (1.14, D-173) As Chain_Add, the step also woken by requests to its servers.
   function Chain_Add_On_Request (Handle : System.Address; S : access constant Stage) return int
     with Import, Convention => C, External_Name => "crom_chain_add_on_request";

   --  (1.2) A trigger of a chain (D-144).
   function Chain_Trigger (Handle : System.Address; Name : char_array; Trigger : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_chain_trigger";

   function Trigger_Raise (Trigger : System.Address) return int
     with Import, Convention => C, External_Name => "crom_trigger_raise";

   --  (1.9) A trigger by data of a chain, and what it says in a step (D-156).
   function Chain_Trigger_On
     (Handle : System.Address;
      Name    : char_array;
      Topics  : System.Address;
      Count   : size_t;
      Trigger : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_chain_trigger_on";

   --  (1.11) The same, on what some inputs read, following them when they move (D-162).
   function Chain_Trigger_On_Ports
     (Handle  : System.Address;
      Name    : char_array;
      Inputs  : System.Address;
      Count   : size_t;
      Trigger : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_chain_trigger_on_ports";

   function Trigger_Watch (Trigger : System.Address; Inputs : System.Address; Count : size_t) return int
     with Import, Convention => C, External_Name => "crom_trigger_watch";

   function Trigger_Fired (Trigger : System.Address; Fired : access C_bool) return int
     with Import, Convention => C, External_Name => "crom_trigger_fired";

   function Trigger_Has_New (Trigger : System.Address; Index : size_t; Has_New : access C_bool) return int
     with Import, Convention => C, External_Name => "crom_trigger_has_new";

   procedure Trigger_Destroy (Trigger : System.Address)
     with Import, Convention => C, External_Name => "crom_trigger_destroy";

   function Chain_Run
     (Handle : System.Address; Whole : access Run_Report; Stages : System.Address; Count : size_t) return int
     with Import, Convention => C, External_Name => "crom_chain_run";

   procedure Chain_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_chain_destroy";

   function Activity_Create
     (Component : System.Address;
      Name      : char_array;
      S         : access constant Schedule;
      Code      : access constant Stage;
      Handle    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_activity_create";

   procedure Activity_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_activity_destroy";

   --  (1.10) The step of an activity made with a null stage.
   function Activity_Set_Step (Handle : System.Address; Code : access constant Stage) return int
     with Import, Convention => C, External_Name => "crom_activity_set_step";

   --  (1.14, D-162, D-173) Before its step: also woken by inputs it does not own, or by topics.
   function Activity_On_New_Data_Of (Handle : System.Address; Inputs : System.Address; Count : size_t) return int
     with Import, Convention => C, External_Name => "crom_activity_on_new_data_of";

   function Activity_On_Topics (Handle : System.Address; Topics : System.Address; Count : size_t) return int
     with Import, Convention => C, External_Name => "crom_activity_on_topics";

   function Component_Schedule
     (Component : System.Address;
      S         : access constant Schedule;
      Code      : access constant Stage;
      Handle    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_schedule";

   --  Other components seen and asked (D-123).
   --  Its size in bytes, set when one is made (Aud-23).
   function Cycle_View_Size return size_t;

   type Cycle_View is record
      Size : size_t := Cycle_View_Size;
      Name             : Strings.chars_ptr;
      Role             : Strings.chars_ptr;
      Period_Ns        : Integer_64;
      Deadline_Ns      : Integer_64;
      Cycle            : Unsigned_64;
      Steps            : Unsigned_64;
      Held             : Unsigned_64;
      Deadline_Misses  : Unsigned_64;
      Skipped          : Unsigned_64;
      Last_Step_Ns     : Integer_64;
      Max_Step_Ns      : Integer_64;
      Max_Late_Ns      : Integer_64;
      Rt_Priority      : Integer_32;
      Lock_Waits       : Unsigned_64;
      Lock_Max_Wait_Ns : Integer_64;
      Lock_Max_Hold_Ns : Integer_64;
      --  1.14 (D-182): cycles given to the life cycle.
      Withheld         : Unsigned_64;
   end record
     with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Component_View_Size return size_t;

   type Component_View is record
      Size : size_t := Component_View_Size;
      Node        : Strings.chars_ptr;
      State       : Integer_32;
      Cause       : Strings.chars_ptr;
      Stuck_Ns    : Integer_64;
      Pid         : Unsigned_32;
      Cycles      : System.Address;
      Cycle_Count : size_t;
   end record
     with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Topic_View_Size return size_t;

   type Topic_View is record
      Size : size_t := Topic_View_Size;
      Writers : Unsigned_32;
      Hz      : double;
      Age_Ns  : Integer_64;
      Message_Size : Integer_64;
      Memory  : Unsigned_64;
      Lag     : Integer_64;
   end record
     with Convention => C;

   function Observe_Component
     (Component : System.Address; Node : char_array; Answer : access System.Address;
      View      : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_observe_component";

   procedure Observed_Free (Answer : System.Address)
     with Import, Convention => C, External_Name => "crom_observed_free";

   function Topic_Watch_Create (Component : System.Address; Topic : char_array; Watch : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_topic_watch_create";

   function Topic_Watch_Look (Watch : System.Address; View : access Topic_View) return int
     with Import, Convention => C, External_Name => "crom_topic_watch_look";

   --  What the commands of crom say (D-125). Argument is null or a NUL-terminated text.
   function System_View
     (Component : System.Address; What : char_array; Argument : System.Address; Json : access Strings.chars_ptr)
      return int
     with Import, Convention => C, External_Name => "crom_system_view";

   --  The clock of the domain (D-125). Pin is null to take it away.
   function Clock_Pin (Pin : System.Address) return int
     with Import, Convention => C, External_Name => "crom_clock_pin";

   function Clock_Pinned (Pin : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_clock_pinned";

   function Clock_Restart (Before, After : access Interfaces.Unsigned_32) return int
     with Import, Convention => C, External_Name => "crom_clock_restart";

   --  Installed types (D-125).
   function Type_Definition (Ros_Type : char_array; Text : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_type_definition";

   function Types_Installed (Json : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_types_installed";

   function System_Watch_Create (Component : System.Address; Watch : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_system_watch_create";

   function System_Watch_Look (Watch : System.Address; Json : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_system_watch_look";

   --  (1.5) The map of `crom graph --json`, with its rates (D-149).
   function System_Watch_Graph (Watch : System.Address; All_Of : C_bool; Json : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_system_watch_graph";

   --  (1.7) What each machine, process and cycle costs (D-154).
   function System_Watch_Usage (Watch : System.Address; Json : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_system_watch_usage";

   procedure System_Watch_Destroy (Watch : System.Address)
     with Import, Convention => C, External_Name => "crom_system_watch_destroy";

   procedure Topic_Watch_Destroy (Watch : System.Address)
     with Import, Convention => C, External_Name => "crom_topic_watch_destroy";

   function Manager_Create (Component : System.Address; Timeout_Ns : Integer_64; Manager : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_manager_create";

   procedure Manager_Destroy (Manager : System.Address)
     with Import, Convention => C, External_Name => "crom_manager_destroy";

   function Manager_Transition
     (Manager : System.Address; Node : char_array; Transition : Integer_32; Asked : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_manager_transition";

   --  (1.5) What System_View gives, asked without waiting (D-151). Argument may be null.
   function Manager_System_View
     (Manager : System.Address; What : char_array; Argument : System.Address; Asked : access System.Address)
      return int
     with Import, Convention => C, External_Name => "crom_manager_system_view";

   function Asked_Outcome
     (Asked : System.Address; Phase : access Integer_32; How : access Integer_32; Why : access Strings.chars_ptr)
      return int
     with Import, Convention => C, External_Name => "crom_asked_outcome";

   function Asked_Wait
     (Asked : System.Address; Timeout_Ns : Integer_64; Phase : access Integer_32; How : access Integer_32;
      Why   : access Strings.chars_ptr; Error : System.Address := System.Null_Address) return int
     with Import, Convention => C, External_Name => "crom_asked_wait";

   procedure Asked_Destroy (Asked : System.Address)
     with Import, Convention => C, External_Name => "crom_asked_destroy";

   --  Guarded states (D-98).
   type Guarded_Body is access procedure (User : System.Address) with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Guarded_Stats_Size return size_t;

   type Guarded_Stats is record
      Size : size_t := Guarded_Stats_Size;
      Uses        : Unsigned_64;
      Waits       : Unsigned_64;
      Max_Wait_Ns : Integer_64;
      Max_Hold_Ns : Integer_64;
      Hold_Overruns : Unsigned_64;
   end record
     with Convention => C;

   function Guarded_Create (Name : char_array; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_guarded_create";

   function Guarded_Share
     (Guarded        : System.Address;
      Activities     : System.Address;
      Activity_Count : size_t;
      Chains          : System.Address;
      Chain_Count     : size_t) return int
     with Import, Convention => C, External_Name => "crom_guarded_share";

   function Guarded_With (Guarded : System.Address; Work : Guarded_Body; User : System.Address) return int
     with Import, Convention => C, External_Name => "crom_guarded_with";

   function Guarded_Recover (Guarded : System.Address; Work : Guarded_Body; User : System.Address) return int
     with Import, Convention => C, External_Name => "crom_guarded_recover";

   function Guarded_Poison (Guarded : System.Address) return int
     with Import, Convention => C, External_Name => "crom_guarded_poison";

   function Guarded_Stats_Of (Guarded : System.Address; Stats : access Guarded_Stats) return int
     with Import, Convention => C, External_Name => "crom_guarded_stats";

   function Guarded_Set_Max_Hold (Guarded : System.Address; Most_Ns : Integer_64) return int
     with Import, Convention => C, External_Name => "crom_guarded_set_max_hold";

   function Guarded_Set_Max_Hold_Of
     (Guarded : System.Address; Holder : char_array; Most_Ns : Integer_64) return int
     with Import, Convention => C, External_Name => "crom_guarded_set_max_hold_of";

   procedure Guarded_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_guarded_destroy";

   function Run
     (Component      : System.Address;
      Start_State    : Integer_32;
      On_Transition  : Transition_Fn;
      User           : System.Address;
      Activities     : System.Address;
      Activity_Count : size_t;
      Chains          : System.Address;
      Chain_Count     : size_t;
      Reports        : System.Address;
      Report_Count   : size_t) return int
     with Import, Convention => C, External_Name => "crom_run";

   --  (1.10, D-161) Several components and every activity each one keeps.
   function Run_Components
     (Components      : System.Address;
      Component_Count : size_t;
      Activities      : System.Address;
      Activity_Count  : size_t;
      Chains           : System.Address;
      Chain_Count      : size_t;
      Reports         : System.Address;
      Report_Count    : size_t) return int
     with Import, Convention => C, External_Name => "crom_run_components";

   function Component_Start_In (Component : System.Address; State : Integer_32) return int
     with Import, Convention => C, External_Name => "crom_component_start_in";

   function Component_On_Transition
     (Component : System.Address; On_Transition : Transition_Fn; User : System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_on_transition";

   function State_Name (State : Interfaces.Integer_32) return Interfaces.C.Strings.chars_ptr
     with Import, Convention => C, External_Name => "crom_state_name";

   function Transition_Name (Transition : Interfaces.Integer_32) return Interfaces.C.Strings.chars_ptr
     with Import, Convention => C, External_Name => "crom_transition_name";

   function Component_Trigger (Component : System.Address; Name : char_array; Trigger : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_trigger";

   --  crom_run_flag_t.
   Run_On_New_Data       : constant := 1;
   Run_On_Request        : constant := 2;
   Run_Without_Clock     : constant := 4;
   Run_In_Calling_Thread : constant := 8;

   function Ns_Add (A, B : Integer_64) return Integer_64
     with Import, Convention => C, External_Name => "crom_ns_add";

   function Ns_Sub (A, B : Integer_64) return Integer_64
     with Import, Convention => C, External_Name => "crom_ns_sub";

   function Ns_Scale (Ns : Integer_64; Factor : double; Scaled : access Integer_64) return int
     with Import, Convention => C, External_Name => "crom_ns_scale";

   function Ns_From_Seconds (Seconds : double; Ns : access Integer_64) return int
     with Import, Convention => C, External_Name => "crom_ns_from_seconds";

   function Ns_To_Msg (Ns : Integer_64; Sec : access Integer_32; Nanosec : access Unsigned_32) return int
     with Import, Convention => C, External_Name => "crom_ns_to_msg";

   function Ns_From_Msg (Sec : Integer_32; Nanosec : Unsigned_32) return Integer_64
     with Import, Convention => C, External_Name => "crom_ns_from_msg";

   function Transition_Fail (Reason : char_array) return int
     with Import, Convention => C, External_Name => "crom_transition_fail";

   function Step_Stop (Step : System.Address) return int
     with Import, Convention => C, External_Name => "crom_step_stop";

   function Step_Trace
     (Step : System.Address; Name : char_array; Start_Ns : Unsigned_64; End_Ns : Unsigned_64) return int
     with Import, Convention => C, External_Name => "crom_step_trace";

   function Type_Room
     (Name : char_array; ROS_Type : char_array; Given : size_t; Room : access size_t) return int
     with Import, Convention => C, External_Name => "crom_type_room";

   function Shared_Create (Name : char_array; Capacity : size_t; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_shared_create";

   function Shared_Writer (Shared : System.Address; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_shared_writer";

   function Shared_Reader (Shared : System.Address; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_shared_reader";

   function Shared_Publish
     (Writer : System.Address; Data : System.Address; Len : size_t; Seq : access Unsigned_64) return int
     with Import, Convention => C, External_Name => "crom_shared_publish";

   function Shared_Get
     (Reader    : System.Address;
      Data      : access System.Address;
      Len       : access size_t;
      Seq       : access Unsigned_64;
      Available : access C_bool) return int
     with Import, Convention => C, External_Name => "crom_shared_get";

   procedure Shared_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_shared_destroy";

   procedure Shared_Writer_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_shared_writer_destroy";

   procedure Shared_Reader_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_shared_reader_destroy";

   function Mailbox_Create
     (Name : char_array; Capacity : size_t; Size : size_t; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_mailbox_create";

   function Mailbox_Sender (Mailbox : System.Address; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_mailbox_sender";

   function Mailbox_Receiver (Mailbox : System.Address; Handle : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_mailbox_receiver";

   function Mailbox_Send
     (Sender : System.Address; Data : System.Address; Len : size_t; Sent : access C_bool) return int
     with Import, Convention => C, External_Name => "crom_mailbox_send";

   function Mailbox_Take
     (Receiver : System.Address; Data : access System.Address; Len : access size_t; Available : access C_bool)
      return int
     with Import, Convention => C, External_Name => "crom_mailbox_take";

   procedure Mailbox_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_mailbox_destroy";

   procedure Mailbox_Sender_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_mailbox_sender_destroy";

   procedure Mailbox_Receiver_Destroy (Handle : System.Address)
     with Import, Convention => C, External_Name => "crom_mailbox_receiver_destroy";

   --  Rewiring from outside: answers of structures that belong to the answer.
   --  Its size in bytes, set when one is made (Aud-23).
   function Remote_Port_Size return size_t;

   type Remote_Port is record
      Size : size_t := Remote_Port_Size;
      Kind, Declared, Current, Ros_Type : Strings.chars_ptr;
   end record with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Remote_Component_Size return size_t;

   type Remote_Component is record
      Size : size_t := Remote_Component_Size;
      Node       : Strings.chars_ptr;
      Pid        : Unsigned_32;
      Machine    : Strings.chars_ptr;
      Ports      : System.Address;
      Port_Count : size_t;
   end record with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Remote_Change_Size return size_t;

   type Remote_Change is record
      Size : size_t := Remote_Change_Size;
      Kind, Port, Before, Now : Strings.chars_ptr;
   end record with Convention => C;

   type Remote_Rule is record
      Port, Topic : Strings.chars_ptr;
   end record with Convention => C;

   type Remote_Rules is array (Positive range <>) of Remote_Rule with Convention => C;

   function Remote_Ports
     (Answer : access System.Address; Components : access System.Address; Count : access size_t) return int
     with Import, Convention => C, External_Name => "crom_remote_ports";

   function Remote_Remap
     (Node          : char_array;
      Rules         : System.Address;
      Rule_Count    : size_t;
      When_Ready_Ns : Integer_64;
      Timeout_Ns    : Integer_64;
      Answer        : access System.Address;
      Changes       : access System.Address;
      Count         : access size_t) return int
     with Import, Convention => C, External_Name => "crom_remote_remap";

   --  (1.5) What Remote_Remap would do, without doing it (D-149).
   function Remote_Check
     (Node          : char_array;
      Rules         : System.Address;
      Rule_Count    : size_t;
      When_Ready_Ns : Integer_64;
      Timeout_Ns    : Integer_64;
      Answer        : access System.Address;
      Changes       : access System.Address;
      Count         : access size_t) return int
     with Import, Convention => C, External_Name => "crom_remote_check";

   function Remote_Reset
     (Node       : char_array;
      Timeout_Ns : Integer_64;
      Answer     : access System.Address;
      Changes    : access System.Address;
      Count      : access size_t) return int
     with Import, Convention => C, External_Name => "crom_remote_reset";

   procedure Remote_Free (Answer : System.Address)
     with Import, Convention => C, External_Name => "crom_remote_free";

   --  The modes of the system (D-105): answers of structures that belong to the answer.
   --  Its size in bytes, set when one is made (Aud-23).
   function Mode_Status_Size return size_t;

   type Mode_Status is record
      Size : size_t := Mode_Status_Size;
      Number        : Unsigned_64;
      Asked         : Strings.chars_ptr;
      Reached       : Strings.chars_ptr;
      Phase         : Integer_32;
      Cause         : Strings.chars_ptr;
      Missing       : System.Address;
      Missing_Count : size_t;
      Names         : System.Address;
      Name_Count    : size_t;
   end record with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Mode_Event_Size return size_t;

   type Mode_Event is record
      Size : size_t := Mode_Event_Size;
      Wall_Ns, Domain_Ns : Integer_64;
      From, To, Cause    : Strings.chars_ptr;
      Phase              : Integer_32;
      Took_Ns            : Integer_64;
      Detail             : System.Address;
      Detail_Count       : size_t;
   end record with Convention => C;

   function Modes_Create
     (Component : System.Address; Machine : Strings.chars_ptr; Modes : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_modes_create";

   procedure Modes_Destroy (Modes : System.Address)
     with Import, Convention => C, External_Name => "crom_modes_destroy";

   function Modes_Status
     (Modes : System.Address; Answer : access System.Address; Status : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_modes_status";

   function Modes_History
     (Modes  : System.Address;
      Last   : size_t;
      Answer : access System.Address;
      Events : access System.Address;
      Count  : access size_t) return int
     with Import, Convention => C, External_Name => "crom_modes_history";

   procedure Modes_Answer_Free (Answer : System.Address)
     with Import, Convention => C, External_Name => "crom_modes_answer_free";

   function Modes_Set
     (Modes : System.Address; Mode : char_array; Reason : System.Address; Request : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_modes_set";

   function Mode_Request_Outcome
     (Request : System.Address;
      Phase   : access Integer_32;
      Now     : access Strings.chars_ptr;
      Why     : access Strings.chars_ptr;
      How     : access Integer_32) return int
     with Import, Convention => C, External_Name => "crom_mode_request_outcome";

   function Mode_Request_Wait
     (Request    : System.Address;
      Timeout_Ns : Integer_64;
      Phase      : access Integer_32;
      Now        : access Strings.chars_ptr;
      Why        : access Strings.chars_ptr;
      How        : access Integer_32;
      Error      : System.Address := System.Null_Address) return int
     with Import, Convention => C, External_Name => "crom_mode_request_wait";

   procedure Mode_Request_Destroy (Request : System.Address)
     with Import, Convention => C, External_Name => "crom_mode_request_destroy";

   --  Parameters (crom_param_*).
   type Param_Value is record
      Kind          : unsigned_char;
      Bool_Value    : unsigned_char;
      Integer_Value : Integer_64;
      Double_Value  : double;
      String_Value  : System.Address;
      List          : System.Address;
      Count         : size_t;
   end record
     with Convention => C;

   --  Its size in bytes, set when one is made (Aud-23).
   function Param_Options_Size return size_t;

   type Param_Options is record
      Size : size_t := Param_Options_Size;
      Description : System.Address;
      Read_Only   : unsigned_char;
      Has_Range   : unsigned_char;
      Required    : unsigned_char;
      Min         : double;
      Max         : double;
   end record
     with Convention => C;

   function Param_Declare
     (Component : System.Address; Name : char_array; Default : access constant Param_Value;
      Opt       : access constant Param_Options; Param : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_param_declare";

   procedure Param_Destroy (Param : System.Address)
     with Import, Convention => C, External_Name => "crom_param_destroy";

   function Param_Get (Param : System.Address; Value : access Param_Value) return int
     with Import, Convention => C, External_Name => "crom_param_get";

   function Param_Updated (Param : System.Address; Updated : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_param_updated";

   function Param_Given (Component : System.Address; Name : char_array; Given : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_param_given";

   --  (1.3) The whole configuration of a component, and freezing it (D-146).
   function Component_Parameter_Names (Component : System.Address; Names : access Strings.chars_ptr) return int
     with Import, Convention => C, External_Name => "crom_component_parameter_names";

   function Param_Find (Component : System.Address; Name : char_array; Param : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_param_find";

   --  Reason is a NUL-terminated text, or null: they change again.
   function Component_Freeze_Parameters (Component : System.Address; Reason : System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_freeze_parameters";

   function Param_Set (Param : System.Address; Value : access constant Param_Value) return int
     with Import, Convention => C, External_Name => "crom_param_set";

   --  Actions (crom_serve_action, crom_action_server_*, crom_action_client_*).
   function Serve_Action
     (Component : System.Address; Name : char_array; Action_Type : char_array; Opt : access constant Options;
      Server    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_serve_action";

   procedure Action_Server_Destroy (Server : System.Address)
     with Import, Convention => C, External_Name => "crom_action_server_destroy";

   function Action_Server_When_Busy (Server : System.Address; Busy : Integer_32) return int
     with Import, Convention => C, External_Name => "crom_action_server_when_busy";

   function Action_Server_Poll (Server : System.Address) return int
     with Import, Convention => C, External_Name => "crom_action_server_poll";

   function Action_Server_Offer
     (Server : System.Address; Data : access System.Address; Len : access size_t; Available : access unsigned_char)
      return int
     with Import, Convention => C, External_Name => "crom_action_server_offer";

   function Action_Server_Decide (Server : System.Address; Accept_It : unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_action_server_decide";

   function Action_Server_Goal
     (Server    : System.Address; Data : access System.Address; Len : access size_t;
      Available : access unsigned_char; Started : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_action_server_goal";

   function Action_Server_Stop_Requested (Server : System.Address; Requested : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_action_server_stop_requested";

   function Action_Server_Feedback (Server : System.Address; Data : System.Address; Len : size_t) return int
     with Import, Convention => C, External_Name => "crom_action_server_feedback";

   function Action_Server_Finish
     (Server : System.Address; Status : Integer_32; Data : System.Address; Len : size_t) return int
     with Import, Convention => C, External_Name => "crom_action_server_finish";

   function Action_Client_Create
     (Component : System.Address; Name : char_array; Action_Type : char_array; Opt : access constant Options;
      Client    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_action_client_create";

   procedure Action_Client_Destroy (Client : System.Address)
     with Import, Convention => C, External_Name => "crom_action_client_destroy";

   function Action_Client_Ready (Client : System.Address; Ready : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_action_client_ready";

   function Action_Client_Send (Client : System.Address; Data : System.Address; Len : size_t) return int
     with Import, Convention => C, External_Name => "crom_action_client_send";

   function Action_Client_Feedback
     (Client    : System.Address; Latest : unsigned_char; Data : access System.Address; Len : access size_t;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_action_client_feedback";

   function Action_Client_Result
     (Client : System.Address; Status : access Integer_32; Data : access System.Address; Len : access size_t;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_action_client_result";

   --  News and User are null here: Ada looks at the news itself (Next_Feedback).
   function Action_Client_Ask
     (Client : System.Address; Goal : System.Address; Len : size_t; Timeout_Ns : Integer_64;
      News   : System.Address; User : System.Address; Status : access Integer_32; Result : access System.Address;
      Result_Len : access size_t; Error : System.Address) return int
     with Import, Convention => C, External_Name => "crom_action_client_ask";

   function Action_Client_Busy (Client : System.Address; Busy : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_action_client_busy";

   function Action_Client_Stop (Client : System.Address) return int
     with Import, Convention => C, External_Name => "crom_action_client_stop";

   function Action_Client_Wait (Client : System.Address; Timeout_Ns : Integer_64; Happened : access unsigned_char)
      return int
     with Import, Convention => C, External_Name => "crom_action_client_wait";

   --  Transforms (crom_tf_*, crom_transform_*).
   type Doubles_3 is array (1 .. 3) of double with Convention => C;
   type Doubles_4 is array (1 .. 4) of double with Convention => C;

   type Transform is record
      Translation : Doubles_3;
      Rotation    : Doubles_4;
   end record
     with Convention => C;

   type Stamped_Transform is record
      Value        : Transform;
      Stamp_Ns     : Integer_64;
      Extrapolated : unsigned_char;
   end record
     with Convention => C;

   function Tf_Create (Component : System.Address; Tf : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_tf_create";

   function Tf_Create_For (Component : System.Address; Cycle : char_array; Tf : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_tf_create_for";

   procedure Tf_Destroy (Tf : System.Address)
     with Import, Convention => C, External_Name => "crom_tf_destroy";

   function Tf_Update (Tf : System.Address) return int
     with Import, Convention => C, External_Name => "crom_tf_update";

   function Tf_At
     (Tf : System.Address; Target : char_array; Source : char_array; When_Ns : Integer_64;
      Found : access Stamped_Transform) return int
     with Import, Convention => C, External_Name => "crom_tf_at";

   function Tf_Latest
     (Tf : System.Address; Target : char_array; Source : char_array; Found : access Stamped_Transform) return int
     with Import, Convention => C, External_Name => "crom_tf_latest";

   function Tf_At_Through
     (Tf        : System.Address; Target : char_array; Target_Ns : Integer_64; Source : char_array;
      Source_Ns : Integer_64; Fixed : char_array; Found : access Stamped_Transform) return int
     with Import, Convention => C, External_Name => "crom_tf_at_through";

   function Tf_Set
     (Tf        : System.Address; Parent : char_array; Child : char_array; Stamp_Ns : Integer_64;
      Value     : access constant Transform; Fixed : unsigned_char; Taken : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_tf_set";

   function Tf_Set_Future_Extrapolation (Tf : System.Address; Ahead_Ns : Integer_64) return int
     with Import, Convention => C, External_Name => "crom_tf_set_future_extrapolation";

   function Tf_Set_Cache (Tf : System.Address; Cache_Ns : Integer_64) return int
     with Import, Convention => C, External_Name => "crom_tf_set_cache";

   function Tf_Broadcaster_Create_With
     (Component : System.Address; Opts : access constant Options; Broadcaster : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_tf_broadcaster_create_with";

   procedure Tf_Broadcaster_Destroy (Broadcaster : System.Address)
     with Import, Convention => C, External_Name => "crom_tf_broadcaster_destroy";

   function Tf_Send
     (Broadcaster : System.Address; Parent : char_array; Child : char_array; Stamp_Ns : Integer_64;
      Value       : access constant Transform) return int
     with Import, Convention => C, External_Name => "crom_tf_send";

   function Tf_Send_Static
     (Broadcaster : System.Address; Parent : char_array; Child : char_array; Value : access constant Transform)
      return int
     with Import, Convention => C, External_Name => "crom_tf_send_static";

   function Transform_Then (A, B : access constant Transform; Out_T : access Transform) return int
     with Import, Convention => C, External_Name => "crom_transform_then";

   function Transform_Inverse (T : access constant Transform; Out_T : access Transform) return int
     with Import, Convention => C, External_Name => "crom_transform_inverse";

   function Transform_Apply (T : access constant Transform; Point : System.Address) return int
     with Import, Convention => C, External_Name => "crom_transform_apply";

   function Transform_From_XY_Yaw (X, Y, Yaw : double; Out_T : access Transform) return int
     with Import, Convention => C, External_Name => "crom_transform_from_xy_yaw";

   function Transform_Yaw (T : access constant Transform) return double
     with Import, Convention => C, External_Name => "crom_transform_yaw";

   --  (1.14) Values of geometry_msgs moved by a transform, by value, and velocities.
   type Transform_Value is record
      Translation : Doubles_3;
      Rotation    : Doubles_4;
   end record
     with Convention => C_Pass_By_Copy;

   type Vector3 is record
      X, Y, Z : double;
   end record
     with Convention => C_Pass_By_Copy;

   type Quaternion is record
      X, Y, Z, W : double;
   end record
     with Convention => C_Pass_By_Copy;

   type Wrench is record
      Force, Torque : Vector3;
   end record
     with Convention => C_Pass_By_Copy;

   type Doubles_36 is array (1 .. 36) of double with Convention => C;

   type Covariance is record
      Values : Doubles_36;
   end record
     with Convention => C_Pass_By_Copy;

   type Pose_With_Covariance is record
      Pose       : Transform_Value;
      Covariance : Crom.C.Covariance;
   end record
     with Convention => C_Pass_By_Copy;

   type Velocity is record
      Linear, Angular : Vector3;
      Stamp_Ns        : Integer_64;
   end record
     with Convention => C;

   function Transform_Rotate (T : Transform_Value; V : Vector3) return Vector3
     with Import, Convention => C, External_Name => "crom_transform_rotate";

   function Transform_Quaternion (T : Transform_Value; Q : Quaternion) return Quaternion
     with Import, Convention => C, External_Name => "crom_transform_quaternion";

   function Transform_Wrench (T : Transform_Value; W : Wrench) return Wrench
     with Import, Convention => C, External_Name => "crom_transform_wrench";

   function Transform_Covariance (T : Transform_Value; C : Covariance) return Covariance
     with Import, Convention => C, External_Name => "crom_transform_covariance";

   function Transform_Pose_With_Covariance (T : Transform_Value; P : Pose_With_Covariance) return Pose_With_Covariance
     with Import, Convention => C, External_Name => "crom_transform_pose_with_covariance";

   function Tf_Velocity
     (Tf          : System.Address; Tracking : char_array; Observation : char_array; Reference : System.Address;
      Point       : Vector3; Point_Frame : System.Address; Time_Ns : Integer_64; Averaging_Ns : Integer_64;
      Found       : access Velocity) return int
     with Import, Convention => C, External_Name => "crom_tf_velocity";

   --  (1.13, D-163) What the bindings did by themselves, in the core, and what was missing.

   --  crom_server_serve and crom_action_server_accept take code: declared where that code is,
   --  in the generic bodies, with an access type of their own.

   function Reply_Set (Reply : System.Address; Data : System.Address; Len : size_t) return int
     with Import, Convention => C, External_Name => "crom_reply_set";

   function Schedule_At_Most_Hz (S : access Schedule; Hz : double) return int
     with Import, Convention => C, External_Name => "crom_schedule_at_most_hz";

   function Trigger_Has_New_Topic (Trigger : System.Address; Topic : char_array; Has_New : access C_bool) return int
     with Import, Convention => C, External_Name => "crom_trigger_has_new_topic";

   function Component_Name (Component : System.Address) return Strings.chars_ptr
     with Import, Convention => C, External_Name => "crom_component_name";
   function Component_Namespace (Component : System.Address) return Strings.chars_ptr
     with Import, Convention => C, External_Name => "crom_component_namespace";

   function Component_Serve_Parameters (Component : System.Address) return int
     with Import, Convention => C, External_Name => "crom_component_serve_parameters";

   function Out_Readers (Output : System.Address) return size_t
     with Import, Convention => C, External_Name => "crom_out_readers";

   function Client_Take
     (Client    : System.Address; Data : access System.Address; Len : access size_t; Seq : access Unsigned_64;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_client_take";

   function Client_Call_Wait
     (Client     : System.Address; Data : System.Address; Len : size_t; Timeout_Ns : Integer_64;
      Answer     : access System.Address; Answer_Len : access size_t; Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_client_call_wait";

   function Client_Wait (Client : System.Address; Timeout_Ns : Integer_64; Arrived : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_client_wait";

   --  Names is an array of NUL-terminated texts, Values one of Param_Value, Count of each.
   function Manager_Set_Parameters
     (Manager : System.Address; Node : char_array; Names : System.Address; Values : System.Address;
      Count   : size_t; Asked : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_manager_set_parameters";

   function Rate_Create (Period_Ns : Integer_64; Rate : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_rate_create";

   function Rate_Period_Ns (Rate : System.Address) return Integer_64
     with Import, Convention => C, External_Name => "crom_rate_period_ns";

   function Tf_Set_Extrapolation_Window (Tf : System.Address; Window_Ns : Integer_64) return int
     with Import, Convention => C, External_Name => "crom_tf_set_extrapolation_window";

   --  Shared states and mailboxes that keep no bytes (ABI 1.2): the program keeps the values.
   function Shared_Begin (Writer : System.Address; Idx : access Unsigned_32) return int
     with Import, Convention => C, External_Name => "crom_shared_begin";
   function Shared_Commit (Writer : System.Address; Seq : access Unsigned_64) return int
     with Import, Convention => C, External_Name => "crom_shared_commit";
   function Shared_Pin
     (Reader : System.Address; Idx : access Unsigned_32; Seq : access Unsigned_64;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_shared_pin";

   function Mailbox_Claim
     (Sender : System.Address; Pos : access Unsigned_64; Cell : access Unsigned_32;
      Claimed : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_mailbox_claim";
   function Mailbox_Commit (Sender : System.Address; Pos : Unsigned_64) return int
     with Import, Convention => C, External_Name => "crom_mailbox_commit";
   function Mailbox_Peek (Receiver : System.Address; Cell : access Unsigned_32; Available : access unsigned_char)
     return int
     with Import, Convention => C, External_Name => "crom_mailbox_peek";
   function Mailbox_Release (Receiver : System.Address; Taken : System.Address) return int
     with Import, Convention => C, External_Name => "crom_mailbox_release";

   --  An action server of several goals (crom_goals_server_*).
   type Goal_Id is array (1 .. 16) of Unsigned_8
     with Convention => C;

   function Serve_Action_Goals
     (Component : System.Address; Name : char_array; Action_Type : char_array; Opt : access constant Options;
      Server    : access System.Address) return int
     with Import, Convention => C, External_Name => "crom_serve_action_goals";
   procedure Goals_Server_Destroy (Server : System.Address)
     with Import, Convention => C, External_Name => "crom_goals_server_destroy";
   function Goals_Server_Poll (Server : System.Address) return int
     with Import, Convention => C, External_Name => "crom_goals_server_poll";
   function Goals_Server_Take_Goal
     (Server : System.Address; Id : access Goal_Id; Data : access System.Address; Len : access size_t;
      Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_goals_server_take_goal";
   function Goals_Server_Decide (Server : System.Address; Id : access constant Goal_Id; Accept_It : unsigned_char)
     return int
     with Import, Convention => C, External_Name => "crom_goals_server_decide";
   function Goals_Server_Status (Server : System.Address; Id : access constant Goal_Id; Status : access Integer_32)
     return int
     with Import, Convention => C, External_Name => "crom_goals_server_status";
   function Goals_Server_Take_Cancel
     (Server : System.Address; Id : access Goal_Id; Available : access unsigned_char) return int
     with Import, Convention => C, External_Name => "crom_goals_server_take_cancel";
   function Goals_Server_Pursued
     (Server : System.Address; Ids : System.Address; Capacity : size_t; Count : access size_t) return int
     with Import, Convention => C, External_Name => "crom_goals_server_pursued";
   function Goals_Server_Feedback
     (Server : System.Address; Id : access constant Goal_Id; Data : System.Address; Len : size_t) return int
     with Import, Convention => C, External_Name => "crom_goals_server_feedback";
   function Goals_Server_Finish
     (Server : System.Address; Id : access constant Goal_Id; Status : Integer_32; Data : System.Address;
      Len    : size_t) return int
     with Import, Convention => C, External_Name => "crom_goals_server_finish";

end Crom.C;
