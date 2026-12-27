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

--  Topics by the name of their type, with their messages as CDR bytes, header included
--  (D-94, D-125): what a bridge or a recorder needs, for any type installed, without a
--  package generated for it.
--
--     Crom.Generic_Topics.Connect (Scan, Component, "/scan", "sensor_msgs/msg/LaserScan");
--     ...
--     Crom.Generic_Topics.Take (Scan, Bytes, Available);

with Ada.Finalization;
with Ada.Streams;
with Interfaces;
with Crom.Bytes;
private with System;

package Crom.Generic_Topics is

   --  The text of an installed message type and of the types it contains, as ROS 2 bags
   --  keep it. Type_Error if it is not installed.
   function Type_Definition (Type_Name : String) return String;

   --  What is installed, as JSON: {"version":1,"interfaces":[...],"types":[...]}, sorted.
   function Installed_Types return String;

   --  An input that reads encoded bytes using a runtime ROS type name.
   type Generic_Input is new Ada.Finalization.Limited_Controlled with private;

   --  Reads Topic, of type Type_Name ("nav_msgs/msg/Odometry"). It does not need to exist yet.
   procedure Connect
     (I : in out Generic_Input; C : in out Component'Class; Topic, Type_Name : String;
      Opt : Options := Default_Options);

   --  The newest message, as it came, if it was not taken yet.
   procedure Take (I : in out Generic_Input; Data : out Crom.Bytes.Buffer; Available : out Boolean);

   --  Sleeps until something new is there, at most Timeout: whether it is. Outside a step.
   function Wait (I : in out Generic_Input; Timeout : Duration) return Boolean;

   --  Whether the topic has a live writer.
   function Has_Writer (I : Generic_Input) return Boolean;

   --  Releases the input handle.
   procedure Close (I : in out Generic_Input);

   --  An output that publishes encoded bytes using a runtime ROS type name.
   type Generic_Output is new Ada.Finalization.Limited_Controlled with private;

   --  Connects the output to Topic for messages of Type_Name.
   procedure Connect
     (O : in out Generic_Output; C : in out Component'Class; Topic, Type_Name : String;
      Opt : Options := Default_Options);

   --  Publishes Data, a CDR message of the type with its header; its sequence number.
   --  Argument_Error (from the core) if it does not start with a little-endian CDR header.
   function Set (O : in out Generic_Output; Data : Ada.Streams.Stream_Element_Array) return Interfaces.Unsigned_64;

   --  How many inputs read it right now (see Crom.Topics.Readers).
   function Readers (O : Generic_Output) return Natural;

   --  Releases the output handle.
   procedure Close (O : in out Generic_Output);

private

   type Generic_Input is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (I : in out Generic_Input);

   type Generic_Output is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (O : in out Generic_Output);

end Crom.Generic_Topics;
