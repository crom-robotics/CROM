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

--  CROM for Ada: components that read and write topics.
--
--     Node : Crom.Component;
--     package Strings is new Crom.Topics
--       (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
--        Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);
--     Chatter : Strings.Output;
--     ...
--     Crom.Create (Node, "talker");
--     Strings.Connect (Chatter, Node, "/chatter");
--     Strings.Set (Chatter, Message);
--
--  Message types are generated from the ROS 2 definitions with `crom generate ada`.
--  Every failure is one of the exceptions below, with a text that explains it. An
--  object is used by one task at a time; different objects may be used from different
--  tasks.

with Ada.Finalization;
with Ada.Real_Time;
with Interfaces;
with System;

package Crom is

   --  A value that makes no sense where it was given.
   Argument_Error : exception;
   --  A node, namespace or topic name breaks the ROS naming rules.
   Name_Error : exception;
   --  Bad ROS_DOMAIN_ID or CROM_SHM_DIR, or a domain directory that is not ours.
   Domain_Error : exception;
   --  The message type is not installed or its definition is invalid.
   Type_Error : exception;
   --  The topic exists with another type.
   Type_Mismatch_Error : exception;
   --  The message does not fit in the buffers of the topic.
   Too_Large_Error : exception;
   --  The message could not be encoded or decoded.
   Message_Error : exception;
   --  Shared memory failure (for example, no reader place left).
   Shm_Error : exception;
   --  File system failure.
   IO_Error : exception;
   --  A defect inside CROM was contained.
   Internal_Error : exception;

   --  Settings of one connection.
   type Options is record
      --  Largest message in bytes. Writers size their buffers with it.
      Capacity : Natural := 64 * 1024;
      --  How many readers a written topic admits at once.
      Max_Readers : Natural := 8;
      --  History depth announced on the ROS graph.
      Depth : Natural := 10;
      --  Reliable (default) or best effort, as announced on the ROS graph.
      Reliable : Boolean := True;
      --  Transient local or volatile (default), as announced on the ROS graph.
      Transient_Local : Boolean := False;
   end record;

   Default_Options : constant Options := (others => <>);

   --  Where a value comes from.
   type Sample_Info is record
      --  Sequence number given by its writer, starting at 1. Each writer counts on its own.
      Seq : Interfaces.Unsigned_64 := 0;
      --  Source timestamp, nanoseconds since the Unix epoch.
      Stamp_Ns : Interfaces.Integer_64 := 0;
      --  Which writer of the topic it comes from, among those the input has seen.
      Writer : Interfaces.Unsigned_64 := 0;
   end record;

   --  Time elapsed since the source timestamp; zero if the stamp is in the future.
   function Age (Info : Sample_Info) return Duration;

   --  A component. It appears on the ROS graph as a node with its name.
   type Component is tagged limited private;

   --  Creates the component in the domain given by the environment
   --  (ROS_DOMAIN_ID, CROM_SHM_DIR).
   procedure Create (C : in out Component; Name : String; Namespace : String := "/");

   --  Creates the component in domain Domain_Id, with its shared memory in Shm_Dir
   --  (empty for the default directory of the domain).
   procedure Create_In
     (C         : in out Component;
      Name      : String;
      Namespace : String;
      Domain_Id : Natural;
      Shm_Dir   : String := "");

   --  Releases it now. Its inputs and outputs keep working. Closing twice is harmless.
   procedure Close (C : in out Component);

   function Is_Open (C : Component) return Boolean;

   --  Keeps a period without drift: Sleep waits until the next tick, not "what is left".
   type Rate is tagged limited private;

   --  A rate of Hz cycles per second: a positive number.
   procedure Start (R : in out Rate; Hz : Long_Float);

   --  Sleeps until the next tick. If one or more ticks already passed, it does not sleep,
   --  counts them as missed and schedules from now.
   procedure Sleep (R : in out Rate);

   --  Ticks that could not be kept.
   function Missed (R : Rate) return Natural;

private

   type Component is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (C : in out Component);

   type Rate is tagged limited record
      Period : Ada.Real_Time.Time_Span := Ada.Real_Time.Time_Span_Zero;
      Next   : Ada.Real_Time.Time := Ada.Real_Time.Time_First;
      Missed : Natural := 0;
   end record;

   --  For the children of this package: the handle of a component, and the exception
   --  that corresponds to a failed call of the C interface.
   function Handle_Of (C : Component'Class) return System.Address;
   procedure Check (Status : Integer);

end Crom;
