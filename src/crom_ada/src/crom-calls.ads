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

--  The two functions the C interface calls back, written once and outside the generic
--  packages: their address needs no code on the stack, wherever the user instantiates.

with Ada.Exceptions;
with Crom.C;
with Interfaces;
with Interfaces.C;
with System;

private package Crom.Calls is

   --  What a call back does, and the first exception it raised.
   type Call is abstract tagged limited record
      Failed  : Boolean := False;
      Failure : Ada.Exceptions.Exception_Occurrence;
   end record;

   --  Raises again, in the caller, what was raised inside the call back.
   procedure Reraise (C : Call'Class);

   --  Writes a message in a buffer of the store and returns its size.
   type Filler is abstract new Call with null record;
   function Fill
     (F : in out Filler; Buffer : System.Address; Capacity : Interfaces.C.size_t)
      return Interfaces.Integer_64 is abstract;

   --  Receives one sample.
   type Receiver is abstract new Call with null record;
   procedure Receive
     (R : in out Receiver; Data : System.Address; Len : Interfaces.C.size_t; Info : Crom.C.Sample_Info)
   is abstract;

   --  For the C interface; User is the address of a Filler'Class or a Receiver'Class.
   function On_Fill
     (Buffer : System.Address; Capacity : Interfaces.C.size_t; User : System.Address)
      return Interfaces.Integer_64
     with Convention => C;

   procedure On_Sample
     (Data : System.Address;
      Len  : Interfaces.C.size_t;
      Info : access constant Crom.C.Sample_Info;
      User : System.Address)
     with Convention => C;

end Crom.Calls;
