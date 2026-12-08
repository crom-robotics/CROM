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

with System.Address_To_Access_Conversions;

package body Crom.Calls is

   package Fillers is new System.Address_To_Access_Conversions (Filler'Class);
   package Receivers is new System.Address_To_Access_Conversions (Receiver'Class);

   procedure Keep (C : in out Call'Class; Error : Ada.Exceptions.Exception_Occurrence) is
   begin
      if not C.Failed then
         C.Failed := True;
         Ada.Exceptions.Save_Occurrence (C.Failure, Error);
      end if;
   end Keep;

   procedure Reraise (C : Call'Class) is
   begin
      if C.Failed then
         Ada.Exceptions.Reraise_Occurrence (C.Failure);
      end if;
   end Reraise;

   function On_Fill
     (Buffer : System.Address; Capacity : Interfaces.C.size_t; User : System.Address)
      return Interfaces.Integer_64
   is
      F : constant Fillers.Object_Pointer := Fillers.To_Pointer (User);
   begin
      return Fill (F.all, Buffer, Capacity);
   exception
      --  Nothing may propagate through the C interface.
      when Error : others =>
         Keep (F.all, Error);
         return Interfaces.Integer_64 (-1);
   end On_Fill;

   procedure On_Sample
     (Data : System.Address;
      Len  : Interfaces.C.size_t;
      Info : access constant Crom.C.Sample_Info;
      User : System.Address)
   is
      R : constant Receivers.Object_Pointer := Receivers.To_Pointer (User);
   begin
      Receive (R.all, Data, Len, Info.all);
   exception
      --  Nothing may propagate through the C interface; the first failure is kept.
      when Error : others =>
         Keep (R.all, Error);
   end On_Sample;

end Crom.Calls;
