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

with Interfaces.C;
with Interfaces.C.Strings;
with System;
with Crom.C;
with Crom.Glue;

package body Crom.Clock is

   procedure Pin (Which : String) is
      Text : aliased constant Interfaces.C.char_array := Crom.Glue.To_C (Which, "the pin");
   begin
      Check (Integer (Crom.C.Clock_Pin (Text'Address)));
   end Pin;

   procedure Unpin is
   begin
      Check (Integer (Crom.C.Clock_Pin (System.Null_Address)));
   end Unpin;

   function Pinned return String is
      Text : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
   begin
      Check (Integer (Crom.C.Clock_Pinned (Text'Access)));
      return Crom.Glue.Taken (Text);
   end Pinned;

   procedure Restart (Before, After : out Interfaces.Unsigned_32) is
      B, A : aliased Interfaces.Unsigned_32 := 0;
   begin
      Check (Integer (Crom.C.Clock_Restart (B'Access, A'Access)));
      Before := B;
      After := A;
   end Restart;

end Crom.Clock;
