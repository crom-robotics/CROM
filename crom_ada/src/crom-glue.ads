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


--  What every package of this binding needs to talk to the C interface: one place for it.

with Ada.Streams;
with Interfaces.C;
with Interfaces.C.Strings;
with System;
with Crom.C;
with Crom.CDR;

private package Crom.Glue is

   --  Text for C: Argument_Error if it holds a NUL, which C would cut it at.
   function To_C (Text : String; What : String) return Interfaces.C.char_array;

   --  The options of a connection, as the C interface takes them.
   function To_C (Opt : Options) return Crom.C.Options;

   --  A text the library gave, freed here; "" for none.
   function Taken (P : Interfaces.C.Strings.chars_ptr) return String;

   --  Handle, or Argument_Error if it was never made or was closed.
   function Checked (Handle : System.Address; What : String) return System.Address;

   --  A message in CDR, header included, in memory of its own: measured first, then written.
   generic
      type Message is private;
      with procedure Encode (M : Message; W : in out Crom.CDR.Writer);
   function Encoded (M : Message) return Ada.Streams.Stream_Element_Array;

   --  A message from bytes the library lent: valid until its next call, so decoded at once.
   generic
      type Message is private;
      with procedure Decode (M : out Message; R : in out Crom.CDR.Reader);
   procedure Decoded (Data : System.Address; Len : Interfaces.C.size_t; M : out Message);

end Crom.Glue;
