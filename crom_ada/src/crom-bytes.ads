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

--  A sequence of bytes that owns its storage: what a `uint8[]` field of a message is.
--  Images and point clouds live in one of these, so it is copied in one piece.

with Ada.Finalization;
with Ada.Streams;
with Interfaces;
with System;

package Crom.Bytes is

   --  An owned, resizable sequence of bytes.
   type Buffer is private;

   --  Returns the number of bytes in B.
   function Length (B : Buffer) return Natural;

   --  Grows or shrinks; new bytes are zero and the ones kept do not change.
   procedure Set_Length (B : in out Buffer; Length : Natural);

   --  Returns the byte at the given one-based index.
   function Element (B : Buffer; Index : Positive) return Interfaces.Unsigned_8;
   --  Replaces the byte at the given one-based index.
   procedure Replace_Element (B : in out Buffer; Index : Positive; Value : Interfaces.Unsigned_8);

   --  Replaces B with a copy of Data.
   procedure Assign (B : in out Buffer; Data : Ada.Streams.Stream_Element_Array);
   --  Returns the buffer contents as a stream-element array.
   function To_Array (B : Buffer) return Ada.Streams.Stream_Element_Array;

   --  Where the bytes are, to copy them in one piece. Valid until the buffer changes;
   --  Null_Address when it is empty.
   function Address (B : Buffer) return System.Address;

   --  Whether the buffers contain equal byte sequences.
   function "=" (Left, Right : Buffer) return Boolean;

private

   type Storage is access Ada.Streams.Stream_Element_Array;

   type Buffer is new Ada.Finalization.Controlled with record
      Data : Storage := null;
   end record;

   overriding procedure Adjust (B : in out Buffer);
   overriding procedure Finalize (B : in out Buffer);

end Crom.Bytes;
