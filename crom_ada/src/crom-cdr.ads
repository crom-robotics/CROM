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

--  The small runtime the generated message code uses: CDR, as ROS 2 puts messages on
--  the wire. A message starts with a 4-byte header and its fields follow, each aligned
--  to its own size counting from the end of the header. Everything is little endian.

with Ada.Strings.Unbounded;
with Crom.Bytes;
with Interfaces;
with System;

package Crom.CDR is

   --  Number of bytes in the CDR encapsulation header.
   Header_Size : constant := 4;

   --  Writes a message into a buffer. It never writes past the buffer: when the message
   --  does not fit, it keeps counting, so that Size tells how much room was needed.
   type Writer is limited private;

   --  Buffer may be Null_Address if Capacity is 0: nothing is written, only measured.
   procedure Open (W : out Writer; Buffer : System.Address; Capacity : Natural);

   --  Size of the message so far, header included.
   function Size (W : Writer) return Natural;

   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Boolean);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Unsigned_8);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Unsigned_16);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Unsigned_32);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Unsigned_64);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Integer_8);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Integer_16);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Integer_32);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.Integer_64);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.IEEE_Float_32);
   --  Writes the value at its CDR alignment in the output buffer.
   procedure Put (W : in out Writer; V : Interfaces.IEEE_Float_64);

   --  A string: its length counting the terminator, the text and the terminator.
   procedure Put (W : in out Writer; V : Ada.Strings.Unbounded.Unbounded_String);

   --  A wstring: the count of its UTF-16 units, then each one in four bytes (as ROS 2 puts it
   --  on the wire). The text is UTF-8, as every string of CROM.
   procedure Put_WString (W : in out Writer; V : Ada.Strings.Unbounded.Unbounded_String);

   --  A sequence of bytes: its length and the bytes, in one piece.
   procedure Put (W : in out Writer; V : Crom.Bytes.Buffer);

   --  The length of a sequence.
   procedure Put_Length (W : in out Writer; Count : Natural);

   --  Reads a message from a buffer. Anything that does not fit what it finds raises
   --  Crom.Message_Error.
   type Reader is limited private;

   --  Opens a reader on a buffer of Size bytes. The buffer must outlive the reader.
   procedure Open (R : out Reader; Data : System.Address; Size : Natural);

   --  Bytes not read yet.
   function Remaining (R : Reader) return Natural;

   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Boolean);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Unsigned_8);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Unsigned_16);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Unsigned_32);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Unsigned_64);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Integer_8);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Integer_16);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Integer_32);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.Integer_64);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.IEEE_Float_32);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Interfaces.IEEE_Float_64);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Ada.Strings.Unbounded.Unbounded_String);
   --  Reads the next value of this type at its CDR alignment.
   procedure Get (R : in out Reader; V : out Crom.Bytes.Buffer);

   --  A wstring: UTF-16 units of four bytes each, decoded into UTF-8 text.
   procedure Get_WString (R : in out Reader; V : out Ada.Strings.Unbounded.Unbounded_String);

   --  The length of a sequence whose elements take at least Min_Size bytes each. A
   --  length the rest of the message cannot hold is refused before anything is reserved.
   procedure Get_Count (R : in out Reader; Min_Size : Positive; Count : out Natural);

   --  Raises Crom.Message_Error if Length exceeds the bound declared for a field.
   procedure Check_Bound (Length : Natural; Bound : Natural; What : String);

   --  Number of characters (code points) of a string, which is what bounds count. Raises
   --  Crom.Message_Error if it is not text by the core's rule (UTF-8 without NUL).
   function UTF8_Length (Text : Ada.Strings.Unbounded.Unbounded_String) return Natural;

   --  Number of UTF-16 units of a text, which is what the bound of a wstring counts. Raises
   --  Crom.Message_Error if it is not text by the core's rule.
   function UTF16_Length (Text : Ada.Strings.Unbounded.Unbounded_String) return Natural;

private

   type Writer is limited record
      Buffer   : System.Address := System.Null_Address;
      Capacity : Natural := 0;
      Position : Natural := 0;
   end record;

   type Reader is limited record
      Data     : System.Address := System.Null_Address;
      Size     : Natural := 0;
      Position : Natural := 0;
   end record;

end Crom.CDR;
