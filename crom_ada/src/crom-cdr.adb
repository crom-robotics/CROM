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

with Ada.Unchecked_Conversion;
with System.Storage_Elements;

package body Crom.CDR is

   use Ada.Strings.Unbounded;
   use Interfaces;
   use System.Storage_Elements;
   use type System.Address;
   use type System.Bit_Order;

   pragma Compile_Time_Error
     (System.Default_Bit_Order /= System.Low_Order_First, "Crom.CDR supports little-endian machines only");

   subtype Bytes_2 is Storage_Array (1 .. 2);
   subtype Bytes_4 is Storage_Array (1 .. 4);
   subtype Bytes_8 is Storage_Array (1 .. 8);

   function To_Bytes is new Ada.Unchecked_Conversion (Unsigned_16, Bytes_2);
   function To_Bytes is new Ada.Unchecked_Conversion (Unsigned_32, Bytes_4);
   function To_Bytes is new Ada.Unchecked_Conversion (Unsigned_64, Bytes_8);
   function From_Bytes is new Ada.Unchecked_Conversion (Bytes_2, Unsigned_16);
   function From_Bytes is new Ada.Unchecked_Conversion (Bytes_4, Unsigned_32);
   function From_Bytes is new Ada.Unchecked_Conversion (Bytes_8, Unsigned_64);
   function To_U8 is new Ada.Unchecked_Conversion (Integer_8, Unsigned_8);
   function To_U16 is new Ada.Unchecked_Conversion (Integer_16, Unsigned_16);
   function To_U32 is new Ada.Unchecked_Conversion (Integer_32, Unsigned_32);
   function To_U64 is new Ada.Unchecked_Conversion (Integer_64, Unsigned_64);
   function To_U32 is new Ada.Unchecked_Conversion (IEEE_Float_32, Unsigned_32);
   function To_U64 is new Ada.Unchecked_Conversion (IEEE_Float_64, Unsigned_64);
   function To_I8 is new Ada.Unchecked_Conversion (Unsigned_8, Integer_8);
   function To_I16 is new Ada.Unchecked_Conversion (Unsigned_16, Integer_16);
   function To_I32 is new Ada.Unchecked_Conversion (Unsigned_32, Integer_32);
   function To_I64 is new Ada.Unchecked_Conversion (Unsigned_64, Integer_64);
   function To_F32 is new Ada.Unchecked_Conversion (Unsigned_32, IEEE_Float_32);
   function To_F64 is new Ada.Unchecked_Conversion (Unsigned_64, IEEE_Float_64);

   procedure Fail (What : String) with No_Return;

   procedure Fail (What : String) is
   begin
      raise Crom.Message_Error with What;
   end Fail;

   ------------
   -- Writer --
   ------------

   --  Copies Count bytes from Source if they fit; counts them in any case.
   procedure Raw (W : in out Writer; Source : System.Address; Count : Natural) is
   begin
      if Count = 0 then
         return;
      end if;
      if Count <= W.Capacity and then W.Position <= W.Capacity - Count then
         declare
            From : Storage_Array (1 .. Storage_Offset (Count)) with Import, Address => Source;
            To   : Storage_Array (1 .. Storage_Offset (Count))
              with Import, Address => W.Buffer + Storage_Offset (W.Position);
         begin
            To := From;
         end;
      end if;
      --  Saturates instead of overflowing: a message this large never fits anyway.
      W.Position := (if Count > Natural'Last - W.Position then Natural'Last else W.Position + Count);
   end Raw;

   procedure Raw (W : in out Writer; Data : Storage_Array) is
   begin
      Raw (W, Data'Address, Data'Length);
   end Raw;

   procedure Align (W : in out Writer; Alignment : Positive) is
      Zeros     : constant Storage_Array (1 .. 8) := (others => 0);
      Misplaced : constant Natural := (W.Position - Header_Size) mod Alignment;
   begin
      if Misplaced /= 0 and then W.Position /= Natural'Last then
         Raw (W, Zeros (1 .. Storage_Offset (Alignment - Misplaced)));
      end if;
   end Align;

   procedure Open (W : out Writer; Buffer : System.Address; Capacity : Natural) is
   begin
      W.Buffer := Buffer;
      W.Capacity := (if Buffer = System.Null_Address then 0 else Capacity);
      W.Position := 0;
      Raw (W, Storage_Array'(0, 1, 0, 0));
   end Open;

   function Size (W : Writer) return Natural is (W.Position);

   procedure Put (W : in out Writer; V : Unsigned_8) is
   begin
      Raw (W, Storage_Array'(1 => Storage_Element (V)));
   end Put;

   procedure Put (W : in out Writer; V : Boolean) is
   begin
      Put (W, Unsigned_8'(if V then 1 else 0));
   end Put;

   procedure Put (W : in out Writer; V : Unsigned_16) is
   begin
      Align (W, 2);
      Raw (W, To_Bytes (V));
   end Put;

   procedure Put (W : in out Writer; V : Unsigned_32) is
   begin
      Align (W, 4);
      Raw (W, To_Bytes (V));
   end Put;

   procedure Put (W : in out Writer; V : Unsigned_64) is
   begin
      Align (W, 8);
      Raw (W, To_Bytes (V));
   end Put;

   procedure Put (W : in out Writer; V : Integer_8) is
   begin
      Put (W, To_U8 (V));
   end Put;

   procedure Put (W : in out Writer; V : Integer_16) is
   begin
      Put (W, To_U16 (V));
   end Put;

   procedure Put (W : in out Writer; V : Integer_32) is
   begin
      Put (W, To_U32 (V));
   end Put;

   procedure Put (W : in out Writer; V : Integer_64) is
   begin
      Put (W, To_U64 (V));
   end Put;

   procedure Put (W : in out Writer; V : IEEE_Float_32) is
   begin
      Put (W, To_U32 (V));
   end Put;

   procedure Put (W : in out Writer; V : IEEE_Float_64) is
   begin
      Put (W, To_U64 (V));
   end Put;

   procedure Put_Length (W : in out Writer; Count : Natural) is
   begin
      --  A Natural always fits in the 32 bits of a length.
      Put (W, Unsigned_32 (Count));
   end Put_Length;

   procedure Put (W : in out Writer; V : Unbounded_String) is
      Text : constant String := To_String (V);
   begin
      for Ch of Text loop
         if Ch = ASCII.NUL then
            Fail ("a string cannot contain a NUL character");
         end if;
      end loop;
      if Text'Length = Natural'Last then
         Fail ("a string is too long for a message");
      end if;
      Put_Length (W, Text'Length + 1);
      Raw (W, Text'Address, Text'Length);
      Raw (W, Storage_Array'(1 => 0));
   end Put;

   procedure Put (W : in out Writer; V : Crom.Bytes.Buffer) is
   begin
      Put_Length (W, Crom.Bytes.Length (V));
      Raw (W, Crom.Bytes.Address (V), Crom.Bytes.Length (V));
   end Put;

   ------------
   -- Reader --
   ------------

   procedure Open (R : out Reader; Data : System.Address; Size : Natural) is
   begin
      R.Data := Data;
      R.Size := Size;
      R.Position := 0;
      if Data = System.Null_Address or else Size < Header_Size then
         Fail ("the message is shorter than its header");
      end if;
      declare
         Header : Storage_Array (1 .. Header_Size) with Import, Address => Data;
      begin
         if Header (1) /= 0 or else Header (2) /= 1 then
            Fail ("unsupported message encoding");
         end if;
      end;
      R.Position := Header_Size;
   end Open;

   function Remaining (R : Reader) return Natural is (R.Size - R.Position);

   --  Where the next Count bytes are; they are counted as read.
   function Take (R : in out Reader; Count : Natural) return System.Address is
      Start : constant System.Address := R.Data + Storage_Offset (R.Position);
   begin
      if Count > Remaining (R) then
         Fail ("the message is truncated");
      end if;
      R.Position := R.Position + Count;
      return Start;
   end Take;

   procedure Align (R : in out Reader; Alignment : Positive) is
      Misplaced : constant Natural := (R.Position - Header_Size) mod Alignment;
      Ignored   : System.Address;
   begin
      if Misplaced /= 0 then
         Ignored := Take (R, Alignment - Misplaced);
      end if;
   end Align;

   procedure Get (R : in out Reader; V : out Unsigned_8) is
      Byte : Storage_Element with Import, Address => Take (R, 1);
   begin
      V := Unsigned_8 (Byte);
   end Get;

   procedure Get (R : in out Reader; V : out Boolean) is
      Byte : Unsigned_8;
   begin
      Get (R, Byte);
      --  Only 0 and 1 are booleans.
      if Byte > 1 then
         Fail ("invalid boolean");
      end if;
      V := Byte = 1;
   end Get;

   procedure Get (R : in out Reader; V : out Unsigned_16) is
   begin
      Align (R, 2);
      declare
         Raw : Bytes_2 with Import, Address => Take (R, 2);
      begin
         V := From_Bytes (Raw);
      end;
   end Get;

   procedure Get (R : in out Reader; V : out Unsigned_32) is
   begin
      Align (R, 4);
      declare
         Raw : Bytes_4 with Import, Address => Take (R, 4);
      begin
         V := From_Bytes (Raw);
      end;
   end Get;

   procedure Get (R : in out Reader; V : out Unsigned_64) is
   begin
      Align (R, 8);
      declare
         Raw : Bytes_8 with Import, Address => Take (R, 8);
      begin
         V := From_Bytes (Raw);
      end;
   end Get;

   procedure Get (R : in out Reader; V : out Integer_8) is
      U : Unsigned_8;
   begin
      Get (R, U);
      V := To_I8 (U);
   end Get;

   procedure Get (R : in out Reader; V : out Integer_16) is
      U : Unsigned_16;
   begin
      Get (R, U);
      V := To_I16 (U);
   end Get;

   procedure Get (R : in out Reader; V : out Integer_32) is
      U : Unsigned_32;
   begin
      Get (R, U);
      V := To_I32 (U);
   end Get;

   procedure Get (R : in out Reader; V : out Integer_64) is
      U : Unsigned_64;
   begin
      Get (R, U);
      V := To_I64 (U);
   end Get;

   procedure Get (R : in out Reader; V : out IEEE_Float_32) is
      U : Unsigned_32;
   begin
      Get (R, U);
      V := To_F32 (U);
   end Get;

   procedure Get (R : in out Reader; V : out IEEE_Float_64) is
      U : Unsigned_64;
   begin
      Get (R, U);
      V := To_F64 (U);
   end Get;

   procedure Get_Count (R : in out Reader; Min_Size : Positive; Count : out Natural) is
      Raw : Unsigned_32;
   begin
      Get (R, Raw);
      if Unsigned_64 (Raw) > Unsigned_64 (Remaining (R) / Min_Size) then
         Fail ("the message is truncated");
      end if;
      Count := Natural (Raw);
   end Get_Count;

   --  Whether Text is well-formed UTF-8.
   function Valid_UTF8 (Text : String) return Boolean is
      I : Natural := Text'First;
   begin
      while I <= Text'Last loop
         declare
            C     : constant Natural := Character'Pos (Text (I));
            Extra : Natural;
            Code  : Natural;
         begin
            if C < 16#80# then
               Extra := 0;
               Code := C;
            elsif C in 16#C2# .. 16#DF# then
               Extra := 1;
               Code := C mod 16#20#;
            elsif C in 16#E0# .. 16#EF# then
               Extra := 2;
               Code := C mod 16#10#;
            elsif C in 16#F0# .. 16#F4# then
               Extra := 3;
               Code := C mod 16#08#;
            else
               return False;
            end if;
            if Text'Last - I < Extra then
               return False;
            end if;
            for K in 1 .. Extra loop
               declare
                  Next : constant Natural := Character'Pos (Text (I + K));
               begin
                  if Next not in 16#80# .. 16#BF# then
                     return False;
                  end if;
                  Code := Code * 16#40# + Next mod 16#40#;
               end;
            end loop;
            --  Overlong forms, surrogates and values past the last code point.
            if (Extra = 2 and then Code < 16#800#)
              or else (Extra = 3 and then Code < 16#1_0000#)
              or else Code in 16#D800# .. 16#DFFF#
              or else Code > 16#10_FFFF#
            then
               return False;
            end if;
            I := I + Extra + 1;
         end;
      end loop;
      return True;
   end Valid_UTF8;

   procedure Get (R : in out Reader; V : out Unbounded_String) is
      Length : Natural;
   begin
      Get_Count (R, 1, Length);
      declare
         Raw  : String (1 .. Length) with Import, Address => Take (R, Length);
         --  The length counts a terminating NUL; zero means an empty string without one.
         Last : constant Natural := (if Length = 0 then 0 else Length - 1);
      begin
         if Length /= 0 and then Raw (Length) /= ASCII.NUL then
            Fail ("string without terminator");
         end if;
         if not Valid_UTF8 (Raw (1 .. Last)) then
            Fail ("string is not UTF-8");
         end if;
         V := To_Unbounded_String (Raw (1 .. Last));
      end;
   end Get;

   procedure Get (R : in out Reader; V : out Crom.Bytes.Buffer) is
      Count : Natural;
   begin
      Get_Count (R, 1, Count);
      Crom.Bytes.Set_Length (V, Count);
      if Count /= 0 then
         declare
            From : Storage_Array (1 .. Storage_Offset (Count)) with Import, Address => Take (R, Count);
            To   : Storage_Array (1 .. Storage_Offset (Count))
              with Import, Address => Crom.Bytes.Address (V);
         begin
            To := From;
         end;
      end if;
   end Get;

   procedure Check_Bound (Length : Natural; Bound : Natural; What : String) is
   begin
      if Length > Bound then
         Fail (What & ": length" & Natural'Image (Length) & " exceeds the bound" & Natural'Image (Bound));
      end if;
   end Check_Bound;

   function UTF8_Length (Text : Unbounded_String) return Natural is
      Count : Natural := 0;
   begin
      for I in 1 .. Length (Text) loop
         --  Every byte that is not a continuation starts a character.
         if Character'Pos (Element (Text, I)) not in 16#80# .. 16#BF# then
            Count := Count + 1;
         end if;
      end loop;
      return Count;
   end UTF8_Length;

end Crom.CDR;
