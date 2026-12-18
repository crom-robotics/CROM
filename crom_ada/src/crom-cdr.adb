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
with Crom.C;
with Interfaces.C.Strings;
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
   function Text (Data : System.Address; Size : Natural) return Natural;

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
      Checked : constant Natural := CDR.Text (Text'Address, Text'Length) with Unreferenced;
   begin
      if Text'Length = Natural'Last then
         Fail ("a string is too long for a message");
      end if;
      Put_Length (W, Text'Length + 1);
      Raw (W, Text'Address, Text'Length);
      Raw (W, Storage_Array'(1 => 0));
   end Put;

   --  The UTF-16 units of a text already checked by the core's rule (UTF-8), in order.
   procedure For_Each_Unit (Text : String; Unit : not null access procedure (U : Unsigned_16)) is
      I : Natural := Text'First;
   begin
      while I <= Text'Last loop
         declare
            Byte  : constant Unsigned_32 := Character'Pos (Text (I));
            Extra : constant Natural :=
              (if Byte < 16#80# then 0 elsif Byte < 16#E0# then 1 elsif Byte < 16#F0# then 2 else 3);
            Point : Unsigned_32 :=
              (if Extra = 0 then Byte else Byte and Shift_Right (16#3F#, Extra));
         begin
            for K in 1 .. Extra loop
               Point := Shift_Left (Point, 6) or (Character'Pos (Text (I + K)) and 16#3F#);
            end loop;
            I := I + Extra + 1;
            if Point >= 16#1_0000# then
               Point := Point - 16#1_0000#;
               Unit (Unsigned_16 (16#D800# + Shift_Right (Point, 10)));
               Unit (Unsigned_16 (16#DC00# + (Point and 16#3FF#)));
            else
               Unit (Unsigned_16 (Point));
            end if;
         end;
      end loop;
   end For_Each_Unit;

   function UTF16_Length (Text : Unbounded_String) return Natural is
      Raw     : constant String := To_String (Text);
      Checked : constant Natural := CDR.Text (Raw'Address, Raw'Length) with Unreferenced;
      Units   : Natural := 0;
      procedure Count (U : Unsigned_16) is
         pragma Unreferenced (U);
      begin
         Units := Units + 1;
      end Count;
   begin
      For_Each_Unit (Raw, Count'Access);
      return Units;
   end UTF16_Length;

   procedure Put_WString (W : in out Writer; V : Unbounded_String) is
      Raw : constant String := To_String (V);
      procedure Put_Unit (U : Unsigned_16) is
      begin
         Put (W, Unsigned_32 (U));
      end Put_Unit;
   begin
      Put_Length (W, UTF16_Length (V));
      For_Each_Unit (Raw, Put_Unit'Access);
   end Put_WString;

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

   --  The core's one rule for the text of a string (UTF-8 without NUL), both ways; its
   --  characters (code points), which is what bounds count.
   function Text (Data : System.Address; Size : Natural) return Natural is
      use type Interfaces.C.int;
      Characters : aliased Interfaces.C.size_t := 0;
   begin
      if Crom.C.CDR_Text
          ((if Size = 0 then System.Null_Address else Data), Interfaces.C.size_t (Size), Characters'Access) /= 0
      then
         Fail (Interfaces.C.Strings.Value (Crom.C.Last_Error));
      end if;
      return Natural (Characters);
   end Text;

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
         declare
            Checked : constant Natural := Text (Raw'Address, Last) with Unreferenced;
         begin
            V := To_Unbounded_String (Raw (1 .. Last));
         end;
      end;
   end Get;

   procedure Get_WString (R : in out Reader; V : out Unbounded_String) is
      Count : Natural;
      Text  : Unbounded_String;

      procedure Append_Point (Point : Unsigned_32) is
         procedure Byte (B : Unsigned_32) is
         begin
            Append (Text, Character'Val (B));
         end Byte;
      begin
         if Point < 16#80# then
            Byte (Point);
         elsif Point < 16#800# then
            Byte (16#C0# or Shift_Right (Point, 6));
            Byte (16#80# or (Point and 16#3F#));
         elsif Point < 16#1_0000# then
            Byte (16#E0# or Shift_Right (Point, 12));
            Byte (16#80# or (Shift_Right (Point, 6) and 16#3F#));
            Byte (16#80# or (Point and 16#3F#));
         else
            Byte (16#F0# or Shift_Right (Point, 18));
            Byte (16#80# or (Shift_Right (Point, 12) and 16#3F#));
            Byte (16#80# or (Shift_Right (Point, 6) and 16#3F#));
            Byte (16#80# or (Point and 16#3F#));
         end if;
      end Append_Point;
   begin
      Get_Count (R, 4, Count);
      --  Unit by unit, nothing kept but the text: a long one does not fill the stack.
      declare
         Left : Natural := Count;

         function Next return Unsigned_32 is
            U : Unsigned_32;
         begin
            Get (R, U);
            Left := Left - 1;
            if U > 16#FFFF# then
               Fail ("a wstring unit that is not UTF-16");
            end if;
            return U;
         end Next;
      begin
         while Left > 0 loop
            declare
               U : constant Unsigned_32 := Next;
            begin
               if U in 16#D800# .. 16#DBFF# then
                  if Left = 0 then
                     Fail ("a wstring that is not UTF-16");
                  end if;
                  declare
                     Low : constant Unsigned_32 := Next;
                  begin
                     if Low not in 16#DC00# .. 16#DFFF# then
                        Fail ("a wstring that is not UTF-16");
                     end if;
                     Append_Point (16#1_0000# + Shift_Left (U - 16#D800#, 10) + (Low - 16#DC00#));
                  end;
               elsif U in 16#DC00# .. 16#DFFF# then
                  Fail ("a wstring that is not UTF-16");
               else
                  Append_Point (U);
               end if;
            end;
         end loop;
      end;
      declare
         Raw     : constant String := To_String (Text);
         Checked : constant Natural := CDR.Text (Raw'Address, Raw'Length) with Unreferenced;
      begin
         V := Text;
      end;
   end Get_WString;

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
      Raw : constant String := To_String (Text);
   begin
      return CDR.Text (Raw'Address, Raw'Length);
   end UTF8_Length;

end Crom.CDR;
