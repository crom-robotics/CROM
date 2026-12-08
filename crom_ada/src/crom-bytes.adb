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

with Ada.Unchecked_Deallocation;

package body Crom.Bytes is

   use Ada.Streams;

   procedure Free is new Ada.Unchecked_Deallocation (Stream_Element_Array, Storage);

   function Length (B : Buffer) return Natural is (if B.Data = null then 0 else B.Data'Length);

   procedure Set_Length (B : in out Buffer; Length : Natural) is
      Old : Storage := B.Data;
   begin
      if Length = Crom.Bytes.Length (B) then
         return;
      end if;
      if Length = 0 then
         B.Data := null;
      else
         B.Data := new Stream_Element_Array'(1 .. Stream_Element_Offset (Length) => 0);
         if Old /= null then
            declare
               Kept : constant Stream_Element_Offset :=
                 Stream_Element_Offset'Min (Old'Length, Stream_Element_Offset (Length));
            begin
               B.Data (1 .. Kept) := Old (1 .. Kept);
            end;
         end if;
      end if;
      Free (Old);
   end Set_Length;

   function Element (B : Buffer; Index : Positive) return Interfaces.Unsigned_8 is
   begin
      if Index > Length (B) then
         raise Constraint_Error with "index" & Positive'Image (Index) & " is past the end of the buffer";
      end if;
      return Interfaces.Unsigned_8 (B.Data (Stream_Element_Offset (Index)));
   end Element;

   procedure Replace_Element (B : in out Buffer; Index : Positive; Value : Interfaces.Unsigned_8) is
   begin
      if Index > Length (B) then
         raise Constraint_Error with "index" & Positive'Image (Index) & " is past the end of the buffer";
      end if;
      B.Data (Stream_Element_Offset (Index)) := Stream_Element (Value);
   end Replace_Element;

   procedure Assign (B : in out Buffer; Data : Stream_Element_Array) is
      Old : Storage := B.Data;
   begin
      if Data'Length = 0 then
         B.Data := null;
      else
         B.Data := new Stream_Element_Array (1 .. Data'Length);
         B.Data.all := Data;
      end if;
      Free (Old);
   end Assign;

   function To_Array (B : Buffer) return Stream_Element_Array is
      Empty : constant Stream_Element_Array (1 .. 0) := (others => 0);
   begin
      return (if B.Data = null then Empty else B.Data.all);
   end To_Array;

   function Address (B : Buffer) return System.Address is
     (if B.Data = null then System.Null_Address else B.Data (B.Data'First)'Address);

   function "=" (Left, Right : Buffer) return Boolean is
   begin
      if Length (Left) /= Length (Right) then
         return False;
      end if;
      return Left.Data = null or else Left.Data.all = Right.Data.all;
   end "=";

   overriding procedure Adjust (B : in out Buffer) is
   begin
      if B.Data /= null then
         B.Data := new Stream_Element_Array'(B.Data.all);
      end if;
   end Adjust;

   overriding procedure Finalize (B : in out Buffer) is
   begin
      Free (B.Data);
   end Finalize;

end Crom.Bytes;
