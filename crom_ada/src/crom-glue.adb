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


package body Crom.Glue is

   use type System.Address;

   function To_C (Text : String; What : String) return Interfaces.C.char_array is
   begin
      for Ch of Text loop
         if Ch = ASCII.NUL then
            raise Argument_Error with What & " contains a NUL character";
         end if;
      end loop;
      return Interfaces.C.To_C (Text);
   end To_C;

   function Taken (P : Interfaces.C.Strings.chars_ptr) return String is
      use type Interfaces.C.Strings.chars_ptr;
   begin
      if P = Interfaces.C.Strings.Null_Ptr then
         return "";
      end if;
      declare
         Said : constant String := Interfaces.C.Strings.Value (P);
      begin
         Crom.C.String_Free (P);
         return Said;
      end;
   end Taken;

   function To_C (Opt : Options) return Crom.C.Options is
   begin
      return
        (Size            => Crom.C.Options_Size,
         Capacity        => Interfaces.C.size_t (Opt.Capacity),
         Max_Readers     => Interfaces.Unsigned_32 (Opt.Max_Readers),
         Depth           => Interfaces.Unsigned_32 (Opt.Depth),
         Reliable        => Boolean'Pos (Opt.Reliable),
         Transient_Local => Boolean'Pos (Opt.Transient_Local),
         Local           => Boolean'Pos (Opt.Local),
         History         => Interfaces.Unsigned_32 (Opt.History),
         Wait_Free       => Interfaces.Unsigned_32 (Opt.Wait_Free_Readers),
         Fixed           => Boolean'Pos (Opt.Fixed),
         Integrity       => Boolean'Pos (Opt.Integrity),
         --  A negative one is none, as zero.
         Valid_For_Ns    =>
           (if Opt.Valid_For > 0.0 then Interfaces.Unsigned_64 (Crom.C.To_Ns (Opt.Valid_For)) else 0));
   end To_C;

   function Checked (Handle : System.Address; What : String) return System.Address is
   begin
      if Handle = System.Null_Address then
         raise Argument_Error with "this " & What & " is not connected, or was closed";
      end if;
      return Handle;
   end Checked;

   function Encoded (M : Message) return Ada.Streams.Stream_Element_Array is
      Measure : Crom.CDR.Writer;
   begin
      Crom.CDR.Open (Measure, System.Null_Address, 0);
      Encode (M, Measure);
      declare
         Bytes : aliased Ada.Streams.Stream_Element_Array
           (1 .. Ada.Streams.Stream_Element_Offset (Crom.CDR.Size (Measure)));
         W     : Crom.CDR.Writer;
      begin
         Crom.CDR.Open (W, Bytes'Address, Bytes'Length);
         Encode (M, W);
         return Bytes;
      end;
   end Encoded;

   procedure Decoded (Data : System.Address; Len : Interfaces.C.size_t; M : out Message) is
      R : Crom.CDR.Reader;
   begin
      Crom.CDR.Open (R, Data, Natural (Len));
      Decode (M, R);
   end Decoded;

end Crom.Glue;
