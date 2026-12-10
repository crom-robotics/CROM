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

with Crom.C;
with Crom.Calls;
with Interfaces.C;
with Interfaces.C.Strings;

package body Crom.Topics is

   use type System.Address;
   use type Interfaces.C.size_t;
   use type Interfaces.C.unsigned_char;
   use type Interfaces.Integer_64;

   function Checked (Handle : System.Address; What : String) return System.Address is
   begin
      if Handle = System.Null_Address then
         raise Argument_Error with "this " & What & " is not connected, or was closed";
      end if;
      return Handle;
   end Checked;

   function To_C (Text : String; What : String) return Interfaces.C.char_array is
   begin
      for Ch of Text loop
         if Ch = ASCII.NUL then
            raise Argument_Error with What & " contains a NUL character";
         end if;
      end loop;
      return Interfaces.C.To_C (Text);
   end To_C;

   function To_C (Opt : Options) return Crom.C.Options is
   begin
      return
        (Capacity        => Interfaces.C.size_t (Opt.Capacity),
         Max_Readers     => Interfaces.Unsigned_32 (Opt.Max_Readers),
         Depth           => Interfaces.Unsigned_32 (Opt.Depth),
         Reliable        => Boolean'Pos (Opt.Reliable),
         Transient_Local => Boolean'Pos (Opt.Transient_Local),
         Local           => Boolean'Pos (Opt.Local),
         History         => Interfaces.Unsigned_32 (Opt.History),
         Wait_Free       => Interfaces.Unsigned_32 (Opt.Wait_Free_Readers),
         Fixed           => Boolean'Pos (Opt.Fixed));
   end To_C;

   --  Nanoseconds of a duration for the C interface: never negative, never overflowing.
   function To_Ns (Timeout : Duration) return Interfaces.Integer_64 is
   begin
      if Timeout <= 0.0 then
         return 0;
      elsif Timeout >= 1.0E9 then
         return Interfaces.Integer_64'Last;
      end if;
      return Interfaces.Integer_64 (Long_Float (Timeout) * 1.0E9);
   end To_Ns;

   function To_Info (Info : Crom.C.Sample_Info) return Sample_Info is
     (Seq => Info.Seq, Stamp_Ns => Info.Stamp_Ns, Writer => Info.Writer);

   ------------
   -- Output --
   ------------

   procedure Connect
     (O     : in out Output;
      C     : in out Component'Class;
      Topic : String;
      Opt   : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Connect_Out
              (Handle_Of (C), To_C (Topic, "the topic"), Interfaces.C.To_C (Type_Name),
               C_Opt'Access, Handle'Access)));
      Close (O);
      O.Handle := Handle;
   end Connect;

   --  Encodes a message in the buffer the store lends.
   type Encoder is new Crom.Calls.Filler with record
      M : access constant Message;
   end record;

   overriding function Fill
     (F : in out Encoder; Buffer : System.Address; Capacity : Interfaces.C.size_t)
      return Interfaces.Integer_64;

   overriding function Fill
     (F : in out Encoder; Buffer : System.Address; Capacity : Interfaces.C.size_t)
      return Interfaces.Integer_64
   is
      W : Crom.CDR.Writer;
   begin
      Crom.CDR.Open (W, Buffer, Natural (Interfaces.C.size_t'Min (Capacity, Interfaces.C.size_t (Natural'Last))));
      Encode (F.M.all, W);
      return Interfaces.Integer_64 (Crom.CDR.Size (W));
   end Fill;

   procedure Set (O : in out Output; M : Message; Seq : out Interfaces.Unsigned_64) is
      Local  : aliased constant Message := M;
      Call   : aliased Encoder;
      Number : aliased Interfaces.Unsigned_64 := 0;
      Status : Interfaces.C.int;
   begin
      Call.M := Local'Unchecked_Access;
      Status :=
        Crom.C.Out_Set_With
          (Checked (O.Handle, "output"), Crom.Calls.On_Fill'Access, Call'Address, Number'Access);
      Crom.Calls.Reraise (Call);
      Check (Integer (Status));
      Seq := Number;
   end Set;

   procedure Set (O : in out Output; M : Message) is
      Ignored : Interfaces.Unsigned_64;
   begin
      Set (O, M, Ignored);
   end Set;

   function Topic (O : Output) return String is
     (Interfaces.C.Strings.Value (Crom.C.Out_Topic (Checked (O.Handle, "output"))));

   function Capacity (O : Output) return Natural is
     (Natural (Crom.C.Out_Capacity (Checked (O.Handle, "output"))));

   procedure Remap (O : in out Output; Topic : String) is
   begin
      Check (Integer (Crom.C.Out_Remap (Checked (O.Handle, "output"), To_C (Topic, "the topic"))));
   end Remap;

   procedure Close (O : in out Output) is
      Handle : constant System.Address := O.Handle;
   begin
      O.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Out_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (O : in out Output) is
   begin
      Close (O);
   exception
      when others => null;
   end Finalize;

   -----------
   -- Input --
   -----------

   procedure Connect
     (I     : in out Input;
      C     : in out Component'Class;
      Topic : String;
      Opt   : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Connect_In
              (Handle_Of (C), To_C (Topic, "the topic"), Interfaces.C.To_C (Type_Name),
               C_Opt'Access, Handle'Access)));
      Close (I);
      I.Handle := Handle;
   end Connect;

   procedure Decode_From (Data : System.Address; Len : Interfaces.C.size_t; M : out Message) is
      R : Crom.CDR.Reader;
   begin
      if Len > Interfaces.C.size_t (Natural'Last) then
         raise Message_Error with "the message is too large";
      end if;
      Crom.CDR.Open (R, Data, Natural (Len));
      Decode (M, R);
   end Decode_From;

   --  Takes the newest sample, if there is one that was not taken yet, into I.Value.
   procedure Take (I : in out Input) is
      Data      : aliased System.Address := System.Null_Address;
      Len       : aliased Interfaces.C.size_t := 0;
      Info      : aliased Crom.C.Sample_Info := (0, 0, 0);
      Available : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.In_Take
              (Checked (I.Handle, "input"), Data'Access, Len'Access, Info'Access, Available'Access)));
      if Available /= 0 then
         --  The sample counts as taken even if it cannot be decoded: a bad one is not
         --  retried for ever. The value read before stays if this one is bad.
         declare
            Decoded : Message;
         begin
            Decode_From (Data, Len, Decoded);
            I.Value := Decoded;
            I.Has_Value := True;
            I.Last := To_Info (Info);
         end;
      end if;
   end Take;

   procedure Get (I : in out Input; M : in out Message; Available : out Boolean) is
   begin
      Take (I);
      Available := I.Has_Value;
      if I.Has_Value then
         M := I.Value;
      end if;
   end Get;

   procedure Get_Fresh (I : in out Input; Max_Age : Duration; M : in out Message; Available : out Boolean) is
   begin
      Take (I);
      declare
         Old   : Duration;
         Known : Boolean;
      begin
         Age (I, Old, Known);
         Available := I.Has_Value and then Known and then Old <= Max_Age;
      end;
      if Available then
         M := I.Value;
      end if;
   end Get_Fresh;

   function Updated (I : in out Input) return Boolean is
      Flag : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.In_Updated (Checked (I.Handle, "input"), Flag'Access)));
      return Flag /= 0;
   end Updated;

   function Wait (I : in out Input; Timeout : Duration) return Boolean is
      Flag : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.In_Wait (Checked (I.Handle, "input"), To_Ns (Timeout), Flag'Access)));
      return Flag /= 0;
   end Wait;

   procedure Drain (I : in out Input; Count : out Natural) is

      type Deliverer is new Crom.Calls.Receiver with null record;

      overriding procedure Receive
        (R : in out Deliverer; Data : System.Address; Len : Interfaces.C.size_t; Info : Crom.C.Sample_Info);

      overriding procedure Receive
        (R : in out Deliverer; Data : System.Address; Len : Interfaces.C.size_t; Info : Crom.C.Sample_Info)
      is
         pragma Unreferenced (R);
         Decoded : Message;
      begin
         Decode_From (Data, Len, Decoded);
         Receive (Decoded, To_Info (Info));
         I.Value := Decoded;
         I.Has_Value := True;
         I.Last := To_Info (Info);
      end Receive;

      Call   : aliased Deliverer;
      Number : aliased Interfaces.C.size_t := 0;
      Status : Interfaces.C.int;
   begin
      Status :=
        Crom.C.In_Drain
          (Checked (I.Handle, "input"), Crom.Calls.On_Sample'Access, Call'Address, Number'Access);
      Crom.Calls.Reraise (Call);
      Check (Integer (Status));
      Count := Natural (Number);
   end Drain;

   function Has_Value (I : Input) return Boolean is (I.Has_Value);

   function Info (I : Input) return Sample_Info is (I.Last);

   procedure Age (I : Input; Value : out Duration; Available : out Boolean) is
      Ns   : aliased Interfaces.Integer_64 := 0;
      Flag : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.In_Age (Checked (I.Handle, "input"), Ns'Access, Flag'Access)));
      Available := Flag /= 0;
      Value := (if Available then Duration (Long_Float (Ns) / 1.0E9) else 0.0);
   end Age;

   function Has_Writer (I : Input) return Boolean is
     (Crom.C.In_Has_Writer (Checked (I.Handle, "input")) /= 0);

   function Writers (I : Input) return Natural is
     (Natural (Crom.C.In_Writers (Checked (I.Handle, "input"))));

   function Topic (I : Input) return String is
     (Interfaces.C.Strings.Value (Crom.C.In_Topic (Checked (I.Handle, "input"))));

   function Remap_With (I : in out Input; Topic : String; Wait_Ns : Interfaces.Integer_64) return Boolean is
      Before   : constant String := Crom.Topics.Topic (I);
      Switched : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer (Crom.C.In_Remap (Checked (I.Handle, "input"), To_C (Topic, "the topic"), Wait_Ns, Switched'Access)));
      if Crom.Topics.Topic (I) /= Before then
         I.Has_Value := False;
         I.Last := (others => <>);
      end if;
      return Switched /= 0;
   end Remap_With;

   procedure Remap (I : in out Input; Topic : String) is
      Ignored : constant Boolean := Remap_With (I, Topic, -1);
   begin
      null;
   end Remap;

   function Remap_When_Ready (I : in out Input; Topic : String; Timeout : Duration) return Boolean is
     (Remap_With (I, Topic, To_Ns (Timeout)));

   procedure Close (I : in out Input) is
      Handle : constant System.Address := I.Handle;
   begin
      I.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.In_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (I : in out Input) is
   begin
      Close (I);
   exception
      when others => null;
   end Finalize;

end Crom.Topics;
