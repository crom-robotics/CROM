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

with Crom.Glue;
with Crom.C;
with Crom.Calls;
with Interfaces.C;
with Interfaces.C.Strings;

package body Crom.Topics is

   use type System.Address;
   use type Interfaces.C.size_t;
   use type Interfaces.C.unsigned_char;
   use type Interfaces.Integer_64;

   function Checked (Handle : System.Address; What : String) return System.Address renames Crom.Glue.Checked;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;

   function To_C (Opt : Options) return Crom.C.Options renames Crom.Glue.To_C;

   function To_Ns (D : Duration) return Interfaces.Integer_64 renames Crom.C.To_Ns;

   function To_Info (Info : Crom.C.Sample_Info) return Sample_Info is
     (Seq => Info.Seq, Stamp => To_Time (Info.Stamp_Ns), Writer => Info.Writer, Lost => Info.Lost);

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
      O.Kind := 2;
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

   function Readers (O : Output) return Natural is
     (Natural (Crom.C.Out_Readers (Checked (O.Handle, "output"))));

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
      I.Kind := 1;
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

   --  What the core holds: whether it has a value, its information and which sample of which
   --  binding it is; refusing what was handed out if Refuse.
   procedure Settle
     (I : Input; Refuse : Boolean; Available : out Boolean; Info : out Crom.C.Sample_Info; Which : out Key)
   is
      Flag : aliased Interfaces.C.unsigned_char := 0;
      Got  : aliased Crom.C.Sample_Info := (Crom.C.Sample_Info_Size, 0, 0, 0, 0, 0);
   begin
      Check
        (Integer
           (Crom.C.In_Settle (Checked (I.Handle, "input"), Boolean'Pos (Refuse), Got'Access, Flag'Access)));
      Available := Flag /= 0;
      Info := Got;
      Which := (Generation => Got.Generation, Writer => Got.Writer, Seq => Got.Seq);
   end Settle;

   --  Takes the newest sample, if there is one that was not taken yet, into I.Value: refused
   --  through the core if it cannot be decoded (and Message_Error raised), the value kept.
   procedure Take (I : in out Input) is
      Data      : aliased System.Address := System.Null_Address;
      Len       : aliased Interfaces.C.size_t := 0;
      Info      : aliased Crom.C.Sample_Info := (Crom.C.Sample_Info_Size, 0, 0, 0, 0, 0);
      Available : aliased Interfaces.C.unsigned_char := 0;
      Holds     : Boolean;
      Now       : Crom.C.Sample_Info;
      Which     : Key;
   begin
      Check
        (Integer
           (Crom.C.In_Take
              (Checked (I.Handle, "input"), Data'Access, Len'Access, Info'Access, Available'Access)));
      if Available /= 0 then
         declare
            Decoded : Message;
         begin
            begin
               Decode_From (Data, Len, Decoded);
            exception
               when others =>
                  Settle (I, True, Holds, Now, Which);
                  raise;
            end;
            Settle (I, False, Holds, Now, Which);
            I.Value := Decoded;
            I.Has_Value := True;
            I.Held := Which;
         end;
      else
         Settle (I, False, Holds, Now, Which);
         if not Holds or else Which /= I.Held then
            --  Nothing, or a value this did not decode (another binding): none.
            I.Has_Value := False;
         end if;
      end if;
   end Take;

   --  Whether the core says the value may be used: not past what its writer said.
   function Usable (I : Input) return Boolean is
      Expired : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.In_Expired (Checked (I.Handle, "input"), Expired'Access)));
      return Expired = 0;
   end Usable;

   procedure Get (I : in out Input; M : in out Message; Available : out Boolean) is
   begin
      Take (I);
      Available := I.Has_Value and then Usable (I);
      if Available then
         M := I.Value;
      end if;
   end Get;

   procedure Get_Fresh (I : in out Input; Max_Age : Duration; M : in out Message; Available : out Boolean) is
      Limit : constant Interfaces.Integer_64 := Crom.Glue.Lasting (Max_Age, "max_age");
   begin
      Take (I);
      declare
         Fresh : aliased Interfaces.C.unsigned_char := 0;
      begin
         Check (Integer (Crom.C.In_Fresh (Checked (I.Handle, "input"), Limit, Fresh'Access)));
         Available := I.Has_Value and then Fresh /= 0;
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

      type Decoder is new Crom.Glue.Decode_Code with record
         Any : Boolean := False;
      end record;

      overriding function Decode
        (D : in out Decoder; Data : System.Address; Len : Interfaces.C.size_t; Info : Crom.C.Sample_Info)
         return Interfaces.C.int;

      overriding function Decode
        (D : in out Decoder; Data : System.Address; Len : Interfaces.C.size_t; Info : Crom.C.Sample_Info)
         return Interfaces.C.int
      is
         Decoded : Message;
      begin
         begin
            Decode_From (Data, Len, Decoded);
         exception
            when Error : others =>
               Crom.Glue.Keep (D, Error);
               return Crom.Glue.Status_Message;
         end;
         I.Value := Decoded;
         I.Has_Value := True;
         D.Any := True;
         --  Accepted by what decoding says: what Receive does does not change it.
         begin
            Receive (Decoded, To_Info (Info));
         exception
            when Error : others =>
               Crom.Glue.Keep (D, Error);
         end;
         return 0;
      end Decode;

      Code  : Decoder;
      Holds : Boolean;
      Now   : Crom.C.Sample_Info;
   begin
      begin
         Count := Crom.Glue.Drain_Each (Checked (I.Handle, "input"), Code);
      exception
         when others =>
            if Code.Any then
               Settle (I, False, Holds, Now, I.Held);
            end if;
            raise;
      end;
      if Code.Any then
         Settle (I, False, Holds, Now, I.Held);
      end if;
   end Drain;

   function Has_Value (I : Input) return Boolean is
      Holds : Boolean;
      Now   : Crom.C.Sample_Info;
      Which : Key;
   begin
      Settle (I, False, Holds, Now, Which);
      return Holds;
   end Has_Value;

   function Info (I : Input) return Sample_Info is
      Holds : Boolean;
      Now   : Crom.C.Sample_Info;
      Which : Key;
   begin
      Settle (I, False, Holds, Now, Which);
      return (if Holds then To_Info (Now) else (others => <>));
   end Info;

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

   Remap_At_Once : constant Interfaces.Integer_64 := -1;

   --  What it is bound to now says whether the decoded copy is still its value (Take).
   function Remap_With (I : Input; Topic : String; Wait_Ns : Interfaces.Integer_64) return Boolean is
      Switched : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer (Crom.C.In_Remap (Checked (I.Handle, "input"), To_C (Topic, "the topic"), Wait_Ns, Switched'Access)));
      return Switched /= 0;
   end Remap_With;

   procedure Remap (I : in out Input; Topic : String) is
      --  CROM_REMAP_AT_ONCE: switch without waiting for data.
      Ignored : constant Boolean := Remap_With (I, Topic, Remap_At_Once);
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

   ---------------------------------
   -- Shared values and mailboxes --
   ---------------------------------

   use type Interfaces.Unsigned_64;

   --  Encodes M in Buffer: its size. More than the buffer holds: Too_Large_Error.
   function Encode_In (M : Message; Buffer : System.Address; Capacity : Natural) return Natural is
      W : Crom.CDR.Writer;
   begin
      Crom.CDR.Open (W, Buffer, Capacity);
      Encode (M, W);
      --  The writer counts what does not fit without writing it: never handed on.
      if Crom.CDR.Size (W) > Capacity then
         raise Too_Large_Error
           with "the message takes" & Natural'Image (Crom.CDR.Size (W)) & " bytes, and there is room for"
           & Natural'Image (Capacity);
      end if;
      return Crom.CDR.Size (W);
   end Encode_In;

   --  The largest message of the type, as the core knows it, or why it does not.
   function Room_Of (Name : String) return Positive is
      Room : aliased Interfaces.C.size_t := 0;
   begin
      Check
        (Integer
           (Crom.C.Type_Room
              (To_C (Name, "the name"), To_C (Type_Name, "the type"), 0, Room'Access)));
      return Positive (Room);
   end Room_Of;

   procedure Create (S : in out Shared; Name : String) is
   begin
      Create (S, Name, Room_Of (Name));
   end Create;

   procedure Create (B : in out Mailbox; Name : String; Capacity : Positive) is
   begin
      Create (B, Name, Capacity, Room_Of (Name));
   end Create;

   procedure Create (S : in out Shared; Name : String; Capacity : Positive) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check
        (Integer
           (Crom.C.Shared_Create
              (To_C (Name, "the name of the shared value"), Interfaces.C.size_t (Capacity), Handle'Access)));
      Finalize (S);
      S.Handle := Handle;
      S.Capacity := Capacity;
   end Create;

   procedure Writer (S : in out Shared; W : in out Shared_Writer'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Shared_Writer (Checked (S.Handle, "shared value"), Handle'Access)));
      Finalize (W);
      W.Handle := Handle;
      W.Kind := 4;
      W.Capacity := S.Capacity;
   end Writer;

   procedure Reader (S : in out Shared; R : in out Shared_Reader'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Shared_Reader (Checked (S.Handle, "shared value"), Handle'Access)));
      Finalize (R);
      R.Handle := Handle;
      R.Kind := 3;
      R.Seq := 0;
   end Reader;

   procedure Publish (W : in out Shared_Writer; M : Message; Seq : out Interfaces.Unsigned_64) is
      Buffer : aliased Interfaces.C.char_array (1 .. Interfaces.C.size_t (Natural'Max (W.Capacity, 1)));
      Size   : constant Natural := Encode_In (M, Buffer'Address, W.Capacity);
      Number : aliased Interfaces.Unsigned_64 := 0;
   begin
      Check
        (Integer
           (Crom.C.Shared_Publish
              (Checked (W.Handle, "shared writer"), Buffer'Address, Interfaces.C.size_t (Size), Number'Access)));
      Seq := Number;
   end Publish;

   procedure Publish (W : in out Shared_Writer; M : Message) is
      Ignored : Interfaces.Unsigned_64;
   begin
      Publish (W, M, Ignored);
   end Publish;

   procedure Get (R : in out Shared_Reader; M : in out Message; Available : out Boolean) is
      Data  : aliased System.Address := System.Null_Address;
      Len   : aliased Interfaces.C.size_t := 0;
      Seq   : aliased Interfaces.Unsigned_64 := 0;
      There : aliased Interfaces.C.C_bool := Interfaces.C.False;
   begin
      Check
        (Integer
           (Crom.C.Shared_Get
              (Checked (R.Handle, "shared reader"), Data'Access, Len'Access, Seq'Access, There'Access)));
      Available := Boolean (There);
      if not Available then
         return;
      end if;
      if Seq /= R.Seq then
         declare
            Decoded : Message;
         begin
            Decode_From (Data, Len, Decoded);
            R.Value := Decoded;
            R.Seq := Seq;
         end;
      end if;
      M := R.Value;
   end Get;

   overriding procedure Finalize (S : in out Shared) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Shared_Destroy (Handle);
      end if;
   end Finalize;

   overriding procedure Finalize (W : in out Shared_Writer) is
      Handle : constant System.Address := W.Handle;
   begin
      W.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Shared_Writer_Destroy (Handle);
      end if;
   end Finalize;

   overriding procedure Finalize (R : in out Shared_Reader) is
      Handle : constant System.Address := R.Handle;
   begin
      R.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Shared_Reader_Destroy (Handle);
      end if;
   end Finalize;

   procedure Create (B : in out Mailbox; Name : String; Capacity : Positive; Size : Positive) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check
        (Integer
           (Crom.C.Mailbox_Create
              (To_C (Name, "the name of the mailbox"), Interfaces.C.size_t (Capacity), Interfaces.C.size_t (Size),
               Handle'Access)));
      Finalize (B);
      B.Handle := Handle;
      B.Size := Size;
   end Create;

   procedure Sender (B : in out Mailbox; S : in out Mailbox_Sender'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Mailbox_Sender (Checked (B.Handle, "mailbox"), Handle'Access)));
      Finalize (S);
      S.Handle := Handle;
      S.Kind := 6;
      S.Size := B.Size;
   end Sender;

   procedure Receiver (B : in out Mailbox; R : in out Mailbox_Receiver'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Mailbox_Receiver (Checked (B.Handle, "mailbox"), Handle'Access)));
      Finalize (R);
      R.Handle := Handle;
      R.Kind := 5;
   end Receiver;

   function Send (S : in out Mailbox_Sender; M : Message) return Boolean is
      --  Not given its mailbox yet: said before the message is measured against no room.
      Handle : constant System.Address := Checked (S.Handle, "mailbox sender");
      Buffer : aliased Interfaces.C.char_array (1 .. Interfaces.C.size_t (Natural'Max (S.Size, 1)));
      Size   : constant Natural := Encode_In (M, Buffer'Address, S.Size);
      Sent   : aliased Interfaces.C.C_bool := Interfaces.C.False;
   begin
      Check (Integer (Crom.C.Mailbox_Send (Handle, Buffer'Address, Interfaces.C.size_t (Size), Sent'Access)));
      return Boolean (Sent);
   end Send;

   procedure Drain_Mailbox (R : in out Mailbox_Receiver; Count : out Natural) is
      Data  : aliased System.Address := System.Null_Address;
      Len   : aliased Interfaces.C.size_t := 0;
      There : aliased Interfaces.C.C_bool := Interfaces.C.False;
   begin
      Count := 0;
      loop
         Check
           (Integer
              (Crom.C.Mailbox_Take (Checked (R.Handle, "mailbox receiver"), Data'Access, Len'Access, There'Access)));
         exit when not Boolean (There);
         declare
            Decoded : Message;
         begin
            Decode_From (Data, Len, Decoded);
            Count := Count + 1;
            Receive (Decoded);
         end;
      end loop;
   end Drain_Mailbox;

   overriding procedure Finalize (B : in out Mailbox) is
      Handle : constant System.Address := B.Handle;
   begin
      B.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Mailbox_Destroy (Handle);
      end if;
   end Finalize;

   overriding procedure Finalize (S : in out Mailbox_Sender) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Mailbox_Sender_Destroy (Handle);
      end if;
   end Finalize;

   overriding procedure Finalize (R : in out Mailbox_Receiver) is
      Handle : constant System.Address := R.Handle;
   begin
      R.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Mailbox_Receiver_Destroy (Handle);
      end if;
   end Finalize;

end Crom.Topics;
