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
with Interfaces.C;
with Crom.C;
with Crom.Glue;

package body Crom.Values is

   use type System.Address;
   use type Interfaces.C.unsigned_char;
   use type Interfaces.Unsigned_32;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;
   function Checked (Handle : System.Address; What : String) return System.Address renames Crom.Glue.Checked;

   --  A shared state keeps 2 buffers and one per reader, 16 readers at most (crom_shared_*).
   Shared_Buffers : constant := 18;

   protected body Counter is
      procedure Add is
      begin
         Users := Users + 1;
      end Add;

      procedure Drop (Last : out Boolean) is
      begin
         Users := Users - 1;
         Last := Users = 0;
      end Drop;
   end Counter;

   procedure Free is new Ada.Unchecked_Deallocation (Store, Store_Access);

   --  One user less; the last frees the values.
   procedure Release (Values : in out Store_Access) is
      Last : Boolean;
   begin
      if Values /= null then
         Values.Users.Drop (Last);
         if Last then
            Free (Values);
         end if;
         Values := null;
      end if;
   end Release;

   function Shared_By (Values : Store_Access) return Store_Access is
   begin
      Values.Users.Add;
      return Values;
   end Shared_By;

   --  The cell the core named, which must be one of these.
   function Cell (Values : Store_Access; Index : Interfaces.Unsigned_32) return Interfaces.Unsigned_32 is
   begin
      if Index > Values.Last then
         raise Internal_Error with "the library named a cell this binding does not keep";
      end if;
      return Index;
   end Cell;

   --------------------
   -- Shared states --
   --------------------

   procedure Create (S : in out Shared; Name : String) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      --  Capacity 0: the program keeps the values (ABI 1.2).
      Check (Integer (Crom.C.Shared_Create (To_C (Name, "the name of the shared state"), 0, Handle'Access)));
      Finalize (S);
      S.Handle := Handle;
      S.Values := new Store (Shared_Buffers - 1);
   end Create;

   procedure Writer (S : in out Shared; W : in out Shared_Writer'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Shared_Writer (Checked (S.Handle, "shared state"), Handle'Access)));
      Finalize (W);
      W.Handle := Handle;
      W.Kind := 4;
      W.Values := Shared_By (S.Values);
   end Writer;

   procedure Reader (S : in out Shared; R : in out Shared_Reader'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Shared_Reader (Checked (S.Handle, "shared state"), Handle'Access)));
      Finalize (R);
      R.Handle := Handle;
      R.Kind := 3;
      R.Values := Shared_By (S.Values);
   end Reader;

   procedure Publish_In_Place (W : in out Shared_Writer; Seq : out Interfaces.Unsigned_64) is
      Idx    : aliased Interfaces.Unsigned_32 := 0;
      Number : aliased Interfaces.Unsigned_64 := 0;
   begin
      Check (Integer (Crom.C.Shared_Begin (Checked (W.Handle, "shared writer"), Idx'Access)));
      --  Until it commits, nobody else looks at this buffer.
      Fill (W.Values.Cells (Cell (W.Values, Idx)));
      Check (Integer (Crom.C.Shared_Commit (W.Handle, Number'Access)));
      Seq := Number;
   end Publish_In_Place;

   procedure Publish (W : in out Shared_Writer; V : Value; Seq : out Interfaces.Unsigned_64) is
      procedure Copy (Into : in out Value) is
      begin
         Into := V;
      end Copy;
      procedure Copied is new Publish_In_Place (Copy);
   begin
      Copied (W, Seq);
   end Publish;

   procedure Publish (W : in out Shared_Writer; V : Value) is
      Ignored : Interfaces.Unsigned_64;
   begin
      Publish (W, V, Ignored);
   end Publish;

   procedure Read (R : in out Shared_Reader; Available : out Boolean) is
      Idx    : aliased Interfaces.Unsigned_32 := 0;
      Number : aliased Interfaces.Unsigned_64 := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Shared_Pin (Checked (R.Handle, "shared reader"), Idx'Access, Number'Access, Is_One'Access)));
      Available := Is_One /= 0;
      if Available then
         R.Seq := Number;
         --  Pinned: the writer keeps away from it until the next call on this reader.
         Look (R.Values.Cells (Cell (R.Values, Idx)));
      end if;
   end Read;

   procedure Get (R : in out Shared_Reader; V : out Value; Available : out Boolean) is
      Latest : Value;
      procedure Copy (From : Value) is
      begin
         Latest := From;
      end Copy;
      procedure Copied is new Read (Copy);
   begin
      Copied (R, Available);
      if Available then
         V := Latest;
      end if;
   end Get;

   function Seq (R : Shared_Reader) return Interfaces.Unsigned_64 is (R.Seq);

   overriding procedure Finalize (S : in out Shared) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Shared_Destroy (Handle);
      end if;
      Release (S.Values);
   end Finalize;

   overriding procedure Finalize (W : in out Shared_Writer) is
      Handle : constant System.Address := W.Handle;
   begin
      W.Handle := System.Null_Address;
      W.Kind := 0;
      if Handle /= System.Null_Address then
         Crom.C.Shared_Writer_Destroy (Handle);
      end if;
      Release (W.Values);
   end Finalize;

   overriding procedure Finalize (R : in out Shared_Reader) is
      Handle : constant System.Address := R.Handle;
   begin
      R.Handle := System.Null_Address;
      R.Kind := 0;
      if Handle /= System.Null_Address then
         Crom.C.Shared_Reader_Destroy (Handle);
      end if;
      Release (R.Values);
   end Finalize;

   ---------------
   -- Mailboxes --
   ---------------

   procedure Create (B : in out Mailbox; Name : String; Capacity : Positive) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      --  Size 0: the program keeps the notices (ABI 1.2).
      Check
        (Integer
           (Crom.C.Mailbox_Create
              (To_C (Name, "the name of the mailbox"), Interfaces.C.size_t (Capacity), 0, Handle'Access)));
      Finalize (B);
      B.Handle := Handle;
      B.Values := new Store (Interfaces.Unsigned_32 (Capacity - 1));
   end Create;

   procedure Sender (B : in out Mailbox; S : in out Mailbox_Sender'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Mailbox_Sender (Checked (B.Handle, "mailbox"), Handle'Access)));
      Finalize (S);
      S.Handle := Handle;
      S.Kind := 6;
      S.Values := Shared_By (B.Values);
   end Sender;

   procedure Receiver (B : in out Mailbox; R : in out Mailbox_Receiver'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Mailbox_Receiver (Checked (B.Handle, "mailbox"), Handle'Access)));
      Finalize (R);
      R.Handle := Handle;
      R.Kind := 5;
      R.Values := Shared_By (B.Values);
   end Receiver;

   function Send (S : in out Mailbox_Sender; V : Value) return Boolean is
      Pos     : aliased Interfaces.Unsigned_64 := 0;
      Index   : aliased Interfaces.Unsigned_32 := 0;
      Claimed : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Mailbox_Claim (Checked (S.Handle, "mailbox sender"), Pos'Access, Index'Access, Claimed'Access)));
      if Claimed = 0 then
         return False;
      end if;
      --  The cell is this sender's until it commits, which it must: the receiver waits for it.
      begin
         S.Values.Cells (Cell (S.Values, Index)) := V;
      exception
         when others =>
            Check (Integer (Crom.C.Mailbox_Commit (S.Handle, Pos)));
            raise;
      end;
      Check (Integer (Crom.C.Mailbox_Commit (S.Handle, Pos)));
      return True;
   end Send;

   procedure Take (R : in out Mailbox_Receiver; V : out Value; Available : out Boolean) is
      Index  : aliased Interfaces.Unsigned_32 := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Mailbox_Peek (Checked (R.Handle, "mailbox receiver"), Index'Access, Is_One'Access)));
      Available := Is_One /= 0;
      if Available then
         --  Sent and not released: no sender touches it.
         V := R.Values.Cells (Cell (R.Values, Index));
         Check (Integer (Crom.C.Mailbox_Release (R.Handle, System.Null_Address)));
      end if;
   end Take;

   procedure Drain (R : in out Mailbox_Receiver; Count : out Natural) is
      V         : Value;
      Available : Boolean;
   begin
      Count := 0;
      loop
         Take (R, V, Available);
         exit when not Available;
         Count := Count + 1;
         Receive (V);
      end loop;
   end Drain;

   overriding procedure Finalize (B : in out Mailbox) is
      Handle : constant System.Address := B.Handle;
   begin
      B.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Mailbox_Destroy (Handle);
      end if;
      Release (B.Values);
   end Finalize;

   overriding procedure Finalize (S : in out Mailbox_Sender) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      S.Kind := 0;
      if Handle /= System.Null_Address then
         Crom.C.Mailbox_Sender_Destroy (Handle);
      end if;
      Release (S.Values);
   end Finalize;

   overriding procedure Finalize (R : in out Mailbox_Receiver) is
      Handle : constant System.Address := R.Handle;
   begin
      R.Handle := System.Null_Address;
      R.Kind := 0;
      if Handle /= System.Null_Address then
         Crom.C.Mailbox_Receiver_Destroy (Handle);
      end if;
      Release (R.Values);
   end Finalize;

end Crom.Values;
