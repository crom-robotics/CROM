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

--  Shared states and mailboxes between the activities of a component (D-87) of any type,
--  never encoded (D-145): the values stay in the program as they are, and the core only says
--  which one is the latest, which ones are being looked at, and which cell holds the next
--  notice. Crom.Topics has the same of messages, encoded.
--
--     package Targets is new Crom.Values (Pose);
--     Target : Targets.Shared;
--     Target.Create ("target");
--     Target.Writer (W);   --  to one activity: Targets.Publish (W, P)
--     Target.Reader (R);   --  to another: Targets.Get (R, P, Available)
--
--  The ends may outlive what made them: the values go with the last of them.

with Interfaces;
private with Ada.Finalization;

generic
   type Value is private;
package Crom.Values is

   --------------------
   -- Shared states --
   --------------------

   --  The latest value: one writer, up to 16 readers, nobody waits, and a reader sees one
   --  value for a whole step.
   type Shared is tagged limited private;

   --  The single writing endpoint of an Ada shared value.
   type Shared_Writer is new Any_Port with private;
   --  A reading endpoint of an Ada shared value.
   type Shared_Reader is new Any_Port with private;

   --  Creates a shared value whose storage is managed by this Ada package.
   procedure Create (S : in out Shared; Name : String);
   --  Its writer: there is one (Argument_Error the second time).
   procedure Writer (S : in out Shared; W : in out Shared_Writer'Class);
   --  One more reader.
   procedure Reader (S : in out Shared; R : in out Shared_Reader'Class);

   --  Makes V the latest value, copied over one nobody looks at any more; never waits. From
   --  another activity while the one that owns it runs: Activity_Error.
   procedure Publish (W : in out Shared_Writer; V : Value);
   --  Publishes V as the latest shared value and returns its sequence number.
   procedure Publish (W : in out Shared_Writer; V : Value; Seq : out Interfaces.Unsigned_64);

   --  Fills the next value in place and makes it the latest, without a copy: Fill gets a
   --  value published before that nobody looks at any more, to overwrite whole (the first
   --  times, one never written). If Fill raises, nothing is published.
   generic
      with procedure Fill (V : in out Value);
   --  Uses the generic writer to fill the next buffer in place and publishes its sequence number.
   procedure Publish_In_Place (W : in out Shared_Writer; Seq : out Interfaces.Unsigned_64);

   --  A copy of the latest value, if there is one; in a step, the one of the start of its
   --  cycle.
   procedure Get (R : in out Shared_Reader; V : out Value; Available : out Boolean);

   --  The latest value given to Look in place, without a copy, if there is one: it does not
   --  change whatever the writer does while Look runs.
   generic
      with procedure Look (V : Value);
   --  Pins the latest buffer and passes it to the generic reader if a value is available.
   procedure Read (R : in out Shared_Reader; Available : out Boolean);

   --  The number of the value Get or Read gave last (0: none yet).
   function Seq (R : Shared_Reader) return Interfaces.Unsigned_64;

   ---------------
   -- Mailboxes --
   ---------------

   --  Notices: anybody sends, the one that holds the receiver takes them in order, each
   --  once, and sending never waits. Capacity notices at a time.
   type Mailbox is tagged limited private;

   --  A sending endpoint of a mailbox of Ada values.
   type Mailbox_Sender is new Any_Port with private;
   --  The sole receiving endpoint of a mailbox of Ada values.
   type Mailbox_Receiver is new Any_Port with private;

   --  Creates a named mailbox with room for Capacity values.
   procedure Create (B : in out Mailbox; Name : String; Capacity : Positive);
   --  A sender: as many as wanted, each usable from several tasks at once.
   procedure Sender (B : in out Mailbox; S : in out Mailbox_Sender'Class);
   --  Its receiver: there is one.
   procedure Receiver (B : in out Mailbox; R : in out Mailbox_Receiver'Class);

   --  Sends V: False if the mailbox is full (nothing was sent). Never waits.
   function Send (S : in out Mailbox_Sender; V : Value) return Boolean;

   --  The next notice, in the order they were sent; Available is False when there is none.
   procedure Take (R : in out Mailbox_Receiver; V : out Value; Available : out Boolean);

   --  Hands every notice that arrived to Receive, in order, each once.
   generic
      with procedure Receive (V : Value);
   --  Delivers each pending value once in arrival order and returns the number received.
   procedure Drain (R : in out Mailbox_Receiver; Count : out Natural);

private

   type Cell_Array is array (Interfaces.Unsigned_32 range <>) of Value;

   --  The values, kept by what made them and by each end: freed by the last.
   protected type Counter is
      procedure Add;
      procedure Drop (Last : out Boolean);
   private
      Users : Natural := 1;
   end Counter;

   type Store (Last : Interfaces.Unsigned_32) is limited record
      Users : Counter;
      Cells : Cell_Array (0 .. Last);
   end record;

   type Store_Access is access Store;

   type Shared is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Values : Store_Access := null;
   end record;
   overriding procedure Finalize (S : in out Shared);

   type Shared_Writer is new Any_Port with record
      Values : Store_Access := null;
   end record;
   overriding procedure Finalize (W : in out Shared_Writer);

   type Shared_Reader is new Any_Port with record
      Values : Store_Access := null;
      Seq    : Interfaces.Unsigned_64 := 0;
   end record;
   overriding procedure Finalize (R : in out Shared_Reader);

   type Mailbox is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Values : Store_Access := null;
   end record;
   overriding procedure Finalize (B : in out Mailbox);

   type Mailbox_Sender is new Any_Port with record
      Values : Store_Access := null;
   end record;
   overriding procedure Finalize (S : in out Mailbox_Sender);

   type Mailbox_Receiver is new Any_Port with record
      Values : Store_Access := null;
   end record;
   overriding procedure Finalize (R : in out Mailbox_Receiver);

end Crom.Values;
