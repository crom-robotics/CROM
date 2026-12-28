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

--  Topics of one message type. Instantiate it with a generated message package:
--
--     package Scans is new Crom.Topics
--       (Sensor_Msgs.LaserScan.Message, Sensor_Msgs.LaserScan.Type_Name,
--        Sensor_Msgs.LaserScan.Encode, Sensor_Msgs.LaserScan.Decode);
--
--     Laser : Scans.Input;
--     Scan  : Sensor_Msgs.LaserScan.Message;
--     Fresh : Boolean;
--     ...
--     Scans.Connect (Laser, Node, "/scan");
--     Scans.Get (Laser, Scan, Fresh);

with Crom.CDR;
with Interfaces;

generic
   type Message is private;
   Type_Name : String;
   with procedure Encode (M : Message; W : in out Crom.CDR.Writer);
   with procedure Decode (M : out Message; R : in out Crom.CDR.Reader);
package Crom.Topics is

   --------------------------------
   -- A topic open for writing --
   --------------------------------

   --  A typed topic output that publishes messages encoded by this package.
   type Output is new Crom.Any_Port with private;

   --  Connects to a topic for writing. A topic admits several writers.
   --  @param O Output to initialize.
   --  @param C Component that owns the connection.
   --  @param Topic Name resolved in the component's namespace.
   --  @param Opt Connection options, including memory and retained history.
   procedure Connect
     (O     : in out Output;
      C     : in out Component'Class;
      Topic : String;
      Opt   : Options := Default_Options);

   --  Publishes a value. The message is encoded straight into shared memory. If it does
   --  not fit, or cannot be encoded, nothing is published.
   procedure Set (O : in out Output; M : Message);

   --  The same, giving the sequence number of the publication.
   procedure Set (O : in out Output; M : Message; Seq : out Interfaces.Unsigned_64);

   --  Fully qualified topic name.
   function Topic (O : Output) return String;

   --  Largest encoded message the topic accepts.
   function Capacity (O : Output) return Natural;

   --  How many inputs read it right now: those of this machine, and one for the gateway
   --  while somebody outside asks for the topic. No system call.
   function Readers (O : Output) return Natural;

   --  Moves the output to another topic name, while running. On failure nothing changes.
   procedure Remap (O : in out Output; Topic : String);

   --  Releases it now. Closing twice is harmless; using it afterwards is an Argument_Error.
   procedure Close (O : in out Output);

   --------------------------------
   -- A topic open for reading --
   --------------------------------

   --  A typed topic input that decodes messages with this package's decoder.
   type Input is new Crom.Any_Input with private;

   --  Connects to a topic for reading. The topic does not need to exist yet.
   --  @param I Input to initialize.
   --  @param C Component that owns the connection.
   --  @param Topic Name resolved in the component's namespace.
   --  @param Opt Connection options, including the input's wait-free requirement.
   procedure Connect
     (I     : in out Input;
      C     : in out Component'Class;
      Topic : String;
      Opt   : Options := Default_Options);

   --  The latest value; Available is False if nothing was ever written (M is then left
   --  as it was). The value stays available after its writer is gone. With several
   --  writers it is the value published last, whoever wrote it; see Drain. A message that
   --  cannot be decoded raises Message_Error, and the input keeps the value it had (D-166).
   procedure Get (I : in out Input; M : in out Message; Available : out Boolean);

   --  Like Get, but only if the value is at most Max_Age old by its source timestamp.
   procedure Get_Fresh (I : in out Input; Max_Age : Duration; M : in out Message; Available : out Boolean);

   --  Whether a value newer than the one last returned by Get is available.
   function Updated (I : in out Input) return Boolean;

   --  Blocks until Updated would be True, for at most Timeout. False on timeout.
   --  Not for a task that must not block.
   function Wait (I : in out Input; Timeout : Duration) return Boolean;

   --  Calls Receive with the new value of every writer of the topic (those of one writer in
   --  the order it wrote them, writers merged by when they wrote); Count is how many there
   --  were. Afterwards Get returns the last one. Each is accepted before Receive sees it; one
   --  that cannot be decoded is refused and the input keeps the one before (D-166). The
   --  others are still delivered and the first exception is raised at the end.
   generic
      with procedure Receive (M : Message; Info : Sample_Info);
   --  Delivers the new value of every writer through Receive, in publication order.
   --  Count is how many values were accepted before delivery. A value that cannot be
   --  decoded is refused. The others are delivered before the first exception is raised.
   --  @param I Input whose unread values are drained.
   --  @param Count Number of values delivered to Receive.
   procedure Drain (I : in out Input; Count : out Natural);

   --  Whether the input holds a value, and where it came from (what the core accepted).
   function Has_Value (I : Input) return Boolean;
   --  Metadata of the last accepted sample.
   function Info (I : Input) return Sample_Info;

   --  How old the value the input holds is, by its source timestamp and the clock of the
   --  domain (a simulator's or a recording's when they drive it). Available is False before
   --  any value, for one stamped ahead of the clock (its time is invalid) and for one of
   --  before the clock started again.
   procedure Age (I : Input; Value : out Duration; Available : out Boolean);

   --  Whether the topic has a live writer, and how many, as of the last read.
   function Has_Writer (I : Input) return Boolean;
   --  Number of live writers on the topic.
   function Writers (I : Input) return Natural;

   --  Fully qualified name of the input's current topic.
   function Topic (I : Input) return String;

   --  Points the input at another topic of the same type, while running. The value read
   --  from the old topic is forgotten. On failure nothing changes.
   procedure Remap (I : in out Input; Topic : String);

   --  Like Remap, but switches only once the new topic has data, so that the input is
   --  never left without a value. False, changing nothing, if none arrives in Timeout.
   function Remap_When_Ready (I : in out Input; Topic : String; Timeout : Duration) return Boolean;

   --  Releases the input; closing an already closed input is harmless.
   procedure Close (I : in out Input);

   -----------------------------------------------------
   -- Between the activities of a component (D-87) --
   -----------------------------------------------------

   --  The latest value of something between activities: one writer, up to 16 readers,
   --  nobody waits, and a reader sees one value for a whole step. Values of Capacity
   --  bytes at most, encoded (more is Too_Large_Error).
   --
   --     Target.Create ("target", Capacity => 256);
   --     Target.Writer (W);   --  give it to one activity: Publish (W, Value)
   --     Target.Reader (R);   --  to another: Get (R, Value, Available)
   type Shared is tagged limited private;

   --  The single writing endpoint of a typed shared value.
   type Shared_Writer is new Crom.Any_Port with private;
   --  A reading endpoint of a typed shared value.
   type Shared_Reader is new Crom.Any_Port with private;

   --  Creates a shared value with a maximum encoded message size of Capacity bytes.
   procedure Create (S : in out Shared; Name : String; Capacity : Positive);
   --  As large as the largest message of the type; a type without one (a string or a
   --  sequence without a bound) needs Capacity: Argument_Error says so.
   procedure Create (S : in out Shared; Name : String);
   --  Its writer: there is one (Argument_Error the second time).
   procedure Writer (S : in out Shared; W : in out Shared_Writer'Class);
   --  One more reader.
   procedure Reader (S : in out Shared; R : in out Shared_Reader'Class);

   --  Makes M the latest value; never waits. From another activity while the one that
   --  owns it runs: Activity_Error.
   procedure Publish (W : in out Shared_Writer; M : Message);
   --  Publishes M as the latest shared value and returns its sequence number.
   procedure Publish (W : in out Shared_Writer; M : Message; Seq : out Interfaces.Unsigned_64);

   --  The latest value, if there is one; in a step, the one of the start of its cycle.
   procedure Get (R : in out Shared_Reader; M : in out Message; Available : out Boolean);

   --  Notices between activities: anybody sends, the one that holds the receiver takes
   --  them in order, each once, and sending never waits. Capacity messages of Size bytes
   --  at most, encoded.
   type Mailbox is tagged limited private;

   --  A sending endpoint of a typed mailbox.
   type Mailbox_Sender is new Crom.Any_Port with private;
   --  The receiving endpoint of a typed mailbox.
   type Mailbox_Receiver is new Crom.Any_Port with private;

   --  Creates a mailbox with Capacity cells of Size bytes each.
   procedure Create (B : in out Mailbox; Name : String; Capacity : Positive; Size : Positive);
   --  Each as large as the largest message of the type; a type without one needs Size.
   procedure Create (B : in out Mailbox; Name : String; Capacity : Positive);
   --  A sender: as many as wanted.
   procedure Sender (B : in out Mailbox; S : in out Mailbox_Sender'Class);
   --  Its receiver: there is one.
   procedure Receiver (B : in out Mailbox; R : in out Mailbox_Receiver'Class);

   --  Sends M: False if the mailbox is full (nothing was sent). Never waits.
   function Send (S : in out Mailbox_Sender; M : Message) return Boolean;

   --  Hands every message that arrived to Receive, in order, each once.
   generic
      with procedure Receive (M : Message);
   --  Delivers pending mailbox messages in order through Receive and returns the count.
   procedure Drain_Mailbox (R : in out Mailbox_Receiver; Count : out Natural);

private

   type Output is new Crom.Any_Port with null record;

   overriding procedure Finalize (O : in out Output);

   --  Which sample of which binding a decoded copy is: generation, writer, sequence (D-166).
   type Key is record
      Generation, Writer, Seq : Interfaces.Unsigned_64 := 0;
   end record;

   --  The core keeps what the input holds; this keeps only its decoded copy.
   type Input is new Crom.Any_Input with record
      Value     : Message;
      Has_Value : Boolean := False;
      Held      : Key;
   end record;

   overriding procedure Finalize (I : in out Input);

   type Shared is new Ada.Finalization.Limited_Controlled with record
      Handle   : System.Address := System.Null_Address;
      Capacity : Natural := 0;
   end record;
   overriding procedure Finalize (S : in out Shared);

   type Shared_Writer is new Crom.Any_Port with record
      Capacity : Natural := 0;
   end record;
   overriding procedure Finalize (W : in out Shared_Writer);

   type Shared_Reader is new Crom.Any_Port with record
      Value : Message;
      Seq   : Interfaces.Unsigned_64 := 0;
   end record;
   overriding procedure Finalize (R : in out Shared_Reader);

   type Mailbox is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Size   : Natural := 0;
   end record;
   overriding procedure Finalize (B : in out Mailbox);

   type Mailbox_Sender is new Crom.Any_Port with record
      Size : Natural := 0;
   end record;
   overriding procedure Finalize (S : in out Mailbox_Sender);

   type Mailbox_Receiver is new Crom.Any_Port with null record;
   overriding procedure Finalize (R : in out Mailbox_Receiver);

end Crom.Topics;
