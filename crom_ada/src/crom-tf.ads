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

--  Transforms between frames (D-126): the TF of ROS 2, on /tf and /tf_static. A component
--  that asks keeps its own picture of the frames; its cycles take in what arrived when each
--  begins, and the picture holds still during the step. A lookup never waits: the transform
--  is there, or Known is False and Why says why.
--
--     Crom.Tf.Create (Frames, Component);
--     ...   --  in the step:
--     Crom.Tf.Lookup (Frames, "world", "moon", Crom.Now (Cycle), Found, Known);

with Ada.Finalization;
with Ada.Strings.Unbounded;
private with System;

package Crom.Tf is

   --  Three coordinates of a point or vector in its current frame.
   type Vector3 is record
      X, Y, Z : Long_Float := 0.0;
   end record;

   --  A unit quaternion.
   type Quaternion is record
      X, Y, Z : Long_Float := 0.0;
      W       : Long_Float := 1.0;
   end record;

   --  A rigid transform: a rotation, then a translation.
   type Transform is record
      Translation : Vector3;
      Rotation    : Quaternion;
   end record;

   --  The transform that leaves its operand unchanged.
   Identity : constant Transform;

   --  A transform between two frames at an instant: what takes data in the source frame to
   --  the target frame. Extrapolated: a guess a little ahead of the latest one known.
   type Stamped_Transform is record
      Value        : Transform;
      Stamp        : Time;
      Extrapolated : Boolean := False;
   end record;

   --  Creates a transform with the given translation and no rotation.
   function From_Translation (X, Y, Z : Long_Float) return Transform;

   --  A transform in the plane: a place and a heading, in radians.
   function From_XY_Yaw (X, Y, Yaw : Long_Float) return Transform;

   --  Its heading: its rotation about z, in radians.
   function Yaw (T : Transform) return Long_Float;

   --  B and then A: with A from frame B to frame A and B from C to B, from C to A.
   function Then_Apply (A, B : Transform) return Transform;

   --  The transform that undoes T.
   function Inverse (T : Transform) return Transform;

   --  Where a point is after T.
   function Apply (T : Transform; Point : Vector3) return Vector3;

   --  A vector (a direction, a velocity, a force) in the frame T goes to: turned, not moved.
   function Rotate (T : Transform; V : Vector3) return Vector3;

   --  A position and an orientation (geometry_msgs/Pose).
   type Pose is record
      Position    : Vector3;
      Orientation : Quaternion;
   end record;

   --  A force and a torque (geometry_msgs/Wrench): both only turned, as tf2 does.
   type Wrench is record
      Force, Torque : Vector3;
   end record;

   --  The covariance of a pose: 6x6, row major (x, y, z, then the rotations about them).
   type Covariance is array (1 .. 36) of Long_Float;

   --  A pose and its covariance (geometry_msgs/PoseWithCovariance).
   type Pose_With_Covariance is record
      Mean   : Pose;
      Spread : Covariance := (others => 0.0);
   end record;

   --  A * B as in tf2: A after B (Then_Apply); T * P: a point moved (Apply); T * Q: an
   --  orientation, the rotation of T after it; T * X: a pose, a wrench or a pose with its
   --  covariance in the frame T goes to, as tf2's doTransform.
   function "*" (A, B : Transform) return Transform renames Then_Apply;
   --  Applies the rotation and translation to a point.
   function "*" (T : Transform; Point : Vector3) return Vector3 renames Apply;
   --  Applies the transform's rotation to an orientation.
   function "*" (T : Transform; Q : Quaternion) return Quaternion;
   --  Moves a pose to the destination frame.
   function "*" (T : Transform; P : Pose) return Pose;
   --  Rotates the force and torque into the destination frame.
   function "*" (T : Transform; W : Wrench) return Wrench;
   --  Moves the pose and transforms its covariance into the destination frame.
   function "*" (T : Transform; P : Pose_With_Covariance) return Pose_With_Covariance;

   --  How fast a frame moves: see Lookup_Velocity.
   type Velocity is record
      Linear, Angular : Vector3;
      Stamp           : Time;
   end record;

   ----------------------------
   -- What a component knows --
   ----------------------------

   --  The transforms received by a component, indexed by frame and time.
   type Buffer is new Ada.Finalization.Limited_Controlled with private;

   --  The frames, as C's cycles see them; Cycle_Name: those of that named cycle.
   procedure Create (B : in out Buffer; C : in out Component'Class);
   --  Creates a buffer updated at the start of the named cycle of C.
   procedure Create_For (B : in out Buffer; C : in out Component'Class; Cycle_Name : String);

   --  Takes in what arrived: the cycles do it; this is for a program without them.
   procedure Update (B : in out Buffer);

   --  What takes data in Source to Target at an instant, or the latest one there is. Never
   --  waits: Known is False when it is not there, and Why says why.
   procedure Lookup
     (B : in out Buffer; Target, Source : String; At_Time : Time; Found : out Stamped_Transform; Known : out Boolean);
   --  Returns the latest transform from Source to Target without waiting.
   procedure Latest
     (B : in out Buffer; Target, Source : String; Found : out Stamped_Transform; Known : out Boolean);

   --  Source at one instant to Target at another, through Fixed, a frame that does not move
   --  meanwhile: where something seen then is now.
   procedure Lookup_Through
     (B : in out Buffer; Target : String; Target_Time : Time; Source : String; Source_Time : Time; Fixed : String;
      Found : out Stamped_Transform; Known : out Boolean);

   --  A value in frame Frame_Id at instant Stamp (its header; zero: the latest) in frame
   --  Target, as tf2's Buffer.transform: by the transform at that instant, never waiting.
   --  Used is that transform: its stamp is the one of the result.
   generic
      type Value is private;
      with function "*" (T : Transform; V : Value) return Value is <>;
   --  Moves V to Target using the stored transform at Stamp, or the latest when zero.
   procedure Move
     (B     : in out Buffer; V : Value; Frame_Id : String; Stamp : Time; Target : String; Moved : out Value;
      Used  : out Stamped_Transform; Known : out Boolean);

   --  How fast Tracking moves with respect to Observation at an instant (zero: the latest),
   --  measured over Averaging, as tf2's lookupVelocity: of the point Point of Point_Frame
   --  (by default the origin of Tracking) and in Reference (by default Observation).
   procedure Lookup_Velocity
     (B         : in out Buffer; Tracking, Observation : String; At_Time : Time; Averaging : Time_Span;
      Found     : out Velocity; Known : out Boolean; Reference : String := ""; Point : Vector3 := (others => 0.0);
      Point_Frame : String := "");

   --  Why the last lookup found nothing.
   function Why (B : Buffer) return String;

   --  Tells this buffer, and nobody else, where Child is with respect to Parent (Fixed: at
   --  every instant). Taken: whether it was kept.
   procedure Set
     (B : in out Buffer; Parent, Child : String; Stamp : Time; T : Transform; Fixed : Boolean; Taken : out Boolean);

   --  How far ahead of the latest transform a lookup is still answered (50 ms at least);
   --  zero turns it off. How long transforms are kept (10 s).
   procedure Set_Future_Extrapolation (B : in out Buffer; Ahead : Time_Span);
   --  The stretch of the past the speed of the frames is measured over (50 ms).
   procedure Set_Extrapolation_Window (B : in out Buffer; Window : Time_Span);
   --  Sets how long the buffer retains dynamic transforms.
   procedure Set_Cache (B : in out Buffer; Kept : Time_Span);

   --  Releases the transform buffer.
   procedure Close (B : in out Buffer);

   --------------------------
   -- What tells the frames --
   --------------------------

   --  Publishes transforms that locate a child frame relative to its parent.
   type Broadcaster is new Ada.Finalization.Limited_Controlled with private;

   --  Its outputs take Opt: capacity, fixed, readers, local, integrity, valid_for; depth and
   --  durability are those of TF. Fixed, a real-time reader of /tf reads it wait-free (D-177).
   procedure Create (B : in out Broadcaster; C : in out Component'Class; Opt : Options := Default_Options);

   --  Tells where Child is with respect to Parent at an instant.
   procedure Send (B : in out Broadcaster; Parent, Child : String; Stamp : Time; T : Transform);

   --  Tells it for good: it holds at every instant, and whoever arrives later still gets it.
   procedure Send_Static (B : in out Broadcaster; Parent, Child : String; T : Transform);

   --  Releases the broadcaster and its outputs.
   procedure Close (B : in out Broadcaster);

private

   Identity : constant Transform := (others => <>);

   type Buffer is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Reason : Ada.Strings.Unbounded.Unbounded_String;
   end record;

   overriding procedure Finalize (B : in out Buffer);

   type Broadcaster is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
   end record;

   overriding procedure Finalize (B : in out Broadcaster);

end Crom.Tf;
