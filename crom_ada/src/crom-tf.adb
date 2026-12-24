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

with Interfaces.C;
with Interfaces.C.Strings;
with Crom.C;
with Crom.Glue;

package body Crom.Tf is

   use Ada.Strings.Unbounded;
   use type System.Address;
   use type Interfaces.C.unsigned_char;
   use type Interfaces.C.int;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;
   function Checked (Handle : System.Address; What : String) return System.Address renames Crom.Glue.Checked;

   function To_C (T : Transform) return Crom.C.Transform is
     (Translation =>
        (Interfaces.C.double (T.Translation.X), Interfaces.C.double (T.Translation.Y),
         Interfaces.C.double (T.Translation.Z)),
      Rotation    =>
        (Interfaces.C.double (T.Rotation.X), Interfaces.C.double (T.Rotation.Y), Interfaces.C.double (T.Rotation.Z),
         Interfaces.C.double (T.Rotation.W)));

   function From_C (T : Crom.C.Transform) return Transform is
     (Translation =>
        (Long_Float (T.Translation (1)), Long_Float (T.Translation (2)), Long_Float (T.Translation (3))),
      Rotation    =>
        (Long_Float (T.Rotation (1)), Long_Float (T.Rotation (2)), Long_Float (T.Rotation (3)),
         Long_Float (T.Rotation (4))));

   function From_C (S : Crom.C.Stamped_Transform) return Stamped_Transform is
     (Value => From_C (S.Value), Stamp => To_Time (S.Stamp_Ns), Extrapolated => S.Extrapolated /= 0);

   function From_Translation (X, Y, Z : Long_Float) return Transform is
     (Translation => (X, Y, Z), Rotation => (others => <>));

   function From_XY_Yaw (X, Y, Yaw : Long_Float) return Transform is
      Made : aliased Crom.C.Transform;
   begin
      Check
        (Integer
           (Crom.C.Transform_From_XY_Yaw
              (Interfaces.C.double (X), Interfaces.C.double (Y), Interfaces.C.double (Yaw), Made'Access)));
      return From_C (Made);
   end From_XY_Yaw;

   function Yaw (T : Transform) return Long_Float is
      Given : aliased constant Crom.C.Transform := To_C (T);
   begin
      return Long_Float (Crom.C.Transform_Yaw (Given'Access));
   end Yaw;

   function Then_Apply (A, B : Transform) return Transform is
      First  : aliased constant Crom.C.Transform := To_C (A);
      Second : aliased constant Crom.C.Transform := To_C (B);
      Made   : aliased Crom.C.Transform;
   begin
      Check (Integer (Crom.C.Transform_Then (First'Access, Second'Access, Made'Access)));
      return From_C (Made);
   end Then_Apply;

   function Inverse (T : Transform) return Transform is
      Given : aliased constant Crom.C.Transform := To_C (T);
      Made  : aliased Crom.C.Transform;
   begin
      Check (Integer (Crom.C.Transform_Inverse (Given'Access, Made'Access)));
      return From_C (Made);
   end Inverse;

   function Apply (T : Transform; Point : Vector3) return Vector3 is
      Given : aliased constant Crom.C.Transform := To_C (T);
      P     : aliased Crom.C.Doubles_3 :=
        (Interfaces.C.double (Point.X), Interfaces.C.double (Point.Y), Interfaces.C.double (Point.Z));
   begin
      Check (Integer (Crom.C.Transform_Apply (Given'Access, P'Address)));
      return (Long_Float (P (1)), Long_Float (P (2)), Long_Float (P (3)));
   end Apply;

   ----------------------------
   -- What a component knows --
   ----------------------------

   procedure Create (B : in out Buffer; C : in out Component'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Tf_Create (Handle_Of (C), Handle'Access)));
      Close (B);
      B.Handle := Handle;
   end Create;

   procedure Create_For (B : in out Buffer; C : in out Component'Class; Cycle_Name : String) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check
        (Integer (Crom.C.Tf_Create_For (Handle_Of (C), To_C (Cycle_Name, "the name of a cycle"), Handle'Access)));
      Close (B);
      B.Handle := Handle;
   end Create_For;

   procedure Update (B : in out Buffer) is
   begin
      Check (Integer (Crom.C.Tf_Update (Checked (B.Handle, "transform buffer"))));
   end Update;

   Transform_Missing : constant := 13;

   --  A lookup's status: found, or not there (said in Why); anything else raises.
   procedure Settle
     (B : in out Buffer; Status : Interfaces.C.int; Found_C : Crom.C.Stamped_Transform;
      Found : out Stamped_Transform; Known : out Boolean) is
   begin
      Known := Status = 0;
      if Known then
         Found := From_C (Found_C);
         Set_Unbounded_String (B.Reason, "");
      elsif Integer (Status) = Transform_Missing then
         Found := (Value => Identity, Stamp => To_Time (0), Extrapolated => False);
         Set_Unbounded_String (B.Reason, Interfaces.C.Strings.Value (Crom.C.Last_Error));
      else
         Check (Integer (Status));
      end if;
   end Settle;

   procedure Lookup
     (B : in out Buffer; Target, Source : String; At_Time : Time; Found : out Stamped_Transform; Known : out Boolean)
   is
      Got    : aliased Crom.C.Stamped_Transform;
      Status : constant Interfaces.C.int :=
        Crom.C.Tf_At
          (Checked (B.Handle, "transform buffer"), To_C (Target, "a frame"), To_C (Source, "a frame"),
           Nanoseconds (At_Time), Got'Access);
   begin
      Settle (B, Status, Got, Found, Known);
   end Lookup;

   procedure Latest
     (B : in out Buffer; Target, Source : String; Found : out Stamped_Transform; Known : out Boolean)
   is
      Got    : aliased Crom.C.Stamped_Transform;
      Status : constant Interfaces.C.int :=
        Crom.C.Tf_Latest
          (Checked (B.Handle, "transform buffer"), To_C (Target, "a frame"), To_C (Source, "a frame"), Got'Access);
   begin
      Settle (B, Status, Got, Found, Known);
   end Latest;

   procedure Lookup_Through
     (B : in out Buffer; Target : String; Target_Time : Time; Source : String; Source_Time : Time; Fixed : String;
      Found : out Stamped_Transform; Known : out Boolean)
   is
      Got    : aliased Crom.C.Stamped_Transform;
      Status : constant Interfaces.C.int :=
        Crom.C.Tf_At_Through
          (Checked (B.Handle, "transform buffer"), To_C (Target, "a frame"), Nanoseconds (Target_Time),
           To_C (Source, "a frame"), Nanoseconds (Source_Time), To_C (Fixed, "a frame"), Got'Access);
   begin
      Settle (B, Status, Got, Found, Known);
   end Lookup_Through;

   function Why (B : Buffer) return String is (To_String (B.Reason));

   procedure Set
     (B : in out Buffer; Parent, Child : String; Stamp : Time; T : Transform; Fixed : Boolean; Taken : out Boolean)
   is
      Given : aliased constant Crom.C.Transform := To_C (T);
      Kept  : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Tf_Set
              (Checked (B.Handle, "transform buffer"), To_C (Parent, "a frame"), To_C (Child, "a frame"),
               Nanoseconds (Stamp), Given'Access, Interfaces.C.unsigned_char (Boolean'Pos (Fixed)), Kept'Access)));
      Taken := Kept /= 0;
   end Set;

   procedure Set_Future_Extrapolation (B : in out Buffer; Ahead : Time_Span) is
   begin
      Check
        (Integer (Crom.C.Tf_Set_Future_Extrapolation (Checked (B.Handle, "transform buffer"), Nanoseconds (Ahead))));
   end Set_Future_Extrapolation;

   procedure Set_Extrapolation_Window (B : in out Buffer; Window : Time_Span) is
   begin
      Check
        (Integer
           (Crom.C.Tf_Set_Extrapolation_Window (Checked (B.Handle, "transform buffer"), Nanoseconds (Window))));
   end Set_Extrapolation_Window;

   procedure Set_Cache (B : in out Buffer; Kept : Time_Span) is
   begin
      Check (Integer (Crom.C.Tf_Set_Cache (Checked (B.Handle, "transform buffer"), Nanoseconds (Kept))));
   end Set_Cache;

   procedure Close (B : in out Buffer) is
      Handle : constant System.Address := B.Handle;
   begin
      B.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Tf_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (B : in out Buffer) is
   begin
      Close (B);
   end Finalize;

   --------------------------
   -- What tells the frames --
   --------------------------

   procedure Create (B : in out Broadcaster; C : in out Component'Class) is
      Handle : aliased System.Address := System.Null_Address;
   begin
      Check (Integer (Crom.C.Tf_Broadcaster_Create (Handle_Of (C), Handle'Access)));
      Close (B);
      B.Handle := Handle;
   end Create;

   procedure Send (B : in out Broadcaster; Parent, Child : String; Stamp : Time; T : Transform) is
      Given : aliased constant Crom.C.Transform := To_C (T);
   begin
      Check
        (Integer
           (Crom.C.Tf_Send
              (Checked (B.Handle, "transform broadcaster"), To_C (Parent, "a frame"), To_C (Child, "a frame"),
               Nanoseconds (Stamp), Given'Access)));
   end Send;

   procedure Send_Static (B : in out Broadcaster; Parent, Child : String; T : Transform) is
      Given : aliased constant Crom.C.Transform := To_C (T);
   begin
      Check
        (Integer
           (Crom.C.Tf_Send_Static
              (Checked (B.Handle, "transform broadcaster"), To_C (Parent, "a frame"), To_C (Child, "a frame"),
               Given'Access)));
   end Send_Static;

   procedure Close (B : in out Broadcaster) is
      Handle : constant System.Address := B.Handle;
   begin
      B.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Tf_Broadcaster_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (B : in out Broadcaster) is
   begin
      Close (B);
   end Finalize;

end Crom.Tf;
