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


--  Parameters of a component (D-126): declared with a default value, which fixes their type,
--  and with what they admit. A value given on the command line (`--ros-args -p name:=value`,
--  or a parameter file) takes the place of the default; a change asked from outside
--  (`crom param set`, `ros2 param set`) is checked against what was declared and applied
--  between cycles, never inside a step.
--
--     Max_Speed : Crom.Parameters.Param;
--     ...
--     Crom.Parameters.Create (Max_Speed, Component, "max_speed", 1.0,
--       (Description => To_Unbounded_String ("m/s"), Has_Range => True, Min => 0.0, Max => 2.0,
--        others => <>));
--     ...   --  in the step:
--     if Crom.Parameters.Updated (Max_Speed) then ... end if;
--     Speed := Crom.Parameters.Get_Float (Max_Speed);

with Ada.Containers.Indefinite_Vectors;
with Ada.Finalization;
with Ada.Strings.Unbounded;
with Interfaces;
private with System;

package Crom.Parameters is

   type Boolean_Array is array (Positive range <>) of Boolean;
   type Integer_Array is array (Positive range <>) of Interfaces.Integer_64;
   type Float_Array is array (Positive range <>) of Long_Float;
   type Byte_Array is array (Positive range <>) of Interfaces.Unsigned_8;
   package String_Lists is new Ada.Containers.Indefinite_Vectors (Positive, String);

   --  The type of a parameter, fixed by its default.
   type Param_Type is
     (Boolean_Param, Integer_Param, Float_Param, String_Param, Bytes_Param, Booleans_Param, Integers_Param,
      Floats_Param, Strings_Param);

   --  What a parameter admits.
   type Param_Options is record
      Description : Ada.Strings.Unbounded.Unbounded_String;
      --  Nobody changes it after it is declared.
      Read_Only   : Boolean := False;
      --  Min and Max are the limits of a number.
      Has_Range   : Boolean := False;
      Min, Max    : Long_Float := 0.0;
      --  No value of its own: one must be given from outside (the default is not used).
      Required    : Boolean := False;
   end record;

   No_Options : constant Param_Options;

   type Param is new Ada.Finalization.Limited_Controlled with private;

   --  Declares parameter Name of C with Default, which fixes its type. Its value is the one
   --  given from outside if there is one. What breaks Opt is an Argument_Error.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Boolean;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Interfaces.Integer_64;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Long_Float;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : String;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Byte_Array;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Boolean_Array;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Integer_Array;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Float_Array;
      Opt : Param_Options := No_Options);
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : String_Lists.Vector;
      Opt : Param_Options := No_Options);

   --  Its type.
   function Kind (P : Param) return Param_Type;

   --  Its value, by its type: Type_Error if it is of another one.
   function Get_Boolean (P : in out Param) return Boolean;
   function Get_Integer (P : in out Param) return Interfaces.Integer_64;
   function Get_Float (P : in out Param) return Long_Float;
   function Get_String (P : in out Param) return String;
   function Get_Bytes (P : in out Param) return Byte_Array;
   function Get_Booleans (P : in out Param) return Boolean_Array;
   function Get_Integers (P : in out Param) return Integer_Array;
   function Get_Floats (P : in out Param) return Float_Array;
   function Get_Strings (P : in out Param) return String_Lists.Vector;

   --  Whether it changed since its value was last read.
   function Updated (P : in out Param) return Boolean;

   --  Changes it from inside the component: checked as a change from outside is.
   procedure Set (P : in out Param; Value : Boolean);
   procedure Set (P : in out Param; Value : Interfaces.Integer_64);
   procedure Set (P : in out Param; Value : Long_Float);
   procedure Set (P : in out Param; Value : String);

   --  Whether a value for Name was given from outside when the program started.
   function Given (C : Component'Class; Name : String) return Boolean;

   --  Releases the handle; the parameter stays declared while its component lives.
   procedure Close (P : in out Param);

private

   No_Options : constant Param_Options := (others => <>);

   type Param is new Ada.Finalization.Limited_Controlled with record
      Handle : System.Address := System.Null_Address;
      Of_Type : Param_Type := Boolean_Param;
   end record;

   overriding procedure Finalize (P : in out Param);

end Crom.Parameters;
