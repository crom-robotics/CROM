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

with Ada.Containers.Indefinite_Ordered_Maps;
with Ada.Containers.Indefinite_Vectors;
with Ada.Finalization;
with Ada.Strings.Unbounded;
with Interfaces;
private with System;

package Crom.Parameters is

   --  A parameter value that is an array of booleans.
   type Boolean_Array is array (Positive range <>) of Boolean;
   --  A parameter value that is an array of signed 64-bit integers.
   type Integer_Array is array (Positive range <>) of Interfaces.Integer_64;
   --  A parameter value that is an array of floating-point numbers.
   type Float_Array is array (Positive range <>) of Long_Float;
   --  A parameter value that is an array of bytes.
   type Byte_Array is array (Positive range <>) of Interfaces.Unsigned_8;
   --  An ordered collection of string parameter values.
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

   --  Parameter options with their defaults.
   No_Options : constant Param_Options;

   --  A typed handle for a parameter declared by a component.
   type Param is new Ada.Finalization.Limited_Controlled with private;

   --  Declares parameter Name of C with Default, which fixes its type. Its value is the one
   --  given from outside if there is one. What breaks Opt is an Argument_Error.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Boolean;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Interfaces.Integer_64;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Long_Float;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : String;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Byte_Array;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Boolean_Array;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Integer_Array;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Float_Array;
      Opt : Param_Options := No_Options);
   --  Declares the parameter with the type and value of Default.
   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : String_Lists.Vector;
      Opt : Param_Options := No_Options);

   --  Its type.
   function Kind (P : Param) return Param_Type;

   --  Its value, by its type: Type_Error if it is of another one.
   function Get_Boolean (P : in out Param) return Boolean;
   --  Reads the parameter, checking that it has the requested type.
   function Get_Integer (P : in out Param) return Interfaces.Integer_64;
   --  Reads the parameter, checking that it has the requested type.
   function Get_Float (P : in out Param) return Long_Float;
   --  Reads the parameter, checking that it has the requested type.
   function Get_String (P : in out Param) return String;
   --  Reads the parameter, checking that it has the requested type.
   function Get_Bytes (P : in out Param) return Byte_Array;
   --  Reads the parameter, checking that it has the requested type.
   function Get_Booleans (P : in out Param) return Boolean_Array;
   --  Reads the parameter, checking that it has the requested type.
   function Get_Integers (P : in out Param) return Integer_Array;
   --  Reads the parameter, checking that it has the requested type.
   function Get_Floats (P : in out Param) return Float_Array;
   --  Reads the parameter, checking that it has the requested type.
   function Get_Strings (P : in out Param) return String_Lists.Vector;

   --  Whether it changed since its value was last read.
   function Updated (P : in out Param) return Boolean;

   --  Changes it from inside the component: checked as a change from outside is.
   procedure Set (P : in out Param; Value : Boolean);
   --  Sets a value of this type, subject to the parameter constraints.
   procedure Set (P : in out Param; Value : Interfaces.Integer_64);
   --  Sets a value of this type, subject to the parameter constraints.
   procedure Set (P : in out Param; Value : Long_Float);
   --  Sets a value of this type, subject to the parameter constraints.
   procedure Set (P : in out Param; Value : String);

   --  Whether a value for Name was given from outside when the program started.
   function Given (C : Component'Class; Name : String) return Boolean;

   --  A value of any type; Count is the length of a text or a list, zero otherwise.
   type Param_Value (Of_Type : Param_Type; Count : Natural) is record
      case Of_Type is
         when Boolean_Param  => As_Boolean  : Boolean;
         when Integer_Param  => As_Integer  : Interfaces.Integer_64;
         when Float_Param    => As_Float    : Long_Float;
         when String_Param   => As_String   : String (1 .. Count);
         when Bytes_Param    => As_Bytes    : Byte_Array (1 .. Count);
         when Booleans_Param => As_Booleans : Boolean_Array (1 .. Count);
         when Integers_Param => As_Integers : Integer_Array (1 .. Count);
         when Floats_Param   => As_Floats   : Float_Array (1 .. Count);
         when Strings_Param  => As_Strings  : String_Lists.Vector;
      end case;
   end record;

   --  A map from parameter names to their current typed values.
   package Value_Maps is new Ada.Containers.Indefinite_Ordered_Maps (String, Param_Value);

   --  The names of the parameters declared so far in C, in order (D-146).
   function Param_Names (C : Component'Class) return String_Lists.Vector;

   --  Every parameter declared so far in C with its value now, by name: its whole
   --  configuration, to show it, save it or sign it.
   function Param_Values (C : Component'Class) return Value_Maps.Map;

   --  Refuses from now on every change of a parameter of C, from outside or from inside,
   --  saying Reason: what a system whose configuration was checked does before it moves.
   --  They are still read, and new ones declared.
   procedure Freeze_Parameters (C : in out Component'Class; Reason : String);

   --  Lets them change again.
   procedure Unfreeze_Parameters (C : in out Component'Class);

   --  Answers what was asked about the parameters of C from outside and applies the changes
   --  asked for. The cycles of a component do it between steps; a component that runs a loop
   --  of its own calls it there.
   procedure Serve_Parameters (C : in out Component'Class);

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
