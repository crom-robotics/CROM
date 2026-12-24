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

with Ada.Unchecked_Conversion;
with Ada.Unchecked_Deallocation;
with Interfaces.C;
with Interfaces.C.Strings;
with Crom.C;
with Crom.Glue;

package body Crom.Parameters is

   use Interfaces;
   use type System.Address;
   use type Interfaces.C.size_t;
   use type Interfaces.C.unsigned_char;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;
   function Checked (Handle : System.Address; What : String) return System.Address renames Crom.Glue.Checked;

   --  The codes of the C interface, in the order of Param_Type.
   function Code (T : Param_Type) return Interfaces.C.unsigned_char is
     (Interfaces.C.unsigned_char (Param_Type'Pos (T) + 1));

   function Type_Of (Code : Interfaces.C.unsigned_char) return Param_Type is
     (if Code in 1 .. 9 then Param_Type'Val (Integer (Code) - 1)
      else raise Internal_Error with "a parameter of a type this binding does not know");

   No_Value : constant Crom.C.Param_Value :=
     (Kind => 0, Bool_Value => 0, Integer_Value => 0, Double_Value => 0.0, String_Value => System.Null_Address,
      List => System.Null_Address, Count => 0);

   type Text_Access is access Interfaces.C.char_array;
   procedure Free is new Ada.Unchecked_Deallocation (Interfaces.C.char_array, Text_Access);

   --  What C is given lives as long as the call: texts, and lists of texts, in memory of
   --  their own, freed whatever happens.
   type Address_Array is array (Positive range <>) of aliased System.Address with Convention => C;
   type Text_Array is array (Positive range <>) of Text_Access;

   procedure Free_All (Texts : in out Text_Array) is
   begin
      for T of Texts loop
         Free (T);
      end loop;
   end Free_All;

   --  Declares with Value and Opt, whatever its type: the one place that talks to C for it.
   procedure Declare_Value
     (P     : in out Param;
      C     : in out Component'Class;
      Name  : String;
      Value : Crom.C.Param_Value;
      Opt   : Param_Options)
   is
      Handle      : aliased System.Address := System.Null_Address;
      Default     : aliased constant Crom.C.Param_Value := Value;
      Description : constant String := Ada.Strings.Unbounded.To_String (Opt.Description);
      Said        : aliased Interfaces.C.char_array := To_C (Description, "the description of a parameter");
      C_Opt       : aliased constant Crom.C.Param_Options :=
        (Size        => Crom.C.Param_Options_Size,
         Description => (if Description = "" then System.Null_Address else Said'Address),
         Read_Only   => Boolean'Pos (Opt.Read_Only),
         Has_Range   => Boolean'Pos (Opt.Has_Range),
         Required    => Boolean'Pos (Opt.Required),
         Min         => Interfaces.C.double (Opt.Min),
         Max         => Interfaces.C.double (Opt.Max));
   begin
      Check
        (Integer
           (Crom.C.Param_Declare
              (Handle_Of (C), To_C (Name, "the name of a parameter"), Default'Access, C_Opt'Access, Handle'Access)));
      Close (P);
      P.Handle := Handle;
      P.Of_Type := Type_Of (Value.Kind);
   end Declare_Value;

   --  An empty value of type T, to fill in.
   function Scalar (T : Param_Type) return Crom.C.Param_Value is
      V : Crom.C.Param_Value := No_Value;
   begin
      V.Kind := Code (T);
      return V;
   end Scalar;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Boolean;
      Opt : Param_Options := No_Options) is
      V : Crom.C.Param_Value := Scalar (Boolean_Param);
   begin
      V.Bool_Value := Boolean'Pos (Default);
      Declare_Value (P, C, Name, V, Opt);
   end Create;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Interfaces.Integer_64;
      Opt : Param_Options := No_Options) is
      V : Crom.C.Param_Value := Scalar (Integer_Param);
   begin
      V.Integer_Value := Default;
      Declare_Value (P, C, Name, V, Opt);
   end Create;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Long_Float;
      Opt : Param_Options := No_Options) is
      V : Crom.C.Param_Value := Scalar (Float_Param);
   begin
      V.Double_Value := Interfaces.C.double (Default);
      Declare_Value (P, C, Name, V, Opt);
   end Create;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : String;
      Opt : Param_Options := No_Options)
   is
      Text : aliased Interfaces.C.char_array := To_C (Default, "the value of a parameter");
      V : Crom.C.Param_Value := Scalar (String_Param);
   begin
      V.String_Value := Text'Address;
      Declare_Value (P, C, Name, V, Opt);
   end Create;

   --  A list as C takes it: its first item, and how many.
   generic
      type Item is private;
      type Items is array (Positive range <>) of Item;
      type C_Item is private;
      with function To_C_Item (I : Item) return C_Item;
      Of_Type : Param_Type;
   procedure Declare_List
     (P : in out Param; C : in out Component'Class; Name : String; Default : Items; Opt : Param_Options);

   procedure Declare_List
     (P : in out Param; C : in out Component'Class; Name : String; Default : Items; Opt : Param_Options)
   is
      type C_Items is array (Positive range <>) of aliased C_Item with Convention => C;
      List : aliased C_Items (1 .. Default'Length);
      V    : Crom.C.Param_Value := Scalar (Of_Type);
   begin
      for K in List'Range loop
         List (K) := To_C_Item (Default (Default'First + K - 1));
      end loop;
      if List'Length > 0 then
         V.List := List (1)'Address;
      end if;
      V.Count := Interfaces.C.size_t (List'Length);
      Declare_Value (P, C, Name, V, Opt);
   end Declare_List;

   function Byte_Of (B : Unsigned_8) return Unsigned_8 is (B);
   function Bool_Of (B : Boolean) return Unsigned_8 is (Boolean'Pos (B));
   function Integer_Of (I : Integer_64) return Integer_64 is (I);
   function Double_Of (F : Long_Float) return Interfaces.C.double is (Interfaces.C.double (F));

   procedure Declare_Bytes is new Declare_List (Unsigned_8, Byte_Array, Unsigned_8, Byte_Of, Bytes_Param);
   procedure Declare_Booleans is new Declare_List (Boolean, Boolean_Array, Unsigned_8, Bool_Of, Booleans_Param);
   procedure Declare_Integers is new Declare_List (Integer_64, Integer_Array, Integer_64, Integer_Of, Integers_Param);
   procedure Declare_Floats is new Declare_List (Long_Float, Float_Array, Interfaces.C.double, Double_Of, Floats_Param);

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Byte_Array;
      Opt : Param_Options := No_Options) is
   begin
      Declare_Bytes (P, C, Name, Default, Opt);
   end Create;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Boolean_Array;
      Opt : Param_Options := No_Options) is
   begin
      Declare_Booleans (P, C, Name, Default, Opt);
   end Create;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Integer_Array;
      Opt : Param_Options := No_Options) is
   begin
      Declare_Integers (P, C, Name, Default, Opt);
   end Create;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : Float_Array;
      Opt : Param_Options := No_Options) is
   begin
      Declare_Floats (P, C, Name, Default, Opt);
   end Create;

   procedure Create
     (P : in out Param; C : in out Component'Class; Name : String; Default : String_Lists.Vector;
      Opt : Param_Options := No_Options)
   is
      Count : constant Natural := Natural (Default.Length);
      Texts : Text_Array (1 .. Count);
      List  : aliased Address_Array (1 .. Count);
      V     : Crom.C.Param_Value := Scalar (Strings_Param);
   begin
      for K in 1 .. Count loop
         Texts (K) := new Interfaces.C.char_array'(To_C (Default (K), "the value of a parameter"));
         List (K) := Texts (K).all'Address;
      end loop;
      if Count > 0 then
         V.List := List (1)'Address;
      end if;
      V.Count := Interfaces.C.size_t (Count);
      Declare_Value (P, C, Name, V, Opt);
      Free_All (Texts);
   exception
      when others =>
         Free_All (Texts);
         raise;
   end Create;

   function Kind (P : Param) return Param_Type is
   begin
      if P.Handle = System.Null_Address then
         raise Argument_Error with "the parameter was never declared, or was closed";
      end if;
      return P.Of_Type;
   end Kind;

   --  Its value as C lends it (valid until the next call on it), checked to be of type T.
   function Value_Of (P : in out Param; T : Param_Type) return Crom.C.Param_Value is
      Value : aliased Crom.C.Param_Value := No_Value;
   begin
      Check (Integer (Crom.C.Param_Get (Checked (P.Handle, "parameter"), Value'Access)));
      if Type_Of (Value.Kind) /= T then
         raise Type_Error with
           "the parameter is of type " & Param_Type'Image (Type_Of (Value.Kind)) & ", not "
           & Param_Type'Image (T);
      end if;
      return Value;
   end Value_Of;

   function Get_Boolean (P : in out Param) return Boolean is
     (Value_Of (P, Boolean_Param).Bool_Value /= 0);

   function Get_Integer (P : in out Param) return Interfaces.Integer_64 is
     (Value_Of (P, Integer_Param).Integer_Value);

   function Get_Float (P : in out Param) return Long_Float is
     (Long_Float (Value_Of (P, Float_Param).Double_Value));

   --  A text C lends, NUL-terminated, by its address.
   function As_Chars is new Ada.Unchecked_Conversion (System.Address, Interfaces.C.Strings.chars_ptr);

   function Text_At (Address : System.Address) return String is
     (if Address = System.Null_Address then "" else Interfaces.C.Strings.Value (As_Chars (Address)));

   function Get_String (P : in out Param) return String is
     (Text_At (Value_Of (P, String_Param).String_Value));

   --  The items of a list C lends.
   generic
      type C_Item is private;
      type Item is private;
      type Items is array (Positive range <>) of Item;
      with function From_C (I : C_Item) return Item;
      Of_Type : Param_Type;
   function Get_List (P : in out Param) return Items;

   function Get_List (P : in out Param) return Items is
      Value : constant Crom.C.Param_Value := Value_Of (P, Of_Type);
      Count : constant Natural := Natural (Value.Count);
      type C_Items is array (1 .. Count) of C_Item with Convention => C;
      Lent  : C_Items with Import, Address => Value.List;
      Got   : Items (1 .. Count);
   begin
      if Count > 0 then
         for K in Got'Range loop
            Got (K) := From_C (Lent (K));
         end loop;
      end if;
      return Got;
   end Get_List;

   function Bool_From (B : Unsigned_8) return Boolean is (B /= 0);
   function Double_From (F : Interfaces.C.double) return Long_Float is (Long_Float (F));

   function Bytes_Of is new Get_List (Unsigned_8, Unsigned_8, Byte_Array, Byte_Of, Bytes_Param);
   function Booleans_Of is new Get_List (Unsigned_8, Boolean, Boolean_Array, Bool_From, Booleans_Param);
   function Integers_Of is new Get_List (Integer_64, Integer_64, Integer_Array, Integer_Of, Integers_Param);
   function Floats_Of is new Get_List (Interfaces.C.double, Long_Float, Float_Array, Double_From, Floats_Param);

   function Get_Bytes (P : in out Param) return Byte_Array renames Bytes_Of;
   function Get_Booleans (P : in out Param) return Boolean_Array renames Booleans_Of;
   function Get_Integers (P : in out Param) return Integer_Array renames Integers_Of;
   function Get_Floats (P : in out Param) return Float_Array renames Floats_Of;

   function Get_Strings (P : in out Param) return String_Lists.Vector is
      Value : constant Crom.C.Param_Value := Value_Of (P, Strings_Param);
      Count : constant Natural := Natural (Value.Count);
      Got   : String_Lists.Vector;
   begin
      if Count > 0 then
         declare
            Lent : Address_Array (1 .. Count) with Import, Address => Value.List;
         begin
            for A of Lent loop
               Got.Append (Text_At (A));
            end loop;
         end;
      end if;
      return Got;
   end Get_Strings;

   function Updated (P : in out Param) return Boolean is
      Is_New : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Param_Updated (Checked (P.Handle, "parameter"), Is_New'Access)));
      return Is_New /= 0;
   end Updated;

   procedure Set_Value (P : in out Param; Value : Crom.C.Param_Value) is
      Given : aliased constant Crom.C.Param_Value := Value;
   begin
      Check (Integer (Crom.C.Param_Set (Checked (P.Handle, "parameter"), Given'Access)));
   end Set_Value;

   procedure Set (P : in out Param; Value : Boolean) is
      V : Crom.C.Param_Value := Scalar (Boolean_Param);
   begin
      V.Bool_Value := Boolean'Pos (Value);
      Set_Value (P, V);
   end Set;

   procedure Set (P : in out Param; Value : Interfaces.Integer_64) is
      V : Crom.C.Param_Value := Scalar (Integer_Param);
   begin
      V.Integer_Value := Value;
      Set_Value (P, V);
   end Set;

   procedure Set (P : in out Param; Value : Long_Float) is
      V : Crom.C.Param_Value := Scalar (Float_Param);
   begin
      V.Double_Value := Interfaces.C.double (Value);
      Set_Value (P, V);
   end Set;

   procedure Set (P : in out Param; Value : String) is
      Text : aliased Interfaces.C.char_array := To_C (Value, "the value of a parameter");
      V : Crom.C.Param_Value := Scalar (String_Param);
   begin
      V.String_Value := Text'Address;
      Set_Value (P, V);
   end Set;

   function Given (C : Component'Class; Name : String) return Boolean is
      Is_Given : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Param_Given (Handle_Of (C), To_C (Name, "the name of a parameter"), Is_Given'Access)));
      return Is_Given /= 0;
   end Given;

   function Param_Names (C : Component'Class) return String_Lists.Vector is
      Text  : aliased Interfaces.C.Strings.chars_ptr := Interfaces.C.Strings.Null_Ptr;
      Names : String_Lists.Vector;
   begin
      Check (Integer (Crom.C.Component_Parameter_Names (Handle_Of (C), Text'Access)));
      declare
         --  One per line.
         Said  : constant String := Crom.Glue.Taken (Text);
         First : Positive := Said'First;
      begin
         for K in Said'Range loop
            if Said (K) = ASCII.LF then
               Names.Append (Said (First .. K - 1));
               First := K + 1;
            end if;
         end loop;
         if First <= Said'Last then
            Names.Append (Said (First .. Said'Last));
         end if;
      end;
      return Names;
   end Param_Names;

   --  The value of P, whatever its type.
   function Any_Value (P : in out Param) return Param_Value is
   begin
      case P.Of_Type is
         when Boolean_Param => return (Boolean_Param, 0, Get_Boolean (P));
         when Integer_Param => return (Integer_Param, 0, Get_Integer (P));
         when Float_Param => return (Float_Param, 0, Get_Float (P));
         when String_Param =>
            declare
               V : constant String := Get_String (P);
            begin
               return (String_Param, V'Length, V);
            end;
         when Bytes_Param =>
            declare
               V : constant Byte_Array := Get_Bytes (P);
            begin
               return (Bytes_Param, V'Length, V);
            end;
         when Booleans_Param =>
            declare
               V : constant Boolean_Array := Get_Booleans (P);
            begin
               return (Booleans_Param, V'Length, V);
            end;
         when Integers_Param =>
            declare
               V : constant Integer_Array := Get_Integers (P);
            begin
               return (Integers_Param, V'Length, V);
            end;
         when Floats_Param =>
            declare
               V : constant Float_Array := Get_Floats (P);
            begin
               return (Floats_Param, V'Length, V);
            end;
         when Strings_Param => return (Strings_Param, 0, Get_Strings (P));
      end case;
   end Any_Value;

   function Param_Values (C : Component'Class) return Value_Maps.Map is
      Values : Value_Maps.Map;
   begin
      for Name of Param_Names (C) loop
         declare
            P     : Param;
            Value : aliased Crom.C.Param_Value := No_Value;
            Found : aliased System.Address := System.Null_Address;
         begin
            Check (Integer (Crom.C.Param_Find (Handle_Of (C), To_C (Name, "the name of a parameter"), Found'Access)));
            P.Handle := Found;
            Check (Integer (Crom.C.Param_Get (P.Handle, Value'Access)));
            P.Of_Type := Type_Of (Value.Kind);
            Values.Insert (Name, Any_Value (P));
         end;
      end loop;
      return Values;
   end Param_Values;

   procedure Freeze_Parameters (C : in out Component'Class; Reason : String) is
      Said : aliased constant Interfaces.C.char_array := To_C (Reason, "the reason");
   begin
      Check (Integer (Crom.C.Component_Freeze_Parameters (Handle_Of (C), Said'Address)));
   end Freeze_Parameters;

   procedure Unfreeze_Parameters (C : in out Component'Class) is
   begin
      Check (Integer (Crom.C.Component_Freeze_Parameters (Handle_Of (C), System.Null_Address)));
   end Unfreeze_Parameters;

   procedure Serve_Parameters (C : in out Component'Class) is
   begin
      Check (Integer (Crom.C.Component_Serve_Parameters (Handle_Of (C))));
   end Serve_Parameters;

   procedure Close (P : in out Param) is
      Handle : constant System.Address := P.Handle;
   begin
      P.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Param_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (P : in out Param) is
   begin
      Close (P);
   end Finalize;

end Crom.Parameters;
