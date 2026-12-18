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


with Ada.Streams;
with Interfaces.C;
with Crom.Glue;

package body Crom.Services is

   use type System.Address;
   use type Interfaces.C.unsigned_char;

   function To_C (Text : String; What : String) return Interfaces.C.char_array renames Crom.Glue.To_C;
   function Checked (Handle : System.Address; What : String) return System.Address renames Crom.Glue.Checked;

   --  A message in CDR, header included, in memory of its own: measured first, then written.
   generic
      type Message is private;
      with procedure Encode (M : Message; W : in out Crom.CDR.Writer);
   function Encoded (M : Message) return Ada.Streams.Stream_Element_Array;

   function Encoded (M : Message) return Ada.Streams.Stream_Element_Array is
      Measure : Crom.CDR.Writer;
   begin
      Crom.CDR.Open (Measure, System.Null_Address, 0);
      Encode (M, Measure);
      declare
         Bytes : aliased Ada.Streams.Stream_Element_Array
           (1 .. Ada.Streams.Stream_Element_Offset (Crom.CDR.Size (Measure)));
         W     : Crom.CDR.Writer;
      begin
         Crom.CDR.Open (W, Bytes'Address, Bytes'Length);
         Encode (M, W);
         return Bytes;
      end;
   end Encoded;

   function Request_Bytes is new Encoded (Request, Encode_Request);
   function Response_Bytes is new Encoded (Response, Encode_Response);

   --  A message from bytes the library lent: valid until its next call, so decoded at once.
   generic
      type Message is private;
      with procedure Decode (M : out Message; R : in out Crom.CDR.Reader);
   procedure Decoded (Data : System.Address; Len : Interfaces.C.size_t; M : out Message);

   procedure Decoded (Data : System.Address; Len : Interfaces.C.size_t; M : out Message) is
      R : Crom.CDR.Reader;
   begin
      Crom.CDR.Open (R, Data, Natural (Len));
      Decode (M, R);
   end Decoded;

   procedure Decode_Request_Of is new Decoded (Request, Decode_Request);
   procedure Decode_Response_Of is new Decoded (Response, Decode_Response);

   ----------------
   -- A server --
   ----------------

   procedure Serve
     (S    : in out Server;
      C    : in out Component'Class;
      Name : String;
      Opt  : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := Crom.Glue.To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Serve
              (Handle_Of (C), To_C (Name, "the name of the service"), Interfaces.C.To_C (Type_Name),
               C_Opt'Access, Handle'Access)));
      Close (S);
      S.Handle := Handle;
   end Serve;

   procedure Take (S : in out Server; R : out Request; T : out Ticket; Available : out Boolean) is
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Taken  : aliased Crom.C.Ticket := (0, 0);
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Server_Take (Checked (S.Handle, "server"), Data'Access, Len'Access, Taken'Access, Is_One'Access)));
      Available := Is_One /= 0;
      T := (Value => Taken);
      if Available then
         Decode_Request_Of (Data, Len, R);
      end if;
   end Take;

   procedure Reply (S : in out Server; T : Ticket; A : Response) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Response_Bytes (A);
      Given : aliased constant Crom.C.Ticket := T.Value;
   begin
      Check
        (Integer
           (Crom.C.Server_Reply
              (Checked (S.Handle, "server"), Given'Access, Bytes'Address, Interfaces.C.size_t (Bytes'Length))));
   end Reply;

   procedure Answer_All (S : in out Server) is
      R         : Request;
      T         : Ticket;
      Available : Boolean;
   begin
      loop
         Take (S, R, T, Available);
         exit when not Available;
         Reply (S, T, Answer (R));
      end loop;
   end Answer_All;

   procedure Close (S : in out Server) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Server_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (S : in out Server) is
   begin
      Close (S);
   end Finalize;

   ----------------
   -- A client --
   ----------------

   procedure Connect
     (Cl   : in out Client;
      C    : in out Component'Class;
      Name : String;
      Opt  : Options := Default_Options)
   is
      Handle : aliased System.Address := System.Null_Address;
      C_Opt  : aliased constant Crom.C.Options := Crom.Glue.To_C (Opt);
   begin
      Check
        (Integer
           (Crom.C.Client_Create
              (Handle_Of (C), To_C (Name, "the name of the service"), Interfaces.C.To_C (Type_Name),
               C_Opt'Access, Handle'Access)));
      Close (Cl);
      Cl.Handle := Handle;
   end Connect;

   function Ready (Cl : Client) return Boolean is
      Is_Ready : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Client_Ready (Checked (Cl.Handle, "client"), Is_Ready'Access)));
      return Is_Ready /= 0;
   end Ready;

   procedure Call (Cl : in out Client; R : Request) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Request_Bytes (R);
      Seq   : aliased Interfaces.Unsigned_64 := 0;
   begin
      Check
        (Integer
           (Crom.C.Client_Call
              (Checked (Cl.Handle, "client"), Bytes'Address, Interfaces.C.size_t (Bytes'Length), Seq'Access)));
   end Call;

   procedure Answer (Cl : in out Client; A : out Response; Available : out Boolean) is
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer (Crom.C.Client_Answer (Checked (Cl.Handle, "client"), Data'Access, Len'Access, Is_One'Access)));
      Available := Is_One /= 0;
      if Available then
         Decode_Response_Of (Data, Len, A);
      end if;
   end Answer;

   function Ask (Cl : in out Client; R : Request; Timeout : Duration := 5.0) return Response is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Request_Bytes (R);
      Data  : aliased System.Address := System.Null_Address;
      Len   : aliased Interfaces.C.size_t := 0;
      A     : Response;
   begin
      if Timeout <= 0.0 then
         raise Argument_Error with "the timeout of an ask must be more than zero";
      end if;
      Check
        (Integer
           (Crom.C.Client_Ask
              (Checked (Cl.Handle, "client"), Bytes'Address, Interfaces.C.size_t (Bytes'Length),
               Crom.C.To_Ns (Timeout), Data'Access, Len'Access, System.Null_Address)));
      Decode_Response_Of (Data, Len, A);
      return A;
   end Ask;

   procedure Close (Cl : in out Client) is
      Handle : constant System.Address := Cl.Handle;
   begin
      Cl.Handle := System.Null_Address;
      if Handle /= System.Null_Address then
         Crom.C.Client_Destroy (Handle);
      end if;
   end Close;

   overriding procedure Finalize (Cl : in out Client) is
   begin
      Close (Cl);
   end Finalize;

end Crom.Services;
