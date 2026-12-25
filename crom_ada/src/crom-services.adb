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

   function Request_Bytes is new Crom.Glue.Encoded (Request, Encode_Request);
   function Response_Bytes is new Crom.Glue.Encoded (Response, Encode_Response);
   procedure Decode_Request_Of is new Crom.Glue.Decoded (Request, Decode_Request);
   procedure Decode_Response_Of is new Crom.Glue.Decoded (Response, Decode_Response);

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
      --  crom_port_kind_t: a server (ABI 1.10).
      S.Kind := 7;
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

   function Wait (S : in out Server; Timeout : Duration) return Boolean is
      Pending : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer (Crom.C.Server_Wait (Checked (S.Handle, "server"), Crom.C.To_Ns (Timeout), Pending'Access)));
      return Pending /= 0;
   end Wait;

   procedure Reply (S : in out Server; T : Ticket; A : Response) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Response_Bytes (A);
      Given : aliased constant Crom.C.Ticket := T.Value;
   begin
      Check
        (Integer
           (Crom.C.Server_Reply
              (Checked (S.Handle, "server"), Given'Access, Bytes'Address, Interfaces.C.size_t (Bytes'Length))));
   end Reply;

   --  The loop is the core's (crom_server_serve, D-163): this only reads and answers.
   procedure Answer_All (S : in out Server) is
      type Code is new Crom.Glue.Answer_Code with null record;

      overriding function Answer
        (C : in out Code; Data : System.Address; Len : Interfaces.C.size_t; Reply : System.Address)
         return Interfaces.C.int;

      overriding function Answer
        (C : in out Code; Data : System.Address; Len : Interfaces.C.size_t; Reply : System.Address)
         return Interfaces.C.int
      is
         R : Request;
      begin
         begin
            Decode_Request_Of (Data, Len, R);
         exception
            when Error : others =>
               Crom.Glue.Keep (C, Error);
               return Crom.Glue.Status_Message;
         end;
         declare
            Bytes : aliased constant Ada.Streams.Stream_Element_Array := Response_Bytes (Answer (R));
         begin
            return Crom.C.Reply_Set (Reply, Bytes'Address, Interfaces.C.size_t (Bytes'Length));
         end;
      end Answer;

      Serving : Code;
   begin
      Crom.Glue.Serve (Checked (S.Handle, "server"), Serving);
   end Answer_All;

   procedure Close (S : in out Server) is
      Handle : constant System.Address := S.Handle;
   begin
      S.Handle := System.Null_Address;
      S.Kind := 0;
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

   function Lost (S : Server) return Interfaces.Unsigned_64 is (Crom.C.Server_Lost (Checked (S.Handle, "server")));

   function Lost (Cl : Client) return Interfaces.Unsigned_64 is
     (Crom.C.Client_Lost (Checked (Cl.Handle, "client")));

   function Ready (Cl : Client) return Boolean is
      Is_Ready : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check (Integer (Crom.C.Client_Ready (Checked (Cl.Handle, "client"), Is_Ready'Access)));
      return Is_Ready /= 0;
   end Ready;

   procedure Call (Cl : in out Client; R : Request; Seq : out Interfaces.Unsigned_64) is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Request_Bytes (R);
      Sent  : aliased Interfaces.Unsigned_64 := 0;
   begin
      Check
        (Integer
           (Crom.C.Client_Call
              (Checked (Cl.Handle, "client"), Bytes'Address, Interfaces.C.size_t (Bytes'Length), Sent'Access)));
      Seq := Sent;
   end Call;

   procedure Call (Cl : in out Client; R : Request) is
      Ignored : Interfaces.Unsigned_64;
   begin
      Call (Cl, R, Ignored);
   end Call;

   procedure Take
     (Cl : in out Client; A : out Response; Seq : out Interfaces.Unsigned_64; Available : out Boolean)
   is
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Number : aliased Interfaces.Unsigned_64 := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Client_Take
              (Checked (Cl.Handle, "client"), Data'Access, Len'Access, Number'Access, Is_One'Access)));
      Available := Is_One /= 0;
      Seq := Number;
      if Available then
         Decode_Response_Of (Data, Len, A);
      end if;
   end Take;

   function Wait (Cl : in out Client; Timeout : Duration) return Boolean is
      Arrived : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer (Crom.C.Client_Wait (Checked (Cl.Handle, "client"), Crom.C.To_Ns (Timeout), Arrived'Access)));
      return Arrived /= 0;
   end Wait;

   procedure Call_Wait
     (Cl : in out Client; R : Request; Timeout : Duration; A : out Response; Available : out Boolean)
   is
      Bytes  : aliased constant Ada.Streams.Stream_Element_Array := Request_Bytes (R);
      Data   : aliased System.Address := System.Null_Address;
      Len    : aliased Interfaces.C.size_t := 0;
      Is_One : aliased Interfaces.C.unsigned_char := 0;
   begin
      Check
        (Integer
           (Crom.C.Client_Call_Wait
              (Checked (Cl.Handle, "client"), Bytes'Address, Interfaces.C.size_t (Bytes'Length),
               Crom.C.To_Ns (Timeout), Data'Access, Len'Access, Is_One'Access)));
      Available := Is_One /= 0;
      if Available then
         Decode_Response_Of (Data, Len, A);
      end if;
   end Call_Wait;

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

   function Ask
     (Cl : in out Client; R : Request; Timeout : Duration := Service_Timeout) return Response is
      Bytes : aliased constant Ada.Streams.Stream_Element_Array := Request_Bytes (R);
      Data  : aliased System.Address := System.Null_Address;
      Len   : aliased Interfaces.C.size_t := 0;
      A     : Response;
   begin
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
