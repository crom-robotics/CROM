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

procedure Round_Trip_G
  (Data   : System.Address;
   Size   : Natural;
   Output : out Crom.Bytes.Buffer;
   Same   : out Boolean)
is
   First, Second : Message;
   Reader        : Crom.CDR.Reader;
   Measure       : Crom.CDR.Writer;
   Writer        : Crom.CDR.Writer;
begin
   Crom.CDR.Open (Reader, Data, Size);
   Decode (First, Reader);
   --  Once to know the size, once to write exactly that.
   Crom.CDR.Open (Measure, System.Null_Address, 0);
   Encode (First, Measure);
   Crom.Bytes.Set_Length (Output, Crom.CDR.Size (Measure));
   Crom.CDR.Open (Writer, Crom.Bytes.Address (Output), Crom.Bytes.Length (Output));
   Encode (First, Writer);
   Crom.CDR.Open (Reader, Crom.Bytes.Address (Output), Crom.Bytes.Length (Output));
   Decode (Second, Reader);
   Same := First = Second and then Crom.CDR.Size (Writer) = Crom.CDR.Size (Measure);
end Round_Trip_G;
