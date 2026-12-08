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

--  Decodes a message, encodes it again and decodes the result: what every generated
--  type must survive. Instantiated once per type by the generated Dispatch package.

with Crom.Bytes;
with Crom.CDR;
with System;

generic
   type Message is private;
   with procedure Encode (M : Message; W : in out Crom.CDR.Writer);
   with procedure Decode (M : out Message; R : in out Crom.CDR.Reader);
procedure Round_Trip_G
  (Data   : System.Address;
   Size   : Natural;
   Output : out Crom.Bytes.Buffer;
   Same   : out Boolean);
