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

--  Rewiring the components of the domain while they run, from outside: what each of
--  their ports reads or writes, and pointing ports elsewhere (what `crom remap` does). A
--  port does what it is asked the next time it is read or written, between cycles in a
--  component that runs them. A remapping is all or nothing: if a rule cannot be done,
--  nothing changed, and the exception says why.

with Ada.Containers.Vectors;
with Ada.Strings.Unbounded;

package Crom.Remote is

   use Ada.Strings.Unbounded;

   --  A port of a component, as seen from outside.
   type Port is record
      Output   : Boolean := False;     --  it writes (otherwise it reads)
      Declared : Unbounded_String;     --  the name it was declared with: what names it
      Current  : Unbounded_String;     --  where it points now
      Ros_Type : Unbounded_String;
      --  What it is: in, out (a topic it reads or writes), server, client (a service),
      --  action_server or action_client (an action, moved with all its parts).
      Kind     : Unbounded_String;
   end record;

   --  A collection of ports reported for a remote component.
   package Port_Vectors is new Ada.Containers.Vectors (Positive, Port);

   --  A component that can be rewired, and its ports.
   type Component_Ports is record
      Node    : Unbounded_String;
      Pid     : Natural := 0;
      Ports   : Port_Vectors.Vector;
      Machine : Unbounded_String;   --  "machine:/node" names it on its machine
   end record;

   --  A collection of components and their reported ports.
   package Component_Vectors is new Ada.Containers.Vectors (Positive, Component_Ports);

   --  What a rule did.
   type Remapped is record
      Output : Boolean := False;
      Port   : Unbounded_String;       --  by the name it was declared with
      Before : Unbounded_String;
      Now    : Unbounded_String;
      Kind   : Unbounded_String;       --  what it is, as for a Port
   end record;

   --  A collection of remapping results.
   package Remapped_Vectors is new Ada.Containers.Vectors (Positive, Remapped);

   --  The components of the domain (of ROS_DOMAIN_ID and CROM_SHM_DIR) that can be
   --  rewired, of every machine if this one has a daemon, and their ports.
   function Ports return Component_Vectors.Vector;

   --  A rule: point Port (by the name it was declared with) to Topic.
   type Rule is record
      Port  : Unbounded_String;
      Topic : Unbounded_String;
   end record;

   --  Remapping rules to apply in one operation.
   type Rule_Array is array (Positive range <>) of Rule;

   --  Builds a rule that moves the declared Port to Topic.
   function To_Rule (Port : String; Topic : String) return Rule
     is ((To_Unbounded_String (Port), To_Unbounded_String (Topic)));

   --  Points ports of component Node elsewhere. Inputs switch only once their new topic
   --  has data within When_Ready, if it is not zero. Whether rules and waits make sense,
   --  the core says (Crom.Name_Error, Crom.Argument_Error...).
   function Remap
     (Node       : String;
      Rules      : Rule_Array;
      When_Ready : Duration := 0.0;
      Timeout    : Duration := 5.0) return Remapped_Vectors.Vector;

   --  The same with one rule.
   function Remap
     (Node       : String;
      Port       : String;
      Topic      : String;
      When_Ready : Duration := 0.0;
      Timeout    : Duration := 5.0) return Remapped_Vectors.Vector
     is (Remap (Node, (1 => To_Rule (Port, Topic)), When_Ready, Timeout));

   --  What Remap would do with these rules, without doing it (D-149): the same checks, where
   --  the component runs, and nothing changed. A problem raises with why for each rule; a
   --  Remap checks again.
   function Check
     (Node       : String;
      Rules      : Rule_Array;
      When_Ready : Duration := 0.0;
      Timeout    : Duration := 5.0) return Remapped_Vectors.Vector;

   --  The same with one rule.
   function Check
     (Node       : String;
      Port       : String;
      Topic      : String;
      When_Ready : Duration := 0.0;
      Timeout    : Duration := 5.0) return Remapped_Vectors.Vector
     is (Check (Node, (1 => To_Rule (Port, Topic)), When_Ready, Timeout));

   --  Points every port of component Node back where it was declared.
   function Reset (Node : String; Timeout : Duration := 5.0) return Remapped_Vectors.Vector;

end Crom.Remote;
