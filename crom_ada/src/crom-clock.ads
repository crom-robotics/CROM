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

--  The clock of the domain, from outside (D-125): what `crom clock pin|unpin` and
--  `crom fault clock-reset` do. A pin lasts while the daemon of the domain lives
--  (Unanswered_Error without one).

with Interfaces;

package Crom.Clock is

   --  Keeps the clock with Which: "system", "sim", "gazebo" or "gazebo <world>".
   procedure Pin (Which : String);

   --  Back to following /clock while a node publishes it.
   procedure Unpin;

   --  The pin, or "" if there is none.
   function Pinned return String;

   --  Starts the time of the domain again, as the system's: the epochs before and after.
   procedure Restart (Before, After : out Interfaces.Unsigned_32);

end Crom.Clock;
