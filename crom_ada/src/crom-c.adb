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


--  The sizes of the structs that start with theirs (Aud-23), as this binding knows them.
with System.Storage_Elements;

package body Crom.C is

   function Listed (First : System.Address; Count : Natural) return List is
      use System.Storage_Elements;
   begin
      return Result : List (1 .. Count) do
         if Count > 0 then
            declare
               Step : constant size_t with Import, Address => First;
            begin
               for I in Result'Range loop
                  declare
                     Item : constant Element
                       with Import, Address => First + Storage_Offset (size_t (I - 1) * Step);
                  begin
                     Result (I) := Item;
                  end;
               end loop;
            end;
         end if;
      end return;
   end Listed;


   function Options_Size return size_t is (size_t (Options'Max_Size_In_Storage_Elements));
   function Sample_Info_Size return size_t is (size_t (Sample_Info'Max_Size_In_Storage_Elements));
   function Schedule_Size return size_t is (size_t (Schedule'Max_Size_In_Storage_Elements));
   function Tick_Size return size_t is (size_t (Tick'Max_Size_In_Storage_Elements));
   function Run_Report_Size return size_t is (size_t (Run_Report'Max_Size_In_Storage_Elements));
   function Stage_Size return size_t is (size_t (Stage'Max_Size_In_Storage_Elements));
   function Cycle_View_Size return size_t is (size_t (Cycle_View'Max_Size_In_Storage_Elements));
   function Component_View_Size return size_t is (size_t (Component_View'Max_Size_In_Storage_Elements));
   function Topic_View_Size return size_t is (size_t (Topic_View'Max_Size_In_Storage_Elements));
   function Guarded_Stats_Size return size_t is (size_t (Guarded_Stats'Max_Size_In_Storage_Elements));
   function Remote_Port_Size return size_t is (size_t (Remote_Port'Max_Size_In_Storage_Elements));
   function Remote_Component_Size return size_t is (size_t (Remote_Component'Max_Size_In_Storage_Elements));
   function Remote_Change_Size return size_t is (size_t (Remote_Change'Max_Size_In_Storage_Elements));
   function Mode_Status_Size return size_t is (size_t (Mode_Status'Max_Size_In_Storage_Elements));
   function Mode_Event_Size return size_t is (size_t (Mode_Event'Max_Size_In_Storage_Elements));
   function Param_Options_Size return size_t is (size_t (Param_Options'Max_Size_In_Storage_Elements));

end Crom.C;
