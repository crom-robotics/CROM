// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


// What fmrico's programs print of each report (D-179): its name first.
#pragma once
#include <iostream>
#include "crom/crom.hpp"

inline void print_reports(const crom::RunReports & reports)
{
  for (const auto & activity : reports.activities) {
    std::cout << "report " << activity.name << " stop " << crom::to_string(activity.stop) << " steps " <<
      activity.steps << " misses " << activity.deadline_misses << " allocations " << activity.allocations <<
      std::endl;
  }
  for (const auto & chain : reports.chains) {
    std::cout << "report " << chain.whole.name << " stop " << crom::to_string(chain.whole.stop) << " steps " <<
      chain.whole.steps << std::endl;
  }
}
