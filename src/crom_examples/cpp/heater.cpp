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

// A component with a life cycle of its own: `ros2 run crom_examples heater_cpp`.
//
// It starts unconfigured and does nothing until it is told from outside:
//
//     crom lifecycle list
//     crom lifecycle set /heater configure
//     crom lifecycle set /heater activate
//     crom lifecycle set /heater deactivate
//     crom lifecycle set /heater shutdown
//
// While it is active it heats, twice per second. It refuses to be cleaned up while it is
// still hot: the code of a transition can say no.

#include <cstdio>
#include <iostream>

#include "crom/crom.hpp"

int main()
{
  try {
    crom::Component component("heater");
    auto schedule = crom::Schedule::hz(2.0);
    schedule.start_in(crom::State::Unconfigured);
    double temperature = 20.0;
    double target = 0.0;
    char text[64];
    std::cout << "Waiting to be configured (crom lifecycle set /heater configure)" << std::endl;
    const auto report = component.run(
      schedule, crom::Inputs(),
      [&](crom::Cycle & cycle) {
        temperature += (target - temperature) * 0.25;
        std::snprintf(text, sizeof(text), "%.1f", temperature);
        std::cout << "Cycle " << cycle.number() << ": " << text << " degrees" << std::endl;
      },
      [&](crom::Transition transition) {
        switch (transition) {
          case crom::Transition::Configure:
            target = 23.0;
            std::cout << "Configured: the target is 23.0 degrees" << std::endl;
            return true;
          case crom::Transition::Activate:
            std::cout << "Activated: heating" << std::endl;
            return true;
          case crom::Transition::Deactivate:
            std::cout << "Deactivated: not heating" << std::endl;
            return true;
          case crom::Transition::Cleanup:
            if (temperature > 21.0) {
              std::snprintf(text, sizeof(text), "%.1f", temperature);
              std::cout << "Refusing to clean up: still at " << text << " degrees" << std::endl;
              return false;
            }
            target = 0.0;
            std::cout << "Cleaned up" << std::endl;
            return true;
          case crom::Transition::Shutdown:
            std::cout << "Shutting down" << std::endl;
            return true;
        }
        return false;
      });
    std::cout << "Stopped: " << report.steps << " steps" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "heater: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
