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
// A component with parameters: `ros2 run crom_examples cruise_cpp`.
//
// Twice per second it says how fast it is going, on the console and on /cruise. How fast
// is a parameter, max_speed, declared with its limits: between 0 and 2 m/s. It can be
// given when the component starts and changed while it runs:
//
//     ros2 run crom_examples cruise_cpp --ros-args -p max_speed:=0.5
//     ros2 param set /cruise max_speed 1.5
//
// There is no callback: the step reads the parameter like it reads an input, a change is
// applied between two steps, and one that breaks what was declared (max_speed 9) is
// refused before it reaches the component.

#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>

#include "crom/crom.hpp"
#include "example_interfaces/msg/string.hpp"

namespace
{

// A number as the other languages print it: 2, 0.5, 1.25.
std::string number(double value)
{
  std::ostringstream text;
  text << value;
  return text.str();
}

}  // namespace

int main()
{
  try {
    crom::Component component("cruise");
    crom::ParamOptions limits;
    limits.description = "How fast to go, in m/s";
    limits.range = {0.0, 2.0};
    auto max_speed = component.param("max_speed", 1.0, limits);
    auto label = component.param("label", "Cruising");
    // Said once, when it starts: nobody changes it afterwards.
    crom::ParamOptions fixed;
    fixed.read_only = true;
    auto wheels = component.param("wheels", 4, fixed);
    auto cruise = component.connect_out<example_interfaces::msg::String>("/cruise");
    component.info(
      std::to_string(wheels.get()) + " wheels, at most " + number(max_speed.get()) + " m/s");

    const auto report = component.run(
      crom::Schedule::hz(2.0), crom::Inputs(), [&](crom::Cycle & cycle) {
        if (max_speed.updated()) {
          component.info("max_speed is now " + number(max_speed.get()) + " m/s");
        }
        // The same value from the start of the step to its end, whatever is asked meanwhile.
        example_interfaces::msg::String message;
        message.data = label.get() + " at " + number(max_speed.get()) + " m/s";
        std::cout << "Cycle " << cycle.number() << ": " << message.data << std::endl;
        cruise.set(message);
      });
    std::cout << "Stopped: " << report.steps << " steps" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "cruise: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
