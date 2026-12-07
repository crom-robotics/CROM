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

// Three components in one process, run in a fixed order: `ros2 run crom_examples pipeline_cpp`.
//
// A sensor publishes a reading, a filter passes it on and a controller works on it, ten
// times per second. In that order, what the sensor reads in a cycle reaches the
// controller in that same cycle. With `reverse` they run the other way round, and each
// one works on what the next one left the cycle before: the reading is two cycles old.
//
//     pipeline_cpp              sensor, filter, controller
//     pipeline_cpp reverse      controller, filter, sensor
//     pipeline_cpp 20           stop after 20 cycles
//
// `crom ps` shows the three components, and `crom trace gantt` their steps in order.

#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  using example_interfaces::msg::String;
  bool reverse = false;
  std::uint64_t cycles = 0;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "reverse") {
      reverse = true;
    } else if (std::atoll(argv[i]) > 0) {
      cycles = static_cast<std::uint64_t>(std::atoll(argv[i]));
    }
  }
  try {
    crom::Component sensor("sensor");
    crom::Component filter("filter");
    crom::Component controller("controller");
    auto raw = sensor.connect_out<String>("/raw");
    auto raw_in = filter.connect<String>("/raw");
    auto filtered = filter.connect_out<String>("/filtered");
    auto filtered_in = controller.connect<String>("/filtered");

    // The steps. Each reading is the number of its cycle.
    const std::function<void(crom::Cycle &)> read = [&](crom::Cycle & cycle) {
        String reading;
        reading.data = std::to_string(cycle.number());
        raw.set(reading);
      };
    const std::function<void(crom::Cycle &)> pass = [&](crom::Cycle &) {
        if (const auto * reading = raw_in.get()) {
          filtered.set(*reading);
        }
      };
    const std::function<void(crom::Cycle &)> decide = [&](crom::Cycle & cycle) {
        if (const auto * reading = filtered_in.get()) {
          const std::uint64_t read_in = std::stoull(reading->data);
          std::cout << "Cycle " << cycle.number() << ": the controller works on reading " << read_in << " (" <<
            cycle.number() - read_in << " cycles old)" << std::endl;
        }
      };

    crom::Sequence sequence;
    if (reverse) {
      sequence.add(controller, crom::Inputs(filtered_in), decide);
      sequence.add(filter, crom::Inputs(raw_in), pass);
      sequence.add(sensor, crom::Inputs(), read);
    } else {
      sequence.add(sensor, crom::Inputs(), read);
      sequence.add(filter, crom::Inputs(raw_in), pass);
      sequence.add(controller, crom::Inputs(filtered_in), decide);
    }
    auto schedule = crom::Schedule::hz(10.0);
    if (cycles > 0) {
      schedule.max_cycles(cycles);
    }
    const auto report = sequence.run(schedule);
    std::cout << "Stopped: " << report.whole.steps << " cycles, longest " << report.whole.max_step.count() / 1000 <<
      " us" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "pipeline: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
