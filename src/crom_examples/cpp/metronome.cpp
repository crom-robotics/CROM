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

// How steady a cycle is, with and without real time: `ros2 run crom_examples metronome_cpp`.
//
// A step that does nothing, a thousand times per second for five seconds, and then how
// late the cycles started. With `rt` it asks for real-time scheduling:
//
//     metronome_cpp            ordinary scheduling
//     metronome_cpp rt         real time, if the system allows it
//     metronome_cpp rt 20      the same, for 20 seconds
//
// Try both while the machine is busy (a compilation, for instance).

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  bool real_time = false;
  std::uint64_t seconds = 5;
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    if (argument == "rt") {
      real_time = true;
    } else if (std::atoll(argv[i]) > 0) {
      seconds = static_cast<std::uint64_t>(std::atoll(argv[i]));
    }
  }
  try {
    crom::Component component("metronome");
    auto schedule = crom::Schedule::hz(1000.0);
    schedule.max_cycles(seconds * 1000).realtime(real_time ? crom::Realtime::IfPermitted : crom::Realtime::Off);
    std::cout << "1000 Hz for " << seconds << " s..." << std::endl;
    const auto report = component.run(schedule, crom::Inputs(), [](crom::Cycle &) {});

    if (report.realtime) {
      std::cout << "Real time, priority " << *report.realtime << std::endl;
    } else if (real_time) {
      std::cout << "Real time is not allowed here (see `ulimit -r` and `ulimit -l`): ordinary scheduling" << std::endl;
    } else {
      std::cout << "Ordinary scheduling" << std::endl;
    }
    const auto us = [](std::chrono::nanoseconds d) {return d.count() / 1000;};
    std::cout << report.steps << " cycles: latest start " << us(report.max_late) << " us, longest step " <<
      us(report.max_step) << " us, " << report.deadline_misses << " late, " << report.skipped << " skipped" <<
      std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "metronome: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
