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

// A component that hands its loop to CROM: `ros2 run crom_examples relay_cpp`.
//
// Twice per second it reads /chatter and writes what it heard on /relay. It asks for
// data at most 2.5 s old: start it with a talker, stop the talker, and the step stops
// running (the cycles are held) until a talker is back. Ctrl-C ends it in order.
//
// `crom ps` shows what its cycles are doing while it runs. With a number of milliseconds
// as argument, every step takes that long: `relay_cpp 700` is always late.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "crom/crom.hpp"
#include "example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  using namespace std::chrono_literals;
  // Pretended work per step, to see what a step that takes too long looks like.
  const std::chrono::milliseconds work(argc > 1 ? std::atol(argv[1]) : 0);
  try {
    crom::Component component("relay");
    auto chatter = component.connect<example_interfaces::msg::String>("/chatter");
    auto relay = component.connect_out<example_interfaces::msg::String>("/relay");
    // The contract: the step only runs on data this recent.
    chatter.set_max_age(2500ms);

    std::uint64_t previous = 0;
    const auto report = component.run(
      crom::Schedule::hz(2.0), crom::Inputs(chatter), [&](crom::Cycle & cycle) {
        const std::uint64_t held = cycle.number() - previous - 1;
        previous = cycle.number();
        if (held > 0) {
          std::cout << "Cycle " << cycle.number() << ": fresh data after " << held << " held cycles" << std::endl;
        }
        const bool news = chatter.updated();
        // Whatever is published from here on is for the next cycle.
        if (const auto * message = chatter.get()) {
          std::cout << "Cycle " << cycle.number() << ": heard '" << message->data << "' (" <<
            (news ? "new" : "again") << ")" << std::endl;
          example_interfaces::msg::String out;
          out.data = "Relayed: " + message->data;
          relay.set(out);
        }
        if (work > 0ms) {
          // A stretch with a name: `crom trace` shows it under `/relay:work`.
          const auto working = cycle.span("work");
          std::this_thread::sleep_for(work);
        }
      });
    std::cout << "Stopped: " << report.steps << " steps, " << report.held << " held cycles, " <<
      report.deadline_misses << " late" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "relay: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
