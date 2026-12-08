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

// A component with a fast loop and a slow one: `ros2 run crom_examples two_rates_cpp`.
//
// A controller that plans five times per second, and commands fifty times per second on
// what a sensor reads a hundred times per second. Two sequences, each in its thread:
//
//     fast, 100 Hz:   sensor, controller (its cycles "fast", at 50 Hz)
//     slow, 5 Hz:     controller (its main cycles)
//
// The controller is one component with two kinds of cycles. Its main ones take it through
// its life cycle; the others follow, each at its own rate.
//
//     two_rates_cpp          until Ctrl-C
//     two_rates_cpp 10       stop after 10 plans
//
// `crom ps` shows `/sensor`, `/controller` and `/controller:fast`, each with its rate.

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <thread>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  const std::uint64_t plans = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  try {
    crom::Component sensor("sensor");
    crom::Component controller("controller");
    std::atomic<std::uint64_t> readings{0}, commands{0};
    std::atomic<bool> done{false};
    crom::SequenceReport fast_report;
    std::exception_ptr fast_failure;

    std::thread fast([&] {
        try {
          crom::Sequence sequence;
          sequence.add(sensor, crom::Inputs(), [&](crom::Cycle & cycle) {
              ++readings;
              if (done) {
                cycle.stop();
              }
            });
          // The same controller as below, in other cycles: half as often as the sensor.
          sequence.add(controller, crom::Inputs(), [&](crom::Cycle &) {++commands;}).cycle("fast").hz(50.0);
          // The signals are for the thread that started the program.
          fast_report = sequence.run(crom::Schedule::hz(100.0).handle_signals(false));
        } catch (...) {
          fast_failure = std::current_exception();
        }
      });

    crom::Sequence sequence;
    sequence.add(controller, crom::Inputs(), [&](crom::Cycle & cycle) {
        std::cout << "Plan " << cycle.number() << ": " << commands << " commands on " << readings <<
          " readings so far" << std::endl;
        if (plans > 0 && cycle.number() >= plans) {
          cycle.stop();
        }
      });
    crom::SequenceReport slow;
    std::exception_ptr slow_failure;
    try {
      slow = sequence.run(crom::Schedule::hz(5.0));
    } catch (...) {
      slow_failure = std::current_exception();
    }
    // Whatever ended the slow loop ends the fast one.
    done = true;
    fast.join();
    if (slow_failure) {
      std::rethrow_exception(slow_failure);
    }
    if (fast_failure) {
      std::rethrow_exception(fast_failure);
    }
    std::cout << "Stopped: " << slow.whole.steps << " plans, " << fast_report.stages[1].steps << " commands on " <<
      fast_report.stages[0].steps << " readings" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "two_rates: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
