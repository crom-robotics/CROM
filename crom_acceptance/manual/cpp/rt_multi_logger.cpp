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


// fmrico's rt-multi-logger.cpp: five components with two activities each at 5 Hz, in one
// run from a container of references; they fire together, or staggered with --offsets.
#include <chrono>
#include <string>
#include <vector>
#include "crom/crom.hpp"
#include "report.hpp"

using namespace std::chrono_literals;

void waste_time(crom::Duration duration)
{
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < duration.to_chrono()) {}
}

// When the cycle was due: its time less how late it began.
long planned(const crom::Cycle & cycle)
{
  return static_cast<long>(cycle.now().nanoseconds() - cycle.late().count());
}

class RTLogger : public crom::Component
{
public:
  RTLogger(const std::string & name, std::chrono::milliseconds offset)
  : crom::Component(name)
  {
    const crom::Schedule my_schedule =
      crom::hz(5.0).realtime(crom::Realtime::IfPermitted).deadline(200ms).budget(150ms).offset(offset);
    activity(name + "_main", my_schedule, &RTLogger::step);
    activity(name + "_aux", my_schedule, &RTLogger::auxiliary_step);
  }

  // The cycle is not kept (it cannot be): its number and its time are.
  void step(crom::Cycle & cycle)
  {
    info("step %lu at %ld planned %ld", static_cast<unsigned long>(cycle.number()),
      static_cast<long>(cycle.now().nanoseconds()), planned(cycle));
    waste_time(20ms);
  }

  void auxiliary_step(crom::Cycle & cycle)
  {
    info("auxiliary_step %lu at %ld planned %ld", static_cast<unsigned long>(cycle.number()),
      static_cast<long>(cycle.now().nanoseconds()), planned(cycle));
    waste_time(20ms);
  }
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const bool offsets = argc > 1 && std::string(argv[1]) == "--offsets";
  const auto offset = [offsets](int i) {return offsets ? std::chrono::milliseconds(20 * i) : 0ms;};
  RTLogger logger_1("rtlogger_1", offset(0));
  RTLogger logger_2("rtlogger_2", offset(1));
  RTLogger logger_3("rtlogger_3", offset(2));
  RTLogger logger_4("rtlogger_4", offset(3));
  RTLogger logger_5("rtlogger_5", offset(4));
  std::vector<crom::Runnable> loggers{logger_1, logger_2, logger_3, logger_4, logger_5};
  print_reports(crom::run(loggers));
  return 0;
}
