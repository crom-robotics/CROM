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


// fmrico's rt-logger.cpp: a component at 5 Hz whose step takes 50 ms, and its report.
#include <chrono>
#include "crom/crom.hpp"
#include "report.hpp"

using namespace std::chrono_literals;

void waste_time(crom::Duration duration)
{
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < duration.to_chrono()) {}
}

class RTLogger : public crom::Component
{
public:
  RTLogger()
  : crom::Component("rtlogger")
  {
    schedule(crom::hz(5.0).realtime(crom::Realtime::IfPermitted).deadline(200ms).budget(150ms));
  }

  void step(crom::Cycle & cycle) override
  {
    auto span = cycle.span("step");
    waste_time(50ms);
    info("Hello %d", ++count_);
  }

private:
  int count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  RTLogger rt_logger;
  print_reports(crom::run(rt_logger));
  return 0;
}
