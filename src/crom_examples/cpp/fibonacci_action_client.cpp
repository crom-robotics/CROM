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
// The action client of the ROS 2 tutorials, as a CROM component:
// `ros2 run crom_examples fibonacci_action_client_cpp 10`.
//
// Asks /fibonacci for the first numbers of the sequence (order 10 if none is given),
// prints the news while they are computed, and the result. With a second number, it asks
// the server to stop after that many news: `fibonacci_action_client_cpp 30 3`.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "crom/crom.hpp"
#include "example_interfaces/action/fibonacci.hpp"

namespace
{

std::string text(const std::vector<std::int32_t> & sequence)
{
  std::string out;
  for (const auto number : sequence) {
    out += (out.empty() ? "" : " ") + std::to_string(number);
  }
  return out;
}

}  // namespace

int main(int argc, char ** argv)
{
  using namespace std::chrono_literals;
  using example_interfaces::action::Fibonacci;
  Fibonacci::Goal goal;
  goal.order = argc > 1 ? std::atoi(argv[1]) : 10;
  const int stop_after = argc > 2 ? std::atoi(argv[2]) : 0;
  try {
    crom::Component component("fibonacci_action_client");
    auto fibonacci = component.action_client<Fibonacci>("/fibonacci");
    std::cout << "Sending goal: order " << goal.order << std::endl;
    crom::Outcome<Fibonacci> outcome{};
    if (stop_after == 0) {
      // One call: wait for the server, send the goal, hear the news, get the result.
      outcome = fibonacci.ask(
        goal, 60s, [](const Fibonacci::Feedback & news) {
          std::cout << "Feedback: " << text(news.sequence) << std::endl;
        });
    } else {
      // Or send it and look now and then, as the step of a component would.
      while (!fibonacci.server_ready()) {
        std::this_thread::sleep_for(20ms);
      }
      fibonacci.send(goal);
      int heard = 0;
      for (;; ) {
        std::this_thread::sleep_for(50ms);
        if (const auto news = fibonacci.feedback()) {
          std::cout << "Feedback: " << text(news->sequence) << std::endl;
          if (++heard == stop_after) {
            std::cout << "Asking the server to stop" << std::endl;
            fibonacci.stop();
          }
        }
        if (auto ended = fibonacci.result()) {
          outcome = std::move(*ended);
          break;
        }
      }
    }
    const char * how = outcome.status == crom::GoalStatus::Succeeded ? "Result" :
      outcome.status == crom::GoalStatus::Canceled ? "Canceled, with" : "Aborted, with";
    std::cout << how << ": " << text(outcome.result.sequence) << std::endl;
    return outcome.status == crom::GoalStatus::Aborted ? 1 : 0;
  } catch (const crom::Error & error) {
    std::cerr << "fibonacci_action_client: " << error.what() << std::endl;
    return 1;
  }
}
