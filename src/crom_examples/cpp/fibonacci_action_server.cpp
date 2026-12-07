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
// The action of the ROS 2 tutorials, served by a CROM component:
// `ros2 run crom_examples fibonacci_action_server_cpp`.
//
// Serves example_interfaces/action/Fibonacci on /fibonacci: asked for an order, it
// computes that many numbers of the sequence, one per cycle, and tells each as news.
// There is no callback and no thread: five times per second the step asks for the goal
// to work on, moves it one number forward, and says how it is going or how it ended.

#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "crom/crom.hpp"
#include "example_interfaces/action/fibonacci.hpp"

int main()
{
  using example_interfaces::action::Fibonacci;
  try {
    crom::Component component("fibonacci_action_server");
    auto fibonacci = component.serve_action<Fibonacci>("/fibonacci");
    // The orders whose numbers fit in the message: the others never reach the step.
    fibonacci.accept_if([](const Fibonacci::Goal & goal) {return goal.order >= 0 && goal.order <= 45;});
    component.info("Ready to compute Fibonacci sequences");
    std::vector<std::int32_t> sequence;

    component.run(
      crom::Schedule::hz(5.0), crom::Inputs(), [&](crom::Cycle &) {
        const auto * goal = fibonacci.goal();
        if (goal == nullptr) {
          return;
        }
        if (fibonacci.started()) {
          component.info("Working on a goal: order " + std::to_string(goal->order));
          sequence = {0, 1};
        }
        Fibonacci::Result so_far;
        so_far.sequence = sequence;
        if (fibonacci.stop_requested()) {
          component.info("Stopped after " + std::to_string(sequence.size()) + " numbers");
          fibonacci.canceled(so_far);
        } else if (sequence.size() >= static_cast<std::size_t>(goal->order) + 2) {
          component.info("Goal reached");
          fibonacci.succeed(so_far);
        } else {
          sequence.push_back(sequence[sequence.size() - 1] + sequence[sequence.size() - 2]);
          Fibonacci::Feedback news;
          news.sequence = sequence;
          fibonacci.feedback(news);
        }
      });
  } catch (const crom::Error & error) {
    std::cerr << "fibonacci_action_server: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
