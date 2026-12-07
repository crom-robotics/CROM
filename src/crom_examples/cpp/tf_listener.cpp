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
// A component that asks where a frame is: `ros2 run crom_examples tf_listener_cpp`.
//
// Twice per second it says where `moon` is in `world` right now (two other frames can be
// given: `tf_listener_cpp map base_link`). "Right now" is always a little ahead of the
// last transform that was told: the answer is then where the frame would be by going on
// at the speed it had, and it is said so. A lookup never waits: when the transform is
// not there, the step says why and asks again in its next cycle.

#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  std::vector<std::string> frames;
  for (int i = 1; i < argc; ++i) {
    if (argv[i][0] != '-') {
      frames.emplace_back(argv[i]);
    }
  }
  const std::string target = frames.size() > 0 ? frames[0] : "world";
  const std::string source = frames.size() > 1 ? frames[1] : "moon";
  try {
    crom::Component component("tf_listener");
    auto tf = component.tf();
    component.run(
      crom::Schedule::hz(2.0), crom::Inputs(), [&](crom::Cycle & cycle) {
        if (const auto found = tf.at(target, source, cycle.now_ns())) {
          const auto & at = found->transform.translation;
          char text[160];
          std::snprintf(
            text, sizeof(text), "(%.2f, %.2f, %.2f) in %s, turned %.2f rad", at[0], at[1], at[2],
            target.c_str(), found->transform.yaw());
          std::cout << "Cycle " << cycle.number() << ": " << source << " is at " << text <<
          (found->extrapolated ? " (a little ahead of what was told)" : "") << std::endl;
        } else {
          std::cout << "Cycle " << cycle.number() << ": not known yet: " << tf.why() << std::endl;
        }
      });
  } catch (const crom::Error & e) {
    std::cerr << "tf_listener: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
