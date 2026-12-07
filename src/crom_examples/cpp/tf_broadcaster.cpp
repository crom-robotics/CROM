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
// A component that tells where frames are: `ros2 run crom_examples tf_broadcaster_cpp`.
//
// A planet goes round the origin of `world`, once every twelve seconds or so, and a moon
// hangs half a metre from it. Twenty times per second the step tells where the planet
// is, on /tf; where the moon is with respect to the planet never changes, and is told
// once, on /tf_static. `tf_listener_cpp` asks where the moon is, and so can
// `ros2 run tf2_ros tf2_echo world moon`.

#include <cmath>
#include <iostream>

#include "crom/crom.hpp"

int main()
{
  try {
    crom::Component component("tf_broadcaster");
    auto tf = component.tf_broadcaster();
    tf.send_static("planet", "moon", crom::Transform::from_translation(0.5, 0.0, 0.0));
    component.info("Telling where the planet and its moon are");

    const auto start = crom_monotonic_ns();
    component.run(
      crom::Schedule::hz(20.0), crom::Inputs(), [&](crom::Cycle & cycle) {
        // Half a radian per second, two metres from the origin, looking where it goes.
        const double angle = 0.5 * static_cast<double>(crom_monotonic_ns() - start) / 1e9;
        const double quarter = 1.5707963267948966;
        tf.send(
          "world", "planet", cycle.now_ns(),
          crom::Transform::from_xy_yaw(2.0 * std::cos(angle), 2.0 * std::sin(angle), angle + quarter));
      });
  } catch (const crom::Error & e) {
    std::cerr << "tf_broadcaster: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
