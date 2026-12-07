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
// The ROS 2 demo client, as a CROM component: `ros2 run crom_examples add_two_ints_client_cpp 2 3`.
//
// Asks /add_two_ints for the sum of two numbers (2 and 3 if none are given) and prints
// the answer.

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "crom/crom.hpp"
#include "example_interfaces/AddTwoInts.hpp"

int main(int argc, char ** argv)
{
  using namespace std::chrono_literals;
  using example_interfaces::AddTwoInts;
  AddTwoInts::Request request;
  request.a = argc > 1 ? std::atoll(argv[1]) : 2;
  request.b = argc > 2 ? std::atoll(argv[2]) : 3;
  try {
    crom::Component component("add_two_ints_client");
    auto service = component.client<AddTwoInts>("/add_two_ints");
    // A request made while nobody serves is asked to nobody: wait for the server first.
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!service.server_ready()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        std::cerr << "add_two_ints_client: no server of /add_two_ints after 10 s" << std::endl;
        return 1;
      }
      std::this_thread::sleep_for(20ms);
    }
    const auto response = service.call_wait(request, 5s);
    if (!response) {
      std::cerr << "add_two_ints_client: no answer after 5 s" << std::endl;
      return 1;
    }
    std::cout << "Result of add_two_ints: " << response->sum << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "add_two_ints_client: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
