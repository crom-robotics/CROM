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

// Publishes a workload at a fixed rate as a ROS 2 node and reports what it sent.
//
//   ros_bench_pub --workload image_vga --rate 30 --duration 10 --topic /bench

#include <cstdio>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"

#include "bench_common.hpp"

template<typename MessageT>
uint64_t publish_loop(
  rclcpp::Node::SharedPtr node, const std::string & topic, MessageT message, double rate_hz,
  double duration_s, uint64_t & missed)
{
  auto publisher = node->create_publisher<MessageT>(topic, rclcpp::QoS(10));
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / rate_hz));
  const auto start = std::chrono::steady_clock::now();
  const auto end = start + std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(duration_s));
  auto next = start + period;
  uint64_t sent = 0;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
    bench::stamp(message, sent);
    publisher->publish(message);
    sent++;
    // Same schedule as crom::Rate: absolute deadlines, realign after an overrun.
    const auto now = std::chrono::steady_clock::now();
    if (now < next) {
      std::this_thread::sleep_until(next);
      next += period;
    } else {
      missed += 1 + static_cast<uint64_t>((now - next) / period);
      next = now + period;
    }
  }
  return sent;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const bench::Args args(argc, argv);
    const auto workload = bench::parse_workload(args.text("workload", "blob:64"));
    const double rate_hz = args.number("rate", 10.0);
    const double duration_s = args.number("duration", 10.0);
    const auto topic = args.text("topic", "/bench");
    auto node = rclcpp::Node::make_shared(args.text("node", "ros_bench_pub"));

    const auto start = std::chrono::steady_clock::now();
    uint64_t missed = 0;
    const uint64_t sent = workload.is_cloud ?
      publish_loop(node, topic, bench::make_cloud(workload), rate_hz, duration_s, missed) :
      publish_loop(node, topic, bench::make_image(workload), rate_hz, duration_s, missed);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    double cpu = 0;
    uint64_t peak = 0;
    bench::process_usage(cpu, peak);
    std::printf(
      "{\"role\":\"pub\",\"impl\":\"ros\",\"workload\":\"%s\",\"rate\":%g,\"sent\":%llu,"
      "\"missed_cycles\":%llu,\"wall_s\":%.3f,\"cpu_s\":%.3f,\"peak_rss_kb\":%llu}\n",
      workload.name.c_str(), rate_hz, static_cast<unsigned long long>(sent),
      static_cast<unsigned long long>(missed), wall, cpu, static_cast<unsigned long long>(peak));
    std::fflush(stdout);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ros_bench_pub: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
