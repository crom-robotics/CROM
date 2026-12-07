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

// Reads a workload as a ROS 2 node and reports latency and loss.
//
//   ros_bench_sub --workload image_vga --topic /bench --warmup 1 --timeout 20
//
// Ends when no message has arrived for --idle seconds after the first one,
// or after --timeout seconds in any case.

#include <cstdio>
#include <memory>
#include <optional>

#include "rclcpp/rclcpp.hpp"

#include "bench_common.hpp"

struct Collected
{
  std::vector<int64_t> latencies;
  std::optional<uint64_t> first_seq;
  uint64_t last_seq = 0;
  uint64_t out_of_order = 0;
  uint64_t warmup_skipped = 0;
  std::optional<int64_t> first_stamp;
  std::optional<std::chrono::steady_clock::time_point> last_arrival;
};

template<typename MessageT>
void collect(
  rclcpp::Node::SharedPtr node, const std::string & topic, Collected & c, double warmup_s,
  double idle_s, double timeout_s)
{
  c.latencies.reserve(65536);
  const int64_t warmup_ns = static_cast<int64_t>(warmup_s * 1e9);
  auto subscription = node->create_subscription<MessageT>(
    topic, rclcpp::QoS(10),
    [&c, warmup_ns](typename MessageT::ConstSharedPtr message) {
      const int64_t now = bench::now_ns();
      c.last_arrival = std::chrono::steady_clock::now();
      const int64_t stamp = static_cast<int64_t>(message->header.stamp.sec) * 1000000000LL +
      message->header.stamp.nanosec;
      if (message->data.size() < 8) {return;}
      uint64_t seq = 0;
      std::memcpy(&seq, message->data.data(), sizeof(seq));
      if (!c.first_stamp) {c.first_stamp = stamp;}
      if (stamp < *c.first_stamp + warmup_ns) {
        c.warmup_skipped++;
        return;
      }
      if (!c.first_seq) {
        c.first_seq = seq;
      } else if (seq <= c.last_seq) {
        c.out_of_order++;
      }
      c.last_seq = std::max(c.last_seq, seq);
      c.latencies.push_back(now - stamp);
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto start = std::chrono::steady_clock::now();
  const auto idle = std::chrono::duration<double>(idle_s);
  while (rclcpp::ok()) {
    executor.spin_once(std::chrono::milliseconds(100));
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - start).count() >= timeout_s) {break;}
    if (c.last_arrival && now - *c.last_arrival >= idle) {break;}
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const bench::Args args(argc, argv);
    const auto workload = bench::parse_workload(args.text("workload", "blob:64"));
    const auto topic = args.text("topic", "/bench");
    const double warmup = args.number("warmup", 1.0);
    const double idle = args.number("idle", 2.0);
    const double timeout = args.number("timeout", 30.0);
    auto node = rclcpp::Node::make_shared(args.text("node", "ros_bench_sub"));

    const auto start = std::chrono::steady_clock::now();
    Collected c;
    if (workload.is_cloud) {
      collect<sensor_msgs::msg::PointCloud2>(node, topic, c, warmup, idle, timeout);
    } else {
      collect<sensor_msgs::msg::Image>(node, topic, c, warmup, idle, timeout);
    }
    const auto s = bench::summarize(c.latencies);
    const uint64_t expected = c.first_seq ? c.last_seq - *c.first_seq + 1 : 0;
    const uint64_t lost = expected > s.count ? expected - s.count : 0;
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    double cpu = 0;
    uint64_t peak = 0;
    bench::process_usage(cpu, peak);
    std::printf(
      "{\"role\":\"sub\",\"impl\":\"ros\",\"workload\":\"%s\",\"first_seq\":%llu,\"last_seq\":%llu,"
      "\"received\":%zu,\"expected\":%llu,"
      "\"lost\":%llu,\"out_of_order\":%llu,\"warmup_skipped\":%llu,\"min_us\":%.1f,\"mean_us\":%.1f,"
      "\"p50_us\":%.1f,\"p90_us\":%.1f,\"p99_us\":%.1f,\"p999_us\":%.1f,\"max_us\":%.1f,"
      "\"stddev_us\":%.1f,\"wall_s\":%.3f,\"cpu_s\":%.3f,\"peak_rss_kb\":%llu}\n",
      workload.name.c_str(), static_cast<unsigned long long>(c.first_seq.value_or(0)),
      static_cast<unsigned long long>(c.last_seq), s.count, static_cast<unsigned long long>(expected),
      static_cast<unsigned long long>(lost), static_cast<unsigned long long>(c.out_of_order),
      static_cast<unsigned long long>(c.warmup_skipped), s.min, s.mean, s.p50, s.p90, s.p99, s.p999,
      s.max, s.stddev, wall, cpu, static_cast<unsigned long long>(peak));
    std::fflush(stdout);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ros_bench_sub: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
