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

// Reads a workload as a CROM component in C++ and reports latency and loss.
//
// crom_bench_sub_cpp --workload image_vga --topic /bench --warmup 1 --timeout 20
//
// Ends when no message has arrived for --idle seconds after the first one, or after
// --timeout seconds in any case.

#include <chrono>
#include <cstdio>
#include <exception>
#include <optional>

#include "crom/crom.hpp"

#include "bench.hpp"

struct Collected
{
  std::vector<std::int64_t> latencies;
  std::optional<std::uint64_t> first_seq;
  std::uint64_t last_seq{0};
  std::uint64_t out_of_order{0};
  std::uint64_t warmup_skipped{0};
};

template<typename Message>
Collected collect(crom::In<Message> input, double warmup_s, double idle_s, double timeout_s)
{
  using clock = std::chrono::steady_clock;
  const auto seconds = [](clock::time_point since) {
      return std::chrono::duration<double>(clock::now() - since).count();
    };
  Collected c;
  c.latencies.reserve(65536);
  const auto start = clock::now();
  std::optional<std::int64_t> first_stamp;
  std::optional<clock::time_point> last_arrival;
  const std::int64_t warmup_ns = static_cast<std::int64_t>(warmup_s * 1e9);
  while (seconds(start) < timeout_s) {
    if (!input.wait(std::chrono::milliseconds(100))) {
      if (last_arrival && seconds(*last_arrival) >= idle_s) {
        break;
      }
      continue;
    }
    const Message * message = input.get();
    if (message == nullptr) {
      continue;
    }
    const std::int64_t now = bench::now_ns();
    last_arrival = clock::now();
    if (message->data.size() < 8) {
      throw std::runtime_error("message too short to carry a sequence number");
    }
    std::uint64_t seq = 0;
    std::memcpy(&seq, message->data.data(), 8);
    const std::int64_t stamp =
      static_cast<std::int64_t>(message->header.stamp.sec) * 1000000000 + message->header.stamp.nanosec;
    if (!first_stamp) {
      first_stamp = stamp;
    }
    if (stamp < *first_stamp + warmup_ns) {
      ++c.warmup_skipped;
      continue;
    }
    if (!c.first_seq) {
      c.first_seq = seq;
    } else if (seq <= c.last_seq) {
      ++c.out_of_order;
    }
    c.last_seq = std::max(c.last_seq, seq);
    c.latencies.push_back(now - stamp);
  }
  return c;
}

int main(int argc, char ** argv)
{
  try {
    const bench::Args args(argc, argv);
    const bench::Workload workload = bench::Workload::parse(args.text("workload", "blob:64"));
    const std::string topic = args.text("topic", "/bench");
    const double warmup = args.number("warmup", 1.0);
    const double idle = args.number("idle", 2.0);
    const double timeout = args.number("timeout", 30.0);
    // The C++ API decodes into an owned message: there is no in-place reading yet.
    const std::string read = args.text("read", "copy");
    if (read != "copy") {
      throw std::runtime_error("--read: only 'copy' is available in C++");
    }

    crom::Component component(args.text("node", "crom_bench_sub"));
    const crom::Options options = crom::Options::with_capacity(workload.capacity());
    const auto started = std::chrono::steady_clock::now();
    Collected c = workload.cloud ?
      collect(component.connect_in<crom::sensor_msgs::msg::PointCloud2>(topic, options), warmup, idle, timeout) :
      collect(component.connect_in<crom::sensor_msgs::msg::Image>(topic, options), warmup, idle, timeout);
    const bench::Summary s = bench::summarize(c.latencies);
    const std::uint64_t expected = c.first_seq ? c.last_seq - *c.first_seq + 1 : 0;
    double cpu = 0;
    unsigned long long peak = 0;
    bench::process_usage(cpu, peak);
    std::printf(
      "{\"role\":\"sub\",\"impl\":\"crom_cpp\",\"read\":\"copy\",\"workload\":\"%s\",\"first_seq\":%llu,"
      "\"last_seq\":%llu,\"received\":%zu,\"expected\":%llu,\"lost\":%llu,\"out_of_order\":%llu,"
      "\"warmup_skipped\":%llu,\"min_us\":%.1f,\"mean_us\":%.1f,\"p50_us\":%.1f,\"p90_us\":%.1f,"
      "\"p99_us\":%.1f,\"p999_us\":%.1f,\"max_us\":%.1f,\"stddev_us\":%.1f,\"wall_s\":%.3f,"
      "\"cpu_s\":%.3f,\"peak_rss_kb\":%llu}\n",
      workload.name.c_str(), static_cast<unsigned long long>(c.first_seq.value_or(0)),
      static_cast<unsigned long long>(c.last_seq), s.count, static_cast<unsigned long long>(expected),
      static_cast<unsigned long long>(expected > s.count ? expected - s.count : 0),
      static_cast<unsigned long long>(c.out_of_order), static_cast<unsigned long long>(c.warmup_skipped),
      s.min, s.mean, s.p50, s.p90, s.p99, s.p999, s.max, s.stddev,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(), cpu, peak);
    return 0;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "crom_bench_sub_cpp: %s\n", error.what());
    return 1;
  }
}
