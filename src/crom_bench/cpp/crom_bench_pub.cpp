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

// Publishes a workload at a fixed rate as a CROM component in C++ and reports what it sent.
//
// crom_bench_pub_cpp --workload image_vga --rate 30 --duration 10 --topic /bench --readers 3

#include <chrono>
#include <cstdio>
#include <exception>

#include "crom/crom.hpp"

#include "bench.hpp"

template<typename Message>
std::uint64_t publish(
  crom::Component & component, const std::string & topic, const crom::Options & options, Message message,
  double duration_s, crom::Rate & rate)
{
  auto out = component.connect_out<Message>(topic, options);
  const auto start = std::chrono::steady_clock::now();
  std::uint64_t sent = 0;
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < duration_s) {
    bench::stamp(message, sent);
    out.set(message);
    ++sent;
    rate.sleep();
  }
  return sent;
}

int main(int argc, char ** argv)
{
  try {
    const bench::Args args(argc, argv);
    const bench::Workload workload = bench::Workload::parse(args.text("workload", "blob:64"));
    const double rate_hz = args.number("rate", 10.0);
    const double duration = args.number("duration", 10.0);
    const std::string topic = args.text("topic", "/bench");

    crom::Component component(args.text("node", "crom_bench_pub"));
    crom::Options options;
    options.capacity = workload.capacity();
    options.max_readers = static_cast<std::uint32_t>(args.number("readers", 4.0));
    const auto start = std::chrono::steady_clock::now();
    crom::Rate rate(rate_hz);
    const std::uint64_t sent = workload.cloud ?
      publish(component, topic, options, workload.cloud_message(), duration, rate) :
      publish(component, topic, options, workload.image(), duration, rate);
    double cpu = 0;
    unsigned long long peak = 0;
    bench::process_usage(cpu, peak);
    std::printf(
      "{\"role\":\"pub\",\"impl\":\"crom_cpp\",\"workload\":\"%s\",\"rate\":%g,\"sent\":%llu,"
      "\"missed_cycles\":%llu,\"wall_s\":%.3f,\"cpu_s\":%.3f,\"peak_rss_kb\":%llu}\n",
      workload.name.c_str(), rate_hz, static_cast<unsigned long long>(sent),
      static_cast<unsigned long long>(rate.missed()),
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), cpu, peak);
    return 0;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "crom_bench_pub_cpp: %s\n", error.what());
    return 1;
  }
}
