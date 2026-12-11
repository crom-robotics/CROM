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

#ifndef BENCH_HPP_
#define BENCH_HPP_

// Shared pieces of the C++ benchmark programs: the same workloads, options and report
// as the Rust ones (src/lib.rs), so that every pair of languages can be measured.
//
// Every message carries its sequence number in the first 8 bytes of `data` and the
// wall-clock time of publication in `header.stamp`.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "crom/sensor_msgs/msg/image.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

namespace bench
{

struct Workload
{
  std::string name;
  bool cloud{false};
  std::uint32_t height{1};
  std::uint32_t width{0};
  std::uint32_t step{1};

  static Workload parse(const std::string & name)
  {
    const auto make = [&](bool cloud, std::uint32_t h, std::uint32_t w, std::uint32_t s) {
        return Workload{name, cloud, h, w, s};
      };
    if (name == "image_vga") {return make(false, 480, 640, 3);}
    if (name == "image_1080p") {return make(false, 1080, 1920, 3);}
    if (name == "cloud_lidar16") {return make(true, 1, 30000, 16);}
    if (name == "cloud_lidar64") {return make(true, 1, 131072, 32);}
    if (name == "cloud_rgbd") {return make(true, 480, 640, 32);}
    if (name.rfind("blob:", 0) == 0) {
      char * end = nullptr;
      const unsigned long long bytes = std::strtoull(name.c_str() + 5, &end, 10);
      if (end != name.c_str() + 5 && *end == '\0' && bytes >= 8 && bytes <= 0xffffffffull) {
        return make(false, 1, static_cast<std::uint32_t>(bytes), 1);
      }
    }
    throw std::runtime_error("unknown workload '" + name + "'");
  }

  std::size_t data_len() const {return static_cast<std::size_t>(height) * width * step;}
  std::size_t capacity() const {return data_len() + 1024;}

  static std::vector<std::uint8_t> pattern(std::size_t size)
  {
    std::vector<std::uint8_t> data(size);
    for (std::size_t i = 0; i < size; ++i) {
      data[i] = static_cast<std::uint8_t>(i % 251);
    }
    return data;
  }

  crom::sensor_msgs::msg::Image image() const
  {
    crom::sensor_msgs::msg::Image m;
    m.header.frame_id = "camera_optical_frame";
    m.height = height;
    m.width = width;
    m.encoding = step == 3 ? "rgb8" : "mono8";
    m.step = width * step;
    m.data = pattern(data_len());
    return m;
  }

  crom::sensor_msgs::msg::PointCloud2 cloud_message() const
  {
    crom::sensor_msgs::msg::PointCloud2 m;
    m.header.frame_id = "sensor_frame";
    m.height = height;
    m.width = width;
    const auto field = [](const char * name, std::uint32_t offset, std::uint8_t datatype) {
        crom::sensor_msgs::msg::PointField f;
        f.name = name;
        f.offset = offset;
        f.datatype = datatype;
        f.count = 1;
        return f;
      };
    m.fields = {
      field("x", 0, crom::sensor_msgs::msg::PointField::FLOAT32), field("y", 4, crom::sensor_msgs::msg::PointField::FLOAT32),
      field("z", 8, crom::sensor_msgs::msg::PointField::FLOAT32)};
    m.fields.push_back(
      step >= 32 ? field("rgb", 16, crom::sensor_msgs::msg::PointField::UINT32) :
      field("intensity", 12, crom::sensor_msgs::msg::PointField::FLOAT32));
    m.point_step = step;
    m.row_step = width * step;
    m.data = pattern(data_len());
    m.is_dense = true;
    return m;
  }
};

inline std::int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

template<typename Message>
void stamp(Message & message, std::uint64_t seq)
{
  std::memcpy(message.data.data(), &seq, 8);
  const std::int64_t now = now_ns();
  message.header.stamp.sec = static_cast<std::int32_t>(now / 1000000000);
  message.header.stamp.nanosec = static_cast<std::uint32_t>(now % 1000000000);
}

// `--key value` command line arguments.
class Args
{
public:
  Args(int argc, char ** argv)
  {
    for (int i = 1; i < argc; i += 2) {
      const std::string key = argv[i];
      if (key.rfind("--", 0) != 0) {
        throw std::runtime_error("expected --option, got '" + key + "'");
      }
      if (i + 1 >= argc) {
        throw std::runtime_error(key + " needs a value");
      }
      if (!values_.emplace(key.substr(2), argv[i + 1]).second) {
        throw std::runtime_error(key + " given twice");
      }
    }
  }

  std::string text(const std::string & name, const std::string & fallback) const
  {
    const auto found = values_.find(name);
    return found == values_.end() ? fallback : found->second;
  }

  double number(const std::string & name, double fallback) const
  {
    const auto found = values_.find(name);
    if (found == values_.end()) {
      return fallback;
    }
    char * end = nullptr;
    const double value = std::strtod(found->second.c_str(), &end);
    if (end == found->second.c_str() || *end != '\0' || !std::isfinite(value) || value < 0.0) {
      throw std::runtime_error("--" + name + ": bad number '" + found->second + "'");
    }
    return value;
  }

private:
  std::map<std::string, std::string> values_;
};

// Latency statistics in microseconds; percentiles by the nearest-rank method.
struct Summary
{
  std::size_t count{0};
  double min{0}, mean{0}, p50{0}, p90{0}, p99{0}, p999{0}, max{0}, stddev{0};
};

inline Summary summarize(std::vector<std::int64_t> & latencies_ns)
{
  Summary s;
  if (latencies_ns.empty()) {
    return s;
  }
  std::sort(latencies_ns.begin(), latencies_ns.end());
  const std::size_t n = latencies_ns.size();
  const auto us = [](std::int64_t ns) {return static_cast<double>(ns) / 1000.0;};
  const auto rank = [&](double p) {
      const std::size_t r = static_cast<std::size_t>(std::ceil(p * static_cast<double>(n)));
      return us(latencies_ns[std::min(std::max<std::size_t>(r, 1), n) - 1]);
    };
  double sum = 0;
  for (const auto v : latencies_ns) {
    sum += us(v);
  }
  s.mean = sum / static_cast<double>(n);
  double var = 0;
  for (const auto v : latencies_ns) {
    var += (us(v) - s.mean) * (us(v) - s.mean);
  }
  s.count = n;
  s.min = us(latencies_ns.front());
  s.p50 = rank(0.50); s.p90 = rank(0.90); s.p99 = rank(0.99); s.p999 = rank(0.999);
  s.max = us(latencies_ns.back());
  s.stddev = std::sqrt(var / static_cast<double>(n));
  return s;
}

// CPU seconds (user + system) and peak resident memory in KiB of this process, from /proc.
inline void process_usage(double & cpu_s, unsigned long long & peak_kb)
{
  cpu_s = 0;
  peak_kb = 0;
  std::ifstream stat("/proc/self/stat");
  std::string line;
  std::getline(stat, line);
  const std::size_t close = line.rfind(')');
  if (close != std::string::npos) {
    std::istringstream fields(line.substr(close + 1));
    std::string field;
    for (int i = 0; fields >> field; ++i) {
      // utime and stime are fields 14 and 15 of the file: 11 and 12 after the name.
      if (i == 11 || i == 12) {
        cpu_s += std::strtod(field.c_str(), nullptr) / 100.0;
      }
    }
  }
  std::ifstream status("/proc/self/status");
  while (std::getline(status, line)) {
    if (line.rfind("VmHWM:", 0) == 0) {
      peak_kb = std::strtoull(line.c_str() + 6, nullptr, 10);
    }
  }
}

}  // namespace bench

#endif  // BENCH_HPP_
