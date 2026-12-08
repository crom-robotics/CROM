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

// Shared pieces of the ROS 2 benchmark programs. Mirrors crates/crom-bench/src/lib.rs:
// same workloads, same message contents, same report.

#ifndef BENCH_COMMON_HPP_
#define BENCH_COMMON_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace bench
{

struct Workload
{
  std::string name;
  bool is_cloud;
  uint32_t height;
  uint32_t width;
  uint32_t step;

  size_t data_len() const {return static_cast<size_t>(height) * width * step;}
};

inline Workload parse_workload(const std::string & name)
{
  if (name == "image_vga") {return {name, false, 480, 640, 3};}
  if (name == "image_1080p") {return {name, false, 1080, 1920, 3};}
  if (name == "cloud_lidar16") {return {name, true, 1, 30000, 16};}
  if (name == "cloud_lidar64") {return {name, true, 1, 131072, 32};}
  if (name == "cloud_rgbd") {return {name, true, 480, 640, 32};}
  if (name.rfind("blob:", 0) == 0) {
    const auto bytes = std::stoul(name.substr(5));
    if (bytes >= 8) {return {name, false, 1, static_cast<uint32_t>(bytes), 1};}
  }
  throw std::runtime_error("unknown workload '" + name + "'");
}

inline std::vector<uint8_t> pattern(size_t len)
{
  std::vector<uint8_t> data(len);
  for (size_t i = 0; i < len; i++) {data[i] = static_cast<uint8_t>(i % 251);}
  return data;
}

inline sensor_msgs::msg::Image make_image(const Workload & w)
{
  sensor_msgs::msg::Image m;
  m.header.frame_id = "camera_optical_frame";
  m.height = w.height;
  m.width = w.width;
  m.encoding = w.step == 3 ? "rgb8" : "mono8";
  m.is_bigendian = 0;
  m.step = w.width * w.step;
  m.data = pattern(w.data_len());
  return m;
}

inline sensor_msgs::msg::PointCloud2 make_cloud(const Workload & w)
{
  sensor_msgs::msg::PointCloud2 m;
  m.header.frame_id = "sensor_frame";
  m.height = w.height;
  m.width = w.width;
  const auto field = [](const char * name, uint32_t offset, uint8_t datatype) {
      sensor_msgs::msg::PointField f;
      f.name = name;
      f.offset = offset;
      f.datatype = datatype;
      f.count = 1;
      return f;
    };
  m.fields = {field("x", 0, 7), field("y", 4, 7), field("z", 8, 7)};
  m.fields.push_back(w.step >= 32 ? field("rgb", 16, 6) : field("intensity", 12, 7));
  m.is_bigendian = false;
  m.point_step = w.step;
  m.row_step = w.width * w.step;
  m.data = pattern(w.data_len());
  m.is_dense = true;
  return m;
}

// Wall-clock nanoseconds since the Unix epoch.
inline int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

template<typename MessageT>
void stamp(MessageT & m, uint64_t seq)
{
  std::memcpy(m.data.data(), &seq, sizeof(seq));
  const int64_t now = now_ns();
  m.header.stamp.sec = static_cast<int32_t>(now / 1000000000LL);
  m.header.stamp.nanosec = static_cast<uint32_t>(now % 1000000000LL);
}

// "--key value" arguments.
class Args
{
public:
  Args(int argc, char ** argv)
  {
    for (int i = 1; i + 1 < argc; i += 2) {
      std::string key = argv[i];
      if (key.rfind("--", 0) != 0) {throw std::runtime_error("expected --option, got '" + key + "'");}
      values_[key.substr(2)] = argv[i + 1];
    }
  }

  std::string text(const std::string & name, const std::string & fallback) const
  {
    const auto it = values_.find(name);
    return it == values_.end() ? fallback : it->second;
  }

  double number(const std::string & name, double fallback) const
  {
    const auto it = values_.find(name);
    return it == values_.end() ? fallback : std::stod(it->second);
  }

private:
  std::map<std::string, std::string> values_;
};

struct Summary
{
  size_t count = 0;
  double min = 0, mean = 0, p50 = 0, p90 = 0, p99 = 0, p999 = 0, max = 0, stddev = 0;
};

// Latencies in nanoseconds; results in microseconds. Nearest-rank percentiles.
inline Summary summarize(std::vector<int64_t> & v)
{
  Summary s;
  if (v.empty()) {return s;}
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  const auto us = [](int64_t ns) {return static_cast<double>(ns) / 1000.0;};
  const auto rank = [&](double p) {
      const size_t r = std::min(n, std::max<size_t>(1, static_cast<size_t>(std::ceil(p * n))));
      return us(v[r - 1]);
    };
  double sum = 0;
  for (const auto x : v) {sum += us(x);}
  s.count = n;
  s.mean = sum / n;
  double var = 0;
  for (const auto x : v) {var += (us(x) - s.mean) * (us(x) - s.mean);}
  s.min = us(v.front());
  s.p50 = rank(0.50);
  s.p90 = rank(0.90);
  s.p99 = rank(0.99);
  s.p999 = rank(0.999);
  s.max = us(v.back());
  s.stddev = std::sqrt(var / n);
  return s;
}

// CPU seconds (user + system) and peak resident memory in KiB of this process, from /proc.
inline void process_usage(double & cpu_s, uint64_t & peak_kb)
{
  cpu_s = 0;
  peak_kb = 0;
  std::ifstream stat("/proc/self/stat");
  std::string line;
  std::getline(stat, line);
  const auto close = line.rfind(')');
  if (close != std::string::npos) {
    std::istringstream rest(line.substr(close + 1));
    std::string field;
    double utime = 0, stime = 0;
    for (int i = 0; i < 13 && (rest >> field); i++) {
      if (i == 11) {utime = std::stod(field);}
      if (i == 12) {stime = std::stod(field);}
    }
    cpu_s = (utime + stime) / 100.0;
  }
  std::ifstream status("/proc/self/status");
  while (std::getline(status, line)) {
    if (line.rfind("VmHWM:", 0) == 0) {
      peak_kb = std::stoull(line.substr(6));
      break;
    }
  }
}

}  // namespace bench

#endif  // BENCH_COMMON_HPP_
