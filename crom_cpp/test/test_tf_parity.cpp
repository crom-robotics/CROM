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

// TF in C++ against what tf2 answers (crom/crates/crom/tests/fixtures/tf2_parity.txt).

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"
#include "crom/geometry_msgs/msg/point_stamped.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "crom/geometry_msgs/msg/quaternion_stamped.hpp"
#include "crom/geometry_msgs/msg/transform_stamped.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/vector3_stamped.hpp"
#include "crom/geometry_msgs/msg/wrench_stamped.hpp"

using namespace std::chrono_literals;
namespace gm = crom::geometry_msgs::msg;

namespace
{

constexpr std::int64_t MS = 1'000'000;

// The lines of the fixtures, as words.
std::vector<std::vector<std::string>> fixtures()
{
  std::ifstream in(CROM_TF2_FIXTURES);
  std::vector<std::vector<std::string>> lines;
  for (std::string line; std::getline(in, line); ) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream words(line);
    lines.emplace_back();
    for (std::string w; words >> w; ) {
      lines.back().push_back(w);
    }
  }
  return lines;
}

std::vector<double> numbers(const std::vector<std::string> & w, std::size_t from, std::size_t to)
{
  std::vector<double> out;
  for (std::size_t i = from; i < to; ++i) {
    out.push_back(std::stod(w[i]));
  }
  return out;
}

void near(const std::vector<double> & got, const std::vector<double> & want, const std::string & what)
{
  ASSERT_EQ(got.size(), want.size()) << what;
  for (std::size_t i = 0; i < got.size(); ++i) {
    EXPECT_NEAR(got[i], want[i], 1e-9 * std::max(std::abs(want[i]), 1.0)) << what << " [" << i << "]";
  }
}

// A rotation is the same as its opposite quaternion.
void near_rotation(std::vector<double> got, const std::vector<double> & want, const std::string & what)
{
  if (std::abs(got[3] - want[3]) > 1e-6) {
    for (auto & v : got) {v = -v;}
  }
  near(got, want, what);
}

crom::Transform transform(const std::vector<double> & v)
{
  crom::Transform t;
  t.translation = {v[0], v[1], v[2]};
  t.rotation = {v[3], v[4], v[5], v[6]};
  return t;
}

gm::Point point(double x, double y, double z) {gm::Point p; p.x = x; p.y = y; p.z = z; return p;}
gm::Vector3 vector(double x, double y, double z) {gm::Vector3 v; v.x = x; v.y = y; v.z = z; return v;}

gm::Pose pose(const std::vector<double> & v)
{
  gm::Pose p;
  p.position = point(v[0], v[1], v[2]);
  p.orientation.x = v[3]; p.orientation.y = v[4]; p.orientation.z = v[5]; p.orientation.w = v[6];
  return p;
}

std::vector<double> flat(const gm::Pose & p)
{
  return {p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z,
    p.orientation.w};
}

std::vector<double> xyz(const gm::Point & p) {return {p.x, p.y, p.z};}
std::vector<double> xyz(const gm::Vector3 & p) {return {p.x, p.y, p.z};}

class Domain
{
public:
  Domain()
  {
    static std::atomic<int> next{0};
    dir_ = "/dev/shm/crom-cpp-tfp-" + std::to_string(getpid()) + "-" + std::to_string(next++);
    std::filesystem::remove_all(dir_);
  }
  ~Domain() {std::filesystem::remove_all(dir_);}
  crom::Component component(const std::string & name) const {return crom::Component(name, "/", 6, dir_);}

private:
  std::string dir_;
};

// A buffer told what tf2 was told.
crom::Tf told(crom::Component & asker)
{
  auto tf = asker.tf();
  for (const auto & w : fixtures()) {
    if (w[0] != "set") {
      continue;
    }
    const std::int64_t stamp = std::stoll(w[3]);
    const auto t = transform(numbers(w, 4, 11));
    EXPECT_TRUE(stamp < 0 ? tf.set_static(w[1], w[2], t) : tf.set(w[1], w[2], crom::Time::from_nanoseconds(stamp), t));
  }
  return tf;
}

}  // namespace

TEST(TfParity, every_kind_of_message_moves_as_tf2_moves_it)
{
  int seen = 0;
  for (const auto & w : fixtures()) {
    if (w[0] == "set" || w[0].rfind("stamped_", 0) == 0 || w[0] == "velocity") {
      continue;
    }
    const auto t = transform(numbers(w, 1, 8));
    const auto v = numbers(w, 8, w.size());
    const std::string & kind = w[0];
    if (kind == "point") {
      near(xyz(t * point(v[0], v[1], v[2])), {v[3], v[4], v[5]}, kind);
      const auto p = t * std::array<double, 3>{v[0], v[1], v[2]};
      near({p[0], p[1], p[2]}, {v[3], v[4], v[5]}, "a point as numbers");
    } else if (kind == "vector") {
      near(xyz(t * vector(v[0], v[1], v[2])), {v[3], v[4], v[5]}, kind);
      const auto r = t.rotate({v[0], v[1], v[2]});
      near({r[0], r[1], r[2]}, {v[3], v[4], v[5]}, "rotate");
    } else if (kind == "quaternion") {
      gm::Quaternion q;
      q.x = v[0]; q.y = v[1]; q.z = v[2]; q.w = v[3];
      const auto got = t * q;
      near({got.x, got.y, got.z, got.w}, {v.begin() + 4, v.end()}, kind);
    } else if (kind == "pose") {
      const auto got = flat(t * pose(v));
      near({got.begin(), got.begin() + 3}, {v.begin() + 7, v.begin() + 10}, kind);
      near_rotation({got.begin() + 3, got.end()}, {v.begin() + 10, v.end()}, kind);
    } else if (kind == "transform" || kind == "compose") {
      const auto got = t * transform(v);
      near({got.translation.begin(), got.translation.end()}, {v.begin() + 7, v.begin() + 10}, kind);
      near_rotation({got.rotation.begin(), got.rotation.end()}, {v.begin() + 10, v.end()}, kind);
      gm::Transform m;
      m.translation = vector(v[0], v[1], v[2]);
      m.rotation.x = v[3]; m.rotation.y = v[4]; m.rotation.z = v[5]; m.rotation.w = v[6];
      near(xyz((t * m).translation), {v.begin() + 7, v.begin() + 10}, kind);
    } else if (kind == "inverse") {
      const auto got = t.inverse();
      near({got.translation.begin(), got.translation.end()}, {v.begin(), v.begin() + 3}, kind);
      near_rotation({got.rotation.begin(), got.rotation.end()}, {v.begin() + 3, v.end()}, kind);
    } else if (kind == "wrench") {
      gm::Wrench given;
      given.force = vector(v[0], v[1], v[2]);
      given.torque = vector(v[3], v[4], v[5]);
      const auto got = t * given;
      near(xyz(got.force), {v[6], v[7], v[8]}, kind);
      near(xyz(got.torque), {v[9], v[10], v[11]}, kind);
    } else {
      ASSERT_EQ(kind, "pose_cov");
      gm::PoseWithCovariance given;
      given.pose = pose(v);
      std::copy(v.begin() + 7, v.begin() + 43, given.covariance.begin());
      const auto got = t * given;
      const auto p = flat(got.pose);
      near({p.begin(), p.begin() + 3}, {v.begin() + 43, v.begin() + 46}, kind);
      near_rotation({p.begin() + 3, p.end()}, {v.begin() + 46, v.begin() + 50}, kind);
      near({got.covariance.begin(), got.covariance.end()}, {v.begin() + 50, v.end()}, "covariance");
    }
    ++seen;
  }
  EXPECT_EQ(seen, 15 * 9);
}

TEST(TfParity, stamped_messages_move_by_the_transform_at_their_header)
{
  Domain domain;
  auto asker = domain.component("asker");
  auto tf = told(asker);
  int seen = 0;
  for (const auto & w : fixtures()) {
    if (w[0].rfind("stamped_", 0) != 0) {
      continue;
    }
    const auto v = numbers(w, 4, w.size() - 1);
    const auto stamp = crom::Time::from_nanoseconds(std::stoll(w[3]));
    const std::int64_t out_stamp = std::stoll(w.back());
    if (w[0] == "stamped_point") {
      gm::PointStamped given;
      given.header.frame_id = w[2];
      given.header.stamp = stamp.to_msg<decltype(given.header.stamp)>();
      given.point = point(v[0], v[1], v[2]);
      const auto got = tf.transform(given, w[1]);
      ASSERT_TRUE(got) << tf.why();
      near(xyz(got->point), {v[3], v[4], v[5]}, w[0]);
      EXPECT_EQ(got->header.frame_id, w[1]);
      EXPECT_EQ(crom::Time::from_msg(got->header.stamp).nanoseconds(), out_stamp);
      EXPECT_EQ(given.header.frame_id, w[2]) << "the original is left alone";
    } else {
      gm::PoseStamped given;
      given.header.frame_id = w[2];
      given.header.stamp = stamp.to_msg<decltype(given.header.stamp)>();
      given.pose = pose(v);
      const auto got = tf.transform(given, w[1]);
      ASSERT_TRUE(got) << tf.why();
      const auto p = flat(got->pose);
      near({p.begin(), p.begin() + 3}, {v.begin() + 7, v.begin() + 10}, w[0]);
      near_rotation({p.begin() + 3, p.end()}, {v.begin() + 10, v.end()}, w[0]);
      EXPECT_EQ(crom::Time::from_msg(got->header.stamp).nanoseconds(), out_stamp);
    }
    ++seen;
  }
  EXPECT_EQ(seen, 12);
  // Every stamped type; what is not known is nothing, with why.
  const auto at = crom::Time::from_nanoseconds(1500 * MS).to_msg<decltype(gm::PointStamped{}.header.stamp)>();
  auto stamped = [&](auto m) {m.header.frame_id = "base"; m.header.stamp = at; return m;};
  EXPECT_EQ(tf.transform(stamped(gm::Vector3Stamped{}), "odom")->header.frame_id, "odom");
  EXPECT_EQ(tf.transform(stamped(gm::QuaternionStamped{}), "odom")->header.frame_id, "odom");
  EXPECT_EQ(tf.transform(stamped(gm::WrenchStamped{}), "odom")->header.frame_id, "odom");
  EXPECT_EQ(tf.transform(stamped(gm::PoseWithCovarianceStamped{}), "odom")->header.frame_id, "odom");
  auto child = stamped(gm::TransformStamped{});
  child.child_frame_id = "tool";
  child.transform.rotation.w = 1.0;
  const auto moved = tf.transform(child, "map");
  ASSERT_TRUE(moved) << tf.why();
  EXPECT_EQ(moved->child_frame_id, "tool");
  EXPECT_NEAR(moved->transform.translation.x, 0.55, 1e-9);
  gm::PointStamped lost;
  lost.header.frame_id = "nowhere";
  EXPECT_FALSE(tf.transform(lost, "map"));
  EXPECT_NE(tf.why().find("nowhere"), std::string::npos) << tf.why();
}

TEST(TfParity, velocities_are_those_of_tf2)
{
  Domain domain;
  auto asker = domain.component("asker");
  auto tf = told(asker);
  int seen = 0;
  for (const auto & w : fixtures()) {
    if (w[0] != "velocity") {
      continue;
    }
    const auto got = tf.lookup_velocity(
      w[1], w[2], crom::Time::from_nanoseconds(std::stoll(w[3])), std::chrono::nanoseconds(std::stoll(w[4])));
    ASSERT_TRUE(got) << tf.why();
    const auto want = numbers(w, 5, 11);
    for (int i = 0; i < 3; ++i) {
      EXPECT_NEAR(got->linear[i], want[i], 1e-7) << w[1] << " " << w[2];
      EXPECT_NEAR(got->angular[i], want[3 + i], 1e-7) << w[1] << " " << w[2];
    }
    const std::int64_t stamp = std::stoll(w[11]);
    EXPECT_TRUE(stamp < 0 || got->stamp.nanoseconds() == stamp);
    ++seen;
  }
  EXPECT_EQ(seen, 7);
  // Of a point of the frame, in another frame; zero is the latest; what cannot be told.
  const auto v = tf.lookup_velocity(
    "spinner", "odom", "map", {1.0, 0.0, 0.0}, "spinner", crom::Time::from_nanoseconds(1100 * MS), 100ms);
  ASSERT_TRUE(v) << tf.why();
  EXPECT_NEAR(v->angular[2], 0.8, 1e-7);
  EXPECT_NEAR(v->linear[1], 0.8 * std::cos(0.08), 1e-7);
  EXPECT_EQ(tf.lookup_velocity("base", "odom", crom::Time(), 100ms)->stamp.nanoseconds(), 1950 * MS);
  EXPECT_FALSE(tf.lookup_velocity("base", "nowhere", crom::Time::from_nanoseconds(1500 * MS), 100ms));
  EXPECT_NE(tf.why().find("nowhere"), std::string::npos) << tf.why();
  EXPECT_THROW(tf.lookup_velocity("base", "odom", crom::Time::from_nanoseconds(1500 * MS), 0ms), crom::Error);
}

// Two activities share the buffer of their component (8.25, case 16): what the fast one takes
// in, the slow one sees only when its next cycle begins.
TEST(TfParity, each_activity_sees_the_transforms_its_cycle_took)
{
  Domain domain;
  auto teller = domain.component("teller");
  auto planner = domain.component("planner");
  auto told = teller.tf_broadcaster();
  auto tf = planner.tf();
  const std::int64_t t0 = 1'000'000'000'000;
  told.send("odom", "base", crom::Time::from_nanoseconds(t0), crom::Transform());
  std::atomic<int> fast_steps{0};
  std::mutex told_lock;
  std::vector<std::tuple<std::int64_t, std::int64_t, int>> seen;
  auto latest = [&] {
      const auto found = tf.latest("odom", "base");
      return found ? found->stamp.nanoseconds() : 0;
    };
  planner.activity("fast", crom::every(1ms), [&](crom::Cycle & cycle) {
      ++fast_steps;
      std::lock_guard<std::mutex> lock(told_lock);
      told.send("odom", "base", crom::Time::from_nanoseconds(t0 + cycle.number() * MS), crom::Transform());
    });
  planner.activity("slow", crom::every(5ms), [&](crom::Cycle & cycle) {
      const auto before = latest();
      const int from = fast_steps;
      const auto give_up = std::chrono::steady_clock::now() + 5s;
      while (fast_steps < from + 3 && std::chrono::steady_clock::now() < give_up) {
        std::this_thread::sleep_for(1ms);
      }
      seen.emplace_back(before, latest(), fast_steps - from);
      if (cycle.number() >= 3) {
        cycle.stop();
      }
    });
  crom::run(planner);
  ASSERT_GE(seen.size(), 3u);
  for (std::size_t i = 0; i < seen.size(); ++i) {
    EXPECT_GE(std::get<2>(seen[i]), 3) << i;
    EXPECT_EQ(std::get<0>(seen[i]), std::get<1>(seen[i])) << "still during the step " << i;
    if (i > 0) {
      EXPECT_GT(std::get<0>(seen[i]), std::get<0>(seen[i - 1])) << i;
    }
  }
}

TEST(TfParity, only_what_tf2_moves_is_moved)
{
  // Compile-time: a Twist or a stamped message is not something `t * m` takes.
  static_assert(!crom::detail::moves_by_transform<gm::Twist>());
  static_assert(!crom::detail::moves_by_transform<gm::PointStamped>());
  static_assert(crom::detail::moves_by_transform<gm::Point>());
  static_assert(!crom::detail::moves_by_transform<int>());
}
