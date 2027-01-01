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

// The bridge in one process with nodes of rclcpp over DDS (rmw_fastrtps_cpp) on one side and
// components of CROM on the other.

#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "crom/std_msgs/msg/string.hpp"
#include "crom_dds_bridge/bridge.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using crom_dds_bridge::Direction;

namespace
{

// A private CROM domain directory, and a bridge with its executor.
class Fixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    static std::atomic<int> next{0};
    dir_ = "/dev/shm/crom-dds-bridge-test-" + std::to_string(getpid()) + "-" +
      std::to_string(next++);
    std::filesystem::remove_all(dir_);
    node_ = std::make_shared<rclcpp::Node>("crom_dds_bridge");
    dds_ = std::make_shared<rclcpp::Node>("dds_side");
    executor_.add_node(node_);
  }

  void TearDown() override
  {
    bridge_.reset();
    component_.reset();
    std::filesystem::remove_all(dir_);
  }

  crom::Component & component()
  {
    if (!component_) {
      component_ = std::make_unique<crom::Component>("dds_bridge", "/", 6, dir_);
    }
    return *component_;
  }

  crom_dds_bridge::Bridge & bridge(const std::vector<crom_dds_bridge::Route> & routes)
  {
    bridge_ = std::make_unique<crom_dds_bridge::Bridge>(node_, component(), routes);
    return *bridge_;
  }

  // Steps the bridge (and spins the DDS side of the test) until `done`, at most 10 s.
  bool until(const std::function<bool()> & done)
  {
    rclcpp::executors::SingleThreadedExecutor side;
    side.add_node(dds_);
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (std::chrono::steady_clock::now() < end) {
      bridge_->step(executor_);
      side.spin_some(0ns);
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  std::string dir_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr dds_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::unique_ptr<crom::Component> component_;
  std::unique_ptr<crom_dds_bridge::Bridge> bridge_;
};

std_msgs::msg::String ros_text(const std::string & data)
{
  std_msgs::msg::String message;
  message.data = data;
  return message;
}

}  // namespace

TEST_F(Fixture, what_dds_publishers_write_reaches_crom_as_it_is)
{
  auto publisher = dds_->create_publisher<std_msgs::msg::String>("/chatter", 10);
  auto & b = bridge({{"/chatter", Direction::ToCrom}});
  auto reader = component().connect_in<crom::std_msgs::msg::String>("/chatter");
  int n = 0;
  std::string last;
  ASSERT_TRUE(
    until([&] {
      publisher->publish(ros_text("hello " + std::to_string(++n)));
      const auto * got = reader.get();
      last = got ? got->data : last;
      return last.rfind("hello ", 0) == 0;
    }));
  const auto counts = b.counts();
  ASSERT_EQ(counts.size(), 1u);
  EXPECT_EQ(counts[0].type, "std_msgs/msg/String");
  EXPECT_GE(counts[0].messages, 1u);
  EXPECT_EQ(counts[0].writers, 1u);
}

TEST_F(Fixture, what_crom_writers_write_reaches_dds_subscribers)
{
  std::vector<std::string> heard;
  auto subscription = dds_->create_subscription<std_msgs::msg::String>(
    "/cmd", 10, [&](const std_msgs::msg::String & m) {heard.push_back(m.data);});
  auto & b = bridge({{"/cmd", Direction::ToDds}});
  auto writer = component().connect_out<crom::std_msgs::msg::String>("/cmd");
  int n = 0;
  ASSERT_TRUE(
    until([&] {
      crom::std_msgs::msg::String m;
      m.data = "go " + std::to_string(++n);
      writer.set(m);
      return !heard.empty();
    }));
  EXPECT_EQ(heard[0].rfind("go ", 0), 0u);
  EXPECT_EQ(b.counts()[0].type, "std_msgs/msg/String");
}

TEST_F(Fixture, each_dds_publisher_is_a_crom_writer_of_its_own_and_goes_with_it)
{
  auto first = dds_->create_publisher<std_msgs::msg::String>("/tf_like", 10);
  auto second = dds_->create_publisher<std_msgs::msg::String>("/tf_like", 10);
  auto & b = bridge({{"/tf_like", Direction::ToCrom}});
  auto reader = component().connect_in_generic("/tf_like", "std_msgs/msg/String");
  std::set<std::uint64_t> writers;
  ASSERT_TRUE(
    until([&] {
      first->publish(ros_text("a"));
      second->publish(ros_text("b"));
      reader.drain([&](const std::uint8_t *, std::size_t, const crom::SampleInfo & info) {
        writers.insert(info.writer);
                                                                                                                      });
      return writers.size() == 2;
    }));
  EXPECT_EQ(b.counts()[0].writers, 2u);
  // One publisher goes: its writer goes after the graph says so twice.
  second.reset();
  ASSERT_TRUE(until([&] {first->publish(ros_text("a")); return b.counts()[0].writers == 1;}));
}

// The writer of a publisher that stays is never made again (a new writer is a new source
// for every reader): seen over several looks at the graph, with every DDS RMW.
TEST_F(Fixture, a_publisher_that_stays_keeps_its_crom_writer)
{
  auto publisher = dds_->create_publisher<std_msgs::msg::String>("/steady", 10);
  bridge({{"/steady", Direction::ToCrom}});
  auto reader = component().connect_in_generic("/steady", "std_msgs/msg/String");
  std::set<std::uint64_t> writers;
  const auto end = std::chrono::steady_clock::now() + 4s;
  until([&] {
      publisher->publish(ros_text("a"));
      reader.drain([&](const std::uint8_t *, std::size_t, const crom::SampleInfo & info) {
        writers.insert(info.writer);
      });
      return std::chrono::steady_clock::now() > end;
    });
  EXPECT_EQ(writers.size(), 1u);
}

TEST_F(Fixture, transient_local_publishers_are_heard_by_those_who_come_later)
{
  rclcpp::QoS latched(rclcpp::KeepLast(1));
  latched.reliable().transient_local();
  auto publisher = dds_->create_publisher<std_msgs::msg::String>("/static", latched);
  publisher->publish(ros_text("once"));
  // The bridge comes after the only message there will be.
  bridge({{"/static", Direction::ToCrom}});
  auto reader = component().connect_in<crom::std_msgs::msg::String>("/static");
  std::string got;
  ASSERT_TRUE(
    until([&] {
      const auto * m = reader.get();
      got = m ? m->data : got;
      return got == "once";
    }));
}

TEST_F(Fixture, best_effort_publishers_are_heard)
{
  auto publisher = dds_->create_publisher<std_msgs::msg::String>("/scan_like",
    rclcpp::SensorDataQoS());
  bridge({{"/scan_like", Direction::ToCrom}});
  auto reader = component().connect_in<crom::std_msgs::msg::String>("/scan_like");
  ASSERT_TRUE(until([&] {publisher->publish(ros_text("x")); return reader.get() != nullptr;}));
}

TEST_F(Fixture, a_topic_nobody_has_waits_and_a_topic_goes_one_way)
{
  auto & b = bridge({{"/nobody", Direction::ToCrom}, {"/nobody_either", Direction::ToDds}});
  for (int i = 0; i < 5; ++i) {
    b.step(executor_);
  }
  for (const auto & c : b.counts()) {
    EXPECT_TRUE(c.type.empty()) << c.topic;
    EXPECT_EQ(c.messages, 0u);
  }
  EXPECT_THROW(bridge({{"/a", Direction::ToCrom}, {"/a", Direction::ToDds}}), crom::Error);
  EXPECT_THROW(bridge({}), crom::Error);
  // Relative names are resolved as ROS 2 does: "a" is "/a".
  EXPECT_THROW(bridge({{"a", Direction::ToCrom}, {"/a", Direction::ToCrom}}), crom::Error);
}

int main(int argc, char ** argv)
{
  // A DDS domain of its own, on this machine only.
  setenv("ROS_DOMAIN_ID", std::to_string(20 + getpid() % 70).c_str(), 1);
  setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  if (!crom_dds_bridge::speaks_dds()) {
    std::cerr << "these tests need a DDS RMW, not " << rmw_get_implementation_identifier() <<
      std::endl;
    return 1;
  }
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
