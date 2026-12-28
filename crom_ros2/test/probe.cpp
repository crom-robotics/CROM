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

// What test_rclcpp starts: one scenario of crom_ros2 per run, said on stdout as key=value.
//
//   crom_ros2_probe order        activities, a node, an executor; until SIGINT
//   crom_ros2_probe lifecycle    the same, while the process is deactivated from outside
//   crom_ros2_probe remap ...    the node's name after --ros-args
//   crom_ros2_probe latency event|poll
//   crom_ros2_probe spin_at
//   crom_ros2_probe by_reference  a node of the program's own class, on the stack (the Book)

#include <sys/resource.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "crom_ros2/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"

using namespace std::chrono_literals;

namespace
{
std::int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void say(const std::string & line)
{
  std::cout << line + "\n" << std::flush;
}

double cpu_ms()
{
  rusage use{};
  getrusage(RUSAGE_SELF, &use);
  return (use.ru_utime.tv_sec + use.ru_stime.tv_sec) * 1e3 + (use.ru_utime.tv_usec + use.ru_stime.tv_usec) / 1e3;
}

// A node with a timer that counts its callbacks and the last time one ran.
struct Ticking
{
  std::shared_ptr<rclcpp::Node> node;
  rclcpp::TimerBase::SharedPtr timer;
  std::atomic<std::uint64_t> calls{0};
  std::atomic<std::uint64_t> in_step{0};
  std::atomic<std::int64_t> last_ns{0};

  Ticking(const std::string & name, std::chrono::milliseconds period)
  : node(std::make_shared<rclcpp::Node>(name))
  {
    timer = node->create_wall_timer(
      period, [this] {
        ++calls;
        in_step += crom_in_step() ? 1 : 0;
        last_ns = steady_ns();
      });
  }
};

// An executor that keeps when its spin last returned: when it stopped.
struct Stamped : rclcpp::executors::SingleThreadedExecutor
{
  std::atomic<std::int64_t> stopped_ns{0};
  void spin() override
  {
    rclcpp::executors::SingleThreadedExecutor::spin();
    stopped_ns = steady_ns();
  }
};

// Activities, a loose node and an executor of the program, until SIGINT.
int order()
{
  Ticking loose("loose", 5ms);
  Ticking owned("owned", 10ms);
  Stamped executor;
  executor.add_node(owned.node);
  std::atomic<std::uint64_t> steps{0};
  std::atomic<std::int64_t> last_step{0};
  std::atomic<bool> told{false};
  crom::Activity work(
    "work", crom::hz(50.0), [&] {
      ++steps;
      last_step = steady_ns();
      if (!told && loose.calls > 5 && owned.calls > 5) {
        told = true;
        say("ready");
      }
    });
  const auto reports = crom::rclcpp::run(work, loose.node, executor);
  const std::uint64_t loose_end = loose.calls, owned_end = owned.calls;
  std::this_thread::sleep_for(300ms);
  say("steps=" + std::to_string(reports.activities.at(0).steps));
  say("loose=" + std::to_string(loose_end) + " owned=" + std::to_string(owned_end));
  say("after=" + std::to_string((loose.calls - loose_end) + (owned.calls - owned_end)));
  say("in_step=" + std::to_string(loose.in_step + owned.in_step));
  // The executors stop after the activities: the spin returned after the last step.
  say(std::string("ros_after_crom=") + (executor.stopped_ns.load() >= last_step.load() ? "1" : "0"));
  say(std::string("ros_ok=") + (rclcpp::ok() ? "1" : "0"));
  const auto why = crom::why();
  say(std::string("why=") + (why && why->kind == crom::Why::Kind::Signal ? "signal" : "other"));
  return 0;
}

// Deactivated from outside: CROM's activities stop, ROS 2's callbacks do not.
int lifecycle()
{
  Ticking loose("loose", 5ms);
  std::atomic<std::uint64_t> steps{0};
  std::atomic<std::int64_t> deactivated{0};
  std::atomic<std::uint64_t> steps_after{0};
  std::atomic<bool> told{false};
  crom::set_on_transition(
    [&](crom::Transition t) {
      if (t == crom::Transition::Deactivate) {
        deactivated = steady_ns();
        say("deactivated");
      }
      return true;
    });
  crom::Activity work(
    "work", crom::hz(50.0), [&] {
      ++steps;
      if (deactivated.load() != 0) {
        ++steps_after;
      }
      if (!told && loose.calls > 5) {
        told = true;
        say("ready");
      }
    });
  std::atomic<std::uint64_t> calls_after{0};
  auto counter = loose.node->create_wall_timer(
    5ms, [&] {
      if (deactivated.load() != 0) {
        ++calls_after;
      }
    });
  crom::rclcpp::run(work, loose.node);
  say("steps_after=" + std::to_string(steps_after.load()));
  say("calls_after=" + std::to_string(calls_after.load()));
  return 0;
}

// The name a node gets after --ros-args -r __node:=...; the run ends with its activity.
int remap()
{
  auto node = std::make_shared<rclcpp::Node>("probe_node");
  crom::Activity once("once", crom::hz(10.0), [](crom::Cycle & cycle) {cycle.stop();});
  crom::rclcpp::run(once, node);
  say("name=" + std::string(node->get_name()));
  // Ended by its activity, CROM did not stop: ROS 2 lives until the program ends.
  say(std::string("ros_ok=") + (rclcpp::ok() ? "1" : "0"));
  return 0;
}

// How late a callback runs after its message was sent: event-driven, or the old polling.
int latency(const std::string & how)
{
  auto node = std::make_shared<rclcpp::Node>("latency_probe");
  std::mutex lock;
  std::vector<std::int64_t> delays;
  auto subscription = node->create_subscription<std_msgs::msg::Int64>(
    "/crom_ros2_latency", rclcpp::QoS(100), [&](const std_msgs::msg::Int64 & sent) {
      const std::int64_t now = steady_ns();
      std::lock_guard<std::mutex> guard(lock);
      delays.push_back(now - sent.data);
    });
  auto publisher = node->create_publisher<std_msgs::msg::Int64>("/crom_ros2_latency", rclcpp::QoS(100));
  // Matched first: no message is lost to discovery.
  const auto until = std::chrono::steady_clock::now() + 10s;
  while (publisher->get_subscription_count() == 0 && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(10ms);
  }
  // 37 Hz: never in step with a poll at 100 Hz. 3 s of messages.
  const std::uint64_t messages = 111;
  crom::Activity send(
    "send", crom::hz(37.0), [&](crom::Cycle & cycle) {
      std_msgs::msg::Int64 now;
      now.data = steady_ns();
      publisher->publish(now);
      if (cycle.number() >= messages) {
        cycle.stop();
      }
    });
  const double cpu_before = cpu_ms();
  if (how == "poll") {
    // What ros2_with_crom did before crom_ros2: an activity that polls the executor.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    crom::Activity ros("ros", crom::hz(100.0), [&] {executor.spin_some(0ms);});
    crom::rclcpp::run(send, ros);
  } else {
    crom::rclcpp::run(send, node);
  }
  const double cpu = cpu_ms() - cpu_before;
  std::vector<std::int64_t> sorted;
  {
    std::lock_guard<std::mutex> guard(lock);
    sorted = delays;
  }
  std::sort(sorted.begin(), sorted.end());
  if (sorted.empty()) {
    say("samples=0");
    return 1;
  }
  auto at = [&](double q) {return sorted[std::min(sorted.size() - 1, static_cast<std::size_t>(q * sorted.size()))];};
  double sum = 0;
  for (auto d : sorted) {
    sum += d;
  }
  char line[256];
  std::snprintf(
    line, sizeof(line), "samples=%zu mean_us=%.0f p50_us=%.0f p90_us=%.0f p99_us=%.0f max_us=%.0f cpu_ms=%.0f",
    sorted.size(), sum / sorted.size() / 1e3, at(0.5) / 1e3, at(0.9) / 1e3, at(0.99) / 1e3, sorted.back() / 1e3, cpu);
  say(line);
  return 0;
}

// spin_at: the callbacks run only in the turns of its activity.
int spin_at()
{
  Ticking loose("loose", 2ms);
  crom::Activity stop_later("stop_later", crom::hz(10.0), [](crom::Cycle & cycle) {
      if (cycle.number() >= 10) {
        cycle.stop();
      }
    });
  const auto reports = crom::rclcpp::run(stop_later, crom::rclcpp::spin_at(loose.node, crom::hz(20.0)));
  say("calls=" + std::to_string(loose.calls.load()) + " in_step=" + std::to_string(loose.in_step.load()));
  say("turns=" + std::to_string(reports.activities.at(1).steps));
  return 0;
}
// A node of a class of the program, made on the stack and given by reference, as the Book
// writes it: its activity, made from its method, publishes; its own subscription hears it.
class Talker : public rclcpp::Node
{
public:
  Talker()
  : Node("by_reference")
  {
    publisher_ = create_publisher<std_msgs::msg::Int64>("by_reference", 10);
    heard_ = create_subscription<std_msgs::msg::Int64>(
      "by_reference", 10, [this](const std_msgs::msg::Int64 & m) {last = m.data;});
    activity_ = crom::Activity("talker", crom::hz(50.0), &Talker::publish, this);
  }

  crom::Activity & activity() {return activity_;}
  std::atomic<std::int64_t> last{0};
  std::atomic<std::int64_t> sent{0};

private:
  void publish(crom::Cycle & cycle)
  {
    std_msgs::msg::Int64 message;
    message.data = ++sent;
    publisher_->publish(message);
    // Ends once its own subscription heard three.
    if (last >= 3) {
      cycle.stop();
    }
  }

  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr heard_;
  crom::Activity activity_;
};

int by_reference()
{
  Talker talker;
  crom::rclcpp::run(talker.activity(), talker);
  say("heard=" + std::to_string(talker.last.load()) + " sent=" + std::to_string(talker.sent.load()));
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  crom::rclcpp::init(argc, argv);
  const std::string scenario = argc > 1 ? argv[1] : "";
  if (scenario == "order") {
    return order();
  }
  if (scenario == "lifecycle") {
    return lifecycle();
  }
  if (scenario == "remap") {
    return remap();
  }
  if (scenario == "latency" && argc > 2) {
    return latency(argv[2]);
  }
  if (scenario == "spin_at") {
    return spin_at();
  }
  if (scenario == "by_reference") {
    return by_reference();
  }
  std::cerr << "crom_ros2_probe: order | lifecycle | remap | latency event|poll | spin_at | by_reference\n";
  return 2;
}
