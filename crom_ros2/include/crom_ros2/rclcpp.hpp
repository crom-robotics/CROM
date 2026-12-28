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

// ROS 2 and CROM in one program (D-178): one init, one run.
//
//     crom::rclcpp::init(argc, argv);
//     auto node = std::make_shared<rclcpp::Node>("motor_bridge");
//     crom::Activity control("control", crom::every(2ms), step);
//     crom::rclcpp::run(control, node);   // Ctrl-C stops everything in order
//
// The executors spin (event-driven, blocking) in threads of CROM; scheduling, signals and
// life cycles stay in CROM's core. This is the only part of CROM that includes rclcpp.

#ifndef CROM_ROS2__RCLCPP_HPP_
#define CROM_ROS2__RCLCPP_HPP_

#include <atomic>
#include <cstdlib>
#include <deque>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "crom/crom.hpp"
#include "rclcpp/rclcpp.hpp"

namespace crom::rclcpp
{
namespace detail
{
// Whether this program's ROS 2 was started by init(): only then does CROM shut it down.
inline std::atomic<bool> & ours()
{
  static std::atomic<bool> started{false};
  return started;
}

// Shuts down the ROS 2 that init() started, once.
inline void shutdown_ros()
{
  if (ours().exchange(false) && ::rclcpp::ok()) {
    ::rclcpp::shutdown();
  }
}

template<typename T>
struct is_shared_ptr : std::false_type {};
template<typename T>
struct is_shared_ptr<std::shared_ptr<T>>: std::true_type {};

// A node of ROS 2: whatever gives its base interface (rclcpp::Node, rclcpp_lifecycle::LifecycleNode).
template<typename T, typename = void>
struct is_node : std::false_type {};
template<typename T>
struct is_node<T, std::void_t<decltype(std::declval<T &>().get_node_base_interface())>>: std::true_type {};

template<typename T>
constexpr bool is_executor = std::is_base_of_v<::rclcpp::Executor, T>;

// An executor in an event loop of CROM: spin() until asked to stop, or until ROS 2 ends.
class Spinning
{
public:
  explicit Spinning(::rclcpp::Executor & executor)
  : executor_(executor) {}

  void serve()
  {
    while (!stopped_.load() && ::rclcpp::ok()) {
      executor_.spin();
    }
  }

  void stop()
  {
    stopped_.store(true);
    executor_.cancel();
  }

private:
  ::rclcpp::Executor & executor_;
  std::atomic<bool> stopped_{false};
};

// What a run is given, sorted out: CROM's part and ROS 2's.
class Run
{
public:
  template<typename T>
  void take(T && thing)
  {
    using D = std::decay_t<T>;
    if constexpr (is_shared_ptr<D>::value) {
      using P = typename D::element_type;
      static_assert(is_node<P>::value || is_executor<P>, "crom::rclcpp::run(): a shared_ptr of a node or an executor");
      if (!thing) {
        throw crom::Error(crom::Status::Argument, "crom::rclcpp::run() is given an empty pointer");
      }
      held_.push_back(thing);
      take(*thing);
    } else if constexpr (std::is_base_of_v<crom::Component, D>) {
      static_assert(std::is_lvalue_reference_v<T>, "crom::rclcpp::run(): a component is given by reference");
      if (first_ == nullptr) {
        first_ = &thing;
      }
      parts_.take(thing);
    } else if constexpr (std::is_same_v<D, crom::Activity>) {
      // A copy is the same activity: temporaries (spin_at) are kept here.
      activities_.push_back(thing);
      parts_.take(activities_.back());
    } else if constexpr (is_executor<D>) {
      executors_.push_back(&thing);
    } else if constexpr (is_node<D>::value) {
      nodes_.push_back(thing.get_node_base_interface());
    } else {
      static_assert(
        is_executor<D>|| is_node<D>::value,
        "crom::rclcpp::run() takes components, activities and chains of CROM, and nodes and executors of ROS 2");
    }
  }

  crom::RunReports run()
  {
    // Loose nodes: one executor, made here.
    std::unique_ptr<::rclcpp::executors::SingleThreadedExecutor> made;
    if (!nodes_.empty()) {
      made = std::make_unique<::rclcpp::executors::SingleThreadedExecutor>();
      for (auto & node : nodes_) {
        made->add_node(node);
      }
    }
    std::deque<Spinning> spinning;
    std::vector<std::unique_ptr<crom::detail::EventLoop>> loops;
    auto add = [&](::rclcpp::Executor & executor, const std::string & name, const std::string & role) {
        auto & spin = spinning.emplace_back(executor);
        loops.push_back(
          std::make_unique<crom::detail::EventLoop>(
            first_, name, role, [&spin] {spin.serve();}, [&spin] {spin.stop();}));
      };
    if (made) {
      const std::size_t n = nodes_.size();
      add(*made, "rclcpp", "rclcpp executor, event-driven, " + std::to_string(n) + (n == 1 ? " node" : " nodes"));
    }
    for (std::size_t i = 0; i < executors_.size(); ++i) {
      add(*executors_[i], "rclcpp_" + std::to_string(i + 1), "rclcpp executor, event-driven");
    }
    crom::RunReports reports;
    try {
      reports = parts_.run();
    } catch (...) {
      // What an executor threw says more than the run that it ended.
      for (auto & loop : loops) {
        loop->rethrow();
      }
      throw;
    }
    for (auto & loop : loops) {
      loop->rethrow();
    }
    // When CROM has stopped (Ctrl-C, crom::shutdown()), ROS 2 is shut down.
    if (!crom::ok()) {
      shutdown_ros();
    }
    return reports;
  }

private:
  crom::detail::RunParts parts_;
  crom::Component * first_ = nullptr;
  std::deque<crom::Activity> activities_;
  std::vector<std::shared_ptr<void>> held_;
  std::vector<::rclcpp::node_interfaces::NodeBaseInterface::SharedPtr> nodes_;
  std::vector<::rclcpp::Executor *> executors_;
};

// A name for the next spin_at activity: rclcpp_spin, rclcpp_spin_2...
inline std::string next_spin_name()
{
  static std::atomic<int> made{0};
  const int n = ++made;
  return n == 1 ? std::string("rclcpp_spin") : "rclcpp_spin_" + std::to_string(n);
}
}  // namespace detail

/// Starts CROM and ROS 2 in one program: crom::init(argc, argv) (CROM keeps SIGINT and
/// SIGTERM, to stop everything in order) and rclcpp::init with no signal handlers of its own
/// (ROS 2 gets its arguments, `--ros-args ...`). ROS 2 is shut down when a run ends with CROM
/// stopped (Ctrl-C, crom::shutdown()), or when the program exits. May be called again.
inline void init(int argc, char ** argv)
{
  crom::init(argc, argv);
  if (!::rclcpp::ok()) {
    ::rclcpp::init(argc, argv, ::rclcpp::InitOptions(), ::rclcpp::SignalHandlerOptions::None);
    detail::ours() = true;
  }
  static const bool at_exit = (std::atexit(&detail::shutdown_ros) == 0);
  (void)at_exit;
}

/// Runs, until Ctrl-C or until one of its activities ends, what it is given, mixed in any
/// order: CROM components, activities and chains (as crom::run()), and ROS 2 nodes
/// (references or shared_ptr) and executors (references or shared_ptr). The loose nodes go
/// to one executor made here; each executor spins, blocking and event-driven, in an event
/// loop of CROM (a thread of CROM, `crom ps` shows it as `serving`), so a callback runs when
/// its message comes. When the run ends the activities stop first, then the executors are
/// cancelled; no callback runs after it returns. CROM's life cycle (`crom lifecycle set`)
/// governs CROM's activities, never ROS 2's callbacks. Returns CROM's reports.
///
///     crom::rclcpp::run(control, report, node);
template<typename ... T>
crom::RunReports run(T && ... things)
{
  detail::Run parts;
  (parts.take(std::forward<T>(things)), ...);
  return parts.run();
}

/// An activity of the process (D-124) that runs the callbacks of `node` (a reference or a
/// shared_ptr; it gets an executor of its own) or of `executor` at the rate CROM schedules:
/// they run only in its turns, never outside them. Give it to run(). As every activity, it
/// follows the life cycle of the process. Event-driven (run(node)) is the default.
///
///     crom::rclcpp::run(control, crom::rclcpp::spin_at(node, crom::hz(100.0)));
template<typename T>
crom::Activity spin_at(T && node_or_executor, const crom::Schedule & schedule)
{
  using D = std::decay_t<T>;
  std::shared_ptr<::rclcpp::Executor> executor;
  if constexpr (detail::is_shared_ptr<D>::value) {
    using P = typename D::element_type;
    if (!node_or_executor) {
      throw crom::Error(crom::Status::Argument, "crom::rclcpp::spin_at() is given an empty pointer");
    }
    if constexpr (detail::is_executor<P>) {
      executor = node_or_executor;
    } else {
      static_assert(detail::is_node<P>::value, "crom::rclcpp::spin_at(): a node or an executor");
      executor = std::make_shared<::rclcpp::executors::SingleThreadedExecutor>();
      executor->add_node(node_or_executor->get_node_base_interface());
    }
  } else if constexpr (detail::is_executor<D>) {
    // The program's own: it outlives the run.
    executor = std::shared_ptr<::rclcpp::Executor>(&node_or_executor, [](::rclcpp::Executor *) {});
  } else {
    static_assert(detail::is_node<D>::value, "crom::rclcpp::spin_at(): a node or an executor");
    executor = std::make_shared<::rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node_or_executor.get_node_base_interface());
  }
  return crom::Activity(detail::next_spin_name(), schedule, [executor] {executor->spin_some();});
}
}  // namespace crom::rclcpp

#endif  // CROM_ROS2__RCLCPP_HPP_
