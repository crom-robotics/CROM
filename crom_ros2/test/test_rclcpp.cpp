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

// crom_ros2 for rclcpp (D-178): each scenario runs in crom_ros2_probe, a process of its own
// (one init per process), stopped with SIGINT as a user would and read from its stdout.

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

using namespace std::chrono_literals;

namespace
{
// A probe running, its stdout read line by line.
class Probe
{
public:
  explicit Probe(std::vector<std::string> args)
  {
    int out[2];
    if (pipe(out) != 0) {
      throw std::runtime_error("pipe");
    }
    pid_ = fork();
    if (pid_ == 0) {
      dup2(out[1], STDOUT_FILENO);
      close(out[0]);
      close(out[1]);
      std::vector<char *> argv;
      static std::string probe = PROBE;
      argv.push_back(probe.data());
      for (auto & a : args) {
        argv.push_back(a.data());
      }
      argv.push_back(nullptr);
      execv(probe.c_str(), argv.data());
      _exit(127);
    }
    close(out[1]);
    fd_ = out[0];
  }

  ~Probe()
  {
    if (pid_ > 0 && status_ < 0) {
      kill(pid_, SIGKILL);
      waitpid(pid_, nullptr, 0);
    }
    close(fd_);
  }

  // Waits for a line that starts with `prefix`, at most `within`; every line is kept.
  bool wait_line(const std::string & prefix, std::chrono::milliseconds within)
  {
    const auto until = std::chrono::steady_clock::now() + within;
    while (std::chrono::steady_clock::now() < until) {
      for (const auto & line : lines_) {
        if (line.rfind(prefix, 0) == 0) {
          return true;
        }
      }
      if (!read_some(until)) {
        return false;
      }
    }
    return false;
  }

  void signal(int number) {kill(pid_, number);}

  // Waits for the end (KILL after `within`), reading everything; the exit status.
  int finish(std::chrono::milliseconds within)
  {
    const auto until = std::chrono::steady_clock::now() + within;
    while (read_some(until)) {
    }
    if (std::chrono::steady_clock::now() >= until) {
      kill(pid_, SIGKILL);
    }
    int status = 0;
    waitpid(pid_, &status, 0);
    status_ = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
    return status_;
  }

  // The values of key=value words in every line.
  std::map<std::string, std::string> values() const
  {
    std::map<std::string, std::string> found;
    for (const auto & line : lines_) {
      std::istringstream words(line);
      std::string word;
      while (words >> word) {
        const auto eq = word.find('=');
        if (eq != std::string::npos) {
          found[word.substr(0, eq)] = word.substr(eq + 1);
        }
      }
    }
    return found;
  }

  std::string text() const
  {
    std::string all;
    for (const auto & line : lines_) {
      all += line + "\n";
    }
    return all;
  }

private:
  // Reads what is there until `until`: false at the end of the output or at the time.
  bool read_some(std::chrono::steady_clock::time_point until)
  {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(until - std::chrono::steady_clock::now());
    if (left.count() <= 0) {
      return false;
    }
    pollfd p{fd_, POLLIN, 0};
    if (poll(&p, 1, static_cast<int>(left.count())) <= 0) {
      return false;
    }
    char buffer[4096];
    const ssize_t n = read(fd_, buffer, sizeof(buffer));
    if (n <= 0) {
      return false;
    }
    partial_.append(buffer, static_cast<std::size_t>(n));
    std::size_t at;
    while ((at = partial_.find('\n')) != std::string::npos) {
      lines_.push_back(partial_.substr(0, at));
      partial_.erase(0, at + 1);
    }
    return true;
  }

  pid_t pid_ = -1;
  int fd_ = -1;
  int status_ = -1;
  std::string partial_;
  std::vector<std::string> lines_;
};

std::uint64_t number(const std::map<std::string, std::string> & values, const std::string & key)
{
  const auto it = values.find(key);
  return it == values.end() ? ~0ull : std::stoull(it->second);
}
}  // namespace

class CromRclcpp : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // A ROS 2 domain and a CROM directory of their own: nothing else is seen.
    setenv("ROS_DOMAIN_ID", std::to_string(20 + getpid() % 70).c_str(), 1);
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
    setenv("CROM_SHM_DIR", dir().c_str(), 1);
  }

  static void TearDownTestSuite() {std::filesystem::remove_all(dir());}

  static const std::string & dir()
  {
    static const std::string made = "/dev/shm/crom_ros2_test_" + std::to_string(getpid());
    return made;
  }
};

// One init; activities, a node and an executor stopped by SIGINT in order, exit 0, no
// callback after the stop, ROS 2 shut down once CROM stopped.
TEST_F(CromRclcpp, SigintStopsEverythingInOrder)
{
  Probe probe({"order"});
  ASSERT_TRUE(probe.wait_line("ready", 20s)) << probe.text();
  std::this_thread::sleep_for(300ms);
  probe.signal(SIGINT);
  ASSERT_EQ(probe.finish(20s), 0) << probe.text();
  const auto v = probe.values();
  EXPECT_GT(number(v, "steps"), 5u) << probe.text();
  EXPECT_GT(number(v, "loose"), 5u) << probe.text();
  EXPECT_GT(number(v, "owned"), 5u) << probe.text();
  EXPECT_EQ(number(v, "after"), 0u) << probe.text();
  // Event-driven: callbacks run outside CROM's steps.
  EXPECT_EQ(number(v, "in_step"), 0u) << probe.text();
  EXPECT_EQ(v.at("ros_after_crom"), "1") << probe.text();
  EXPECT_EQ(v.at("ros_ok"), "0") << probe.text();
  EXPECT_EQ(v.at("why"), "signal") << probe.text();
}

// Deactivating the process stops CROM's activities, never ROS 2's callbacks.
TEST_F(CromRclcpp, DeactivatingTheProcessDoesNotStopRos2)
{
  Probe probe({"lifecycle"});
  ASSERT_TRUE(probe.wait_line("ready", 20s)) << probe.text();
  const std::string ask = std::string(CROM_TOOL) + " lifecycle set /crom_ros2_probe deactivate > /dev/null 2>&1";
  ASSERT_EQ(std::system(ask.c_str()), 0) << probe.text();
  ASSERT_TRUE(probe.wait_line("deactivated", 10s)) << probe.text();
  std::this_thread::sleep_for(500ms);
  probe.signal(SIGINT);
  ASSERT_EQ(probe.finish(20s), 0) << probe.text();
  const auto v = probe.values();
  EXPECT_EQ(number(v, "steps_after"), 0u) << probe.text();
  EXPECT_GT(number(v, "calls_after"), 20u) << probe.text();
}

// ROS 2 gets its arguments; a run that ends by its activity leaves ROS 2 up.
TEST_F(CromRclcpp, RosArgumentsReachRos2)
{
  Probe probe({"remap", "--ros-args", "-r", "__node:=renamed"});
  ASSERT_EQ(probe.finish(30s), 0) << probe.text();
  const auto v = probe.values();
  EXPECT_EQ(v.at("name"), "renamed") << probe.text();
  EXPECT_EQ(v.at("ros_ok"), "1") << probe.text();
}

// A node of the program's own class, on the stack, given by reference (as the Book writes it):
// the run spins it, its callbacks run, and the run ends with its activity.
TEST_F(CromRclcpp, ANodeGivenByReferenceIsSpun)
{
  Probe probe({"by_reference"});
  ASSERT_EQ(probe.finish(30s), 0) << probe.text();
  const auto v = probe.values();
  EXPECT_GE(number(v, "heard"), 3u) << probe.text();
}

// spin_at runs the callbacks only in its turns.
TEST_F(CromRclcpp, SpinAtRunsCallbacksOnlyInItsTurns)
{
  Probe probe({"spin_at"});
  ASSERT_EQ(probe.finish(30s), 0) << probe.text();
  const auto v = probe.values();
  EXPECT_GT(number(v, "calls"), 10u) << probe.text();
  EXPECT_EQ(number(v, "in_step"), number(v, "calls")) << probe.text();
  EXPECT_GE(number(v, "turns"), 10u) << probe.text();
}

// The latency of a callback: event-driven has no 10 ms quantum, the old polling does.
TEST_F(CromRclcpp, EventDrivenCallbacksHaveNoPollingQuantum)
{
  Probe event({"latency", "event"});
  ASSERT_EQ(event.finish(60s), 0) << event.text();
  Probe poll({"latency", "poll"});
  ASSERT_EQ(poll.finish(60s), 0) << poll.text();
  std::cout << "event: " << event.text() << "poll:  " << poll.text() << std::flush;
  const auto e = event.values();
  const auto p = poll.values();
  EXPECT_GT(number(e, "samples"), 80u);
  EXPECT_GT(number(p, "samples"), 80u);
  // Polling at 100 Hz waits up to 10 ms, about 5 on average; a callback woken by its
  // message waits well under one.
  EXPECT_LT(number(e, "p50_us"), 2000u);
  EXPECT_LT(number(e, "p90_us"), 4000u);
  EXPECT_GT(number(p, "p50_us"), 2000u);
  EXPECT_GT(number(p, "p90_us"), number(e, "p90_us"));
}
