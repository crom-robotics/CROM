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

// A program linked with crom_watch_allocations (Aud-4, D-139): what its real-time steps
// allocate, through malloc, new or the containers, is counted by their cycles.

#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"
#include "crom/rcl_interfaces/msg/log.hpp"

namespace
{
std::string dir_of(const std::string & name)
{
  const std::string dir = "/dev/shm/crom-cpp-watch-" + name + "-" + std::to_string(getpid());
  std::filesystem::remove_all(dir);
  return dir;
}

crom::Schedule rt(std::uint64_t cycles)
{
  return crom::Schedule::hz(500.0).realtime(crom::Realtime::IfPermitted).handle_signals(false).max_cycles(cycles);
}
}  // namespace

// Verifies SR-46.
TEST(Watch, every_allocation_of_a_real_time_step_is_counted_and_none_of_the_core)
{
  const std::string dir = dir_of("count");
  {
    crom::Component c("planner", "/", 6, dir);
    std::vector<std::unique_ptr<int>> kept;
    kept.reserve(64);
    // Every third step allocates with new and with malloc; the others nothing.
    const auto report = c.run(
      rt(12), [&](crom::Cycle & cycle) {
        if (cycle.number() % 3 == 0) {
          kept.push_back(std::make_unique<int>(1));
          std::free(std::malloc(16));
        }
      });
    EXPECT_EQ(report.steps, 12u);
    EXPECT_EQ(report.allocations, 8u);
    EXPECT_EQ(report.stop, crom::Stop::MaxCycles);
    // Without real time, nothing is watched.
    const auto plain = c.run(
      rt(6).realtime(crom::Realtime::Off), [&](crom::Cycle &) {std::free(std::malloc(16));});
    EXPECT_EQ(plain.allocations, 0u);
  }
  std::filesystem::remove_all(dir);
}

// Verifies SR-46.
TEST(Watch, a_real_time_step_that_allocates_stops_the_run_if_the_schedule_says_so)
{
  const std::string dir = dir_of("stop");
  {
    crom::Component c("strict", "/", 6, dir);
    const auto report = c.run(
      rt(50).on_alloc(crom::Miss::Stop), [&](crom::Cycle & cycle) {
        if (cycle.number() == 4) {
          std::string grown(100, 'x');
          EXPECT_EQ(grown.size(), 100u);
        }
      });
    EXPECT_EQ(report.stop, crom::Stop::Allocated);
    EXPECT_EQ(report.steps, 4u);
    EXPECT_EQ(report.allocations, 1u);
  }
  std::filesystem::remove_all(dir);
}

TEST(Watch, a_step_of_the_process_says_things_without_allocating)
{
  // The component of the process lives in the domain of the environment (D-124).
  const std::string dir = dir_of("process");
  setenv("CROM_SHM_DIR", dir.c_str(), 1);
  setenv("CROM_AUTOSTART", "0", 1);
  {
    // Whoever reads /rosout, there before the process says anything (D-189).
    crom::Component watcher("watcher");
    crom::Options options;
    options.depth = 100;
    auto rosout = watcher.connect_in<crom::rcl_interfaces::msg::Log>("/rosout", options);
    crom::Activity talk(
      "talk", rt(20), [](crom::Cycle & cycle) {
        // Nothing in hand: what it says is said as the process.
        crom::info("cycle %llu of the process", static_cast<unsigned long long>(cycle.number()));
        crom::warn("a warning of the process");
      });
    const auto reports = crom::run(talk);
    ASSERT_EQ(reports.activities.size(), 1u);
    EXPECT_EQ(reports.activities[0].steps, 20u);
    EXPECT_EQ(reports.activities[0].allocations, 0u);
    // Every line reached /rosout, as the node called as the program.
    std::vector<std::string> lines;
    rosout.drain(
      [&](const crom::rcl_interfaces::msg::Log & m, const crom::SampleInfo &) {
        lines.push_back(m.name + " " + std::to_string(m.level) + " " + m.msg);
      });
    ASSERT_EQ(lines.size(), 40u);
    EXPECT_EQ(lines[0], "test_watch 20 cycle 1 of the process");
    EXPECT_EQ(lines[1], "test_watch 30 a warning of the process");
    EXPECT_EQ(lines[39], "test_watch 30 a warning of the process");
  }
  std::filesystem::remove_all(dir);
}
