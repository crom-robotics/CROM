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

// The generated message code against messages serialized by ROS 2 itself, for every
// installed interface.

#include <cstdint>
#include <fstream>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "dispatch.hpp"

namespace
{

struct Fixture
{
  std::string type;
  std::vector<std::uint8_t> ros;
};

std::vector<Fixture> fixtures()
{
  std::vector<Fixture> all;
  std::ifstream file(CROM_FIXTURES);
  std::string line;
  while (std::getline(file, line)) {
    const std::size_t tab = line.find('\t');
    const std::size_t end = line.find('\t', tab + 1);
    if (tab == std::string::npos) {
      continue;
    }
    Fixture f;
    f.type = line.substr(0, tab);
    const std::string hex = line.substr(tab + 1, end == std::string::npos ? std::string::npos : end - tab - 1);
    for (std::size_t i = 0; i + 1 < hex.size(); i += 2) {
      f.ros.push_back(static_cast<std::uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
    }
    all.push_back(std::move(f));
  }
  return all;
}

}  // namespace

// Verifies TL-1.
TEST(Fixtures, generated_code_matches_ros_for_every_fixture)
{
  const std::vector<Fixture> all = fixtures();
  ASSERT_GE(all.size(), 700u) << "fixtures not found at " << CROM_FIXTURES;
  std::size_t checked = 0, skipped = 0;
  std::set<std::string> types;
  for (std::size_t n = 0; n < all.size(); ++n) {
    const Fixture & f = all[n];
    std::vector<std::uint8_t> ours;
    bool known = false;
    bool same = false;
    try {
      same = dispatch(f.type, f.ros.data(), f.ros.size(), ours, known);
    } catch (const crom::Error & e) {
      ADD_FAILURE() << "line " << n + 1 << ": " << f.type << ": " << e.what();
      continue;
    }
    if (!known) {
      ++skipped;
      continue;
    }
    EXPECT_TRUE(same) << "line " << n + 1 << ": " << f.type << ": decoding what was encoded gives another message";
    // Alignment padding aside (ROS does not zero it), what ROS wrote.
    ASSERT_LE(ours.size(), f.ros.size()) << "line " << n + 1 << ": " << f.type;
    for (std::size_t i = 0; i < ours.size(); ++i) {
      if (ours[i] != f.ros[i] && ours[i] != 0) {
        ADD_FAILURE() << "line " << n + 1 << ": " << f.type << ": byte " << i << " differs from ROS";
        break;
      }
    }
    types.insert(f.type);
    ++checked;
  }
  std::cout << "fixtures checked: " << checked << " over " << types.size() << " types; without generated type: " << skipped << "\n";
  EXPECT_GE(checked, 700u);
  EXPECT_GE(types.size(), 250u);
  EXPECT_LE(skipped, 20u);
}

TEST(Fixtures, every_shortening_of_a_message_is_an_error)
{
  std::size_t cuts = 0;
  for (const Fixture & f : fixtures()) {
    std::vector<std::uint8_t> ours;
    bool known = false;
    dispatch(f.type, f.ros.data(), f.ros.size(), ours, known);
    if (!known) {
      continue;
    }
    for (std::size_t size = 0; size < ours.size(); ++size) {
      // An exact copy of that size, so that reading past it is caught by the sanitizer.
      const std::vector<std::uint8_t> cut(ours.begin(), ours.begin() + size);
      std::vector<std::uint8_t> out;
      EXPECT_THROW(dispatch(f.type, cut.data(), cut.size(), out, known), crom::Error)
        << f.type << " cut to " << size << " of " << ours.size();
      ++cuts;
    }
  }
  EXPECT_GE(cuts, 10000u);
}

TEST(Fixtures, garbage_is_an_error_or_a_message_but_never_a_crash)
{
  std::mt19937 random(20261207);
  std::size_t accepted = 0, refused = 0;
  for (const Fixture & f : fixtures()) {
    bool known = false;
    std::vector<std::uint8_t> out;
    for (int round = 0; round < 20; ++round) {
      std::vector<std::uint8_t> bytes = f.ros;
      // Flip a few bytes after the header: lengths become absurd, booleans invalid, text broken.
      for (int k = 0; k < 3 && bytes.size() > 4; ++k) {
        bytes[4 + random() % (bytes.size() - 4)] = static_cast<std::uint8_t>(random());
      }
      try {
        dispatch(f.type, bytes.data(), bytes.size(), out, known);
        ++accepted;
      } catch (const crom::Error &) {
        ++refused;
      }
      if (!known) {
        break;
      }
    }
  }
  std::cout << "mutated messages: " << accepted << " still valid, " << refused << " refused\n";
  EXPECT_GT(accepted, 0u);
  EXPECT_GT(refused, 0u);
}

TEST(Fixtures, every_generated_type_dispatches)
{
  const std::size_t count = sizeof(GENERATED) / sizeof(GENERATED[0]);
  EXPECT_GE(count, 300u);
  const std::vector<std::uint8_t> garbage = {0xff, 0xff};
  for (const char * type : GENERATED) {
    bool known = false;
    std::vector<std::uint8_t> out;
    EXPECT_THROW(dispatch(type, garbage.data(), garbage.size(), out, known), crom::Error) << type;
    EXPECT_TRUE(known) << type;
  }
  bool known = true;
  std::vector<std::uint8_t> out;
  EXPECT_FALSE(dispatch("nowhere/msg/Nothing", garbage.data(), garbage.size(), out, known));
  EXPECT_FALSE(known);
}
