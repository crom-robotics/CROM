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

// The C++ API: components that read and write topics through shared memory.

#include <unistd.h>

#include <csignal>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <algorithm>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"
#include "crom/example_interfaces/srv/add_two_ints.hpp"
#include "crom/example_interfaces/action/fibonacci.hpp"
#include "crom/geometry_msgs/msg/pose_with_covariance.hpp"
#include "crom/rcl_interfaces/msg/parameter_descriptor.hpp"
#include "crom/sensor_msgs/msg/image.hpp"
#include "crom/sensor_msgs/msg/nav_sat_status.hpp"
#include "crom/std_msgs/msg/empty.hpp"
#include "crom/std_msgs/msg/color_rgba.hpp"
#include "crom/std_msgs/msg/string.hpp"
#include "crom/std_msgs/msg/header.hpp"
#include "crom/std_msgs/msg/int32.hpp"
#include "crom/builtin_interfaces/msg/duration.hpp"

using namespace std::chrono_literals;
using crom::std_msgs::msg::String;

namespace
{

// A private domain directory per test, removed at the end.
class Domain
{
public:
  Domain()
  {
    static std::atomic<int> next{0};
    dir_ = "/dev/shm/crom-cpp-test-" + std::to_string(getpid()) + "-" + std::to_string(next++);
    std::filesystem::remove_all(dir_);
  }
  ~Domain() {std::filesystem::remove_all(dir_);}

  const std::string & dir() const {return dir_;}

  crom::Component component(const std::string & name, const std::string & ns = "/") const
  {
    return crom::Component(name, ns, 6, dir_);
  }

  // Shared memory slots left in the directory.
  std::size_t slots() const
  {
    std::size_t n = 0;
    if (std::filesystem::exists(dir_)) {
      for (const auto & entry : std::filesystem::directory_iterator(dir_)) {
        // Every component has its /rosout (D-179): what is counted is what the test made.
        const auto file = entry.path().filename().string();
        n += entry.path().extension() == ".data" && file.rfind("%2Frosout", 0) != 0;
      }
    }
    return n;
  }

private:
  std::string dir_;
};

// The component of the process is made once per process (D-124): every test that uses it
// works in this domain, which lasts as long as the program.
const Domain & process_domain()
{
  static const Domain domain;
  return domain;
}

String text(const std::string & data)
{
  String message;
  message.data = data;
  return message;
}

crom::Status status_of(const std::function<void()> & body)
{
  try {
    body();
  } catch (const crom::Error & e) {
    EXPECT_STRNE(e.what(), "");
    return e.status();
  }
  return static_cast<crom::Status>(0);
}

}  // namespace

TEST(Api, set_then_get)
{
  Domain domain;
  auto component = domain.component("node");
  auto out = component.connect_out<String>("/chatter");
  auto input = component.connect_in<String>("chatter");
  EXPECT_EQ(out.topic(), "/chatter");
  EXPECT_EQ(input.topic(), "/chatter");
  // A string has no largest size: a small start, which grows.
  EXPECT_EQ(out.capacity(), 4096u);
  // Its one reader, from the moment it connects.
  EXPECT_EQ(out.readers(), 1u);
  EXPECT_EQ(component.connect_out<String>("/nobody").readers(), 0u);

  // Nothing to read before anyone writes.
  EXPECT_EQ(input.get(), nullptr);
  EXPECT_FALSE(input.updated());
  EXPECT_FALSE(input.info().has_value());
  EXPECT_TRUE(input.has_writer());

  EXPECT_FALSE(input.age().has_value()) << "nothing read yet";
  EXPECT_EQ(out.set(text("hello")), 1u);
  EXPECT_TRUE(input.updated());
  const String * got = input.get();
  ASSERT_NE(got, nullptr);
  EXPECT_EQ(got->data, "hello");
  EXPECT_FALSE(input.updated());
  ASSERT_TRUE(input.info().has_value());
  EXPECT_EQ(input.info()->seq, 1u);
  ASSERT_TRUE(input.age().has_value());
  EXPECT_LT(*input.age(), 10s);
  // Without news, the same value again.
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "hello");

  EXPECT_EQ(out.set(text("ñandú €")), 2u);
  EXPECT_EQ(input.get()->data, "ñandú €");
  EXPECT_EQ(input.info()->seq, 2u);
}

// Integrity (D-110): what a writer that adds a check publishes is read; what one that does not
// publishes, refused as if it had not come.
TEST(Api, only_what_is_signed_is_read)
{
  Domain domain;
  auto component = domain.component("node");
  auto input = component.connect_in<String>("/cmd", crom::Options{}.with_integrity());
  auto plain = component.connect_out<String>("/cmd");
  plain.set(text("without a check"));
  EXPECT_EQ(input.get(), nullptr) << "a message without a check is refused";
  auto checked_out = component.connect_out<String>("/cmd", crom::Options{}.with_integrity());
  checked_out.set(text("checked"));
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "checked");
}

// Aud-8: a message is good for what its writer says, whatever its readers ask.
TEST(Api, a_message_is_good_for_what_its_writer_says)
{
  Domain domain;
  auto component = domain.component("node");
  auto out = component.connect_out<String>(
    "/cmd", crom::Options{}.with_valid_for(std::chrono::milliseconds(40)));
  auto input = component.connect_in<String>("/cmd");
  out.set(text("go"));
  ASSERT_NE(input.get(), nullptr);
  std::this_thread::sleep_for(std::chrono::milliseconds(70));
  EXPECT_EQ(input.get(), nullptr) << "past its 40 ms";
  out.set(text("again"));
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "again");
  EXPECT_EQ(crom::Options{}.valid_for.count(), 0) << "for ever unless said";
}

TEST(Api, values_outlive_their_writer_and_freshness_tells)
{
  Domain domain;
  auto component = domain.component("node");
  auto input = component.connect_in<String>("/t");
  {
    auto out = component.connect_out<String>("/t");
    EXPECT_FALSE(input.updated());
    out.set(text("last words"));
    ASSERT_NE(input.get(), nullptr);
    EXPECT_EQ(input.writers(), 1u);
  }
  EXPECT_FALSE(input.updated());
  EXPECT_FALSE(input.has_writer());
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "last words");
  // Fresh enough for an hour, not for a nanosecond.
  EXPECT_NE(input.get_fresh(1h), nullptr);
  std::this_thread::sleep_for(2ms);
  EXPECT_EQ(input.get_fresh(1ns), nullptr);
  EXPECT_EQ(domain.slots(), 0u);
}

TEST(Api, several_writers_and_drain)
{
  Domain domain;
  auto component = domain.component("node");
  auto input = component.connect_in<String>("/tf");
  std::vector<crom::Out<String>> outs;
  for (int i = 0; i < 3; ++i) {
    outs.push_back(component.connect_out<String>("/tf"));
  }
  std::vector<std::string> seen;
  std::vector<std::uint64_t> writers;
  const auto collect = [&](const String & m, const crom::SampleInfo & info) {
      seen.push_back(m.data);
      writers.push_back(info.writer);
    };
  EXPECT_EQ(input.drain(collect), 0u);

  outs[1].set(text("b1"));
  outs[0].set(text("a1"));
  outs[1].set(text("b2"));
  outs[2].set(text("c1"));
  EXPECT_EQ(input.drain(collect), 3u);
  EXPECT_EQ(seen, (std::vector<std::string>{"a1", "b2", "c1"}));
  EXPECT_NE(writers[0], writers[1]);
  EXPECT_NE(writers[1], writers[2]);
  EXPECT_EQ(input.writers(), 3u);
  // All taken; get() holds the last one.
  EXPECT_FALSE(input.updated());
  EXPECT_EQ(input.get()->data, "c1");

  // get() is the value published last, whoever wrote it.
  outs[2].set(text("c2"));
  outs[0].set(text("a2"));
  EXPECT_EQ(input.get()->data, "a2");
  // get() and drain() are two readings: what get() read, a drain still brings, once.
  seen.clear();
  EXPECT_EQ(input.drain(collect), 2u);
  EXPECT_EQ(seen, (std::vector<std::string>{"c2", "a2"}));
  EXPECT_EQ(input.drain(collect), 0u);
}

TEST(Api, an_exception_in_drain_does_not_cross_the_library_and_the_rest_is_delivered)
{
  Domain domain;
  auto component = domain.component("node");
  auto input = component.connect_in<String>("/t");
  auto a = component.connect_out<String>("/t");
  auto b = component.connect_out<String>("/t");
  auto c = component.connect_out<String>("/t");
  a.set(text("one"));
  b.set(text("boom"));
  c.set(text("three"));
  std::vector<std::string> seen;
  try {
    input.drain(
      [&](const String & m, const crom::SampleInfo &) {
        if (m.data == "boom") {
          throw std::logic_error("the user's own exception");
        }
        seen.push_back(m.data);
      });
    FAIL() << "the exception was swallowed";
  } catch (const std::logic_error & e) {
    EXPECT_STREQ(e.what(), "the user's own exception");
  }
  EXPECT_EQ(seen, (std::vector<std::string>{"one", "three"}));
  // Everything counts as taken, and the input keeps working.
  EXPECT_EQ(input.drain([](const String &, const crom::SampleInfo &) {FAIL();}), 0u);
  a.set(text("after"));
  EXPECT_EQ(input.get()->data, "after");
}

TEST(Api, waiting)
{
  Domain domain;
  auto component = domain.component("node");
  auto input = component.connect_in<String>("/t");
  auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(input.wait(60ms));
  EXPECT_GE(std::chrono::steady_clock::now() - start, 50ms);
  EXPECT_FALSE(input.wait(0ns));
  // A negative wait is a mistake (D-118), not "do not wait".
  EXPECT_THROW(input.wait(-5s), crom::Error);

  // A writer that appears and publishes while we wait wakes us.
  start = std::chrono::steady_clock::now();
  std::thread writer(
    [&] {
      auto other = domain.component("writer");
      std::this_thread::sleep_for(50ms);
      auto out = other.connect_out<String>("/t");
      out.set(text("woken"));
      std::this_thread::sleep_for(300ms);
    });
  EXPECT_TRUE(input.wait(20s));
  EXPECT_LT(std::chrono::steady_clock::now() - start, 5s);
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "woken");
  writer.join();
}

TEST(Api, remapping_while_running)
{
  Domain domain;
  auto component = domain.component("driver", "/robot");
  auto out = component.connect_out<String>("cmd");
  auto input = component.connect_in<String>("/other");
  EXPECT_EQ(out.topic(), "/robot/cmd");
  out.set(text("one"));

  // Not there yet with data: no switch, nothing changes.
  EXPECT_FALSE(input.remap_when_ready("/nothing", 20ms));
  EXPECT_EQ(input.topic(), "/other");
  EXPECT_TRUE(input.remap_when_ready("/robot/cmd", 5s));
  EXPECT_EQ(input.topic(), "/robot/cmd");
  EXPECT_EQ(input.get()->data, "one");

  out.remap("/moved");
  EXPECT_EQ(out.topic(), "/moved");
  EXPECT_EQ(out.set(text("two")), 1u);
  // The old name keeps its last value; the input follows by name and forgets it.
  EXPECT_EQ(input.get()->data, "one");
  input.remap("/moved");
  EXPECT_EQ(input.get()->data, "two");
  input.remap("/empty");
  EXPECT_EQ(input.get(), nullptr);
  EXPECT_FALSE(input.info().has_value());

  // Bad names are refused and nothing moves.
  EXPECT_EQ(status_of([&] {out.remap("bad name");}), crom::Status::Name);
  EXPECT_EQ(status_of([&] {input.remap("a//b");}), crom::Status::Name);
  EXPECT_EQ(out.topic(), "/moved");
  EXPECT_EQ(input.topic(), "/empty");
}

TEST(Api, components_are_rewired_from_outside)
{
  Domain domain;
  // The functions of crom::remote look at the domain of the variables of the process.
  setenv("CROM_SHM_DIR", domain.dir().c_str(), 1);
  setenv("ROS_DOMAIN_ID", "6", 1);
  auto component = domain.component("listener");
  auto input = component.connect_in<String>("/chatter");
  std::atomic<bool> stop{false};
  std::thread reader([&] {
      while (!stop) {
        input.get();
        std::this_thread::sleep_for(1ms);
      }
    });
  auto all = crom::remote::ports();
  ASSERT_EQ(all.size(), 1u);
  EXPECT_EQ(all[0].node, "/listener");
  EXPECT_EQ(all[0].pid, static_cast<std::uint32_t>(getpid()));
  EXPECT_FALSE(all[0].machine.empty());
  ASSERT_EQ(all[0].ports.size(), 1u);
  EXPECT_FALSE(all[0].ports[0].output);
  EXPECT_EQ(all[0].ports[0].declared, "/chatter");
  EXPECT_EQ(all[0].ports[0].ros_type, "std_msgs/msg/String");

  // Checked first (D-149): what would change, and nothing changed.
  auto would = crom::remote::check("/listener", {{"/chatter", "/other"}});
  ASSERT_EQ(would.size(), 1u);
  EXPECT_EQ(would[0].before, "/chatter");
  EXPECT_EQ(would[0].now, "/other");
  EXPECT_EQ(crom::remote::ports()[0].ports[0].current, "/chatter");
  try {
    crom::remote::check("/listener", {{"/nothing", "/x"}});
    ADD_FAILURE() << "no exception";
  } catch (const crom::Error & e) {
    EXPECT_NE(std::string(e.what()).find("it would not be done: /nothing:=/x"), std::string::npos) << e.what();
  }
  EXPECT_EQ(status_of([&] {crom::remote::check("/listener", {{"/chatter", "/x"}}, -1ns);}), crom::Status::Argument);
  EXPECT_TRUE(crom::remote::check("/listener", {}).empty());

  auto done = crom::remote::remap("/listener", {{"/chatter", "/other"}});
  ASSERT_EQ(done.size(), 1u);
  EXPECT_EQ(done[0].port, "/chatter");
  EXPECT_EQ(done[0].before, "/chatter");
  EXPECT_EQ(done[0].now, "/other");
  EXPECT_FALSE(done[0].output);
  EXPECT_EQ(crom::remote::ports()[0].ports[0].current, "/other");
  done = crom::remote::reset("/listener");
  ASSERT_EQ(done.size(), 1u);
  EXPECT_EQ(done[0].now, "/chatter");
  EXPECT_TRUE(crom::remote::reset("/listener").empty());

  // What cannot be done is an exception that says why, and nothing changed.
  EXPECT_EQ(status_of([&] {crom::remote::remap("/ghost", {{"/a", "/b"}});}), crom::Status::Name);
  try {
    crom::remote::remap("/listener", {{"/nothing", "/x"}});
    ADD_FAILURE() << "no exception";
  } catch (const crom::Error & e) {
    EXPECT_NE(std::string(e.what()).find("/listener has no port /nothing"), std::string::npos) << e.what();
  }
  // Negative waits are refused by the core; names with spaces are names the core judges.
  EXPECT_EQ(status_of([&] {crom::remote::remap("/listener", {{"/chatter", "/x"}}, -1ns);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {crom::remote::reset("/listener", -1s);}), crom::Status::Argument);
  EXPECT_NE(status_of([&] {crom::remote::remap("/listener", {{"/chatter", "/a b"}});}), static_cast<crom::Status>(0));
  EXPECT_TRUE(crom::remote::remap("/listener", {}).empty());
  EXPECT_EQ(crom::remote::ports()[0].ports[0].current, "/chatter");
  stop = true;
  reader.join();
  unsetenv("CROM_SHM_DIR");
  unsetenv("ROS_DOMAIN_ID");
}

TEST(Api, failures_are_exceptions_with_their_kind)
{
  Domain domain;
  auto component = domain.component("node");
  EXPECT_EQ(status_of([&] {domain.component("bad name");}), crom::Status::Name);
  EXPECT_EQ(status_of([&] {domain.component("node", "no_slash");}), crom::Status::Name);
  EXPECT_EQ(status_of([] {crom::Component c("node", "/", 999, "/dev/shm/x");}), crom::Status::Domain);
  EXPECT_EQ(status_of([] {crom::Component c("node", "/", 1, "relative");}), crom::Status::Domain);
  EXPECT_EQ(status_of([&] {component.connect_in<String>("");}), crom::Status::Name);
  EXPECT_EQ(status_of([&] {component.connect_out<String>("/a b");}), crom::Status::Name);

  // A topic that exists with another type.
  auto out = component.connect_out<String>("/typed");
  EXPECT_EQ(status_of([&] {component.connect_in<crom::std_msgs::msg::Empty>("/typed");}), crom::Status::TypeMismatch);

  // A message larger than a fixed topic: refused with both sizes, nothing published.
  auto small = component.connect_out<String>("/small", crom::Options::with_capacity(16).as_fixed());
  auto input = component.connect_in<String>("/small");
  EXPECT_EQ(small.capacity(), 16u);
  try {
    small.set(text("this text does not fit in sixteen bytes"));
    FAIL();
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::TooLarge);
    EXPECT_NE(std::string(e.what()).find("16"), std::string::npos) << e.what();
  }
  EXPECT_EQ(input.get(), nullptr);
  EXPECT_EQ(small.set(text("fits")), 1u);
  EXPECT_EQ(input.get()->data, "fits");
  // Exactly the capacity fits: header 4 + length 4 + 7 characters + terminator.
  EXPECT_EQ(small.set(text("1234567")), 2u);
  EXPECT_EQ(status_of([&] {small.set(text("12345678"));}), crom::Status::TooLarge);

  // An elastic topic (the default) makes room instead, with no gap in the numbering.
  auto roomy = component.connect_out<String>("/roomy", crom::Options::with_capacity(16));
  auto roomy_input = component.connect_in<String>("/roomy");
  EXPECT_EQ(roomy.set(text("short")), 1u);
  const std::string long_text(5000, 'z');
  EXPECT_EQ(roomy.set(text(long_text)), 2u);
  EXPECT_GE(roomy.capacity(), 5000u);
  EXPECT_EQ(roomy_input.get()->data, long_text);

  // A message that cannot be encoded: nothing is published and the output keeps working.
  EXPECT_EQ(status_of([&] {out.set(text(std::string("a\0b", 3)));}), crom::Status::Message);
  EXPECT_EQ(out.set(text("fine")), 1u);

  // No reader place left.
  crom::Options one;
  one.max_readers = 1;
  auto narrow = component.connect_out<String>("/narrow", one);
  auto first = component.connect_in<String>("/narrow");
  EXPECT_EQ(status_of([&] {component.connect_in<String>("/narrow");}), crom::Status::Shm);
}

TEST(Api, a_message_that_cannot_be_decoded_is_reported_once)
{
  Domain domain;
  auto component = domain.component("node");
  auto input = component.connect_in<String>("/garbled");
  auto good = component.connect_out<String>("/garbled");
  good.set(text("fine"));
  ASSERT_NE(input.get(), nullptr);

  // Another writer of the same topic and type publishes bytes that are not a String,
  // straight through the C interface.
  crom_component_t * raw = nullptr;
  ASSERT_EQ(crom_component_create_in("raw", nullptr, 6, domain.dir().c_str(), &raw), CROM_OK);
  crom_out_t * bad = nullptr;
  ASSERT_EQ(crom_connect_out(raw, "/garbled", String::TYPE, nullptr, &bad), CROM_OK);
  const std::uint8_t garbage[] = {0x00, 0x01, 0x00, 0x00, 0xff, 0xff, 0xff, 0x7f, 'x'};
  ASSERT_EQ(crom_out_set(bad, garbage, sizeof(garbage), nullptr), CROM_OK);

  EXPECT_TRUE(input.updated());
  EXPECT_EQ(status_of([&] {input.get();}), crom::Status::Message);
  // Reported once: it counts as taken, and the value read before is still there.
  EXPECT_FALSE(input.updated());
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "fine");
  // In a drain, the good ones are delivered and the bad one is reported at the end.
  // A header and then too little for a String (the core refuses what has no CDR header).
  const std::uint8_t truncated[] = {0x00, 0x01, 0x00, 0x00, 0xff};
  ASSERT_EQ(crom_out_set(bad, truncated, sizeof(truncated), nullptr), CROM_OK);
  good.set(text("good again"));
  std::vector<std::string> seen;
  EXPECT_EQ(
    status_of([&] {input.drain([&](const String & m, const crom::SampleInfo &) {seen.push_back(m.data);});}),
    crom::Status::Message);
  EXPECT_EQ(seen, (std::vector<std::string>{"good again"}));
  EXPECT_EQ(input.get()->data, "good again");
  crom_out_destroy(bad);
  crom_component_destroy(raw);
}

// D-166: a value is accepted whole, or not at all; the core keeps what the input holds.
TEST(Api, a_stale_value_never_comes_back_and_a_value_keeps_its_own_expiry)
{
  Domain domain;
  auto component = domain.component("node");
  auto input = component.connect_in<String>("/cmd");
  auto out = component.connect_out<String>(
    "/cmd", crom::Options{}.with_valid_for(std::chrono::milliseconds(100)));
  crom_component_t * raw = nullptr;
  ASSERT_EQ(crom_component_create_in("raw", nullptr, 6, domain.dir().c_str(), &raw), CROM_OK);
  crom_out_t * bad = nullptr;
  ASSERT_EQ(crom_connect_out(raw, "/cmd", String::TYPE, nullptr, &bad), CROM_OK);
  const std::uint8_t garbage[] = {0x00, 0x01, 0x00, 0x00, 0xff, 0xff, 0xff, 0x7f, 'x'};
  // A, then garbage from a writer without validity: A kept until its own expiry.
  out.set(text("A"));
  ASSERT_NE(input.get(), nullptr);
  const auto first = input.info();
  ASSERT_EQ(crom_out_set(bad, garbage, sizeof(garbage), nullptr), CROM_OK);
  EXPECT_EQ(status_of([&] {input.get();}), crom::Status::Message);
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "A");
  EXPECT_EQ(input.info()->seq, first->seq);
  std::this_thread::sleep_for(std::chrono::milliseconds(160));
  EXPECT_EQ(input.get(), nullptr) << "A expires when its own writer said";
  // Expired, then garbage: never back.
  ASSERT_EQ(crom_out_set(bad, garbage, sizeof(garbage), nullptr), CROM_OK);
  EXPECT_EQ(status_of([&] {input.get();}), crom::Status::Message);
  EXPECT_EQ(input.get(), nullptr);
  // Ten bad ones, then a good one: accepted with its own number.
  for (int i = 0; i < 10; ++i) {
    ASSERT_EQ(crom_out_set(bad, garbage, sizeof(garbage), nullptr), CROM_OK);
    EXPECT_EQ(status_of([&] {input.get();}), crom::Status::Message);
  }
  out.set(text("C"));
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "C");
  EXPECT_EQ(input.info()->seq, 2u);
  ASSERT_TRUE(input.age().has_value());
  // Counted by the core, which keeps the state of the input (D-166).
  EXPECT_EQ(input.refused(), 12u);
  EXPECT_EQ(input.invalid_times(), 0u);
  crom_out_destroy(bad);
  crom_component_destroy(raw);
}

TEST(Api, a_drain_says_what_its_writer_lost_and_the_input_counts_it)
{
  // A loss is never silent (D-171): with the next message of its writer, and in lost().
  Domain domain;
  auto component = domain.component("node");
  crom::Options small = crom::Options::with_capacity(32).as_fixed();
  small.history = 4;
  auto out = component.connect_out<String>("/events", small);
  auto input = component.connect_in<String>("/events");
  out.set(text("m1"));
  std::vector<std::pair<std::uint64_t, std::uint64_t>> got;
  const auto collect = [&](const String &, const crom::SampleInfo & info) {
      got.emplace_back(info.seq, info.lost);
    };
  input.drain(collect);
  ASSERT_EQ(got, (std::vector<std::pair<std::uint64_t, std::uint64_t>>{{1, 0}}));
  for (int n = 2; n <= 31; ++n) {
    out.set(text("m" + std::to_string(n)));
  }
  got.clear();
  input.drain(collect);
  ASSERT_FALSE(got.empty());
  const std::uint64_t lost = got[0].second;
  EXPECT_GT(lost, 0u) << "the history keeps about four";
  EXPECT_EQ(got[0].first, 2 + lost);
  EXPECT_EQ(got.size() + lost, 30u);
  for (std::size_t i = 1; i < got.size(); ++i) {
    EXPECT_EQ(got[i].second, 0u);
  }
  EXPECT_EQ(input.lost(), lost);
}

TEST(Api, a_real_time_input_reads_an_elastic_writer_bounded_unless_it_asks_for_wait_free)
{
  // D-177: a real-time input reads a writer without help in a bounded number of tries; one
  // that asks for wait-free reads refuses it, and a fixed writer helps it.
  Domain domain;
  auto writer = domain.component("writer");
  auto elastic = writer.connect_out<String>("/elastic");
  elastic.set(text("grows"));
  const auto rt = crom::Schedule::every(5ms).handle_signals(false).max_cycles(3).realtime(crom::Realtime::IfPermitted);
  auto strict = domain.component("strict");
  EXPECT_FALSE(crom::Options().wait_free);
  auto wait_free = strict.connect_in<String>("/elastic", crom::Options().as_wait_free());
  EXPECT_EQ(
    status_of([&] {strict.run(rt, crom::Inputs(wait_free), [](crom::Cycle &) {});}), crom::Status::Argument);
  auto bounded = domain.component("bounded");
  auto input = bounded.connect_in<String>("/elastic");
  std::string seen;
  bounded.run(rt, crom::Inputs(input), [&](crom::Cycle &) {seen = input.get()->data;});
  EXPECT_EQ(seen, "grows");
  EXPECT_EQ(input.busy(), 0u);
  // A TF broadcaster made fixed is read wait-free.
  auto told = writer.tf_broadcaster(crom::Options::with_capacity(2048).as_fixed());
  told.send("odom", "base", crom::Time::from_nanoseconds(1), crom::Transform::from_translation(1.0, 0.0, 0.0));
  auto controller = domain.component("controller");
  auto tf_in = controller.connect_in_generic("/tf", "tf2_msgs/msg/TFMessage", crom::Options().as_wait_free());
  bool got = false;
  controller.run(
    rt, crom::Inputs(tf_in), [&](crom::Cycle &) {
      tf_in.drain([&](const std::uint8_t *, std::size_t, const crom::SampleInfo &) {got = true;});
    });
  EXPECT_TRUE(got);
  EXPECT_EQ(tf_in.busy(), 0u);
}

TEST(Api, a_client_that_calls_faster_than_its_server_takes_is_told)
{
  // The requests its history overwrote before the server took them (D-171).
  using crom::example_interfaces::srv::AddTwoInts;
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve<AddTwoInts>("/add");
  crom::Options keep;
  keep.history = 4;
  auto client = node.client<AddTwoInts>("/add", keep);
  const auto add = [](const AddTwoInts::Request & r) {
      AddTwoInts::Response response;
      response.sum = r.a + r.b;
      return response;
    };
  EXPECT_EQ(server.serve(add), 0u);
  ASSERT_TRUE(client.server_ready());
  for (std::int64_t n = 1; n <= 40; ++n) {
    AddTwoInts::Request request;
    request.a = n;
    client.call(request);
  }
  const std::uint64_t served = server.serve(add);
  const std::uint64_t lost = server.lost();
  EXPECT_GT(lost, 0u);
  EXPECT_EQ(served + lost, 40u);
  EXPECT_EQ(status_of([&] {client.take();}), crom::Status::Lost);
  std::vector<std::uint64_t> kept;
  while (auto answer = client.take()) {
    EXPECT_EQ(answer->second.sum, static_cast<std::int64_t>(answer->first));
    kept.push_back(answer->first);
  }
  ASSERT_EQ(kept.size(), served);
  EXPECT_EQ(kept.front(), lost + 1);
  EXPECT_EQ(kept.back(), 40u);
  EXPECT_EQ(client.lost(), lost);
}

TEST(Run, a_cycle_with_a_freshness_contract_does_not_run_on_what_cannot_be_decoded)
{
  // The core checks the sample against its type before the cycle accepts it (D-166).
  Domain domain;
  auto component = domain.component("node");
  auto out = component.connect_out<String>("/s");
  auto input = component.connect_in<String>("/s");
  input.set_max_age(50ms);
  crom_component_t * raw = nullptr;
  ASSERT_EQ(crom_component_create_in("raw", nullptr, 6, domain.dir().c_str(), &raw), CROM_OK);
  crom_out_t * bad = nullptr;
  ASSERT_EQ(crom_connect_out(raw, "/s", String::TYPE, nullptr, &bad), CROM_OK);
  const std::uint8_t garbage[] = {0x00, 0x01, 0x00, 0x00};
  ASSERT_EQ(crom_out_set(bad, garbage, sizeof(garbage), nullptr), CROM_OK);
  int ran = 0;
  auto report = component.run(
    crom::Schedule::every(1ms).handle_signals(false).max_cycles(2), crom::Inputs(input),
    [&](crom::Cycle &) {++ran;});
  EXPECT_EQ(ran, 0);
  EXPECT_EQ(report.held, 2u);
  EXPECT_EQ(input.refused(), 1u);
  out.set(text("good"));
  std::string seen;
  component.run(
    crom::Schedule::every(1ms).handle_signals(false).max_cycles(1), crom::Inputs(input),
    [&](crom::Cycle &) {seen = input.get()->data;});
  EXPECT_EQ(seen, "good");
  crom_out_destroy(bad);
  crom_component_destroy(raw);
}

TEST(Api, a_stamp_from_the_future_has_no_age_and_is_counted)
{
  // TIME-01: a stamp 10 s ahead is invalid time, kept as a value, never fresh (D-166).
  Domain domain;
  ASSERT_EQ(setenv("CROM_FAULTS", "1", 1), 0);
  auto component = domain.component("node");
  auto out = component.connect_out<String>("/f");
  auto input = component.connect_in<String>("/f");
  const std::string fault = "CROM_SHM_DIR=" + domain.dir() + " ROS_DOMAIN_ID=6 crom fault /f stamp +10s > /dev/null";
  ASSERT_EQ(std::system(fault.c_str()), 0);
  out.set(text("future"));
  EXPECT_EQ(input.get_fresh(std::chrono::seconds(1)), nullptr);
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "future");
  EXPECT_FALSE(input.age().has_value());
  EXPECT_EQ(input.invalid_times(), 1u);
  unsetenv("CROM_FAULTS");
}

TEST(Api, take_drain_and_remap_leave_get_with_what_was_accepted)
{
  Domain domain;
  auto component = domain.component("node");
  crom::Options kept;
  kept.history = 4;
  auto out = component.connect_out<String>("/cmd", kept);
  auto input = component.connect_in<String>("/cmd");
  out.set(text("A"));
  ASSERT_NE(input.get(), nullptr);
  out.set(text("B"));
  out.set(text("C"));
  std::vector<std::pair<std::string, std::uint64_t>> drained;
  input.drain([&](const String & m, const crom::SampleInfo & i) {drained.emplace_back(m.data, i.seq);});
  // A drain brings every message of the history once, also what get read.
  EXPECT_EQ(drained, (std::vector<std::pair<std::string, std::uint64_t>>{{"A", 1}, {"B", 2}, {"C", 3}}));
  ASSERT_NE(input.get(), nullptr);
  EXPECT_EQ(input.get()->data, "C");
  EXPECT_EQ(input.info()->seq, 3u);
  input.remap("/empty");
  EXPECT_EQ(input.get(), nullptr);
  EXPECT_FALSE(input.info().has_value());
  EXPECT_EQ(input.topic(), "/empty");
}

TEST(Api, a_duration_the_core_refuses)
{
  // I20: the core judges every duration; a negative one is an error, never "none".
  Domain domain;
  auto component = domain.component("node");
  EXPECT_EQ(status_of([&] {
      component.connect_out<String>("/neg", crom::Options{}.with_valid_for(std::chrono::milliseconds(-1)));
    }), crom::Status::Argument);
  auto input = component.connect_in<String>("/neg");
  EXPECT_EQ(status_of([&] {input.set_max_age(std::chrono::milliseconds(-1));}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {input.get_fresh(std::chrono::milliseconds(-1));}), crom::Status::Argument);
}

TEST(Api, generated_messages)
{
  // Defaults written in the definitions.
  crom::geometry_msgs::msg::PoseWithCovariance pose;
  EXPECT_EQ(pose.pose.orientation.w, 1.0);
  EXPECT_EQ(pose.pose.orientation.x, 0.0);
  EXPECT_EQ(pose.covariance.size(), 36u);
  EXPECT_EQ(pose.covariance[35], 0.0);
  // Constants, names and identity.
  EXPECT_EQ(crom::sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX, -1);
  EXPECT_STREQ(crom::sensor_msgs::msg::Image::TYPE, "sensor_msgs/msg/Image");
  EXPECT_EQ(std::string(crom::sensor_msgs::msg::Image::TYPE_HASH).rfind("RIHS01_", 0), 0u);
  // Comparison.
  crom::geometry_msgs::msg::PoseWithCovariance same = pose;
  EXPECT_TRUE(pose == same);
  same.covariance[7] = 0.5;
  EXPECT_TRUE(pose != same);
  EXPECT_TRUE(crom::std_msgs::msg::Empty() == crom::std_msgs::msg::Empty());

  // Bounds are enforced when writing and when reading.
  crom::rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.floating_point_range.resize(2);
  try {
    crom::cdr::encode(descriptor);
    FAIL();
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Message);
    EXPECT_NE(std::string(e.what()).find("floating_point_range"), std::string::npos) << e.what();
  }
  descriptor.floating_point_range.resize(1);
  const auto bytes = crom::cdr::encode(descriptor);
  EXPECT_TRUE(crom::cdr::decode<crom::rcl_interfaces::msg::ParameterDescriptor>(bytes.data(), bytes.size()) == descriptor);
}

TEST(Api, images_travel_whole)
{
  Domain domain;
  auto component = domain.component("camera");
  const auto options = crom::Options::with_capacity(4 * 1024 * 1024);
  auto out = component.connect_out<crom::sensor_msgs::msg::Image>("/image", options);
  auto input = component.connect_in<crom::sensor_msgs::msg::Image>("/image", options);
  crom::sensor_msgs::msg::Image image;
  image.header.frame_id = "camera";
  image.header.stamp.sec = 12;
  image.height = 720;
  image.width = 1280;
  image.encoding = "rgb8";
  image.step = 1280 * 3;
  image.data.resize(720 * 1280 * 3);
  for (std::size_t i = 0; i < image.data.size(); ++i) {
    image.data[i] = static_cast<std::uint8_t>(i * 31);
  }
  for (int round = 0; round < 5; ++round) {
    image.header.stamp.nanosec = static_cast<std::uint32_t>(round);
    EXPECT_EQ(out.set(image), static_cast<std::uint64_t>(round + 1));
    const crom::sensor_msgs::msg::Image * got = input.get();
    ASSERT_NE(got, nullptr);
    EXPECT_TRUE(*got == image);
  }
  // One byte more than the topic takes is refused.
  auto exact = component.connect_out<crom::sensor_msgs::msg::Image>(
    "/exact", crom::Options::with_capacity(crom::cdr::encode(image).size() - 1).as_fixed());
  EXPECT_EQ(status_of([&] {exact.set(image);}), crom::Status::TooLarge);
}

// D-128: a view reads in place; strings and byte buffers borrow from the shared memory.
TEST(Api, views_read_in_place)
{
  using Image = crom::sensor_msgs::msg::Image;
  static_assert(
    std::is_same<crom::geometry_msgs::msg::PoseWithCovariance::View,
    crom::geometry_msgs::msg::PoseWithCovariance>::value, "nothing to borrow: the type itself");
  static_assert(std::is_same<decltype(Image::View{}.data), crom::cdr::Bytes>::value, "bytes borrowed");
  static_assert(std::is_same<decltype(Image::View{}.encoding), std::string_view>::value, "text borrowed");
  Domain domain;
  auto component = domain.component("camera");
  auto out = component.connect_out<Image>("/image");
  auto input = component.connect_in<Image>("/image");
  EXPECT_FALSE(input.view().has_value()) << "nothing written";
  Image image;
  image.header.frame_id = "camera";
  image.height = 480;
  image.width = 640;
  image.encoding = "rgb8";
  image.step = 640 * 3;
  image.data.resize(480 * 640 * 3);
  for (std::size_t i = 0; i < image.data.size(); ++i) {
    image.data[i] = static_cast<std::uint8_t>(i * 7);
  }
  out.set(image);
  const auto view = input.view();
  ASSERT_TRUE(view.has_value());
  EXPECT_EQ(view->header.frame_id, "camera");
  EXPECT_EQ(view->encoding, "rgb8");
  EXPECT_EQ(view->width, 640u);
  ASSERT_EQ(view->data.size(), image.data.size());
  EXPECT_EQ(view->data.to_vector(), image.data);
  EXPECT_NE(view->data.data(), image.data.data()) << "read where it is, not from the writer's copy";
  // A view is a reading, as get() is: nothing new after it; read again, the same bytes.
  EXPECT_FALSE(input.updated());
  EXPECT_EQ(input.view()->data.to_vector(), image.data) << "the same bytes, read again";

  // Empty buffers and texts, and a type with nothing to borrow.
  out.set(Image{});
  EXPECT_TRUE(input.view()->data.empty());
  EXPECT_TRUE(input.view()->encoding.empty());
  auto pose_out = component.connect_out<crom::geometry_msgs::msg::PoseWithCovariance>("/pose");
  auto pose_in = component.connect_in<crom::geometry_msgs::msg::PoseWithCovariance>("/pose");
  crom::geometry_msgs::msg::PoseWithCovariance pose;
  pose.pose.position.x = 1.5;
  pose.covariance[35] = 0.25;
  pose_out.set(pose);
  EXPECT_TRUE(*pose_in.view() == pose);

  // Inside a step: the picture of when the cycle began, whatever is written meanwhile.
  image.encoding = "mono8";
  out.set(image);
  std::vector<std::string> seen;
  component.run(
    crom::Schedule::every(5ms).handle_signals(false).max_cycles(3), crom::Inputs(input),
    [&](crom::Cycle & cycle) {
      // A view lasts until the next call on the input: what is kept is copied.
      const std::string before(input.view()->encoding);
      image.encoding = "cycle " + std::to_string(cycle.number());
      out.set(image);
      EXPECT_EQ(input.view()->encoding, before);
      seen.push_back(before);
    });
  EXPECT_EQ(seen, (std::vector<std::string>{"mono8", "cycle 1", "cycle 2"}));
}

// D-125: what the commands of crom say, as their --json says it, and what cannot be asked.
TEST(Api, the_answers_of_crom_are_given_as_their_json)
{
  Domain domain;
  auto component = domain.component("asker");
  auto out = component.connect_out<String>("/chatter");
  out.set(text("hi"));
  const std::string topics = component.system_view("topic list");
  EXPECT_NE(topics.find("\"/chatter\""), std::string::npos) << topics;
  EXPECT_NE(topics.find("\"version\""), std::string::npos) << topics;
  EXPECT_NE(component.system_view("topic info", "/chatter").find("std_msgs/msg/String"), std::string::npos);
  EXPECT_NE(component.system_view("ps").find("\"/asker\""), std::string::npos);
  EXPECT_EQ(status_of([&] {component.system_view("tops");}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {component.system_view("topic info");}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {component.system_view("ps", "x");}), crom::Status::Argument);
  auto watch = component.system_watch();
  for (int i = 0; i < 2; ++i) {
    out.set(text("again"));
    EXPECT_NE(watch.look().find("\"version\""), std::string::npos);
  }
  // The map, look after look (D-149): boxes and links, with their rates.
  auto map = component.system_watch();
  for (bool all : {false, true}) {
    const auto said = map.graph(all);
    EXPECT_NE(said.find("\"boxes\""), std::string::npos) << said;
    EXPECT_NE(said.find("\"/asker\""), std::string::npos) << said;
  }
  // What it costs, look after look (D-154): rates only from the second look.
  auto used = component.system_watch();
  const auto first = used.usage();
  EXPECT_NE(first.find("\"interval\":null"), std::string::npos) << first;
  const auto second = used.usage();
  EXPECT_NE(second.find("\"machines\""), std::string::npos) << second;
  EXPECT_NE(second.find("\"local\":true"), std::string::npos) << second;
}

TEST(Api, objects_outlive_their_component)
{
  Domain domain;
  std::optional<crom::Out<String>> out;
  std::optional<crom::In<String>> input;
  {
    auto component = domain.component("node");
    out.emplace(component.connect_out<String>("/t"));
    input.emplace(component.connect_in<String>("/t"));
  }
  crom::Out<String> other = std::move(*out);
  EXPECT_EQ(other.set(text("still here")), 1u);
  crom::In<String> reader = std::move(*input);
  ASSERT_NE(reader.get(), nullptr);
  EXPECT_EQ(reader.get()->data, "still here");
  out.reset();
  input.reset();
  EXPECT_EQ(domain.slots(), 1u);
}

TEST(Api, a_writer_and_a_reader_in_other_threads)
{
  Domain domain;
  const std::uint64_t samples = 3000;
  std::thread writer(
    [&] {
      auto component = domain.component("writer");
      auto out = component.connect_out<String>("/load");
      for (std::uint64_t n = 1; n <= samples; ++n) {
        out.set(text(std::to_string(n)));
      }
      std::this_thread::sleep_for(500ms);
    });
  auto component = domain.component("reader");
  auto input = component.connect_in<String>("/load");
  std::uint64_t last = 0;
  const auto deadline = std::chrono::steady_clock::now() + 30s;
  while (last < samples) {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "stuck at " << last;
    input.wait(50ms);
    if (input.updated()) {
      const std::uint64_t value = std::stoull(input.get()->data);
      ASSERT_GT(value, last);
      ASSERT_EQ(value, input.info()->seq);
      last = value;
    }
  }
  writer.join();
}

TEST(Api, rate)
{
  crom::Rate rate(200.0);
  EXPECT_EQ(rate.period(), 5ms);
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 10; ++i) {
    rate.sleep();
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, 45ms);
  EXPECT_LT(elapsed, 2s);
  EXPECT_EQ(rate.missed(), 0u);
  // Work longer than the period: the ticks that passed are counted, not caught up in a burst.
  std::this_thread::sleep_for(22ms);
  rate.sleep();
  EXPECT_GE(rate.missed(), 4u);
  EXPECT_EQ(crom::Rate(4ms).period(), 4ms);
  for (double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 1e12}) {
    EXPECT_EQ(status_of([&] {crom::Rate r(bad);}), crom::Status::Argument) << bad;
  }
  EXPECT_EQ(status_of([] {crom::Rate r(0ns);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Rate r(-1ms);}), crom::Status::Argument);
}

crom::Schedule every(std::chrono::nanoseconds period)
{
  // Signals are left alone: the tests of this program run in one process.
  return crom::Schedule::every(period).handle_signals(false);
}

TEST(Run, schedules_that_make_no_sense_are_refused)
{
  for (double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 1e12, 1e-9}) {
    EXPECT_EQ(status_of([&] {crom::Schedule::hz(bad);}), crom::Status::Argument) << bad;
  }
  EXPECT_EQ(status_of([] {crom::Schedule::every(0ns);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Schedule::every(-1ms);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Schedule::every(25h);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Schedule::every(1ms).deadline(0ns);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Schedule::every(1ms).max_cycles(0);}), crom::Status::Argument);
  EXPECT_EQ(crom::Schedule::hz(100.0).period(), 10ms);
  EXPECT_EQ(crom::Schedule::every(24h).period(), 24h);
}

TEST(Run, the_step_runs_at_the_rate_on_a_picture_of_its_inputs)
{
  Domain domain;
  auto component = domain.component("node");
  auto out = component.connect_out<String>("/t");
  auto input = component.connect_in<String>("/t");
  auto other = component.connect_in<String>("/other");
  out.set(text("zero"));
  std::vector<std::string> seen;
  std::vector<std::uint64_t> numbers;
  const auto start = std::chrono::steady_clock::now();
  const auto report = component.run(
    every(5ms).max_cycles(20), crom::Inputs(input, other), [&](crom::Cycle & cycle) {
      numbers.push_back(cycle.number());
      const bool fresh = input.updated();
      const std::string before = input.get()->data;
      const crom::Time now = cycle.now();
      // What is published during the step is for the next cycle.
      out.set(text("from " + std::to_string(cycle.number())));
      EXPECT_EQ(input.get()->data, before);
      EXPECT_EQ(other.get(), nullptr);
      EXPECT_FALSE(other.updated());
      EXPECT_TRUE(fresh);
      EXPECT_EQ(cycle.now(), now);
      EXPECT_GE(cycle.late(), 0ns);
      seen.push_back(before);
    });
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, 95ms);
  EXPECT_LT(elapsed, 2s);
  ASSERT_EQ(seen.size(), 20u);
  EXPECT_EQ(seen[0], "zero");
  EXPECT_EQ(seen[1], "from 1");
  EXPECT_EQ(seen[19], "from 19");
  EXPECT_EQ(numbers.front(), 1u);
  EXPECT_EQ(numbers.back(), 20u);
  EXPECT_EQ(report.stop, crom::Stop::MaxCycles);
  EXPECT_EQ(report.steps, 20u);
  EXPECT_EQ(report.held, 0u);
  EXPECT_GT(report.max_step, 0ns);
  // Outside a cycle the input follows its topic again.
  EXPECT_TRUE(input.updated());
  EXPECT_EQ(input.get()->data, "from 20");
}

TEST(Run, a_step_never_sees_an_input_that_breaks_its_contract)
{
  Domain domain;
  auto component = domain.component("node");
  auto out = component.connect_out<String>("/sensor");
  auto input = component.connect_in<String>("/sensor");
  EXPECT_FALSE(input.max_age().has_value());
  input.set_max_age(30ms);
  EXPECT_EQ(input.max_age(), std::optional<std::chrono::nanoseconds>(30ms));
  EXPECT_EQ(status_of([&] {input.set_max_age(-1ms);}), crom::Status::Argument);
  EXPECT_EQ(input.max_age(), std::optional<std::chrono::nanoseconds>(30ms));

  int ran = 0;
  auto report = component.run(every(2ms).max_cycles(5), crom::Inputs(input), [&](crom::Cycle &) {++ran;});
  EXPECT_EQ(ran, 0);
  EXPECT_EQ(report.steps, 0u);
  EXPECT_EQ(report.held, 5u);
  // A broken contract is never a cycle given to the life cycle (D-182).
  EXPECT_EQ(report.withheld, 0u);

  out.set(text("reading"));
  const auto published = std::chrono::steady_clock::now();
  report = component.run(
    every(5ms).max_cycles(20), crom::Inputs(input), [&](crom::Cycle &) {
      EXPECT_LT(std::chrono::steady_clock::now() - published, 60ms) << "a stale value reached the step";
      EXPECT_EQ(input.get()->data, "reading");
    });
  EXPECT_GE(report.steps, 3u);
  EXPECT_GE(report.held, 10u);
  EXPECT_EQ(report.steps + report.held, 20u);

  input.set_max_age(std::nullopt);
  report = component.run(every(1ms).max_cycles(2), crom::Inputs(input), [](crom::Cycle &) {});
  EXPECT_EQ(report.steps, 2u);
}

TEST(Run, stopping_deadlines_and_exceptions)
{
  Domain domain;
  auto component = domain.component("node");
  auto out = component.connect_out<String>("/t");
  auto input = component.connect_in<String>("/t");
  auto report = component.run(
    every(20ms).deadline(5ms).budget(2ms), crom::Inputs(), [&](crom::Cycle & cycle) {
      // The time of the system never starts again by itself.
      EXPECT_FALSE(cycle.time_reset());
      if (cycle.number() == 2) {
        std::this_thread::sleep_for(50ms);
      }
      if (cycle.number() == 3) {
        cycle.stop();
      }
    });
  EXPECT_EQ(report.stop, crom::Stop::Step);
  EXPECT_EQ(report.steps, 3u);
  EXPECT_EQ(report.skipped, 1u);
  EXPECT_EQ(report.deadline_misses, 2u);
  // Over its budget of 2 ms: the long step; a short one too when a busy machine holds it.
  EXPECT_GE(report.budget_overruns, 1u);
  EXPECT_LE(report.budget_overruns, 3u);
  EXPECT_GE(report.max_step, 50ms);
  EXPECT_GE(report.max_late, 5ms);
  // A budget of zero, or over the deadline, makes no sense.
  EXPECT_THROW(every(20ms).budget(0ms), crom::Error);
  EXPECT_THROW(every(20ms).deadline(5ms).budget(6ms), crom::Error);
  // A step that goes on too long: after when, more than zero.
  EXPECT_THROW(every(20ms).on_stuck(0ms, crom::Stuck::Exit), crom::Error);
  EXPECT_NO_THROW(every(20ms).on_stuck(2s, crom::Stuck::Exit));

  // An exception of the step leaves run(), and the input is not left with the picture.
  out.set(text("one"));
  int steps = 0;
  EXPECT_THROW(
    component.run(
      every(1ms), crom::Inputs(input), [&](crom::Cycle &) {
        ++steps;
        input.get();
        throw std::runtime_error("the step failed");
      }),
    std::runtime_error);
  EXPECT_EQ(steps, 1);
  out.set(text("two"));
  EXPECT_TRUE(input.updated());
  EXPECT_EQ(input.get()->data, "two");

  // A message that cannot be decoded is an error of the cycle that reads it.
  auto bad = component.connect_out<crom::std_msgs::msg::Empty>("/bad");
  auto reader = component.connect_in<String>("/other");
  (void)bad;
  report = component.run(every(1ms).max_cycles(2), crom::Inputs(reader), [&](crom::Cycle &) {reader.get();});
  EXPECT_EQ(report.steps, 2u);
}

TEST(Run, stretches_of_a_step_with_a_name)
{
  Domain domain;
  auto component = domain.component("node");
  int steps = 0;
  const auto report = component.run(
    every(1ms).max_cycles(3), crom::Inputs(), [&](crom::Cycle & cycle) {
      {
        auto outer = cycle.span("plan");
        auto inner = cycle.span(std::string(200, 'x'));
        auto moved = std::move(inner);
      }
      EXPECT_EQ(status_of([&] {auto bad = cycle.span("");}), crom::Status::Argument);
      EXPECT_EQ(status_of([&] {auto bad = cycle.span(std::string("a\0b", 3));}), crom::Status::Argument);
      ++steps;
    });
  EXPECT_EQ(steps, 3);
  EXPECT_EQ(report.steps, 3u);
}

TEST(Run, spans_named_by_a_literal_or_a_span_name_copy_nothing_and_move)
{
  // A name made at run time, checked once, outside the cycles.
  const crom::SpanName planner(std::string("planner.") + std::string(100, 'p'));
  EXPECT_EQ(planner.str().size(), 108u);
  EXPECT_EQ(status_of([] {crom::SpanName bad("");}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::SpanName bad(std::string("a\0b", 3));}), crom::Status::Argument);

  Domain domain;
  auto component = domain.component("node");
  int steps = 0;
  const auto report = component.run(
    every(1ms).max_cycles(3), crom::Inputs(), [&](crom::Cycle & cycle) {
      {
        auto literal = cycle.span("update_rt");
        auto named = cycle.span(planner);
        auto owned = cycle.span(std::string("short"));
        // Moved, each one keeps its name: the owned one, short enough to live inside the
        // string, too.
        EXPECT_EQ(named.name(), planner.str().c_str()) << "the very name: not a copy";
        auto literal_moved = std::move(literal);
        auto named_moved = std::move(named);
        auto owned_moved = std::move(owned);
        auto twice = std::move(owned_moved);
        EXPECT_STREQ(literal_moved.name(), "update_rt");
        EXPECT_EQ(named_moved.name(), planner.str().c_str());
        EXPECT_STREQ(twice.name(), "short");
        auto long_owned = cycle.span(std::string(200, 'x'));
        auto long_moved = std::move(long_owned);
        EXPECT_EQ(std::string(long_moved.name()), std::string(200, 'x'));
      }
      EXPECT_EQ(status_of([&] {auto bad = cycle.span("a\0b");}), crom::Status::Argument);
      ++steps;
    });
  EXPECT_EQ(steps, 3);
  EXPECT_EQ(report.steps, 3u);
}

TEST(Run, a_sequence_runs_its_components_in_order_on_fresh_pictures)
{
  Domain domain;
  auto sensor = domain.component("sensor");
  auto filter = domain.component("filter");
  auto control = domain.component("control");
  auto raw = sensor.connect_out<String>("/raw");
  auto raw_in = filter.connect_in<String>("/raw");
  auto filtered = filter.connect_out<String>("/filtered");
  auto filtered_in = control.connect_in<String>("/filtered");
  auto starving = control.connect_in<String>("/nobody");
  starving.set_max_age(1s);
  std::vector<std::pair<std::uint64_t, std::string>> seen;
  std::vector<std::string> order;
  int starved = 0;

  crom::Sequence sequence;
  sequence.add(sensor, crom::Inputs(), [&](crom::Cycle & cycle) {
      order.push_back("sensor");
      raw.set(text(std::to_string(cycle.number())));
    });
  sequence.add(filter, crom::Inputs(raw_in), [&](crom::Cycle &) {
      order.push_back("filter");
      filtered.set(*raw_in.get());
    });
  sequence.add(control, crom::Inputs(filtered_in), [&](crom::Cycle & cycle) {
      order.push_back("control");
      seen.emplace_back(cycle.number(), filtered_in.get()->data);
      if (cycle.number() == 4) {
        cycle.stop();
      }
    });
  // A component twice in one sequence: the second time, in cycles with a name.
  sequence.add(control, crom::Inputs(starving), [&](crom::Cycle &) {++starved;}).cycle("starving");
  EXPECT_EQ(sequence.size(), 4u);
  const auto report = sequence.run(every(2ms));
  // What the sensor reads in a cycle reaches the controller in it.
  ASSERT_EQ(seen.size(), 4u);
  for (std::size_t i = 0; i < seen.size(); ++i) {
    EXPECT_EQ(seen[i].first, i + 1);
    EXPECT_EQ(seen[i].second, std::to_string(i + 1));
  }
  ASSERT_EQ(order.size(), 12u);
  EXPECT_EQ(order[0], "sensor");
  EXPECT_EQ(order[1], "filter");
  EXPECT_EQ(order[2], "control");
  // The cycle in which a step asks to stop is finished by everyone.
  EXPECT_EQ(report.whole.stop, crom::Stop::Step);
  EXPECT_EQ(report.whole.steps, 4u);
  ASSERT_EQ(report.stages.size(), 4u);
  EXPECT_EQ(report.stages[0].steps, 4u);
  EXPECT_EQ(report.stages[2].steps, 4u);
  EXPECT_EQ(report.stages[3].steps, 0u);
  EXPECT_EQ(report.stages[3].held, 4u);
  EXPECT_EQ(starved, 0);

  // An exception of a step leaves run(); who comes after it does not run that cycle.
  std::vector<std::string> ran;
  crom::Sequence failing;
  failing.add(sensor, crom::Inputs(), [&](crom::Cycle &) {ran.push_back("first");});
  failing.add(filter, crom::Inputs(raw_in), [&](crom::Cycle &) {throw std::runtime_error("the step failed");});
  failing.add(control, crom::Inputs(), [&](crom::Cycle &) {ran.push_back("last");});
  EXPECT_THROW(failing.run(every(1ms)), std::runtime_error);
  EXPECT_EQ(ran, std::vector<std::string>{"first"});
  raw.set(text("after"));
  EXPECT_TRUE(raw_in.updated());
  EXPECT_EQ(raw_in.get()->data, "after");

  // A sequence with nothing in it keeps its rate and ends like any other.
  crom::Sequence empty;
  const auto nothing = empty.run(every(1ms).max_cycles(3));
  EXPECT_EQ(nothing.whole.steps, 3u);
  EXPECT_TRUE(nothing.stages.empty());
}

TEST(Run, a_component_that_reads_no_inputs_says_none)
{
  // No crom::Inputs() to write when there are none (D-136): run, run_as, a sequence, a chain
  // and an activity.
  Domain domain;
  auto component = domain.component("plain");
  std::uint64_t steps = 0;
  EXPECT_EQ(component.run(every(1ms).max_cycles(3), [&](crom::Cycle &) {++steps;}).steps, 3u);
  std::vector<crom::Transition> told;
  component.set_on_transition([&](crom::Transition t) {told.push_back(t); return true;});
  const auto managed = component.run(every(1ms).max_cycles(2), [&](crom::Cycle &) {++steps;});
  EXPECT_EQ(managed.steps, 2u);
  EXPECT_EQ(steps, 5u);
  auto other = domain.component("other");
  crom::Sequence sequence;
  sequence.add(component, [&](crom::Cycle &) {++steps;});
  sequence.add(other, [&](crom::Cycle &) {++steps;}, [](crom::Transition) {return true;});
  EXPECT_EQ(sequence.size(), 2u);
}

TEST(Run, the_activities_of_a_component_have_a_name_and_follow_its_life_cycle)
{
  // A second way a component runs is an activity (D-161): its thread is CROM's.
  Domain domain;
  auto component = domain.component("robot");
  std::atomic<std::uint64_t> fast{0}, slow{0};
  component.activity("fast", every(1ms), [&] {++fast;});
  component.activity("slow", every(5ms).max_cycles(10), [&] {++slow;});
  const auto reports = crom::run(component);
  ASSERT_EQ(reports.activities.size(), 2u);
  EXPECT_EQ(reports.activities[1].steps, 10u);
  EXPECT_EQ(reports.activities[0].stop, crom::Stop::Together);
  EXPECT_GE(fast.load(), 3 * slow.load());

  // Names a person can type, and one activity with each name at a time.
  for (const char * bad : {"", "two words", "a:b", "a/b"}) {
    EXPECT_EQ(status_of([&] {component.activity(bad, every(1ms), [] {});}), crom::Status::Argument) << bad;
  }
  auto again = component.activity("again", every(1ms), [] {});
  EXPECT_EQ(status_of([&] {component.activity("again", every(1ms), [] {});}), crom::Status::Argument);

  // An activity takes in, when its cycle begins, its own buffer and the component's (tf()):
  // nothing to update by hand.
  auto told = domain.component("teller").tf_broadcaster();
  auto main_tf = component.tf();
  auto own_tf = component.tf("frames");
  told.send("odom", "base", crom::Time::from_nanoseconds(1'000'000'000), crom::Transform::from_translation(1.0, 0.0, 0.0));
  bool seen = false;
  component.activity(
    "frames", every(1ms).max_cycles(3), [&] {
      seen = seen || (own_tf.latest("odom", "base") && main_tf.latest("odom", "base"));
    });
  crom::run(component);
  EXPECT_TRUE(seen);
  EXPECT_EQ(status_of([&] {component.tf("");}), crom::Status::Argument);
}

TEST(Run, a_stage_goes_at_a_rate_of_its_own)
{
  // Exact while the sequence itself loses no cycle: a run that did is tried again.
  bool clean = false;
  for (int attempt = 0; attempt < 10 && !clean; ++attempt) {
    Domain domain;
    auto every_cycle = domain.component("every");
    auto third = domain.component("third");
    auto uneven = domain.component("uneven");
    std::uint64_t now = 0;
    std::vector<std::uint64_t> thirds, unevens;
    crom::Sequence sequence;
    sequence.add(every_cycle, crom::Inputs(), [&](crom::Cycle & cycle) {now = cycle.number();});
    sequence.add(third, crom::Inputs(), [&](crom::Cycle &) {thirds.push_back(now);}).hz(1000.0 / 30.0);
    sequence.add(uneven, crom::Inputs(), [&](crom::Cycle &) {unevens.push_back(now);}).every(25ms);
    const auto report = sequence.run(every(10ms).max_cycles(12));
    ASSERT_EQ(report.stages.size(), 3u);
    EXPECT_EQ(report.stages[0].steps, 12u);
    // Never more often than its rate, and never held for it.
    EXPECT_LE(thirds.size(), 4u);
    EXPECT_LE(unevens.size(), 5u);
    EXPECT_EQ(report.stages[1].held + report.stages[2].held, 0u);
    if (report.whole.skipped == 0) {
      clean = true;
      EXPECT_EQ(thirds, (std::vector<std::uint64_t>{1, 4, 7, 10}));
      // Every 25 ms in cycles of 10: at 0, 30 (for 25), 50, 80 (for 75), 100.
      EXPECT_EQ(unevens, (std::vector<std::uint64_t>{1, 4, 6, 9, 11}));
      EXPECT_EQ(report.stages[1].skipped + report.stages[2].skipped, 0u);
    }
  }
  EXPECT_TRUE(clean) << "the sequence lost cycles in every one of ten runs";

  // What makes no sense is refused: when it is said, or when the sequence starts.
  Domain domain;
  auto component = domain.component("node");
  crom::Sequence sequence;
  auto & stage = sequence.add(component, crom::Inputs(), [](crom::Cycle &) {});
  EXPECT_EQ(status_of([&] {stage.hz(0.0);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {stage.every(0ms);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {stage.deadline(0ms);}), crom::Status::Argument);
  stage.every(5ms);
  EXPECT_EQ(status_of([&] {sequence.run(every(10ms).max_cycles(1));}), crom::Status::Argument);
  // Nothing of what was refused is left.
  stage.every(20ms).deadline(15ms);
  EXPECT_EQ(sequence.run(every(10ms).max_cycles(4)).stages[0].steps, 2u);
}

TEST(Run, a_stage_runs_its_code_for_its_transitions)
{
  Domain domain;
  auto a = domain.component("a");
  auto b = domain.component("b");
  auto c = domain.component("c");
  std::vector<std::string> log;
  const auto name = [](crom::Transition transition) -> std::string {
      return transition == crom::Transition::Configure ? "configure" :
             transition == crom::Transition::Activate ? "activate" : "other";
    };
  int b_steps = 0, c_steps = 0;
  crom::Sequence sequence;
  sequence.add(
    a, crom::Inputs(), [&](crom::Cycle & cycle) {
      if (cycle.number() == 1) {
        log.push_back("a step");
      }
    },
    [&](crom::Transition transition) {log.push_back("a " + name(transition)); return true;});
  // One that does not want to work.
  sequence.add(
    b, crom::Inputs(), [&](crom::Cycle &) {++b_steps;},
    [&](crom::Transition transition) {
      log.push_back("b " + name(transition));
      return transition != crom::Transition::Activate;
    });
  // One that starts further back than the others, without code for its transitions.
  sequence.add(c, crom::Inputs(), [&](crom::Cycle &) {++c_steps;}).start_in(crom::State::Inactive);
  const auto report = sequence.run(every(2ms).max_cycles(5));
  // In the first cycle each one is taken to where it starts, in order, and runs.
  EXPECT_EQ(log, (std::vector<std::string>{"a configure", "a activate", "a step", "b configure", "b activate"}));
  EXPECT_EQ(report.stages[0].steps, 5u);
  EXPECT_EQ(b_steps + c_steps, 0);
  EXPECT_EQ(report.stages[1].steps + report.stages[2].steps, 0u);

  // Another run goes on from where each one was: a is not configured twice.
  log.clear();
  crom::Sequence again;
  again.add(
    a, crom::Inputs(), [](crom::Cycle &) {},
    [&](crom::Transition transition) {log.push_back("a " + name(transition)); return true;});
  EXPECT_EQ(again.run(every(1ms).max_cycles(2)).stages[0].steps, 2u);
  EXPECT_TRUE(log.empty());

  // An exception in the code of a transition fails it: its error processing (which throws
  // too: finalized for good), and it leaves run().
  auto d = domain.component("d");
  crom::Sequence failing;
  failing.add(
    d, crom::Inputs(), [](crom::Cycle &) {},
    [](crom::Transition) -> bool {throw std::runtime_error("in the transition");});
  EXPECT_THROW(failing.run(every(1ms).max_cycles(1)), std::runtime_error);
  EXPECT_EQ(d.state(), crom::State::Finalized);
  crom::Sequence anew;
  anew.add(d, crom::Inputs(), [](crom::Cycle &) {});
  try {
    anew.run(every(1ms).max_cycles(1));
    ADD_FAILURE() << "a component finalized by its error processing ran again";
  } catch (const crom::Error & e) {
    EXPECT_NE(std::string(e.what()).find("make the component anew"), std::string::npos) << e.what();
  }
}

TEST(Run, components_of_a_process_share_one_life_cycle)
{
  Domain domain;
  auto leader = domain.component("system");
  auto sensors = domain.component("sensors");
  auto control = domain.component("control");
  sensors.follow(leader);
  control.follow(leader);
  EXPECT_EQ(leader.name(), "system");
  EXPECT_EQ(leader.node_namespace(), "/");
  EXPECT_EQ(domain.component("arm", "/left").node_namespace(), "/left");
  EXPECT_EQ(status_of([&] {control.follow(leader);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {control.follow(control);}), crom::Status::Argument);
  EXPECT_EQ(leader.state(), crom::State::Unconfigured);
  EXPECT_EQ(control.state(), crom::State::Unconfigured);

  std::vector<std::string> log;
  int steps = 0;
  crom::Sequence sequence;
  // The followers before the leader: in its first cycle it is not active yet for them.
  sequence.add(sensors, crom::Inputs(), [&](crom::Cycle &) {
      EXPECT_EQ(sensors.state(), crom::State::Active);
      log.push_back("sensors");
    });
  sequence.add(
    leader, crom::Inputs(), [&](crom::Cycle &) {log.push_back("system"); ++steps;},
    [&](crom::Transition transition) {
      log.push_back(transition == crom::Transition::Configure ? "configure" : "activate");
      // While its code for a transition runs, nobody has moved yet.
      EXPECT_NE(control.state(), crom::State::Active);
      return true;
    });
  sequence.add(control, crom::Inputs(), [&](crom::Cycle &) {log.push_back("control");});
  const auto report = sequence.run(every(2ms).max_cycles(2));
  EXPECT_EQ(
    log,
    (std::vector<std::string>{"configure", "activate", "system", "control", "sensors", "system", "control"}));
  EXPECT_EQ(report.stages[0].steps, 1u);
  EXPECT_EQ(report.stages[2].steps, 2u);
  EXPECT_EQ(control.state(), crom::State::Active);

  // A component that already has cycles does not change whose life cycle it follows.
  auto late = domain.component("late");
  late.run(every(1ms).max_cycles(1), crom::Inputs(), [&](crom::Cycle &) {
      EXPECT_EQ(status_of([&] {late.follow(leader);}), crom::Status::Argument);
    });
}

namespace
{

std::string name_of(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure: return "configure";
    case crom::Transition::Cleanup: return "cleanup";
    case crom::Transition::Activate: return "activate";
    case crom::Transition::Deactivate: return "deactivate";
    case crom::Transition::Shutdown: return "shutdown";
    case crom::Transition::Error: return "error";
  }
  return "unknown";
}

// What the members of a group were asked ("who:transition"), and what they refuse.
struct GroupLog
{
  std::mutex mutex;
  std::vector<std::string> said;
  std::set<std::string> refused;

  std::function<bool(crom::Transition)> code(const std::string & who)
  {
    return [this, who](crom::Transition transition) {
             const auto entry = who + ":" + name_of(transition);
             std::lock_guard<std::mutex> lock(mutex);
             said.push_back(entry);
             // Its error processing recovers it.
             if (refused.count(who + ":throws") > 0 && transition != crom::Transition::Error) {
               throw std::runtime_error("the code of " + who);
             }
             return refused.count(entry) == 0;
           };
  }

  std::vector<std::string> take()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return std::exchange(said, {});
  }
};

using Said = std::vector<std::string>;

}  // namespace

TEST(Group, the_code_of_each_member_runs_in_order_all_or_none_going_up)
{
  Domain domain;
  GroupLog log;
  auto leader = domain.component("system");
  auto a = domain.component("a");
  auto b = domain.component("b");
  a.follow(leader, log.code("a"));
  b.follow(leader, log.code("b"));
  const auto system = log.code("system");

  EXPECT_TRUE(leader.transition(crom::Transition::Configure, system));
  EXPECT_EQ(log.take(), (Said{"system:configure", "a:configure", "b:configure"}));
  log.refused = {"b:activate"};
  EXPECT_FALSE(leader.transition(crom::Transition::Activate, system));
  EXPECT_EQ(
    log.take(), (Said{"system:activate", "a:activate", "b:activate", "a:deactivate", "system:deactivate"}));
  EXPECT_EQ(b.state(), crom::State::Inactive);
  // An exception is a failure: nothing is undone, the group goes to its error processing
  // (followers first), which recovers it: unconfigured, and an error.
  log.refused = {"a:throws"};
  try {
    leader.transition(crom::Transition::Activate, system);
    ADD_FAILURE() << "an exception in the code of a follower was taken for a refusal";
  } catch (const crom::Error & e) {
    EXPECT_NE(std::string(e.what()).find("its code for activate failed: the code of a"), std::string::npos)
      << e.what();
  }
  EXPECT_EQ(log.take(), (Said{"system:activate", "a:activate", "b:error", "a:error", "system:error"}));
  EXPECT_EQ(a.state(), crom::State::Unconfigured);
  // The leader's own code: its exception leaves as it was thrown.
  log.refused = {"system:throws"};
  EXPECT_THROW(leader.transition(crom::Transition::Configure, system), std::runtime_error);
  EXPECT_EQ(log.take(), (Said{"system:configure", "b:error", "a:error", "system:error"}));
  log.refused = {};
  EXPECT_TRUE(leader.transition(crom::Transition::Configure, system));
  EXPECT_TRUE(leader.transition(crom::Transition::Activate, system));
  log.take();
  EXPECT_EQ(a.state(), crom::State::Active);

  // Down: the followers first, in reverse order; refused or not, it is made.
  log.refused = {"b:deactivate", "system:deactivate"};
  EXPECT_TRUE(leader.transition(crom::Transition::Deactivate, system));
  EXPECT_EQ(log.take(), (Said{"b:deactivate", "a:deactivate", "system:deactivate"}));
  EXPECT_EQ(leader.state(), crom::State::Inactive);
  // Without code of the leader; and nothing for a transition that does not apply.
  EXPECT_TRUE(leader.transition(crom::Transition::Cleanup));
  EXPECT_EQ(log.take(), (Said{"b:cleanup", "a:cleanup"}));
  EXPECT_FALSE(leader.transition(crom::Transition::Activate));
  EXPECT_TRUE(log.take().empty());

  // The life cycle is the leader's; and not by hand while cycles of the group exist.
  EXPECT_EQ(status_of([&] {a.transition(crom::Transition::Configure);}), crom::Status::Argument);
  std::atomic<bool> refused_inside{false};
  crom::Sequence sequence;
  sequence.add(a, crom::Inputs(), [&](crom::Cycle &) {
      refused_inside = status_of([&] {leader.transition(crom::Transition::Configure);}) ==
      crom::Status::Argument;
    });
  sequence.add(leader, crom::Inputs(), [](crom::Cycle &) {});
  sequence.run(every(1ms).max_cycles(2));
  EXPECT_TRUE(refused_inside);
  EXPECT_EQ(log.take(), (Said{"a:configure", "b:configure", "a:activate", "b:activate"}));
}

TEST(Group, who_joins_and_whose_code_is_called_after_its_end)
{
  Domain domain;
  GroupLog log;
  auto leader = domain.component("system");
  auto a = domain.component("a");
  a.follow(leader, log.code("a"));
  // A component is never moved (D-179); one that ends leaves the group.
  {
    auto gone = domain.component("gone");
    gone.follow(leader, log.code("gone"));
  }
  EXPECT_TRUE(leader.transition(crom::Transition::Configure));
  EXPECT_EQ(log.take(), (Said{"a:configure"}));
  EXPECT_EQ(a.state(), crom::State::Inactive);
  // Once the leader went past unconfigured, code joins no more.
  auto late = domain.component("late");
  EXPECT_EQ(status_of([&] {late.follow(leader, log.code("late"));}), crom::Status::Argument);
  // A leader follows nobody.
  auto boss = domain.component("boss");
  EXPECT_EQ(status_of([&] {leader.follow(boss);}), crom::Status::Argument);
}

TEST(Group, no_code_for_a_transition_runs_while_a_step_of_the_group_does)
{
  Domain domain;
  auto leader = domain.component("system");
  auto worker = domain.component("worker");
  std::atomic<int> in_step{0};
  std::atomic<int> steps{0};
  std::atomic<int> overlaps{0};
  GroupLog log;
  const auto code = log.code("worker");
  worker.follow(
    leader, [&](crom::Transition transition) {
      overlaps += in_step.load() > 0;
      return code(transition);
    });
  // The worker steps in a thread of its own until the group is shut down.
  std::thread working([&] {
      worker.run(every(1ms), crom::Inputs(), [&](crom::Cycle &) {
        ++in_step;
        ++steps;
        std::this_thread::sleep_for(3ms);
        --in_step;
      });
    });
  // The leader takes the group up and down, ten times, from another thread.
  const auto lead = [&](crom::State start, std::uint64_t cycles) {
      crom::Sequence sequence;
      sequence.add(leader, crom::Inputs(), [](crom::Cycle &) {}, log.code("system")).start_in(start);
      sequence.run(every(1ms).max_cycles(cycles));
    };
  for (int i = 0; i < 10; ++i) {
    lead(crom::State::Active, 12);
    lead(crom::State::Inactive, 1);
  }
  lead(crom::State::Finalized, 1);
  working.join();
  EXPECT_EQ(overlaps.load(), 0) << "code for a transition ran during a step";
  EXPECT_GT(steps.load(), 10);
  const auto said = log.take();
  ASSERT_EQ(said.size(), 2u * 22u);
  EXPECT_EQ(said.front(), "system:configure");
  EXPECT_EQ(said[1], "worker:configure");
  EXPECT_EQ(said[4], "worker:deactivate") << "going down, the follower first";
  EXPECT_EQ(said[5], "system:deactivate");
  EXPECT_EQ(said.back(), "system:shutdown");
}

// Which cycles missed their deadline, from what each step was told of the cycles before it and
// what the report says of all: a loaded machine misses more than the slow steps of a test, and
// those misses are as real (16.18).
static std::vector<bool> missed_of(const std::vector<std::uint64_t> & before, std::uint64_t total)
{
  std::vector<bool> missed;
  for (std::size_t k = 0; k < before.size(); ++k) {
    missed.push_back((k + 1 < before.size() ? before[k + 1] : total) > before[k]);
  }
  return missed;
}

// The cycle at which a reaction to `after` misses in the last `within` cycles comes (D-82).
static std::optional<std::size_t> reaction_at(const std::vector<bool> & missed, std::size_t after, std::size_t within)
{
  for (std::size_t k = 0; k < missed.size(); ++k) {
    const std::size_t from = k + 1 >= within ? k + 1 - within : 0;
    if (static_cast<std::size_t>(std::count(missed.begin() + from, missed.begin() + k + 1, true)) >= after) {
      return k;
    }
  }
  return std::nullopt;
}

static std::string listed(const std::vector<bool> & missed)
{
  std::string out;
  for (const bool m : missed) {
    out += m ? '1' : '0';
  }
  return out;
}

TEST(Run, reactions_to_missed_deadlines_and_stale_inputs)
{
  Domain domain;
  auto component = domain.component("node");
  // Reactions that make no sense are refused at once.
  EXPECT_EQ(status_of([] {every(1ms).on_miss(crom::Miss::Stop, 2, 1);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {every(1ms).on_miss(crom::Miss::Stop, 0, 1);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {every(1ms).on_miss(crom::Miss::Stop, 1, 65);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {every(1ms).on_stale(crom::Miss::Stop, 0);}), crom::Status::Argument);
  // The daemon gone (Aud-9): shorter than its beat can tell, refused.
  EXPECT_EQ(status_of([] {every(1ms).on_daemon_lost(crom::Miss::Stop, 100ms);}), crom::Status::Argument);
  EXPECT_EQ(static_cast<int>(crom::Stop::DaemonLost), CROM_STOP_DAEMON_LOST);
  {
    // Never seen, never lost: the run ends as it was told.
    auto quiet = component.run(
      every(1ms).on_daemon_lost(crom::Miss::Stop, 2s).max_cycles(20), crom::Inputs(), [](crom::Cycle &) {});
    EXPECT_EQ(quiet.stop, crom::Stop::MaxCycles);
  }

  // Stop after two misses in the last three cycles (on a quiet machine, the fourth).
  std::vector<std::uint64_t> before;
  auto report = component.run(
    every(5ms).deadline(2ms).on_miss(crom::Miss::Stop, 2, 3).max_cycles(200), crom::Inputs(),
    [&](crom::Cycle & cycle) {
      before.push_back(cycle.deadline_misses());
      if (before.size() % 2 == 0) {
        std::this_thread::sleep_for(6ms);
      }
    });
  EXPECT_EQ(report.stop, crom::Stop::DeadlineMissed);
  auto missed = missed_of(before, report.deadline_misses);
  for (std::size_t k = 1; k < missed.size(); k += 2) {
    EXPECT_TRUE(missed[k]) << "a slow step is a miss: " << listed(missed);
  }
  EXPECT_EQ(reaction_at(missed, 2, 3), missed.size() - 1) << "it stopped at the second miss: " << listed(missed);

  // A fault runs the error processing of ROS 2; refused, the component is finalized.
  auto faulty = domain.component("faulty");
  std::vector<crom::Transition> seen;
  before.clear();
  faulty.set_on_transition(
    [&](crom::Transition transition) {
      seen.push_back(transition);
      return transition != crom::Transition::Error;
    });
  report = faulty.run(
    every(5ms).deadline(2ms).on_miss(crom::Miss::Fault), crom::Inputs(),
    [&](crom::Cycle & cycle) {
      before.push_back(cycle.deadline_misses());
      if (before.size() == 3) {
        std::this_thread::sleep_for(6ms);
      }
    });
  EXPECT_EQ(report.stop, crom::Stop::Finalized);
  // At its first miss (on a quiet machine, the third cycle).
  missed = missed_of(before, report.deadline_misses);
  EXPECT_LE(missed.size(), 3u) << listed(missed);
  EXPECT_EQ(reaction_at(missed, 1, 1), missed.size() - 1) << listed(missed);
  EXPECT_EQ(
    seen, (std::vector<crom::Transition>{crom::Transition::Configure, crom::Transition::Activate,
      crom::Transition::Error}));

  // An input that keeps being stale stops the cycles, which never ran the step.
  auto writer = domain.component("sensor");
  auto out = writer.connect_out<String>("/scan");
  out.set(text("old"));
  std::this_thread::sleep_for(20ms);
  auto scan = component.connect_in<String>("/scan");
  scan.set_max_age(5ms);
  int steps = 0;
  report = component.run(
    every(5ms).on_stale(crom::Miss::Stop, 3), crom::Inputs(scan), [&](crom::Cycle &) {++steps;});
  EXPECT_EQ(report.stop, crom::Stop::Stale);
  EXPECT_EQ(report.held, 3u);
  EXPECT_EQ(steps, 0);
}

TEST(Run, the_life_cycle_of_a_run)
{
  Domain domain;
  auto component = domain.component("node");
  std::vector<std::string> log;
  const auto name = [](crom::Transition transition) -> std::string {
      switch (transition) {
        case crom::Transition::Configure: return "configure";
        case crom::Transition::Cleanup: return "cleanup";
        case crom::Transition::Activate: return "activate";
        case crom::Transition::Deactivate: return "deactivate";
        case crom::Transition::Shutdown: return "shutdown";
        case crom::Transition::Error: return "error";
      }
      return "unknown";
    };
  // Active by default: configured and activated, then the steps.
  component.set_on_transition([&](crom::Transition transition) {log.push_back(name(transition)); return true;});
  auto report = component.run(every(1ms).max_cycles(2), crom::Inputs(), [&](crom::Cycle &) {log.push_back("step");});
  EXPECT_EQ(log, (std::vector<std::string>{"configure", "activate", "step", "step"}));
  EXPECT_EQ(report.steps, 2u);

  // Over before it starts: the run ends by itself.
  log.clear();
  component.start_in(crom::State::Finalized);
  report = component.run(every(1ms), crom::Inputs(), [&](crom::Cycle &) {log.push_back("step");});
  EXPECT_EQ(log, std::vector<std::string>{"shutdown"});
  EXPECT_EQ(report.stop, crom::Stop::Finalized);

  // An exception in the code of a transition fails it: its error processing, recovered here,
  // and it leaves run().
  component.start_in(crom::State::Active);
  std::vector<crom::Transition> told;
  component.set_on_transition(
    [&told](crom::Transition t) -> bool {
      told.push_back(t);
      if (t == crom::Transition::Configure) {
        throw std::runtime_error("in the transition");
      }
      return true;
    });
  EXPECT_THROW(component.run(every(1ms), crom::Inputs(), [](crom::Cycle &) {}), std::runtime_error);
  EXPECT_EQ(told, (std::vector<crom::Transition>{crom::Transition::Configure, crom::Transition::Error}));
  EXPECT_EQ(component.state(), crom::State::Unconfigured);
}

// The console is the standard error as it is when a line is written (D-186): redirected
// after the first line (as CaptureStderr does, with dup2), it gets the next ones, also those
// said in a step.
TEST(Api, a_redirected_standard_error_gets_the_lines_said_after)
{
  Domain domain;
  auto component = domain.component("node");
  component.warn("before the redirection");
  testing::internal::CaptureStderr();
  component.warn("after the redirection");
  component.run(
    every(1ms).max_cycles(1), crom::Inputs(), [&](crom::Cycle &) {component.warn("from a step");});
  const std::string said = testing::internal::GetCapturedStderr();
  EXPECT_EQ(said.find("before the redirection"), std::string::npos) << said;
  EXPECT_NE(said.find("]: after the redirection\n"), std::string::npos) << said;
  EXPECT_NE(said.find("]: from a step\n"), std::string::npos) << said;
}

TEST(Api, messages_with_a_format_and_a_throttle_for_the_ones_that_repeat)
{
  Domain domain;
  auto component = domain.component("node");
  testing::internal::CaptureStderr();
  const std::string name = "map";
  component.info("%d of %zu readings in '%s' (%.1f%%)", 3, std::size_t{4}, name.c_str(), 75.0);
  component.warn("100%% sure");
  component.log(crom::Level::Error, "code %d", 7);
  component.debug("left %s", "out");
  component.fatal("%s", std::string(5000, 'x').c_str());
  const std::string said = testing::internal::GetCapturedStderr();
  EXPECT_NE(said.find("]: 3 of 4 readings in 'map' (75.0%)\n"), std::string::npos) << said;
  // Without arguments the text is taken as it is.
  EXPECT_NE(said.find("]: 100%% sure\n"), std::string::npos) << said;
  EXPECT_NE(said.find("[ERROR] ["), std::string::npos);
  EXPECT_NE(said.find("]: code 7\n"), std::string::npos);
  EXPECT_EQ(said.find("left out"), std::string::npos);
  // Longer than a line of the console: cut, and said so (D-186).
  EXPECT_EQ(said.find(std::string(1100, 'x')), std::string::npos) << said;
  EXPECT_NE(said.find(std::string(900, 'x') + "xx"), std::string::npos) << said;
  EXPECT_NE(said.find("x [cut]\n"), std::string::npos) << said;

  // The core's one rule for every language: a NUL is a space, what is not UTF-8 is U+FFFD.
  testing::internal::CaptureStderr();
  component.warn(std::string("a\0b\xff" "c", 5));
  const std::string odd = testing::internal::GetCapturedStderr();
  EXPECT_NE(odd.find("]: a b\xef\xbf\xbd" "c\n"), std::string::npos) << odd;

  // At most once per period, the first time included.
  crom::Throttle rarely(40ms);
  int let_through = 0;
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < 100ms) {
    let_through += rarely() ? 1 : 0;
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_GE(let_through, 2);
  EXPECT_LE(let_through, 3);
  crom::Throttle never(1h);
  EXPECT_TRUE(never());
  EXPECT_FALSE(never());
  EXPECT_EQ(status_of([] {crom::Throttle wrong(0ms);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Throttle wrong(-1s);}), crom::Status::Argument);
  // Several threads at once: one of them goes through.
  crom::Throttle shared(1h);
  std::atomic<int> through{0};
  std::vector<std::thread> threads;
  for (int i = 0; i < 8; ++i) {
    threads.emplace_back([&] {
        for (int n = 0; n < 1000; ++n) {
          through += shared() ? 1 : 0;
        }
      });
  }
  for (auto & thread : threads) {
    thread.join();
  }
  EXPECT_EQ(through.load(), 1);
}

TEST(Api, messages_for_people_and_outputs_that_keep_their_messages)
{
  Domain domain;
  auto component = domain.component("node", "/robot");
  testing::internal::CaptureStderr();
  component.info("ready");
  component.warn("the map is old");
  component.debug("left out");
  component.set_log_level(crom::Level::Debug);
  component.debug("now it counts");
  component.log(crom::Level::Fatal, "the end");
  const std::string said = testing::internal::GetCapturedStderr();
  EXPECT_NE(said.find("[INFO] ["), std::string::npos);
  EXPECT_NE(said.find("] [robot.node]: the map is old\n"), std::string::npos);
  EXPECT_NE(said.find("[DEBUG] ["), std::string::npos);
  EXPECT_NE(said.find("[FATAL] ["), std::string::npos);
  EXPECT_EQ(said.find("left out"), std::string::npos);
  EXPECT_EQ(status_of([&] {component.log(static_cast<crom::Level>(0), "x");}), crom::Status::Argument);

  // An output that keeps its last messages: a drain gets every one of them.
  crom::Options keeping;
  keeping.capacity = 256;
  keeping.history = 8;
  auto events = component.connect_out<String>("/events", keeping);
  auto plain = component.connect_out<String>("/plain");
  auto reader = component.connect_in<String>("/events");
  auto state = component.connect_in<String>("/plain");
  for (int n = 0; n < 5; ++n) {
    events.set(text("event " + std::to_string(n)));
    plain.set(text("state " + std::to_string(n)));
  }
  std::vector<std::string> heard;
  EXPECT_EQ(reader.drain([&](const String & m, const crom::SampleInfo &) {heard.push_back(m.data);}), 5u);
  EXPECT_EQ(heard, (std::vector<std::string>{"event 0", "event 1", "event 2", "event 3", "event 4"}));
  heard.clear();
  EXPECT_EQ(state.drain([&](const String & m, const crom::SampleInfo &) {heard.push_back(m.data);}), 1u);
  EXPECT_EQ(heard, std::vector<std::string>{"state 4"});
  EXPECT_EQ(reader.get()->data, "event 4");
}

TEST(Run, real_time_when_asked_for)
{
  Domain domain;
  // In a thread of its own: real time belongs to the thread that runs the cycles.
  std::thread runner([&domain] {
      auto component = domain.component("node");
      auto report = component.run(every(1ms).max_cycles(2), crom::Inputs(), [](crom::Cycle &) {});
      EXPECT_FALSE(report.realtime.has_value());
      auto asked = every(5ms).deadline(1ms).max_cycles(3).realtime(crom::Realtime::IfPermitted);
      report = component.run(asked, crom::Inputs(), [](crom::Cycle &) {});
      EXPECT_EQ(report.steps, 3u);
      // Where the machine allows it, a deadline of 1 ms is priority 80.
      if (report.realtime) {
        EXPECT_EQ(*report.realtime, 80);
        report = component.run(every(1ms).max_cycles(2).realtime(crom::Realtime::Required), crom::Inputs(), [](crom::Cycle &) {});
        EXPECT_EQ(report.realtime, std::optional<int>(80));
      } else {
        EXPECT_EQ(
          status_of([&] {component.run(every(1ms).realtime(crom::Realtime::Required), crom::Inputs(), [](crom::Cycle &) {});}),
          crom::Status::Io);
      }
      // Tied to a processor that is not there: nothing runs.
      int ran = 0;
      EXPECT_EQ(
        status_of([&] {component.run(every(1ms).realtime(crom::Realtime::Required).cpu(1023), crom::Inputs(), [&](crom::Cycle &) {++ran;});}),
        crom::Status::Io);
      EXPECT_EQ(ran, 0);
    });
  runner.join();
}

TEST(Run, a_request_to_shut_down_ends_the_run)
{
  Domain domain;
  auto component = domain.component("node");
  EXPECT_TRUE(crom::ok());
  EXPECT_FALSE(crom::why().has_value());
  std::thread asker([] {
      std::this_thread::sleep_for(100ms);
      crom::shutdown("the test is over");
    });
  int steps = 0;
  const auto start = std::chrono::steady_clock::now();
  auto report = component.run(crom::Schedule::every(5s).handle_signals(false), crom::Inputs(), [&](crom::Cycle &) {++steps;});
  asker.join();
  EXPECT_EQ(report.stop, crom::Stop::Shutdown);
  EXPECT_EQ(steps, 1);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 2s);
  EXPECT_FALSE(crom::ok());
  auto why = crom::why();
  ASSERT_TRUE(why.has_value());
  EXPECT_EQ(why->kind, crom::Why::Kind::Requested);
  EXPECT_EQ(why->text, "the test is over");
  crom::shutdown("another");
  EXPECT_EQ(crom::why()->text, "the test is over") << "the first cause stays";
  crom::clear_shutdown();
  EXPECT_TRUE(crom::ok());
  EXPECT_FALSE(crom::why().has_value());
}

TEST(Run, ctrl_c_asks_for_an_orderly_stop_and_says_so)
{
  crom::init();
  ASSERT_EQ(::kill(::getpid(), SIGINT), 0);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (crom::ok() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_FALSE(crom::ok());
  auto why = crom::why();
  ASSERT_TRUE(why.has_value());
  EXPECT_EQ(why->kind, crom::Why::Kind::Signal);
  EXPECT_EQ(why->signal, SIGINT);
  EXPECT_EQ(why->text, "SIGINT (Ctrl-C)");
  crom::clear_shutdown();
  crom::init();  // the first signal took the handler with it
}

// A program that starts with crom::init and lets a crom::Error go.
[[noreturn]] void uncaught_crom_error()
{
  char name[] = "/some/where/listener";
  char * argv[] = {name, nullptr};
  crom::init(1, argv);
  throw crom::Error(crom::Status::Type, "topic '/chatter' exists with another type");
}

TEST(Run, a_crom_error_nobody_catches_is_said_in_one_line)
{
  // In a child: the program ends, with 1 and the error said, as a terminal shows it.
  // From a thread: gtest catches what escapes its statement; a thread sends it to terminate.
  EXPECT_EXIT(
    std::thread(uncaught_crom_error).join(), ::testing::ExitedWithCode(1),
    "^listener: topic '/chatter' exists with another type\n$");
  // A try of the program gets it first: nothing changes for it.
  bool caught = false;
  try {
    crom::init();
    throw crom::Error(crom::Status::Argument, "mine");
  } catch (const crom::Error &) {
    caught = true;
  }
  EXPECT_TRUE(caught);
}

using crom::example_interfaces::srv::AddTwoInts;

namespace
{

AddTwoInts::Request numbers(std::int64_t a, std::int64_t b)
{
  AddTwoInts::Request request;
  request.a = a;
  request.b = b;
  return request;
}

// A message type given as if it were a service type.
struct NotAService
{
  static constexpr const char * TYPE = "std_msgs/msg/String";
  using Request = String;
  using Response = String;
};

// The service, asked with something that is not its request.
struct Short
{
  static constexpr const char * TYPE = "example_interfaces/srv/AddTwoInts";
  using Request = crom::std_msgs::msg::Empty;
  using Response = AddTwoInts::Response;
};

AddTwoInts::Response add(const AddTwoInts::Request & request)
{
  AddTwoInts::Response response;
  response.sum = request.a + request.b;
  return response;
}

}  // namespace

TEST(Service, a_request_is_answered_and_the_answer_reaches_who_asked)
{
  Domain domain;
  auto owned = std::make_unique<crom::Component>("node", "/", 6, domain.dir());
  auto & node = *owned;
  auto one = node.client<AddTwoInts>("/add");
  auto other = node.client<AddTwoInts>("/add");
  EXPECT_FALSE(one.server_ready());
  EXPECT_FALSE(one.take());
  auto server = node.serve<AddTwoInts>("/add");
  EXPECT_TRUE(one.server_ready());
  EXPECT_FALSE(server.take());
  EXPECT_EQ(server.serve(add), 0u);

  const std::uint64_t first = one.call(numbers(2, 3));
  const std::uint64_t second = one.call(numbers(10, 20));
  EXPECT_EQ(other.call(numbers(-4, 4)), 1u);
  EXPECT_EQ(first, 1u);
  EXPECT_EQ(second, 2u);
  EXPECT_EQ(server.serve(add), 3u);
  auto answer = one.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->first, first);
  EXPECT_EQ(answer->second.sum, 5);
  answer = one.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->first, second);
  EXPECT_EQ(answer->second.sum, 30);
  EXPECT_FALSE(one.take());
  answer = other.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->second.sum, 0);
  EXPECT_FALSE(other.take());

  // One request at a time, with its ticket.
  one.call(numbers(7, 8));
  auto request = server.take();
  ASSERT_TRUE(request);
  EXPECT_EQ(request->first, numbers(7, 8));
  EXPECT_EQ(request->second.seq, 3u);
  EXPECT_FALSE(one.take());
  server.reply(request->second, add(request->first));
  // A second answer to one request is not handed out.
  server.reply(request->second, add(numbers(1, 1)));
  answer = one.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->second.sum, 15);
  EXPECT_FALSE(one.take());
  // An answer to what nobody asked reaches nobody.
  server.reply(crom::Ticket{99, 1}, add(numbers(1, 1)));
  EXPECT_FALSE(one.take());
  EXPECT_FALSE(other.take());

  // Servers and clients can be moved, and outlive their component.
  auto moved_server = std::move(server);
  auto moved_client = std::move(one);
  {
    owned.reset();
  }
  moved_client.call(numbers(20, 22));
  EXPECT_EQ(moved_server.serve(add), 1u);
  answer = moved_client.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->second.sum, 42);
}

TEST(Service, a_call_without_a_time_waits_the_one_of_every_language)
{
  EXPECT_EQ(crom::service_timeout(), 5s);
  EXPECT_EQ(crom::action_timeout(), 60s);
  Domain domain;
  auto node = domain.component("node");
  auto client = node.client<AddTwoInts>("/nobody_serves");
  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(client.ask(numbers(1, 1)), crom::Error);
  const auto took = std::chrono::steady_clock::now() - start;
  EXPECT_GE(took, 5s);
  EXPECT_LT(took, 10s);
}

TEST(Service, a_server_waits_for_requests_without_a_rate_of_its_own)
{
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve<AddTwoInts>("/add");
  auto client = node.client<AddTwoInts>("/add");
  // Nothing asked: it waits its time; zero does not wait; a negative one is a mistake.
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(server.wait(50ms));
  EXPECT_GE(std::chrono::steady_clock::now() - start, 50ms);
  EXPECT_FALSE(server.wait(0ms));
  EXPECT_THROW(server.wait(-1s), crom::Error);
  // Something asked: at once, until served.
  client.call(numbers(2, 3));
  EXPECT_TRUE(server.wait(5s));
  EXPECT_TRUE(server.wait(0ms));
  EXPECT_EQ(server.serve(add), 1u);
  EXPECT_FALSE(server.wait(10ms));
  // Woken by a client of another thread.
  std::thread asker([&] {
      for (std::int64_t n = 0; n < 20; ++n) {
        std::this_thread::sleep_for(2ms);
        client.call(numbers(n, 1));
      }
    });
  std::size_t served = 0;
  while (served < 20) {
    ASSERT_TRUE(server.wait(20s)) << served;
    served += server.serve(add);
  }
  asker.join();
  EXPECT_EQ(served, 20u);
}

TEST(Service, waiting_for_an_answer)
{
  Domain domain;
  auto node = domain.component("node");
  auto client = node.client<AddTwoInts>("/add");
  // Nobody serves: the wait ends by itself; a negative one is a mistake (D-118).
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(client.call_wait(numbers(1, 1), 50ms));
  EXPECT_GE(std::chrono::steady_clock::now() - start, 50ms);
  EXPECT_THROW(client.call_wait(numbers(1, 1), -1s), crom::Error);
  EXPECT_FALSE(client.wait(0ms));

  std::atomic<bool> stop{false};
  std::atomic<int> served{0};
  std::thread worker([&] {
      auto other = domain.component("server");
      auto server = other.serve<AddTwoInts>("/add");
      while (!stop) {
        served += static_cast<int>(server.serve(add));
        std::this_thread::sleep_for(1ms);
      }
    });
  const auto deadline = std::chrono::steady_clock::now() + 20s;
  while (!client.server_ready() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(client.server_ready());
  for (std::int64_t n = 0; n < 50; ++n) {
    const auto response = client.call_wait(numbers(n, 1000), 20s);
    ASSERT_TRUE(response) << n;
    EXPECT_EQ(response->sum, n + 1000);
  }
  stop = true;
  worker.join();
  EXPECT_EQ(served, 50);
  EXPECT_FALSE(client.server_ready());
}

TEST(Service, asking_and_waiting_for_the_answer_all_in_one)
{
  Domain domain;
  auto node = domain.component("node");
  auto client = node.client<AddTwoInts>("/add");
  // Nobody serves: said after the time given, not for ever.
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(status_of([&] {client.ask(numbers(1, 1), 60ms);}), crom::Status::Unanswered);
  EXPECT_GE(std::chrono::steady_clock::now() - start, 60ms);

  std::atomic<bool> stop{false};
  std::thread worker([&] {
      // The server arrives while the client is already asking.
      std::this_thread::sleep_for(30ms);
      auto other = domain.component("server");
      auto server = other.serve<AddTwoInts>("/add");
      while (!stop) {
        server.serve(
          [](const AddTwoInts::Request & request) {
            if (request.a < 0) {
              std::this_thread::sleep_for(80ms);
            }
            return add(request);
          });
        std::this_thread::sleep_for(1ms);
      }
    });
  for (std::int64_t n = 0; n < 30; ++n) {
    EXPECT_EQ(client.ask(numbers(n, 1000), 20s).sum, n + 1000);
  }
  // An answer that does not come in time is said too, and the late answer bothers nobody.
  EXPECT_EQ(status_of([&] {client.ask(numbers(-1, 0), 20ms);}), crom::Status::Unanswered);
  EXPECT_EQ(client.ask(numbers(2, 3)).sum, 5);
  stop = true;
  worker.join();
}

TEST(Service, a_step_does_not_wait_it_asks_and_looks_later)
{
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve<AddTwoInts>("/add");
  auto client = node.client<AddTwoInts>("/add");
  EXPECT_FALSE(client.answer());
  std::vector<crom::Status> refused;
  std::optional<std::pair<std::uint64_t, std::int64_t>> answered;
  const auto report = node.run(
    crom::Schedule::every(2ms).max_cycles(40).handle_signals(false), crom::Inputs(),
    [&](crom::Cycle & cycle) {
      if (cycle.number() == 1) {
        // What waits is refused, with what to use instead, and sends nothing.
        refused.push_back(status_of([&] {client.ask(numbers(1, 1), 20s);}));
        refused.push_back(status_of([&] {client.call_wait(numbers(1, 1), 20s);}));
        refused.push_back(status_of([&] {client.wait(1s);}));
        // The way of a step: ask now...
        EXPECT_EQ(client.call(numbers(20, 22)), 1u);
      }
      // ...and look in the cycles that follow, without waiting.
      if (auto response = client.answer()) {
        answered = std::make_pair(cycle.number(), response->sum);
      }
      server.serve(add);
    });
  EXPECT_EQ(
    refused, (std::vector<crom::Status>(3, crom::Status::WouldBlock)));
  ASSERT_TRUE(answered);
  EXPECT_GT(answered->first, 1u);
  EXPECT_EQ(answered->second, 42);
  EXPECT_EQ(report.steps, 40u);
  // The step never waited: none of them took anything like the time given to wait.
  EXPECT_LT(report.max_step, 1s);
  EXPECT_FALSE(client.answer()) << "an answer is given once";
}

TEST(Service, what_is_wrong_is_reported_and_harms_nobody)
{
  Domain domain;
  auto node = domain.component("node");
  EXPECT_EQ(status_of([&] {node.serve<AddTwoInts>("not a name");}), crom::Status::Name);
  EXPECT_EQ(status_of([&] {node.client<AddTwoInts>("not a name");}), crom::Status::Name);
  // A message type is not a service type.
  EXPECT_NE(status_of([&] {node.serve<NotAService>("/text");}), static_cast<crom::Status>(0));

  auto server = node.serve<AddTwoInts>("/add");
  auto client = node.client<AddTwoInts>("/add");
  // An exception in the answer of one request does not cross the library, and the
  // other requests are answered.
  client.call(numbers(1, 1));
  client.call(numbers(13, 0));
  client.call(numbers(2, 2));
  std::size_t answered = 0;
  EXPECT_THROW(
    server.serve(
      [&](const AddTwoInts::Request & request) {
        if (request.a == 13) {
          throw std::runtime_error("unlucky");
        }
        ++answered;
        return add(request);
      }), std::runtime_error);
  EXPECT_EQ(answered, 2u);
  auto answer = client.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->first, 1u);
  answer = client.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->first, 3u);
  EXPECT_EQ(answer->second.sum, 4);
  EXPECT_FALSE(client.take());

  // A request that is not one is reported, and the next one is served.
  auto broken = node.client<Short>("/add");
  broken.call(crom::std_msgs::msg::Empty{});
  client.call(numbers(5, 5));
  EXPECT_EQ(status_of([&] {server.serve(add);}), crom::Status::Message);
  answer = client.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->second.sum, 10);
  EXPECT_FALSE(broken.take());

  // A request that does not fit a fixed client is refused and uses no number.
  crom::Options small;
  small.capacity = 16;
  small.fixed = true;
  auto tight = node.client<AddTwoInts>("/tight", small);
  EXPECT_EQ(status_of([&] {tight.call(numbers(1, 2));}), crom::Status::TooLarge);
}

TEST(Tf, what_one_component_tells_another_finds)
{
  Domain domain;
  auto teller = domain.component("teller");
  auto asker = domain.component("asker");
  auto told = teller.tf_broadcaster();
  auto tf = asker.tf();
  const crom::Time t0 = crom::Time::from_nanoseconds(1'000'000'000'000);

  // Nothing is known: a lookup gives nothing and says why, at once.
  EXPECT_FALSE(tf.at("odom", "base", t0));
  EXPECT_NE(tf.why().find("'odom' does not exist"), std::string::npos) << tf.why();

  told.send_static("base", "laser", crom::Transform::from_translation(0.5, 0.0, 0.0));
  for (int i = 0; i <= 10; ++i) {
    told.send("odom", "base", t0 + crom::Duration(i * 10ms), crom::Transform::from_xy_yaw(0.1 * i, 0.0, 0.0));
  }
  tf.update();

  // Between two transforms, through the fixed one.
  auto found = tf.at("odom", "laser", t0 + crom::Duration(55ms));
  ASSERT_TRUE(found) << tf.why();
  EXPECT_TRUE(tf.why().empty());
  EXPECT_NEAR(found->transform.translation[0], 1.05, 1e-9);
  EXPECT_FALSE(found->extrapolated);
  EXPECT_EQ(found->stamp, t0 + crom::Duration(55ms));

  // A little ahead: a guess, and it says so. Too far ahead: nothing.
  found = tf.at("odom", "base", t0 + crom::Duration(120ms));
  ASSERT_TRUE(found) << tf.why();
  EXPECT_NEAR(found->transform.translation[0], 1.2, 1e-9);
  EXPECT_TRUE(found->extrapolated);
  EXPECT_FALSE(tf.at("odom", "base", t0 + crom::Duration(200ms)));
  EXPECT_NE(tf.why().find("the future"), std::string::npos) << tf.why();
  EXPECT_FALSE(tf.at("odom", "base", t0 - crom::Duration(1ms)));
  EXPECT_NE(tf.why().find("the past"), std::string::npos) << tf.why();

  // Without guessing it is tf2.
  tf.set_future_extrapolation(0ms);
  EXPECT_FALSE(tf.at("odom", "base", t0 + crom::Duration(101ms)));
  tf.set_future_extrapolation(1s);
  tf.set_extrapolation_window(20ms);
  found = tf.at("odom", "base", t0 + crom::Duration(1000ms));
  ASSERT_TRUE(found) << tf.why();
  EXPECT_NEAR(found->transform.translation[0], 10.0, 1e-6);

  // The latest, the other way round, and through a frame that stands still.
  found = tf.latest("laser", "odom");
  ASSERT_TRUE(found) << tf.why();
  EXPECT_NEAR(found->transform.translation[0], -1.5, 1e-9);
  EXPECT_EQ(found->stamp, t0 + crom::Duration(100ms));
  found = tf.at_through("laser", t0 + crom::Duration(100ms), "laser", t0, "odom");
  ASSERT_TRUE(found) << tf.why();
  EXPECT_NEAR(found->transform.translation[0], -1.0, 1e-9);
  EXPECT_FALSE(tf.latest("odom", "nowhere"));
  EXPECT_NE(tf.why().find("'nowhere' does not exist"), std::string::npos) << tf.why();

  // Misuse is an error, not a lookup that found nothing.
  EXPECT_THROW(tf.set_future_extrapolation(-1ms), crom::Error);
  EXPECT_THROW(tf.set_extrapolation_window(0ms), crom::Error);
  EXPECT_THROW(tf.set_cache(0s), crom::Error);
  tf.set_cache(30s);
  crom::Transform none;
  none.rotation = {0.0, 0.0, 0.0, 0.0};
  EXPECT_THROW(told.send("odom", "base", t0, none), crom::Error);
  EXPECT_THROW(told.send_static("odom", "base", none), crom::Error);
  EXPECT_THROW(told.send("odom", "odom", t0, crom::Transform()), crom::Error);
  EXPECT_THROW(told.send("", "base", t0, crom::Transform()), crom::Error);
  try {
    told.send("odom", "", t0, crom::Transform());
    FAIL() << "a transform without a child was told";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Argument);
  }
}

TEST(Tf, a_buffer_takes_what_its_component_knows)
{
  Domain domain;
  auto teller = domain.component("teller");
  auto asker = domain.component("asker");
  auto bystander = domain.component("bystander");
  auto told = teller.tf_broadcaster();
  auto tf = asker.tf();
  auto other = bystander.tf();
  const crom::Time t0 = crom::Time::from_nanoseconds(1'000'000'000'000);
  const auto here = crom::Transform::from_translation(1.0, 2.0, 0.0);

  EXPECT_TRUE(tf.set("map", "odom", t0, here));
  EXPECT_TRUE(tf.set_static("base", "laser", crom::Transform::from_translation(0.2, 0.0, 0.0)));
  auto found = tf.latest("map", "odom");
  ASSERT_TRUE(found);
  EXPECT_DOUBLE_EQ(found->transform.translation[1], 2.0);
  // Only this buffer knows: nothing was published.
  other.update();
  EXPECT_FALSE(other.latest("map", "odom"));
  // What comes on /tf joins it.
  told.send("odom", "base", t0, crom::Transform::from_translation(1.0, 0.0, 0.0));
  tf.update();
  found = tf.at("map", "laser", t0);
  ASSERT_TRUE(found) << tf.why();
  EXPECT_DOUBLE_EQ(found->transform.translation[0], 2.2);
  // Not kept: no rotation, its own parent, older than the cache.
  crom::Transform none;
  none.rotation = {0.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(tf.set("map", "odom", t0, none));
  EXPECT_FALSE(tf.set("map", "map", t0, here));
  EXPECT_FALSE(tf.set("map", "odom", t0 - crom::Duration(60s), here));
}

TEST(Tf, the_cycles_take_the_transforms_in_and_hold_them_still)
{
  Domain domain;
  auto teller = domain.component("teller");
  auto asker = domain.component("asker");
  auto told = teller.tf_broadcaster();
  auto tf = asker.tf();
  const crom::Time t0 = crom::Time::from_nanoseconds(1'000'000'000'000);
  std::vector<double> seen;
  told.send("odom", "base", t0, crom::Transform::from_translation(1.0, 0.0, 0.0));
  const auto report = asker.run(
    crom::Schedule::every(1ms).max_cycles(3), crom::Inputs(), [&](crom::Cycle & cycle) {
      // What is told during the step is for the next cycle.
      const double next = static_cast<double>(cycle.number()) + 1.0;
      told.send(
        "odom", "base", t0 + crom::Duration::from_nanoseconds(static_cast<std::int64_t>(cycle.number())),
        crom::Transform::from_translation(next, 0.0, 0.0));
      const auto found = tf.latest("odom", "base");
      ASSERT_TRUE(found) << tf.why();
      seen.push_back(found->transform.translation[0]);
    });
  EXPECT_EQ(report.steps, 3u);
  EXPECT_EQ(seen, (std::vector<double>{1.0, 2.0, 3.0}));
}

TEST(Clock, the_time_is_the_one_of_the_domain)
{
  Domain domain;
  auto node = domain.component("node");
  const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  EXPECT_LT(std::abs(node.now().nanoseconds() - wall), 1'000'000'000);
  // Nobody drives the clock: the instant of a cycle is the time of the system too.
  crom::Time seen;
  node.run(
    crom::Schedule::every(1ms).max_cycles(1), crom::Inputs(),
    [&](crom::Cycle & cycle) {seen = cycle.now();});
  EXPECT_LT(std::abs(seen.nanoseconds() - wall), 5'000'000'000);
}

TEST(Tf, transforms_compose_undo_and_move_points)
{
  const double quarter = 1.5707963267948966;
  const auto a = crom::Transform::from_xy_yaw(1.0, 0.0, quarter);
  const auto b = crom::Transform::from_translation(2.0, 0.0, 0.0);
  const auto ab = a.then(b);
  EXPECT_NEAR(ab.translation[0], 1.0, 1e-9);
  EXPECT_NEAR(ab.translation[1], 2.0, 1e-9);
  EXPECT_NEAR(ab.yaw(), quarter, 1e-9);
  const auto same = ab.then(ab.inverse());
  EXPECT_NEAR(same.translation[0], 0.0, 1e-9);
  EXPECT_NEAR(same.translation[1], 0.0, 1e-9);
  EXPECT_NEAR(same.yaw(), 0.0, 1e-9);
  const auto point = a.apply({1.0, 0.0, 0.0});
  EXPECT_NEAR(point[0], 1.0, 1e-9);
  EXPECT_NEAR(point[1], 1.0, 1e-9);
  EXPECT_NEAR(point[2], 0.0, 1e-9);
  // A transform that was not given anything stays where it is.
  const crom::Transform nothing;
  EXPECT_EQ(nothing.then(nothing).rotation[3], 1.0);
  EXPECT_EQ(nothing.yaw(), 0.0);
}

TEST(Param, every_type_is_declared_read_and_changed)
{
  Domain domain;
  auto owned = std::make_unique<crom::Component>("node", "/", 6, domain.dir());
  auto & node = *owned;
  auto flag = node.param("flag", true);
  auto count = node.param("count", 3);
  auto big = node.param<std::int64_t>("big", std::numeric_limits<std::int64_t>::min());
  auto speed = node.param("speed", 1.5);
  auto frame = node.param("frame", "map");
  auto label = node.param("label", std::string("two words"));
  auto bytes = node.param("bytes", std::vector<std::uint8_t>{0, 7, 255});
  auto flags = node.param("flags", std::vector<bool>{true, false, true});
  auto counts = node.param("counts", std::vector<std::int64_t>{-1, 0, 1});
  auto gains = node.param("gains", std::vector<double>{0.5, -1.0});
  auto names = node.param("names", std::vector<std::string>{"one", "two words", ""});
  auto empty = node.param("empty", std::vector<double>{});

  EXPECT_TRUE(flag.get());
  EXPECT_EQ(count.get(), 3);
  EXPECT_EQ(big.get(), std::numeric_limits<std::int64_t>::min());
  EXPECT_EQ(speed.get(), 1.5);
  EXPECT_EQ(frame.get(), "map");
  EXPECT_EQ(label.get(), "two words");
  EXPECT_EQ(bytes.get(), (std::vector<std::uint8_t>{0, 7, 255}));
  EXPECT_EQ(flags.get(), (std::vector<bool>{true, false, true}));
  EXPECT_EQ(counts.get(), (std::vector<std::int64_t>{-1, 0, 1}));
  EXPECT_EQ(gains.get(), (std::vector<double>{0.5, -1.0}));
  EXPECT_EQ(names.get(), (std::vector<std::string>{"one", "two words", ""}));
  EXPECT_TRUE(empty.get().empty());
  EXPECT_FALSE(speed.updated());

  flag.set(false);
  count.set(-7);
  speed.set(2.25);
  frame.set("odom");
  flags.set({});
  names.set({"x"});
  gains.set({1.0, 2.0, 3.0});
  EXPECT_FALSE(flag.get());
  EXPECT_EQ(count.get(), -7);
  EXPECT_EQ(speed.get(), 2.25);
  EXPECT_EQ(frame.get(), "odom");
  EXPECT_TRUE(flags.get().empty());
  EXPECT_EQ(names.get(), (std::vector<std::string>{"x"}));
  EXPECT_EQ(gains.get().size(), 3u);
  EXPECT_FALSE(speed.updated()) << "its own change is not news to the one who made it";
  node.serve_parameters();

  // A parameter outlives its component, and can be moved.
  auto moved = std::move(speed);
  {
    owned.reset();
  }
  EXPECT_EQ(moved.get(), 2.25);
  moved.set(0.5);
  EXPECT_EQ(moved.get(), 0.5);
}

TEST(Param, one_nobody_gave_is_not_given)
{
  Domain domain;
  auto node = domain.component("node");
  EXPECT_FALSE(node.param_given("max_speed"));
  auto speed = node.param("max_speed", 1.0);
  EXPECT_FALSE(node.param_given("max_speed"));
}

TEST(Param, a_component_takes_them_from_the_arguments_it_is_given)
{
  Domain domain;
  setenv("CROM_SHM_DIR", domain.dir().c_str(), 1);
  setenv("ROS_DOMAIN_ID", "6", 1);
  // A domain of the environment starts its daemon, which would outlive the test.
  setenv("CROM_AUTOSTART", "0", 1);
  crom::Component fast("fast", "/", {"prog", "--ros-args", "-p", "max_speed:=2.5"});
  crom::Component slow("slow", "/", {"prog", "--ros-args", "-p", "max_speed:=0.25", "-p", "fast:label:=x"});
  crom::Component bare("bare", "/", std::vector<std::string>{});
  EXPECT_TRUE(fast.param_given("max_speed"));
  EXPECT_TRUE(slow.param_given("max_speed"));
  EXPECT_FALSE(slow.param_given("label"));
  EXPECT_FALSE(bare.param_given("max_speed"));
  EXPECT_DOUBLE_EQ(fast.param("max_speed", 1.0).get(), 2.5);
  EXPECT_DOUBLE_EQ(slow.param("max_speed", 1.0).get(), 0.25);
  EXPECT_DOUBLE_EQ(bare.param("max_speed", 1.0).get(), 1.0);
  // A required one: given, its value; not given, the component cannot have it.
  crom::ParamOptions required;
  required.required = true;
  EXPECT_DOUBLE_EQ(fast.param("max_speed", 0.0, required).get(), 2.5);
  EXPECT_THROW(bare.param("radius", 0.0, required), crom::Error);
  EXPECT_THROW(
    crom::Component("broken", "/", {"prog", "--ros-args", "--params-file", "/nonexistent/params.yaml"}),
    crom::Error);
  unsetenv("CROM_SHM_DIR");
  unsetenv("ROS_DOMAIN_ID");
  unsetenv("CROM_AUTOSTART");
}

TEST(Param, what_was_declared_is_what_is_admitted)
{
  Domain domain;
  auto node = domain.component("node");
  crom::ParamOptions limits;
  limits.description = "how fast";
  limits.range = {0.0, 2.0};
  auto speed = node.param("speed", 1.0, limits);
  speed.set(2.0);
  EXPECT_EQ(status_of([&] {speed.set(2.5);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {speed.set(std::numeric_limits<double>::quiet_NaN());}), crom::Status::Argument);
  EXPECT_EQ(speed.get(), 2.0);
  crom::ParamOptions fixed;
  fixed.read_only = true;
  auto wheels = node.param("wheels", 4, fixed);
  EXPECT_EQ(status_of([&] {wheels.set(3);}), crom::Status::Argument);
  EXPECT_EQ(wheels.get(), 4);

  // Declared again the same way: another handle of the same parameter, with the value it
  // has now.
  auto same = node.param("speed", 0.25, limits);
  EXPECT_EQ(same.get(), speed.get());
  // What cannot be declared: again with other limits or as another type, a name that is
  // none, a default outside its limits, limits that are none.
  EXPECT_EQ(status_of([&] {node.param("speed", 1.0);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {node.param("speed", 1, limits);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {node.param("two words", 1.0);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {node.param("", 1.0);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {node.param("far", 9.0, limits);}), crom::Status::Argument);
  crom::ParamOptions upside_down;
  upside_down.range = {2.0, 1.0};
  EXPECT_EQ(status_of([&] {node.param("upside_down", 1.5, upside_down);}), crom::Status::Argument);
  // None of them was left half declared.
  EXPECT_EQ(node.param("far", 1.0, limits).get(), 1.0);
}

TEST(Param, the_whole_configuration_of_a_component_can_be_read)
{
  Domain domain;
  auto node = domain.component("node");
  EXPECT_TRUE(node.param_names().empty());
  EXPECT_TRUE(node.param_values().empty());
  auto speed = node.param("speed", 1.5);
  auto flag = node.param("flag", true);
  auto count = node.param("count", 3);
  auto frame = node.param("frame", "map");
  auto bytes = node.param("bytes", std::vector<std::uint8_t>{0, 255});
  auto flags = node.param("flags", std::vector<bool>{true, false});
  auto counts = node.param("counts", std::vector<std::int64_t>{-1, 1});
  auto gains = node.param("controller.gains", std::vector<double>{1.0, 0.5});
  auto names = node.param("names", std::vector<std::string>{"a", "b c"});
  auto none = node.param("none", std::vector<std::string>{});

  // In order, whatever the order they were declared in.
  EXPECT_EQ(
    node.param_names(),
    (std::vector<std::string>{"bytes", "controller.gains", "count", "counts", "flag", "flags", "frame",
      "names", "none", "speed"}));
  auto values = node.param_values();
  ASSERT_EQ(values.size(), 10u);
  EXPECT_EQ(values.at("speed"), crom::ParamValue(1.5));
  EXPECT_EQ(values.at("flag"), crom::ParamValue(true));
  EXPECT_EQ(values.at("count"), crom::ParamValue(std::int64_t{3}));
  EXPECT_EQ(values.at("frame"), crom::ParamValue(std::string("map")));
  EXPECT_EQ(values.at("bytes"), crom::ParamValue(std::vector<std::uint8_t>{0, 255}));
  EXPECT_EQ(values.at("flags"), crom::ParamValue(std::vector<bool>{true, false}));
  EXPECT_EQ(values.at("counts"), crom::ParamValue(std::vector<std::int64_t>{-1, 1}));
  EXPECT_EQ(values.at("controller.gains"), crom::ParamValue(std::vector<double>{1.0, 0.5}));
  EXPECT_EQ(values.at("names"), crom::ParamValue(std::vector<std::string>{"a", "b c"}));
  EXPECT_EQ(values.at("none"), crom::ParamValue(std::vector<std::string>{}));
  // The type of each is the one it was declared with.
  EXPECT_TRUE(std::holds_alternative<std::int64_t>(values.at("count")));
  EXPECT_TRUE(std::holds_alternative<double>(values.at("speed")));

  // The values of now, every time.
  speed.set(0.25);
  names.set({"z"});
  values = node.param_values();
  EXPECT_EQ(std::get<double>(values.at("speed")), 0.25);
  EXPECT_EQ(std::get<std::vector<std::string>>(values.at("names")), (std::vector<std::string>{"z"}));
}

TEST(Param, frozen_they_do_not_change_until_they_are_let_go)
{
  Domain domain;
  auto node = domain.component("node");
  auto speed = node.param("speed", 1.5);
  node.unfreeze_parameters();  // nothing to let go: nothing happens
  speed.set(1.0);

  node.freeze_parameters("the configuration is signed");
  try {
    speed.set(2.0);
    FAIL() << "a frozen parameter changed";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Argument);
    EXPECT_NE(std::string(e.what()).find("cannot be changed: the configuration is signed"), std::string::npos)
      << e.what();
  }
  EXPECT_EQ(speed.get(), 1.0);
  EXPECT_FALSE(speed.updated());
  // They are read, and new ones declared; those do not change either.
  EXPECT_EQ(std::get<double>(node.param_values().at("speed")), 1.0);
  auto late = node.param("late", 1);
  EXPECT_EQ(status_of([&] {late.set(2);}), crom::Status::Argument);

  node.unfreeze_parameters();
  speed.set(2.0);
  late.set(2);
  EXPECT_EQ(speed.get(), 2.0);
  EXPECT_EQ(late.get(), 2);
}

TEST(Param, a_step_reads_one_value_from_start_to_end)
{
  Domain domain;
  auto node = domain.component("node");
  auto speed = node.param("speed", 1.0);
  std::vector<double> seen;
  const auto report = node.run(
    crom::Schedule::every(1ms).max_cycles(5).handle_signals(false), crom::Inputs(),
    [&](crom::Cycle & cycle) {
      // Changed from inside between two reads: seen at the next read, as any change is.
      const double before = speed.get();
      if (cycle.number() == 2) {
        speed.set(3.0);
      }
      seen.push_back(before);
    });
  EXPECT_EQ(report.steps, 5u);
  EXPECT_EQ(seen, (std::vector<double>{1.0, 1.0, 3.0, 3.0, 3.0}));
}

using crom::example_interfaces::action::Fibonacci;

namespace
{

Fibonacci::Goal order(std::int32_t n)
{
  Fibonacci::Goal goal;
  goal.order = n;
  return goal;
}

// One step of a server that pursues one goal at a time: a number per step.
void fibonacci_step(crom::ActionServer<Fibonacci> & server, std::vector<std::int32_t> & sequence)
{
  const auto * goal = server.goal();
  if (goal == nullptr) {
    return;
  }
  if (server.started()) {
    sequence = {0, 1};
  }
  Fibonacci::Result so_far;
  so_far.sequence = sequence;
  if (server.stop_requested()) {
    server.canceled(so_far);
  } else if (sequence.size() >= static_cast<std::size_t>(goal->order) + 2) {
    server.succeed(so_far);
  } else {
    sequence.push_back(sequence[sequence.size() - 1] + sequence[sequence.size() - 2]);
    Fibonacci::Feedback news;
    news.sequence = sequence;
    server.feedback(news);
  }
}

}  // namespace

TEST(Action, one_goal_at_a_time_and_nothing_to_keep_track_of)
{
  Domain domain;
  auto node = domain.component("node");
  auto client = node.action_client<Fibonacci>("/fibonacci");
  EXPECT_FALSE(client.server_ready());
  auto server = node.serve_action<Fibonacci>("/fibonacci");
  server.accept_if([](const Fibonacci::Goal & goal) {return goal.order >= 0;});
  EXPECT_TRUE(client.server_ready());
  std::vector<std::int32_t> sequence;
  // Nothing to do, and nothing that can be said about no goal.
  EXPECT_EQ(server.goal(), nullptr);
  EXPECT_FALSE(server.started());
  EXPECT_FALSE(server.stop_requested());
  EXPECT_EQ(status_of([&] {server.feedback(Fibonacci::Feedback());}), crom::Status::Message);
  EXPECT_EQ(status_of([&] {server.succeed(Fibonacci::Result());}), crom::Status::Message);
  EXPECT_FALSE(client.busy());
  EXPECT_FALSE(client.feedback());
  EXPECT_FALSE(client.result());
  client.stop();

  // A goal: sent, followed step by step, and reached.
  client.send(order(3));
  EXPECT_TRUE(client.busy());
  std::vector<std::size_t> seen;
  std::optional<crom::Outcome<Fibonacci>> ended;
  for (int i = 0; i < 20 && !ended; ++i) {
    fibonacci_step(server, sequence);
    if (const auto news = client.feedback()) {
      seen.push_back(news->sequence.size());
    }
    ended = client.result();
  }
  EXPECT_EQ(seen, (std::vector<std::size_t>{3, 4, 5}));
  ASSERT_TRUE(ended);
  EXPECT_EQ(ended->status, crom::GoalStatus::Succeeded);
  EXPECT_EQ(ended->result.sequence, (std::vector<std::int32_t>{0, 1, 1, 2, 3}));
  EXPECT_FALSE(client.busy());
  EXPECT_FALSE(client.result()) << "the end of a goal is told once";

  // A goal the server does not take never reaches its step.
  client.send(order(-1));
  fibonacci_step(server, sequence);
  EXPECT_EQ(server.goal(), nullptr);
  EXPECT_EQ(status_of([&] {client.result();}), crom::Status::Unanswered);

  // Stopped by whoever asked for it.
  client.send(order(30));
  fibonacci_step(server, sequence);
  fibonacci_step(server, sequence);
  client.stop();
  fibonacci_step(server, sequence);
  ended.reset();
  for (int i = 0; i < 5 && !ended; ++i) {
    server.goal();
    ended = client.result();
  }
  ASSERT_TRUE(ended);
  EXPECT_EQ(ended->status, crom::GoalStatus::Canceled);
  EXPECT_EQ(ended->result.sequence, (std::vector<std::int32_t>{0, 1, 1, 2}));

  // A newer goal takes the place of the one in progress, which is given up.
  auto other = node.action_client<Fibonacci>("/fibonacci");
  client.send(order(30));
  fibonacci_step(server, sequence);
  other.send(order(1));
  std::optional<crom::Outcome<Fibonacci>> first, second;
  for (int i = 0; i < 20 && !(first && second); ++i) {
    fibonacci_step(server, sequence);
    if (!first) {first = client.result();}
    if (!second) {second = other.result();}
  }
  ASSERT_TRUE(first && second);
  EXPECT_EQ(first->status, crom::GoalStatus::Aborted);
  EXPECT_EQ(second->status, crom::GoalStatus::Succeeded);
  EXPECT_EQ(second->result.sequence, (std::vector<std::int32_t>{0, 1, 1}));
  // Told to reject while busy instead.
  server.when_busy(crom::WhenBusy::Reject);
  client.send(order(2));
  fibonacci_step(server, sequence);
  other.send(order(1));
  fibonacci_step(server, sequence);
  EXPECT_EQ(status_of([&] {other.result();}), crom::Status::Unanswered);
}

TEST(Action, several_goals_at_once)
{
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve_action_goals<Fibonacci>("/fibonacci");
  std::vector<crom::ActionClient<Fibonacci>> clients;
  for (int i = 0; i < 3; ++i) {
    clients.push_back(node.action_client<Fibonacci>("/fibonacci"));
  }
  EXPECT_FALSE(server.take_goal());
  EXPECT_TRUE(server.pursued().empty());
  clients[0].send(order(3));
  clients[1].send(order(5));
  clients[2].send(order(-1));

  // Three goals asked for, in order: the ones with a sense are taken.
  server.poll();
  std::vector<crom::GoalId> taken;
  std::vector<std::int32_t> orders;
  while (auto asked = server.take_goal()) {
    orders.push_back(asked->second.order);
    taken.push_back(asked->first);
    if (asked->second.order >= 0) {
      server.accept(asked->first);
    } else {
      server.reject(asked->first);
    }
  }
  EXPECT_EQ(orders, (std::vector<std::int32_t>{3, 5, -1}));
  ASSERT_EQ(taken.size(), 3u);
  EXPECT_EQ(server.status(taken[0]), crom::GoalStatus::Executing);
  EXPECT_EQ(server.status(taken[2]), crom::GoalStatus::Unknown);
  const auto pursued = server.pursued();
  EXPECT_EQ(pursued.size(), 2u);
  EXPECT_NE(std::find(pursued.begin(), pursued.end(), taken[1]), pursued.end());
  EXPECT_EQ(status_of([&] {clients[2].result();}), crom::Status::Unanswered);

  // News for each goal reach its own client.
  Fibonacci::Feedback news;
  news.sequence = {0, 1, 1};
  server.feedback(taken[0], news);
  const auto heard = clients[0].feedback();
  ASSERT_TRUE(heard);
  EXPECT_EQ(heard->sequence, news.sequence);
  EXPECT_FALSE(clients[1].feedback());

  // One asked to stop: the server is told which, and says how it ended.
  clients[1].stop();
  server.poll();
  const auto stop = server.take_cancel();
  ASSERT_TRUE(stop);
  EXPECT_EQ(*stop, taken[1]);
  EXPECT_EQ(server.status(taken[1]), crom::GoalStatus::Canceling);
  EXPECT_FALSE(server.take_cancel());
  Fibonacci::Result partial, done;
  partial.sequence = {0, 1};
  done.sequence = {0, 1, 1, 2};
  server.canceled(taken[1], partial);
  server.succeed(taken[0], done);
  server.poll();
  const auto first = clients[0].result();
  const auto second = clients[1].result();
  ASSERT_TRUE(first && second);
  EXPECT_EQ(first->status, crom::GoalStatus::Succeeded);
  EXPECT_EQ(first->result.sequence, done.sequence);
  EXPECT_EQ(second->status, crom::GoalStatus::Canceled);
  EXPECT_EQ(second->result.sequence, partial.sequence);
  EXPECT_TRUE(server.pursued().empty());
  EXPECT_EQ(server.status(taken[0]), crom::GoalStatus::Succeeded);
  // A goal that is not pursued gets no news.
  EXPECT_NE(status_of([&] {server.feedback(taken[2], news);}), static_cast<crom::Status>(0));
}

TEST(Action, asking_and_waiting_all_in_one_but_never_in_a_step)
{
  Domain domain;
  auto node = domain.component("node");
  auto client = node.action_client<Fibonacci>("/fibonacci");
  // Nobody serves: said after the time given, not for ever.
  EXPECT_EQ(status_of([&] {client.ask(order(1), 60ms);}), crom::Status::Unanswered);

  std::atomic<bool> stop{false};
  std::thread worker([&] {
      auto other = domain.component("server");
      auto server = other.serve_action<Fibonacci>("/fibonacci");
      server.accept_if([](const Fibonacci::Goal & goal) {return goal.order >= 0;});
      std::vector<std::int32_t> sequence;
      other.run(
        crom::Schedule::every(2ms).handle_signals(false), crom::Inputs(), [&](crom::Cycle & cycle) {
          if (stop) {
            cycle.stop();
          }
          fibonacci_step(server, sequence);
        });
    });
  std::vector<std::size_t> lengths;
  const auto outcome = client.ask(
    order(6), 20s, [&](const Fibonacci::Feedback & news) {lengths.push_back(news.sequence.size());});
  EXPECT_EQ(outcome.status, crom::GoalStatus::Succeeded);
  EXPECT_EQ(outcome.result.sequence, (std::vector<std::int32_t>{0, 1, 1, 2, 3, 5, 8, 13}));
  ASSERT_FALSE(lengths.empty());
  EXPECT_EQ(lengths.back(), 8u);
  // Not taken, and too slow for the time given: both said, and the slow one is stopped.
  EXPECT_EQ(status_of([&] {client.ask(order(-1), 20s);}), crom::Status::Unanswered);
  EXPECT_EQ(status_of([&] {client.ask(order(40), 30ms);}), crom::Status::Unanswered);
  EXPECT_EQ(client.ask(order(0), 20s).result.sequence, (std::vector<std::int32_t>{0, 1}));

  // In a step waiting is refused, and nothing is sent: send, and look later.
  crom::Status refused{};
  std::optional<crom::Outcome<Fibonacci>> ended;
  node.run(
    crom::Schedule::every(2ms).max_cycles(200).handle_signals(false), crom::Inputs(),
    [&](crom::Cycle & cycle) {
      if (cycle.number() == 1) {
        refused = status_of([&] {client.ask(order(3), 20s);});
        EXPECT_FALSE(client.busy());
        client.send(order(3));
      }
      if (auto outcome = client.result()) {
        ended = std::move(outcome);
        cycle.stop();
      }
    });
  EXPECT_EQ(refused, crom::Status::WouldBlock);
  ASSERT_TRUE(ended);
  EXPECT_EQ(ended->result.sequence, (std::vector<std::int32_t>{0, 1, 1, 2, 3}));
  stop = true;
  worker.join();
}

TEST(Action, without_a_filter_the_first_goal_is_taken)
{
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve_action<Fibonacci>("/fibonacci");
  auto client = node.action_client<Fibonacci>("/fibonacci");
  EXPECT_EQ(server.goal(), nullptr);
  // Any goal, even one a filter would refuse: the core takes it, and the step reads it.
  client.send(order(-7));
  const auto * goal = server.goal();
  ASSERT_NE(goal, nullptr);
  EXPECT_EQ(goal->order, -7);
  EXPECT_TRUE(server.started());
  ASSERT_NE(server.goal(), nullptr);
  EXPECT_FALSE(server.started());
  server.abort(Fibonacci::Result());
  std::optional<crom::Outcome<Fibonacci>> ended;
  // goal() is also what attends whoever asks for the result.
  for (int i = 0; i < 200 && !ended; ++i) {
    EXPECT_EQ(server.goal(), nullptr);
    ended = client.result();
  }
  ASSERT_TRUE(ended);
  EXPECT_EQ(ended->status, crom::GoalStatus::Aborted);
}

TEST(Action, a_filter_that_throws_refuses_the_goal_and_says_so)
{
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve_action<Fibonacci>("/fibonacci");
  int judged = 0;
  server.accept_if(
    [&](const Fibonacci::Goal & goal) {
      ++judged;
      if (goal.order > 100) {
        throw std::runtime_error("too long to judge");
      }
      return goal.order >= 0;
    });
  auto client = node.action_client<Fibonacci>("/fibonacci");

  // A filter that throws: refused, and its exception reaches the step.
  client.send(order(1000));
  EXPECT_THROW(server.goal(), std::runtime_error);
  EXPECT_EQ(judged, 1);
  EXPECT_EQ(status_of([&] {client.result();}), crom::Status::Unanswered);
  EXPECT_EQ(server.goal(), nullptr);

  // A goal taken after the one that failed: the next call gives it, as a new one.
  auto other = node.action_client<Fibonacci>("/fibonacci");
  client.send(order(1000));
  other.send(order(3));
  EXPECT_THROW(server.goal(), std::runtime_error);
  const auto * goal = server.goal();
  ASSERT_NE(goal, nullptr);
  EXPECT_EQ(goal->order, 3);
  EXPECT_TRUE(server.started());
  // Then it is the same goal, not a new one.
  ASSERT_NE(server.goal(), nullptr);
  EXPECT_FALSE(server.started());
  // The filter refuses without failing: nothing said.
  server.succeed(Fibonacci::Result());
  client.send(order(-1));
  EXPECT_EQ(server.goal(), nullptr);
  EXPECT_EQ(status_of([&] {client.result();}), crom::Status::Unanswered);
}

TEST(Action, a_client_waits_for_what_happens_to_its_goal_but_never_in_a_step)
{
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve_action<Fibonacci>("/fibonacci");
  auto client = node.action_client<Fibonacci>("/fibonacci");
  EXPECT_EQ(status_of([&] {client.wait(-1ms);}), crom::Status::Argument);
  client.send(order(2));
  std::vector<std::int32_t> sequence;
  std::optional<crom::Outcome<Fibonacci>> ended;
  int news = 0;
  for (int i = 0; i < 50 && !ended; ++i) {
    fibonacci_step(server, sequence);
    EXPECT_TRUE(client.wait(5s)) << "a step of the server is something that happened";
    if (client.feedback()) {
      ++news;
    }
    ended = client.result();
  }
  ASSERT_TRUE(ended);
  EXPECT_EQ(ended->status, crom::GoalStatus::Succeeded);
  EXPECT_GE(news, 1);
  // Nothing more happens: it gives up at the time given.
  const auto start = std::chrono::steady_clock::now();
  client.wait(30ms);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 2s);

  crom::Status refused{};
  node.run(
    crom::Schedule::every(1ms).max_cycles(1).handle_signals(false), crom::Inputs(),
    [&](crom::Cycle &) {refused = status_of([&] {client.wait(10ms);});});
  EXPECT_EQ(refused, crom::Status::WouldBlock);
  crom::ActionClient<Fibonacci> unmade;
  EXPECT_EQ(status_of([&] {unmade.wait(1ms);}), crom::Status::Argument);
}

TEST(Service, serve_answers_the_rest_and_reports_the_first_failure)
{
  Domain domain;
  auto node = domain.component("node");
  auto server = node.serve<AddTwoInts>("/add");
  auto client = node.client<AddTwoInts>("/add");
  auto broken = node.client<Short>("/add");
  // Unreadable first, then one whose answer throws, then a good one.
  broken.call(crom::std_msgs::msg::Empty{});
  client.call(numbers(13, 0));
  client.call(numbers(2, 2));
  int asked = 0;
  auto picky = [&](const AddTwoInts::Request & request) {
      ++asked;
      if (request.a == 13) {
        throw std::runtime_error("unlucky");
      }
      return add(request);
    };
  EXPECT_EQ(status_of([&] {server.serve(picky);}), crom::Status::Message);
  EXPECT_EQ(asked, 2) << "the unreadable one never reaches the answer";
  auto answer = client.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->first, 2u);
  EXPECT_EQ(answer->second.sum, 4);
  EXPECT_FALSE(client.take());
  EXPECT_FALSE(broken.take());
  // The answer that throws first: its exception, as it was thrown.
  client.call(numbers(13, 1));
  broken.call(crom::std_msgs::msg::Empty{});
  client.call(numbers(3, 3));
  EXPECT_THROW(server.serve(picky), std::runtime_error);
  answer = client.take();
  ASSERT_TRUE(answer);
  EXPECT_EQ(answer->second.sum, 6);
  // A CROM error thrown by the answer keeps its status.
  client.call(numbers(1, 1));
  EXPECT_EQ(
    status_of([&] {
      server.serve([](const AddTwoInts::Request &) -> AddTwoInts::Response {
        throw crom::Error(crom::Status::Transform, "no frame");
      });
    }), crom::Status::Transform);
  EXPECT_FALSE(client.take());
  // All good: how many were answered.
  client.call(numbers(1, 1));
  client.call(numbers(2, 1));
  EXPECT_EQ(server.serve(add), 2u);
  EXPECT_EQ(server.serve(add), 0u);
  crom::Server<AddTwoInts> unmade;
  EXPECT_EQ(status_of([&] {unmade.serve(add);}), crom::Status::Argument);
}

TEST(Schedule, at_most_is_checked_by_the_core_and_no_clock_has_no_period)
{
  for (const double hz : {0.0, -1.0, 1e-300, 1e-12, 1e12, std::nan(""),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_EQ(status_of([&] {crom::hz(10.0).at_most(hz);}), crom::Status::Argument) << hz;
  }
  EXPECT_NO_THROW(crom::hz(10.0).at_most(100.0));
  EXPECT_NO_THROW(crom::hz(10.0).at_most(0.5));
  Domain domain;
  auto node = domain.component("node");
  auto input = node.connect_in<String>("/no_clock");
  auto server = node.serve<AddTwoInts>("/no_clock_add");
  EXPECT_EQ(crom::on_new_data(input).period(), 0ns);
  EXPECT_EQ(crom::on_request(server).period(), 0ns);
}


// Activities and loops (D-87): the core runs them in its threads and calls the steps back.
TEST(Activities, run_with_a_chain_a_shared_state_and_a_mailbox)
{
  Domain domain;
  auto system = domain.component("system");
  auto worker = domain.component("worker");
  worker.follow(system);
  crom::Shared<String> speed("speed");
  crom::Mailbox<String> notices("notices", 4);
  auto writer = speed.writer();
  auto reader = speed.reader();
  auto sender = notices.sender();
  auto receiver = notices.receiver();
  std::atomic<int> planned{0}, controlled{0}, braked{0}, changed_inside{0};
  std::vector<int> transitions;
  std::set<std::thread::id> threads;
  std::mutex threads_mutex;

  system.activity(
    "plan", every(5ms).outputs(writer, sender), [&](crom::Cycle & cycle) {
      writer.write().data = std::to_string(cycle.number());
      writer.publish();
      if (cycle.number() == 3) {
        EXPECT_TRUE(sender.send(text("brake")));
      }
      {
        std::lock_guard<std::mutex> lock(threads_mutex);
        threads.insert(std::this_thread::get_id());
      }
      if (++planned >= 30) {
        cycle.stop();
      }
    });
  crom::Activity control("control", every(1ms));
  control.add(
    worker, crom::Ports(reader, receiver), [&](crom::Cycle &) {
      receiver.drain([&](const String & notice) {EXPECT_EQ(notice.data, "brake"); ++braked;});
      const String * first = reader.get();
      const std::string seen = first ? first->data : "";
      std::this_thread::sleep_for(200us);
      const String * again = reader.get();
      if ((again ? again->data : "") != seen) {
        ++changed_inside;
      }
      std::lock_guard<std::mutex> lock(threads_mutex);
      threads.insert(std::this_thread::get_id());
      ++controlled;
    });
  system.set_on_transition(
    [&](crom::Transition t) {
      transitions.push_back(static_cast<int>(t));
      return true;
    });
  const auto reports = crom::run(system, control);
  ASSERT_EQ(reports.activities.size(), 1u);
  ASSERT_EQ(reports.chains.size(), 1u);
  EXPECT_EQ(reports.activities[0].stop, crom::Stop::Step);
  EXPECT_EQ(reports.chains[0].whole.stop, crom::Stop::Together);
  ASSERT_EQ(reports.chains[0].stages.size(), 1u);
  EXPECT_EQ(reports.chains[0].stages[0].steps, static_cast<std::uint64_t>(controlled.load()));
  EXPECT_EQ(planned.load(), 30);
  EXPECT_GT(controlled.load(), 60);
  EXPECT_EQ(braked.load(), 1);
  EXPECT_EQ(changed_inside.load(), 0) << "a shared value changed inside a step";
  EXPECT_EQ(transitions, (std::vector<int>{1, 3}));
  // Two threads made by the core, none of them this one.
  EXPECT_EQ(threads.size(), 2u);
  EXPECT_EQ(threads.count(std::this_thread::get_id()), 0u);
}

// The cycles of a sequence (counted by its first stage) in which its last stage ran: "a"
// raises a trigger in the cycles of `raise_in`; "b" runs every hour by the clock (once, in
// its first cycle) and on the trigger, at most `at_most` times per second if not zero.
static std::vector<std::uint64_t> triggered_cycles(
  const std::vector<std::uint64_t> & raise_in, std::uint64_t cycles, double at_most = 0.0)
{
  Domain domain;
  auto a = domain.component("a");
  auto b = domain.component("b");
  std::uint64_t now = 0;
  std::vector<std::uint64_t> ran;
  crom::Sequence sequence;
  auto news = sequence.trigger("news");
  EXPECT_EQ(news.name(), "news");
  sequence.add(
    a, [&](crom::Cycle & cycle) {
      now = cycle.number();
      if (std::find(raise_in.begin(), raise_in.end(), now) != raise_in.end()) {
        news.raise();
      }
    }).raises(news);
  auto & listener = sequence.add(b, [&](crom::Cycle &) {ran.push_back(now);});
  listener.every(std::chrono::hours(1)).on(news);
  if (at_most > 0.0) {
    listener.at_most(at_most);
  }
  const auto report = sequence.run(every(10ms).max_cycles(cycles));
  EXPECT_EQ(report.whole.steps, cycles);
  EXPECT_EQ(report.stages[1].steps, ran.size());
  return ran;
}

TEST(Triggers, a_stage_runs_in_the_cycle_a_stage_before_it_raises_its_trigger)
{
  using Cycles = std::vector<std::uint64_t>;
  EXPECT_EQ(triggered_cycles({}, 12), (Cycles{1})) << "by the clock alone";
  EXPECT_EQ(triggered_cycles({4, 5, 9}, 12), (Cycles{1, 4, 5, 9}));
}

TEST(Triggers, a_stage_runs_at_most_as_often_as_it_says)
{
  using Cycles = std::vector<std::uint64_t>;
  // Raised in every cycle from the second; at most every 4 cycles (25 Hz at 10 ms). The
  // last one waits and is served in 13, though nothing is raised then.
  EXPECT_EQ(
    triggered_cycles({2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}, 14, 25.0), (Cycles{1, 5, 9, 13}));
}

// D-156: a stage on a trigger by data runs as soon as data comes, between the cycles of its
// sequence, and its step is told which topic brought it.
TEST(Triggers, a_stage_on_a_topic_trigger_runs_as_soon_as_data_comes)
{
  Domain domain;
  auto writer = domain.component("writer");
  auto listener = domain.component("listener");
  auto out = writer.connect_out<String>("/news");
  crom::Sequence sequence;
  const crom::TopicTrigger data = sequence.trigger("data", {"/news", "/other"});
  EXPECT_EQ(data.topics().size(), 2u);
  EXPECT_FALSE(data.fired()) << "nothing before it runs";
  EXPECT_FALSE(data.has_new("/news")) << "nor by name";
  struct Told
  {
    std::chrono::steady_clock::time_point when;
    bool fired, by_name, by_place, other, nowhere, far;
  };
  std::vector<Told> told;
  sequence.add(
    listener, [&](crom::Cycle &) {
      told.push_back(
        {std::chrono::steady_clock::now(), data.fired(), data.has_new("/news"), data.has_new(0),
          data.has_new("/other"), data.has_new("/nowhere"), data.has_new(70)});
    }).every(std::chrono::hours(1)).on(data).at_most(100.0);
  std::chrono::steady_clock::time_point published;
  std::thread publisher([&] {
      std::this_thread::sleep_for(250ms);
      String message;
      message.data = "news";
      published = std::chrono::steady_clock::now();
      out.set(message);
    });
  sequence.run(every(200ms).max_cycles(4));
  publisher.join();
  std::vector<Told> runs;
  std::copy_if(told.begin(), told.end(), std::back_inserter(runs), [](const Told & t) {return t.fired;});
  ASSERT_EQ(runs.size(), 1u);
  EXPECT_TRUE(runs[0].by_name && runs[0].by_place);
  EXPECT_FALSE(runs[0].other || runs[0].nowhere || runs[0].far);
  // Seen at once, not at the next cycle of the clock (up to 200 ms later).
  EXPECT_LT(runs[0].when - published, 100ms);
  EXPECT_THROW(sequence.trigger("empty", std::vector<std::string>{}), crom::Error);
}

// D-162: a trigger on inputs the stage does not own follows them when they move.
TEST(Triggers, a_trigger_on_inputs_follows_an_input_that_moves)
{
  Domain domain;
  auto writer = domain.component("writer");
  auto listener = domain.component("listener");
  auto news_out = writer.connect_out<String>("/news");
  auto moved_out = writer.connect_out<String>("/moved");
  auto news = listener.connect_in<String>("/news");
  crom::Sequence sequence;
  const crom::TopicTrigger data = sequence.trigger_on_ports("data", crom::Inputs(news));
  EXPECT_EQ(data.topics(), (std::vector<std::string>{"/news"}));
  std::vector<std::pair<bool, bool>> fired;
  sequence.add(
    listener, [&](crom::Cycle &) {
      if (data.fired()) {
        fired.emplace_back(data.has_new(0), data.has_new("/moved"));
      }
      const bool heard = news.updated();
      // The first message moves the input, as a program may.
      if (heard && news.topic() == "/news") {
        news.remap("/moved");
      }
    }).every(std::chrono::hours(1)).on(data).at_most(100.0);
  std::thread publisher([&] {
      String message;
      message.data = "x";
      std::this_thread::sleep_for(250ms);
      news_out.set(message);
      std::this_thread::sleep_for(250ms);
      moved_out.set(message);
    });
  sequence.run(every(300ms).max_cycles(3));
  publisher.join();
  ASSERT_EQ(fired.size(), 2u);
  EXPECT_TRUE(fired[0].first && !fired[0].second);
  EXPECT_TRUE(fired[1].first && fired[1].second) << "the trigger watches /moved now";
  EXPECT_EQ(data.topics(), (std::vector<std::string>{"/moved"}));
  EXPECT_THROW(sequence.trigger("names", {"/n"}).watch(crom::Inputs(news)), crom::Error);
}

// D-162: a trigger on inputs made with none watches what it is given later.
TEST(Triggers, a_trigger_on_inputs_made_empty_watches_what_it_is_given_later)
{
  Domain domain;
  auto writer = domain.component("writer");
  auto listener = domain.component("listener");
  auto out = writer.connect_out<String>("/late");
  auto late = listener.connect_in<String>("/late");
  crom::Sequence sequence;
  const crom::TopicTrigger data = sequence.trigger_on_ports("data", crom::Inputs());
  EXPECT_TRUE(data.topics().empty());
  std::atomic<int> fired{0};
  sequence.add(
    listener, [&](crom::Cycle &) {
      if (data.fired()) {
        ++fired;
      }
    }).every(std::chrono::hours(1)).on(data).at_most(100.0);
  std::thread publisher([&] {
      String message;
      message.data = "x";
      std::this_thread::sleep_for(250ms);
      data.watch(crom::Inputs(late));
      std::this_thread::sleep_for(100ms);
      out.set(message);
    });
  sequence.run(every(250ms).max_cycles(3));
  publisher.join();
  EXPECT_EQ(fired.load(), 1);
  EXPECT_EQ(data.topics(), (std::vector<std::string>{"/late"}));
}

TEST(Triggers, a_stage_runs_on_the_data_of_its_own_inputs)
{
  Domain domain;
  auto writer = domain.component("writer");
  auto listener = domain.component("listener");
  auto out = writer.connect_out<String>("/scan");
  auto scan = listener.connect_in<String>("/scan");
  int got = 0;
  crom::Sequence chain;
  chain.add(
    listener, crom::Inputs(scan), [&](crom::Cycle &) {
      if (scan.updated()) {
        ++got;
      }
    }).every(std::chrono::hours(1)).on_new_data();
  std::thread publisher([&] {
      std::this_thread::sleep_for(250ms);
      String message;
      message.data = "scan";
      out.set(message);
    });
  chain.run(every(200ms).max_cycles(4));
  publisher.join();
  EXPECT_EQ(got, 1);
}

TEST(Triggers, a_trigger_is_raised_only_in_the_step_of_a_stage_that_declared_it)
{
  Domain domain;
  auto a = domain.component("a");
  auto b = domain.component("b");
  auto c = domain.component("c");
  crom::Sequence sequence;
  auto news = sequence.trigger("news");
  // Before anything runs.
  EXPECT_THROW(news.raise(), crom::Error);
  int refused = 0;
  int ran = 0;
  sequence.add(
    a, [&](crom::Cycle &) {
      try {
        news.raise();
      } catch (const crom::Error & e) {
        EXPECT_EQ(e.status(), crom::Status::Argument);
        ++refused;
      }
    });
  sequence.add(b, [&](crom::Cycle &) {}).raises(news);
  sequence.add(c, [&](crom::Cycle &) {++ran;}).every(std::chrono::hours(1)).on(news);
  sequence.run(every(2ms).max_cycles(8));
  EXPECT_EQ(refused, 8) << "a stage that did not declare it";
  EXPECT_EQ(ran, 1) << "nothing was raised";
  // After the run.
  EXPECT_THROW(news.raise(), crom::Error);
}

TEST(Triggers, what_cannot_work_is_said_before_anything_runs)
{
  Domain domain;
  auto a = domain.component("a");
  auto b = domain.component("b");
  const auto said = [&](const std::function<void(crom::Sequence &)> & build) {
      crom::Sequence sequence;
      build(sequence);
      try {
        sequence.run(every(2ms).max_cycles(3));
      } catch (const crom::Error & e) {
        return std::string(e.what());
      }
      return std::string("it ran");
    };
  // Listening to what no stage before raises.
  EXPECT_NE(
    said(
      [&](crom::Sequence & s) {
        auto t = s.trigger("news");
        s.add(a, [](crom::Cycle &) {}).every(1s).on(t);
        s.add(b, [](crom::Cycle &) {}).raises(t);
      }).find("which no stage before it raises"), std::string::npos);
  // A trigger nobody raises.
  EXPECT_NE(
    said(
      [&](crom::Sequence & s) {
        s.trigger("orphan");
        s.add(a, [](crom::Cycle &) {});
      }).find("a trigger no stage raises"), std::string::npos);
  // A stage that already runs in every cycle may listen too: nothing changes for it.
  {
    crom::Sequence every_cycle;
    auto t = every_cycle.trigger("news");
    int ran = 0;
    every_cycle.add(a, [](crom::Cycle &) {}).raises(t);
    every_cycle.add(b, [&](crom::Cycle &) {++ran;}).on(t);
    every_cycle.run(every(2ms).max_cycles(5));
    EXPECT_EQ(ran, 5);
  }
  // More often than its sequence.
  EXPECT_NE(
    said(
      [&](crom::Sequence & s) {
        auto t = s.trigger("news");
        s.add(a, [](crom::Cycle &) {}).raises(t);
        s.add(b, [](crom::Cycle &) {}).hz(50.0).on(t).at_most(10000.0);
      }).find("at_most is more often than its sequence"), std::string::npos);
  // A trigger of another sequence.
  crom::Sequence other;
  auto foreign = other.trigger("theirs");
  EXPECT_NE(
    said(
      [&](crom::Sequence & s) {
        auto t = s.trigger("ours");
        s.add(a, [](crom::Cycle &) {}).raises(t).raises(foreign);
        s.add(b, [](crom::Cycle &) {}).every(1s).on(t);
      }).find("the trigger 'theirs' is not of this sequence"), std::string::npos);
  // What is no rate.
  crom::Sequence sequence;
  EXPECT_THROW(sequence.add(a, [](crom::Cycle &) {}).at_most(0.0), crom::Error);
}

TEST(Quiet, a_component_configures_itself_again_with_new_rates_and_its_chains_go_on)
{
  Domain domain;
  auto system = domain.component("system");
  auto planner = domain.component("planner");
  std::vector<crom::Transition> planned;
  planner.follow(system, [&](crom::Transition t) {planned.push_back(t); return true;});
  auto rate = system.param("rate", 20.0);
  std::atomic<int> asked{0}, slow{0}, fast{0};
  std::atomic<bool> changed{false};
  crom::Activity rt("rt", every(2ms));
  rt.add(
    system, [&](crom::Cycle & cycle) {
      if (cycle.number() == 100) {
        system.when_quiet(
          [&] {
            EXPECT_TRUE(system.transition(crom::Transition::Deactivate));
            EXPECT_TRUE(system.transition(crom::Transition::Cleanup));
            rate.set(100.0);
            EXPECT_TRUE(system.transition(crom::Transition::Configure));
            EXPECT_TRUE(system.transition(crom::Transition::Activate));
            changed = true;
          });
      }
      if (cycle.number() == 200) {cycle.stop();}
    }).cycle("rt");
  rt.add(planner, [&](crom::Cycle &) {++(changed ? fast : slow);})
  .hz([&] {++asked; return rate.get();});
  crom::run(system, rt);
  // 200 ms at 20 Hz, and 200 ms at 100 Hz; asked once each time it was active.
  EXPECT_GE(slow, 3);
  EXPECT_LE(slow, 6);
  EXPECT_GE(fast, 14);
  EXPECT_LE(fast, 22);
  EXPECT_EQ(asked, 2);
  using T = crom::Transition;
  ASSERT_GE(planned.size(), 4u);
  const std::vector<T> wanted{T::Deactivate, T::Cleanup, T::Configure, T::Activate};
  EXPECT_NE(std::search(planned.begin(), planned.end(), wanted.begin(), wanted.end()), planned.end());
  EXPECT_EQ(status_of([&] {system.when_quiet(nullptr);}), crom::Status::Argument);
}

TEST(Quiet, what_its_code_throws_ends_the_run_and_what_is_left_is_freed)
{
  Domain domain;
  auto node = domain.component("node");
  auto kept = std::make_shared<int>(0);
  crom::Activity rt("rt", every(2ms));
  rt.add(
    node, [&, times = 0](crom::Cycle &) mutable {
      if (++times == 3) {
        node.when_quiet([] {throw std::runtime_error("the device is gone");});
        node.when_quiet([kept] {++*kept;});
      }
    }).cycle("rt");
  try {
    crom::run(node, rt);
    FAIL() << "the run did not end";
  } catch (const crom::Error & e) {
    EXPECT_NE(std::string(e.what()).find("the device is gone"), std::string::npos) << e.what();
  }
  EXPECT_EQ(*kept, 0);
  rt = crom::Activity("rt", every(2ms));
  EXPECT_EQ(kept.use_count(), 1) << "work nobody did was not freed";
}

// A class whose deactivate brakes: its code must run however the transition is made.
class Braking : public crom::Component
{
public:
  explicit Braking(const std::string & dir)
  : crom::Component("braking", "/", 6, dir) {}
  bool on_transition(crom::Transition transition) override
  {
    seen.push_back(transition);
    if (transition == crom::Transition::Activate && refuse_activate) {return false;}
    if (transition == crom::Transition::Cleanup && throw_in_cleanup) {
      throw std::runtime_error("the brake is stuck");
    }
    return true;
  }
  std::vector<crom::Transition> seen;
  bool refuse_activate{false};
  bool throw_in_cleanup{false};
};

// transition() inside when_quiet runs the component's own code during the run: a class's
// on_transition(), or what set_on_transition() gave; its refusal and its exception are its.
TEST(Quiet, transitions_by_hand_in_a_run_run_the_code_of_the_component)
{
  using T = crom::Transition;
  Domain domain;
  Braking braking(domain.dir());
  std::vector<std::pair<bool, crom::State>> made;
  std::string thrown;
  crom::Activity rt("rt", every(2ms));
  rt.add(
    braking, [&](crom::Cycle & cycle) {
      if (cycle.number() == 3) {
        braking.when_quiet(
          [&] {
            // The state once the transition was asked (arguments have no order of their own).
            auto make = [&](T t) {const bool done = braking.transition(t); made.emplace_back(done, braking.state());};
            make(T::Deactivate);
            braking.refuse_activate = true;
            make(T::Activate);
            braking.refuse_activate = false;
            make(T::Activate);
          });
      }
      if (cycle.number() == 10) {cycle.stop();}
    }).cycle("rt");
  crom::run(braking, rt);
  const std::vector<std::pair<bool, crom::State>> wanted{
    {true, crom::State::Inactive}, {false, crom::State::Inactive}, {true, crom::State::Active}};
  EXPECT_EQ(made, wanted);
  const std::vector<T> order{T::Deactivate, T::Activate, T::Activate};
  EXPECT_NE(std::search(braking.seen.begin(), braking.seen.end(), order.begin(), order.end()), braking.seen.end());
  // After the run its code is still the one the core calls; what it throws leaves transition().
  braking.throw_in_cleanup = true;
  EXPECT_TRUE(braking.transition(T::Deactivate));
  try {
    braking.transition(T::Cleanup);
    FAIL() << "the exception of its code was lost";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "the brake is stuck");
  }

  // And with code given to a component that is no class of its own.
  auto plain = domain.component("plain");
  std::vector<T> told;
  plain.set_on_transition([&](T t) {told.push_back(t); return true;});
  crom::Activity other("rt", every(2ms));
  other.add(
    plain, [&](crom::Cycle & cycle) {
      if (cycle.number() == 3) {
        plain.when_quiet([&] {plain.transition(T::Deactivate); plain.transition(T::Activate);});
      }
      if (cycle.number() == 10) {cycle.stop();}
    }).cycle("rt");
  crom::run(plain, other);
  const std::vector<T> both{T::Deactivate, T::Activate};
  EXPECT_NE(std::search(told.begin(), told.end(), both.begin(), both.end()), told.end());
}

// D-180: in_quiet does work as code of the transitions of the component and waits for it:
// the guarded states its activities use, active and inactive inside one run, not another
// component's; refused from a step of its own group; at once before and after the run; what
// the work returns and what it throws are the caller's.
TEST(Quiet, in_quiet_reads_the_guarded_state_of_a_running_component_active_and_inactive)
{
  Domain domain;
  auto robot = domain.component("robot");
  auto other = domain.component("other");
  crom::Guarded<std::uint64_t> plan("plan", 0);
  crom::Guarded<std::uint64_t> theirs("theirs", 0);
  robot.uses(plan);
  other.uses(theirs);
  std::atomic<bool> stop{false};
  std::atomic<std::uint64_t> steps{0};
  std::optional<crom::Status> from_step;
  robot.activity(
    "a", every(1ms), [&](crom::Cycle & cycle) {
      plan.with([](auto & v) {++v;});
      if (steps++ == 0) {
        from_step = status_of([&] {robot.in_quiet([] {}, 1s);});
      }
      if (stop) {
        cycle.stop();
      }
    });
  other.activity(
    "b", every(2ms), [&](crom::Cycle & cycle) {
      theirs.with([](auto & v) {++v;});
      if (stop) {
        cycle.stop();
      }
    });
  const auto here = std::this_thread::get_id();
  EXPECT_EQ(robot.in_quiet([] {return std::this_thread::get_id();}, 1s), here);
  std::thread runner([&] {crom::run(robot, other);});
  auto me = domain.component("manager");
  auto manager = me.manager(3s);
  const auto until = [&](auto done) {
      for (auto deadline = std::chrono::steady_clock::now() + 10s; !done(); ) {
        ASSERT_LT(std::chrono::steady_clock::now(), deadline);
        std::this_thread::sleep_for(1ms);
      }
    };
  until([&] {return steps.load() > 5;});
  const auto read_plan = [&] {return robot.in_quiet([&] {return plan.with([](auto & v) {return v;});}, 10s);};
  EXPECT_GT(read_plan(), 0u);
  EXPECT_NE(robot.in_quiet([] {return std::this_thread::get_id();}, 10s), here);
  EXPECT_EQ(status_of([&] {robot.in_quiet([&] {theirs.with([](auto &) {});}, 10s);}), crom::Status::Activity);
  EXPECT_EQ(status_of([&] {plan.with([](auto &) {});}), crom::Status::Activity);
  EXPECT_TRUE(manager.transition("/robot", crom::Transition::Deactivate).wait(5s).done);
  EXPECT_EQ(robot.state(), crom::State::Inactive);
  EXPECT_GT(read_plan(), 0u);
  EXPECT_EQ(status_of([&] {robot.in_quiet([&] {theirs.with([](auto &) {});}, 10s);}), crom::Status::Activity);
  EXPECT_THROW(robot.in_quiet([]() -> int {throw std::runtime_error("not now");}, 10s), std::runtime_error);
  EXPECT_TRUE(manager.transition("/robot", crom::Transition::Activate).wait(5s).done);
  const auto now = steps.load();
  until([&] {return steps.load() > now;});
  stop = true;
  runner.join();
  ASSERT_TRUE(from_step.has_value());
  EXPECT_EQ(*from_step, crom::Status::Activity);
  EXPECT_EQ(robot.in_quiet([] {return std::this_thread::get_id();}, 1s), here);
  EXPECT_EQ(status_of([&] {robot.in_quiet([] {}, 0s);}), crom::Status::Argument);
}

// D-182: reads through in_quiet withhold the cycles due meanwhile: counted as withheld, never
// as held, since no contract broke.
TEST(Quiet, reads_in_quiet_withhold_cycles_and_leave_held_at_zero)
{
  Domain domain;
  auto robot = domain.component("robot");
  crom::Guarded<std::uint64_t> state("state", 0);
  robot.uses(state);
  std::atomic<bool> stop{false};
  std::atomic<std::uint64_t> steps{0};
  // Two activities: whichever does not drive the life cycle has cycles due during the work.
  for (const char * name : {"a", "b"}) {
    robot.activity(
      name, every(1ms), [&](crom::Cycle & cycle) {
        state.with([](auto & v) {++v;});
        ++steps;
        if (stop) {
          cycle.stop();
        }
      });
  }
  crom::RunReports reports;
  std::thread runner([&] {reports = crom::run(robot);});
  for (auto deadline = std::chrono::steady_clock::now() + 10s; steps.load() <= 5; ) {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline);
    std::this_thread::sleep_for(1ms);
  }
  for (int i = 0; i < 3; ++i) {
    // Long enough for several cycles of the activities to be due meanwhile.
    const auto read = robot.in_quiet(
      [&] {
        std::this_thread::sleep_for(5ms);
        return state.with([](auto & v) {return v;});
      }, 10s);
    EXPECT_GT(read, 0u);
  }
  stop = true;
  runner.join();
  std::uint64_t withheld = 0;
  for (const auto & r : reports.activities) {
    EXPECT_EQ(r.held, 0u) << r;
    withheld += r.withheld;
  }
  EXPECT_GT(withheld, 0u);
}

TEST(Quiet, a_step_sees_what_its_chain_counts_so_far)
{
  Domain domain;
  auto a = domain.component("a");
  std::vector<std::uint64_t> late, lost;
  crom::Sequence sequence;
  sequence.add(
    a, [&](crom::Cycle & cycle) {
      late.push_back(cycle.deadline_misses());
      lost.push_back(cycle.skipped());
      if (cycle.number() == 2) {std::this_thread::sleep_for(65ms);}
    });
  sequence.run(every(20ms).max_cycles(4));
  EXPECT_EQ(late, (std::vector<std::uint64_t>{0, 0, 1, 1}));
  EXPECT_EQ(lost[1], 0u);
  EXPECT_GE(lost[2], 2u);
}

TEST(Observe, a_view_of_the_system_is_asked_in_a_step_and_looked_at_in_a_later_one)
{
  Domain domain;
  auto watcher = domain.component("watcher");
  auto manager = watcher.manager(3s);
  std::optional<crom::AskedRequest> asked;
  std::optional<crom::AskedOutcome> view;
  watcher.run(
    every(5ms).max_cycles(2000), {}, [&](crom::Cycle & cycle) {
      if (!asked) {
        asked = manager.system_view("ps");
      } else if ((view = asked->outcome())) {
        cycle.stop();
      }
    });
  ASSERT_TRUE(view);
  EXPECT_TRUE(view->done);
  EXPECT_NE(view->told.find("/watcher"), std::string::npos) << view->told;
  EXPECT_TRUE(view->why.empty());
  EXPECT_EQ(status_of([&] {manager.system_view("nothing");}), crom::Status::Argument);
  const auto refused = manager.system_view("lifecycle get", "/nobody").wait(5s);
  EXPECT_FALSE(refused.done);
  EXPECT_NE(refused.why.find("/nobody"), std::string::npos) << refused.why;
  EXPECT_TRUE(refused.told.empty());
}

TEST(Quiet, a_rate_that_throws_or_cannot_be_ends_the_run)
{
  Domain domain;
  auto a = domain.component("a");
  crom::Sequence throwing;
  throwing.add(a, [](crom::Cycle &) {}).hz([]() -> double {throw std::runtime_error("no plugin");});
  EXPECT_THROW(throwing.run(every(2ms).max_cycles(10)), std::runtime_error);
  auto b = domain.component("b");
  crom::Sequence wrong;
  int steps = 0;
  wrong.add(b, [&](crom::Cycle &) {++steps;}).hz([] {return 0.0;});
  EXPECT_EQ(status_of([&] {wrong.run(every(2ms).max_cycles(10));}), crom::Status::Argument);
  EXPECT_EQ(steps, 0);
}

TEST(Quiet, the_most_often_can_be_asked_too)
{
  Domain domain;
  auto a = domain.component("a");
  auto b = domain.component("b");
  int ran = 0;
  crom::Sequence sequence;
  auto news = sequence.trigger("news");
  sequence.add(a, [&](crom::Cycle &) {news.raise();}).raises(news);
  sequence.add(b, [&](crom::Cycle &) {++ran;}).hz(0.01).on(news).at_most([] {return 50.0;});
  sequence.run(every(2ms).max_cycles(100));
  EXPECT_GE(ran, 9);
  EXPECT_LE(ran, 11);
}

TEST(Triggers, a_chain_of_a_run_has_them_and_a_sequence_can_run_again)
{
  Domain domain;
  auto system = domain.component("system");
  auto a = domain.component("a");
  auto b = domain.component("b");
  std::atomic<std::uint64_t> now{0};
  std::mutex ran_mutex;
  std::vector<std::uint64_t> ran;
  crom::Activity fast("fast", every(2ms));
  auto news = fast.trigger("news");
  fast.add(
    a, [&](crom::Cycle & cycle) {
      now = cycle.number();
      if (cycle.number() % 5 == 0) {
        news.raise();
      }
      if (cycle.number() >= 20) {
        cycle.stop();
      }
    }).raises(news);
  fast.add(
    b, [&](crom::Cycle &) {
      std::lock_guard<std::mutex> lock(ran_mutex);
      ran.push_back(now.load());
    }).every(std::chrono::hours(1)).on(news);
  crom::run(system, fast);
  EXPECT_EQ(ran, (std::vector<std::uint64_t>{1, 5, 10, 15, 20}));

  // A sequence run twice: its triggers are of the run in progress each time.
  auto c = domain.component("c");
  auto d = domain.component("d");
  int listened = 0;
  crom::Sequence sequence;
  auto again = sequence.trigger("again");
  sequence.add(c, [&](crom::Cycle &) {again.raise();}).raises(again);
  sequence.add(d, [&](crom::Cycle &) {++listened;}).every(std::chrono::hours(1)).on(again);
  sequence.run(every(2ms).max_cycles(5));
  EXPECT_EQ(listened, 5);
  sequence.run(every(2ms).max_cycles(5));
  EXPECT_EQ(listened, 10);
}

TEST(Activities, outputs_belong_to_their_activity_and_exceptions_leave_run)
{
  Domain domain;
  auto component = domain.component("robot");
  auto out = component.connect_out<String>("/owned");
  std::vector<crom::Status> refused;
  auto owner = component.activity("owner", every(1ms).outputs(out), [&](crom::Cycle &) {out.set(text("mine"));});
  
  auto other = component.activity("other", every(2ms), [&](crom::Cycle & cycle) {
      try {
        out.set(text("not mine"));
      } catch (const crom::Error & e) {
        refused.push_back(e.status());
      }
      if (refused.size() >= 3) {
        cycle.stop();
      }
    });
  
  crom::run(component, owner, other);
  ASSERT_EQ(refused.size(), 3u);
  for (auto status : refused) {
    EXPECT_EQ(status, crom::Status::Activity);
  }
  // The exception of a step ends the run and leaves it as it was thrown.
  auto failing = component.activity("failing", every(1ms), [](crom::Cycle &) {throw std::logic_error("on purpose");});
  
  EXPECT_THROW(crom::run(component, failing), std::logic_error);
  // An activity without its step: refused. (No lists at all runs what the component keeps,
  // D-161.)
  EXPECT_EQ(
    status_of([&] {component.activity("lazy", every(1ms), std::function<void(crom::Cycle &)>());}),
    crom::Status::Argument);
}

// D-162, D-173: an activity woken by an input it does not own, or by a topic by name, under a
// clock of a minute; a step given to run() that wakes on its inputs runs as an activity.
TEST(Activities, wake_on_inputs_not_owned_topics_and_a_run_on_its_inputs)
{
  for (int how = 0; how < 3; ++how) {
    Domain domain;
    auto writer = domain.component("writer");
    auto listener = domain.component("listener");
    auto out = writer.connect_out<String>("/news");
    auto in = listener.connect_in<String>("/news");
    std::vector<std::string> got;
    auto step = [&](crom::Cycle & cycle) {
        in.drain([&](const String & m, const crom::SampleInfo &) {got.push_back(m.data);});
        if (!got.empty()) {cycle.stop();}
      };
    std::thread talker([&] {
        std::this_thread::sleep_for(300ms);
        out.set(text("news"));
      });
    const auto started = std::chrono::steady_clock::now();
    if (how == 0) {
      listener.activity("listen", every(60s).on_new_data_of(in).at_most(100.0), step);
      crom::run(listener);
    } else if (how == 1) {
      listener.activity("listen", every(60s).on_topics({"/news"}).at_most(100.0), step);
      crom::run(listener);
    } else {
      listener.run(every(60s).on_new_data(in).at_most(100.0), crom::Inputs(in), step);
    }
    talker.join();
    EXPECT_EQ(got, std::vector<std::string>{"news"}) << how;
    EXPECT_LT(std::chrono::steady_clock::now() - started, 30s) << how;
  }
  Domain domain;
  auto node = domain.component("node");
  auto in = node.connect_in<String>("/t");
  // A step given to run() runs by its schedule and its own inputs.
  EXPECT_EQ(status_of([&] {node.run(every(1s).on_new_data_of(in), [](crom::Cycle &) {});}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {node.run(every(1s).hz_from([] {return 1.0;}), [](crom::Cycle &) {});}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {node.activity("x", every(1s).on_topics({"/a", "/a"}), [](crom::Cycle &) {});}), crom::Status::Argument);
}

// A value that is not a message: something of the program, with memory of its own.
struct Grid
{
  std::string frame;
  std::vector<int> cells;
};

TEST(Activities, a_shared_state_gives_its_latest_value_of_any_type)
{
  crom::Shared<Grid> map("map", Grid{"odom", {}});
  auto writer = map.writer();
  auto reader = map.reader();
  EXPECT_EQ(reader.get(), nullptr);
  EXPECT_EQ(reader.seq(), 0u);
  EXPECT_EQ(status_of([&] {(void)reader.value();}), crom::Status::Argument);
  // The writer's own copy starts as the prototype, and is published as it is.
  EXPECT_EQ(writer.write().frame, "odom");
  writer.write().cells = {1, 2, 3};
  EXPECT_EQ(writer.publish(), 1u);
  ASSERT_NE(reader.get(), nullptr);
  EXPECT_EQ(reader.get()->cells, (std::vector<int>{1, 2, 3}));
  EXPECT_EQ(reader.value().frame, "odom");
  EXPECT_EQ(reader.seq(), 1u);
  // A value given at once, larger than any before: nothing to declare.
  EXPECT_EQ(writer.publish(Grid{"map", std::vector<int>(100000, 7)}), 2u);
  EXPECT_EQ(reader.value().cells.size(), 100000u);
  EXPECT_EQ(reader.value().frame, "map");
  EXPECT_EQ(status_of([&] {map.writer();}), crom::Status::Argument);
  // Messages too, as they are.
  crom::Shared<String> name("name");
  auto name_writer = name.writer();
  auto name_reader = name.reader();
  name_writer.publish(text("kobuki"));
  EXPECT_EQ(name_reader.value().data, "kobuki");
}

TEST(Activities, a_large_value_is_filled_in_place_without_a_copy)
{
  crom::Shared<Grid> map("map");
  auto writer = map.writer();
  auto reader = map.reader();
  std::set<const int *> memory;
  for (int i = 1; i <= 100; ++i) {
    const auto seq = writer.fill(
      [&](Grid & grid) {
        // What was there is of a value nobody looks at: its memory is used again.
        grid.frame = "map";
        grid.cells.assign(1000, i);
        memory.insert(grid.cells.data());
      });
    EXPECT_EQ(seq, static_cast<std::uint64_t>(i));
    EXPECT_EQ(reader.value().cells.front(), i);
    EXPECT_EQ(reader.value().cells.size(), 1000u);
  }
  // One reader: three values, filled over and over, and no other memory.
  EXPECT_LE(memory.size(), 3u);
  // A fill that fails publishes nothing, and the next one goes on.
  EXPECT_THROW(writer.fill([](Grid & grid) {grid.frame = "broken"; throw std::runtime_error("no");}), std::runtime_error);
  EXPECT_EQ(reader.value().frame, "map");
  EXPECT_EQ(reader.seq(), 100u);
  EXPECT_EQ(writer.fill([](Grid & grid) {grid.frame = "next";}), 101u);
  EXPECT_EQ(reader.value().frame, "next");
}

TEST(Activities, a_reader_looks_at_its_value_in_place_whatever_the_writer_does)
{
  crom::Shared<Grid> map("map");
  auto writer = map.writer();
  auto slow = map.reader();
  auto fast = map.reader();
  writer.publish(Grid{"first", {1}});
  const Grid * kept = slow.get();
  ASSERT_NE(kept, nullptr);
  std::set<const Grid *> places;
  for (int i = 2; i <= 200; ++i) {
    writer.publish(Grid{"later", {i}});
    const Grid * latest = fast.get();
    EXPECT_EQ(latest->cells.front(), i);
    places.insert(latest);
    // What the slow reader holds is never written again.
    EXPECT_EQ(kept->frame, "first");
    EXPECT_EQ(kept->cells, (std::vector<int>{1}));
  }
  EXPECT_EQ(places.count(kept), 0u);
  // Two readers: four buffers are all there ever are, one of them the slow reader's.
  EXPECT_LE(places.size(), 3u);
  // Asked again, nothing new: the same place. Then the latest.
  EXPECT_EQ(fast.get(), fast.get());
  EXPECT_EQ(slow.get()->cells.front(), 200);
  EXPECT_EQ(slow.seq(), 200u);
}

TEST(Activities, readers_in_other_threads_see_whole_values_in_order)
{
  crom::Shared<Grid> map("map");
  auto writer = map.writer();
  std::atomic<bool> stop{false};
  std::atomic<int> torn{0}, backwards{0}, reads{0};
  std::vector<std::thread> threads;
  for (int r = 0; r < 4; ++r) {
    threads.emplace_back(
      [&, reader = map.reader()]() mutable {
        int last = 0;
        while (!stop) {
          const Grid * grid = reader.get();
          if (grid == nullptr) {
            continue;
          }
          const int first = grid->cells.front();
          for (const int cell : grid->cells) {
            torn += cell != first;
          }
          backwards += first < last;
          last = first;
          ++reads;
        }
      });
  }
  for (int i = 1; i <= 50000; ++i) {
    writer.publish(Grid{"map", std::vector<int>(64, i)});
  }
  stop = true;
  for (auto & thread : threads) {
    thread.join();
  }
  EXPECT_EQ(torn, 0);
  EXPECT_EQ(backwards, 0);
  EXPECT_GT(reads, 0);
}

TEST(Activities, a_mailbox_hands_messages_of_any_type_in_order_and_says_when_it_is_full)
{
  crom::Mailbox<Grid> box("box", 2);
  auto sender = box.sender();
  auto receiver = box.receiver();
  EXPECT_FALSE(receiver.take().has_value());
  EXPECT_TRUE(sender.send(Grid{"one", {1}}));
  EXPECT_TRUE(sender.send(Grid{"two", {2, 2}}));
  EXPECT_FALSE(sender.send(Grid{"three", {}}));
  std::vector<std::string> got;
  EXPECT_EQ(receiver.drain([&](const Grid & grid) {got.push_back(grid.frame);}), 2u);
  EXPECT_EQ(got, (std::vector<std::string>{"one", "two"}));
  EXPECT_EQ(receiver.drain([](const Grid &) {}), 0u);
  // Room again; one by one, and something that can only be moved.
  EXPECT_TRUE(sender.send(Grid{"four", {4}}));
  const auto four = receiver.take();
  ASSERT_TRUE(four.has_value());
  EXPECT_EQ(four->frame, "four");
  EXPECT_EQ(status_of([&] {box.receiver();}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Mailbox<int> none("none", 0);}), crom::Status::Argument);
  crom::Mailbox<std::unique_ptr<int>> owned("owned", 1);
  auto owner = owned.sender();
  auto taker = owned.receiver();
  EXPECT_TRUE(owner.send(std::make_unique<int>(7)));
  auto moved = taker.take();
  ASSERT_TRUE(moved.has_value());
  EXPECT_EQ(**moved, 7);
}

TEST(Activities, many_senders_lose_nothing_and_each_keeps_its_order)
{
  constexpr int kSenders = 4, kEach = 20000;
  crom::Mailbox<std::pair<int, int>> box("box", 16);
  auto receiver = box.receiver();
  std::vector<std::thread> threads;
  for (int who = 0; who < kSenders; ++who) {
    threads.emplace_back(
      [who, sender = box.sender()]() mutable {
        for (int number = 0; number < kEach; ) {
          if (sender.send({who, number})) {
            ++number;
          } else {
            std::this_thread::yield();
          }
        }
      });
  }
  std::vector<int> next(kSenders, 0);
  int taken = 0, out_of_order = 0;
  while (taken < kSenders * kEach) {
    taken += static_cast<int>(receiver.drain(
        [&](const std::pair<int, int> & message) {
          out_of_order += message.second != next[message.first]++;
        }));
  }
  for (auto & thread : threads) {
    thread.join();
  }
  EXPECT_EQ(out_of_order, 0);
  EXPECT_FALSE(receiver.take().has_value());
}

namespace
{
struct StampLike
{
  std::int32_t sec{0};
  std::uint32_t nanosec{0};
};
}  // namespace

// Large state shared by activities (D-98): only inside with(), only by the activities of
// its component (D-161).
TEST(Activities, a_guarded_state_is_shared_by_the_activities_of_its_component_only)
{
  Domain domain;
  auto component = domain.component("base");
  auto stranger = domain.component("stranger");
  auto grid = component.guarded("grid", std::vector<std::uint64_t>(512, 1));
  // Before they run, anybody; what with() returns is a copy.
  EXPECT_EQ(grid.with([](std::vector<std::uint64_t> & cells) {return cells.size();}), 512u);
  // Never nested, and nothing runs inside: guarded states never lock each other.
  crom::Guarded<int> other_state("other_state", 0);
  EXPECT_EQ(status_of([&] {grid.with([&](auto &) {other_state.with([](int & v) {v = 1;});});}), crom::Status::Activity);
  EXPECT_EQ(other_state.with([](int & v) {return v;}), 0);
  // The refusal left f by an exception: f did not finish, so grid is poisoned (D-168).
  EXPECT_EQ(status_of([&] {grid.with([](auto &) {});}), crom::Status::Poisoned);
  grid.recover([](auto &) {});
  // What f throws leaves with(), and poisons the state (D-168): refused until recovered,
  // and recover() sees it as f left it.
  EXPECT_THROW(grid.with([](auto & cells) {cells[0] = 7; throw std::logic_error("on purpose");}), std::logic_error);
  EXPECT_EQ(status_of([&] {grid.with([](auto & cells) {return cells[0];});}), crom::Status::Poisoned);
  EXPECT_THROW(grid.recover([](auto &) {throw std::logic_error("again");}), std::logic_error);
  EXPECT_EQ(status_of([&] {grid.with([](auto &) {});}), crom::Status::Poisoned);
  EXPECT_EQ(grid.recover([](auto & cells) {return cells[0];}), 7u);
  EXPECT_EQ(grid.with([](auto & cells) {return cells[0];}), 7u);
  // Whole again before the run: the reader checks that it stays so.
  grid.with([](auto & cells) {std::fill(cells.begin(), cells.end(), 0);});
  std::atomic<int> torn{0}, refused{0};
  std::atomic<std::uint64_t> last{0};
  // A run takes the activities it runs: they are made again for each one.
  const auto make = [&] {
      component.activity(
        "map", every(2ms), [&](crom::Cycle & cycle) {
          grid.with([&](auto & cells) {std::fill(cells.begin(), cells.end(), cycle.number());});
          last = cycle.number();
          if (cycle.number() >= 30) {
            cycle.stop();
          }
        });
      component.activity(
        "control", every(1ms), [&] {
          if (!grid.with(
            [](const auto & cells) {
              return std::all_of(cells.begin(), cells.end(), [&](auto c) {return c == cells[0];});
            }))
          {
            ++torn;
          }
        });
      stranger.activity(
        "other", every(1ms), [&] {
          if (status_of([&] {grid.with([](auto &) {});}) == crom::Status::Activity) {
            ++refused;
          }
        });
    };
  make();
  crom::run(component, stranger);
  EXPECT_EQ(torn.load(), 0) << "a reader saw the state half written";
  EXPECT_GE(refused.load(), 3);
  EXPECT_EQ(grid.with([](auto & cells) {return cells[0];}), last.load());
  const auto stats = grid.stats();
  EXPECT_GT(stats.uses, 30u);
  EXPECT_GT(stats.max_hold.count(), 0);
  EXPECT_EQ(stats.hold_overruns, 0u);
  // The most it is held, declared before they run: every longer hold counted (D-139).
  EXPECT_EQ(status_of([&] {grid.max_hold(0ns);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {grid.max_hold(-1ns);}), crom::Status::Argument);
  grid.max_hold(1ns);
  // Activities made again run again: shared again, with their new handles.
  refused = 0;
  make();
  crom::run(component, stranger);
  EXPECT_GE(refused.load(), 3);
  EXPECT_EQ(torn.load(), 0);
  EXPECT_GT(grid.stats().hold_overruns, 30u);
}

// A state of several components (D-167): each that uses it says so, and a run shares it
// among the activities of all of them; a component that does not is refused while they run.
TEST(Activities, a_guarded_state_used_by_several_components_is_shared_by_all_of_them)
{
  Domain domain;
  auto base = domain.component("base");
  auto planner = domain.component("planner");
  auto stranger = domain.component("stranger");
  crom::Guarded<std::uint64_t> state("nav_state*", 0);
  state.max_hold(1ms);
  base.uses(state);
  planner.uses(state);
  planner.uses(state);
  std::atomic<int> refused{0}, failed{0};
  base.activity(
    "control", every(1ms), [&](crom::Cycle & cycle) {
      state.with([](auto & v) {++v;});
      if (cycle.number() >= 30) {
        cycle.stop();
      }
    });
  planner.activity(
    "plan", every(1ms), [&] {
      if (status_of([&] {state.with([](auto & v) {++v;});}) != static_cast<crom::Status>(0)) {
        ++failed;
      }
    });
  stranger.activity(
    "other", every(1ms), [&] {
      if (status_of([&] {state.with([](auto &) {});}) == crom::Status::Activity) {
        ++refused;
      }
    });
  crom::run(base, planner, stranger);
  EXPECT_EQ(failed.load(), 0) << "an activity of a component that uses it was refused";
  EXPECT_GE(refused.load(), 3);
  EXPECT_GE(state.with([](auto & v) {return v;}), 30u);
}

// The code of the transitions of a component uses what its activities use (8.9, 9): reached
// from it while they run, every time; the transitions of another component that does not use
// it are refused it, every time.
TEST(Activities, the_transitions_of_a_component_use_the_guarded_states_its_activities_use)
{
  Domain domain;
  auto robot = domain.component("robot");
  auto other = domain.component("other");
  crom::Guarded<std::uint64_t> map("map", 0);
  robot.uses(map);
  std::atomic<bool> stop{false};
  std::atomic<std::uint64_t> steps{0}, reached{0}, refused{0}, wrong{0};
  for (const char * name : {"a", "b"}) {
    robot.activity(
      name, every(1ms), [&](crom::Cycle & cycle) {
        map.with([](auto & v) {++v;});
        ++steps;
        if (stop) {
          cycle.stop();
        }
      });
  }
  other.activity("idle", every(5ms), [] {});
  robot.set_on_transition(
    [&](crom::Transition) {
      if (status_of([&] {map.with([](auto & v) {++v;});}) == static_cast<crom::Status>(0)) {
        ++reached;
      } else {
        ++wrong;
      }
      return true;
    });
  other.set_on_transition(
    [&](crom::Transition) {
      if (status_of([&] {map.with([](auto &) {});}) == crom::Status::Activity) {
        ++refused;
      } else {
        ++wrong;
      }
      return true;
    });
  std::thread runner([&] {crom::run(robot, other);});
  auto me = domain.component("manager");
  auto manager = me.manager(3s);
  const auto until = [&](auto done) {
      for (auto deadline = std::chrono::steady_clock::now() + 10s; !done(); ) {
        ASSERT_LT(std::chrono::steady_clock::now(), deadline);
        std::this_thread::sleep_for(1ms);
      }
    };
  until([&] {return steps.load() > 20;});
  for (int i = 0; i < 10; ++i) {
    EXPECT_TRUE(manager.transition("/robot", crom::Transition::Deactivate).wait(5s).done);
    EXPECT_TRUE(manager.transition("/robot", crom::Transition::Activate).wait(5s).done);
    EXPECT_TRUE(manager.transition("/other", crom::Transition::Deactivate).wait(5s).done);
    EXPECT_TRUE(manager.transition("/other", crom::Transition::Activate).wait(5s).done);
    const auto now = steps.load();
    until([&] {return steps.load() > now;});
  }
  stop = true;
  runner.join();
  EXPECT_EQ(wrong.load(), 0u);
  // Configure and activate, and twenty more, while the activities ran.
  EXPECT_EQ(reached.load(), 22u);
  EXPECT_GE(refused.load(), 20u);
}

TEST(Time, instants_and_spans_with_the_rules_of_the_core)
{
  using namespace std::chrono_literals;
  const crom::Time t = crom::Time::from_nanoseconds(1'000'000'000);
  const crom::Duration half = 500ms;
  EXPECT_EQ((t + half).nanoseconds(), 1'500'000'000);
  EXPECT_EQ(((t - half) - t).nanoseconds(), -500'000'000);
  EXPECT_DOUBLE_EQ((t + half).seconds(), 1.5);
  EXPECT_EQ((half * 3.0).to_chrono(), 1500ms);
  EXPECT_EQ(-half, crom::Duration(-500ms));
  EXPECT_LT(t, t + half);
  // Saturated, never wrapped.
  const auto latest = crom::Time::from_nanoseconds(INT64_MAX);
  EXPECT_EQ((latest + half).nanoseconds(), INT64_MAX);
  EXPECT_EQ((crom::Time::from_nanoseconds(INT64_MIN) - latest).nanoseconds(), INT64_MIN);
  // Messages: the nanoseconds within the second, never negative.
  const auto stamp = crom::Duration::from_seconds(-1.5).to_msg<StampLike>();
  EXPECT_EQ(stamp.sec, -2);
  EXPECT_EQ(stamp.nanosec, 500'000'000u);
  EXPECT_EQ(crom::Duration::from_msg(stamp).nanoseconds(), -1'500'000'000);
  EXPECT_EQ(crom::Time::from_msg(t.to_msg<StampLike>()), t);
  // What is not a number of seconds is refused.
  EXPECT_EQ(status_of([] {crom::Duration::from_seconds(std::nan(""));}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {half * std::nan("");}), crom::Status::Argument);
}

TEST(Time, a_cycle_says_its_time_as_a_crom_time)
{
  Domain domain;
  auto component = domain.component("clock");
  std::vector<crom::Time> seen;
  component.run(
    every(1ms).max_cycles(3), crom::Inputs(), [&](crom::Cycle & cycle) {
      seen.push_back(cycle.now());
    });
  ASSERT_EQ(seen.size(), 3u);
  EXPECT_LT(seen[0], seen[2]);
  EXPECT_GE((seen[2] - seen[0]).to_chrono(), 1ms);
  EXPECT_LE(component.now() - seen[2], crom::Duration(std::chrono::seconds(5)));
}

TEST(Generic, ports_by_the_name_of_their_type_carry_the_bytes_as_they_are)
{
  Domain domain;
  auto component = domain.component("relay");
  // Typed out, generic in: the bytes are those of the encoded message, header included.
  auto typed_out = component.connect_out<String>("/chatter");
  auto generic_in = component.connect_in_generic("/chatter", "std_msgs/msg/String");
  EXPECT_EQ(generic_in.type(), "std_msgs/msg/String");
  EXPECT_EQ(generic_in.topic(), "/chatter");
  typed_out.set(text("hello"));
  std::vector<std::vector<std::uint8_t>> seen;
  EXPECT_EQ(generic_in.drain([&](const std::uint8_t * data, std::size_t size, const crom::SampleInfo & info) {
      seen.emplace_back(data, data + size);
      EXPECT_EQ(info.seq, 1u);
    }), 1u);
  ASSERT_EQ(seen.size(), 1u);
  EXPECT_EQ(seen[0], crom::cdr::encode(text("hello")));
  // Nothing new: nothing drained.
  EXPECT_EQ(generic_in.drain([](const std::uint8_t *, std::size_t, const crom::SampleInfo &) {FAIL();}), 0u);

  // Generic out, typed in: what a bridge publishes is read as the message it is.
  auto generic_out = component.connect_out_generic("/relayed", "std_msgs/msg/String");
  auto typed_in = component.connect_in<String>("/relayed");
  const auto bytes = crom::cdr::encode(text("through"));
  EXPECT_EQ(generic_out.set(bytes.data(), bytes.size()), 1u);
  const String * read = typed_in.get();
  ASSERT_NE(read, nullptr);
  EXPECT_EQ(read->data, "through");
  EXPECT_TRUE(generic_out.readers() >= 1u);

  // Several generic writers of one component: each its own, all drained.
  auto second = component.connect_out_generic("/relayed", "std_msgs/msg/String");
  const auto other = crom::cdr::encode(text("other"));
  second.set(other.data(), other.size());
  generic_out.set(bytes.data(), bytes.size());
  auto all = component.connect_in_generic("/relayed", "std_msgs/msg/String");
  std::set<std::uint64_t> writers;
  all.drain([&](const std::uint8_t *, std::size_t, const crom::SampleInfo & info) {writers.insert(info.writer);});
  EXPECT_EQ(writers.size(), 2u);
  EXPECT_EQ(all.writers(), 2u);
}

TEST(Generic, what_is_not_a_message_of_an_installed_type_is_refused)
{
  Domain domain;
  auto component = domain.component("relay");
  EXPECT_EQ(status_of([&] {component.connect_in_generic("/x", "no_such_msgs/msg/Nothing");}), crom::Status::Type);
  EXPECT_EQ(status_of([&] {component.connect_out_generic("/x", "not a type");}), crom::Status::Type);
  // The topic exists with another type.
  auto typed = component.connect_out<String>("/typed");
  EXPECT_EQ(status_of([&] {component.connect_in_generic("/typed", "std_msgs/msg/Empty");}), crom::Status::TypeMismatch);
  // A writer of another type is let in (D-38): its readers are told, as with typed ports.
  auto typed_writer = component.connect_out<String>("/clash");
  auto other = component.connect_out_generic("/clash", "std_msgs/msg/Empty");
  EXPECT_EQ(other.type(), "std_msgs/msg/Empty");
  typed_writer.set(text("a"));
  EXPECT_EQ(
    status_of([&] {
      auto reader = component.connect_in<String>("/clash");
      reader.get();
    }), crom::Status::TypeMismatch);

  auto out = component.connect_out_generic("/bytes", "std_msgs/msg/String");
  auto in = component.connect_in_generic("/bytes", "std_msgs/msg/String");
  const std::uint8_t short_one[] = {0x00, 0x01, 0x00};
  const std::uint8_t big_endian[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00};
  EXPECT_EQ(status_of([&] {out.set(nullptr, 8);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {out.set(short_one, sizeof(short_one));}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {out.set(big_endian, sizeof(big_endian));}), crom::Status::Argument);
  // Nothing was published by the refused ones.
  EXPECT_EQ(in.drain([](const std::uint8_t *, std::size_t, const crom::SampleInfo &) {}), 0u);
  // What the receiver throws leaves drain, once.
  const auto bytes = crom::cdr::encode(text("a"));
  out.set(bytes.data(), bytes.size());
  EXPECT_THROW(
    in.drain([](const std::uint8_t *, std::size_t, const crom::SampleInfo &) {throw std::runtime_error("no");}),
    std::runtime_error);
}

TEST(Generic, they_are_ports_of_an_activity)
{
  Domain domain;
  auto component = domain.component("relay");
  auto out = component.connect_out_generic("/owned", "std_msgs/msg/String");
  auto in = component.connect_in_generic("/owned", "std_msgs/msg/String");
  std::size_t got = 0;
  auto owner = component.activity("owner", crom::Schedule::every(1ms).outputs(out, in), [&](crom::Cycle & cycle) {
      const auto bytes = crom::cdr::encode(text(std::to_string(cycle.number())));
      out.set(bytes.data(), bytes.size());
      got += in.drain([](const std::uint8_t *, std::size_t, const crom::SampleInfo &) {});
      if (cycle.number() >= 20) {
        cycle.stop();
      }
    });
  
  std::vector<crom::Status> refused;
  auto other = component.activity("other", crom::Schedule::every(2ms), [&](crom::Cycle &) {
      const auto bytes = crom::cdr::encode(text("not mine"));
      try {
        out.set(bytes.data(), bytes.size());
      } catch (const crom::Error & e) {
        refused.push_back(e.status());
      }
    });
  
  crom::run(component, owner, other);
  EXPECT_GE(got, 19u);
  ASSERT_FALSE(refused.empty());
  EXPECT_EQ(refused[0], crom::Status::Activity);
}

TEST(Generic, waiting_sleeps_until_a_writer_publishes_and_again_once_drained)
{
  Domain domain;
  auto component = domain.component("relay");
  auto out = component.connect_out_generic("/wake", "std_msgs/msg/String");
  auto in = component.connect_in_generic("/wake", "std_msgs/msg/String");
  // Nothing yet: it sleeps the whole time.
  const auto before = std::chrono::steady_clock::now();
  EXPECT_FALSE(in.wait(50ms));
  EXPECT_GE(std::chrono::steady_clock::now() - before, 45ms);
  const auto bytes = crom::cdr::encode(text("wake up"));
  out.set(bytes.data(), bytes.size());
  EXPECT_TRUE(in.wait(1s));
  EXPECT_EQ(in.drain([](const std::uint8_t *, std::size_t, const crom::SampleInfo &) {}), 1u);
  // Drained: it sleeps again (no busy chain), until the next one.
  EXPECT_FALSE(in.wait(50ms));
  std::thread later([&] {
      std::this_thread::sleep_for(30ms);
      out.set(bytes.data(), bytes.size());
    });
  EXPECT_TRUE(in.wait(2s));
  later.join();
}

// D-123: another component seen with its cycles, its topic measured without subscribing,
// and asked things without waiting.
TEST(Api, other_components_are_seen_measured_and_asked)
{
  Domain domain;
  auto pilot = domain.component("pilot");
  crom::ParamOptions limits;
  limits.range = {0.0, 2.0};
  auto speed = pilot.param("max_speed", 1.0, limits);
  auto out = pilot.connect_out<String>("/speed");
  std::atomic<bool> stop{false};
  std::atomic<double> seen{0.0};
  std::thread runner([&] {
      pilot.run(
        every(20ms), crom::Inputs(), [&](crom::Cycle & cycle) {
          seen = speed.get();
          out.set(text("go"));
          if (stop) {
            cycle.stop();
          }
        });
    });
  auto me = domain.component("manager");
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  crom::ComponentView view;
  for (;; ) {
    try {
      view = me.observe("/pilot");
      if (view.state == crom::State::Active) {
        break;
      }
    } catch (const crom::Error &) {
    }
    ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "the pilot never ran";
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(view.node, "/pilot");
  EXPECT_FALSE(view.stuck.has_value());
  ASSERT_EQ(view.cycles.size(), 1u);
  EXPECT_EQ(view.cycles[0].period, 20ms);
  EXPECT_EQ(status_of([&] {me.observe("/nobody");}), crom::Status::Argument);
  auto watch = me.topic_watch("/speed");
  const auto first = watch.look();
  EXPECT_EQ(first.writers, 1u);
  EXPECT_FALSE(first.hz.has_value());
  std::this_thread::sleep_for(400ms);
  const auto later = watch.look();
  ASSERT_TRUE(later.hz.has_value());
  EXPECT_GT(*later.hz, 30.0);
  EXPECT_LT(*later.hz, 70.0);
  auto manager = me.manager(3s);
  EXPECT_TRUE(manager.set_parameters("/pilot", {{"max_speed", 0.5}}).wait(5s).done);
  for (auto until = std::chrono::steady_clock::now() + 5s; seen != 0.5; ) {
    ASSERT_LT(std::chrono::steady_clock::now(), until) << "max_speed never changed";
    std::this_thread::sleep_for(20ms);
  }
  const auto refused = manager.set_parameters("/pilot", {{"max_speed", 9.0}}).wait(5s);
  EXPECT_FALSE(refused.done);
  EXPECT_EQ(refused.how, crom::ModeHow::Failed);
  EXPECT_NE(refused.why.find("/pilot"), std::string::npos) << refused.why;
  EXPECT_TRUE(manager.transition("/pilot", crom::Transition::Deactivate).wait(5s).done);
  EXPECT_EQ(me.observe("/pilot").state, crom::State::Inactive);
  EXPECT_FALSE(manager.transition("/pilot", crom::Transition::Deactivate).wait(5s).done);
  EXPECT_TRUE(manager.transition("/pilot", crom::Transition::Activate).wait(5s).done);
  stop = true;
  runner.join();
}

TEST(Api, the_modes_of_the_system_from_a_program)
{
  // Without a daemon: what the domain has is read; what is asked waits for one.
  Domain domain;
  setenv("CROM_AUTOSTART", "0", 1);
  auto component = domain.component("manager");
  auto modes = component.modes();
  EXPECT_EQ(status_of([&] {modes.names();}), crom::Status::Mode);
  std::filesystem::create_directories(domain.dir());
  {
    std::ofstream table(domain.dir() + "/.modes");
    table << "mode\tnominal\nactive\tnominal\t/pilot\nmode\tsafe_stop\n";
  }
  EXPECT_EQ(modes.names(), (std::vector<std::string>{"nominal", "safe_stop"}));
  EXPECT_FALSE(modes.status().has_value());
  EXPECT_FALSE(modes.current().has_value());
  // Asked: no daemon takes it, and it fails at once, saying so (Aud-9); never waiting.
  auto request = modes.set("safe_stop");
  std::this_thread::sleep_for(300ms);
  try {
    (void)request.outcome();
    ADD_FAILURE() << "an outcome without a daemon";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Mode);
    EXPECT_NE(std::string(e.what()).find("no daemon to take it"), std::string::npos) << e.what();
  }
  EXPECT_EQ(status_of([&] {request.wait(200ms);}), crom::Status::Mode);
  // A mode there is not: said by its request.
  auto wrong = modes.set("flying");
  try {
    wrong.wait(5s);
    ADD_FAILURE() << "no exception";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Mode);
    EXPECT_NE(std::string(e.what()).find("no mode 'flying'"), std::string::npos) << e.what();
  }
  // A reason too long: the request fails at once, saying so (D-121).
  auto too_long = modes.set("safe_stop", std::string(300, 'x'));
  try {
    too_long.wait(5s);
    ADD_FAILURE() << "no exception";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Mode);
    EXPECT_NE(std::string(e.what()).find("longer than 256"), std::string::npos) << e.what();
  }
  // Nothing moved the mode epoch: no mode was reached.
  EXPECT_EQ(component.mode_epoch(), 0u);
  EXPECT_TRUE(modes.history().empty());
  EXPECT_EQ(status_of([&] {modes.set("");}), crom::Status::Argument);
  unsetenv("CROM_AUTOSTART");
}

TEST(Activities, of_the_process_without_a_component)
{
  // D-124: a program of ROS 2 takes activities from CROM without making a component; they
  // are of the component of the process, called as the program.
  const Domain & domain = process_domain();
  setenv("CROM_SHM_DIR", domain.dir().c_str(), 1);
  setenv("ROS_DOMAIN_ID", "6", 1);
  setenv("CROM_AUTOSTART", "0", 1);
  EXPECT_GT(crom::now().nanoseconds(), 0);
  std::atomic<int> steps{0};
  std::atomic<bool> stop{false};
  crom::Activity tick(
    "tick", every(2ms).deadline(1ms), [&](crom::Cycle & cycle) {
      ++steps;
      if (stop) {
        cycle.stop();
      }
    });
  crom::RunReports reports;
  std::thread running([&] {reports = crom::run(tick);});
  // Seen by CROM, as the program is called, with its activity.
  auto watcher = domain.component("watcher");
  std::vector<std::string> names;
  for (int i = 0; i < 500 && names.size() < 2; ++i) {
    try {
      names.clear();
      for (const auto & c : watcher.observe("/test_api").cycles) {
        names.push_back(c.name);
      }
    } catch (const crom::Error &) {
    }
    std::this_thread::sleep_for(10ms);
  }
  std::sort(names.begin(), names.end());
  EXPECT_EQ(names, (std::vector<std::string>{"/test_api", "/test_api:tick"}));
  while (steps < 5) {
    std::this_thread::sleep_for(1ms);
  }
  stop = true;
  running.join();
  ASSERT_EQ(reports.activities.size(), 1u);
  EXPECT_GE(reports.activities[0].steps, 5u);
  // An activity of the process does not run with a component, nor the other way round.
  crom::Activity loose("loose", every(1ms), [](crom::Cycle &) {});
  EXPECT_EQ(status_of([&] {crom::run(watcher, loose);}), crom::Status::Argument);
  // One of a component runs with its component.
  auto owned = watcher.activity("owned", every(1ms), [](crom::Cycle &) {});
  EXPECT_EQ(status_of([&] {crom::run(owned);}), crom::Status::Argument);
  // The process starts where it says (D-161): inactive, its activity waits.
  crom::start_in(crom::State::Inactive);
  std::atomic<int> waited{0};
  crom::Activity waits("waits", every(2ms), [&](crom::Cycle &) {++waited;});
  std::thread starting([&] {crom::run(waits);});
  bool inactive = false;
  for (int i = 0; i < 500 && !inactive; ++i) {
    try {
      inactive = watcher.observe("/test_api").state == crom::State::Inactive;
    } catch (const crom::Error &) {
    }
    std::this_thread::sleep_for(10ms);
  }
  std::this_thread::sleep_for(50ms);
  crom::shutdown();
  starting.join();
  crom::clear_shutdown();
  crom::start_in(crom::State::Active);
  EXPECT_TRUE(inactive);
  EXPECT_EQ(waited.load(), 0);
  EXPECT_EQ(status_of([] {crom::start_in(crom::State::Finalized);}), crom::Status::Argument);
  unsetenv("CROM_SHM_DIR");
  unsetenv("ROS_DOMAIN_ID");
  unsetenv("CROM_AUTOSTART");
}

TEST(Types, installed_and_their_definitions)
{
  const std::string text = crom::type_definition("std_msgs/msg/Header");
  EXPECT_NE(text.find("string frame_id"), std::string::npos) << text;
  EXPECT_NE(text.find("MSG: builtin_interfaces/Time"), std::string::npos) << text;
  EXPECT_EQ(status_of([] {crom::type_definition("std_msgs/msg/NoSuchType");}), crom::Status::Type);
  EXPECT_EQ(status_of([] {crom::type_definition("std_srvs/srv/SetBool_Request");}), crom::Status::Argument);
  const std::string json = crom::installed_types();
  EXPECT_EQ(json.rfind("{\"version\":1,", 0), 0u) << json;
  EXPECT_NE(json.find("\"std_srvs/srv/SetBool_Request\""), std::string::npos);
}

TEST(Api, the_clock_of_the_domain_from_outside)
{
  Domain domain;
  setenv("CROM_SHM_DIR", domain.dir().c_str(), 1);
  setenv("ROS_DOMAIN_ID", "9", 1);
  auto component = domain.component("clock_user");
  // A pin needs a daemon to keep it; a pin that cannot be is refused first.
  EXPECT_EQ(status_of([] {crom::clock::pin("sim");}), crom::Status::Unanswered);
  EXPECT_EQ(status_of([] {crom::clock::pin("gazebo 2w");}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::clock::unpin();}), crom::Status::Unanswered);
  EXPECT_FALSE(crom::clock::pinned().has_value());
  const auto first = crom::clock::restart();
  EXPECT_GT(first.after, first.before);
  EXPECT_EQ(crom::clock::restart().before, first.after);
  unsetenv("CROM_SHM_DIR");
  unsetenv("ROS_DOMAIN_ID");
}

TEST(Api, a_tool_sees_the_domain_without_being_a_component)
{
  Domain domain;
  setenv("CROM_SHM_DIR", domain.dir().c_str(), 1);
  setenv("ROS_DOMAIN_ID", "9", 1);
  auto talker = domain.component("talker");
  auto out = talker.connect_out<String>("/seen");
  EXPECT_NE(crom::system_view("topic list").find("\"/seen\""), std::string::npos);
  EXPECT_EQ(status_of([] {crom::system_view("nonsense");}), crom::Status::Argument);
  auto watch = crom::system_watch();
  EXPECT_FALSE(watch.look().empty());
  // A manager and the modes, without being a component (D-149, ABI 1.6): what it changes is
  // audited for its actor.
  setenv("CROM_ACTOR", "crom-manager:cpp", 1);
  auto manager = crom::system_manager(3s);
  const auto ps = manager.system_view("ps").wait(5s);
  EXPECT_TRUE(ps.done) << ps.why;
  EXPECT_NE(ps.told.find("\"/talker\""), std::string::npos) << ps.told;
  const auto refused = manager.transition("/nobody", crom::Transition::Activate).wait(5s);
  EXPECT_FALSE(refused.done);
  const std::string audit = crom::system_view("audit", "1h");
  EXPECT_NE(audit.find("\"actor\":\"crom-manager:cpp\""), std::string::npos) << audit;
  EXPECT_THROW(crom::system_view("param describe", "/talker"), crom::Error);
  auto modes = crom::system_modes();
  EXPECT_THROW(modes.status(), crom::Error);
  unsetenv("CROM_ACTOR");
  unsetenv("CROM_SHM_DIR");
  unsetenv("ROS_DOMAIN_ID");
}

namespace
{

// Components written as classes (D-157).
class Counter : public crom::Component
{
public:
  Counter(const Domain & domain, const std::string & name, std::uint64_t stop_at = 0)
  : crom::Component(name, "/", 6, domain.dir()), stop_at_(stop_at) {}

  void step(crom::Cycle & cycle) override
  {
    ++steps;
    if (stop_at_ > 0 && cycle.number() >= stop_at_) {
      cycle.stop();
    }
  }

  std::atomic<int> steps{0};

private:
  std::uint64_t stop_at_;
};

class Governed : public Counter
{
public:
  using Counter::Counter;

  bool on_transition(crom::Transition transition) override
  {
    std::lock_guard<std::mutex> lock(mutex);
    told.push_back(transition);
    return true;
  }

  std::mutex mutex;
  std::vector<crom::Transition> told;
};

class NoStep : public crom::Component
{
public:
  explicit NoStep(const Domain & domain)
  : crom::Component("no_step", "/", 6, domain.dir()) {}
};

// Whether `node` offers the services of a ROS 2 managed node, by the records of the domain.
bool offers_lifecycle(const Domain & domain, const std::string & node)
{
  const auto dir = std::filesystem::path(domain.dir()) / "endpoints";
  if (!std::filesystem::exists(dir)) {
    return false;
  }
  for (const auto & entry : std::filesystem::directory_iterator(dir)) {
    std::ifstream in(entry.path());
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (text.find(node + "/get_state") != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace

static_assert(crom::detail::overrides_step<Counter>);
static_assert(!crom::detail::overrides_step<crom::Component>);
static_assert(!crom::detail::overrides_step<NoStep>);
static_assert(crom::detail::overrides_on_transition<Governed>);
static_assert(!crom::detail::overrides_on_transition<Counter>);

TEST(Inheritance, a_class_runs_its_step_at_the_rate_of_the_schedule)
{
  Domain domain;
  Counter counter(domain, "counter", 20);
  const auto start = std::chrono::steady_clock::now();
  const auto report = counter.run(every(10ms));
  const auto took = std::chrono::steady_clock::now() - start;
  EXPECT_EQ(report.steps, 20u);
  EXPECT_EQ(counter.steps, 20);
  EXPECT_EQ(report.stop, crom::Stop::Step);
  // 20 cycles at 100 Hz: the first at once, the last 190 ms later.
  EXPECT_GE(took, 185ms);
  EXPECT_LT(took, 2s);
  // With max_cycles, and with inputs.
  Counter again(domain, "again");
  auto input = again.connect_in<String>("/inheritance_text");
  EXPECT_EQ(again.run(every(1ms).max_cycles(3), crom::Inputs(input)).steps, 3u);
  EXPECT_EQ(again.steps, 3);
  // The lambda style is still there for the same object.
  int by_lambda = 0;
  again.run(every(1ms).max_cycles(2), [&](crom::Cycle &) {++by_lambda;});
  EXPECT_EQ(by_lambda, 2);
  EXPECT_EQ(again.steps, 3);
}

TEST(Inheritance, its_transitions_go_to_on_transition_and_the_services_only_when_declared)
{
  Domain domain;
  Governed quiet(domain, "quiet", 3);
  quiet.run(every(1ms));
  EXPECT_EQ(quiet.told, (std::vector<crom::Transition>{crom::Transition::Configure, crom::Transition::Activate}));
  // A class that starts active offers nothing to ROS 2 unless it says so.
  EXPECT_FALSE(offers_lifecycle(domain, "/quiet"));
  Governed asked(domain, "asked", 3);
  std::thread looking([&] {asked.run(every(5ms).lifecycle_services(true));});
  bool seen = false;
  for (int i = 0; i < 200 && !seen; ++i) {
    seen = offers_lifecycle(domain, "/asked");
    std::this_thread::sleep_for(1ms);
  }
  looking.join();
  EXPECT_TRUE(seen);
  // One that does not start active is written to be driven: it offers them.
  Governed waiting(domain, "waiting");
  waiting.start_in(crom::State::Inactive);
  std::thread waits([&] {waiting.run(every(1ms).max_cycles(1));});
  bool offered = false;
  for (int i = 0; i < 500 && !offered; ++i) {
    offered = offers_lifecycle(domain, "/waiting");
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_TRUE(offered);
  EXPECT_EQ(waiting.steps, 0);
  // Asked once it made its way to inactive: before, activate is not a transition it has.
  for (int i = 0; i < 500 && waiting.state() != crom::State::Inactive; ++i) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(waiting.state(), crom::State::Inactive);
  auto tool = domain.component("tool");
  auto manager = tool.manager(3s);
  const bool activated = manager.transition("/waiting", crom::Transition::Activate).wait(5s).done;
  EXPECT_TRUE(activated);
  if (!activated) {
    crom::shutdown();
  }
  waits.join();
  crom::clear_shutdown();
  EXPECT_EQ(waiting.steps, 1);
  {
    std::lock_guard<std::mutex> lock(waiting.mutex);
    EXPECT_EQ(waiting.told.back(), crom::Transition::Activate);
  }
  // Declared not offered, though it waits.
  Governed silent(domain, "silent");
  std::thread silence([&] {
      silent.start_in(crom::State::Inactive);
      silent.run(every(1ms).lifecycle_services(false).max_cycles(1));
    });
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(offers_lifecycle(domain, "/silent"));
  crom::shutdown();
  silence.join();
  crom::clear_shutdown();
}

TEST(Inheritance, a_component_without_its_step_says_so)
{
  Domain domain;
  NoStep none(domain);
  try {
    none.run(every(1ms).max_cycles(3));
    FAIL() << "a component without a step ran";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Argument);
    EXPECT_NE(std::string(e.what()).find("component 'no_step' has no step"), std::string::npos) << e.what();
  }
  auto plain = domain.component("plain");
  EXPECT_EQ(status_of([&] {plain.run(every(1ms).max_cycles(3));}), crom::Status::Argument);
}

TEST(Inheritance, classes_and_lambdas_share_a_chain_of_the_process)
{
  const Domain & domain = process_domain();
  setenv("CROM_SHM_DIR", domain.dir().c_str(), 1);
  setenv("ROS_DOMAIN_ID", "6", 1);
  setenv("CROM_AUTOSTART", "0", 1);
  // Names of their own: the domain is the one of every test of the process.
  static std::atomic<int> run{0};
  const auto n = std::to_string(run++);
  Counter fast(domain, "fast" + n, 40);
  Governed slow(domain, "slow" + n);
  auto lambda = domain.component("lambda" + n);
  int by_lambda = 0;
  crom::Activity main_loop("main_loop", every(2ms));
  main_loop.add(fast);
  main_loop.add(slow).hz(250.0);
  main_loop.add(lambda, [&](crom::Cycle &) {++by_lambda;});
  const auto reports = crom::run(main_loop);
  ASSERT_EQ(reports.chains.size(), 1u);
  ASSERT_EQ(reports.chains[0].stages.size(), 3u);
  EXPECT_EQ(reports.chains[0].stages[0].steps, 40u);
  EXPECT_EQ(fast.steps, 40);
  // Half as often, and the lambda in every cycle.
  EXPECT_GE(slow.steps, 18);
  EXPECT_LE(slow.steps, 22);
  EXPECT_GE(by_lambda, 39);
  {
    // Its own code made its transitions, also in a chain.
    std::lock_guard<std::mutex> lock(slow.mutex);
    EXPECT_EQ(slow.told, (std::vector<crom::Transition>{crom::Transition::Configure, crom::Transition::Activate}));
  }
  // The reports for people: one line each.
  std::ostringstream out;
  out << reports;
  EXPECT_NE(out.str().find("chain 0: "), std::string::npos) << out.str();
  EXPECT_NE(out.str().find("stage 0: /fast0: 40 steps (step)"), std::string::npos) << out.str();
  EXPECT_NE(out.str().find("stage 2: "), std::string::npos) << out.str();
  unsetenv("CROM_SHM_DIR");
  unsetenv("ROS_DOMAIN_ID");
  unsetenv("CROM_AUTOSTART");
}

TEST(Inheritance, a_sequence_takes_classes_too)
{
  Domain domain;
  Counter first(domain, "first", 5);
  Governed second(domain, "second");
  crom::Sequence sequence;
  sequence.add(first);
  sequence.add(second);
  const auto report = sequence.run(every(1ms));
  ASSERT_EQ(report.stages.size(), 2u);
  EXPECT_EQ(first.steps, 5);
  EXPECT_EQ(second.steps, 5);
  std::lock_guard<std::mutex> lock(second.mutex);
  EXPECT_EQ(second.told, (std::vector<crom::Transition>{crom::Transition::Configure, crom::Transition::Activate}));
}

TEST(Inheritance, a_report_reads_in_one_line)
{
  crom::RunReport report;
  report.steps = 7;
  report.stop = crom::Stop::MaxCycles;
  report.deadline_misses = 1;
  report.max_step = 1500us;
  std::ostringstream out;
  out << report;
  EXPECT_EQ(
    out.str(), "7 steps (max_cycles), 0 held, 0 withheld, 1 late, 0 skipped, longest step 1500 us, latest start 0 us");
  report.realtime = 80;
  report.allocations = 2;
  report.budget_overruns = 3;
  std::ostringstream more;
  more << report;
  EXPECT_NE(more.str().find(", real time 80, 3 over budget, 2 allocated"), std::string::npos) << more.str();
  EXPECT_STREQ(crom::to_string(crom::Stop::DaemonLost), "daemon_lost");
}

namespace
{

// A component whose activities run its own methods (D-157, D-161): kept by the component,
// one as a member and one not.
class Twofold : public crom::Component
{
public:
  explicit Twofold(const Domain & domain)
  : crom::Component("twofold", "/", 6, domain.dir())
  {
    fast_ = activity("fast", crom::every(1ms), &Twofold::fast);
    activity("slow", crom::every(5ms), *this, &Twofold::slow);
  }

  std::atomic<int> fast_steps{0};
  std::atomic<int> slow_steps{0};

private:
  void fast(crom::Cycle &) {++fast_steps;}

  void slow(crom::Cycle & cycle)
  {
    ++slow_steps;
    if (cycle.number() >= 5) {
      cycle.stop();
    }
  }

  crom::Activity fast_;
};

}  // namespace

TEST(Inheritance, the_step_of_an_activity_is_a_method)
{
  Domain domain;
  Twofold twofold(domain);
  const auto reports = crom::run(twofold);
  ASSERT_EQ(reports.activities.size(), 2u);
  EXPECT_EQ(twofold.slow_steps, 5);
  EXPECT_EQ(reports.activities[1].steps, 5u);
  EXPECT_GE(twofold.fast_steps, 15);
  // Without its method, said.
  void (Twofold::*none)(crom::Cycle &) = nullptr;
  EXPECT_EQ(status_of([&] {twofold.activity("other", every(1ms), none);}), crom::Status::Argument);
}

namespace
{

// Stages whose steps are methods (D-157): of the component, or of another object.
class Driver : public crom::Component
{
public:
  explicit Driver(const Domain & domain)
  : crom::Component("driver", "/", 6, domain.dir()) {}

  void drive(crom::Cycle & cycle)
  {
    ++driven;
    if (cycle.number() >= 6) {
      cycle.stop();
    }
  }

  bool publish(crom::Cycle &) {++published; return true;}

  std::atomic<int> driven{0};
  std::atomic<int> published{0};
};

struct Orchestra
{
  void sense(crom::Cycle &) {++sensed;}
  int read(crom::Cycle &) {return ++read_with_inputs;}
  std::atomic<int> sensed{0};
  int read_with_inputs{0};
};

}  // namespace

TEST(Inheritance, a_stage_runs_a_method_of_its_component_or_of_another_object)
{
  Domain domain;
  Driver driver(domain);
  auto sensors = domain.component("sensors");
  auto input = sensors.connect_in<String>("/method_stage");
  Orchestra orchestra;
  crom::Activity rt("rt", every(1ms));
  rt.add(sensors, orchestra, &Orchestra::sense);
  rt.add(sensors, crom::Inputs(input), orchestra, &Orchestra::read).cycle("inputs");
  rt.add(driver, &Driver::drive).cycle("drive");
  rt.add(driver, crom::Inputs(), &Driver::publish).cycle("publish");
  const auto reports = crom::run(driver, rt);
  ASSERT_EQ(reports.chains.size(), 1u);
  ASSERT_EQ(reports.chains[0].stages.size(), 4u);
  EXPECT_EQ(driver.driven, 6);
  EXPECT_EQ(orchestra.sensed, 6);
  EXPECT_EQ(orchestra.read_with_inputs, 6);
  EXPECT_EQ(driver.published, 6);
  // A sequence takes them as well; a null method is said.
  crom::Sequence sequence;
  sequence.add(sensors, orchestra, &Orchestra::sense);
  EXPECT_EQ(
    status_of([&] {sequence.add(sensors, orchestra, static_cast<void (Orchestra::*)(crom::Cycle &)>(nullptr));}),
    crom::Status::Argument);
  // Closures still go where they went.
  int closures = 0;
  crom::Sequence plain;
  plain.add(sensors, [&](crom::Cycle & cycle) {if (++closures == 3) {cycle.stop();}});
  plain.run(every(1ms));
  EXPECT_EQ(closures, 3);
}

// ---- One execution model (D-161) ----

TEST(Run, an_activity_on_new_data_runs_when_it_comes_and_counts_its_steps)
{
  Domain domain;
  auto listener = domain.component("listener");
  auto talker = domain.component("talker");
  auto chatter = listener.connect_in<String>("/chatter");
  auto out = talker.connect_out<String>("/chatter");
  std::vector<std::string> heard;
  // No clock: it runs only when data comes, and max_cycles counts those steps.
  listener.activity(
    "listen", crom::on_new_data(chatter).max_cycles(3), [&] {
      chatter.drain([&](const String & m, const crom::SampleInfo &) {heard.push_back(m.data);});
    });
  std::thread speaking([&] {
      for (int i = 0; i < 3; ++i) {
        std::this_thread::sleep_for(50ms);
        out.set(text(std::to_string(i)));
      }
    });
  const auto reports = crom::run(listener);
  speaking.join();
  ASSERT_EQ(reports.activities.size(), 1u);
  EXPECT_EQ(reports.activities[0].steps, 3u);
  EXPECT_EQ(heard, (std::vector<std::string>{"0", "1", "2"}));
  // With nothing to wake it: refused when the run takes it, before any step.
  auto lonely = domain.component("lonely");
  lonely.activity("lone", crom::every(1ms).without_clock(), [] {});
  EXPECT_EQ(status_of([&] {crom::run(lonely);}), crom::Status::Argument);
}

TEST(Run, an_activity_on_request_answers_as_it_is_asked)
{
  Domain domain;
  auto node = domain.component("server");
  auto server = node.serve<AddTwoInts>("/add");
  auto asking = domain.component("asking");
  auto client = asking.client<AddTwoInts>("/add");
  node.activity("answer", crom::on_request(server).max_cycles(4), [&] {server.serve(add);});
  std::atomic<int> answered{0};
  std::thread asker([&] {
      for (std::int64_t n = 0; n < 4; ++n) {
        std::this_thread::sleep_for(30ms);
        client.call(numbers(n, 1));
        for (int i = 0; i < 2000 && !client.take(); ++i) {
          std::this_thread::sleep_for(1ms);
        }
        ++answered;
      }
    });
  const auto reports = crom::run(node);
  asker.join();
  EXPECT_EQ(reports.activities[0].steps, 4u);
  EXPECT_EQ(answered.load(), 4);
}

// A step of a chain with a clock of 30 s woken by requests serves each one as it comes
// (D-181): three asked in turn, answered long before the clock (with the old rule the second
// waited for it). With at_most it waits for its gap, never for the clock. What holds on any
// load (16.18): its runs are its first, by the clock, and at most one per gap among the
// instants that passed (a run serves every request there, also those that come meanwhile).
// Gives how many times the step ran and how long the run took.
static std::pair<int, std::chrono::nanoseconds> serve_three_in_a_slow_chain(double at_most)
{
  Domain domain;
  auto node = domain.component("server");
  auto server = node.serve<AddTwoInts>("/add");
  auto asking = domain.component("asking");
  auto client = asking.client<AddTwoInts>("/add");
  std::atomic<int> served{0}, steps{0};
  crom::Sequence chain;
  auto & stage = chain.add(
    node, crom::Inputs(server), [&](crom::Cycle & cycle) {
      ++steps;
      served += static_cast<int>(server.serve(add));
      if (served >= 3) {
        cycle.stop();
      }
    }).on_request();
  if (at_most > 0.0) {
    stage.at_most(at_most);
  }
  std::thread asker([&] {
      for (int i = 0; i < 2000 && !client.server_ready(); ++i) {
        std::this_thread::sleep_for(5ms);
      }
      std::this_thread::sleep_for(100ms);
      for (std::int64_t n = 0; n < 3; ++n) {
        client.call(numbers(n, 1));
        for (int i = 0; i < 50000 && !client.take(); ++i) {
          std::this_thread::sleep_for(200us);
        }
      }
    });
  const auto start = std::chrono::steady_clock::now();
  chain.run(every(30s).handle_signals(false));
  const auto took = std::chrono::steady_clock::now() - start;
  asker.join();
  EXPECT_EQ(served.load(), 3);
  return {steps.load(), took};
}

TEST(Run, a_step_of_a_chain_with_a_slow_clock_serves_each_request_as_it_comes)
{
  EXPECT_LT(serve_three_in_a_slow_chain(0.0).second, 10s);
}

TEST(Run, with_at_most_a_step_on_requests_waits_for_its_gap_not_for_its_clock)
{
  const auto [steps, took] = serve_three_in_a_slow_chain(5.0);
  EXPECT_LE(steps, 2 + took / 200ms) << steps << " runs in " << took.count() << " ns";
  EXPECT_LT(took, 10s);
}

TEST(Run, a_trigger_of_the_component_wakes_an_activity_in_another_thread)
{
  Domain domain;
  auto planner = domain.component("planner");
  auto ready = planner.trigger("ready");
  std::atomic<int> raised{0}, followed{0};
  planner.activity(
    "plan", crom::every(2ms).raises(ready), [&](crom::Cycle & cycle) {
      if (cycle.number() % 2 == 0) {
        ready.raise();
        ++raised;
      }
      if (cycle.number() >= 20) {
        cycle.stop();
      }
    });
  planner.activity("follow", crom::on(ready), [&] {++followed;});
  crom::run(planner);
  EXPECT_EQ(raised.load(), 10);
  EXPECT_GE(followed.load(), 9);
  EXPECT_LE(followed.load(), 10);
  // A trigger of a chain is not one of the component; raised outside a step, refused.
  crom::Activity chain("chain", crom::every(1ms));
  auto of_chain = chain.trigger("of_chain");
  EXPECT_EQ(status_of([&] {crom::every(1ms).on(of_chain);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {ready.raise();}), crom::Status::Argument);
}

TEST(Run, one_activity_runs_in_the_calling_thread_and_the_others_in_threads_of_crom)
{
  Domain domain;
  auto viewer = domain.component("viewer");
  std::set<std::thread::id> drawn, recorded;
  std::mutex mutex;
  viewer.activity(
    "draw", crom::every(2ms).in_calling_thread(), [&](crom::Cycle & cycle) {
      std::lock_guard<std::mutex> lock(mutex);
      drawn.insert(std::this_thread::get_id());
      if (cycle.number() >= 10) {
        cycle.stop();
      }
    });
  viewer.activity(
    "record", crom::every(2ms), [&] {
      std::lock_guard<std::mutex> lock(mutex);
      recorded.insert(std::this_thread::get_id());
    });
  crom::run(viewer);
  EXPECT_EQ(drawn, (std::set<std::thread::id>{std::this_thread::get_id()}));
  ASSERT_FALSE(recorded.empty());
  EXPECT_EQ(recorded.count(std::this_thread::get_id()), 0u);
  // Two that ask for it: refused before anything runs.
  viewer.activity("one", crom::every(2ms).in_calling_thread(), [] {});
  viewer.activity("two", crom::every(2ms).in_calling_thread(), [] {});
  EXPECT_EQ(status_of([&] {crom::run(viewer);}), crom::Status::Argument);
}

TEST(Run, several_components_each_from_its_state_and_with_its_code)
{
  Domain domain;
  auto camera = domain.component("camera");
  auto detector = domain.component("detector");
  std::vector<crom::Transition> told;
  camera.set_on_transition([&](crom::Transition t) {told.push_back(t); return true;});
  detector.start_in(crom::State::Unconfigured);
  std::atomic<int> grabbed{0}, detected{0};
  camera.activity(
    "grab", crom::every(2ms), [&](crom::Cycle & cycle) {
      ++grabbed;
      if (cycle.number() >= 10) {
        cycle.stop();
      }
    });
  detector.activity("detect", crom::every(2ms), [&] {++detected;});
  const auto reports = crom::run(camera, detector);
  EXPECT_EQ(reports.activities.size(), 2u);
  EXPECT_EQ(grabbed.load(), 10);
  EXPECT_EQ(detected.load(), 0) << "the detector waits unconfigured";
  EXPECT_EQ(told, (std::vector<crom::Transition>{crom::Transition::Configure, crom::Transition::Activate}));
}

namespace
{
// A component written as a class with activities that are not members (D-161).
class KeptCounter : public crom::Component
{
public:
  explicit KeptCounter(const Domain & domain)
  : crom::Component("counter", "/", 6, domain.dir())
  {
    activity("count", crom::every(1ms), &KeptCounter::count);
    activity("report", crom::every(5ms).max_cycles(4), [this] {reports_seen = counted.load();});
  }

  std::atomic<int> counted{0};
  int reports_seen = 0;

private:
  void count(crom::Cycle &) {++counted;}
};
}  // namespace

TEST(Run, a_class_keeps_its_activities_and_runs_with_one_call)
{
  Domain domain;
  KeptCounter counter(domain);
  const auto reports = crom::run(counter);
  ASSERT_EQ(reports.activities.size(), 2u);
  EXPECT_EQ(reports.activities[1].steps, 4u);
  EXPECT_EQ(reports.activities[1].held, 0u);
  EXPECT_EQ(reports.activities[1].withheld, 0u) << "no cycle is withheld by the activation";
  EXPECT_GT(counter.reports_seen, 0);
  // Taken by the run: a second run of nothing keeps the component alive, so is not done here.
}

// ---- Ports declared empty, connected later (D-160) ----

namespace
{
class Late : public crom::Component
{
public:
  explicit Late(const Domain & domain)
  : crom::Component("late", "/", 6, domain.dir())
  {
    EXPECT_FALSE(chatter_.connected());
    chatter_ = connect_in<String>("/chatter");
    out_ = connect_out<String>("/echo");
  }

  crom::In<String> chatter_;
  crom::Out<String> out_;
};
}  // namespace

TEST(Ports, a_port_is_declared_empty_and_connected_later)
{
  Domain domain;
  Late late(domain);
  EXPECT_TRUE(late.chatter_.connected());
  EXPECT_TRUE(static_cast<bool>(late.out_));
  late.out_.set(text("hi"));
  // Used before it is connected: an error that says how to connect it, never a crash.
  crom::In<String> empty_in;
  crom::Out<String> empty_out;
  crom::Server<AddTwoInts> empty_server;
  crom::Tf empty_tf;
  EXPECT_FALSE(empty_in);
  try {
    empty_in.get();
    FAIL() << "an input that is not connected was read";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Argument);
    EXPECT_NE(std::string(e.what()).find("connect_in()"), std::string::npos) << e.what();
  }
  EXPECT_EQ(status_of([&] {empty_out.set(text("x"));}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {empty_server.serve(add);}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {(void)empty_tf.latest("a", "b");}), crom::Status::Argument);
  // Named before it is connected: found when the run starts (D-179), not before.
  EXPECT_EQ(status_of([&] {crom::Inputs taken(empty_in);}), static_cast<crom::Status>(0));
  EXPECT_EQ(status_of([&] {crom::every(1ms).inputs(empty_in);}), static_cast<crom::Status>(0));
}

// ---- The order a component is made in does not matter (D-179) ----

namespace
{
// Its schedule names its output before the output is connected.
class LateTalker : public crom::Component
{
public:
  explicit LateTalker(const Domain & domain)
  : crom::Component("late_talker", "/", 6, domain.dir())
  {
    schedule(crom::hz(200.0).outputs(chatter_).max_cycles(3));
    chatter_ = connect_out<String>("/late_chatter");
  }
  void step(crom::Cycle &) override {chatter_.set(text("hi")); ++steps;}
  crom::Out<String> chatter_;
  int steps = 0;
};

// An activity made before its input is connected, woken by it.
class LateListener : public crom::Component
{
public:
  explicit LateListener(const Domain & domain)
  : crom::Component("late_listener", "/", 6, domain.dir())
  {
    activity("listen", crom::on_new_data(chatter_).max_cycles(2), &LateListener::listen);
    // Until the listener's run ends: the run ends with it, whatever the load.
    activity("count", crom::hz(20.0).inputs(other_), &LateListener::count);
    chatter_ = connect_in<String>("/late_chatter2");
    other_ = connect_in<String>("/late_other");
  }
  void listen(crom::Cycle &) {chatter_.drain([this](const String &, const crom::SampleInfo &) {++heard;});}
  void count(crom::Cycle &) {++counted;}
  crom::In<String> chatter_;
  crom::In<String> other_;
  std::atomic<int> heard{0};
  std::atomic<int> counted{0};
};

// Names a port it never connects.
class NeverConnected : public crom::Component
{
public:
  explicit NeverConnected(const Domain & domain)
  : crom::Component("never", "/", 6, domain.dir())
  {
    activity("main", crom::hz(100.0).outputs(out_).max_cycles(1), [] {});
  }
  crom::Out<String> out_;
};

// Names a port that is gone before the run.
class GonePort : public crom::Component
{
public:
  explicit GonePort(const Domain & domain)
  : crom::Component("gone", "/", 6, domain.dir())
  {
    auto local = connect_in<String>("/gone");
    schedule(crom::on_new_data(local).max_cycles(1));
  }
  void step(crom::Cycle &) override {}
};

std::string error_of(const std::function<void()> & body)
{
  try {
    body();
  } catch (const crom::Error & e) {
    return e.what();
  }
  return "";
}
}  // namespace

TEST(Ports, a_schedule_names_its_ports_before_they_are_connected)
{
  Domain domain;
  LateTalker talker(domain);
  const auto reports = crom::run(talker);
  ASSERT_EQ(reports.activities.size(), 1u);
  EXPECT_EQ(reports.activities[0].steps, 3u);
  EXPECT_EQ(talker.steps, 3);
}

TEST(Ports, an_activity_names_its_ports_before_they_are_connected)
{
  Domain domain;
  LateListener listener(domain);
  auto talker = domain.component("late_speaker");
  auto out = talker.connect_out<String>("/late_chatter2");
  std::atomic<bool> done{false};
  // Speaks once the other activity ran, until the run ends (at most 10 s: a hang detector): the
  // run ends with the listener's second cycle, which a loaded machine may give before the first
  // of a thread that came late (16.18).
  std::thread speaking([&] {
      const auto start = std::chrono::steady_clock::now();
      while (!done && std::chrono::steady_clock::now() - start < 10s) {
        std::this_thread::sleep_for(5ms);
        if (listener.counted > 0) {
          out.set(text("x"));
        }
      }
    });
  const auto reports = crom::run(listener);
  done = true;
  speaking.join();
  ASSERT_EQ(reports.activities.size(), 2u);
  EXPECT_GE(listener.heard, 1);
  EXPECT_GE(listener.counted, 1);
}

TEST(Ports, a_chain_names_its_ports_before_they_are_connected)
{
  Domain domain;
  auto sensor = domain.component("late_sensor");
  crom::Out<String> out;
  crom::In<String> in;
  int written = 0;
  crom::Activity rt("rt", crom::hz(200.0).max_cycles(3));
  rt.add(sensor, crom::Ports(out, in), [&](crom::Cycle &) {out.set(text("v")); ++written;});
  out = sensor.connect_out<String>("/late_chain");
  in = sensor.connect_in<String>("/late_chain_in");
  const auto reports = crom::run(rt);
  ASSERT_EQ(reports.chains.size(), 1u);
  EXPECT_EQ(written, 3);
}

TEST(Ports, inputs_given_to_run_are_found_when_it_starts)
{
  Domain domain;
  auto node = domain.component("late_runner");
  crom::In<String> in;
  crom::Inputs inputs(in);
  in = node.connect_in<String>("/late_run");
  int steps = 0;
  const auto report = node.run(crom::hz(200.0).max_cycles(2), inputs, [&](crom::Cycle &) {++steps;});
  EXPECT_EQ(report.steps, 2u);
  EXPECT_EQ(steps, 2);
}

TEST(Ports, a_port_never_connected_is_said_with_its_activity_and_component)
{
  Domain domain;
  NeverConnected never(domain);
  const std::string said = error_of([&] {crom::run(never);});
  EXPECT_NE(said.find("activity 'main' of component 'never'"), std::string::npos) << said;
  EXPECT_NE(said.find("an output of std_msgs/msg/String"), std::string::npos) << said;
  EXPECT_NE(said.find("port 1 of the 1"), std::string::npos) << said;
  EXPECT_NE(said.find("connect it with connect_out() before the run"), std::string::npos) << said;
  // Its own schedule, a chain and a run with inputs say the same.
  auto node = domain.component("never2");
  crom::In<String> in;
  node.schedule(crom::on_new_data(in).max_cycles(1));
  const std::string own = error_of([&] {crom::run(node);});
  EXPECT_NE(own.find("component 'never2' (its schedule)"), std::string::npos) << own;
  EXPECT_NE(own.find("connect_in()"), std::string::npos) << own;
  crom::Activity rt("rt", crom::hz(100.0).max_cycles(1));
  rt.add(node, crom::Ports(in), [](crom::Cycle &) {});
  const std::string chained = error_of([&] {crom::run(rt);});
  EXPECT_NE(chained.find("chain 'rt', step 1 (component 'never2')"), std::string::npos) << chained;
  auto other = domain.component("never3");
  const std::string direct = error_of([&] {other.run(crom::hz(100.0).max_cycles(1), crom::Inputs(in), [](crom::Cycle &) {});});
  EXPECT_NE(direct.find("component 'never3'"), std::string::npos) << direct;
  EXPECT_NE(direct.find("is not connected"), std::string::npos) << direct;
}

TEST(Ports, a_port_gone_before_the_run_is_an_error_never_a_crash)
{
  Domain domain;
  GonePort gone(domain);
  const std::string said = error_of([&] {crom::run(gone);});
  EXPECT_NE(said.find("component 'gone' (its schedule)"), std::string::npos) << said;
  EXPECT_NE(said.find("was destroyed before the run"), std::string::npos) << said;
}

TEST(Ports, a_port_moved_or_connected_again_is_found_where_it_is)
{
  Domain domain;
  auto node = domain.component("mover");
  auto talker = domain.component("mover_talker");
  auto out = talker.connect_out<String>("/moved_b");
  std::vector<crom::In<String>> ins;
  ins.emplace_back();
  std::atomic<int> heard{0};
  node.activity(
    "listen", crom::on_new_data(ins[0]).max_cycles(1), [&] {
      ins.front().drain([&](const String &, const crom::SampleInfo &) {++heard;});
    });
  // The vector grows: the input moves, and is found where it went.
  for (int i = 0; i < 16; ++i) {ins.emplace_back();}
  // Connected, then connected again elsewhere: the one it holds at the run is used.
  ins[0] = node.connect_in<String>("/moved_a");
  ins[0] = node.connect_in<String>("/moved_b");
  std::thread speaking([&] {
      for (int i = 0; i < 200 && heard == 0; ++i) {
        std::this_thread::sleep_for(10ms);
        out.set(text("x"));
      }
    });
  const auto reports = crom::run(node);
  speaking.join();
  EXPECT_EQ(heard, 1);
  EXPECT_EQ(reports.activities.at(0).steps, 1u);
}

// A component written as a class, taken to work by its program before its run (9.11):
// transition() without code is its own on_transition(), and the run goes on from there.
class Blinker : public crom::Component
{
public:
  Blinker(const std::string & name, const Domain & domain)
  : crom::Component(name, "/", 6, domain.dir())
  {
    start_in(crom::State::Unconfigured);
  }

  void step(crom::Cycle &) override {++steps;}

  bool on_transition(crom::Transition transition) override
  {
    said.push_back(crom::to_string(transition));
    return transition != refuse;
  }

  crom::Transition refuse = crom::Transition::Error;
  std::vector<std::string> said;
  int steps = 0;
};

TEST(Lifecycle, a_class_makes_its_transitions_by_hand_before_its_run_with_its_own_code)
{
  Domain domain;
  Blinker node("blinker", domain);
  EXPECT_TRUE(node.transition(crom::Transition::Configure));
  EXPECT_TRUE(node.transition(crom::Transition::Activate));
  const auto report = node.run(every(1ms).max_cycles(3));
  EXPECT_EQ(report.steps, 3u);
  EXPECT_EQ(node.steps, 3);
  EXPECT_EQ(node.said, (std::vector<std::string>{"configure", "activate"}));
  // Its code refuses to activate again; code given by hand is used instead of its own.
  EXPECT_TRUE(node.transition(crom::Transition::Deactivate));
  node.refuse = crom::Transition::Activate;
  EXPECT_FALSE(node.transition(crom::Transition::Activate));
  EXPECT_TRUE(node.transition(crom::Transition::Activate, [](crom::Transition) {return true;}));
  EXPECT_EQ(node.said, (std::vector<std::string>{"configure", "activate", "deactivate", "activate"}));
  EXPECT_EQ(node.state(), crom::State::Active);
}

TEST(Lifecycle, states_and_transitions_say_the_words_of_the_core)
{
  EXPECT_EQ(crom::to_string(crom::State::Inactive), "inactive");
  EXPECT_EQ(crom::to_string(crom::Transition::Error), "error");
  std::ostringstream out;
  out << crom::State::Finalized << " " << crom::Transition::Configure;
  EXPECT_EQ(out.str(), "finalized configure");
  EXPECT_EQ(crom::to_string(static_cast<crom::State>(9)), "unknown");
}

// ---- A component says how it runs (D-174) ----

namespace
{

class Talker : public crom::Component
{
public:
  Talker(const Domain & domain, std::uint64_t until)
  : crom::Component("talker", "/", 6, domain.dir()), until_(until)
  {
    out_ = connect_out<String>("/declared_chatter");
    schedule(crom::every(20ms).handle_signals(false));
  }

  void step(crom::Cycle & cycle) override
  {
    out_.set(text(std::to_string(cycle.number())));
    if (cycle.number() >= until_) {
      cycle.stop();
    }
  }

private:
  crom::Out<String> out_;
  std::uint64_t until_;
};

class Listener : public crom::Component
{
public:
  explicit Listener(const Domain & domain)
  : crom::Component("listener", "/", 6, domain.dir())
  {
    chatter_ = connect_in<String>("/declared_chatter");
    schedule(crom::on_new_data(chatter_).handle_signals(false));
  }

  void step(crom::Cycle &) override
  {
    chatter_.drain([&](const String & m, const crom::SampleInfo &) {heard.push_back(m.data);});
  }

  std::vector<std::string> heard;

private:
  crom::In<String> chatter_;
};

class Adder : public crom::Component
{
public:
  Adder(const Domain & domain, std::uint64_t answers)
  : crom::Component("adder", "/", 6, domain.dir())
  {
    sum_ = serve<AddTwoInts>("/declared_add");
    schedule(crom::on_request(sum_).max_cycles(answers).handle_signals(false));
  }

  void step(crom::Cycle &) override {sum_.serve(add);}

private:
  crom::Server<AddTwoInts> sum_;
};

// A class that declares its schedule and makes an activity too.
class Both : public crom::Component
{
public:
  explicit Both(const Domain & domain)
  : crom::Component("both", "/", 6, domain.dir())
  {
    schedule(crom::every(1ms).handle_signals(false));
    activity("report", crom::every(1ms), [] {});
  }

  void step(crom::Cycle &) override {}
};

}  // namespace

TEST(Declared, a_class_declares_its_schedule_and_run_runs_it_in_this_thread)
{
  Domain domain;
  Counter counter(domain, "counter", 5);
  const auto own = counter.schedule(every(2ms));
  EXPECT_EQ(own.name(), "counter");
  const auto me = std::this_thread::get_id();
  const auto report = counter.run();
  EXPECT_EQ(report.steps, 5u);
  EXPECT_EQ(report.stop, crom::Stop::Step);
  EXPECT_EQ(counter.steps, 5);
  EXPECT_EQ(std::this_thread::get_id(), me);
  // Used up by the run: run() again has nothing declared, and says how to say it.
  try {
    counter.run();
    ADD_FAILURE() << "run() without a schedule ran";
  } catch (const crom::Error & e) {
    EXPECT_NE(std::string(e.what()).find("declares no schedule"), std::string::npos) << e.what();
  }
  // Declared twice: said at once.
  Counter twice(domain, "twice", 1);
  twice.schedule(every(2ms));
  EXPECT_EQ(status_of([&] {twice.schedule(every(3ms));}), crom::Status::Argument);
}

TEST(Declared, components_with_their_own_schedules_run_together_on_data_and_by_rate)
{
  Domain domain;
  Talker talker(domain, 10);
  Listener listener(domain);
  const auto reports = crom::run(talker, listener);
  ASSERT_EQ(reports.activities.size(), 2u);
  EXPECT_EQ(reports.activities[0].steps, 10u);
  EXPECT_EQ(reports.activities[0].stop, crom::Stop::Step);
  EXPECT_EQ(reports.activities[1].stop, crom::Stop::Together);
  // The listener ran on the data: it heard what was said, in order, the last maybe not yet.
  ASSERT_GE(listener.heard.size(), 8u);
  for (std::size_t i = 0; i < listener.heard.size(); ++i) {
    EXPECT_EQ(listener.heard[i], std::to_string(i + 1));
  }
  EXPECT_LE(reports.activities[1].steps, 10u);
}

TEST(Declared, several_classes_with_different_rates_run_each_at_its_own)
{
  Domain domain;
  Counter fast(domain, "fast", 50), middle(domain, "middle"), slow(domain, "slow");
  fast.schedule(every(10ms));
  middle.schedule(every(25ms));
  slow.schedule(every(100ms));
  const auto reports = crom::run(fast, middle, slow);
  ASSERT_EQ(reports.activities.size(), 3u);
  // Half a second: 50 at 100 Hz, about 20 at 40 Hz and 5 at 10 Hz.
  EXPECT_EQ(reports.activities[0].steps, 50u);
  EXPECT_GE(reports.activities[1].steps, 15u);
  EXPECT_LE(reports.activities[1].steps, 25u);
  EXPECT_GE(reports.activities[2].steps, 3u);
  EXPECT_LE(reports.activities[2].steps, 7u);
}

TEST(Declared, a_server_declares_its_schedule_on_its_requests)
{
  Domain domain;
  Adder adder(domain, 3);
  auto asking = domain.component("asking");
  auto client = asking.client<AddTwoInts>("/declared_add");
  std::atomic<int> answered{0};
  std::thread asker([&] {
      for (std::int64_t n = 0; n < 3; ++n) {
        std::this_thread::sleep_for(30ms);
        client.call(numbers(n, 1));
        for (int i = 0; i < 2000 && !client.take(); ++i) {
          std::this_thread::sleep_for(1ms);
        }
        ++answered;
      }
    });
  const auto report = adder.run();
  asker.join();
  EXPECT_EQ(report.steps, 3u);
  EXPECT_EQ(report.stop, crom::Stop::MaxCycles);
  EXPECT_EQ(answered.load(), 3);
}

TEST(Declared, a_schedule_and_activities_on_one_component_are_refused_by_the_run)
{
  Domain domain;
  Both both(domain);
  try {
    crom::run(both);
    ADD_FAILURE() << "a component with its schedule and an activity ran";
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Argument);
    EXPECT_NE(std::string(e.what()).find("make its step one more activity"), std::string::npos) << e.what();
  }
}

namespace
{

// Plans and raises `ready` in some of its cycles.
class Planner : public crom::Component
{
public:
  explicit Planner(const Domain & domain)
  : crom::Component("planner", "/", 6, domain.dir())
  {
    ready = trigger("ready");
    schedule(crom::every(5ms).raises(ready).handle_signals(false));
  }

  void step(crom::Cycle & cycle) override
  {
    if (cycle.number() % 2 == 0 && cycle.number() <= 8) {
      ready.raise();
    }
    if (cycle.number() >= 20) {
      cycle.stop();
    }
  }

  crom::Trigger ready;
};

// Runs only when the planner says its plan is ready.
class Follower : public crom::Component
{
public:
  Follower(const Domain & domain, const crom::Trigger & ready)
  : crom::Component("follower", "/", 6, domain.dir())
  {
    schedule(crom::on(ready));
  }

  void step(crom::Cycle &) override {++followed;}

  std::atomic<int> followed{0};
};

}  // namespace

TEST(Declared, a_trigger_of_one_component_wakes_the_schedule_of_another)
{
  Domain domain;
  Planner planner(domain);
  Follower follower(domain, planner.ready);
  const auto reports = crom::run(planner, follower);
  EXPECT_EQ(reports.activities[0].stop, crom::Stop::Step);
  EXPECT_EQ(follower.followed.load(), 4);
}

// ---- A declared schedule is one cycle, which drives its component (D-174) ----

namespace
{

std::uint64_t monotonic_ns()
{
  return static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}

// How many pages of status a domain has: what `crom ps` lists.
std::size_t pages(const Domain & domain)
{
  std::size_t n = 0;
  for (const auto & entry : std::filesystem::directory_iterator(domain.dir() + "/status")) {
    n += entry.path().extension() == ".status";
  }
  return n;
}

// Says when each of its cycles was due, the pages it sees, and its transitions with their thread.
class Placed : public crom::Component
{
public:
  Placed(const Domain & domain, const std::string & name, crom::Schedule when)
  : crom::Component(name, "/", 6, domain.dir()), domain_(domain)
  {
    schedule(when.handle_signals(false));
  }

  void step(crom::Cycle & cycle) override
  {
    due.push_back(monotonic_ns() - static_cast<std::uint64_t>(cycle.late().count()));
    seen.push_back(pages(domain_));
    threads.push_back(std::this_thread::get_id());
  }

  bool on_transition(crom::Transition transition) override
  {
    told.emplace_back(transition, std::this_thread::get_id());
    return true;
  }

  std::vector<std::uint64_t> due;
  std::vector<std::size_t> seen;
  std::vector<std::thread::id> threads;
  std::vector<std::pair<crom::Transition, std::thread::id>> told;

private:
  const Domain & domain_;
};

}  // namespace

TEST(Declared, a_declared_schedule_is_one_cycle_that_keeps_its_place_in_an_order)
{
  Domain domain;
  // An order of one place, at +7 ms of 20 ms, as `crom schedule set` writes it.
  std::filesystem::create_directories(domain.dir());
  std::ofstream(domain.dir() + "/.schedule") << "crom-schedule\t1\norder\tc\t0\t/placed\t20000000\t7000000\n";
  Placed placed(domain, "placed", every(50ms).max_cycles(10));
  // Half a period away from its place when it starts.
  const std::uint64_t p = 20000000;
  const auto past = [&](std::uint64_t at) {return (at + p - 7000000) % p;};
  std::this_thread::sleep_for(std::chrono::nanoseconds((p / 2 + p - past(monotonic_ns())) % p));
  const auto report = placed.run();
  EXPECT_EQ(report.steps, 10u);
  // Each cycle due at its place, give or take the time between its start and its step.
  for (const auto due : placed.due) {
    const auto off = past(due);
    EXPECT_TRUE(off < 1000000 || off > p - 1000000) << off << " ns past its place";
  }
  // One page while it ran: the component's, no cycle that only drives it.
  for (const auto n : placed.seen) {
    EXPECT_EQ(n, 1u);
  }
  // Its transitions made by its own cycle, in the thread of its steps (this one: it is alone).
  ASSERT_EQ(placed.told.size(), 2u);
  EXPECT_EQ(placed.told[0].first, crom::Transition::Configure);
  EXPECT_EQ(placed.told[1].first, crom::Transition::Activate);
  for (const auto & [transition, thread] : placed.told) {
    EXPECT_EQ(thread, std::this_thread::get_id());
  }
}

TEST(Declared, each_declared_schedule_drives_its_component_in_its_own_thread)
{
  Domain domain;
  Placed a(domain, "a", every(3ms).max_cycles(30)), b(domain, "b", every(5ms));
  const auto reports = crom::run(a, b);
  ASSERT_EQ(reports.activities.size(), 2u);
  EXPECT_EQ(reports.activities[0].stop, crom::Stop::MaxCycles);
  // Two pages, one per component; each made its transitions in the thread of its steps.
  for (const auto n : a.seen) {
    EXPECT_EQ(n, 2u);
  }
  ASSERT_FALSE(a.threads.empty());
  ASSERT_FALSE(b.threads.empty());
  EXPECT_NE(a.threads[0], b.threads[0]);
  for (const Placed * c : {&a, &b}) {
    ASSERT_EQ(c->told.size(), 2u);
    for (const auto & [transition, thread] : c->told) {
      EXPECT_EQ(thread, c->threads[0]);
      EXPECT_NE(thread, std::this_thread::get_id());
    }
  }
}

// ---- What fmrico met writing programs by hand (D-179) ----

// A cycle is a handle of its step: not copied, so not kept (`cycles_.push_back(cycle)`).
static_assert(!std::is_copy_constructible_v<crom::Cycle> && !std::is_copy_assignable_v<crom::Cycle>);
static_assert(!std::is_move_constructible_v<crom::Cycle>);
// A component stays where it was made: `loggers.emplace_back(RTLogger(...))` does not compile.
static_assert(!std::is_move_constructible_v<crom::Component> && !std::is_copy_constructible_v<crom::Component>);
// Mailbox ends are declared empty and given later, as In and Out.
static_assert(std::is_default_constructible_v<crom::MailboxSender<String>>);
static_assert(std::is_default_constructible_v<crom::MailboxReceiver<String>>);
static_assert(std::is_move_assignable_v<crom::MailboxReceiver<String>>);
// Times of messages are assigned both ways; a stamp is no duration.
static_assert(std::is_convertible_v<crom::Time, crom::builtin_interfaces::msg::Time>);
static_assert(std::is_convertible_v<crom::builtin_interfaces::msg::Time, crom::Time>);
static_assert(std::is_convertible_v<crom::Duration, crom::builtin_interfaces::msg::Duration>);
static_assert(std::is_convertible_v<crom::builtin_interfaces::msg::Duration, crom::Duration>);
static_assert(!std::is_convertible_v<crom::Time, crom::builtin_interfaces::msg::Duration>);
static_assert(!std::is_convertible_v<crom::builtin_interfaces::msg::Duration, crom::Time>);
static_assert(!std::is_convertible_v<String, crom::Time>);

TEST(Manual, a_report_carries_the_name_of_what_ran)
{
  Domain domain;
  auto node = domain.component("reporter");
  node.activity("main", crom::hz(200.0).max_cycles(2), [] {});
  node.activity("aux", crom::hz(200.0).max_cycles(5), [] {});
  auto sensor = domain.component("sensor");
  crom::Activity rt("rt", crom::hz(200.0).max_cycles(5));
  rt.add(sensor, [](crom::Cycle &) {});
  const auto reports = crom::run(node, rt);
  ASSERT_EQ(reports.activities.size(), 2u);
  EXPECT_EQ(reports.activities[0].name, "/reporter:main");
  EXPECT_EQ(reports.activities[1].name, "/reporter:aux");
  ASSERT_EQ(reports.chains.size(), 1u);
  EXPECT_NE(reports.chains[0].whole.name.find("rt"), std::string::npos) << reports.chains[0].whole.name;
  std::ostringstream said;
  said << reports.activities[0];
  EXPECT_EQ(said.str().rfind("/reporter:main: ", 0), 0u) << said.str();
}

TEST(Manual, times_of_messages_are_assigned_both_ways)
{
  crom::std_msgs::msg::Header header;
  const crom::Time now = crom::Time::from_nanoseconds(1'700'000'000'123'456'789);
  header.stamp = now;
  EXPECT_EQ(header.stamp.sec, 1'700'000'000);
  EXPECT_EQ(header.stamp.nanosec, 123'456'789u);
  const crom::Time back = header.stamp;
  EXPECT_EQ(back, now);
  crom::builtin_interfaces::msg::Duration timeout;
  timeout = crom::Duration(-1500ms);
  EXPECT_EQ(timeout.sec, -2);
  EXPECT_EQ(timeout.nanosec, 500'000'000u);
  const crom::Duration again = timeout;
  EXPECT_EQ(again, crom::Duration(-1500ms));
  // What to_msg and from_msg said, the same.
  EXPECT_EQ(crom::Time::from_msg(header.stamp), back);
}

TEST(Manual, a_priority_given_is_the_one_used_and_checked)
{
  Domain domain;
  auto node = domain.component("prio");
  // Without real time a priority makes no sense: refused when the activity is made.
  EXPECT_EQ(status_of([&] {node.activity("a", crom::hz(10.0).priority(40), [] {});}), crom::Status::Argument);
  EXPECT_EQ(
    status_of([&] {node.activity("b", crom::hz(10.0).realtime(crom::Realtime::IfPermitted).priority(91), [] {});}),
    crom::Status::Argument);
  EXPECT_EQ(status_of([&] {node.activity("c", crom::hz(10.0).offset(100ms), [] {});}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {crom::hz(10.0).offset(-1ms);}), crom::Status::Argument);
  EXPECT_EQ(
    status_of([&] {node.activity("d", crom::hz(10.0).realtime(crom::Realtime::IfPermitted).priority(42), [] {});}),
    static_cast<crom::Status>(0));
}

TEST(Manual, offsets_stagger_activities_of_one_rate)
{
  Domain domain;
  auto node = domain.component("stagger");
  std::mutex lock;
  std::vector<std::int64_t> a, b;
  // When a cycle starts is the machine's out of real time (16.18); the instant it was due
  // (its time less how late it began) is the core's, as it tells each step.
  const auto due = [&](std::vector<std::int64_t> & to, crom::Cycle & cycle) {
      std::lock_guard<std::mutex> held(lock);
      to.push_back(cycle.now().nanoseconds() - cycle.late().count());
    };
  node.activity("a", crom::hz(20.0).max_cycles(5), [&](crom::Cycle & cycle) {due(a, cycle);});
  node.activity("b", crom::hz(20.0).offset(20ms), [&](crom::Cycle & cycle) {due(b, cycle);});
  crom::run(node);
  ASSERT_EQ(a.size(), 5u);
  ASSERT_GE(b.size(), 3u);
  // Where b's instants fall after a's in the period, by phase (a thread that came late begins
  // a period later, on the same instants): the median of every pair.
  std::vector<std::int64_t> gaps;
  for (const auto x : a) {
    for (const auto y : b) {
      gaps.push_back((((y - x) % 50000000) + 50000000) % 50000000);
    }
  }
  std::sort(gaps.begin(), gaps.end());
  const auto median = gaps[gaps.size() / 2];
  EXPECT_TRUE(median > 18000000 && median < 22000000) << median;
}

TEST(Manual, a_mailbox_is_declared_empty_and_wakes_an_activity)
{
  Domain domain;
  crom::Mailbox<crom::std_msgs::msg::Int32> mailbox("numbers", 8);
  crom::MailboxSender<crom::std_msgs::msg::Int32> sender;
  crom::MailboxReceiver<crom::std_msgs::msg::Int32> receiver;
  EXPECT_FALSE(sender);
  EXPECT_FALSE(receiver);
  EXPECT_EQ(status_of([&] {sender.send(crom::std_msgs::msg::Int32{1});}), crom::Status::Argument);
  EXPECT_EQ(status_of([&] {(void)receiver.take();}), crom::Status::Argument);
  auto node = domain.component("boxed");
  std::vector<int> got;
  // Named before it is given its mailbox: found when the run starts.
  node.activity(
    "listen", crom::on_new_data(receiver).max_cycles(3), [&] {
      receiver.drain([&](const crom::std_msgs::msg::Int32 & m) {got.push_back(m.data);});
    });
  sender = mailbox.sender();
  receiver = mailbox.receiver();
  EXPECT_TRUE(sender && receiver);
  // A second receiver says how to keep the one there is.
  try {
    (void)mailbox.receiver();
    FAIL() << "a second receiver";
  } catch (const crom::Error & e) {
    EXPECT_NE(std::string(e.what()).find("take it once"), std::string::npos) << e.what();
  }
  std::thread speaking([&] {
      for (int i = 1; i <= 3; ++i) {
        std::this_thread::sleep_for(30ms);
        sender.send(crom::std_msgs::msg::Int32{i});
      }
    });
  const auto reports = crom::run(node);
  speaking.join();
  EXPECT_EQ(reports.activities.at(0).steps, 3u);
  EXPECT_EQ(got, (std::vector<int>{1, 2, 3}));
}

namespace
{
class Logger : public crom::Component
{
public:
  Logger(const std::string & name, const Domain & domain)
  : crom::Component(name, "/", 6, domain.dir())
  {
    activity(name + "_main", crom::hz(100.0).max_cycles(3), [this] {++steps;});
  }
  std::atomic<int> steps{0};
};

// A class of ROS 2 that keeps an activity of the process, made of one of its methods.
class Publisher
{
public:
  Publisher()
  {
    activity_ = crom::Activity("publisher", crom::hz(200.0).max_cycles(3), &Publisher::publish, this);
  }
  crom::Activity & activity() {return activity_;}
  int count = 0;

private:
  void publish() {++count;}
  crom::Activity activity_;
};
}  // namespace

TEST(Manual, a_run_takes_a_container_that_mixes_components_and_chains)
{
  Domain domain;
  Logger a("logger_1", domain), b("logger_2", domain), c("logger_3", domain);
  auto sensor = domain.component("sensor_c");
  int chained = 0;
  crom::Activity rt("rt", crom::hz(100.0).max_cycles(3));
  rt.add(sensor, [&](crom::Cycle &) {++chained;});
  std::vector<crom::Runnable> all{a, b, c};
  all.emplace_back(rt);
  const auto reports = crom::run(all);
  EXPECT_EQ(reports.activities.size(), 3u);
  EXPECT_EQ(reports.chains.size(), 1u);
  // The same with a list written in place, and a container next to others.
  Logger d("logger_4", domain), e("logger_5", domain);
  EXPECT_EQ(crom::run({d, e}).activities.size(), 2u);
  Logger f("logger_6", domain), g("logger_7", domain);
  std::vector<crom::Runnable> some{f};
  EXPECT_EQ(crom::run(some, g).activities.size(), 2u);
}

TEST(Manual, an_activity_of_the_process_is_made_of_a_method_and_its_object)
{
  Publisher publisher;
  const auto reports = crom::run(publisher.activity());
  EXPECT_EQ(publisher.count, 3);
  ASSERT_EQ(reports.activities.size(), 1u);
  void (Publisher::* none)() = nullptr;
  EXPECT_EQ(status_of([&] {crom::Activity("x", crom::hz(1.0), none, &publisher);}), crom::Status::Argument);
  struct Thing
  {
    void go(crom::Cycle &) {}
  };
  EXPECT_EQ(status_of([&] {crom::Activity("y", crom::hz(1.0), &Thing::go, static_cast<Thing *>(nullptr));}),
    crom::Status::Argument);
}

// ---- Gaps found by the examples and EasyNav (2026-12-25) ----

TEST(Run, an_activity_wakes_on_the_data_of_inputs_it_does_not_own)
{
  Domain domain;
  auto listener = domain.component("watcher");
  auto talker = domain.component("talker_w");
  auto chatter = listener.connect_in<String>("/chatter_w");
  auto raw = listener.connect_in_generic("/raw_w", "std_msgs/msg/String");
  auto out = talker.connect_out<String>("/chatter_w");
  auto raw_out = talker.connect_out<String>("/raw_w");
  std::vector<std::string> heard;
  int raw_seen = 0;
  // No clock and not its own: read where it is kept; a generic input wakes it as any other.
  listener.activity(
    "sense", crom::on_new_data_of(chatter, raw), [&](crom::Cycle & cycle) {
      chatter.drain([&](const String & m, const crom::SampleInfo &) {heard.push_back(m.data);});
      raw.drain([&](const std::uint8_t *, std::size_t, const crom::SampleInfo &) {++raw_seen;});
      if (heard.size() == 2 && raw_seen == 2) {cycle.stop();}
    });
  std::thread speaking([&] {
      for (int i = 0; i < 2; ++i) {
        std::this_thread::sleep_for(50ms);
        out.set(text(std::to_string(i)));
        std::this_thread::sleep_for(50ms);
        raw_out.set(text("r"));
      }
    });
  const auto started = std::chrono::steady_clock::now();
  const auto reports = crom::run(listener);
  speaking.join();
  EXPECT_LT(std::chrono::steady_clock::now() - started, 900ms) << "woken by data, not by a clock";
  ASSERT_EQ(reports.activities.size(), 1u);
  EXPECT_GE(reports.activities[0].steps, 2u);
  EXPECT_EQ(heard, (std::vector<std::string>{"0", "1"}));
  EXPECT_EQ(raw_seen, 2);
  // An output is no input to wake on.
  EXPECT_EQ(status_of([&] {(void)crom::on_new_data_of(out);}), crom::Status::Argument);
}

TEST(Guarded, with_and_recover_take_lvalue_and_rvalue_callables_and_an_empty_one_says_so)
{
  crom::Guarded<int> counter("counter_lv", 1);
  auto add = [](int & v) {v += 1;};
  const auto read = [](const int & v) {return v;};
  counter.with(add);                           // an lvalue
  counter.with([](int & v) {v *= 10;});        // an rvalue
  EXPECT_EQ(counter.with(read), 20);
  std::function<void(int &)> boom = [](int &) {throw std::runtime_error("half done");};
  EXPECT_THROW(counter.with(boom), std::runtime_error);
  auto fix = [](int & v) {v = 7;};
  counter.recover(fix);
  EXPECT_EQ(counter.with(read), 7);
  // Declared empty, given its state later (D-160).
  crom::Guarded<int> later;
  EXPECT_FALSE(later.made());
  EXPECT_EQ(status_of([&] {later.with(add);}), crom::Status::Argument);
  later = crom::Guarded<int>("later", 3);
  EXPECT_TRUE(later.made());
  EXPECT_EQ(later.with(read), 3);
}

TEST(Mailbox, declared_empty_and_made_later)
{
  std::optional<crom::Mailbox<int>> maybe;
  crom::Mailbox<int> box;
  EXPECT_FALSE(box.made());
  EXPECT_EQ(status_of([&] {(void)box.sender();}), crom::Status::Argument);
  box = crom::Mailbox<int>("made_later", 2);
  maybe.emplace("in_optional", 2);
  auto sender = box.sender();
  auto receiver = box.receiver();
  EXPECT_TRUE(sender.send(5));
  EXPECT_EQ(receiver.take(), std::optional<int>(5));
  EXPECT_TRUE(maybe->made());
}

TEST(Options, with_local_never_leaves_the_machine)
{
  const auto local = crom::Options{}.with_local().with_integrity();
  EXPECT_TRUE(local.local);
  EXPECT_TRUE(local.integrity);
  EXPECT_FALSE(crom::Options{}.local);
}

TEST(Run, max_cycles_zero_is_refused_by_the_core_as_in_every_language)
{
  EXPECT_EQ(status_of([] {(void)crom::hz(10.0).max_cycles(0);}), crom::Status::Argument);
}

TEST(Run, the_component_of_a_chain_given_to_the_run_is_told_what_to_do)
{
  Domain domain;
  auto sensor = domain.component("sensor_chain");
  crom::Activity chain("rt", crom::every(5ms).max_cycles(3));
  chain.add(sensor, [](crom::Cycle &) {});
  try {
    crom::run(sensor, chain);
    FAIL() << "refused";
  } catch (const crom::Error & e) {
    const std::string said = e.what();
    EXPECT_NE(said.find("chain 'rt'"), std::string::npos) << said;
    EXPECT_EQ(said.find("give the others a name"), std::string::npos) << said;
  }
}
