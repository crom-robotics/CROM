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

// Reading a topic allocates nothing once what the input keeps is large enough (D-47):
// strings and sequences are decoded into what the value before held.

#include <unistd.h>

#include <atomic>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <new>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"
#include "crom/rcl_interfaces/msg/list_parameters_result.hpp"
#include "crom/sensor_msgs/msg/image.hpp"
#include "crom/std_msgs/msg/string.hpp"

namespace
{
// Counting is on only for the thread under test.
thread_local bool counting = false;
std::atomic<std::size_t> allocations{0};
}  // namespace

void * operator new(std::size_t size)
{
  if (counting) {
    allocations.fetch_add(1);
  }
  void * p = std::malloc(size == 0 ? 1 : size);
  if (p == nullptr) {
    throw std::bad_alloc();
  }
  return p;
}

void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}

TEST(NoAlloc, reading_messages_with_strings_and_sequences)
{
  const std::string dir = "/dev/shm/crom-cpp-noalloc-" + std::to_string(getpid());
  std::filesystem::remove_all(dir);
  {
    crom::Component c("node", "/", 6, dir);
    auto text_out = c.connect_out<crom::std_msgs::msg::String>("/text");
    auto text_in = c.connect_in<crom::std_msgs::msg::String>("/text");
    auto image_out = c.connect_out<crom::sensor_msgs::msg::Image>("/image");
    auto image_in = c.connect_in<crom::sensor_msgs::msg::Image>("/image");
    auto list_out = c.connect_out<crom::rcl_interfaces::msg::ListParametersResult>("/list");
    auto list_in = c.connect_in<crom::rcl_interfaces::msg::ListParametersResult>("/list");

    // Two of each, of different sizes, written in turns.
    std::vector<crom::std_msgs::msg::String> texts(2);
    texts[0].data = "short";
    texts[1].data = "a somewhat longer text, longer than what fits in place";
    std::vector<crom::sensor_msgs::msg::Image> images(2);
    std::vector<crom::rcl_interfaces::msg::ListParametersResult> lists(2);
    for (unsigned n = 0; n < 2; ++n) {
      images[n].header.frame_id = "camera_with_a_long_name_" + std::to_string(n);
      images[n].height = 2 + n;
      images[n].width = 3;
      images[n].encoding = n == 0 ? "rgb8" : "mono16_with_a_long_name";
      images[n].step = 9;
      images[n].data.assign(9 * (2 + n), static_cast<std::uint8_t>(n));
      for (unsigned i = 0; i < 2 + n; ++i) {
        lists[n].names.push_back("parameter_with_a_long_name_" + std::to_string(i));
        lists[n].prefixes.push_back("prefix_with_a_long_name_" + std::to_string(i));
      }
    }
    auto round = [&](std::size_t k) {
        text_out.set(texts[k % 2]);
        image_out.set(images[k % 2]);
        list_out.set(lists[k % 2]);
        ASSERT_EQ(text_in.get()->data, texts[k % 2].data);
        ASSERT_EQ(image_in.get()->data, images[k % 2].data);
        ASSERT_EQ(image_in.get()->encoding, images[k % 2].encoding);
        ASSERT_EQ(list_in.get()->names, lists[k % 2].names);
      };
    // The first rounds make what is kept, at its largest.
    for (std::size_t k = 0; k < 4; ++k) {
      round(k);
    }
    allocations = 0;
    counting = true;
    for (std::size_t k = 4; k < 200; ++k) {
      round(k);
    }
    counting = false;
    EXPECT_EQ(allocations.load(), 0u) << "reading allocated";
  }
  std::filesystem::remove_all(dir);
}
