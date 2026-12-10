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

// The CDR runtime the generated message code is built on.

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/cdr.hpp"

using crom::cdr::Reader;
using crom::cdr::Writer;
using Bytes = std::vector<std::uint8_t>;

namespace
{

// Runs `write` twice: to measure, and to fill a buffer of exactly that size.
template<typename F>
Bytes written(F && write)
{
  Writer measure(nullptr, 0);
  write(measure);
  Bytes bytes(measure.size());
  Writer writer(bytes.data(), bytes.size());
  write(writer);
  EXPECT_TRUE(writer.fits());
  EXPECT_EQ(writer.size(), bytes.size());
  return bytes;
}

template<typename F>
std::string failure_of(F && body)
{
  try {
    body();
  } catch (const crom::Error & e) {
    EXPECT_EQ(e.status(), crom::Status::Message);
    return e.what();
  }
  return "";
}

}  // namespace

TEST(Cdr, header_and_primitives_with_their_alignment)
{
  const Bytes bytes = written(
    [](Writer & w) {
      w.put(std::uint8_t{0x11});
      w.put(std::uint16_t{0x2233});
      w.put(std::uint8_t{0x44});
      w.put(std::uint32_t{0x55667788});
      w.put(true);
      w.put(std::int64_t{-2});
      w.put(1.5f);
      w.put(-0.25);
    });
  const Bytes expected = {
    0x00, 0x01, 0x00, 0x00,
    0x11, 0x00, 0x33, 0x22,
    0x44, 0x00, 0x00, 0x00, 0x88, 0x77, 0x66, 0x55,
    0x01, 0x00, 0x00, 0x00,
    0xfe, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x00, 0x00, 0xc0, 0x3f, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xd0, 0xbf};
  EXPECT_EQ(bytes, expected);

  Reader r(bytes.data(), bytes.size());
  std::uint8_t a = 0, c = 0;
  std::uint16_t b = 0;
  std::uint32_t d = 0;
  bool e = false;
  std::int64_t f = 0;
  float g = 0;
  double h = 0;
  r.get(a); r.get(b); r.get(c); r.get(d); r.get(e); r.get(f); r.get(g); r.get(h);
  EXPECT_EQ(a, 0x11); EXPECT_EQ(b, 0x2233); EXPECT_EQ(c, 0x44); EXPECT_EQ(d, 0x55667788u);
  EXPECT_TRUE(e); EXPECT_EQ(f, -2); EXPECT_EQ(g, 1.5f); EXPECT_EQ(h, -0.25);
  EXPECT_EQ(r.remaining(), 0u);
}

TEST(Cdr, extreme_values_round_trip)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Bytes bytes = written(
    [&](Writer & w) {
      w.put(std::numeric_limits<std::int8_t>::min());
      w.put(std::numeric_limits<std::int16_t>::min());
      w.put(std::numeric_limits<std::int32_t>::min());
      w.put(std::numeric_limits<std::int64_t>::min());
      w.put(std::numeric_limits<std::uint64_t>::max());
      w.put(std::numeric_limits<float>::infinity());
      w.put(-std::numeric_limits<double>::infinity());
      w.put(nan);
      w.put(std::numeric_limits<double>::denorm_min());
    });
  Reader r(bytes.data(), bytes.size());
  std::int8_t a; std::int16_t b; std::int32_t c; std::int64_t d; std::uint64_t e;
  float f; double g, h, i;
  r.get(a); r.get(b); r.get(c); r.get(d); r.get(e); r.get(f); r.get(g); r.get(h); r.get(i);
  EXPECT_EQ(a, std::numeric_limits<std::int8_t>::min());
  EXPECT_EQ(b, std::numeric_limits<std::int16_t>::min());
  EXPECT_EQ(c, std::numeric_limits<std::int32_t>::min());
  EXPECT_EQ(d, std::numeric_limits<std::int64_t>::min());
  EXPECT_EQ(e, std::numeric_limits<std::uint64_t>::max());
  EXPECT_EQ(f, std::numeric_limits<float>::infinity());
  EXPECT_EQ(g, -std::numeric_limits<double>::infinity());
  EXPECT_NE(h, h);
  EXPECT_EQ(i, std::numeric_limits<double>::denorm_min());
}

TEST(Cdr, strings)
{
  const Bytes bytes = written(
    [](Writer & w) {
      w.string("hi");
      w.string("");
      w.string("ñandú €");
    });
  const Bytes start = {0x00, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 'h', 'i', 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00};
  ASSERT_GE(bytes.size(), start.size());
  EXPECT_EQ(Bytes(bytes.begin(), bytes.begin() + start.size()), start);
  Reader r(bytes.data(), bytes.size());
  std::string a = "old", b = "old", c;
  r.string(a); r.string(b); r.string(c);
  EXPECT_EQ(a, "hi"); EXPECT_EQ(b, ""); EXPECT_EQ(c, "ñandú €");
  EXPECT_EQ(crom::cdr::utf8_length(c), 7u);
  EXPECT_EQ(crom::cdr::utf8_length(""), 0u);

  // A NUL inside a string cannot be sent.
  EXPECT_NE(failure_of([] {Writer w(nullptr, 0); w.string(std::string("a\0b", 3));}).find("NUL"), std::string::npos);

  // ROS also writes an empty string as length 0 without terminator.
  const Bytes bare = {0, 1, 0, 0, 0, 0, 0, 0};
  Reader bare_reader(bare.data(), bare.size());
  std::string empty = "x";
  bare_reader.string(empty);
  EXPECT_EQ(empty, "");
}

TEST(Cdr, malformed_strings_are_refused)
{
  const auto read = [](const Bytes & bytes) {
      return failure_of([&] {Reader r(bytes.data(), bytes.size()); std::string s; r.string(s);});
    };
  EXPECT_NE(read({0, 1, 0, 0, 3, 0, 0, 0, 'h', 'i', 'x'}).find("terminator"), std::string::npos);
  EXPECT_NE(read({0, 1, 0, 0, 9, 0, 0, 0, 'h', 'i', 0}).find("truncated"), std::string::npos);
  EXPECT_NE(read({0, 1, 0, 0, 0xff, 0xff, 0xff, 0xff}).find("truncated"), std::string::npos);
  EXPECT_NE(read({0, 1, 0, 0, 3, 0}).find("truncated"), std::string::npos);
  // Not UTF-8: a lone continuation byte, an overlong form, a surrogate, a truncated sequence, too large.
  for (const Bytes & bad : std::vector<Bytes>{{0x80}, {0xc0, 0xaf}, {0xed, 0xa0, 0x80}, {0xe2, 0x82}, {0xf4, 0x90, 0x80, 0x80}, {0xff}}) {
    Bytes message = {0, 1, 0, 0, static_cast<std::uint8_t>(bad.size() + 1), 0, 0, 0};
    message.insert(message.end(), bad.begin(), bad.end());
    message.push_back(0);
    EXPECT_NE(read(message).find("UTF-8"), std::string::npos);
  }
  // The core's one rule, both ways: a NUL inside is not read either, and what is not
  // UTF-8 is not sent (the whole list of cases is checked on the core's C interface).
  EXPECT_NE(read({0, 1, 0, 0, 4, 0, 0, 0, 'a', 0, 'b', 0}).find("NUL"), std::string::npos);
  EXPECT_NE(failure_of([] {Writer w(nullptr, 0); w.string("a\xff");}).find("UTF-8"), std::string::npos);
  EXPECT_NE(failure_of([] {crom::cdr::utf8_length("\xc0\xaf");}).find("UTF-8"), std::string::npos);
  EXPECT_EQ(crom::cdr::text("a\xc3\xb1\xe2\x82\xac\xf0\x9f\x98\x80", 10), 4u);
  EXPECT_EQ(crom::cdr::text(nullptr, 0), 0u);
}

TEST(Cdr, sequences_and_arrays)
{
  const std::vector<std::uint16_t> shorts = {1, 2, 3};
  const std::vector<double> none;
  const std::vector<bool> flags = {true, false, true};
  const std::array<float, 2> pair = {1.0f, 2.0f};
  const std::array<bool, 3> triple = {true, true, false};
  const Bytes bytes = written(
    [&](Writer & w) {
      w.put(std::uint8_t{9});
      w.put_sequence(shorts);
      w.put_sequence(none);
      w.put_sequence(flags);
      w.put_array(pair.data(), pair.size());
      w.put_array(triple.data(), triple.size());
    });
  const Bytes expected = {
    0, 1, 0, 0,
    9, 0, 0, 0, 3, 0, 0, 0, 1, 0, 2, 0, 3, 0, 0, 0,
    0, 0, 0, 0,
    3, 0, 0, 0, 1, 0, 1, 0,
    0, 0, 0x80, 0x3f, 0, 0, 0, 0x40,
    1, 1, 0};
  EXPECT_EQ(bytes, expected);

  Reader r(bytes.data(), bytes.size());
  std::uint8_t nine = 0;
  std::vector<std::uint16_t> s = {7, 7, 7, 7, 7};
  std::vector<double> d = {1.0};
  std::vector<bool> f;
  std::array<float, 2> p{};
  std::array<bool, 3> t{};
  r.get(nine); r.get_sequence(s); r.get_sequence(d); r.get_sequence(f);
  r.get_array(p.data(), p.size()); r.get_array(t.data(), t.size());
  EXPECT_EQ(s, shorts); EXPECT_TRUE(d.empty()); EXPECT_EQ(f, flags); EXPECT_EQ(p, pair); EXPECT_EQ(t, triple);
  // An empty array reads and writes nothing, not even padding.
  Writer w(nullptr, 0);
  w.put(std::uint8_t{1});
  w.put_array(static_cast<const double *>(nullptr), 0);
  EXPECT_EQ(w.size(), 5u);
}

TEST(Cdr, lengths_the_message_cannot_hold_are_refused_before_reserving_memory)
{
  // A sequence that claims four thousand million doubles in a 12-byte message.
  const Bytes huge = {0, 1, 0, 0, 0xff, 0xff, 0xff, 0xef, 1, 2, 3, 4};
  EXPECT_NE(
    failure_of([&] {Reader r(huge.data(), huge.size()); std::vector<double> v; r.get_sequence(v);}).find("truncated"),
    std::string::npos);
  EXPECT_NE(
    failure_of([&] {Reader r(huge.data(), huge.size()); std::vector<bool> v; r.get_sequence(v);}).find("truncated"),
    std::string::npos);
  EXPECT_NE(failure_of([&] {Reader r(huge.data(), huge.size()); r.count(1);}).find("truncated"), std::string::npos);
  // Exactly what fits is fine; a zero minimum size does not divide by zero.
  const Bytes exact = {0, 1, 0, 0, 2, 0, 0, 0, 7, 8};
  Reader r(exact.data(), exact.size());
  EXPECT_EQ(r.count(1), 2u);
  Reader z(exact.data(), exact.size());
  EXPECT_EQ(z.count(0), 2u);
}

TEST(Cdr, bad_headers_booleans_and_truncation)
{
  for (const Bytes & bad : std::vector<Bytes>{{}, {0}, {0, 1, 0}, {0, 0, 0, 0}, {1, 1, 0, 0}, {0, 2, 0, 0}, {0xff, 0xff, 0xff, 0xff}}) {
    EXPECT_FALSE(failure_of([&] {Reader r(bad.data(), bad.size());}).empty());
  }
  EXPECT_FALSE(failure_of([] {Reader r(nullptr, 100);}).empty());
  for (std::uint8_t v : {2, 3, 0x80, 0xff}) {
    const Bytes bytes = {0, 1, 0, 0, v};
    EXPECT_NE(failure_of([&] {Reader r(bytes.data(), bytes.size()); bool b; r.get(b);}).find("boolean"), std::string::npos);
    EXPECT_FALSE(failure_of([&] {Reader r(bytes.data(), bytes.size()); std::array<bool, 1> a; r.get_array(a.data(), 1);}).empty());
  }
  // Every shortening of a message is an error, never a read past the end.
  const Bytes whole = written(
    [](Writer & w) {
      w.put(std::uint8_t{1}); w.put(std::uint64_t{2}); w.string("abc"); w.put_sequence(std::vector<std::int32_t>{4, 5});
    });
  for (std::size_t size = 0; size < whole.size(); ++size) {
    const Bytes cut(whole.begin(), whole.begin() + size);
    const std::string why = failure_of(
      [&] {
        Reader r(cut.data(), cut.size());
        std::uint8_t a; std::uint64_t b; std::string s; std::vector<std::int32_t> v;
        r.get(a); r.get(b); r.string(s); r.get_sequence(v);
      });
    EXPECT_FALSE(why.empty()) << "a message cut to " << size << " bytes was accepted";
  }
}

TEST(Cdr, a_writer_never_writes_past_its_buffer_and_still_measures)
{
  const auto write = [](Writer & w) {
      w.put(std::uint32_t{1}); w.string("hello world"); w.put_sequence(std::vector<double>(10, 1.0)); w.put(std::uint8_t{2});
    };
  const Bytes whole = written(write);
  for (std::size_t capacity = 0; capacity < whole.size(); ++capacity) {
    // Canary bytes after the buffer must survive.
    Bytes buffer(capacity + 16, 0xa5);
    Writer w(buffer.data(), capacity);
    write(w);
    EXPECT_FALSE(w.fits());
    EXPECT_EQ(w.size(), whole.size());
    for (std::size_t i = capacity; i < buffer.size(); ++i) {
      ASSERT_EQ(buffer[i], 0xa5) << "wrote past a buffer of " << capacity;
    }
  }
  // Counting saturates instead of wrapping around.
  Writer w(nullptr, 0);
  const std::uint8_t one = 1;
  w.put_array(&one, 1);
  w.put_array(static_cast<const std::uint8_t *>(nullptr) + 0, 0);
  EXPECT_EQ(w.size(), 5u);
}

TEST(Cdr, bounds)
{
  Writer w(nullptr, 0);
  EXPECT_NO_THROW(w.bound(3, 3, "field"));
  EXPECT_NO_THROW(w.bound(0, 0, "field"));
  const std::string why = failure_of([&] {w.bound(4, 3, "field");});
  EXPECT_EQ(why, "field: length 4 exceeds the bound 3");
  const Bytes bytes = {0, 1, 0, 0};
  Reader r(bytes.data(), bytes.size());
  EXPECT_NO_THROW(r.bound(1, 1, "x"));
  EXPECT_EQ(failure_of([&] {r.bound(2, 1, "x");}), "x: length 2 exceeds the bound 1");
  EXPECT_NE(failure_of([&] {w.length(0x100000000ull);}).find("too long"), std::string::npos);
}
