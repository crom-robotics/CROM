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

#ifndef CROM__CDR_HPP_
#define CROM__CDR_HPP_

// The small runtime the generated message code uses: CDR, as ROS 2 puts messages on the wire.
//
// A message starts with a 4-byte header and its fields follow, each aligned to its own size
// counting from the end of the header. Everything is little endian.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include "crom/crom.h"
#include "crom/error.hpp"

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "crom/cdr.hpp supports little-endian machines only"
#endif

/// Public CROM types and functions.
namespace crom
{
/// CDR readers, writers and borrowed views used by generated message types.
namespace cdr
{

/// Bytes of the header: little-endian CDR, no options.
constexpr std::size_t HEADER_SIZE = 4;

/// Throws a message error with the supplied diagnostic.
[[noreturn]] inline void fail(const std::string & what)
{
  throw Error(Status::Message, what);
}

/// The core's one rule for the text of a string (UTF-8 without NUL), for both directions;
/// returns its characters (code points), which is what bounds count.
inline std::size_t text(const char * data, std::size_t size)
{
  std::size_t characters = 0;
  if (crom_cdr_text(data, size, &characters) != CROM_OK) {
    fail(crom_last_error());
  }
  return characters;
}

/// Characters of a string, for its bound; what is not text by the core's rule is refused.
inline std::size_t utf8_length(std::string_view text)
{
  return cdr::text(text.data(), text.size());
}

/// The UTF-16 units of a text (UTF-8, already checked by the core's rule), in order: what a
/// wstring is on the wire. Calls `unit(char16_t)` for each.
template<typename F>
void for_each_utf16(std::string_view text, F && unit)
{
  for (std::size_t i = 0; i < text.size(); ) {
    const auto byte = static_cast<unsigned char>(text[i]);
    const std::size_t extra = byte < 0x80 ? 0 : byte < 0xe0 ? 1 : byte < 0xf0 ? 2 : 3;
    char32_t point = extra == 0 ? byte : byte & (0x3f >> extra);
    for (std::size_t k = 1; k <= extra; ++k) {
      point = (point << 6) | (static_cast<unsigned char>(text[i + k]) & 0x3f);
    }
    i += extra + 1;
    if (point >= 0x10000) {
      point -= 0x10000;
      unit(static_cast<char16_t>(0xd800 + (point >> 10)));
      unit(static_cast<char16_t>(0xdc00 + (point & 0x3ff)));
    } else {
      unit(static_cast<char16_t>(point));
    }
  }
}

/// UTF-16 units of a text, for the bound of a wstring.
inline std::size_t utf16_length(std::string_view text)
{
  cdr::text(text.data(), text.size());
  std::size_t units = 0;
  for_each_utf16(text, [&units](char16_t) {++units;});
  return units;
}

/// Appends UTF-16 units to UTF-8 text; false if they are not UTF-16 (half a pair).
inline bool append_utf16(const char16_t * units, std::size_t count, std::string & text)
{
  for (std::size_t i = 0; i < count; ++i) {
    char32_t point = units[i];
    if (point >= 0xd800 && point <= 0xdbff) {
      if (i + 1 == count || units[i + 1] < 0xdc00 || units[i + 1] > 0xdfff) {
        return false;
      }
      point = 0x10000 + ((point - 0xd800) << 10) + (units[++i] - 0xdc00);
    } else if (point >= 0xdc00 && point <= 0xdfff) {
      return false;
    }
    if (point < 0x80) {
      text.push_back(static_cast<char>(point));
    } else if (point < 0x800) {
      text.push_back(static_cast<char>(0xc0 | (point >> 6)));
      text.push_back(static_cast<char>(0x80 | (point & 0x3f)));
    } else if (point < 0x10000) {
      text.push_back(static_cast<char>(0xe0 | (point >> 12)));
      text.push_back(static_cast<char>(0x80 | ((point >> 6) & 0x3f)));
      text.push_back(static_cast<char>(0x80 | (point & 0x3f)));
    } else {
      text.push_back(static_cast<char>(0xf0 | (point >> 18)));
      text.push_back(static_cast<char>(0x80 | ((point >> 12) & 0x3f)));
      text.push_back(static_cast<char>(0x80 | ((point >> 6) & 0x3f)));
      text.push_back(static_cast<char>(0x80 | (point & 0x3f)));
    }
  }
  return true;
}

/// Bytes of a message read in place (the data of an image, a point cloud...): they borrow
/// from the message, which must outlive them. Nothing is copied.
class Bytes
{
public:
  /// Creates an empty view.
  Bytes() = default;
  /// Borrows `size` bytes. The buffer must outlive the view.
  Bytes(const std::uint8_t * data, std::size_t size) noexcept : data_(data), size_(size) {}

  /// Points to the borrowed bytes.
  const std::uint8_t * data() const noexcept {return data_;}
  /// Number of bytes in the value.
  std::size_t size() const noexcept {return size_;}
  /// Whether there are no bytes.
  bool empty() const noexcept {return size_ == 0;}
  /// Iterator to the first byte.
  const std::uint8_t * begin() const noexcept {return data_;}
  /// Iterator past the last byte.
  const std::uint8_t * end() const noexcept {return data_ + size_;}
  /// Accesses the byte at the given index.
  std::uint8_t operator[](std::size_t i) const noexcept {return data_[i];}
  /// A copy that does not depend on the message.
  std::vector<std::uint8_t> to_vector() const {return std::vector<std::uint8_t>(begin(), end());}

  /// Whether both values contain the same bytes in the same order.
  bool operator==(const Bytes & other) const noexcept
  {
    return size_ == other.size_ && (size_ == 0 || std::memcmp(data_, other.data_, size_) == 0);
  }
  /// Whether the byte strings differ.
  bool operator!=(const Bytes & other) const noexcept {return !(*this == other);}

private:
  const std::uint8_t * data_{nullptr};
  std::size_t size_{0};
};

/// Writes a message into a buffer.
///
/// It never writes past the buffer: when the message does not fit, it keeps counting, so
/// that size() tells how much room was needed.
class Writer
{
public:
  /// `buffer` may be null if `capacity` is 0: nothing is written, only measured.
  Writer(std::uint8_t * buffer, std::size_t capacity) noexcept
  : buffer_(buffer), capacity_(capacity)
  {
    const std::uint8_t header[HEADER_SIZE] = {0x00, 0x01, 0x00, 0x00};
    raw(header, HEADER_SIZE);
  }

  /// Size of the message so far, header included.
  std::size_t size() const noexcept {return position_;}

  /// Whether everything written so far fitted in the buffer.
  bool fits() const noexcept {return position_ <= capacity_;}

  /// A number or a boolean.
  template<typename T>
  void put(T value) noexcept
  {
    static_assert(std::is_arithmetic<T>::value, "put() takes numbers and booleans");
    align(sizeof(T));
    raw(&value, sizeof(T));
  }

  /// `count` numbers in a row, without a length (a fixed array).
  template<typename T>
  void put_array(const T * data, std::size_t count) noexcept
  {
    static_assert(std::is_arithmetic<T>::value, "put_array() takes numbers and booleans");
    if (count != 0) {
      align(sizeof(T));
      raw(data, count * sizeof(T));
    }
  }

  /// A sequence of numbers: its length and the numbers.
  template<typename T>
  void put_sequence(const std::vector<T> & values)
  {
    length(values.size());
    put_array(values.data(), values.size());
  }

  /// `std::vector<bool>` is packed: its elements go one by one.
  void put_sequence(const std::vector<bool> & values)
  {
    length(values.size());
    for (const bool v : values) {
      put(v);
    }
  }

  /// The length of a sequence.
  void length(std::size_t count)
  {
    if (count > 0xffffffffull) {
      fail("a sequence is too long for a message");
    }
    put(static_cast<std::uint32_t>(count));
  }

  /// A wstring: the count of its UTF-16 units, then each one in four bytes (as ROS 2 puts
  /// it on the wire). The text is UTF-8, as every string of CROM.
  void wstring(const std::string & text)
  {
    length(utf16_length(text));
    for_each_utf16(text, [this](char16_t unit) {put(static_cast<std::uint32_t>(unit));});
  }

  /// A string: its length counting the terminator, the text and the terminator.
  void string(const std::string & text)
  {
    cdr::text(text.data(), text.size());
    length(text.size() + 1);
    raw(text.data(), text.size());
    const std::uint8_t terminator = 0;
    raw(&terminator, 1);
  }

  /// Checks a length against the bound declared for it.
  void bound(std::size_t length, unsigned long long limit, const char * what) const
  {
    if (length > limit) {
      fail(
        std::string(what) + ": length " + std::to_string(length) + " exceeds the bound " +
        std::to_string(limit));
    }
  }

private:
  void align(std::size_t alignment) noexcept
  {
    const std::size_t misplaced = (position_ - HEADER_SIZE) % alignment;
    if (misplaced != 0) {
      static const std::uint8_t zeros[8] = {0, 0, 0, 0, 0, 0, 0, 0};
      raw(zeros, alignment - misplaced);
    }
  }

  void raw(const void * data, std::size_t size) noexcept
  {
    if (size <= capacity_ && position_ <= capacity_ - size) {
      std::memcpy(buffer_ + position_, data, size);
    }
    // Saturates instead of wrapping: a message this large never fits anyway.
    position_ = size > SIZE_MAX - position_ ? SIZE_MAX : position_ + size;
  }

  std::uint8_t * buffer_;
  std::size_t capacity_;
  std::size_t position_{0};
};

/// Reads a message from a buffer. Anything that does not fit what it finds is an Error.
class Reader
{
public:
  /// Creates a reader whose input is supplied to reset().
  Reader(const std::uint8_t * data, std::size_t size)
  : data_(data), size_(size)
  {
    if (data == nullptr || size < HEADER_SIZE) {
      fail("the message is shorter than its header");
    }
    if (data[0] != 0x00 || data[1] != 0x01) {
      fail("unsupported message encoding");
    }
    position_ = HEADER_SIZE;
  }

  /// Bytes not read yet.
  std::size_t remaining() const noexcept {return size_ - position_;}

  /// A number.
  template<typename T>
  void get(T & value)
  {
    static_assert(std::is_arithmetic<T>::value, "get() takes numbers and booleans");
    align(sizeof(T));
    raw(&value, sizeof(T));
  }

  /// A boolean: only 0 and 1 are booleans.
  void get(bool & value)
  {
    std::uint8_t byte = 0;
    raw(&byte, 1);
    if (byte > 1) {
      fail("invalid boolean");
    }
    value = byte == 1;
  }

  /// `count` numbers in a row, without a length (a fixed array).
  template<typename T>
  void get_array(T * data, std::size_t count)
  {
    static_assert(std::is_arithmetic<T>::value, "get_array() takes numbers and booleans");
    if (count != 0) {
      align(sizeof(T));
      raw(data, count * sizeof(T));
    }
  }

  /// Decodes the fields of a fixed-size CDR array.
  void get_array(bool * data, std::size_t count)
  {
    for (std::size_t i = 0; i < count; ++i) {
      get(data[i]);
    }
  }

  /// A sequence of numbers.
  template<typename T>
  void get_sequence(std::vector<T> & values)
  {
    const std::size_t n = count(sizeof(T));
    values.resize(n);
    get_array(values.data(), n);
  }

  /// Decodes the length and elements of a CDR sequence.
  void get_sequence(std::vector<bool> & values)
  {
    const std::size_t n = count(1);
    values.assign(n, false);
    for (std::size_t i = 0; i < n; ++i) {
      bool v = false;
      get(v);
      values[i] = v;
    }
  }

  /// The length of a sequence whose elements take at least `min_size` bytes each. A length
  /// the rest of the message cannot hold is refused before anything is reserved for it.
  std::size_t count(std::size_t min_size)
  {
    std::uint32_t n = 0;
    get(n);
    if (n > remaining() / (min_size == 0 ? 1 : min_size)) {
      fail("the message is truncated");
    }
    return n;
  }

  /// A string.
  void string(std::string & text)
  {
    std::uint32_t length = 0;
    get(length);
    if (length > remaining()) {
      fail("the message is truncated");
    }
    const char * start = reinterpret_cast<const char *>(data_ + position_);
    // The length counts a terminating NUL; zero means an empty string without one.
    std::size_t size = length;
    if (length != 0) {
      if (start[length - 1] != '\0') {
        fail("string without terminator");
      }
      size = length - 1;
    }
    cdr::text(start, size);
    text.assign(start, size);
    position_ += length;
  }

  /// A wstring: UTF-16 units of four bytes each, decoded into UTF-8 text.
  void wstring(std::string & text)
  {
    const std::size_t units = count(4);
    std::vector<char16_t> code(units);
    for (auto & unit : code) {
      std::uint32_t value = 0;
      get(value);
      if (value > 0xffff) {
        fail("a wstring unit that is not UTF-16");
      }
      unit = static_cast<char16_t>(value);
    }
    text.clear();
    if (!append_utf16(code.data(), code.size(), text)) {
      fail("a wstring that is not UTF-16");
    }
    cdr::text(text.data(), text.size());
  }

  /// A string read in place: it borrows from the message.
  void string(std::string_view & text)
  {
    std::uint32_t length = 0;
    get(length);
    if (length > remaining()) {
      fail("the message is truncated");
    }
    const char * start = reinterpret_cast<const char *>(data_ + position_);
    std::size_t size = length;
    if (length != 0) {
      if (start[length - 1] != '\0') {
        fail("string without terminator");
      }
      size = length - 1;
    }
    cdr::text(start, size);
    text = std::string_view(start, size);
    position_ += length;
  }

  /// `count` bytes in a row (a fixed array), read in place.
  void bytes(Bytes & out, std::size_t count)
  {
    if (count > remaining()) {
      fail("the message is truncated");
    }
    out = Bytes(data_ + position_, count);
    position_ += count;
  }

  /// A sequence of bytes, read in place.
  void bytes(Bytes & out)
  {
    bytes(out, count(1));
  }

  /// Checks a length against the bound declared for it.
  void bound(std::size_t length, unsigned long long limit, const char * what) const
  {
    if (length > limit) {
      fail(
        std::string(what) + ": length " + std::to_string(length) + " exceeds the bound " +
        std::to_string(limit));
    }
  }

private:
  void align(std::size_t alignment)
  {
    const std::size_t misplaced = (position_ - HEADER_SIZE) % alignment;
    if (misplaced != 0) {
      const std::size_t padding = alignment - misplaced;
      if (padding > remaining()) {
        fail("the message is truncated");
      }
      position_ += padding;
    }
  }

  void raw(void * out, std::size_t size)
  {
    if (size > remaining()) {
      fail("the message is truncated");
    }
    std::memcpy(out, data_ + position_, size);
    position_ += size;
  }

  const std::uint8_t * data_;
  std::size_t size_;
  std::size_t position_{0};
};

/// Encodes `message` into `buffer` and returns the size of the encoded message. If it is
/// larger than `capacity`, the message did not fit and the buffer holds only part of it.
template<typename T>
std::size_t encode(const T & message, std::uint8_t * buffer, std::size_t capacity)
{
  Writer writer(buffer, capacity);
  message.encode(writer);
  return writer.size();
}

/// Encodes `message` into a vector of exactly its size.
template<typename T>
std::vector<std::uint8_t> encode(const T & message)
{
  std::vector<std::uint8_t> bytes(encode(message, nullptr, 0));
  encode(message, bytes.data(), bytes.size());
  return bytes;
}

/// Decodes a message. Throws crom::Error if the bytes are not one.
template<typename T>
void decode(const std::uint8_t * data, std::size_t size, T & message)
{
  Reader reader(data, size);
  message.decode(reader);
}

template<typename T>
/// Decodes a CDR message into the supplied value.
T decode(const std::uint8_t * data, std::size_t size)
{
  T message;
  decode(data, size, message);
  return message;
}

}  // namespace cdr
}  // namespace crom

#endif  // CROM__CDR_HPP_
