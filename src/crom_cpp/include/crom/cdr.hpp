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
#include <type_traits>
#include <vector>

#include "crom/error.hpp"

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "crom/cdr.hpp supports little-endian machines only"
#endif

namespace crom
{
namespace cdr
{

/// Bytes of the header: little-endian CDR, no options.
constexpr std::size_t HEADER_SIZE = 4;

/// Whether `size` bytes at `data` are well-formed UTF-8.
inline bool valid_utf8(const char * data, std::size_t size) noexcept
{
  const unsigned char * s = reinterpret_cast<const unsigned char *>(data);
  std::size_t i = 0;
  while (i < size) {
    const unsigned char c = s[i];
    std::size_t extra;
    std::uint32_t code;
    if (c < 0x80) {
      ++i;
      continue;
    } else if (c >= 0xc2 && c <= 0xdf) {
      extra = 1; code = c & 0x1fu;
    } else if (c >= 0xe0 && c <= 0xef) {
      extra = 2; code = c & 0x0fu;
    } else if (c >= 0xf0 && c <= 0xf4) {
      extra = 3; code = c & 0x07u;
    } else {
      return false;
    }
    if (size - i <= extra) {
      return false;
    }
    for (std::size_t k = 1; k <= extra; ++k) {
      if ((s[i + k] & 0xc0u) != 0x80u) {
        return false;
      }
      code = (code << 6) | (s[i + k] & 0x3fu);
    }
    // Overlong forms, surrogates and values past the last code point.
    if ((extra == 2 && code < 0x800u) || (extra == 3 && code < 0x10000u) ||
      (code >= 0xd800u && code <= 0xdfffu) || code > 0x10ffffu)
    {
      return false;
    }
    i += extra + 1;
  }
  return true;
}

/// Number of characters (code points) of a UTF-8 string; bounds of strings count these.
inline std::size_t utf8_length(const std::string & text) noexcept
{
  std::size_t n = 0;
  for (const char c : text) {
    n += (static_cast<unsigned char>(c) & 0xc0u) != 0x80u;
  }
  return n;
}

[[noreturn]] inline void fail(const std::string & what)
{
  throw Error(Status::Message, what);
}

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

  /// A string: its length counting the terminator, the text and the terminator.
  void string(const std::string & text)
  {
    if (text.find('\0') != std::string::npos) {
      fail("a string cannot contain a NUL character");
    }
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
    if (!valid_utf8(start, size)) {
      fail("string is not UTF-8");
    }
    text.assign(start, size);
    position_ += length;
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
T decode(const std::uint8_t * data, std::size_t size)
{
  T message;
  decode(data, size, message);
  return message;
}

}  // namespace cdr
}  // namespace crom

#endif  // CROM__CDR_HPP_
