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

#ifndef CROM__CROM_HPP_
#define CROM__CROM_HPP_

// CROM for C++: components that read and write topics.
//
//   crom::Component component("talker");
//   auto chatter = component.connect_out<example_interfaces::msg::String>("/chatter");
//   chatter.set(message);
//
//   auto input = component.connect_in<example_interfaces::msg::String>("/chatter");
//   if (const auto * message = input.get()) { ... }
//
// Message types are generated from the ROS 2 definitions with crom_generate_interfaces()
// in CMake. Every failure is a crom::Error. An object is used by one thread at a time;
// different objects may be used from different threads.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <exception>
#include <functional>
#include <initializer_list>
#include <map>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "crom/cdr.hpp"
#include "crom/crom.h"
#include "crom/error.hpp"
#include "crom/macros.hpp"
#include "crom/ros_convert.hpp"

namespace crom
{

namespace detail
{
// The room of a line of the console of the core (D-186): a formatted message fits in it.
inline constexpr std::size_t LOG_LINE = 1024;

// printf into `text`; its length, at most what fits (a longer one is cut, and the console
// says so).
template<std::size_t N, typename ... Args>
std::size_t printed(std::array<char, N> & text, const char * format, Args ... args)
{
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-security"
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
#endif
  const int length = std::snprintf(text.data(), text.size(), format, args ...);
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
  return length > 0 ? std::min(static_cast<std::size_t>(length), text.size() - 1) : 0;
}

// The defaults of a connection, as the core says them (crom_options_default).
inline crom_options_t options_default()
{
  crom_options_t options = CROM_OPTIONS_INIT;
  crom_options_default(&options);
  return options;
}
}  // namespace detail

/// Settings of one connection; its defaults are the core's (crom_options_default, D-118).
struct Options
{
  /// Largest message in bytes. Zero (the default): what its type says if it has a largest
  /// size, and otherwise a small start that grows when a message does not fit. Declared, it
  /// is where an elastic topic starts, and all there is in a fixed one.
  std::size_t capacity{detail::options_default().capacity};
  /// Maximum simultaneous readers per writer. Defaults to 64.
  std::uint32_t max_readers{detail::options_default().max_readers};
  /// How many of them reading at once the writer never waits for. Zero (the default): a
  /// few to start with, more if they are needed; in a fixed topic, eight.
  std::uint32_t wait_free_readers{detail::options_default().wait_free_readers};
  /// The memory of a written topic is reserved whole from the start and never made again:
  /// what does not fit is an error. Defaults to false, allowing growth.
  bool fixed{detail::options_default().fixed};
  /// History depth announced on the ROS graph. Defaults to 10.
  std::uint32_t depth{detail::options_default().depth};
  /// Reliable (default) or best effort, as announced on the ROS graph.
  bool reliable{detail::options_default().reliable};
  /// Transient local or volatile (default), as announced on the ROS graph.
  bool transient_local{detail::options_default().transient_local};
  /// For an output: how many of its last messages are kept besides the latest one, so that
  /// a reader that drains the topic misses none. Zero, the default, keeps only the latest value.
  std::uint32_t history{detail::options_default().history};
  /// Never leaves this machine: an output is not sent outside, an input is not fed from
  /// outside, even when a node outside publishes the topic. Defaults to false.
  bool local{detail::options_default().local};
  /// Its messages are checked: an output adds a check to each one, an input refuses what
  /// does not match (damaged, of another topic, without a check) as if it had not come. Every
  /// writer of the topic must add it: declare it where it is written too, or in the system.
  /// Defaults to false.
  bool integrity{detail::options_default().integrity};
  /// For an output: how long each message is good for after it is published. Older, the
  /// readers of CROM take it as none: get gives nothing, and a cycle that reads it is held,
  /// as with a stale input. Zero (the default): for ever.
  std::chrono::nanoseconds valid_for{static_cast<std::int64_t>(detail::options_default().valid_for_ns)};
  /// For an input of a real-time cycle: it reads only writers that help it, every read in a
  /// counted number of steps. A writer that gives no help (an elastic one) is then refused
  /// when the cycle starts. False (the default): such a writer is read in a bounded number of
  /// tries, and a read overtaken at every try is busy (`busy()`, D-177).
  bool wait_free{detail::options_default().wait_free};

  /// Builds default options with a caller-supplied capacity.
  /// @param capacity Message size in bytes. Zero selects the capacity from the message type.
  /// @return Connection options with all other fields at their defaults.
  static Options with_capacity(std::size_t capacity)
  {
    Options options;
    options.capacity = capacity;
    return options;
  }

  /// These options, for a topic whose memory is reserved whole and never made again.
  Options as_fixed() const
  {
    Options options = *this;
    options.fixed = true;
    return options;
  }

  /// These options, for a topic that never leaves this machine (see `local`).
  Options with_local() const
  {
    Options options = *this;
    options.local = true;
    return options;
  }

  /// These options, for a topic whose messages are checked.
  Options with_integrity() const
  {
    Options options = *this;
    options.integrity = true;
    return options;
  }

  /// These options, for an output whose messages are good for `valid_for` after they are
  /// published.
  Options with_valid_for(std::chrono::nanoseconds valid_for) const
  {
    Options options = *this;
    options.valid_for = valid_for;
    return options;
  }

  /// These options, for an input of a real-time cycle that reads only writers that help it.
  Options as_wait_free() const
  {
    Options options = *this;
    options.wait_free = true;
    return options;
  }
};


namespace detail
{

// Turns a failed call of the C interface into an exception.
inline void check(crom_status_t status)
{
  if (status != CROM_OK) {
    throw Error(static_cast<Status>(status), crom_last_error());
  }
}

// The same, for a call that gives the text of its failure in `error` (freed here).
inline void check(crom_status_t status, char * error)
{
  const std::string text = error != nullptr ? error : crom_last_error();
  crom_string_free(error);
  if (status != CROM_OK) {
    throw Error(static_cast<Status>(status), text);
  }
}

// What user code that failed tells the core: the status of a CROM error, else a failure.
inline crom_status_t failed_status(const std::exception_ptr & thrown) noexcept
{
  try {
    std::rethrow_exception(thrown);
  } catch (const Error & e) {
    const auto status = static_cast<crom_status_t>(e.status());
    return status == CROM_OK ? CROM_ERR_ARGUMENT : status;
  } catch (...) {
    return CROM_ERR_ARGUMENT;
  }
}

// How long something lasts, judged by the core, as in every language (D-166): a negative
// one is an error, never "none".
inline std::int64_t lasting(std::chrono::nanoseconds duration, const char * what)
{
  std::int64_t ns = 0;
  check(crom_duration_ns(static_cast<double>(duration.count()) * 1e-9, what, &ns));
  return duration.count();
}

inline crom_options_t to_c(const Options & options)
{
  crom_options_t c = options_default();
  c.history = options.history;
  c.capacity = options.capacity;
  c.max_readers = options.max_readers;
  c.depth = options.depth;
  c.reliable = options.reliable;
  c.transient_local = options.transient_local;
  c.local = options.local;
  c.wait_free_readers = options.wait_free_readers;
  c.fixed = options.fixed;
  c.integrity = options.integrity;
  c.valid_for_ns = static_cast<std::uint64_t>(lasting(options.valid_for, "options: valid_for"));
  c.wait_free = options.wait_free;
  return c;
}

// A wait as it is: what a negative one means, the core says.
inline std::int64_t to_ns(std::chrono::nanoseconds duration)
{
  return static_cast<std::int64_t>(duration.count());
}

// Encodes a message into a buffer that is kept from one message to the next.
template<typename T>
void encode_into(const T & message, std::vector<std::uint8_t> & buffer)
{
  buffer.resize(cdr::encode(message, nullptr, 0));
  cdr::encode(message, buffer.data(), buffer.size());
}

struct InDeleter
{
  void operator()(crom_in_t * handle) const noexcept {crom_in_destroy(handle);}
};

struct OutDeleter
{
  void operator()(crom_out_t * handle) const noexcept {crom_out_destroy(handle);}
};

struct ComponentDeleter
{
  void operator()(crom_component_t * handle) const noexcept {crom_component_destroy(handle);}
};

struct ParamDeleter
{
  void operator()(crom_param_t * handle) const noexcept {crom_param_destroy(handle);}
};

// What a parameter value needs to stay alive while it crosses to the library.
struct ParamScratch
{
  std::vector<std::uint8_t> flags;
  std::vector<const char *> texts;
};

inline crom_param_value_t param_value(std::uint8_t type)
{
  crom_param_value_t value{};
  value.type = type;
  return value;
}

template<typename Item>
crom_param_value_t param_array(std::uint8_t type, const std::vector<Item> & items)
{
  crom_param_value_t value = param_value(type);
  value.array = items.data();
  value.count = items.size();
  return value;
}

template<typename Item>
std::vector<Item> param_items(const crom_param_value_t & value)
{
  const Item * first = static_cast<const Item *>(value.array);
  return value.count == 0 ? std::vector<Item>() : std::vector<Item>(first, first + value.count);
}

// How each type a parameter can have crosses to the library and back.
template<typename T>
struct ParamCodec;

template<>
struct ParamCodec<bool>
{
  static crom_param_value_t to_c(const bool & v, ParamScratch &)
  {
    crom_param_value_t value = param_value(CROM_PARAM_BOOL);
    value.bool_value = v ? 1 : 0;
    return value;
  }
  static bool from_c(const crom_param_value_t & value) {return value.bool_value != 0;}
};

template<>
struct ParamCodec<std::int64_t>
{
  static crom_param_value_t to_c(const std::int64_t & v, ParamScratch &)
  {
    crom_param_value_t value = param_value(CROM_PARAM_INTEGER);
    value.integer_value = v;
    return value;
  }
  static std::int64_t from_c(const crom_param_value_t & value) {return value.integer_value;}
};

template<>
struct ParamCodec<double>
{
  static crom_param_value_t to_c(const double & v, ParamScratch &)
  {
    crom_param_value_t value = param_value(CROM_PARAM_DOUBLE);
    value.double_value = v;
    return value;
  }
  static double from_c(const crom_param_value_t & value) {return value.double_value;}
};

template<>
struct ParamCodec<std::string>
{
  static crom_param_value_t to_c(const std::string & v, ParamScratch &)
  {
    crom_param_value_t value = param_value(CROM_PARAM_STRING);
    value.string_value = v.c_str();
    return value;
  }
  static std::string from_c(const crom_param_value_t & value)
  {
    return value.string_value == nullptr ? std::string() : std::string(value.string_value);
  }
};

template<>
struct ParamCodec<std::vector<std::uint8_t>>
{
  static crom_param_value_t to_c(const std::vector<std::uint8_t> & v, ParamScratch &)
  {
    return param_array(CROM_PARAM_BYTE_ARRAY, v);
  }
  static std::vector<std::uint8_t> from_c(const crom_param_value_t & value)
  {
    return param_items<std::uint8_t>(value);
  }
};

template<>
struct ParamCodec<std::vector<bool>>
{
  static crom_param_value_t to_c(const std::vector<bool> & v, ParamScratch & scratch)
  {
    scratch.flags.assign(v.begin(), v.end());
    return param_array(CROM_PARAM_BOOL_ARRAY, scratch.flags);
  }
  static std::vector<bool> from_c(const crom_param_value_t & value)
  {
    const auto flags = param_items<std::uint8_t>(value);
    return std::vector<bool>(flags.begin(), flags.end());
  }
};

template<>
struct ParamCodec<std::vector<std::int64_t>>
{
  static crom_param_value_t to_c(const std::vector<std::int64_t> & v, ParamScratch &)
  {
    return param_array(CROM_PARAM_INTEGER_ARRAY, v);
  }
  static std::vector<std::int64_t> from_c(const crom_param_value_t & value)
  {
    return param_items<std::int64_t>(value);
  }
};

template<>
struct ParamCodec<std::vector<double>>
{
  static crom_param_value_t to_c(const std::vector<double> & v, ParamScratch &)
  {
    return param_array(CROM_PARAM_DOUBLE_ARRAY, v);
  }
  static std::vector<double> from_c(const crom_param_value_t & value)
  {
    return param_items<double>(value);
  }
};

template<>
struct ParamCodec<std::vector<std::string>>
{
  static crom_param_value_t to_c(const std::vector<std::string> & v, ParamScratch & scratch)
  {
    scratch.texts.clear();
    for (const auto & text : v) {
      scratch.texts.push_back(text.c_str());
    }
    return param_array(CROM_PARAM_STRING_ARRAY, scratch.texts);
  }
  static std::vector<std::string> from_c(const crom_param_value_t & value)
  {
    const auto texts = param_items<const char *>(value);
    return std::vector<std::string>(texts.begin(), texts.end());
  }
};

/// The value of a parameter whatever its type (D-146): its types, in the order of CROM_PARAM_*.
using AnyParam = std::variant<bool, std::int64_t, double, std::string, std::vector<std::uint8_t>,
    std::vector<bool>, std::vector<std::int64_t>, std::vector<double>, std::vector<std::string>>;

inline AnyParam param_any(const crom_param_value_t & value)
{
  switch (value.type) {
    case CROM_PARAM_BOOL: return ParamCodec<bool>::from_c(value);
    case CROM_PARAM_INTEGER: return ParamCodec<std::int64_t>::from_c(value);
    case CROM_PARAM_DOUBLE: return ParamCodec<double>::from_c(value);
    case CROM_PARAM_STRING: return ParamCodec<std::string>::from_c(value);
    case CROM_PARAM_BYTE_ARRAY: return ParamCodec<std::vector<std::uint8_t>>::from_c(value);
    case CROM_PARAM_BOOL_ARRAY: return ParamCodec<std::vector<bool>>::from_c(value);
    case CROM_PARAM_INTEGER_ARRAY: return ParamCodec<std::vector<std::int64_t>>::from_c(value);
    case CROM_PARAM_DOUBLE_ARRAY: return ParamCodec<std::vector<double>>::from_c(value);
    default: return ParamCodec<std::vector<std::string>>::from_c(value);
  }
}

struct ActionServerDeleter
{
  void operator()(crom_action_server_t * handle) const noexcept {crom_action_server_destroy(handle);}
};

struct GoalsServerDeleter
{
  void operator()(crom_goals_server_t * handle) const noexcept {crom_goals_server_destroy(handle);}
};

struct ActionClientDeleter
{
  void operator()(crom_action_client_t * handle) const noexcept {crom_action_client_destroy(handle);}
};

struct ServerDeleter
{
  void operator()(crom_server_t * handle) const noexcept {crom_server_destroy(handle);}
};

struct ClientDeleter
{
  void operator()(crom_client_t * handle) const noexcept {crom_client_destroy(handle);}
};

}  // namespace detail

namespace detail
{
// Whether M is the message of ROS 2 `name` (`builtin_interfaces/msg/Time`), of CROM or of
// ROS 2 with its conversion: what crom::Time and crom::Duration convert to and from (D-179).
template<typename M, typename = void>
struct IsTimeMsg;
template<typename M, typename = void>
struct IsDurationMsg;
}  // namespace detail

/// A span of time, with a sign (D-92): what is between two crom::Time, like
/// rclcpp::Duration. Its arithmetic saturates instead of overflowing; the rules are the
/// core's (crom_ns_*), the same in every language.
///
///     const crom::Duration timeout = 500ms;
///     if (cycle.now() - last_seen > timeout) {...}
class Duration
{
public:
  /// Zero duration, or a span converted from a chrono duration where supplied.
  constexpr Duration() = default;

  /// From any std::chrono duration (`500ms`, `std::chrono::seconds(2)`).
  template<typename Rep, typename Period>
  constexpr Duration(std::chrono::duration<Rep, Period> d)  // NOLINT(runtime/explicit): as chrono converts
  : ns_(std::chrono::duration_cast<std::chrono::nanoseconds>(d).count()) {}

  /// Creates a duration from a signed count of nanoseconds.
  static constexpr Duration from_nanoseconds(std::int64_t ns) {return Duration(ns, 0);}

  /// From seconds, rounded to the nanosecond and saturated; NaN is Status::Argument.
  static Duration from_seconds(double seconds)
  {
    std::int64_t ns = 0;
    detail::check(crom_ns_from_seconds(seconds, &ns));
    return from_nanoseconds(ns);
  }

  /// From a builtin_interfaces/msg/Duration (or anything with `sec` and `nanosec`).
  template<typename Msg>
  static Duration from_msg(const Msg & msg) {return from_nanoseconds(crom_ns_from_msg(msg.sec, msg.nanosec));}

  /// From a builtin_interfaces/msg/Duration, by assignment (D-179):
  /// `crom::Duration d = message.timeout;`.
  template<typename Msg, typename = std::enable_if_t<detail::IsDurationMsg<Msg>::value>>
  Duration(const Msg & msg)  // NOLINT(runtime/explicit): a message of time is a time
  : ns_(crom_ns_from_msg(msg.sec, msg.nanosec)) {}

  /// As a builtin_interfaces/msg/Duration, by assignment (D-179): `message.timeout = d;`.
  template<typename Msg, typename = std::enable_if_t<detail::IsDurationMsg<Msg>::value>>
  operator Msg() const {return to_msg<Msg>();}  // NOLINT(runtime/explicit)

  /// Returns the signed count of nanoseconds.
  constexpr std::int64_t nanoseconds() const {return ns_;}
  /// Returns the duration in seconds.
  constexpr double seconds() const {return static_cast<double>(ns_) / 1e9;}
  /// Returns signed milliseconds, including the fractional part.
  constexpr double milliseconds() const {return static_cast<double>(ns_) / 1e6;}
  /// Returns a signed std::chrono::nanoseconds value.
  constexpr std::chrono::nanoseconds to_chrono() const {return std::chrono::nanoseconds(ns_);}

  /// As a builtin_interfaces/msg/Duration (or anything with `sec` and `nanosec`): the
  /// nanoseconds within the second, never negative.
  template<typename Msg>
  Msg to_msg() const
  {
    Msg msg{};
    std::int32_t sec = 0;
    std::uint32_t nanosec = 0;
    detail::check(crom_ns_to_msg(ns_, &sec, &nanosec));
    msg.sec = sec;
    msg.nanosec = nanosec;
    return msg;
  }

  /// Adds the operands, saturating at the representable limits.
  Duration operator+(Duration other) const {return from_nanoseconds(crom_ns_add(ns_, other.ns_));}
  /// Subtracts, or negates the operand in the unary form, with saturation.
  Duration operator-(Duration other) const {return from_nanoseconds(crom_ns_sub(ns_, other.ns_));}
  /// Subtracts, or negates the operand in the unary form, with saturation.
  Duration operator-() const {return from_nanoseconds(crom_ns_sub(0, ns_));}
  /// Adds the duration in place with saturation.
  Duration & operator+=(Duration other) {return *this = *this + other;}
  /// Subtracts the duration in place with saturation.
  Duration & operator-=(Duration other) {return *this = *this - other;}

  /// Times `factor`, rounded to the nanosecond and saturated; NaN is Status::Argument.
  Duration operator*(double factor) const
  {
    std::int64_t ns = 0;
    detail::check(crom_ns_scale(ns_, factor, &ns));
    return from_nanoseconds(ns);
  }

  /// Whether the operands have the same nanosecond value.
  constexpr bool operator==(Duration other) const {return ns_ == other.ns_;}
  /// Whether the operands have different nanosecond values.
  constexpr bool operator!=(Duration other) const {return ns_ != other.ns_;}
  /// Whether the first value precedes the second.
  constexpr bool operator<(Duration other) const {return ns_ < other.ns_;}
  /// Whether the first value precedes or equals the second.
  constexpr bool operator<=(Duration other) const {return ns_ <= other.ns_;}
  /// Whether the first value follows the second.
  constexpr bool operator>(Duration other) const {return ns_ > other.ns_;}
  /// Whether the first value follows or equals the second.
  constexpr bool operator>=(Duration other) const {return ns_ >= other.ns_;}

private:
  constexpr Duration(std::int64_t ns, int) : ns_(ns) {}
  std::int64_t ns_{0};
};

/// An instant of the clock of the domain (D-92): nanoseconds since the Unix epoch, on the
/// clock of the system, of a simulator or of a recording. What Cycle::now() says.
///
///     const crom::Time now = cycle.now();
///     msg.header.stamp = now.to_msg<builtin_interfaces::msg::Time>();
class Time
{
public:
  /// Initializes an instant at the Unix epoch.
  constexpr Time() = default;

  /// Constructs an instant from nanoseconds since the Unix epoch.
  static constexpr Time from_nanoseconds(std::int64_t ns) {return Time(ns);}

  /// From a builtin_interfaces/msg/Time (or anything with `sec` and `nanosec`).
  template<typename Msg>
  static Time from_msg(const Msg & msg) {return Time(crom_ns_from_msg(msg.sec, msg.nanosec));}

  /// From a builtin_interfaces/msg/Time, by assignment (D-179):
  /// `crom::Time t = message.header.stamp;`.
  template<typename Msg, typename = std::enable_if_t<detail::IsTimeMsg<Msg>::value>>
  Time(const Msg & msg)  // NOLINT(runtime/explicit): a stamp is a time
  : ns_(crom_ns_from_msg(msg.sec, msg.nanosec)) {}

  /// As a builtin_interfaces/msg/Time, by assignment (D-179): `message.header.stamp = now();`.
  template<typename Msg, typename = std::enable_if_t<detail::IsTimeMsg<Msg>::value>>
  operator Msg() const {return to_msg<Msg>();}  // NOLINT(runtime/explicit)

  /// Nanoseconds since the Unix epoch.
  constexpr std::int64_t nanoseconds() const {return ns_;}
  /// Seconds since the Unix epoch.
  constexpr double seconds() const {return static_cast<double>(ns_) / 1e9;}

  /// As a builtin_interfaces/msg/Time (or anything with `sec` and `nanosec`).
  template<typename Msg>
  Msg to_msg() const {return Duration::from_nanoseconds(ns_).to_msg<Msg>();}

  /// Adds the operands, saturating at the representable limits.
  Time operator+(Duration d) const {return Time(crom_ns_add(ns_, d.nanoseconds()));}
  /// Subtracts, or negates the operand in the unary form, with saturation.
  Time operator-(Duration d) const {return Time(crom_ns_sub(ns_, d.nanoseconds()));}
  /// Subtracts, or negates the operand in the unary form, with saturation.
  Duration operator-(Time earlier) const {return Duration::from_nanoseconds(crom_ns_sub(ns_, earlier.ns_));}
  /// Adds the duration in place with saturation.
  Time & operator+=(Duration d) {return *this = *this + d;}
  /// Subtracts the duration in place with saturation.
  Time & operator-=(Duration d) {return *this = *this - d;}

  /// Whether the operands have the same nanosecond value.
  constexpr bool operator==(Time other) const {return ns_ == other.ns_;}
  /// Whether the operands have different nanosecond values.
  constexpr bool operator!=(Time other) const {return ns_ != other.ns_;}
  /// Whether the first value precedes the second.
  constexpr bool operator<(Time other) const {return ns_ < other.ns_;}
  /// Whether the first value precedes or equals the second.
  constexpr bool operator<=(Time other) const {return ns_ <= other.ns_;}
  /// Whether the first value follows the second.
  constexpr bool operator>(Time other) const {return ns_ > other.ns_;}
  /// Whether the first value follows or equals the second.
  constexpr bool operator>=(Time other) const {return ns_ >= other.ns_;}

private:
  constexpr explicit Time(std::int64_t ns) : ns_(ns) {}
  std::int64_t ns_{0};
};

/// Where a value comes from.
struct SampleInfo
{
  /// Sequence number given by its writer, starting at 1. Each writer counts on its own.
  std::uint64_t seq{0};
  /// Source timestamp, on the clock of the domain.
  Time stamp;
  /// Which writer of the topic it comes from, among those this input has seen.
  std::uint64_t writer{0};
  /// How many messages of the same writer were lost just before this one: overwritten in its
  /// history before this input read them (D-171). Only a drain says it.
  std::uint64_t lost{0};
};

namespace detail
{
// The SampleInfo of a crom_sample_info_t.
inline SampleInfo sample_info(const crom_sample_info_t & c)
{
  return SampleInfo{c.seq, Time::from_nanoseconds(c.stamp_ns), c.writer, c.lost};
}
}  // namespace detail


namespace detail
{

// What a port of type T carries (A-22, D-128): T itself, or for a message of ROS 2 (rosidl)
// the message of CROM with its name, converted at the border (crom/ros/... included).
template<typename T, typename = void>
struct Wire
{
  using type = T;
  static constexpr bool ros = false;
};

template<typename T>
struct Wire<T, std::enable_if_t<ros_detail::is_ros_message<T>::value>>
{
  using type = typename ros_detail::CromOf<T>::type;
  static constexpr bool ros = true;
};

// Whether two texts are the same, at compile time.
constexpr bool same_text(const char * a, const char * b)
{
  return *a == *b && (*a == '\0' || same_text(a + 1, b + 1));
}

template<typename M, typename>
struct IsTimeMsg : std::false_type {};
template<typename M>
struct IsTimeMsg<M, std::void_t<decltype(Wire<M>::type::TYPE)>>
  : std::bool_constant<same_text(Wire<M>::type::TYPE, "builtin_interfaces/msg/Time")> {};
template<typename M, typename>
struct IsDurationMsg : std::false_type {};
template<typename M>
struct IsDurationMsg<M, std::void_t<decltype(Wire<M>::type::TYPE)>>
  : std::bool_constant<same_text(Wire<M>::type::TYPE, "builtin_interfaces/msg/Duration")> {};

// Whether a port can carry T: a message of CROM, or of ROS 2 with its conversion.
template<typename T, typename = void>
struct Carried : std::false_type {};
template<typename T>
struct Carried<T, std::void_t<decltype(Wire<T>::type::TYPE)>> : std::true_type {};

}  // namespace detail

class Inputs;

namespace detail
{
// Where a port object is now (D-179): a schedule, an activity or a chain names a port by
// it, and finds its handle when the run starts, whatever was connected or moved meanwhile.
template<typename D>
class Anchored
{
public:
  Anchored() = default;
  // Moved, the port is found where it went.
  Anchored(Anchored && other) noexcept
  : at_(std::move(other.at_))
  {
    if (at_) {*at_ = static_cast<D *>(this);}
  }
  // Given another port, it is still this object that is named.
  Anchored & operator=(Anchored &&) noexcept {return *this;}
  Anchored(const Anchored &) = delete;
  Anchored & operator=(const Anchored &) = delete;
  // Gone: a run that names it says so instead of using it.
  ~Anchored()
  {
    if (at_) {*at_ = nullptr;}
  }

private:
  friend class crom::Inputs;
  std::shared_ptr<D *> anchor() const
  {
    if (!at_) {
      at_ = std::make_shared<D *>(const_cast<D *>(static_cast<const D *>(this)));
    }
    return at_;
  }
  mutable std::shared_ptr<D *> at_;
};

// A port a schedule, an activity or a chain names, resolved when the run starts (D-179).
struct PortRef
{
  // Its port now: nothing if the object is gone, a null handle if it is not connected.
  std::function<std::optional<crom_port_t>()> resolve;
  // Read by the cycles (an input), besides being owned.
  bool input{false};
  // The object named, to tell one port named twice.
  const void * identity{nullptr};
  // What it is, for an error: "an input of std_msgs/msg/Int32".
  std::string what;
  // How it is connected, for an error: "connect_in()".
  std::string how;
};
}  // namespace detail

/// A topic open for reading.
template<typename T>
class In : public detail::Anchored<In<T>>
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  In() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(In<T>)

  /// Takes ownership from the other object.
  In(In &&) noexcept = default;
  /// Transfers ownership from the other object.
  In & operator=(In &&) noexcept = default;

  /// Fully qualified topic name.
  std::string topic() const {return crom_in_topic(live_());}

  /// The latest value, or null if nothing was ever written.
  ///
  /// The pointer is valid until the next call on this input. The value stays available
  /// after its writer is gone. With several writers it is the value published last,
  /// whoever wrote it; see drain() to get one from each. A message that cannot be decoded
  /// throws, and the input keeps the value it had (D-166): the core keeps what the input
  /// holds, this keeps only its decoded copy.
  const T * get()
  {
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    crom_sample_info_t info = CROM_SAMPLE_INFO_INIT;
    bool available = false;
    detail::check(crom_in_take(live_(), &data, &size, &info, &available));
    if (available) {
      decode_or_refuse(data, size);
    }
    const Key key = held().second;
    if (available) {
      std::swap(value_, spare_);
      key_ = key;
    } else if (!key_ || *key_ != key) {
      // Nothing, or a value this did not decode (another binding): none.
      value_.reset();
      key_.reset();
    }
    return value_ && usable() ? &*value_ : nullptr;
  }

  /// The latest value read in place, or nothing if nothing was ever written (D-128).
  ///
  /// Nothing is copied: strings and byte buffers of the view (`T::View`) borrow from the
  /// shared memory of the topic, which stays untouched until the next call on this input;
  /// for images and point clouds this avoids copying the data. Inside a step it is the
  /// value the topic held when the cycle began. It is a reading, as get() is: updated()
  /// tells afterwards whether a newer value came. Read an input with get() or with view().
  /// A message whose view cannot be read throws, and is refused (D-166).
  template<typename U = typename detail::Wire<T>::type>
  std::optional<typename U::View> view()
  {
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    crom_sample_info_t info = CROM_SAMPLE_INFO_INIT;
    bool available = false;
    detail::check(crom_in_latest(live_(), &data, &size, &info, &available));
    if (!available) {
      return std::nullopt;
    }
    typename U::View view;
    try {
      cdr::Reader reader(data, size);
      view.decode(reader);
    } catch (...) {
      refuse();
      throw;
    }
    if (!usable()) {
      return std::nullopt;
    }
    return view;
  }

  /// Like get(), but only if the value is at most `max_age` old (see age()).
  const T * get_fresh(std::chrono::nanoseconds max_age)
  {
    const std::int64_t limit = detail::lasting(max_age, "max_age");
    const T * value = get();
    bool fresh = false;
    detail::check(crom_in_fresh(live_(), limit, &fresh));
    return fresh ? value : nullptr;
  }

  /// How old the value the input holds is, by its source timestamp and the clock of the
  /// domain (a simulator's or a recording's when they drive it). Nothing before any value,
  /// for one stamped ahead of the clock (its time is invalid) and for one of before the
  /// clock started again.
  std::optional<std::chrono::nanoseconds> age() const
  {
    std::int64_t ns = 0;
    bool available = false;
    detail::check(crom_in_age(live_(), &ns, &available));
    if (!available) {
      return std::nullopt;
    }
    return std::chrono::nanoseconds(ns);
  }

  /// Whether a value newer than the one last returned by get() is available.
  bool updated()
  {
    bool updated = false;
    detail::check(crom_in_updated(live_(), &updated));
    return updated;
  }

  /// Blocks until updated() would be true, for at most `timeout`. Returns false on timeout.
  /// Not for a thread that must not block.
  bool wait(std::chrono::nanoseconds timeout)
  {
    bool updated = false;
    detail::check(crom_in_wait(live_(), detail::to_ns(timeout), &updated));
    return updated;
  }

  /// Calls `receive(const T &, const SampleInfo &)` with the new value of every writer of
  /// the topic (those of one writer in the order it wrote them, writers merged by when they
  /// wrote), and returns how many there were. Afterwards get() returns the last one. Each is
  /// accepted before `receive` sees it; one that cannot be decoded is refused and the input
  /// keeps the one before (D-166). The others are still delivered, and the first exception
  /// is thrown at the end.
  template<typename F>
  std::size_t drain(F && receive)
  {
    struct Context
    {
      In * self;
      typename std::remove_reference<F>::type * receive;
      std::exception_ptr failure;
      bool any;
    };
    Context context{this, &receive, nullptr, false};
    const crom_decode_fn callback =
      [](const std::uint8_t * data, std::size_t size, const crom_sample_info_t * info, void * user)
      -> crom_status_t {
        Context * c = static_cast<Context *>(user);
        // Nothing may be thrown through the C interface.
        try {
          c->self->decode_into_spare(data, size);
        } catch (...) {
          if (!c->failure) {
            c->failure = std::current_exception();
          }
          return CROM_ERR_MESSAGE;
        }
        std::swap(c->self->value_, c->self->spare_);
        c->any = true;
        // Accepted by what decoding says: what `receive` does does not change it.
        try {
          const SampleInfo sample = detail::sample_info(*info);
          (*c->receive)(static_cast<const T &>(*c->self->value_), sample);
        } catch (...) {
          if (!c->failure) {
            c->failure = std::current_exception();
          }
        }
        return CROM_OK;
      };
    std::size_t count = 0;
    detail::check(crom_in_drain_each(live_(), callback, &context, &count));
    if (context.any) {
      key_ = held().second;
    }
    if (context.failure) {
      std::rethrow_exception(context.failure);
    }
    return count;
  }

  /// Sequence, timestamp and writer of the value the input holds (what the core accepted).
  std::optional<SampleInfo> info() const {return held().first;}

  /// Whether the topic currently has a live writer, and how many, as of the last read.
  bool has_writer() const {return crom_in_has_writer(live_());}
  /// Number of live writers on the topic.
  std::size_t writers() const {return crom_in_writers(live_());}
  /// How many messages of its topic it refused: a check that did not match, a damaged
  /// header, or bytes that could not be decoded (D-166). They were as if they had not come.
  std::uint64_t refused() const {return crom_in_refused(live_());}
  /// How many values it accepted stamped ahead of the clock of the domain (D-166): kept,
  /// never fresh, and holding a cycle whose input asks for freshness.
  std::uint64_t invalid_times() const {return crom_in_invalid_times(live_());}
  /// How many messages of its topic were lost: overwritten in their writer's history before
  /// a drain read them (D-171). A drain says them too, in `SampleInfo::lost` of the next
  /// message of the same writer.
  std::uint64_t lost() const {return crom_in_lost(live_());}
  /// How many of its reads in a real-time cycle found nothing because a writer that gives it
  /// no help (an elastic one) overtook every try (D-177): the input kept what it held, and the
  /// cycle judged freshness as for a sample that did not come.
  std::uint64_t busy() const {return crom_in_busy(live_());}

  /// Points this input at another topic of the same type, while running. The value read
  /// from the old topic is forgotten. On failure nothing changes.
  void remap(const std::string & topic)
  {
    detail::check(crom_in_remap(live_(), topic.c_str(), CROM_REMAP_AT_ONCE, nullptr));
  }

  /// Like remap(), but switches only once the new topic has data, so that the input is never
  /// left without a value. Returns false, changing nothing, if none arrives within `timeout`.
  bool remap_when_ready(const std::string & topic, std::chrono::nanoseconds timeout)
  {
    bool switched = false;
    detail::check(crom_in_remap(live_(), topic.c_str(), detail::to_ns(timeout), &switched));
    return switched;
  }

  /// The freshness contract of this input for Component::run(): a cycle only runs its
  /// step if the input has a value at most `max_age` old by its source timestamp.
  /// No value (the default) asks for nothing.
  void set_max_age(std::optional<std::chrono::nanoseconds> max_age)
  {
    detail::check(crom_in_set_max_age(live_(), max_age ? detail::lasting(*max_age, "max_age") : -1));
  }

  /// The freshness contract, as the core keeps it (D-166).
  std::optional<std::chrono::nanoseconds> max_age() const
  {
    const std::int64_t ns = crom_in_max_age(live_());
    return ns < 0 ? std::nullopt : std::optional<std::chrono::nanoseconds>(std::chrono::nanoseconds(ns));
  }

private:
  friend class Component;
  friend class Inputs;
  explicit In(crom_in_t * handle)
  : handle_(handle) {}

  std::unique_ptr<crom_in_t, detail::InDeleter> handle_;
  // Which sample of which binding the decoded copy is: (generation, writer, sequence).
  using Key = std::array<std::uint64_t, 3>;

  // Decodes into the spare value: in steady state strings and sequences reuse what they
  // hold. A message that cannot be decoded throws and leaves the value as it was.
  void decode_into_spare(const std::uint8_t * data, std::size_t size)
  {
    if (!spare_) {
      spare_.emplace();
    }
    if constexpr (detail::Wire<T>::ros) {
      // A message of ROS 2: read as the one of CROM, then converted, field by field.
      typename detail::Wire<T>::type read;
      cdr::decode(data, size, read);
      *spare_ = crom::to_ros(read);
    } else {
      cdr::decode(data, size, *spare_);
    }
  }

  // The same, and what cannot be decoded is refused through the core (D-166), then thrown.
  void decode_or_refuse(const std::uint8_t * data, std::size_t size)
  {
    try {
      decode_into_spare(data, size);
    } catch (...) {
      refuse();
      throw;
    }
  }

  void refuse()
  {
    crom_sample_info_t info = CROM_SAMPLE_INFO_INIT;
    bool available = false;
    detail::check(crom_in_settle(live_(), true, &info, &available));
  }

  // What the core holds: its information, if any, and which sample of which binding it is.
  std::pair<std::optional<SampleInfo>, Key> held() const
  {
    crom_sample_info_t info = CROM_SAMPLE_INFO_INIT;
    bool available = false;
    detail::check(crom_in_settle(live_(), false, &info, &available));
    if (!available) {
      return {std::nullopt, Key{info.generation, 0, 0}};
    }
    return {detail::sample_info(info),
      Key{info.generation, info.writer, info.seq}};
  }

  // Whether the core says the value may be used: not past what its writer said.
  bool usable() const
  {
    bool expired = false;
    detail::check(crom_in_expired(live_(), &expired));
    return !expired;
  }

  std::optional<T> value_;
  std::optional<T> spare_;
  std::optional<Key> key_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_in_t * live_() const
  {
    if (!handle_) {
      throw Error(
              Status::Argument, std::string("an input of ") + detail::Wire<T>::type::TYPE +
              " that is not connected: connect it with connect_in() before the run and before using it");
    }
    return handle_.get();
  }

};

/// A topic open for writing.
template<typename T>
class Out : public detail::Anchored<Out<T>>
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  Out() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(Out<T>)

  /// Takes ownership from the other object.
  Out(Out &&) noexcept = default;
  /// Transfers ownership from the other object.
  Out & operator=(Out &&) noexcept = default;

  /// Fully qualified topic name.
  std::string topic() const {return crom_out_topic(live_());}

  /// Largest encoded message this topic accepts.
  std::size_t capacity() const {return crom_out_capacity(live_());}

  /// How many inputs read this output right now: those of this machine, and one for the
  /// gateway while somebody outside (a ROS 2 node, another machine) asks for the topic.
  /// For work that is only worth doing when somebody looks. It costs no system call.
  std::size_t readers() const {return crom_out_readers(live_());}

  /// Publishes a value and returns its sequence number. The message is encoded straight
  /// into shared memory. If it does not fit, or cannot be encoded, nothing is published.
  std::uint64_t set(const T & value)
  {
    struct Context
    {
      const T * value;
      std::exception_ptr failure;
      // Kept across the calls of an output that grows: converted once.
      std::optional<typename detail::Wire<T>::type> converted;
    };
    Context context{&value, nullptr, std::nullopt};
    const crom_fill_fn fill = [](std::uint8_t * buffer, std::size_t capacity, void * user) -> std::int64_t {
        Context * c = static_cast<Context *>(user);
        // Nothing may be thrown through the C interface.
        try {
          std::size_t size = 0;
          if constexpr (detail::Wire<T>::ros) {
            // A message of ROS 2: converted to the one of CROM once, then encoded.
            if (!c->converted) {
              c->converted.emplace(crom::from_ros(*c->value));
            }
            size = cdr::encode(*c->converted, buffer, capacity);
          } else {
            size = cdr::encode(*c->value, buffer, capacity);
          }
          return size > static_cast<std::size_t>(INT64_MAX) ? INT64_MAX : static_cast<std::int64_t>(size);
        } catch (...) {
          c->failure = std::current_exception();
          return -1;
        }
      };
    std::uint64_t seq = 0;
    const crom_status_t status = crom_out_set_with(live_(), fill, &context, &seq);
    if (context.failure) {
      std::rethrow_exception(context.failure);
    }
    detail::check(status);
    return seq;
  }

  /// Moves this output to another topic name, while running. On failure nothing changes.
  void remap(const std::string & topic)
  {
    detail::check(crom_out_remap(live_(), topic.c_str()));
  }

private:
  friend class Inputs;
  friend class Component;
  explicit Out(crom_out_t * handle)
  : handle_(handle) {}

  std::unique_ptr<crom_out_t, detail::OutDeleter> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_out_t * live_() const
  {
    if (!handle_) {
      throw Error(
              Status::Argument, std::string("an output of ") + detail::Wire<T>::type::TYPE +
              " that is not connected: connect it with connect_out() before the run and before using it");
    }
    return handle_.get();
  }

};

/// A topic open for reading whose type is known only by its name (`"nav_msgs/msg/Odometry"`):
/// its messages are handed out as they travel, CDR bytes with their 4-byte header. For
/// programs that move messages without looking inside: bridges, recorders, relays.
class GenericIn : public detail::Anchored<GenericIn>
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  GenericIn() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(GenericIn)

  /// Takes ownership from the other object.
  GenericIn(GenericIn &&) noexcept = default;
  /// Transfers ownership from the other object.
  GenericIn & operator=(GenericIn &&) noexcept = default;

  /// Fully qualified topic name.
  std::string topic() const {return crom_in_topic(live_());}

  /// The type, as it was given.
  const std::string & type() const {return type_;}

  /// Calls `receive(data, size, info)` with the new message of every writer of the topic,
  /// oldest first, and returns how many there were. `data` is valid during the call only.
  /// What `receive` throws stops the drain and leaves it.
  template<typename F>
  std::size_t drain(F && receive)
  {
    struct Context
    {
      std::remove_reference_t<F> * receive;
      std::exception_ptr failure;
    };
    Context context{&receive, nullptr};
    const crom_sample_fn callback =
      [](const std::uint8_t * data, std::size_t size, const crom_sample_info_t * info, void * user) {
        Context * c = static_cast<Context *>(user);
        // Nothing may be thrown through the C interface.
        if (c->failure) {
          return;
        }
        try {
          (*c->receive)(data, size, detail::sample_info(*info));
        } catch (...) {
          c->failure = std::current_exception();
        }
      };
    std::size_t count = 0;
    detail::check(crom_in_drain(live_(), callback, &context, &count));
    if (context.failure) {
      std::rethrow_exception(context.failure);
    }
    return count;
  }

  /// Sleeps until a writer publishes something not drained yet, for at most `timeout`;
  /// returns whether there is. No cycle needed: what a bridge or a recorder waits on.
  bool wait(std::chrono::nanoseconds timeout)
  {
    bool updated = false;
    detail::check(crom_in_wait(live_(), timeout.count(), &updated));
    return updated;
  }

  /// Whether the topic currently has a live writer, and how many, as of the last read.
  bool has_writer() const {return crom_in_has_writer(live_());}
  /// Number of live writers on the topic.
  std::size_t writers() const {return crom_in_writers(live_());}
  /// How many messages of its topic it refused: a check that did not match, a damaged
  /// header, or bytes that could not be decoded (D-166). They were as if they had not come.
  std::uint64_t refused() const {return crom_in_refused(live_());}
  /// How many values it accepted stamped ahead of the clock of the domain (D-166): kept,
  /// never fresh, and holding a cycle whose input asks for freshness.
  std::uint64_t invalid_times() const {return crom_in_invalid_times(live_());}
  /// How many messages of its topic were lost: overwritten in their writer's history before
  /// a drain read them (D-171). A drain says them too, in `SampleInfo::lost` of the next
  /// message of the same writer.
  std::uint64_t lost() const {return crom_in_lost(live_());}
  /// How many of its reads in a real-time cycle found nothing because a writer that gives it
  /// no help (an elastic one) overtook every try (D-177): the input kept what it held, and the
  /// cycle judged freshness as for a sample that did not come.
  std::uint64_t busy() const {return crom_in_busy(live_());}

private:
  friend class Inputs;
  friend class Component;
  GenericIn(crom_in_t * handle, std::string type)
  : handle_(handle), type_(std::move(type)) {}

  std::unique_ptr<crom_in_t, detail::InDeleter> handle_;
  std::string type_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_in_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "an input that is not connected: connect it with connect_in_generic() before the run and before using it");
    }
    return handle_.get();
  }

};

/// A topic open for writing whose type is known only by its name: it publishes CDR bytes as
/// they are, with their 4-byte header (what rclcpp::SerializedMessage holds).
class GenericOut : public detail::Anchored<GenericOut>
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  GenericOut() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(GenericOut)

  /// Takes ownership from the other object.
  GenericOut(GenericOut &&) noexcept = default;
  /// Transfers ownership from the other object.
  GenericOut & operator=(GenericOut &&) noexcept = default;

  /// Fully qualified topic name.
  std::string topic() const {return crom_out_topic(live_());}

  /// The type, as it was given.
  const std::string & type() const {return type_;}

  /// How many inputs read this output right now (see Out::readers()).
  std::size_t readers() const {return crom_out_readers(live_());}

  /// Publishes a copy of `size` bytes and returns its sequence number. They must be a CDR
  /// message of the type, header included: a message shorter than the header, or whose
  /// header is not little-endian CDR, is refused by the core (Status::Argument) and nothing
  /// is published.
  std::uint64_t set(const std::uint8_t * data, std::size_t size)
  {
    std::uint64_t seq = 0;
    detail::check(crom_out_set(live_(), data, size, &seq));
    return seq;
  }

  /// Publishes a copy of what a publisher outside CROM (`gid`, 16 bytes) sent at `sent_ns`
  /// by the clock of its machine: when that clock is off, the stamps of its headers are
  /// moved to the clock of the domain, as the gateway of cromd does (D-197). Returns what
  /// was learnt of the clocks outside, a line each, to be said (empty most times).
  std::string set_from_outside(
    const std::uint8_t * data, std::size_t size, const std::uint8_t * gid, std::int64_t sent_ns)
  {
    char * said = nullptr;
    detail::check(crom_out_set_outside(live_(), data, size, gid, sent_ns, nullptr, &said));
    std::string out = said ? said : "";
    crom_string_free(said);
    return out;
  }

private:
  friend class Inputs;
  friend class Component;
  GenericOut(crom_out_t * handle, std::string type)
  : handle_(handle), type_(std::move(type)) {}

  std::unique_ptr<crom_out_t, detail::OutDeleter> handle_;
  std::string type_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_out_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "an output that is not connected: connect it with connect_out_generic() before the run and before using it");
    }
    return handle_.get();
  }

};

/// The value of a parameter whatever its type: bool, std::int64_t, double, std::string or a
/// std::vector of one of them (or of std::uint8_t, for bytes). See Component::param_values().
using ParamValue = detail::AnyParam;

/// What a parameter admits, said when it is declared.
struct ParamOptions
{
  /// What the parameter is for, for whoever looks at it from outside.
  std::string description;
  /// The parameter keeps the value it starts with: nobody changes it afterwards.
  bool read_only = false;
  /// The smallest and the largest value a number admits, both included.
  std::optional<std::pair<double, double>> range;
  /// No value of its own: one must be given from outside (`-p` or a parameter file), or
  /// the component is not made, as a parameter declared without a default in rclcpp. The
  /// default only says its type.
  bool required = false;
};

/// A parameter of a component: a value with a name, a type and limits, that can be read
/// and changed from outside while the component runs (`ros2 param`).
///
/// `T` is bool, std::int64_t, double, std::string or a std::vector of one of them (or
/// of std::uint8_t, for bytes). There is no callback: the component reads the parameter
/// when it wants to, and a change asked from outside is applied between cycles.
///
///   auto max_speed = component.param("max_speed", 1.0, {"How fast, in m/s", false, {{0.0, 2.0}}});
///   // In the step:
///   const double limit = max_speed.get();
template<typename T>
class Param
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  Param() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(Param<T>)

  /// Takes ownership from the other object.
  Param(Param &&) noexcept = default;
  /// Transfers ownership from the other object.
  Param & operator=(Param &&) noexcept = default;

  /// The value of the parameter. The reference is valid until the next call on it.
  const T & get()
  {
    crom_param_value_t value{};
    detail::check(crom_param_get(live_(), &value));
    value_ = detail::ParamCodec<T>::from_c(value);
    return value_;
  }

  /// Whether the parameter was changed since the last get().
  bool updated()
  {
    bool updated = false;
    detail::check(crom_param_updated(live_(), &updated));
    return updated;
  }

  /// Changes the parameter from inside the component. The value is checked like one
  /// that comes from outside: one that breaks what was declared is refused.
  void set(const T & value)
  {
    detail::ParamScratch scratch;
    const crom_param_value_t c = detail::ParamCodec<T>::to_c(value, scratch);
    detail::check(crom_param_set(live_(), &c));
  }

private:
  friend class Component;
  explicit Param(crom_param_t * handle)
  : handle_(handle) {}

  std::unique_ptr<crom_param_t, detail::ParamDeleter> handle_;
  T value_{};
  // Its handle, or what to do when it is not connected (D-160).
  crom_param_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a parameter that is not declared: declare it with param() before using it");
    }
    return handle_.get();
  }

};

/// A request a server took and has not answered yet: it goes back with the answer.
struct Ticket
{
  /// Identifier of the client that sent the request.
  std::uint64_t client = 0;
  /// Sequence number of the request from that client.
  std::uint64_t seq = 0;
};

/// The server of a service. `S` is a generated service type, such as
/// `example_interfaces::srv::AddTwoInts`, with its `Request` and its `Response`.
///
/// There is no callback: the step of the component looks at the requests that arrived
/// and answers them.
///
///   auto add = component.serve<example_interfaces::srv::AddTwoInts>("/add_two_ints");
///   // In the step:
///   add.serve([](const auto & request) {
///     example_interfaces::srv::AddTwoInts::Response response;
///     response.sum = request.a + request.b;
///     return response;
///   });
template<typename S>
class Server : public detail::Anchored<Server<S>>
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  Server() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(Server<S>)

  /// Request message type of this endpoint.
  using Request = typename S::Request;
  /// Response message type of this endpoint.
  using Response = typename S::Response;

  /// Takes ownership from the other object.
  Server(Server &&) noexcept = default;
  /// Transfers ownership from the other object.
  Server & operator=(Server &&) noexcept = default;

  /// How many requests it lost: overwritten in their clients' histories before it took them
  /// (D-171). Each client is told which: its `take` throws `Status::Lost`.
  std::uint64_t lost() const {return crom_server_lost(live_());}

  /// The next request that was not taken yet, oldest first, with the ticket its answer
  /// has to carry. Nothing when there is none. A request that cannot be decoded is
  /// taken, and reported with an exception.
  std::optional<std::pair<Request, Ticket>> take()
  {
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    crom_ticket_t ticket{};
    bool available = false;
    detail::check(crom_server_take(live_(), &data, &size, &ticket, &available));
    if (!available) {
      return std::nullopt;
    }
    Request request;
    cdr::decode(data, size, request);
    return std::make_pair(std::move(request), Ticket{ticket.client, ticket.seq});
  }

  /// Answers the request `ticket` came with.
  void reply(const Ticket & ticket, const Response & response)
  {
    detail::encode_into(response, buffer_);
    const crom_ticket_t c{ticket.client, ticket.seq};
    detail::check(crom_server_reply(live_(), &c, buffer_.data(), buffer_.size()));
  }

  /// Sleeps until a request is there, for at most `timeout`; false on timeout. With it a
  /// server serves without a rate of its own:
  /// `while (crom::ok()) { if (add.wait(1s)) { add.serve(answer); } }`.
  bool wait(std::chrono::nanoseconds timeout)
  {
    bool pending = false;
    detail::check(crom_server_wait(live_(), detail::to_ns(timeout), &pending));
    return pending;
  }

  /// Answers every request that arrived with `answer(const Request &) -> Response`, and
  /// returns how many were answered. A request that cannot be decoded, or for which
  /// `answer` throws, gets no answer: the others are still answered and the first
  /// exception is thrown at the end. An error of the library is thrown at once.
  template<typename F>
  std::size_t serve(F && answer)
  {
    // The core goes through the requests (crom_server_serve); this decodes and encodes.
    struct Call
    {
      std::remove_reference_t<F> & answer;
      std::vector<std::uint8_t> & buffer;
      std::exception_ptr thrown;
    };
    Call call{answer, buffer_, nullptr};
    const crom_answer_fn each = [](void * user, const std::uint8_t * data, std::size_t size,
      crom_reply_t * reply) noexcept -> crom_status_t {
        auto & call = *static_cast<Call *>(user);
        Request request;
        try {
          cdr::decode(data, size, request);
        } catch (...) {
          if (!call.thrown) {
            call.thrown = std::current_exception();
          }
          return CROM_ERR_MESSAGE;
        }
        try {
          detail::encode_into(call.answer(static_cast<const Request &>(request)), call.buffer);
        } catch (...) {
          const auto thrown = std::current_exception();
          if (!call.thrown) {
            call.thrown = thrown;
          }
          return detail::failed_status(thrown);
        }
        return crom_reply_set(reply, call.buffer.data(), call.buffer.size());
      };
    std::size_t served = 0;
    char * error = nullptr;
    const auto code = crom_server_serve(live_(), each, &call, &served, &error);
    if (call.thrown) {
      crom_string_free(error);
      std::rethrow_exception(call.thrown);
    }
    detail::check(code, error);
    return served;
  }

private:
  friend class Component;
  explicit Server(crom_server_t * handle)
  : handle_(handle) {}

  std::unique_ptr<crom_server_t, detail::ServerDeleter> handle_;

public:
  /// As a port of an activity: one whose schedule says on_request() wakes when it is asked
  /// (D-161).
  crom_port_t port_() const {return crom_port_t{CROM_PORT_SERVER, handle_.get()};}
  // What it is and how it is had, for an error of a run that names it (D-179).
  static constexpr const char * what_ = "a server";
  static constexpr const char * how_ = "serve()";

  std::vector<std::uint8_t> buffer_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_server_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a server that is not made: make it with serve() before using it");
    }
    return handle_.get();
  }

};

/// How long an ask of an action waits when no time is given, in every language (60 s).
inline std::chrono::nanoseconds action_timeout()
{
  return std::chrono::nanoseconds(crom_action_timeout());
}

/// How long a call to a service waits when no time is given, in every language (5 s).
inline std::chrono::nanoseconds service_timeout()
{
  return std::chrono::nanoseconds(crom_service_timeout());
}

/// A client of a service. `S` is a generated service type.
///
///   auto add = component.client<example_interfaces::srv::AddTwoInts>("/add_two_ints");
///   example_interfaces::srv::AddTwoInts::Request request;
///   const std::uint64_t number = add.call(request);
///   // Later, in a step:
///   if (auto answer = add.take()) { /* answer->first == number, answer->second.sum */ }
template<typename S>
class Client
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  Client() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(Client<S>)

  /// Request message type of this endpoint.
  using Request = typename S::Request;
  /// Response message type of this endpoint.
  using Response = typename S::Response;

  /// Takes ownership from the other object.
  Client(Client &&) noexcept = default;
  /// Transfers ownership from the other object.
  Client & operator=(Client &&) noexcept = default;

  /// How many of its calls it was told were lost (D-171): answers overwritten before it took
  /// them, and requests its server lost. Each loss also throws `Status::Lost` once from `take`.
  std::uint64_t lost() const {return crom_client_lost(live_());}

  /// Whether a server of the service is there. A request sent while there is none is
  /// not answered.
  bool server_ready()
  {
    bool ready = false;
    detail::check(crom_client_ready(live_(), &ready));
    return ready;
  }

  /// Sends a request and returns its number, which its answer will carry. It does not wait.
  std::uint64_t call(const Request & request)
  {
    detail::encode_into(request, buffer_);
    std::uint64_t seq = 0;
    detail::check(crom_client_call(live_(), buffer_.data(), buffer_.size(), &seq));
    return seq;
  }

  /// The next answer that arrived, with the number of the request it answers. Nothing
  /// when there is none yet. Throws `Status::Lost` once for each loss: answers
  /// overwritten before they were taken, requests its server lost, or answers lost on the
  /// link between machines; its message says which (D-171). An answer that came after a loss
  /// may be given before it is told.
  std::optional<std::pair<std::uint64_t, Response>> take()
  {
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    std::uint64_t seq = 0;
    bool available = false;
    detail::check(crom_client_take(live_(), &data, &size, &seq, &available));
    if (!available) {
      return std::nullopt;
    }
    Response response;
    cdr::decode(data, size, response);
    return std::make_pair(seq, std::move(response));
  }

  /// Blocks until an answer may have arrived, for at most `timeout`. Not for a step that
  /// must not block.
  bool wait(std::chrono::nanoseconds timeout)
  {
    bool arrived = false;
    detail::check(crom_client_wait(live_(), detail::to_ns(timeout), &arrived));
    return arrived;
  }

  /// The answer to the last request sent with call(), once, when it has arrived; nothing
  /// until then, and afterwards. For a step, which must not wait:
  ///
  ///   add.call(request);                          // in one cycle
  ///   if (auto response = add.answer()) { ... }   // in the ones that follow
  std::optional<Response> answer()
  {
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    bool available = false;
    detail::check(crom_client_answer(live_(), &data, &size, &available));
    if (!available) {
      return std::nullopt;
    }
    Response response;
    cdr::decode(data, size, response);
    return response;
  }

  /// Asks and waits for the answer, all in one: waits for a server if there is none yet,
  /// sends the request and returns its answer, within `timeout` in all (service_timeout()
  /// if none is given). Otherwise it throws a crom::Error (Status::Unanswered) that says what
  /// was missing.
  ///
  ///   const auto response = add.ask(request);
  ///
  /// For a program without a cycle. Inside a step it is refused (Status::WouldBlock): a
  /// step must not wait, or it loses its pace. There, call() and answer().
  Response ask(const Request & request, std::chrono::nanoseconds timeout = service_timeout())
  {
    detail::encode_into(request, buffer_);
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    detail::check(
      crom_client_ask(
        live_(), buffer_.data(), buffer_.size(), detail::to_ns(timeout), &data, &size, nullptr));
    Response response;
    cdr::decode(data, size, response);
    return response;
  }

  /// Sends a request and waits for its answer, for at most `timeout`. Nothing if it did
  /// not arrive in time (it may still arrive: take() hands it out then). Not for a step
  /// that must not block.
  std::optional<Response> call_wait(const Request & request, std::chrono::nanoseconds timeout)
  {
    detail::encode_into(request, buffer_);
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    bool available = false;
    detail::check(
      crom_client_call_wait(
        live_(), buffer_.data(), buffer_.size(), detail::to_ns(timeout), &data, &size,
        &available));
    if (!available) {
      return std::nullopt;
    }
    Response response;
    cdr::decode(data, size, response);
    return response;
  }

private:
  friend class Component;
  explicit Client(crom_client_t * handle)
  : handle_(handle) {}

  std::unique_ptr<crom_client_t, detail::ClientDeleter> handle_;
  std::vector<std::uint8_t> buffer_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_client_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a client that is not made: make it with client() before using it");
    }
    return handle_.get();
  }

};

/// What a server of an action does with a goal that arrives while it pursues another.
enum class WhenBusy
{
  Replace = CROM_BUSY_REPLACE,  ///< It comes next: the server is told to stop (the default).
  Queue = CROM_BUSY_QUEUE,      ///< It waits its turn.
  Reject = CROM_BUSY_REJECT     ///< It is rejected.
};

/// How a goal ended.
enum class GoalStatus
{
  Unknown = CROM_GOAL_UNKNOWN,      ///< Not known to the server.
  Accepted = CROM_GOAL_ACCEPTED,    ///< Accepted, not pursued yet.
  Executing = CROM_GOAL_EXECUTING,  ///< Being pursued.
  Canceling = CROM_GOAL_CANCELING,  ///< Being pursued, and asked to stop.
  Succeeded = CROM_GOAL_SUCCEEDED,  ///< Reached.
  Canceled = CROM_GOAL_CANCELED,    ///< Given up because it was asked to stop.
  Aborted = CROM_GOAL_ABORTED       ///< Given up by the server.
};

/// The server of an action, one goal at a time. `A` is a generated action type, such as
/// `example_interfaces::action::Fibonacci`, with its `Goal`, `Result` and `Feedback`.
///
/// There is no callback, no thread, and nothing to keep track of: the step asks for the
/// goal to work on, and says how it is going or how it ended.
///
///   auto fibonacci = component.serve_action<example_interfaces::action::Fibonacci>("/fibonacci");
///   // In the step:
///   if (const auto * goal = fibonacci.goal()) {
///     if (fibonacci.started()) { /* a new goal: start from scratch */ }
///     if (fibonacci.stop_requested()) {
///       fibonacci.canceled(so_far);
///     } else if (done) {
///       fibonacci.succeed(result);
///     } else {
///       fibonacci.feedback(news);
///     }
///   }
template<typename A>
class ActionServer : public detail::Anchored<ActionServer<A>>
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  ActionServer() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(ActionServer<A>)

  /// Goal message type of this endpoint.
  using Goal = typename A::Goal;
  /// Result message type of this endpoint.
  using Result = typename A::Result;
  /// Feedback message type of this endpoint.
  using Feedback = typename A::Feedback;

  /// Takes ownership from the other object.
  ActionServer(ActionServer &&) noexcept = default;
  /// Transfers ownership from the other object.
  ActionServer & operator=(ActionServer &&) noexcept = default;

  /// Which goals this server takes: the others are rejected, and never reach the step.
  /// Without it, every goal is taken.
  void accept_if(std::function<bool(const Goal &)> accept) {accept_ = std::move(accept);}

  /// What to do with a goal that arrives while another is pursued. By default the newer
  /// one wins: the server is told to stop the one it has.
  void when_busy(WhenBusy busy)
  {
    detail::check(crom_action_server_when_busy(live_(), static_cast<std::int32_t>(busy)));
  }

  /// The goal to work on, or null: the one being pursued, or the next one that was asked
  /// for, which is taken here. Call it in every step: it is also what attends whoever
  /// asks for results or asks to stop.
  const Goal * goal()
  {
    detail::check(crom_action_server_poll(live_()));
    // The core decides on the goals asked for (crom_action_server_accept); with accept_if()
    // this decodes them for the filter, without it the first is taken unread.
    struct Call
    {
      std::function<bool(const Goal &)> & accept;
      std::exception_ptr thrown;
    };
    Call call{accept_, nullptr};
    crom_decide_fn decide = nullptr;
    if (accept_) {
      decide = [](void * user, const std::uint8_t * data, std::size_t size, bool * take) noexcept
        -> crom_status_t {
          auto & call = *static_cast<Call *>(user);
          Goal offered;
          try {
            cdr::decode(data, size, offered);
          } catch (...) {
            if (!call.thrown) {
              call.thrown = std::current_exception();
            }
            return CROM_ERR_MESSAGE;
          }
          try {
            *take = call.accept(static_cast<const Goal &>(offered));
          } catch (...) {
            const auto thrown = std::current_exception();
            if (!call.thrown) {
              call.thrown = thrown;
            }
            return detail::failed_status(thrown);
          }
          return CROM_OK;
        };
    }
    bool taken = false;
    char * error = nullptr;
    const auto code = crom_action_server_accept(live_(), decide, decide ? &call : nullptr, &taken, &error);
    if (!call.thrown) {
      detail::check(code, error);
    } else {
      crom_string_free(error);
    }
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    bool available = false;
    detail::check(crom_action_server_goal(live_(), &data, &size, &available, &started_));
    if (call.thrown) {
      // A goal taken after the one that failed: the next call says it started.
      carry_started_ = available && (started_ || carry_started_);
      goal_.reset();
      std::rethrow_exception(call.thrown);
    }
    started_ = started_ || carry_started_;
    carry_started_ = false;
    if (!available) {
      goal_.reset();
    } else if (started_ || !goal_) {
      Goal taken;
      cdr::decode(data, size, taken);
      goal_ = std::move(taken);
    }
    return goal_ ? &*goal_ : nullptr;
  }

  /// Whether the goal goal() just gave is a new one: the moment to start from scratch.
  bool started() const {return started_;}

  /// Whether the goal being pursued was asked to stop: by whoever asked for it, or by a
  /// newer goal.
  bool stop_requested()
  {
    bool requested = false;
    detail::check(crom_action_server_stop_requested(live_(), &requested));
    return requested;
  }

  /// Says how the goal is going.
  void feedback(const Feedback & feedback)
  {
    detail::encode_into(feedback, buffer_);
    detail::check(crom_action_server_feedback(live_(), buffer_.data(), buffer_.size()));
  }

  /// The goal was reached: the server is free for the next one.
  void succeed(const Result & result) {finish(GoalStatus::Succeeded, result);}
  /// The server gives the goal up.
  void abort(const Result & result) {finish(GoalStatus::Aborted, result);}
  /// The goal was given up because it was asked to stop.
  void canceled(const Result & result) {finish(GoalStatus::Canceled, result);}

private:
  friend class Component;
  explicit ActionServer(crom_action_server_t * handle)
  : handle_(handle) {}

  void finish(GoalStatus status, const Result & result)
  {
    detail::encode_into(result, buffer_);
    detail::check(
      crom_action_server_finish(
        live_(), static_cast<std::int32_t>(status), buffer_.data(), buffer_.size()));
    goal_.reset();
  }

  std::unique_ptr<crom_action_server_t, detail::ActionServerDeleter> handle_;

public:
  /// As a port of an activity: one whose schedule says on_request() wakes when it is asked
  /// (D-161).
  crom_port_t port_() const {return crom_port_t{CROM_PORT_ACTION_SERVER, handle_.get()};}
  // What it is and how it is had, for an error of a run that names it (D-179).
  static constexpr const char * what_ = "an action server";
  static constexpr const char * how_ = "its maker";

  std::vector<std::uint8_t> buffer_;
  std::optional<Goal> goal_;
  std::function<bool(const Goal &)> accept_;
  bool started_ = false;
  // Started in a call that threw for an earlier goal: said by the next call.
  bool carry_started_ = false;
  // Its handle, or what to do when it is not connected (D-160).
  crom_action_server_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "an action server that is not made: make it with serve_action() before using it");
    }
    return handle_.get();
  }

};

/// The name of a goal of an action (`unique_identifier_msgs/UUID`).
using GoalId = std::array<std::uint8_t, 16>;

/// The server of an action that pursues several goals at once. `A` is a generated action
/// type. Each goal has a name; the step decides on the goals asked for, and says how each
/// one it pursues is going or how it ended:
///
///   auto fibonacci = component.serve_action_goals<example_interfaces::action::Fibonacci>("/fibonacci");
///   // In the step:
///   while (auto asked = fibonacci.take_goal()) {
///     auto & [id, goal] = *asked;
///     if (goal.order >= 0) {fibonacci.accept(id);} else {fibonacci.reject(id);}
///   }
///   for (const auto & id : fibonacci.pursued()) { ... fibonacci.feedback(id, news) ... }
template<typename A>
class GoalsServer : public detail::Anchored<GoalsServer<A>>
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  GoalsServer() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(GoalsServer<A>)

  /// Goal message type of this endpoint.
  using Goal = typename A::Goal;
  /// Result message type of this endpoint.
  using Result = typename A::Result;
  /// Feedback message type of this endpoint.
  using Feedback = typename A::Feedback;

  /// Takes ownership from the other object.
  GoalsServer(GoalsServer &&) noexcept = default;
  /// Transfers ownership from the other object.
  GoalsServer & operator=(GoalsServer &&) noexcept = default;

  /// Looks at what arrived. Every other call does it too; a step with nothing else to do
  /// calls it so that results and requests to stop are attended.
  void poll() {detail::check(crom_goals_server_poll(live_()));}

  /// The next goal that was asked for and not looked at yet, with its name: it must be
  /// accepted or rejected. One that cannot be decoded is rejected here, and thrown.
  std::optional<std::pair<GoalId, Goal>> take_goal()
  {
    crom_goal_id_t id{};
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    bool available = false;
    detail::check(crom_goals_server_take_goal(live_(), &id, &data, &size, &available));
    if (!available) {
      return std::nullopt;
    }
    std::pair<GoalId, Goal> taken;
    std::copy(std::begin(id.bytes), std::end(id.bytes), taken.first.begin());
    try {
      cdr::decode(data, size, taken.second);
    } catch (...) {
      reject(taken.first);
      throw;
    }
    return taken;
  }

  /// Accepts a goal: the server pursues it until it says how it ended.
  void accept(const GoalId & id) {decide(id, true);}
  /// Rejects a goal: whoever asked is told.
  void reject(const GoalId & id) {decide(id, false);}

  /// Where a goal is.
  GoalStatus status(const GoalId & id)
  {
    const crom_goal_id_t c = to_c(id);
    std::int32_t status = 0;
    detail::check(crom_goals_server_status(live_(), &c, &status));
    return static_cast<GoalStatus>(status);
  }

  /// The next goal that was asked to stop and the step was not told about yet. The
  /// server keeps pursuing it until the step says how it ended.
  std::optional<GoalId> take_cancel()
  {
    crom_goal_id_t id{};
    bool available = false;
    detail::check(crom_goals_server_take_cancel(live_(), &id, &available));
    if (!available) {
      return std::nullopt;
    }
    GoalId taken;
    std::copy(std::begin(id.bytes), std::end(id.bytes), taken.begin());
    return taken;
  }

  /// The goals being pursued right now.
  std::vector<GoalId> pursued()
  {
    std::size_t count = 0;
    detail::check(crom_goals_server_pursued(live_(), nullptr, 0, &count));
    std::vector<crom_goal_id_t> ids(count);
    detail::check(crom_goals_server_pursued(live_(), ids.data(), ids.size(), &count));
    std::vector<GoalId> out(std::min(count, ids.size()));
    for (std::size_t i = 0; i < out.size(); ++i) {
      std::copy(std::begin(ids[i].bytes), std::end(ids[i].bytes), out[i].begin());
    }
    return out;
  }

  /// Says how a goal is going.
  void feedback(const GoalId & id, const Feedback & feedback)
  {
    const crom_goal_id_t c = to_c(id);
    detail::encode_into(feedback, buffer_);
    detail::check(crom_goals_server_feedback(live_(), &c, buffer_.data(), buffer_.size()));
  }

  /// The goal was reached.
  void succeed(const GoalId & id, const Result & result) {finish(id, GoalStatus::Succeeded, result);}
  /// The server gives the goal up.
  void abort(const GoalId & id, const Result & result) {finish(id, GoalStatus::Aborted, result);}
  /// The goal was given up because it was asked to stop.
  void canceled(const GoalId & id, const Result & result) {finish(id, GoalStatus::Canceled, result);}

private:
  friend class Component;
  explicit GoalsServer(crom_goals_server_t * handle)
  : handle_(handle) {}

  static crom_goal_id_t to_c(const GoalId & id)
  {
    crom_goal_id_t c{};
    std::copy(id.begin(), id.end(), std::begin(c.bytes));
    return c;
  }

  void decide(const GoalId & id, bool accept)
  {
    const crom_goal_id_t c = to_c(id);
    detail::check(crom_goals_server_decide(live_(), &c, accept));
  }

  void finish(const GoalId & id, GoalStatus status, const Result & result)
  {
    const crom_goal_id_t c = to_c(id);
    detail::encode_into(result, buffer_);
    detail::check(
      crom_goals_server_finish(
        live_(), &c, static_cast<std::int32_t>(status), buffer_.data(), buffer_.size()));
  }

  std::unique_ptr<crom_goals_server_t, detail::GoalsServerDeleter> handle_;

public:
  /// As a port of an activity: one whose schedule says on_request() wakes when it is asked
  /// (D-161).
  crom_port_t port_() const {return crom_port_t{CROM_PORT_GOALS_SERVER, handle_.get()};}
  // What it is and how it is had, for an error of a run that names it (D-179).
  static constexpr const char * what_ = "a goals server";
  static constexpr const char * how_ = "its maker";

  std::vector<std::uint8_t> buffer_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_goals_server_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "an action server that is not made: make it with serve_action_goals() before using it");
    }
    return handle_.get();
  }

};

/// How a goal ended, and what it left.
template<typename A>
struct Outcome
{
  /// How the action goal ended.
  GoalStatus status;
  /// Result returned for the action goal.
  typename A::Result result;
};

/// A client of an action. `A` is a generated action type.
///
///   auto fibonacci = component.action_client<example_interfaces::action::Fibonacci>("/fibonacci");
///   // One call, in a program without a cycle:
///   const auto outcome = fibonacci.ask(goal, 60s, [](const auto & news) { /* ... */ });
///   // In a step, which must not wait:
///   fibonacci.send(goal);
///   if (auto news = fibonacci.feedback()) { /* the latest news */ }
///   if (auto outcome = fibonacci.result()) { /* it ended */ }
template<typename A>
class ActionClient
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  ActionClient() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(ActionClient<A>)

  /// Goal message type of this endpoint.
  using Goal = typename A::Goal;
  /// Result message type of this endpoint.
  using Result = typename A::Result;
  /// Feedback message type of this endpoint.
  using Feedback = typename A::Feedback;

  /// Takes ownership from the other object.
  ActionClient(ActionClient &&) noexcept = default;
  /// Transfers ownership from the other object.
  ActionClient & operator=(ActionClient &&) noexcept = default;

  /// Whether a server of the action is there. A goal sent while there is none is asked
  /// of nobody.
  bool server_ready()
  {
    bool ready = false;
    detail::check(crom_action_client_ready(live_(), &ready));
    return ready;
  }

  /// Sends a goal, which becomes the one this client follows. It does not wait.
  void send(const Goal & goal)
  {
    detail::encode_into(goal, buffer_);
    detail::check(crom_action_client_send(live_(), buffer_.data(), buffer_.size()));
  }

  /// The latest news of the goal this client follows, once; nothing when there is
  /// nothing newer than what was already given.
  std::optional<Feedback> feedback() {return news(true);}

  /// How the goal this client follows ended, once, when it has; nothing until then, and
  /// afterwards. A goal the server did not take throws (Status::Unanswered).
  std::optional<Outcome<A>> result()
  {
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    std::int32_t status = 0;
    bool available = false;
    detail::check(crom_action_client_result(live_(), &status, &data, &size, &available));
    if (!available) {
      return std::nullopt;
    }
    Outcome<A> outcome{static_cast<GoalStatus>(status), Result()};
    cdr::decode(data, size, outcome.result);
    return outcome;
  }

  /// Whether this client follows a goal that has not ended yet.
  bool busy()
  {
    bool busy = false;
    detail::check(crom_action_client_busy(live_(), &busy));
    return busy;
  }

  /// Asks the server to stop pursuing the goal this client follows. The goal still ends,
  /// and result() tells how.
  void stop() {detail::check(crom_action_client_stop(live_()));}

  /// Sleeps until something may have happened to the goal it follows (news, its end), for
  /// at most `timeout`; false on timeout. Refused inside a step (Status::WouldBlock), which
  /// looks with feedback() and result() and does not wait.
  bool wait(std::chrono::nanoseconds timeout)
  {
    bool happened = false;
    detail::check(crom_action_client_wait(live_(), detail::to_ns(timeout), &happened));
    return happened;
  }

  /// Asks for a goal and waits until it ends, all in one: waits for a server if there is
  /// none yet, sends the goal, calls `on_news(const Feedback &)` with each piece of news,
  /// and returns how it ended. Within `timeout` in all; past it the server is asked to
  /// stop and a crom::Error (Status::Unanswered) is thrown, as it is if nobody serves or
  /// the goal is not taken.
  ///
  /// For a program without a cycle. Inside a step it is refused (Status::WouldBlock): a
  /// step must not wait, or it loses its pace. There, send(), feedback() and result().
  template<typename F>
  Outcome<A> ask(const Goal & goal, std::chrono::nanoseconds timeout, F && on_news)
  {
    // The core asks and waits (crom_action_client_ask); this only decodes and hands over.
    detail::encode_into(goal, buffer_);
    struct Call
    {
      std::remove_reference_t<F> * on_news;
      Feedback news;
      std::exception_ptr thrown;
    } call{&on_news, Feedback(), nullptr};
    // An exception of `on_news` does not cross the library: it is thrown here, once the
    // goal has ended, and the news after it are not given.
    const crom_bytes_fn hand_over = [](const std::uint8_t * data, std::size_t size, void * user) {
        auto & c = *static_cast<Call *>(user);
        if (c.thrown) {
          return;
        }
        try {
          cdr::decode(data, size, c.news);
          (*c.on_news)(static_cast<const Feedback &>(c.news));
        } catch (...) {
          c.thrown = std::current_exception();
        }
      };
    std::int32_t status = 0;
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    const auto code = crom_action_client_ask(
      live_(), buffer_.data(), buffer_.size(), detail::to_ns(timeout), hand_over, &call,
      &status, &data, &size, nullptr);
    if (call.thrown) {
      std::rethrow_exception(call.thrown);
    }
    detail::check(code);
    Outcome<A> outcome{static_cast<GoalStatus>(status), Result()};
    cdr::decode(data, size, outcome.result);
    return outcome;
  }

  /// Like ask(), without caring for the news.
  Outcome<A> ask(const Goal & goal, std::chrono::nanoseconds timeout = action_timeout())
  {
    return ask(goal, timeout, [](const Feedback &) {});
  }

private:
  friend class Component;
  explicit ActionClient(crom_action_client_t * handle)
  : handle_(handle) {}

  std::optional<Feedback> news(bool latest)
  {
    const std::uint8_t * data = nullptr;
    std::size_t size = 0;
    bool available = false;
    detail::check(crom_action_client_feedback(live_(), latest, &data, &size, &available));
    if (!available) {
      return std::nullopt;
    }
    Feedback heard;
    cdr::decode(data, size, heard);
    return heard;
  }

  std::unique_ptr<crom_action_client_t, detail::ActionClientDeleter> handle_;
  std::vector<std::uint8_t> buffer_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_action_client_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "an action client that is not made: make it with action_client() before using it");
    }
    return handle_.get();
  }

};

/// How serious a message for people is.
enum class Level
{
  Debug = CROM_LOG_DEBUG,
  Info = CROM_LOG_INFO,
  Warn = CROM_LOG_WARN,
  Error = CROM_LOG_ERROR,
  Fatal = CROM_LOG_FATAL,
};

/// Where a component is in its life: the states of a ROS 2 managed node. Its step only
/// runs while it is active.
enum class State
{
  Unconfigured = CROM_STATE_UNCONFIGURED,
  Inactive = CROM_STATE_INACTIVE,
  Active = CROM_STATE_ACTIVE,
  Finalized = CROM_STATE_FINALIZED,
};

/// A change of state of a component.
enum class Transition
{
  /// From unconfigured to inactive.
  Configure = CROM_TRANSITION_CONFIGURE,
  /// From inactive to unconfigured.
  Cleanup = CROM_TRANSITION_CLEANUP,
  /// From inactive to active.
  Activate = CROM_TRANSITION_ACTIVATE,
  /// From active to inactive.
  Deactivate = CROM_TRANSITION_DEACTIVATE,
  /// From any state to finalized: the run ends.
  Shutdown = CROM_TRANSITION_SHUTDOWN,
  /// The error processing of ROS 2, after Miss::Fault or code for a transition that
  /// failed: accepted, the component is unconfigured; refused, finalized. Never asked for
  /// from outside.
  Error = CROM_TRANSITION_ERROR,
};

/// The word of the core for a state: "unconfigured", "inactive", "active" or "finalized".
inline std::string to_string(State state)
{
  const char * word = crom_state_name(static_cast<std::int32_t>(state));
  return word != nullptr ? word : "unknown";
}

/// The word of the core for a transition: "configure", "cleanup", "activate",
/// "deactivate", "shutdown" or "error".
inline std::string to_string(Transition transition)
{
  const char * word = crom_transition_name(static_cast<std::int32_t>(transition));
  return word != nullptr ? word : "unknown";
}

/// Writes the lifecycle state name.
inline std::ostream & operator<<(std::ostream & out, State state) {return out << to_string(state);}
/// Writes the lifecycle transition name.
inline std::ostream & operator<<(std::ostream & out, Transition transition)
{
  return out << to_string(transition);
}

/// What the cycles do when they keep missing their deadline, or an input keeps being stale.
enum class Miss
{
  /// Say it, at most every ten seconds, and go on.
  Warn = CROM_MISS_WARN,
  /// Go to inactive: the step does not run until something activates it again.
  Deactivate = CROM_MISS_DEACTIVATE,
  /// The error processing of ROS 2 (Transition::Error).
  Fault = CROM_MISS_FAULT,
  /// End the cycles (Stop::DeadlineMissed, Stop::Stale).
  Stop = CROM_MISS_STOP,
};

/// What a step that does not end makes the process do (Schedule::on_stuck()).
enum class Stuck
{
  /// Say it, once, with the cause in `crom ps`.
  Warn = CROM_STUCK_WARN,
  /// Say it and end the process with code 70: the only thing that brings a stuck thread
  /// back (deployed, systemd starts it again).
  Exit = CROM_STUCK_EXIT,
};

namespace detail
{

// Tells the core that code for a transition failed with the exception being handled: it is
// not made, the error processing follows, and the run that drives it ends with this error
// (crom_transition_fail).
inline void fail_transition() noexcept
{
  try {
    throw;
  } catch (const std::exception & e) {
    crom_transition_fail(e.what());
  } catch (...) {
    crom_transition_fail("an unknown exception");
  }
}

// Code of a component for the transitions of its life cycle, called through the C
// interface: false refuses; an exception fails, and is kept (the first) to be thrown
// again where it can be.
class TransitionCode
{
public:
  template<typename OnTransition>
  explicit TransitionCode(OnTransition && code)
  : code_(std::forward<OnTransition>(code)) {}

  static bool call(void * context, std::int32_t transition) noexcept
  {
    auto * self = static_cast<TransitionCode *>(context);
    try {
      return self->code_(static_cast<Transition>(transition));
    } catch (...) {
      if (!self->thrown_) {
        self->thrown_ = std::current_exception();
      }
      fail_transition();
    }
    return false;
  }

  // What the code threw first, thrown again.
  void rethrow() const
  {
    if (thrown_) {
      std::rethrow_exception(thrown_);
    }
  }

  // What the code threw first, taken: whoever made the transition throws it.
  std::exception_ptr take() noexcept {return std::exchange(thrown_, nullptr);}

private:
  std::function<bool(Transition)> code_;
  std::exception_ptr thrown_;
};

}  // namespace detail

/// Whether the cycles of a component run under real-time scheduling.
enum class Realtime
{
  /// Ordinary scheduling: the step shares the processor with everything else.
  Off = CROM_REALTIME_OFF,
  /// Real time if the system allows it, ordinary scheduling otherwise; RunReport tells.
  IfPermitted = CROM_REALTIME_IF_PERMITTED,
  /// Real time, or run() throws and nothing runs.
  Required = CROM_REALTIME_REQUIRED,
};

/// When the step of a component runs.
class Activity;
class Component;
class Trigger;
class Schedule;
template<typename T>
class Guarded;
class Cycle;
struct RunReports;
namespace detail
{
struct StageCode;
struct Runner;
struct ActivityState;
struct RunParts;
class EventLoop;
Schedule no_clock();
std::shared_ptr<ActivityState> make_activity(
  crom_component_t * component, const std::string & whose, const std::string & name, const Schedule & schedule,
  std::function<void(Cycle &)> step, bool declared);
void bind(ActivityState & state);
}  // namespace detail

/// Sets the trigger, timing bounds and scheduling requirements of a cycle.
class Schedule
{
public:
  /// `hz` cycles per second: a positive number whose period is at least a nanosecond and
  /// at most a day.
  static Schedule hz(double hz)
  {
    Schedule schedule;
    detail::check(crom_schedule_hz(hz, &schedule.c_));
    return schedule;
  }

  /// One cycle every `period`: more than zero, at most a day.
  static Schedule every(std::chrono::nanoseconds period)
  {
    Schedule schedule;
    detail::check(crom_schedule_every(period.count(), &schedule.c_));
    return schedule;
  }

  /// How long a cycle may take, from the moment it had to start, before it counts as
  /// late: more than zero. By default, the period.
  Schedule & deadline(std::chrono::nanoseconds deadline)
  {
    return set(CROM_SCHEDULE_DEADLINE, deadline.count());
  }

  /// What to do when the deadline is missed `after` times in the last `within` cycles
  /// (`within` at most 64): a single slow cycle need not be a fault. By default
  /// Miss::Warn. Only on the clock of the system.
  Schedule & on_miss(Miss miss, std::uint32_t after = 1, std::uint32_t within = 1)
  {
    auto next = c_;
    next.on_miss = static_cast<std::int32_t>(miss);
    next.miss_after = after;
    next.miss_within = within;
    return checked(next);
  }

  /// What to do when an input breaks its freshness contract (the cycle is held) `after`
  /// cycles in a row. By default nothing more than holding the cycles; Miss::Warn says
  /// it, at most every ten seconds.
  Schedule & on_stale(Miss miss, std::uint32_t after = 1)
  {
    auto next = c_;
    next.on_stale = static_cast<std::int32_t>(miss);
    next.stale_after = after;
    return checked(next);
  }

  /// What to do when the daemon of the domain (cromd) is gone for `after`, once it was seen:
  /// the modes, the restarts and the network go with it. By default Miss::Warn after 3 s,
  /// said once, and once more when it is back. Miss::Stop ends with Stop::DaemonLost.
  Schedule & on_daemon_lost(Miss miss, std::chrono::nanoseconds after = std::chrono::seconds(3))
  {
    auto next = c_;
    next.on_daemon_lost = static_cast<std::int32_t>(miss);
    next.daemon_lost_after_ns = after.count();
    return checked(next);
  }

  /// What to do when a real-time step allocates (Aud-4): seen where the program watches its
  /// allocations (crom_watch_allocations(<target>) in CMake). By default Miss::Warn: counted
  /// (RunReport::allocations) and said; Miss::Stop ends with Stop::Allocated.
  Schedule & on_alloc(Miss miss)
  {
    auto next = c_;
    next.on_alloc = static_cast<std::int32_t>(miss);
    return checked(next);
  }

  /// How long the step takes at most (its budget): what `crom check` counts on to say,
  /// before anything runs, whether the cycles of a machine fit in its processors. A step
  /// that takes longer is counted (RunReport::budget_overruns) and said. More than zero, at
  /// most the deadline.
  Schedule & budget(std::chrono::nanoseconds budget)
  {
    return set(CROM_SCHEDULE_BUDGET, budget.count());
  }

  /// What to do when a step goes on for longer than `after`: its deadline is looked at when
  /// it ends, and one that never does would say nothing. Without it, a step is said stuck
  /// after ten times its deadline (at least a second).
  Schedule & on_stuck(std::chrono::nanoseconds after, Stuck stuck)
  {
    return set(stuck == Stuck::Exit ? CROM_SCHEDULE_STUCK_EXIT : CROM_SCHEDULE_STUCK_WARN, after.count());
  }

  /// Stops after this many cycles, counting the ones that were held.
  Schedule & max_cycles(std::uint64_t cycles)
  {
    if (cycles > static_cast<std::uint64_t>(INT64_MAX)) {
      cycles = static_cast<std::uint64_t>(INT64_MAX);
    }
    return set(CROM_SCHEDULE_MAX_CYCLES, static_cast<std::int64_t>(cycles));
  }

  /// Whether SIGINT and SIGTERM stop the run in order (the default) or are left as the
  /// program has them.
  Schedule & handle_signals(bool handle)
  {
    c_.handle_signals = handle;
    return *this;
  }

  /// Runs the cycles under real-time scheduling: the step is not delayed by the ordinary
  /// programs of the machine, and the memory of the process stays in RAM. The priority
  /// follows from the deadline, the shorter the higher, unless priority() gives one. The
  /// system has to allow it (`ulimit -r`, `ulimit -l`). A real-time step must not block.
  Schedule & realtime(Realtime realtime)
  {
    c_.realtime = static_cast<std::int32_t>(realtime);
    return *this;
  }

  /// Whether the component offers the services of a ROS 2 managed node (`ros2 lifecycle`,
  /// the lifecycle managers of ROS 2). By default, one that has code for its transitions or
  /// does not start active offers them; a component written as a class (D-157), one that
  /// does not start active. `crom lifecycle` drives every component either way.
  Schedule & lifecycle_services(bool offered)
  {
    c_.lifecycle_services = offered ? CROM_LIFECYCLE_SERVICES_OFFERED : CROM_LIFECYCLE_SERVICES_NOT_OFFERED;
    return *this;
  }

  /// Ties the cycles to one processor, by its number, with or without realtime().
  Schedule & cpu(unsigned cpu)
  {
    c_.pin_cpu = true;
    c_.cpu = cpu;
    return *this;
  }

  /// The real-time priority of its thread, as given (D-179): from 1 to 90 (`SCHED_FIFO`),
  /// with realtime(). Without it, the one its deadline gives. Its contract carries the one
  /// used, and `crom check` analyses with it. Checked when the activity is made.
  Schedule & priority(int priority)
  {
    c_.priority = priority;
    return *this;
  }

  /// Where its cycles fall in their period (D-179): `offset` after the instants every
  /// periodic activity of the run shares (the start of the run, and a period after each),
  /// less than its period. Activities of the same rate without an offset run together; with
  /// offsets, staggered: `crom::hz(5.0).offset(50ms)`. Where the system file orders the
  /// activity (its `order` table), the table says its offset.
  Schedule & offset(std::chrono::nanoseconds offset)
  {
    if (offset.count() < 0) {
      throw Error(Status::Argument, "offset: it cannot be negative");
    }
    c_.offset_ns = offset.count();
    return *this;
  }

  /// The time between periodic cycles.
  std::chrono::nanoseconds period() const {return std::chrono::nanoseconds(c_.period_ns);}

  /// The step also runs as soon as one of `inputs` has new data, between the cycles of its
  /// clock, which keep their instants (D-156, D-161): `crom::every(1s).on_new_data(scan)`.
  /// The inputs become the activity's own. crom::on_new_data(scan) has no clock.
  template<typename ... P>
  Schedule & on_new_data(P & ... inputs);

  /// The step also runs as soon as one of `servers` (Server, ActionServer, GoalsServer) is
  /// asked (D-161); they become the activity's own. crom::on_request(server) has no clock.
  template<typename ... S>
  Schedule & on_request(S & ... servers);

  /// The step also runs as soon as one of `inputs` has new data, without owning them (D-162):
  /// they go on being read where the program keeps them, and it follows them when they move.
  /// Of an activity: `crom::hz(1.0).on_new_data_of(scan)`; crom::on_new_data_of(scan) has no clock.
  template<typename ... P>
  Schedule & on_new_data_of(P & ... inputs);

  /// The step also runs as soon as one of `topics` has new data, by name, without reading
  /// them (D-161). Of an activity: `crom::hz(1.0).on_topics({"/scan", "/imu"})`.
  Schedule & on_topics(std::vector<std::string> topics)
  {
    topics_.insert(topics_.end(), topics.begin(), topics.end());
    return *this;
  }

  /// The inputs whose picture each cycle takes when it begins, and that are the activity's
  /// own: `crom::hz(100.0).inputs(scan, odom)`.
  template<typename ... P>
  Schedule & inputs(P & ... ports);

  /// The outputs the step writes, which become the activity's own (D-161): with several
  /// activities in a component, an output no activity names is written by none, and a
  /// real-time one has them ready before it starts.
  template<typename ... P>
  Schedule & outputs(P & ... ports);

  /// The step also runs as soon as `trigger`, a trigger of its component
  /// (Component::trigger()), is raised by another activity or step (D-161).
  Schedule & on(const Trigger & trigger);

  /// The step may raise `trigger`, a trigger of its component (D-161).
  Schedule & raises(const Trigger & trigger);

  /// With on_new_data(), on_request() or on(), the most runs for them per second, besides
  /// those of its clock: what comes sooner waits, and several that wait are one run.
  Schedule & at_most(double hz)
  {
    // The core checks the rate as it checks one of hz().
    detail::check(crom_schedule_at_most_hz(&c_, hz));
    return *this;
  }

  /// Of an activity: its rate in hertz, asked each time its component becomes active
  /// (D-147, D-161), what its configuration says; never more often than this schedule, which
  /// is the most often it may run: `crom::hz(10.0).hz_from([this] {return rate_.get();})`.
  Schedule & hz_from(std::function<double()> rate)
  {
    rate_ = std::move(rate);
    return *this;
  }

  /// It runs in the thread that calls crom::run(), which makes the transitions between its
  /// steps (D-161): for a step that must run in the main thread. At most one activity of a
  /// run says it.
  Schedule & in_calling_thread()
  {
    c_.run_flags |= CROM_RUN_IN_CALLING_THREAD;
    return *this;
  }

  /// No clock: it runs only for what wakes it (D-161). What crom::on_new_data(),
  /// crom::on_request() and crom::on() give.
  Schedule & without_clock()
  {
    c_.run_flags |= CROM_RUN_WITHOUT_CLOCK;
    return *this;
  }

private:
  friend class Component;
  friend class Sequence;
  friend class Activity;
  friend struct detail::RunParts;
  friend Schedule detail::no_clock();
  friend std::shared_ptr<detail::ActivityState> detail::make_activity(
    crom_component_t *, const std::string &, const std::string &, const Schedule &, std::function<void(Cycle &)>,
    bool);
  Schedule() = default;
  // The core says whether the cycles can run like that; nothing changes if not.
  // A field whose zero means "not said": the library judges it (D-118).
  Schedule & set(std::int32_t what, std::int64_t value)
  {
    detail::check(crom_schedule_set(&c_, what, value));
    return *this;
  }

  Schedule & checked(const crom_schedule_t & next)
  {
    detail::check(crom_schedule_check(&next));
    c_ = next;
    return *this;
  }
  // Its size set and the rest zero: what a zero says (not said), the signals handled.
  crom_schedule_t c_ = [] {
      crom_schedule_t made = CROM_SCHEDULE_INIT;
      made.handle_signals = true;
      return made;
    }();
  // The ports of an activity it is the schedule of, and the triggers of its component it
  // raises and runs on, kept alive with it (D-161).
  std::vector<detail::PortRef> ports_;
  std::vector<crom_trigger_t *> raises_;
  std::vector<crom_trigger_t *> on_;
  std::vector<std::shared_ptr<const void>> kept_;
  // Of an activity: its rate, asked of its configuration (hz_from()).
  std::function<double()> rate_;
  // Of an activity: inputs it does not own and topics, whose data wakes it (D-162).
  std::vector<detail::PortRef> data_of_;
  std::vector<std::string> topics_;
};

/// A schedule of `hz` cycles per second (D-161): Schedule::hz(), said shortly.
inline Schedule hz(double hz) {return Schedule::hz(hz);}

/// A schedule of one cycle every `period` (D-161): Schedule::every(), said shortly.
inline Schedule every(std::chrono::nanoseconds period) {return Schedule::every(period);}

namespace detail
{
// No clock and no period: the core looks between wake-ups at a pace of its own.
inline Schedule no_clock()
{
  Schedule schedule;
  return schedule.without_clock();
}
}  // namespace detail

/// Runs only when one of `inputs` has new data, with no clock (D-161):
/// `activity("process", crom::on_new_data(chatter), &Listener::process)`.
template<typename ... P>
Schedule on_new_data(P & ... inputs)
{
  return detail::no_clock().on_new_data(inputs ...);
}

/// Runs only when one of `inputs` has new data, with no clock and without owning them
/// (D-162): `activity("sense", crom::on_new_data_of(scan_), &Sensors::sense)`.
template<typename ... P>
Schedule on_new_data_of(P & ... inputs)
{
  return detail::no_clock().on_new_data_of(inputs ...);
}

/// Runs only when one of `servers` is asked, with no clock (D-161).
template<typename ... S>
Schedule on_request(S & ... servers)
{
  return detail::no_clock().on_request(servers ...);
}

/// Runs only when `trigger`, a trigger of its component, is raised, with no clock (D-161).
Schedule on(const Trigger & trigger);

/// The inputs whose picture a cycle takes: `crom::Inputs(scan, odom)`.
class Inputs
{
public:
  /// Creates the set of inputs sampled together at the start of a cycle.
  Inputs() = default;

  /// The ports given: inputs, outputs, and the ends of shared states and mailboxes. Given
  /// to a chain or an activity, they become its own (D-87): its outputs are written only
  /// from its step while it runs, and one in real time has them all ready before it starts.
  template<typename ... P>
  explicit Inputs(P & ... ports)
  {
    (add(ports), ...);
  }

  /// Adds one more port, for a list made piece by piece (each part of a program adds its
  /// own): `inputs.add(scan)`. A port is named, not taken (D-179): what it is connected to
  /// is found when the run starts, so it may be connected after it is named.
  template<typename T>
  void add(In<T> & input)
  {
    name(input, true, std::string("an input of ") + detail::Wire<T>::type::TYPE, "connect_in()",
      [](const In<T> & p) {return crom_port_t{CROM_PORT_IN, p.handle_.get()};});
  }
  /// Includes the output among the ports of a chain or an activity.
  template<typename T>
  void add(Out<T> & output)
  {
    name(output, false, std::string("an output of ") + detail::Wire<T>::type::TYPE, "connect_out()",
      [](const Out<T> & p) {return crom_port_t{CROM_PORT_OUT, p.handle_.get()};});
  }
  /// Includes the input in the set sampled together at cycle start.
  void add(GenericIn & input)
  {
    name(input, true, "an input of a type known by its name", "connect_in_generic()",
      [](const GenericIn & p) {return crom_port_t{CROM_PORT_IN, p.handle_.get()};});
  }
  /// Includes the output among the ports of a chain or an activity.
  void add(GenericOut & output)
  {
    name(output, false, "an output of a type known by its name", "connect_out_generic()",
      [](const GenericOut & p) {return crom_port_t{CROM_PORT_OUT, p.handle_.get()};});
  }
  /// Includes a server, or an end of a shared state or a mailbox.
  template<typename P>
  auto add(P & end) -> decltype(end.port_(), void())
  {
    name(end, false, P::what_, P::how_, [](const P & p) {return p.port_();});
  }

private:
  friend class Component;
  friend class Sequence;
  friend class Activity;
  friend class Schedule;
  friend class TopicTrigger;
  friend struct detail::RunParts;
  friend void detail::bind(detail::ActivityState &);

  template<typename P, typename Get>
  void name(const P & port, bool input, std::string what, std::string how, Get get)
  {
    auto at = port.anchor();
    refs_.push_back(
      detail::PortRef{
        [at, get]() -> std::optional<crom_port_t> {
          const P * now = *at;
          if (now == nullptr) {
            return std::nullopt;
          }
          return get(*now);
        }, input, at.get(), std::move(what), std::move(how)});
  }

  // The port `ref` names now, `index` among `count`, for `whose` ("activity 'a' of
  // component '/c'"): an error says which and how to mend it.
  static crom_port_t resolve(
    const detail::PortRef & ref, std::size_t index, std::size_t count, const std::string & whose)
  {
    const std::optional<crom_port_t> now = ref.resolve();
    const std::string which =
      whose + ": " + ref.what + " (port " + std::to_string(index + 1) + " of the " + std::to_string(count) +
      " it names)";
    if (!now) {
      throw Error(
              Status::Argument,
              which + " was destroyed before the run: a port a run names lives while it runs (a member of the component)");
    }
    if (now->handle == nullptr) {
      throw Error(Status::Argument, which + " is not connected: connect it with " + ref.how + " before the run");
    }
    return *now;
  }

  // Every port named, connected: for a chain or an activity of the core (D-179).
  static std::vector<crom_port_t> ports(const std::vector<detail::PortRef> & refs, const std::string & whose)
  {
    std::vector<crom_port_t> out;
    out.reserve(refs.size());
    for (std::size_t i = 0; i < refs.size(); ++i) {
      out.push_back(resolve(refs[i], i, refs.size(), whose));
    }
    return out;
  }
  std::vector<crom_port_t> ports(const std::string & whose) const {return ports(refs_, whose);}

  // The inputs named, connected: for a cycle run here.
  static std::vector<crom_in_t *> inputs(const std::vector<detail::PortRef> & refs, const std::string & whose)
  {
    std::vector<crom_in_t *> out;
    for (std::size_t i = 0; i < refs.size(); ++i) {
      if (refs[i].input) {
        out.push_back(static_cast<crom_in_t *>(resolve(refs[i], i, refs.size(), whose).handle));
      }
    }
    return out;
  }
  std::vector<crom_in_t *> inputs(const std::string & whose) const {return inputs(refs_, whose);}

  // Adds to `refs` those of `other` it does not name yet.
  static void merge(std::vector<detail::PortRef> & refs, const std::vector<detail::PortRef> & other)
  {
    for (const auto & ref : other) {
      const auto same = [&ref](const detail::PortRef & r) {return r.identity == ref.identity;};
      if (std::none_of(refs.begin(), refs.end(), same)) {refs.push_back(ref);}
    }
  }

  std::vector<detail::PortRef> refs_;
};

/// The ports of a chain or an activity: the same as Inputs, by a name that says so.
using Ports = Inputs;

template<typename ... P>
Schedule & Schedule::inputs(P & ... ports)
{
  Inputs::merge(ports_, Inputs(ports ...).refs_);
  return *this;
}

template<typename ... P>
Schedule & Schedule::outputs(P & ... ports)
{
  return inputs(ports ...);
}

template<typename ... P>
Schedule & Schedule::on_new_data(P & ... data)
{
  static_assert(sizeof...(P) > 0, "on_new_data(): the inputs whose data wakes it");
  c_.run_flags |= CROM_RUN_ON_NEW_DATA;
  return inputs(data ...);
}

template<typename ... P>
Schedule & Schedule::on_new_data_of(P & ... data)
{
  static_assert(sizeof...(P) > 0, "on_new_data_of(): the inputs whose data wakes it");
  const Inputs given(data ...);
  if (std::count_if(given.refs_.begin(), given.refs_.end(), [](const detail::PortRef & r) {return r.input;}) !=
    static_cast<std::ptrdiff_t>(sizeof...(P)))
  {
    throw Error(Status::Argument, "on_new_data_of(): it wakes on inputs (In, GenericIn) only");
  }
  Inputs::merge(data_of_, given.refs_);
  return *this;
}

template<typename ... S>
Schedule & Schedule::on_request(S & ... servers)
{
  static_assert(sizeof...(S) > 0, "on_request(): the servers whose requests wake it");
  c_.run_flags |= CROM_RUN_ON_REQUEST;
  return inputs(servers ...);
}

/// The name of a span, checked once and kept: Cycle::span() with it copies nothing, so a
/// real-time step can mark its stretches with names made at run time (e.g. that of a
/// plugin). Make it outside the cycles; it must outlive the spans that use it.
class SpanName
{
public:
  /// Prepares a name for use in a trace span.
  explicit SpanName(std::string name)
  : name_(std::move(name))
  {
    if (name_.empty() || name_.find('\0') != std::string::npos) {
      throw Error(Status::Argument, "the name of a span cannot be empty or hold a NUL");
    }
  }

  /// The name.
  const std::string & str() const {return name_;}

private:
  std::string name_;
};

/// A stretch of a step with a name, in the execution trace of the component: it starts
/// when it is made and ends when it is destroyed. See Cycle::span().
class Span
{
public:
  /// Transfers the active span. The moved-from object no longer records it.
  Span(Span && other) noexcept
  : cycle_(other.cycle_), step_(other.step_), owned_(std::move(other.owned_)), owns_(other.owns_),
    name_(owns_ ? owned_.c_str() : other.name_), start_(other.start_)
  {
    other.cycle_ = nullptr;
    other.step_ = nullptr;
  }
  Span(const Span &) = delete;
  Span & operator=(const Span &) = delete;
  Span & operator=(Span &&) = delete;

  /// Closes the span and records it in the trace.
  ~Span()
  {
    if (step_ != nullptr) {
      crom_step_trace(step_, name_, start_, crom_monotonic_ns());
    } else if (cycle_ != nullptr) {
      crom_cycle_trace(cycle_, name_, start_, crom_monotonic_ns());
    }
  }

  /// Its name, as the trace will have it.
  const char * name() const {return name_;}

private:
  friend class Cycle;
  // A name of its own (a copy).
  Span(crom_cycle_t * cycle, crom_step_t * step, std::string name)
  : cycle_(cycle), step_(step), owned_(std::move(name)), owns_(true), name_(owned_.c_str()),
    start_(crom_monotonic_ns()) {}
  // A name that outlives it: a literal or a SpanName. Nothing is copied.
  Span(crom_cycle_t * cycle, crom_step_t * step, const char * name)
  : cycle_(cycle), step_(step), name_(name), start_(crom_monotonic_ns()) {}

  crom_cycle_t * cycle_;
  // In a step the core runs: the trace goes through it.
  crom_step_t * step_{nullptr};
  std::string owned_;
  bool owns_ {false};
  const char * name_;
  std::uint64_t start_;
};


/// What a step knows about its cycle.
class Cycle
{
public:
  /// Marks a stretch of the step in the execution trace of the component, from now
  /// until the value returned is destroyed: `auto planning = cycle.span("plan");`.
  /// `crom trace` shows these stretches next to the steps themselves, which are traced
  /// without asking.
  ///
  /// A name given as a std::string is copied, which may take memory: in a real-time
  /// step, use a literal or a SpanName.
  [[nodiscard]] Span span(const std::string & name)
  {
    if (name.empty() || name.find('\0') != std::string::npos) {
      throw Error(Status::Argument, "the name of a span cannot be empty or hold a NUL");
    }
    return Span(handle_, step_, name);
  }

  /// A span named by a literal: nothing is copied.
  template<std::size_t N>
  [[nodiscard]] Span span(const char (&name)[N])
  {
    if (N < 2 || std::char_traits<char>::length(name) != N - 1) {
      throw Error(Status::Argument, "the name of a span cannot be empty or hold a NUL");
    }
    return Span(handle_, step_, static_cast<const char *>(name));
  }

  /// A span named by a SpanName, which must outlive it: nothing is copied.
  [[nodiscard]] Span span(const SpanName & name) {return Span(handle_, step_, name.str().c_str());}

  /// Number of this cycle, starting at 1. Cycles that were held count.
  std::uint64_t number() const {return tick_.cycle;}

  /// The time of this cycle, on the clock of the domain: the same for the whole step.
  Time now() const {return Time::from_nanoseconds(tick_.now_ns);}
  /// Whether the time of the domain started again since the step before: another source
  /// (the simulator's after the system's), or a jump back (a simulator that starts again,
  /// a recording played from its start). What the step keeps with stamps of the time before
  /// is of another time: forget it here.
  bool time_reset() const {return tick_.time_reset != 0;}
  /// Whether the system reached another mode since the step before (D-121): what the step
  /// computed for the mode before (a plan, a window of measures) is of another mode.
  bool mode_changed() const {return tick_.mode_changed != 0;}

  /// How long after its scheduled time this cycle started.
  std::chrono::nanoseconds late() const {return std::chrono::nanoseconds(tick_.late_ns);}

  /// How many cycles ended after their deadline since the run started, before this one: of
  /// the chain or sequence, for the step of one of its stages.
  std::uint64_t deadline_misses() const {return tick_.deadline_misses;}
  /// How many cycles never started because the ones before took too long, since the run
  /// started: of the chain or sequence, for the step of one of its stages.
  std::uint64_t skipped() const {return tick_.skipped;}

  /// Makes this cycle the last one.
  void stop()
  {
    detail::check(step_ != nullptr ? crom_step_stop(step_) : crom_cycle_stop(stops_ != nullptr ? stops_ : handle_));
  }

  /// A handle valid during its step (D-179): it cannot be copied, moved or kept. What a
  /// step wants to keep of it is a value: number(), now(), late().
  Cycle(const Cycle &) = delete;
  /// Not copied: see above.
  Cycle & operator=(const Cycle &) = delete;

private:
  friend class Component;
  friend class Sequence;
  friend struct detail::StageCode;
  Cycle(crom_cycle_t * handle, const crom_tick_t & tick)
  : handle_(handle), tick_(tick) {}
  // A step the core runs: a chain or an activity.
  Cycle(crom_step_t * step, const crom_tick_t & tick)
  : handle_(nullptr), step_(step), tick_(tick) {}

  crom_cycle_t * handle_;
  crom_step_t * step_{nullptr};
  // In a sequence, the cycle that ends the run.
  crom_cycle_t * stops_{nullptr};
  crom_tick_t tick_;
};

/// Why a run ended.
enum class Stop
{
  /// The step asked for it with Cycle::stop().
  Step = CROM_STOP_STEP,
  /// SIGINT, SIGTERM or crom::shutdown().
  Shutdown = CROM_STOP_SHUTDOWN,
  /// The cycles given to Schedule::max_cycles() were done.
  MaxCycles = CROM_STOP_MAX_CYCLES,
  /// The component was shut down: its life cycle reached the final state.
  Finalized = CROM_STOP_FINALIZED,
  /// The deadline was missed as often as Schedule::on_miss() allows, with Miss::Stop.
  DeadlineMissed = CROM_STOP_DEADLINE_MISSED,
  /// An input was stale as long as Schedule::on_stale() allows, with Miss::Stop.
  Stale = CROM_STOP_STALE,
  /// Another activity of the same run ended, and the run ended with it.
  Together = CROM_STOP_TOGETHER,
  /// The daemon of the domain was gone as long as Schedule::on_daemon_lost() allows, with
  /// Miss::Stop.
  DaemonLost = CROM_STOP_DAEMON_LOST,
  /// A real-time step allocated, with Schedule::on_alloc(Miss::Stop).
  Allocated = CROM_STOP_ALLOCATED,
};

/// What happened during a run.
struct RunReport
{
  /// What ran (D-179): the activity, `/namespace/component:activity`; the schedule of a
  /// component, its one cycle, named as the component (`/talker`, 8.31); a chain, `/component:chain.name`.
  std::string name;
  /// Why it ended.
  Stop stop{Stop::Step};
  /// Cycles in which the step ran.
  std::uint64_t steps{0};
  /// Cycles in which it did not because a contract broke: an input's freshness, a mandatory
  /// input missing (D-182). A fault, never a cycle given to the life cycle.
  std::uint64_t held{0};
  /// Cycles that finished after their deadline.
  std::uint64_t deadline_misses{0};
  /// Scheduled cycles that never started because the previous ones took too long.
  std::uint64_t skipped{0};
  /// Longest step.
  std::chrono::nanoseconds max_step{0};
  /// Longest delay between the scheduled start of a cycle and its real start.
  std::chrono::nanoseconds max_late{0};
  /// The real-time priority the cycles ran with; nothing under ordinary scheduling.
  std::optional<int> realtime;
  /// Steps that took longer than the budget (Schedule::budget()).
  std::uint64_t budget_overruns{0};
  /// Allocations inside real-time steps, where the program watches them (Schedule::on_alloc()).
  std::uint64_t allocations{0};
  /// Cycles in which it did not because they were given to the life cycle: a transition, a
  /// change of parameters or work in quiet under way (D-182). Normal operation, not `held`.
  std::uint64_t withheld{0};
};

/// The name of why a run ended: "step", "shutdown"...
inline const char * to_string(Stop stop)
{
  switch (stop) {
    case Stop::Step: return "step";
    case Stop::Shutdown: return "shutdown";
    case Stop::MaxCycles: return "max_cycles";
    case Stop::Finalized: return "finalized";
    case Stop::DeadlineMissed: return "deadline_missed";
    case Stop::Stale: return "stale";
    case Stop::Together: return "together";
    case Stop::DaemonLost: return "daemon_lost";
    case Stop::Allocated: return "allocated";
  }
  return "unknown";
}

/// A report in one line, for people (D-157): `std::cout << report`.
inline std::ostream & operator<<(std::ostream & out, const RunReport & r)
{
  const auto us = [](std::chrono::nanoseconds d) {return d.count() / 1000;};
  if (!r.name.empty()) {
    out << r.name << ": ";
  }
  out << r.steps << " steps (" << to_string(r.stop) << "), " << r.held << " held, " << r.withheld <<
    " withheld, " << r.deadline_misses << " late, " << r.skipped << " skipped, longest step " <<
    us(r.max_step) << " us, latest start " << us(r.max_late) << " us";
  if (r.realtime) {
    out << ", real time " << *r.realtime;
  }
  if (r.budget_overruns > 0) {
    out << ", " << r.budget_overruns << " over budget";
  }
  if (r.allocations > 0) {
    out << ", " << r.allocations << " allocated";
  }
  return out;
}

/// What stopped the program (D-129): the first cause, kept.
struct Why
{
  /// Kind of request that stopped the process.
  enum class Kind
  {
    Signal,     ///< SIGINT (Ctrl-C) or SIGTERM: `signal` says which.
    Requested,  ///< The program asked, with crom::shutdown(): `text` is what it said.
  };
  /// Whether the stop was requested by a signal or by the program.
  Kind kind{Kind::Requested};
  /// Signal number when a signal requested shutdown.
  int signal{0};
  /// What it says, ready to print: "SIGINT (Ctrl-C)", or the reason given.
  std::string text;
};

namespace detail
{

inline std::string & program_name()
{
  static std::string name = program_invocation_short_name;
  return name;
}

inline std::terminate_handler & previous_terminate()
{
  static std::terminate_handler previous = nullptr;
  return previous;
}

// A crom::Error nobody caught: said in one line, and the program ends with 1. Anything
// else goes to the handler there was before.
[[noreturn]] inline void on_terminate()
{
  if (std::exception_ptr error = std::current_exception()) {
    try {
      std::rethrow_exception(error);
    } catch (const Error & e) {
      std::fprintf(stderr, "%s: %s\n", program_name().c_str(), e.what());
      std::fflush(stderr);
      std::_Exit(1);
    } catch (...) {
    }
  }
  if (std::terminate_handler previous = previous_terminate()) {
    previous();
  }
  std::abort();
}

inline void take_terminate()
{
  static std::once_flag once;
  std::call_once(once, [] {previous_terminate() = std::set_terminate(on_terminate);});
}

}  // namespace detail

/// Starts a program as in ROS 2 (D-129): SIGINT and SIGTERM ask for an orderly stop (a
/// second one ends the process at once), the components take their settings from `argv`
/// (`--ros-args ...`), and a crom::Error nobody catches is said in one line and ends the
/// program with 1. A `try`/`catch` of the program still gets its errors first.
inline void init(int argc, char ** argv)
{
  if (argc > 0 && argv != nullptr && argv[0] != nullptr) {
    const std::string first = argv[0];
    detail::program_name() = first.substr(first.find_last_of('/') + 1);
  }
  detail::check(crom_init(argc, argv));
  detail::take_terminate();
}

/// The same, with the command line of the process.
inline void init() {init(0, nullptr);}

/// Whether to go on: no stop was asked (Ctrl-C, SIGTERM, crom::shutdown()). One atomic load;
/// without crom::init(), the first call takes the signals.
inline bool ok() {return crom_ok();}

/// Asks the program to stop, saying why: crom::ok() turns false and every wait of CROM wakes.
inline void shutdown(const std::string & reason = "") {detail::check(crom_shutdown(reason.c_str()));}

/// What stopped the program, if something did.
inline std::optional<Why> why()
{
  std::int32_t kind = CROM_WHY_NONE;
  std::int32_t signal = 0;
  char * text = nullptr;
  detail::check(crom_why(&kind, &signal, &text));
  if (kind == CROM_WHY_NONE) {
    return std::nullopt;
  }
  Why said{kind == CROM_WHY_SIGNAL ? Why::Kind::Signal : Why::Kind::Requested, signal, text ? text : ""};
  crom_string_free(text);
  return said;
}

/// Forgets a stop and its cause: for tests, and a program that handled it and goes on.
inline void clear_shutdown() {crom_shutdown_clear();}

/// The text of an installed message type and of the types it contains, as ROS 2 bags keep
/// it (D-125). Throws if it is not installed.
inline std::string type_definition(const std::string & ros_type)
{
  char * text = nullptr;
  detail::check(crom_type_definition(ros_type.c_str(), &text));
  std::string said(text);
  crom_string_free(text);
  return said;
}

/// What is installed, as JSON (D-125): {"version":1,"interfaces":[...],"types":[...]},
/// sorted; types are what a topic can carry.
inline std::string installed_types()
{
  char * json = nullptr;
  detail::check(crom_types_installed(&json));
  std::string said(json);
  crom_string_free(json);
  return said;
}

/// A rigid transform between two frames: a rotation, then a translation.
struct Transform
{
  /// x, y, z.
  std::array<double, 3> translation{0.0, 0.0, 0.0};
  /// A unit quaternion: x, y, z, w.
  std::array<double, 4> rotation{0.0, 0.0, 0.0, 1.0};

  /// A translation without rotation.
  static Transform from_translation(double x, double y, double z)
  {
    Transform made;
    made.translation = {x, y, z};
    return made;
  }

  /// A transform in the plane: a place and a heading, in radians.
  static Transform from_xy_yaw(double x, double y, double yaw)
  {
    crom_transform_t c{};
    detail::check(crom_transform_from_xy_yaw(x, y, yaw, &c));
    return from_c(c);
  }

  /// The rotation around z, in radians.
  double yaw() const
  {
    const crom_transform_t c = to_c();
    return crom_transform_yaw(&c);
  }

  /// This transform after `other`: with this one from frame B to frame A and `other`
  /// from C to B, the one from C to A.
  Transform then(const Transform & other) const
  {
    const crom_transform_t a = to_c(), b = other.to_c();
    crom_transform_t out{};
    detail::check(crom_transform_then(&a, &b, &out));
    return from_c(out);
  }

  /// The transform that undoes this one.
  Transform inverse() const
  {
    const crom_transform_t c = to_c();
    crom_transform_t out{};
    detail::check(crom_transform_inverse(&c, &out));
    return from_c(out);
  }

  /// Where a point is after the transform.
  std::array<double, 3> apply(std::array<double, 3> point) const
  {
    const crom_transform_t c = to_c();
    detail::check(crom_transform_apply(&c, point.data()));
    return point;
  }

  /// A vector (a direction, a velocity, a force) in the frame this transform goes to:
  /// turned, not moved.
  std::array<double, 3> rotate(const std::array<double, 3> & vector) const
  {
    const crom_vector3_t v = crom_transform_rotate(to_c(), crom_vector3_t{vector[0], vector[1], vector[2]});
    return {v.x, v.y, v.z};
  }

  /// The same transform for the C interface, and back.
  crom_transform_t to_c() const
  {
    crom_transform_t c{};
    std::copy(translation.begin(), translation.end(), c.translation);
    std::copy(rotation.begin(), rotation.end(), c.rotation);
    return c;
  }
  /// Converts the C representation to a C++ transform.
  static Transform from_c(const crom_transform_t & c)
  {
    Transform made;
    std::copy(std::begin(c.translation), std::end(c.translation), made.translation.begin());
    std::copy(std::begin(c.rotation), std::end(c.rotation), made.rotation.begin());
    return made;
  }
};

/// `a * b`, as in tf2: `a` after `b` (see Transform::then).
inline Transform operator*(const Transform & a, const Transform & b) {return a.then(b);}

/// `t * p`: where the point `p` is after the transform (see Transform::apply).
inline std::array<double, 3> operator*(const Transform & t, const std::array<double, 3> & point)
{
  return t.apply(point);
}

namespace detail
{
// Whether `M` is the CROM type of geometry_msgs `name` (its TYPE says it).
template<class M, class = void>
struct has_type_name : std::false_type {};
template<class M>
struct has_type_name<M, std::void_t<decltype(M::TYPE)>>: std::true_type {};

template<class M>
constexpr bool is_geometry(std::string_view name)
{
  if constexpr (has_type_name<M>::value) {
    return std::string_view(M::TYPE) == name;
  } else {
    return false;
  }
}

template<class M>
constexpr bool moves_by_transform()
{
  return is_geometry<M>("geometry_msgs/msg/Point") || is_geometry<M>("geometry_msgs/msg/Vector3") ||
         is_geometry<M>("geometry_msgs/msg/Quaternion") || is_geometry<M>("geometry_msgs/msg/Pose") ||
         is_geometry<M>("geometry_msgs/msg/Transform") || is_geometry<M>("geometry_msgs/msg/Wrench") ||
         is_geometry<M>("geometry_msgs/msg/PoseWithCovariance");
}

template<class V>
crom_vector3_t xyz(const V & v) {return crom_vector3_t{v.x, v.y, v.z};}

template<class V>
void put_xyz(V & v, const crom_vector3_t & c) {v.x = c.x; v.y = c.y; v.z = c.z;}

template<class P>
crom_transform_t pose_c(const P & p)
{
  return crom_transform_t{{p.position.x, p.position.y, p.position.z},
    {p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w}};
}

template<class P>
void put_pose(P & p, const crom_transform_t & c)
{
  p.position.x = c.translation[0]; p.position.y = c.translation[1]; p.position.z = c.translation[2];
  p.orientation.x = c.rotation[0]; p.orientation.y = c.rotation[1];
  p.orientation.z = c.rotation[2]; p.orientation.w = c.rotation[3];
}

// `m` (a geometry_msgs type that is not stamped) in the frame `t` goes to, as tf2's doTransform.
template<class M>
M moved(const Transform & transform, const M & m)
{
  const crom_transform_t t = transform.to_c();
  M out = m;
  if constexpr (is_geometry<M>("geometry_msgs/msg/Point")) {
    double p[3] = {m.x, m.y, m.z};
    check(crom_transform_apply(&t, p));
    out.x = p[0]; out.y = p[1]; out.z = p[2];
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/Vector3")) {
    put_xyz(out, crom_transform_rotate(t, xyz(m)));
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/Quaternion")) {
    const crom_quaternion_t q = crom_transform_quaternion(t, crom_quaternion_t{m.x, m.y, m.z, m.w});
    out.x = q.x; out.y = q.y; out.z = q.z; out.w = q.w;
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/Pose")) {
    const crom_transform_t given = pose_c(m);
    crom_transform_t c{};
    check(crom_transform_then(&t, &given, &c));
    put_pose(out, c);
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/Transform")) {
    const crom_transform_t given{{m.translation.x, m.translation.y, m.translation.z},
      {m.rotation.x, m.rotation.y, m.rotation.z, m.rotation.w}};
    crom_transform_t c{};
    check(crom_transform_then(&t, &given, &c));
    put_xyz(out.translation, crom_vector3_t{c.translation[0], c.translation[1], c.translation[2]});
    out.rotation.x = c.rotation[0]; out.rotation.y = c.rotation[1];
    out.rotation.z = c.rotation[2]; out.rotation.w = c.rotation[3];
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/Wrench")) {
    const crom_wrench_t w = crom_transform_wrench(t, crom_wrench_t{xyz(m.force), xyz(m.torque)});
    put_xyz(out.force, w.force);
    put_xyz(out.torque, w.torque);
  } else {
    static_assert(is_geometry<M>("geometry_msgs/msg/PoseWithCovariance"), "not moved by a transform");
    crom_pose_with_covariance_t given{pose_c(m.pose), {}};
    std::copy(std::begin(m.covariance), std::end(m.covariance), given.covariance.values);
    const crom_pose_with_covariance_t c = crom_transform_pose_with_covariance(t, given);
    put_pose(out.pose, c.pose);
    std::copy(std::begin(c.covariance.values), std::end(c.covariance.values), std::begin(out.covariance));
  }
  return out;
}

// The field of a stamped geometry_msgs type that moves: what tf.transform() moves.
template<class M>
auto & moving_part(M & m)
{
  if constexpr (is_geometry<M>("geometry_msgs/msg/PointStamped")) {
    return m.point;
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/Vector3Stamped")) {
    return m.vector;
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/QuaternionStamped")) {
    return m.quaternion;
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/TransformStamped")) {
    return m.transform;
  } else if constexpr (is_geometry<M>("geometry_msgs/msg/WrenchStamped")) {
    return m.wrench;
  } else {
    static_assert(
      is_geometry<M>("geometry_msgs/msg/PoseStamped") || is_geometry<M>("geometry_msgs/msg/PoseWithCovarianceStamped"),
      "tf.transform() moves PointStamped, Vector3Stamped, QuaternionStamped, PoseStamped, "
      "TransformStamped, WrenchStamped and PoseWithCovarianceStamped");
    return m.pose;
  }
}
}  // namespace detail

/// `t * m`: a geometry_msgs message of CROM (Point, Vector3, Quaternion, Pose, Transform,
/// Wrench, PoseWithCovariance) in the frame `t` goes to, as tf2's doTransform. A stamped one
/// goes through Tf::transform().
template<class M, class = std::enable_if_t<detail::moves_by_transform<M>()>>
M operator*(const Transform & t, const M & m)
{
  return detail::moved(t, m);
}

/// How fast a frame moves: see Tf::lookup_velocity().
struct Velocity
{
  /// Linear velocity, m/s.
  std::array<double, 3> linear{0.0, 0.0, 0.0};
  /// Angular velocity, rad/s.
  std::array<double, 3> angular{0.0, 0.0, 0.0};
  /// The middle of the stretch it was measured over.
  Time stamp;
};

/// A transform between two frames at an instant.
struct StampedTransform
{
  /// What takes data in the source frame to the target frame.
  Transform transform;
  /// The instant it holds at; zero between frames that never move with respect to each
  /// other.
  Time stamp;
  /// Whether it is a guess ahead of the latest transform known, made by going on at the
  /// speed the frames had.
  bool extrapolated{false};
};

namespace detail
{
struct TfDeleter
{
  void operator()(crom_tf_t * handle) const noexcept {crom_tf_destroy(handle);}
};
struct TfBroadcasterDeleter
{
  void operator()(crom_tf_broadcaster_t * handle) const noexcept {crom_tf_broadcaster_destroy(handle);}
};
}  // namespace detail

/// The transforms between frames, as this component knows them: the TF of ROS 2, read
/// from /tf and /tf_static.
///
///   auto tf = component.tf();
///   // In the step:
///   if (const auto found = tf.at("map", "laser", cycle.now())) {
///     // found->transform, found->extrapolated
///   } else {
///     // tf.why() says what is missing; ask again in the next cycle
///   }
///
/// A lookup never waits. run() takes in what arrived when each cycle begins, and the
/// picture holds still during the step. Between two transforms the answer is
/// interpolated, as tf2 does; a little ahead of the latest one (50 ms, or 1.5 times the
/// usual interval between the transforms of the slowest frame on the way if that is
/// further) it is where the frames would be by going on at the speed they had, and it

/// What the daemon says of the modes (D-105).
struct ModeStatus
{
  /// Sequence number of the latest request.
  std::uint64_t number = 0;
  /// Mode requested most recently.
  std::string asked;
  /// Mode reached by the request, if any.
  std::optional<std::string> reached;
  /// CROM_MODE_CHANGING, CROM_MODE_REACHED or CROM_MODE_FAILED.
  int phase = CROM_MODE_CHANGING;
  /// Reason recorded for the latest outcome.
  std::string cause;
  /// Items that prevented the change from completing.
  std::vector<std::string> missing;
};

/// A change in the history of the modes.
struct ModeEvent
{
  /// Time of the event on the wall clock in nanoseconds.
  std::int64_t wall_ns = 0;
  /// Time of the event on the domain clock in nanoseconds.
  std::int64_t domain_ns = 0;
  /// Mode at the start of the change, if any.
  std::optional<std::string> from;
  /// Mode requested by the change.
  std::string to;
  /// Reason recorded for the outcome.
  std::string cause;
  /// How the change ended.
  int phase = CROM_MODE_CHANGING;
  /// Elapsed time of the change.
  std::chrono::nanoseconds took{0};
  /// Additional messages recorded during the change.
  std::vector<std::string> detail;
};

/// Why a change did not reach its mode (D-121): a component refused, failed or was not
/// there; a transition was not taken in time and was withdrawn (it will never be made); one
/// was taken and did not finish in time (it is being made); or another change came.
enum class ModeHow
{
  None = 0,
  Failed = CROM_MODE_HOW_FAILED,
  Withdrawn = CROM_MODE_HOW_WITHDRAWN,
  InProgress = CROM_MODE_HOW_IN_PROGRESS,
  Superseded = CROM_MODE_HOW_SUPERSEDED,
};

/// How a change asked by a program ended: reached, or not, with the mode it is in (if
/// any), why and how.
struct ModeOutcome
{
  /// Whether the requested mode was reached.
  bool reached = false;
  /// The resulting mode, when one is known.
  std::optional<std::string> now;
  /// The reason given for the outcome.
  std::string why;
  /// How an unsuccessful request ended.
  ModeHow how = ModeHow::None;
};

/// A change of mode asked, to follow: outcome() never waits, also inside a step.
class ModeRequest
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  ModeRequest() : handle_(nullptr, &crom_mode_request_destroy) {}

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  /// Takes ownership from the other object.
  ModeRequest(ModeRequest &&) noexcept = default;
  /// Transfers ownership from the other object.
  ModeRequest & operator=(ModeRequest &&) noexcept = default;

  /// How it ended, or nothing while it changes.
  std::optional<ModeOutcome> outcome()
  {
    std::int32_t phase = CROM_MODE_CHANGING;
    char * now = nullptr;
    char * why = nullptr;
    std::int32_t how = 0;
    detail::check(crom_mode_request_outcome(live_(), &phase, &now, &why, &how));
    return said(phase, now, why, how);
  }

  /// Waits at most `timeout` for how it ended: outside a step.
  ModeOutcome wait(std::chrono::nanoseconds timeout)
  {
    std::int32_t phase = CROM_MODE_CHANGING;
    char * now = nullptr;
    char * why = nullptr;
    std::int32_t how = 0;
    detail::check(crom_mode_request_wait(live_(), detail::to_ns(timeout), &phase, &now, &why, &how, nullptr));
    return *said(phase, now, why, how);
  }

private:
  // What the library said, its texts freed.
  static std::optional<ModeOutcome> said(std::int32_t phase, char * now, char * why, std::int32_t how)
  {
    const auto take = [](char * text) {
        std::optional<std::string> out;
        if (text) {
          out = std::string(text);
          crom_string_free(text);
        }
        return out;
      };
    auto now_text = take(now);
    auto why_text = take(why);
    if (phase == CROM_MODE_CHANGING) {
      return std::nullopt;
    }
    return ModeOutcome{phase == CROM_MODE_REACHED, now_text, why_text.value_or(""), static_cast<ModeHow>(how)};
  }

  friend class Modes;
  explicit ModeRequest(crom_mode_request_t * handle)
  : handle_(handle, &crom_mode_request_destroy) {}

  std::unique_ptr<crom_mode_request_t, decltype(&crom_mode_request_destroy)> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_mode_request_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a request of a mode that was not made");
    }
    return handle_.get();
  }

};

/// One cycle of a component: its page in `crom ps` (D-123).
struct CycleView
{
  std::string name;   ///< the component, or component:activity
  std::string role;   ///< "chain rt", or empty
  /// Time between consecutive cycles.
  std::chrono::nanoseconds period{0};
  /// Time allowed to finish a cycle.
  std::chrono::nanoseconds deadline{0};
  /// Number of the most recent cycle.
  std::uint64_t cycle = 0;
  /// Number of cycles in which the step actually ran.
  std::uint64_t steps = 0;
  /// Number of cycles held by a contract that broke (an input's freshness, a mandatory input).
  std::uint64_t held = 0;
  /// Number of cycles that ended after their deadline.
  std::uint64_t deadline_misses = 0;
  /// Number of cycles that never started.
  std::uint64_t skipped = 0;
  /// Duration of the most recent step.
  std::chrono::nanoseconds last_step{0};
  /// Longest observed step duration.
  std::chrono::nanoseconds max_step{0};
  /// Largest delay between the planned and actual start of a cycle.
  std::chrono::nanoseconds max_late{0};
  int rt_priority = 0;   ///< 0 under ordinary scheduling
  std::uint64_t lock_waits = 0;   ///< times a step waited for a guarded state (D-98)
  /// Longest wait for guarded state.
  std::chrono::nanoseconds lock_max_wait{0};
  /// Longest time a step held a guarded state.
  std::chrono::nanoseconds lock_max_hold{0};
  /// Number of cycles given to the life cycle: a transition, a change of parameters, work in
  /// quiet (D-182).
  std::uint64_t withheld = 0;
};

/// A component as its pages say it (D-123).
struct ComponentView
{
  /// Fully qualified component name.
  std::string node;
  std::optional<State> state;   ///< empty if it says none
  std::string cause;            ///< why a reaction took it out of work, or that it is stuck
  std::optional<std::chrono::nanoseconds> stuck;   ///< how long its stuck step had run
  /// Process ID of the observed component.
  std::uint32_t pid = 0;
  /// The component's main cycle and its activities.
  std::vector<CycleView> cycles;
};

/// A topic as its slots say it on this machine (D-123).
struct TopicView
{
  /// Number of live writers on the topic.
  std::uint32_t writers = 0;
  std::optional<double> hz;     ///< since the look before; empty at the first
  /// Age of the most recently published message, if known.
  std::optional<std::chrono::nanoseconds> age;
  /// Size of the most recent message in bytes, if known.
  std::optional<std::size_t> size;
  /// Shared memory occupied by the topic in bytes.
  std::uint64_t memory = 0;
  /// How far behind the slowest live reader is, in messages, if known.
  std::optional<std::uint64_t> lag;
};

/// A topic looked at again and again without subscribing: Component::topic_watch().
class TopicWatch
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  TopicWatch() : handle_(nullptr, &crom_topic_watch_destroy) {}

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  /// The topic now; its rate since the look before. Outside a step.
  TopicView look()
  {
    crom_topic_view_t v = CROM_TOPIC_VIEW_INIT;
    detail::check(crom_topic_watch_look(live_(), &v));
    TopicView out;
    out.writers = v.writers;
    if (v.hz >= 0) {out.hz = v.hz;}
    if (v.age_ns >= 0) {out.age = std::chrono::nanoseconds(v.age_ns);}
    if (v.message_size >= 0) {out.size = static_cast<std::size_t>(v.message_size);}
    out.memory = v.memory;
    if (v.lag >= 0) {out.lag = static_cast<std::uint64_t>(v.lag);}
    return out;
  }

private:
  friend class Component;
  explicit TopicWatch(crom_topic_watch_t * handle)
  : handle_(handle, &crom_topic_watch_destroy) {}
  std::unique_ptr<crom_topic_watch_t, decltype(&crom_topic_watch_destroy)> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_topic_watch_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a watch of a topic that was not made");
    }
    return handle_.get();
  }

};

/// `crom top --json` of a domain, look after look: Component::system_watch() (D-125).
class SystemWatch
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  SystemWatch() : handle_(nullptr, &crom_system_watch_destroy) {}

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  /// What changed since the look before, as `crom top --json` says it (JSON text).
  /// Outside a step.
  std::string look()
  {
    char * json = nullptr;
    detail::check(crom_system_watch_look(live_(), &json));
    std::string said(json);
    crom_string_free(json);
    return said;
  }

  /// The map since the look before, as `crom graph --json` says it, with its rates (JSON
  /// text, D-149); `all` keeps the topics and services every node has. A watch looks at
  /// one thing: a watch for top, another for the map. Outside a step.
  std::string graph(bool all = false)
  {
    char * json = nullptr;
    detail::check(crom_system_watch_graph(live_(), all, &json));
    std::string said(json);
    crom_string_free(json);
    return said;
  }

  /// What each machine, process and cycle costs, as `crom usage --json` says it (JSON text,
  /// D-154): the rates since the look of usage before, null on the first. Outside a step.
  std::string usage()
  {
    char * json = nullptr;
    detail::check(crom_system_watch_usage(live_(), &json));
    std::string said(json);
    crom_string_free(json);
    return said;
  }

private:
  friend class Component;
  friend SystemWatch system_watch();
  explicit SystemWatch(crom_system_watch_t * handle)
  : handle_(handle, &crom_system_watch_destroy) {}
  std::unique_ptr<crom_system_watch_t, decltype(&crom_system_watch_destroy)> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_system_watch_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a watch of the system that was not made");
    }
    return handle_.get();
  }

};

/// What `crom <what> --json` says of the domain of the environment (ROS_DOMAIN_ID,
/// CROM_SHM_DIR), without being a component: for a tool, as `crom` itself (D-125). The same
/// as Component::system_view.
inline std::string system_view(const std::string & what, const std::optional<std::string> & argument = std::nullopt)
{
  char * json = nullptr;
  detail::check(crom_system_view(nullptr, what.c_str(), argument ? argument->c_str() : nullptr, &json));
  std::string said(json);
  crom_string_free(json);
  return said;
}

/// `crom top --json` of the domain of the environment, look after look, without being a
/// component.
inline SystemWatch system_watch()
{
  crom_system_watch_t * handle = nullptr;
  detail::check(crom_system_watch_create(nullptr, &handle));
  return SystemWatch(handle);
}

/// One parameter to give another component: a name and a value of any type a parameter has.
class ParamSetting
{
public:
  /// The value types accepted when setting a parameter remotely.
  using Value = std::variant<
    bool, std::int64_t, double, std::string, std::vector<std::uint8_t>, std::vector<bool>,
    std::vector<std::int64_t>, std::vector<double>, std::vector<std::string>>;

  /// Creates a named setting with the supplied parameter value.
  ParamSetting(std::string name, bool value)
  : name_(std::move(name)), value_(value) {}
  /// Creates a named setting with the supplied parameter value.
  ParamSetting(std::string name, int value)
  : name_(std::move(name)), value_(static_cast<std::int64_t>(value)) {}
  /// Creates a named setting with the supplied parameter value.
  ParamSetting(std::string name, std::int64_t value)
  : name_(std::move(name)), value_(value) {}
  /// Creates a named setting with the supplied parameter value.
  ParamSetting(std::string name, double value)
  : name_(std::move(name)), value_(value) {}
  /// Creates a named setting with the supplied parameter value.
  ParamSetting(std::string name, const char * value)
  : name_(std::move(name)), value_(std::string(value)) {}
  /// Creates a named setting with the supplied parameter value.
  ParamSetting(std::string name, std::string value)
  : name_(std::move(name)), value_(std::move(value)) {}
  /// Creates a named setting with the supplied parameter value.
  template<typename Item>
  ParamSetting(std::string name, std::vector<Item> value)
  : name_(std::move(name)), value_(std::move(value)) {}

  /// Returns the name of the parameter to change.
  const std::string & name() const {return name_;}
  /// Returns the value the request should set.
  const Value & value() const {return value_;}

private:
  std::string name_;
  Value value_;
};

/// How a request to another component went: done, or not, with how and why (D-123).
struct AskedOutcome
{
  /// Whether the request completed successfully.
  bool done = false;
  ModeHow how = ModeHow::None;   ///< Failed, Withdrawn (it will never be made) or InProgress
  /// Text returned as the reason or response body.
  std::string why;
  std::string told;  ///< What was asked to be told: the JSON of Manager::system_view()
};

/// A request to another component, to follow: outcome() never waits, also inside a step.
class AskedRequest
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  AskedRequest() : handle_(nullptr, &crom_asked_destroy) {}

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  /// Looks at the request without waiting. An unfinished request has no outcome yet.
  std::optional<AskedOutcome> outcome()
  {
    std::int32_t phase = CROM_ASKED_PENDING, how = 0;
    char * why = nullptr;
    detail::check(crom_asked_outcome(live_(), &phase, &how, &why));
    return said(phase, how, why);
  }

  /// Waits at most `timeout` for how it went: outside a step.
  AskedOutcome wait(std::chrono::nanoseconds timeout)
  {
    std::int32_t phase = CROM_ASKED_PENDING, how = 0;
    char * why = nullptr;
    detail::check(crom_asked_wait(live_(), detail::to_ns(timeout), &phase, &how, &why, nullptr));
    return *said(phase, how, why);
  }

private:
  friend class Manager;
  explicit AskedRequest(crom_asked_t * handle)
  : handle_(handle, &crom_asked_destroy) {}

  static std::optional<AskedOutcome> said(std::int32_t phase, std::int32_t how, char * why)
  {
    std::string text;
    if (why) {
      text = why;
      crom_string_free(why);
    }
    if (phase == CROM_ASKED_PENDING) {
      return std::nullopt;
    }
    const bool done = phase == CROM_ASKED_DONE;
    return AskedOutcome{done, static_cast<ModeHow>(how), done ? "" : text, done ? text : ""};
  }

  std::unique_ptr<crom_asked_t, decltype(&crom_asked_destroy)> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_asked_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a request that was not made");
    }
    return handle_.get();
  }

};

/// Asks other components without waiting: a transition, parameters (D-123); or what the
/// system looks like (D-151). Made with
/// Component::manager() before the component runs: it has a thread of its own.
class Manager
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  Manager() : handle_(nullptr, &crom_manager_destroy) {}

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  /// Takes `node` through `transition`, never waiting.
  AskedRequest transition(const std::string & node, Transition transition)
  {
    crom_asked_t * asked = nullptr;
    detail::check(crom_manager_transition(live_(), node.c_str(), static_cast<std::int32_t>(transition), &asked));
    return AskedRequest(asked);
  }

  /// What `crom <what> --json` says of the domain (as Component::system_view()), without
  /// waiting: so a step that watches the system asks in one cycle and looks in another.
  ///
  ///     if (!asked) {asked = manager.system_view("graph");}
  ///     else if (auto view = asked->outcome()) {look_at(view->told); asked.reset();}
  AskedRequest system_view(const std::string & what, const std::optional<std::string> & argument = std::nullopt)
  {
    crom_asked_t * asked = nullptr;
    detail::check(
      crom_manager_system_view(live_(), what.c_str(), argument ? argument->c_str() : nullptr, &asked));
    return AskedRequest(asked);
  }

  /// Gives `node` the parameters in one request, never waiting: judged by it as when given
  /// any other way. `manager.set_parameters("/pilot", {{"max_speed", 0.3}})`.
  AskedRequest set_parameters(const std::string & node, const std::vector<ParamSetting> & settings)
  {
    std::vector<detail::ParamScratch> scratch(settings.size());
    std::vector<crom_param_value_t> values;
    std::vector<const char *> names;
    for (std::size_t i = 0; i < settings.size(); ++i) {
      names.push_back(settings[i].name().c_str());
      values.push_back(
        std::visit(
          [&](const auto & v) {
            return detail::ParamCodec<std::decay_t<decltype(v)>>::to_c(v, scratch[i]);
          }, settings[i].value()));
    }
    crom_asked_t * asked = nullptr;
    detail::check(
      crom_manager_set_parameters(live_(), node.c_str(), names.data(), values.data(), values.size(), &asked));
    return AskedRequest(asked);
  }

private:
  friend class Component;
  friend Manager system_manager(std::chrono::nanoseconds timeout);
  explicit Manager(crom_manager_t * handle)
  : handle_(handle, &crom_manager_destroy) {}
  std::unique_ptr<crom_manager_t, decltype(&crom_manager_destroy)> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_manager_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a manager that was not made: make it with manager() before using it");
    }
    return handle_.get();
  }

};

/// The modes of the system, for a program that manages them (D-105): made by
/// Component::modes() before the component runs. set() never waits, also inside a step;
/// names(), current(), status() and history() ask the daemon: outside a step.
class Modes
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  Modes() : handle_(nullptr, &crom_modes_destroy) {}

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  /// Takes ownership from the other object.
  Modes(Modes &&) noexcept = default;
  /// Transfers ownership from the other object.
  Modes & operator=(Modes &&) noexcept = default;

  /// The modes, from the most capable to the safest.
  std::vector<std::string> names() {return looked().first;}

  /// The mode reached last, if any.
  std::optional<std::string> current()
  {
    const auto s = looked().second;
    return s ? s->reached : std::nullopt;
  }

  /// What the daemon says, or nothing while it said nothing.
  std::optional<ModeStatus> status() {return looked().second;}

  /// The last `last` changes, oldest first.
  std::vector<ModeEvent> history(std::size_t last = 20)
  {
    crom_modes_answer_t * answer = nullptr;
    const crom_mode_event_t * events = nullptr;
    std::size_t count = 0;
    detail::check(crom_modes_history(live_(), last, &answer, &events, &count));
    const std::unique_ptr<crom_modes_answer_t, decltype(&crom_modes_answer_free)> owned(answer, &crom_modes_answer_free);
    std::vector<ModeEvent> out;
    for (std::size_t i = 0; i < count; ++i) {
      const auto & e = *CROM_AT(events, i);
      ModeEvent made;
      made.wall_ns = e.wall_ns;
      made.domain_ns = e.domain_ns;
      if (e.from) {
        made.from = std::string(e.from);
      }
      made.to = e.to;
      made.cause = e.cause;
      made.phase = e.phase;
      made.took = std::chrono::nanoseconds(e.took_ns);
      made.detail.assign(e.detail, e.detail + e.detail_count);
      out.push_back(std::move(made));
    }
    return out;
  }

  /// Asks for `mode`, never waiting: the request, to follow. `reason` (at most 256 bytes)
  /// goes into the cause of the change and `crom mode log`.
  ModeRequest set(const std::string & mode, const std::string & reason = "")
  {
    crom_mode_request_t * request = nullptr;
    detail::check(
      crom_modes_set(live_(), mode.c_str(), reason.empty() ? nullptr : reason.c_str(), &request));
    return ModeRequest(request);
  }

private:
  friend class Component;
  friend Modes system_modes(const std::optional<std::string> & machine);
  explicit Modes(crom_modes_t * handle)
  : handle_(handle, &crom_modes_destroy) {}

  std::pair<std::vector<std::string>, std::optional<ModeStatus>> looked()
  {
    crom_modes_answer_t * answer = nullptr;
    const crom_mode_status_t * s = nullptr;
    detail::check(crom_modes_status(live_(), &answer, &s));
    const std::unique_ptr<crom_modes_answer_t, decltype(&crom_modes_answer_free)> owned(answer, &crom_modes_answer_free);
    std::vector<std::string> names(s->names, s->names + s->name_count);
    std::optional<ModeStatus> said;
    if (s->number != 0 || s->asked[0] != '\0') {
      ModeStatus made;
      made.number = s->number;
      made.asked = s->asked;
      if (s->reached) {
        made.reached = std::string(s->reached);
      }
      made.phase = s->phase;
      made.cause = s->cause;
      made.missing.assign(s->missing, s->missing + s->missing_count);
      said = std::move(made);
    }
    return {std::move(names), std::move(said)};
  }

  std::unique_ptr<crom_modes_t, decltype(&crom_modes_destroy)> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_modes_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "the modes that were not made: make them with modes() before using them");
    }
    return handle_.get();
  }

};

/// Asks other components of the domain of the environment without waiting, each to answer
/// within `timeout`, without being a component: for a tool, a console (D-149); what it
/// changes is audited for its actor (CROM_ACTOR). The same as Component::manager.
inline Manager system_manager(std::chrono::nanoseconds timeout = std::chrono::seconds(5))
{
  crom_manager_t * handle = nullptr;
  detail::check(crom_manager_create(nullptr, detail::to_ns(timeout), &handle));
  return Manager(handle);
}

/// The modes of the domain of the environment, without being a component (D-149); a change
/// is asked in the name of the actor (CROM_ACTOR). The same as Component::modes.
inline Modes system_modes(const std::optional<std::string> & machine = std::nullopt)
{
  crom_modes_t * handle = nullptr;
  detail::check(crom_modes_create(nullptr, machine ? machine->c_str() : nullptr, &handle));
  return Modes(handle);
}

/// says so.
class Tf
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  Tf() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(Tf)

  /// Takes ownership from the other object.
  Tf(Tf &&) noexcept = default;
  /// Transfers ownership from the other object.
  Tf & operator=(Tf &&) noexcept = default;

  /// What takes data in `source` to `target` at an instant (nanoseconds since the Unix
  /// epoch), or nothing if it is not known: why() then says what is missing.
  std::optional<StampedTransform> at(const std::string & target, const std::string & source, Time when)
  {
    crom_stamped_transform_t found{};
    return looked_up(crom_tf_at(live_(), target.c_str(), source.c_str(), when.nanoseconds(), &found), found);
  }

  /// The latest transform there is between two frames.
  std::optional<StampedTransform> latest(const std::string & target, const std::string & source)
  {
    crom_stamped_transform_t found{};
    return looked_up(crom_tf_latest(live_(), target.c_str(), source.c_str(), &found), found);
  }

  /// `source` at one instant to `target` at another, through a frame that does not move
  /// meanwhile: where something seen then is now.
  std::optional<StampedTransform> at_through(
    const std::string & target, Time target_at, const std::string & source, Time source_at,
    const std::string & fixed)
  {
    crom_stamped_transform_t found{};
    return looked_up(
      crom_tf_at_through(
        live_(), target.c_str(), target_at.nanoseconds(), source.c_str(), source_at.nanoseconds(),
        fixed.c_str(), &found),
      found);
  }

  /// A stamped geometry_msgs message of CROM in frame `target`, or nothing (why() says why),
  /// as tf2's Buffer::transform: by the transform at the instant of its header (zero: the
  /// latest), never waiting. The copy says `target` and the instant of that transform.
  /// PointStamped, Vector3Stamped (only turned), QuaternionStamped, PoseStamped,
  /// TransformStamped, WrenchStamped and PoseWithCovarianceStamped (its covariance turned).
  template<class M>
  std::optional<M> transform(const M & stamped, const std::string & target)
  {
    const auto found = at(target, stamped.header.frame_id, Time::from_msg(stamped.header.stamp));
    if (!found) {
      return std::nullopt;
    }
    M out = stamped;
    auto & part = detail::moving_part(out);
    part = detail::moved(found->transform, part);
    out.header.frame_id = target;
    out.header.stamp = found->stamp.template to_msg<std::decay_t<decltype(stamped.header.stamp)>>();
    return out;
  }

  /// How fast `tracking` moves with respect to `observation` at `time` (zero: the latest),
  /// measured over `averaging`, as tf2's lookupVelocity: the velocity of the origin of
  /// `tracking`, and its angular velocity, in `observation`. Nothing if it cannot be told:
  /// why() says why.
  std::optional<Velocity> lookup_velocity(
    const std::string & tracking, const std::string & observation, Time time,
    std::chrono::nanoseconds averaging)
  {
    return velocity(tracking, observation, nullptr, {0.0, 0.0, 0.0}, nullptr, time, averaging);
  }

  /// Like lookup_velocity(), of the point `point` of `point_frame` that moves with
  /// `tracking`, in `reference` (the arguments of tf2's).
  std::optional<Velocity> lookup_velocity(
    const std::string & tracking, const std::string & observation, const std::string & reference,
    const std::array<double, 3> & point, const std::string & point_frame, Time time,
    std::chrono::nanoseconds averaging)
  {
    return velocity(tracking, observation, &reference, point, &point_frame, time, averaging);
  }

  /// Tells this buffer, and nobody else, where `child` is with respect to `parent` at an
  /// instant: what a component knows before it comes back on `/tf`. Returns whether it
  /// was kept: a transform that makes no sense, or older than what is kept, is not.
  bool set(const std::string & parent, const std::string & child, Time stamp, const Transform & transform)
  {
    return told(parent, child, stamp, transform, false);
  }

  /// Like set(), for a transform that holds at every instant.
  bool set_static(const std::string & parent, const std::string & child, const Transform & transform)
  {
    return told(parent, child, Time(), transform, true);
  }

  /// Why the last lookup of this thread gave nothing; empty if it gave a transform.
  const std::string & why() const {return why_();}

  /// Takes in the transforms that arrived. run() does it when each cycle begins: this is
  /// for a program with a chain of its own.
  void update() {detail::check(crom_tf_update(live_()));}

  /// How far ahead of the latest transform a lookup is still answered at least (50 ms);
  /// further when the frames are told more slowly (1.5 times their usual interval). Zero
  /// turns it off: a lookup ahead of what is known then gives nothing, as in tf2.
  void set_future_extrapolation(std::chrono::nanoseconds ahead)
  {
    detail::check(crom_tf_set_future_extrapolation(live_(), ahead.count()));
  }

  /// The stretch of the past the speed of the frames is measured over (50 ms).
  void set_extrapolation_window(std::chrono::nanoseconds window)
  {
    detail::check(crom_tf_set_extrapolation_window(live_(), window.count()));
  }

  /// How long transforms are kept (10 s).
  void set_cache(std::chrono::nanoseconds cache) {detail::check(crom_tf_set_cache(live_(), cache.count()));}

private:
  friend class Component;
  explicit Tf(crom_tf_t * handle)
  : handle_(handle) {}

  bool told(
    const std::string & parent, const std::string & child, Time stamp, const Transform & transform,
    bool fixed)
  {
    const crom_transform_t c = transform.to_c();
    bool taken = false;
    detail::check(crom_tf_set(live_(), parent.c_str(), child.c_str(), stamp.nanoseconds(), &c, fixed, &taken));
    return taken;
  }

  std::optional<Velocity> velocity(
    const std::string & tracking, const std::string & observation, const std::string * reference,
    const std::array<double, 3> & point, const std::string * point_frame, Time time,
    std::chrono::nanoseconds averaging)
  {
    crom_velocity_t found{};
    const crom_status_t status = crom_tf_velocity(
      live_(), tracking.c_str(), observation.c_str(), reference ? reference->c_str() : nullptr,
      crom_vector3_t{point[0], point[1], point[2]}, point_frame ? point_frame->c_str() : nullptr,
      time.nanoseconds(), averaging.count(), &found);
    if (status == CROM_ERR_TRANSFORM) {
      why_() = crom_last_error();
      return std::nullopt;
    }
    detail::check(status);
    why_().clear();
    return Velocity{{found.linear.x, found.linear.y, found.linear.z},
      {found.angular.x, found.angular.y, found.angular.z}, Time::from_nanoseconds(found.stamp_ns)};
  }

  std::optional<StampedTransform> looked_up(crom_status_t status, const crom_stamped_transform_t & found)
  {
    if (status == CROM_ERR_TRANSFORM) {
      why_() = crom_last_error();
      return std::nullopt;
    }
    detail::check(status);
    why_().clear();
    return StampedTransform{Transform::from_c(found.transform), Time::from_nanoseconds(found.stamp_ns), found.extrapolated};
  }

  // Why the last lookup of this thread gave nothing: the activities that share a buffer
  // look up from their own threads.
  static std::string & why_()
  {
    static thread_local std::string why;
    return why;
  }

  std::unique_ptr<crom_tf_t, detail::TfDeleter> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_tf_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a buffer of transforms that was not made: make it with tf() before using it");
    }
    return handle_.get();
  }

};

/// Tells where frames are: on /tf the ones that move, on /tf_static the ones that do not.
///
///   auto tf = component.tf_broadcaster();
///   tf.send_static("base_link", "laser", crom::Transform::from_translation(0.2, 0.0, 0.3));
///   // In the step:
///   tf.send("odom", "base_link", cycle.now(), crom::Transform::from_xy_yaw(x, y, yaw));
class TfBroadcaster
{
public:
  /// Not connected yet (D-160): a member declared empty and given its port later, by
  /// assignment. Used before that, it throws, saying how to connect it.
  TfBroadcaster() = default;

  /// Whether it is connected (D-160).
  bool connected() const {return handle_ != nullptr;}
  /// Whether the object holds a valid handle.
  explicit operator bool() const {return connected();}

  CROM_SMART_PTR_DEFINITIONS(TfBroadcaster)

  /// Takes ownership from the other object.
  TfBroadcaster(TfBroadcaster &&) noexcept = default;
  /// Transfers ownership from the other object.
  TfBroadcaster & operator=(TfBroadcaster &&) noexcept = default;

  /// Tells where `child` is with respect to `parent` at an instant.
  void send(
    const std::string & parent, const std::string & child, Time stamp, const Transform & transform)
  {
    const crom_transform_t c = transform.to_c();
    detail::check(crom_tf_send(live_(), parent.c_str(), child.c_str(), stamp.nanoseconds(), &c));
  }

  /// Tells it for good: a transform that holds at every instant, and that whoever
  /// arrives later still gets.
  void send_static(const std::string & parent, const std::string & child, const Transform & transform)
  {
    const crom_transform_t c = transform.to_c();
    detail::check(crom_tf_send_static(live_(), parent.c_str(), child.c_str(), &c));
  }

private:
  friend class Component;
  explicit TfBroadcaster(crom_tf_broadcaster_t * handle)
  : handle_(handle) {}

  std::unique_ptr<crom_tf_broadcaster_t, detail::TfBroadcasterDeleter> handle_;
  // Its handle, or what to do when it is not connected (D-160).
  crom_tf_broadcaster_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a broadcaster of transforms that was not made: make it with tf_broadcaster() before using it");
    }
    return handle_.get();
  }

};

/// A component. It appears on the ROS graph as a node with this name.
class Component
{
public:
  CROM_SMART_PTR_DEFINITIONS(Component)

  /// A component in the domain given by the environment (ROS_DOMAIN_ID, CROM_SHM_DIR).
  explicit Component(const std::string & name, const std::string & node_namespace = "/")
  {
    check_library();
    crom_component_t * handle = nullptr;
    detail::check(crom_component_create(name.c_str(), node_namespace.c_str(), &handle));
    handle_.reset(handle);
    give_own_code();
  }

  /// A component in domain `domain_id`, with its shared memory in `shm_dir` (empty for the
  /// default directory of the domain).
  Component(
    const std::string & name, const std::string & node_namespace, std::uint32_t domain_id,
    const std::string & shm_dir)
  {
    check_library();
    crom_component_t * handle = nullptr;
    detail::check(
      crom_component_create_in(
        name.c_str(), node_namespace.c_str(), domain_id, shm_dir.empty() ? nullptr : shm_dir.c_str(),
        &handle));
    handle_.reset(handle);
    give_own_code();
  }

  /// A component that takes its remappings and its parameters from `arguments` (the first
  /// one the name of the program, as in argv) instead of from the command line of the
  /// process: `{"prog", "--ros-args", "-p", "max_speed:=0.5"}`.
  Component(const std::string & name, const std::string & node_namespace, const std::vector<std::string> & arguments)
  {
    check_library();
    std::vector<const char *> pointers;
    for (const auto & argument : arguments) {
      pointers.push_back(argument.c_str());
    }
    crom_component_t * handle = nullptr;
    detail::check(
      crom_component_create_with(name.c_str(), node_namespace.c_str(), pointers.data(), pointers.size(), &handle));
    handle_.reset(handle);
    give_own_code();
  }

  /// A component stays where it was made (D-179): its activities, its chains and its run
  /// know it by its place, so it is never copied nor moved. Several of them, kept by the
  /// program, go to crom::run() as references: `std::vector<crom::Runnable>`.
  Component(const Component &) = delete;
  /// Not moved: see above.
  Component(Component &&) = delete;
  /// Not assigned: see above.
  Component & operator=(const Component &) = delete;
  /// Not assigned: see above.
  Component & operator=(Component &&) = delete;

  /// Releases the component. Existing inputs and outputs keep their handles.
  virtual ~Component()
  {
    // Out of its group before its code for the transitions goes.
    handle_.reset();
  }

  /// The step of a component written as a class (D-157): what its schedule (schedule()),
  /// run(schedule) and Chain::add(component) call in each cycle. Override it:
  ///
  ///     class Motor : public crom::Component
  ///     {
  ///     public:
  ///       Motor() : crom::Component("motor") {}
  ///       void step(crom::Cycle & cycle) override {...}
  ///     };
  ///
  /// One that is not overridden throws when it is called: there is no step to run.
  virtual void step(Cycle &)
  {
    throw Error(Status::Argument, "component '" + name() + "' has no step: override step(), or give run() one");
  }

  /// The code of a component written as a class for the transitions of its life cycle,
  /// as on_transition in run(): whether it accepts `transition`. By default, it accepts.
  virtual bool on_transition(Transition) {return true;}

  /// Makes the life cycle of `leader` the life cycle of this component too: several
  /// components of one process that are configured, activated and shut down as one.
  ///
  /// From then on every cycle of this component follows where the main cycles of the
  /// leader take it: their steps run while the leader is active, and they end when it is
  /// shut down. Call it before the component has any cycle.
  void follow(Component & leader)
  {
    detail::check(crom_component_follow(handle_.get(), leader.handle_.get()));
  }

  /// Like follow(), with code of this component for the transitions of the group:
  /// `on_transition(crom::Transition)` returns whether it accepts each one. An exception
  /// is a failure, not a refusal: the transition is not made, the group goes through the
  /// error processing of ROS 2 (Transition::Error) and the run of the leader ends with that
  /// error.
  ///
  /// Going up (configure, activate) the leader makes it first and then its followers, in
  /// the order they followed; if one refuses, those that made it are taken back (cleanup,
  /// deactivate) in reverse order and nobody changes state. Going down (deactivate,
  /// cleanup, shutdown) the group stops starting steps and waits for those in progress,
  /// in every thread; then the followers make it in reverse order and the leader last,
  /// and the group goes down whoever refuses. The code runs in the thread that makes the
  /// transition, never during a step of the group. It must not follow, nor destroy,
  /// components of the group. Before the leader makes any transition.
  template<typename OnTransition>
  void follow(Component & leader, OnTransition && on_transition)
  {
    auto hook = std::make_unique<detail::TransitionCode>(std::forward<OnTransition>(on_transition));
    detail::check(
      crom_component_follow_with(
        handle_.get(), leader.handle_.get(), &detail::TransitionCode::call, hook.get()));
    on_transition_ = std::move(hook);
  }

  /// Makes a transition of the life cycle by hand, with `on_transition(crom::Transition)`
  /// as the code of this component and that of its followers, as its main cycles would
  /// (see follow()): before run() (which then goes on from where they left it), for
  /// programs without cycles, and for tests. Whether it was made: not if it does not start
  /// from the state the group is in, nor if it is refused going up. An error if this
  /// component follows another, or while a run drives its group, but inside when_quiet()
  /// and in_quiet().
  template<typename OnTransition>
  bool transition(Transition transition, OnTransition && on_transition)
  {
    detail::TransitionCode code(std::forward<OnTransition>(on_transition));
    bool made = false;
    const crom_status_t status = crom_component_transition(
      handle_.get(), static_cast<std::int32_t>(transition), &detail::TransitionCode::call, &code, &made);
    // What the code threw leaves as it was thrown; then what the core says.
    code.rethrow();
    detail::check(status);
    return made;
  }

  /// transition() with the code of the component: what set_on_transition() gave, or the
  /// on_transition() of its class, which the core holds and calls also during a run (inside
  /// when_quiet()); without any, it is simply made.
  bool transition(Transition transition)
  {
    bool made = false;
    const crom_status_t status = crom_component_transition(
      handle_.get(), static_cast<std::int32_t>(transition), nullptr, nullptr, &made);
    // What its code threw leaves as it was thrown; then what the core says.
    if (auto thrown = own_code_->take()) {
      std::rethrow_exception(thrown);
    }
    detail::check(status);
    return made;
  }

  /// Leaves `work` to be done between cycles, with no step in progress in any cycle of the
  /// component or of its group (D-147). Never waits: it can be asked in a step. The thread
  /// that drives the life cycle does it a moment later, in the order it was asked.
  ///
  /// Inside, transition() makes the transitions of the group and parameters can be set, so
  /// a program configures itself again without ending its run. What is asked from outside
  /// meanwhile (`crom lifecycle set`) waits for it, and nothing is lost. An exception of
  /// `work` ends the run, which says it. Work still waiting when the run ends is dropped.
  ///
  ///     component.when_quiet([&] {
  ///       component.transition(crom::Transition::Deactivate);
  ///       max_speed.set(0.5);
  ///       component.transition(crom::Transition::Activate);
  ///     });
  void when_quiet(std::function<void()> work)
  {
    auto kept = std::make_unique<std::function<void()>>(std::move(work));
    if (!*kept) {
      throw Error(Status::Argument, "work with no code");
    }
    detail::check(
      crom_component_when_quiet(
        handle_.get(),
        [](void * context) noexcept -> crom_status_t {
          try {
            (*static_cast<std::function<void()> *>(context))();
            return CROM_OK;
          } catch (...) {
            detail::fail_transition();
            return CROM_ERR_INTERNAL;
          }
        },
        [](void * context) noexcept {delete static_cast<std::function<void()> *>(context);},
        kept.get()));
    // It is the core's now: it frees it when it is done, or dropped.
    kept.release();
  }

  /// Does `work` as when_quiet() does and waits for it (D-180): what it returns, or what it
  /// throws. It is code of the transitions of this component: it uses every guarded state its
  /// activities use, active or inactive. While no run drives the group it runs at once in
  /// this thread, and so it does in code for the transitions of the group, which holds it. A
  /// crom::Error: Status::Closed if the run ends before it ran, Status::Unanswered if it did
  /// not start within `timeout` (then it never runs; begun, it is waited for to its end),
  /// Status::Activity from a step of the group, Status::WouldBlock from another step or from
  /// the thread that does the work of the group, busy elsewhere (it could never start):
  /// there use when_quiet().
  ///
  ///     auto pose = robot.in_quiet([&] {return state.with([](auto & s) {return s.pose;});}, 1s);
  template<typename Work>
  std::invoke_result_t<Work &> in_quiet(Work && work, std::chrono::nanoseconds timeout)
  {
    using R = std::invoke_result_t<Work &>;
    // What the work gave, kept here: the core never calls it once this returns.
    struct Call
    {
      Work & work;
      std::conditional_t<std::is_void_v<R>, bool, std::optional<R>> result{};
      std::exception_ptr thrown;
    } call{work, {}, {}};
    const crom_status_t status = crom_component_in_quiet(
      handle_.get(),
      [](void * context) noexcept -> crom_status_t {
        auto & call = *static_cast<Call *>(context);
        try {
          if constexpr (std::is_void_v<R>) {
            call.work();
          } else {
            call.result.emplace(call.work());
          }
          return CROM_OK;
        } catch (...) {
          call.thrown = std::current_exception();
          return CROM_ERR_INTERNAL;
        }
      },
      &call, timeout.count());
    // What the work threw leaves as it was thrown; then what the core says.
    if (call.thrown) {
      std::rethrow_exception(call.thrown);
    }
    detail::check(status);
    if constexpr (!std::is_void_v<R>) {
      return std::move(*call.result);
    }
  }

  /// Name of the component, as it is once its arguments are applied.
  std::string name() const {return crom_component_name(handle_.get());}

private:
  // What an error says of it (D-179).
  static std::string whose(const std::string & name) {return "component '" + name + "'";}

public:

  /// Namespace of the component.
  std::string node_namespace() const {return crom_component_namespace(handle_.get());}
  /// How many times the system reached another mode (D-121): to see, outside a cycle,
  /// whether it moved since an earlier look. A step reads cycle.mode_changed().
  std::uint32_t mode_epoch() const {return crom_component_mode_epoch(handle_.get());}

  /// Where the component is in its life: what its main cycles last made of it (or those of
  /// the component it follows). Unconfigured before they start.
  State state()
  {
    std::int32_t now = 0;
    detail::check(crom_component_state(handle_.get(), &now));
    return static_cast<State>(now);
  }

  /// Connects to a topic for reading. The topic does not need to exist yet: get() returns
  /// null until someone writes it.
  ///
  /// @tparam T A CROM message type, or a ROS message type with its CROM conversion.
  /// @param topic Topic name resolved in the component's namespace.
  /// @param options Overrides the core's connection options.
  /// @return The input handle.
  /// @throws Error If the topic name is invalid or the existing topic type differs.
  template<typename T>
  In<T> connect_in(const std::string & topic, const Options & options = Options())
  {
    static_assert(
      detail::Carried<T>::value,
      "a port carries a message of CROM, or one of ROS 2 (rosidl) with its conversion: "
      "#include \"crom/ros/<package>/msg/<name>.hpp\"");
    const crom_options_t c = detail::to_c(options);
    crom_in_t * handle = nullptr;
    detail::check(crom_connect_in(handle_.get(), topic.c_str(), detail::Wire<T>::type::TYPE, &c, &handle));
    return In<T>(handle);
  }

  /// Connects to a topic for reading by the name of its type (`"nav_msgs/msg/Odometry"`):
  /// its messages come as CDR bytes. The type must be installed (its definition is read).
  GenericIn connect_in_generic(const std::string & topic, const std::string & type, const Options & options = Options())
  {
    const crom_options_t c = detail::to_c(options);
    crom_in_t * handle = nullptr;
    detail::check(crom_connect_in(handle_.get(), topic.c_str(), type.c_str(), &c, &handle));
    return GenericIn(handle, type);
  }

  /// Connects to a topic for writing by the name of its type: what it publishes are CDR
  /// bytes. A topic admits several writers, of this component too.
  GenericOut connect_out_generic(
    const std::string & topic, const std::string & type, const Options & options = Options())
  {
    const crom_options_t c = detail::to_c(options);
    crom_out_t * handle = nullptr;
    detail::check(crom_connect_out(handle_.get(), topic.c_str(), type.c_str(), &c, &handle));
    return GenericOut(handle, type);
  }

  /// Connects to a topic for writing. A topic admits several writers.
  ///
  /// @tparam T A CROM message type, or a ROS message type with its CROM conversion.
  /// @param topic Topic name resolved in the component's namespace.
  /// @param options Settings for capacity, retained history and other connection behavior.
  /// @return The output handle for this writer.
  /// @throws Error If the topic name is invalid, the existing type differs, or the output cannot be created.
  template<typename T>
  Out<T> connect_out(const std::string & topic, const Options & options = Options())
  {
    static_assert(
      detail::Carried<T>::value,
      "a port carries a message of CROM, or one of ROS 2 (rosidl) with its conversion: "
      "#include \"crom/ros/<package>/msg/<name>.hpp\"");
    const crom_options_t c = detail::to_c(options);
    crom_out_t * handle = nullptr;
    detail::check(crom_connect_out(handle_.get(), topic.c_str(), detail::Wire<T>::type::TYPE, &c, &handle));
    return Out<T>(handle);
  }

  /// Declares a parameter with the value it has unless one is given from outside (on
  /// the command line: `--ros-args -p name:=value`). The default fixes its type; a
  /// value that breaks what `options` says is refused, at the start or later.
  template<typename T>
  Param<T> param(const std::string & name, const T & default_value, const ParamOptions & options = {})
  {
    detail::ParamScratch scratch;
    const crom_param_value_t value = detail::ParamCodec<T>::to_c(default_value, scratch);
    crom_param_options_t c = CROM_PARAM_OPTIONS_INIT;
    c.description = options.description.c_str();
    c.read_only = options.read_only ? 1 : 0;
    c.has_range = options.range ? 1 : 0;
    c.required = options.required ? 1 : 0;
    c.min = options.range ? options.range->first : 0.0;
    c.max = options.range ? options.range->second : 0.0;
    crom_param_t * handle = nullptr;
    detail::check(crom_param_declare(handle_.get(), name.c_str(), &value, &c, &handle));
    return Param<T>(handle);
  }

  /// A whole number, and text, written the short way.
  Param<std::int64_t> param(const std::string & name, int default_value, const ParamOptions & options = {})
  {
    return param<std::int64_t>(name, default_value, options);
  }
  /// Declares a typed parameter with a default and additional parameter options.
  Param<std::string> param(
    const std::string & name, const char * default_value, const ParamOptions & options = {})
  {
    return param<std::string>(name, std::string(default_value), options);
  }

  /// Whether a value for this parameter was given from outside when the program started
  /// (`-p name:=value` or a parameter file), declared or not.
  bool param_given(const std::string & name)
  {
    bool given = false;
    detail::check(crom_param_given(handle_.get(), name.c_str(), &given));
    return given;
  }

  /// The names of the parameters declared so far, in order (D-146).
  std::vector<std::string> param_names()
  {
    char * listed = nullptr;
    detail::check(crom_component_parameter_names(handle_.get(), &listed));
    const std::string text(listed);
    crom_string_free(listed);
    std::vector<std::string> names;
    for (std::size_t from = 0; from < text.size(); ) {
      const std::size_t end = std::min(text.find('\n', from), text.size());
      names.push_back(text.substr(from, end - from));
      from = end + 1;
    }
    return names;
  }

  /// Every parameter declared so far with its value now, by name: the whole configuration
  /// of the component, to show it, save it or sign it (D-146).
  ///
  ///   for (const auto & [name, value] : component.param_values()) { ... std::visit ... }
  std::map<std::string, ParamValue> param_values()
  {
    std::map<std::string, ParamValue> values;
    for (const auto & name : param_names()) {
      crom_param_t * found = nullptr;
      detail::check(crom_param_find(handle_.get(), name.c_str(), &found));
      const std::unique_ptr<crom_param_t, detail::ParamDeleter> owned(found);
      crom_param_value_t value{};
      detail::check(crom_param_get(found, &value));
      values.emplace(name, detail::param_any(value));
    }
    return values;
  }

  /// From now on no parameter of this component changes, from outside or from inside:
  /// every change is refused, and `reason` says why. What a system whose configuration was
  /// checked does before it moves (D-146). They are still read, and new ones declared.
  void freeze_parameters(const std::string & reason)
  {
    detail::check(crom_component_freeze_parameters(handle_.get(), reason.c_str()));
  }

  /// The parameters of this component change again.
  void unfreeze_parameters() {detail::check(crom_component_freeze_parameters(handle_.get(), nullptr));}

  /// Answers what was asked about the parameters of this component from outside, and
  /// applies the changes asked for. run() does it between steps; a component that runs
  /// a loop of its own calls it there.
  void serve_parameters() {detail::check(crom_component_serve_parameters(handle_.get()));}

  /// What time it is by the clock of the domain: the clock of the system, or what a
  /// simulator or a recording that is played back say. Inside a step, Cycle::now() is the
  /// one to use: it is the same for the whole step.
  Time now()
  {
    std::int64_t now = 0;
    detail::check(crom_now_ns(handle_.get(), &now));
    return Time::from_nanoseconds(now);
  }

  /// The transforms between frames, to ask where things are. See Tf.
  /// The modes of the system, to see, follow and change them (D-105): of `machine` if
  /// given, otherwise of this machine or of the only one that has them. Made before the
  /// component runs: it has a thread of its own, which sends what is asked inside a step.
  Modes modes(const std::optional<std::string> & machine = std::nullopt)
  {
    crom_modes_t * handle = nullptr;
    detail::check(crom_modes_create(handle_.get(), machine ? machine->c_str() : nullptr, &handle));
    return Modes(handle);
  }

  /// The live component `node` of its domain: its life cycle and its cycles (D-123).
  /// Outside a step; crom::Status::Argument if no such component runs here.
  ComponentView observe(const std::string & node) const
  {
    crom_observed_t * answer = nullptr;
    const crom_component_view_t * v = nullptr;
    detail::check(crom_observe_component(handle_.get(), node.c_str(), &answer, &v));
    std::unique_ptr<crom_observed_t, decltype(&crom_observed_free)> owned(answer, &crom_observed_free);
    ComponentView out;
    out.node = v->node;
    if (v->state != 0) {out.state = static_cast<State>(v->state);}
    out.cause = v->cause;
    if (v->stuck_ns >= 0) {out.stuck = std::chrono::nanoseconds(v->stuck_ns);}
    out.pid = v->pid;
    for (std::size_t i = 0; i < v->cycle_count; ++i) {
      const crom_cycle_view_t & c = *CROM_AT(v->cycles, i);
      using ns = std::chrono::nanoseconds;
      out.cycles.push_back(
        CycleView{c.name, c.role, ns(c.period_ns), ns(c.deadline_ns), c.cycle, c.steps, c.held, c.deadline_misses,
          c.skipped, ns(c.last_step_ns), ns(c.max_step_ns), ns(c.max_late_ns), c.rt_priority, c.lock_waits,
          ns(c.lock_max_wait_ns), ns(c.lock_max_hold_ns), c.withheld});
    }
    return out;
  }

  /// What `crom <what> --json` says of its domain, as the same JSON text (D-125): "ps",
  /// "graph", "topic list", "topic info" (of the topic `argument`), "clock",
  /// "lifecycle list", "lifecycle get" (of the component `argument`), "node list",
  /// "service list", "action list" (with `origin`: crom or ros2), "mode", "mode log", "audit"
  /// and "blackbox" (how far back in `argument`), "blackbox incidents", "blackbox show" (an
  /// incident), "trace stats" and "trace spans" (how long to follow). "param describe" asks the node: Manager::system_view. The other machines of
  /// the domain are asked: outside a step.
  std::string system_view(const std::string & what, const std::optional<std::string> & argument = std::nullopt) const
  {
    char * json = nullptr;
    detail::check(
      crom_system_view(handle_.get(), what.c_str(), argument ? argument->c_str() : nullptr, &json));
    std::string said(json);
    crom_string_free(json);
    return said;
  }

  /// `crom top --json` of its domain, look after look (D-125).
  SystemWatch system_watch() const
  {
    crom_system_watch_t * handle = nullptr;
    detail::check(crom_system_watch_create(handle_.get(), &handle));
    return SystemWatch(handle);
  }

  /// A topic looked at again and again without subscribing (D-123).
  TopicWatch topic_watch(const std::string & topic) const
  {
    crom_topic_watch_t * handle = nullptr;
    detail::check(crom_topic_watch_create(handle_.get(), topic.c_str(), &handle));
    return TopicWatch(handle);
  }

  /// Asks other components without waiting, each to answer within `timeout` (D-123). Made
  /// before the component runs: it has a thread of its own.
  Manager manager(std::chrono::nanoseconds timeout = std::chrono::seconds(5)) const
  {
    crom_manager_t * handle = nullptr;
    detail::check(crom_manager_create(handle_.get(), detail::to_ns(timeout), &handle));
    return Manager(handle);
  }

  /// Creates a transform buffer for this component and its cycle.
  Tf tf()
  {
    crom_tf_t * handle = nullptr;
    detail::check(crom_tf_create(handle_.get(), &handle));
    return Tf(handle);
  }

  /// The transforms as the cycles of this component with that name see them (an activity
  /// with that name, or chain steps with that cycle()): they keep the picture up to date,
  /// and it holds still during their steps.
  Tf tf(const std::string & cycle)
  {
    crom_tf_t * handle = nullptr;
    detail::check(crom_tf_create_for(handle_.get(), cycle.c_str(), &handle));
    return Tf(handle);
  }

  /// What tells where frames are. See TfBroadcaster. Its outputs take `options`: capacity,
  /// fixed, readers, local, integrity, valid_for; depth and durability are those of TF. Fixed,
  /// a real-time reader of /tf reads it wait-free (D-177).
  TfBroadcaster tf_broadcaster(const Options & options = Options())
  {
    const crom_options_t c_options = detail::to_c(options);
    crom_tf_broadcaster_t * handle = nullptr;
    detail::check(crom_tf_broadcaster_create_with(handle_.get(), &c_options, &handle));
    return TfBroadcaster(handle);
  }

  /// Serves an action, one goal at a time. `A` is a generated action type.
  template<typename A>
  ActionServer<A> serve_action(const std::string & name, const Options & options = Options())
  {
    const crom_options_t c = detail::to_c(options);
    crom_action_server_t * handle = nullptr;
    detail::check(crom_serve_action(handle_.get(), name.c_str(), A::TYPE, &c, &handle));
    return ActionServer<A>(handle);
  }

  /// Serves an action, several goals at once. `A` is a generated action type.
  template<typename A>
  GoalsServer<A> serve_action_goals(const std::string & name, const Options & options = Options())
  {
    const crom_options_t c = detail::to_c(options);
    crom_goals_server_t * handle = nullptr;
    detail::check(crom_serve_action_goals(handle_.get(), name.c_str(), A::TYPE, &c, &handle));
    return GoalsServer<A>(handle);
  }

  /// Asks an action. It does not need to be served yet.
  template<typename A>
  ActionClient<A> action_client(const std::string & name, const Options & options = Options())
  {
    const crom_options_t c = detail::to_c(options);
    crom_action_client_t * handle = nullptr;
    detail::check(crom_action_client_create(handle_.get(), name.c_str(), A::TYPE, &c, &handle));
    return ActionClient<A>(handle);
  }

  /// Serves a service: the requests of every client arrive here. `S` is a generated
  /// service type; the capacity of `options` is the largest request and the largest
  /// response. A server does not get what was asked before it started.
  template<typename S>
  Server<S> serve(const std::string & name, const Options & options = Options())
  {
    const crom_options_t c = detail::to_c(options);
    crom_server_t * handle = nullptr;
    detail::check(crom_serve(handle_.get(), name.c_str(), S::TYPE, &c, &handle));
    return Server<S>(handle);
  }

  /// Makes requests to a service. The service does not need to be served yet.
  template<typename S>
  Client<S> client(const std::string & name, const Options & options = Options())
  {
    const crom_options_t c = detail::to_c(options);
    crom_client_t * handle = nullptr;
    detail::check(crom_client_create(handle_.get(), name.c_str(), S::TYPE, &c, &handle));
    return Client<S>(handle);
  }

  /// Says something for people: on the standard error of the program, in the format of
  /// ROS 2, and on /rosout. Logging does not fail for lack of /rosout. In a step, also a
  /// real-time one, it never waits, allocates nothing and makes no system call: the line goes
  /// into the queue of the console, which a thread of CROM writes (D-186). In a step, say
  /// things with it: never with std::cout, std::cerr or printf, which wait for the console and
  /// allocate.
  void log(Level level, std::string_view message)
  {
    detail::check(crom_log_n(handle_.get(), static_cast<std::int32_t>(level), message.data(), message.size()));
  }
  /// Writes a debug message, using the supplied format and arguments when present.
  void debug(std::string_view message) {log(Level::Debug, message);}
  /// Writes an informational message, using the supplied format and arguments when present.
  void info(std::string_view message) {log(Level::Info, message);}
  /// Writes a warning, using the supplied format and arguments when present.
  void warn(std::string_view message) {log(Level::Warn, message);}
  /// Writes an error message, using the supplied format and arguments when present.
  void error(std::string_view message) {log(Level::Error, message);}
  /// Writes a fatal-severity message, using the supplied format and arguments when present.
  void fatal(std::string_view message) {log(Level::Fatal, message);}

  /// The same with a format, as printf takes it: `component.warn("%d of %zu left", n, size)`.
  /// Text goes as `const char *` (`name.c_str()`).
  /// Formatted in a buffer of its own, allocating nothing: a longer text is cut, and the
  /// console says so.
  template<typename First, typename ... Rest>
  void log(Level level, const char * format, First first, Rest ... rest)
  {
    std::array<char, detail::LOG_LINE + 1> text{};
    const std::size_t length = formatted(text, format, first, rest ...);
    log(level, std::string_view(text.data(), length));
  }
  /// Writes a debug message, using the supplied format and arguments when present.
  template<typename First, typename ... Rest>
  void debug(const char * format, First first, Rest ... rest) {log(Level::Debug, format, first, rest ...);}
  /// Writes an informational message, using the supplied format and arguments when present.
  template<typename First, typename ... Rest>
  void info(const char * format, First first, Rest ... rest) {log(Level::Info, format, first, rest ...);}
  /// Writes a warning, using the supplied format and arguments when present.
  template<typename First, typename ... Rest>
  void warn(const char * format, First first, Rest ... rest) {log(Level::Warn, format, first, rest ...);}
  /// Writes an error message, using the supplied format and arguments when present.
  template<typename First, typename ... Rest>
  void error(const char * format, First first, Rest ... rest) {log(Level::Error, format, first, rest ...);}
  /// Writes a fatal-severity message, using the supplied format and arguments when present.
  template<typename First, typename ... Rest>
  void fatal(const char * format, First first, Rest ... rest) {log(Level::Fatal, format, first, rest ...);}

  /// Leaves out the messages less serious than `level` (by default Level::Info, or what
  /// CROM_LOG_LEVEL says).
  void set_log_level(Level level)
  {
    detail::check(crom_log_set_level(handle_.get(), static_cast<std::int32_t>(level)));
  }

  /// Runs `step(crom::Cycle &)` at the rate of `schedule` until it is told to stop.
  ///
  /// Each cycle works on a picture of `inputs`: what each of them held when the cycle
  /// began is what get() gives during the whole step, whatever is published meanwhile.
  /// The first cycle starts at once and the following ones at fixed instants, without
  /// drift. An input with a freshness contract (In::set_max_age) must have a value that
  /// is recent enough, or the step does not run in that cycle: the cycle is held, and
  /// counted.
  ///
  /// The run ends when the step calls Cycle::stop(), on SIGINT or SIGTERM (the cycle in
  /// progress finishes first), after Schedule::max_cycles(), or when the step throws:
  /// the exception leaves run() once the inputs follow their topics again.
  ///
  /// It starts in the state the component says (start_in()) and runs the code it was given
  /// for its transitions (set_on_transition()), as a run of its activities does (D-161):
  /// called when the component is asked to change state (`crom lifecycle set`), it returns
  /// whether it accepts; an exception is a failure, which leaves run(). The run also ends
  /// when the component is shut down.
  template<typename Step>
  RunReport run(const Schedule & schedule, const Inputs & inputs, Step && step)
  {
    if (schedule.rate_ || !schedule.data_of_.empty() || !schedule.topics_.empty()) {
      throw Error(
        Status::Argument,
        "a step given to run() runs by its schedule and its own inputs: a rate asked of the configuration "
        "(hz_from) and waking on what it does not own are of an activity (activity(), schedule())");
    }
    if ((schedule.c_.run_flags & (CROM_RUN_ON_NEW_DATA | CROM_RUN_ON_REQUEST)) != 0) {
      // Woken by its inputs or its servers too: an activity of one step with the component's
      // name, run here (D-161, D-167), as in every language.
      Schedule with = schedule;
      // A port the schedule already names (on_new_data(scan) and Inputs(scan)) is one.
      Inputs::merge(with.ports_, inputs.refs_);
      declared_ = detail::make_activity(
        handle_.get(), whose(name()), name(), with, std::function<void(Cycle &)>(std::forward<Step>(step)), true);
      activities_.push_back(declared_);
      return run_declared(false);
    }
    crom_schedule_t own = own_schedule(schedule);
    own.managed = static_cast<bool>(transition_code_);
    return run_cycles(own, inputs, step, [this](Transition t) {return !transition_code_ || transition_code_(t);});
  }

  /// How a component written as a class runs, when it runs in one way (D-174): its step()
  /// with `schedule`, said in its constructor after its ports. It is the component's one
  /// cycle (`/name`), which drives its life cycle itself between its steps (on_transition()),
  /// and every option of a Schedule holds (rates, on_new_data(), on_request(), on(), deadlines,
  /// real time). run() runs it; crom::run(a, b, c) runs several components, each with its
  /// own schedule in its own thread. A component with activities is refused by the run: its
  /// step is then one more activity. It offers the services of a ROS 2 managed node only if
  /// `schedule` says so (Schedule::lifecycle_services()) or it does not start active.
  ///
  ///     Listener() : crom::Component("listener")
  ///     {
  ///       chatter_ = connect_in<String>("/chatter");
  ///       schedule(crom::on_new_data(chatter_));
  ///     }
  ///
  /// Keeping the Activity it returns is optional.
  Activity schedule(const Schedule & schedule);

  /// Runs the schedule this component declared (schedule()) in this thread until it ends:
  /// the step calls Cycle::stop(), SIGINT or SIGTERM, Schedule::max_cycles(), the component
  /// is shut down, or the step throws (the exception leaves run()). It starts in the state the
  /// component says (start_in()) and its transitions go to set_on_transition()'s code or to
  /// on_transition().
  RunReport run();

  /// The short form of schedule(schedule) + run() (D-174), for a program that says the rate
  /// from outside: `motor.run(crom::hz(10.0))`. `inputs` are those whose picture each cycle
  /// takes, as Schedule::inputs() says them.
  RunReport run(const Schedule & schedule, const Inputs & inputs);

  /// run() of a component written as a class that reads no inputs: `motor.run(schedule)`.
  RunReport run(const Schedule & schedule) {return run(schedule, Inputs());}

  /// run() for a component that reads no inputs: `component.run(schedule, step)` (D-136).
  template<typename Step,
    typename = std::enable_if_t<!std::is_same_v<std::decay_t<Step>, Inputs>>>
  RunReport run(const Schedule & schedule, Step && step)
  {
    return run(schedule, Inputs(), std::forward<Step>(step));
  }


  /// An activity of this component (D-161): a step, a lambda (with the cycle or without it),
  /// and when it runs, its schedule; called `name` (letters, digits and '_';
  /// `/component:name` in `crom ps`). The component keeps it, and crom::run(component) runs
  /// every activity it made, each in a thread the core makes: keeping what this returns is
  /// optional.
  ///
  ///     activity("report", crom::every(1s), [this] {inform();});
  template<typename Step, typename = std::enable_if_t<!std::is_member_function_pointer_v<std::decay_t<Step>>>>
  Activity activity(const std::string & name, const Schedule & schedule, Step && step);

  /// An activity whose step is a method of this component's class:
  /// `activity("count", crom::hz(10.0), &MyNode::count)`.
  template<typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<Component, M>>>
  Activity activity(const std::string & name, const Schedule & schedule, R (M::* method)(Cycle &));

  /// An activity whose step is a method of `object`, which must outlive the runs.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Activity activity(const std::string & name, const Schedule & schedule, O & object, R (M::* method)(Cycle &));

  /// A trigger of this component (D-161): an activity raises it in its step (its schedule
  /// says raises(trigger)) and the activities and steps of chains that run on it
  /// (Schedule::on(trigger), Stage::on(trigger)) wake at once, whatever thread they are in.
  Trigger trigger(const std::string & name);

  /// A guarded state of this component (D-98, D-161): large state its activities and the
  /// steps of chains of it share, reached only inside Guarded::with(), behind a lock with
  /// priority inheritance. A run shares it among them: no list of users.
  template<typename T>
  Guarded<T> guarded(const std::string & name, T value);

  /// This component uses `guarded` too, made by another component or by nobody (D-167): a
  /// run shares it among the activities and the steps of chains of every component of the
  /// run that uses it, so a state of several components is declared in full.
  template<typename T>
  void uses(const Guarded<T> & guarded);

  /// The state a run starts this component in: active by default. One that starts
  /// unconfigured or inactive waits to be taken further (`crom lifecycle set`), and offers
  /// the services of a ROS 2 managed node (D-157).
  void start_in(State state)
  {
    detail::check(crom_component_start_in(handle_.get(), static_cast<std::int32_t>(state)));
    start_ = static_cast<std::int32_t>(state);
  }

  /// Code for the transitions of its life cycle in a run, instead of on_transition():
  /// whether it accepts each one, called with no step of any of its activities in progress.
  void set_on_transition(std::function<bool(Transition)> code) {transition_code_ = std::move(code);}

private:
  template<typename Step, typename OnTransition>
  RunReport run_cycles(
    const crom_schedule_t & schedule, const Inputs & inputs, Step & step, OnTransition && on_transition,
    const std::string * named = nullptr)
  {
    struct Deleter
    {
      void operator()(crom_cycle_t * handle) const noexcept {crom_cycle_destroy(handle);}
    };
    // Closes the cycle also when the step throws.
    struct Closer
    {
      crom_cycle_t * cycle;
      const std::vector<crom_in_t *> & handles;
      ~Closer() {crom_cycle_end(cycle, handles.data(), handles.size());}
    };
    // Answers a transition also when the code for it throws.
    struct Answer
    {
      crom_cycle_t * cycle;
      bool accepted;
      ~Answer() {crom_cycle_transition_done(cycle, accepted);}
    };
    crom_cycle_t * created = nullptr;
    detail::check(
      named != nullptr ?
      crom_cycle_create_named(handle_.get(), named->c_str(), &schedule, &created) :
      crom_cycle_create(handle_.get(), &schedule, &created));
    const std::unique_ptr<crom_cycle_t, Deleter> cycle(created);
    const auto handles =
      inputs.inputs(named != nullptr ? "cycle '" + *named + "' of " + whose(name()) : whose(name()));
    std::exception_ptr thrown;
    for (;; ) {
      crom_tick_t tick = CROM_TICK_INIT;
      const auto begun = crom_cycle_begin(cycle.get(), handles.data(), handles.size(), &tick);
      // The run ends with the failure of a transition: its exception leaves run().
      if (begun != CROM_OK && thrown) {
        std::rethrow_exception(thrown);
      }
      detail::check(begun);
      if (tick.kind == CROM_TICK_STOP) {
        break;
      }
      if (tick.kind == CROM_TICK_STEP) {
        Closer closer{cycle.get(), handles};
        Cycle context(cycle.get(), tick);
        step(context);
      } else if (tick.kind == CROM_TICK_TRANSITION) {
        Answer answer{cycle.get(), false};
        try {
          answer.accepted = on_transition(static_cast<Transition>(tick.stop));
        } catch (...) {
          // A failure, not a refusal: the core runs the error processing, and the first one
          // leaves run() once it is over.
          if (!thrown) {
            thrown = std::current_exception();
          }
          detail::fail_transition();
        }
      }
    }
    if (thrown) {
      std::rethrow_exception(thrown);
    }
    return report_of(cycle.get());
  }

  friend class Sequence;
  friend struct detail::RunParts;
  friend class detail::EventLoop;

  static RunReport report_of(crom_cycle_t * cycle)
  {
    crom_run_report_t c = CROM_RUN_REPORT_INIT;
    detail::check(crom_cycle_report(cycle, &c));
    return report_from(c);
  }

  static RunReport report_from(const crom_run_report_t & c)
  {
    RunReport report;
    report.name.assign(c.name, ::strnlen(c.name, sizeof(c.name)));
    report.stop = static_cast<Stop>(c.stop);
    report.steps = c.steps;
    report.held = c.held;
    report.deadline_misses = c.deadline_misses;
    report.skipped = c.skipped;
    report.max_step = std::chrono::nanoseconds(c.max_step_ns);
    report.max_late = std::chrono::nanoseconds(c.max_late_ns);
    if (c.realtime_priority > 0) {
      report.realtime = c.realtime_priority;
    }
    report.budget_overruns = c.budget_overruns;
    report.allocations = c.allocations;
    report.withheld = c.withheld;
    return report;
  }

  // printf into `text`; its length, at most what fits (detail::printed).
  template<std::size_t N, typename ... Args>
  static std::size_t formatted(std::array<char, N> & text, const char * format, Args ... args)
  {
    return detail::printed(text, format, args ...);
  }

  // The header this was compiled with and the library in use must speak the same interface.
  static void check_library()
  {
    // A program built for 1.N runs with a library 1.M, M >= N (Aud-23).
    // Compared signed: a minor of 0 would make an unsigned `<` always false, which warns.
    if (crom_abi_major() != CROM_ABI_MAJOR ||
      static_cast<std::int64_t>(crom_abi_minor()) < static_cast<std::int64_t>(CROM_ABI_MINOR))
    {
      throw Error(
              Status::Internal,
              "libcrom_c implements interface " + std::to_string(crom_abi_major()) + "." +
              std::to_string(crom_abi_minor()) + ", but this program was built for interface " +
              std::to_string(CROM_ABI_MAJOR) + "." + std::to_string(CROM_ABI_MINOR));
    }
  }

  // Declared before the handle: it outlives the component's place in its group.
  std::unique_ptr<detail::TransitionCode> on_transition_;
  // The code of its transitions in a run, given and as the core calls it (D-161).
  std::function<bool(Transition)> transition_code_;
  // The state it said to start in (start_in()), for run(); 0: active.
  std::int32_t start_ = 0;

  // The schedule of run(), starting where the component says.
  // Runs the declared schedule in this thread; `overrides`: its class takes part in its
  // transitions (D-157), else they go to the code it was given.
  RunReport run_declared(bool overrides);
  crom_schedule_t own_schedule(const Schedule & schedule) const
  {
    crom_schedule_t own = schedule.c_;
    own.start_state = start_;
    return own;
  }
  // Its own code for the transitions, given to the core once: whoever makes one calls it.
  std::unique_ptr<detail::TransitionCode> own_code_ = std::make_unique<detail::TransitionCode>(
    [this](Transition t) {return transition_code_ ? transition_code_(t) : on_transition(t);});
  void give_own_code()
  {
    detail::check(crom_component_on_transition(handle_.get(), &detail::TransitionCode::call, own_code_.get()));
  }
  std::unique_ptr<crom_component_t, detail::ComponentDeleter> handle_;
  // The activities it made (D-161): each kept by the core in the component until a run
  // takes it, and no longer kept once it goes.
  std::vector<std::shared_ptr<detail::ActivityState>> activities_;
  // Its declared schedule (D-174), one of the above, until a run takes it.
  std::shared_ptr<detail::ActivityState> declared_;
};

namespace detail
{
// Whether a class derived from Component overrides step() or on_transition() (D-157):
// &C::f names Component's own when it does not.
template<typename C>
constexpr bool overrides_step = !std::is_same_v<decltype(&C::step), void (Component::*)(Cycle &)>;
// A step or code for transitions given as a callable, not as a method (D-157).
template<typename F>
constexpr bool callable_not_method = !std::is_member_function_pointer_v<std::decay_t<F>>;
template<typename C>
constexpr bool overrides_on_transition =
  !std::is_same_v<decltype(&C::on_transition), bool (Component::*)(Transition)>;
}  // namespace detail

/// What happened during the run of a Sequence.
struct ChainReport
{
  /// The sequence as a whole: why it ended, its cycles, its deadline and its lateness.
  RunReport whole;
  /// Each component, in the order it ran.
  std::vector<RunReport> stages;
};

/// A trigger of a sequence or a chain, made with their trigger(): what a stage raises in its
/// step for the stages after it to run in that same cycle, whatever their own rate says.
///
///     auto news = rt.trigger("news");
///     rt.add(sensors, crom::Inputs(scan), [&](crom::Cycle &) {if (scan.updated()) {news.raise();}})
///       .raises(news);
///     rt.add(localizer, ports, step).hz(50.0).on(news).at_most(100.0);
///
/// Only the step of a stage that declared it (Stage::raises()) raises it; a stage that
/// merely runs or publishes triggers nobody. It lasts for the cycle it is raised in.
/// Copies are the same trigger. Raising it costs one atomic write: it never waits.
class Trigger
{
public:
  /// Nothing yet (D-160): a member made later, with Component::trigger() or a chain's
  /// trigger(). Using it before throws, saying so.
  Trigger() = default;

  /// Whether it was made.
  explicit operator bool() const {return static_cast<bool>(state_);}

  /// Its name, for what is said about it.
  const std::string & name() const {return state().name;}

  /// Raises it for the cycle in progress. Only in the step of a stage that declared it
  /// with raises(): anywhere else it throws and nothing is raised.
  void raise() const
  {
    crom_trigger_t * live = state().live.load(std::memory_order_acquire);
    if (live == nullptr) {
      throw Error(
              Status::Argument,
              "trigger '" + state_->name + "': raised only in the step of a stage that declared it");
    }
    detail::check(crom_trigger_raise(live));
  }

protected:
  friend class Sequence;
  struct State
  {
    explicit State(std::string given, std::vector<std::string> watched = {})
    : name(std::move(given)), topics(std::move(watched)) {}
    ~State()
    {
      crom_trigger_destroy(made);
    }
    State(const State &) = delete;
    State & operator=(const State &) = delete;

    std::string name;
    // Of a trigger by data (D-156): its topics; none for one a step raises.
    std::vector<std::string> topics;
    // Of a trigger on inputs (D-162): the inputs whose topics it watches, now and after
    // they move; it does not own them. Changed by watch() from any thread, under the lock.
    bool on_inputs{false};
    std::vector<crom_in_t *> inputs;
    mutable std::mutex inputs_lock;
    // Of a component, between its activities and the steps of chains of it (D-161): made
    // once, by its component, and never made again.
    bool shared{false};
    // The one of the chain that runs it now; made again for each run.
    crom_trigger_t * made{nullptr};
    std::atomic<crom_trigger_t *> live{nullptr};
  };

  explicit Trigger(std::string name, std::vector<std::string> topics = {})
  : state_(std::make_shared<State>(std::move(name), std::move(topics))) {}

  // What it is; one declared empty and never made is said, not followed (D-160).
  State & state() const
  {
    if (!state_) {
      throw Error(
              Status::Argument,
              "a trigger declared and not made yet: make it with Component::trigger() or the "
              "trigger() of a chain");
    }
    return *state_;
  }

  friend class Component;
  friend class Schedule;
  // The handle of a trigger of a component: its own (D-161); throws for another.
  crom_trigger_t * shared_handle(const char * said) const
  {
    if (!state().shared) {
      throw Error(
              Status::Argument, "trigger '" + state_->name + "': " + said +
              " takes a trigger of its component (Component::trigger())");
    }
    return state_->made;
  }

  std::shared_ptr<State> state_;
};

inline Schedule & Schedule::on(const Trigger & trigger)
{
  on_.push_back(trigger.shared_handle("Schedule::on()"));
  kept_.push_back(trigger.state_);
  return *this;
}

inline Schedule & Schedule::raises(const Trigger & trigger)
{
  raises_.push_back(trigger.shared_handle("Schedule::raises()"));
  kept_.push_back(trigger.state_);
  return *this;
}

inline Schedule on(const Trigger & trigger)
{
  return detail::no_clock().on(trigger);
}

/// The most topics a trigger by data watches (D-156).
inline constexpr std::size_t kMostTopics = 64;

/// A trigger the core raises when new data comes on its topics (D-156), made with
/// Sequence::trigger(name, topics) or Chain::trigger(name, topics):
///
///     const crom::TopicTrigger data = rt.trigger("sensor_data", {"/scan", "/imu"});
///     rt.add(sensors, step).on(data).at_most(200.0);
///     // in the step:
///     if (data.has_new("/scan")) {...}
///
/// A stage that listens to it (Stage::on()) runs as soon as there is data, also between the
/// cycles of its sequence, which wakes up for it; the stages that do not listen wait for the
/// clock, whose instants stay where they were. No step raises it. In the step of a stage that
/// listens, fired() and has_new() say whether, and on which of its topics, there is data the
/// stage has not had since its last run. For data, at_most() is the most runs for data,
/// besides those of its own rate.
class TopicTrigger : public Trigger
{
public:
  /// Nothing yet (D-160): made later with the trigger(name, topics) of a chain.
  TopicTrigger() = default;

  /// Its topics, in the order given; of a trigger on inputs, those they read now (ask
  /// where the inputs are used: they are not looked at from another thread).
  std::vector<std::string> topics() const
  {
    if (!state().on_inputs) {
      return state().topics;
    }
    std::vector<std::string> now;
    const std::lock_guard<std::mutex> held(state().inputs_lock);
    for (crom_in_t * input : state().inputs) {
      now.emplace_back(crom_in_topic(input));
    }
    return now;
  }

  /// Of a trigger on inputs (trigger_on_ports()): watches these from now on instead, from
  /// any thread (D-162). For inputs made later than the trigger, as a component that makes
  /// them when it configures: given them then, other ones after a new configuration, and
  /// none (crom::Inputs()) when they go. Its chain takes their topics between its cycles.
  void watch(const Inputs & inputs) const
  {
    if (!state().on_inputs) {
      throw Error(Status::Argument, "trigger '" + state().name + "': only a trigger on inputs watches others");
    }
    const std::lock_guard<std::mutex> held(state().inputs_lock);
    crom_trigger_t * live = state().live.load(std::memory_order_acquire);
    const auto handles = inputs.inputs("trigger '" + state().name + "'");
    if (live != nullptr) {
      std::vector<const crom_in_t *> given(handles.begin(), handles.end());
      detail::check(crom_trigger_watch(live, given.data(), given.size()));
    }
    state().inputs = handles;
  }

  /// In the step of a stage that listens: whether one of its topics has data the stage has
  /// not had since its last run. Never waits.
  bool fired() const
  {
    crom_trigger_t * live = state().live.load(std::memory_order_acquire);
    bool fired = false;
    if (live != nullptr) {
      detail::check(crom_trigger_fired(live, &fired));
    }
    return fired;
  }

  /// In the step of a stage that listens: whether the topic at `index` of its list has data
  /// the stage has not had since its last run. Never waits.
  bool has_new(std::size_t index) const
  {
    crom_trigger_t * live = state().live.load(std::memory_order_acquire);
    bool has = false;
    if (live != nullptr) {
      detail::check(crom_trigger_has_new(live, index, &has));
    }
    return has;
  }

  /// The same, by the name of the topic; false for a topic that is not one of its own.
  bool has_new(const std::string & topic) const
  {
    crom_trigger_t * live = state().live.load(std::memory_order_acquire);
    bool has = false;
    if (live != nullptr) {
      detail::check(crom_trigger_has_new_topic(live, topic.c_str(), &has));
    }
    return has;
  }

  /// A step does not raise it: the core does, when its topics have new data.
  void raise() const = delete;

private:
  friend class Sequence;
  explicit TopicTrigger(std::string name, std::vector<std::string> topics)
  : Trigger(std::move(name), std::move(topics)) {}
  TopicTrigger(std::string name, std::vector<crom_in_t *> inputs)
  : Trigger(std::move(name))
  {
    state().on_inputs = true;
    state().inputs = std::move(inputs);
  }
};

/// The engine of a chain (D-161): programs write a chain, crom::Activity(name, schedule) with
/// add(), which runs on it; its Stage is what add() returns. Not for programs to use directly.
///
/// Several components of one process that run one after the other, in a fixed order, in
/// every cycle:
///
///     crom::Sequence sequence;
///     sequence.add(sensor, crom::Inputs(), [&](crom::Cycle &) {raw.set(read());});
///     sequence.add(filter, crom::Inputs(raw_in), [&](crom::Cycle &) {...});
///     sequence.add(control, crom::Inputs(filtered_in), [&](crom::Cycle &) {...}).hz(30.0);
///     const auto report = sequence.run(crom::Schedule::hz(100.0));
///
/// A component takes the picture of its inputs right before its own step, so it works on
/// what the components before it published in this very cycle. Each one keeps its own
/// freshness contracts (its step is held if they do not hold; the others still run), its
/// counters, and its line in `crom ps` and `crom trace`. The real-time scheduling and the
/// end of the run are those of the sequence, and so are the rate and the deadline unless a
/// component says otherwise (Sequence::Stage). The components and their inputs must
/// outlive the run.
class Sequence
{
public:
  CROM_SMART_PTR_DEFINITIONS(Sequence)

  /// What is particular to one component of the sequence: what add() returns.
  class Stage
  {
public:
    /// These are not the main cycles of the component but others, with this name: the
    /// same component can then be in another chain (or have activities of its own) with
    /// its main ones. See Component::activity().
    Stage & cycle(const std::string & name)
    {
      cycle_ = name;
      return *this;
    }

    /// The component runs `hz` times per second instead of in every cycle of the
    /// sequence: in the first cycle at or after each of its own instants, without drift.
    /// It cannot be more often than the sequence: run() says so.
    Stage & hz(double hz) {return every(Schedule::hz(hz).period());}

    /// Like hz(), with a rate that is asked each time the component becomes active: one
    /// that is part of its configuration, and changes when it is configured again without
    /// ending the run (D-147, Component::when_quiet()). It is called with no transition in
    /// progress and before the first step of that activation; one that cannot be ends the
    /// run. In between it costs nothing.
    ///
    ///     chain.add(planner, step).hz([&] {return planner.frequency();});
    template<typename Rate, typename = std::enable_if_t<std::is_invocable_r_v<double, Rate &>>>
    Stage & hz(Rate && rate)
    {
      rate_ = std::forward<Rate>(rate);
      period_.reset();
      return *this;
    }

    /// Like hz(), by the time between two of its cycles.
    Stage & every(std::chrono::nanoseconds period)
    {
      period_ = Schedule::every(period).period();
      rate_ = nullptr;
      return *this;
    }

    /// How long after the start of the cycle of the sequence this component may end. By
    /// default, the deadline of the sequence.
    Stage & deadline(std::chrono::nanoseconds deadline)
    {
      if (deadline.count() <= 0) {
        throw Error(Status::Argument, "the deadline of a stage must be more than zero");
      }
      deadline_ = deadline;
      return *this;
    }

    /// The state this component starts in. By default, the one of the sequence.
    Stage & start_in(State state)
    {
      start_ = state;
      return *this;
    }

    /// The step of this component may raise `trigger` (Trigger::raise()), for the stages
    /// after it that listen to it.
    Stage & raises(const Trigger & trigger)
    {
      raises_.push_back(trigger);
      return *this;
    }

    /// The component also runs in the cycles of the sequence in which a stage before it
    /// raised `trigger`, besides those of its own rate (hz()). A cycle run for a trigger
    /// puts the next one by the clock a whole period away. Several triggers can be given.
    Stage & on(const Trigger & trigger)
    {
      on_.push_back(trigger);
      return *this;
    }

    /// The component also runs as soon as one of its own inputs has new data, also between
    /// the cycles of its sequence (D-156): a trigger by data on the topics of its ports. As
    /// with a TopicTrigger, at_most() bounds its runs for data; without it, as many as the
    /// sequence has cycles.
    Stage & on_new_data()
    {
      on_new_data_ = true;
      return *this;
    }

    /// The component also runs as soon as a server among its ports (a service, an action) is
    /// asked (D-161), also between the cycles of the sequence, which wakes up for it. Without
    /// at_most(), on each request as it comes (D-181): crom check cannot bound it until it
    /// says one.
    Stage & on_request()
    {
      on_request_ = true;
      return *this;
    }

    /// With triggers, the component runs at most `hz` times per second: a trigger that
    /// comes sooner than that after its last cycle waits for the first cycle of the
    /// sequence that is not, and several that wait are one. Not less often than its own
    /// rate nor more often than the sequence: run() says so.
    Stage & at_most(double hz)
    {
      at_most_ = Schedule::hz(hz).period();
      at_most_rate_ = nullptr;
      return *this;
    }

    /// Like at_most(), asked each time the component becomes active, as hz() is.
    template<typename Rate, typename = std::enable_if_t<std::is_invocable_r_v<double, Rate &>>>
    Stage & at_most(Rate && rate)
    {
      at_most_rate_ = std::forward<Rate>(rate);
      at_most_.reset();
      return *this;
    }

private:
    friend class Sequence;
    std::vector<Trigger> raises_;
    std::vector<Trigger> on_;
    bool on_new_data_{false};
    bool on_request_{false};
    std::optional<std::chrono::nanoseconds> at_most_;
    std::function<double()> rate_;
    std::function<double()> at_most_rate_;
    crom_component_t * component_{nullptr};
    // Named, found when the chain is made (D-179).
    std::vector<detail::PortRef> ports_;
    std::function<void(Cycle &)> step_;
    // Null for a component whose transitions are simply made.
    std::function<bool(Transition)> on_transition_;
    std::optional<std::string> cycle_;
    std::optional<std::chrono::nanoseconds> period_;
    std::optional<std::chrono::nanoseconds> deadline_;
    std::optional<State> start_;
  };

  /// Adds a component at the end of the sequence, with its inputs and its step, as in
  /// Component::run(). A step that calls Cycle::stop() ends the run of the sequence once
  /// its cycle is finished by everyone. What it returns says more about the component:
  /// `sequence.add(...).hz(30.0)`.
  template<typename Step, typename = std::enable_if_t<detail::callable_not_method<Step>>>
  Stage & add(Component & component, const Inputs & inputs, Step && step)
  {
    Stage & stage = stages_.emplace_back();
    stage.component_ = component.handle_.get();
    stage.ports_ = inputs.refs_;
    stage.step_ = std::forward<Step>(step);
    return stage;
  }

  /// Like add(), for a component that has code of its own for the transitions of its life
  /// cycle, as in Component::run(): `on_transition(crom::Transition)` returns whether it
  /// accepts. In a cycle of the sequence a component is first taken through the
  /// transitions asked of it, and then its step runs, if it is active.
  template<typename Step, typename OnTransition,
    typename = std::enable_if_t<detail::callable_not_method<Step> && detail::callable_not_method<OnTransition>>>
  Stage & add(Component & component, const Inputs & inputs, Step && step, OnTransition && on_transition)
  {
    Stage & stage = add(component, inputs, std::forward<Step>(step));
    stage.on_transition_ = std::forward<OnTransition>(on_transition);
    return stage;
  }

  /// add() for a component that reads no inputs (D-136).
  template<typename Step,
    typename = std::enable_if_t<!std::is_same_v<std::decay_t<Step>, Inputs>&& detail::callable_not_method<Step>>>
  Stage & add(Component & component, Step && step)
  {
    return add(component, Inputs(), std::forward<Step>(step));
  }

  /// A method of the component as its step (D-157): `rt.add(controller, &Controller::cycle_rt)`.
  /// What the method returns is not used.
  template<typename C, typename M, typename R,
    typename = std::enable_if_t<std::is_base_of_v<Component, C>&& std::is_base_of_v<M, C>>>
  Stage & add(C & component, const Inputs & inputs, R (M::* method)(Cycle &))
  {
    return add(component, inputs, component, method);
  }

  /// add() of a method of the component that reads no inputs.
  template<typename C, typename M, typename R,
    typename = std::enable_if_t<std::is_base_of_v<Component, C>&& std::is_base_of_v<M, C>>>
  Stage & add(C & component, R (M::* method)(Cycle &))
  {
    return add(component, Inputs(), component, method);
  }

  /// A method of `object` as the step of `component` (D-157): the stage is the component's
  /// (`crom ps`, its life cycle, its rate), the code is the object's, which must outlive the
  /// run. `rt.add(sensors, *this, &System::sense_rt)`. What the method returns is not used.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Stage & add(Component & component, const Inputs & inputs, O & object, R (M::* method)(Cycle &))
  {
    if (method == nullptr) {
      throw Error(Status::Argument, "a stage of '" + component.name() + "': its method is null");
    }
    return add(component, inputs, [&object, method](Cycle & cycle) {(object.*method)(cycle);});
  }

  /// add() of a method of another object, for a component that reads no inputs.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Stage & add(Component & component, O & object, R (M::* method)(Cycle &))
  {
    return add(component, Inputs(), object, method);
  }

  /// Adds a component written as a class (D-157): its step() runs in each cycle, and its
  /// on_transition(), if it overrides it, makes its transitions, as in add() with code
  /// for the transitions.
  template<typename C, typename = std::enable_if_t<std::is_base_of_v<Component, C>>>
  Stage & add(C & component, const Inputs & inputs)
  {
    static_assert(detail::overrides_step<C>, "a component added without a step overrides step()");
    Component & base = component;
    Stage & stage = add(base, inputs, [&component](Cycle & cycle) {component.step(cycle);});
    if constexpr (detail::overrides_on_transition<C>) {
      stage.on_transition_ = [&component](Transition t) {return component.on_transition(t);};
    }
    return stage;
  }

  /// add() of a component written as a class that reads no inputs: `sequence.add(motor)`.
  template<typename C, typename = std::enable_if_t<std::is_base_of_v<Component, C>>>
  Stage & add(C & component)
  {
    return add(component, Inputs());
  }

  /// add() with code for the transitions, for a component that reads no inputs.
  template<typename Step, typename OnTransition,
    typename = std::enable_if_t<!std::is_same_v<std::decay_t<Step>, Inputs>&& detail::callable_not_method<Step>&&
    detail::callable_not_method<OnTransition>>>
  Stage & add(Component & component, Step && step, OnTransition && on_transition)
  {
    return add(component, Inputs(), std::forward<Step>(step), std::forward<OnTransition>(on_transition));
  }

  /// Number of stages in the sequence.
  std::size_t size() const {return stages_.size();}

  /// A trigger of this sequence, called `name` in what is said about it: a stage raises it
  /// in its step (Stage::raises()) and the stages after it that listen to it (Stage::on())
  /// run in that same cycle, whatever their rate. See Trigger.
  Trigger trigger(const std::string & name)
  {
    return triggers_.emplace_back(Trigger(name));
  }

  /// A trigger of this sequence that the core raises when new data comes on `topics` (at
  /// most 64; a relative name as the component of the first stage that listens resolves it): the stages that listen to it (Stage::on()) run as soon as there is
  /// some, also between the cycles of the sequence (D-156). See TopicTrigger.
  TopicTrigger trigger(const std::string & name, std::vector<std::string> topics)
  {
    if (topics.empty()) {
      throw Error(Status::Argument, "trigger '" + name + "': a trigger by data needs one topic at least");
    }
    TopicTrigger made(name, std::move(topics));
    triggers_.push_back(made);
    return made;
  }

  /// A trigger of this sequence that the core raises when new data comes on what `inputs`
  /// read (at most 64), as trigger(name, topics) but by inputs, not names (D-162): it
  /// follows them when they move to another topic, and does not own them, so they go on
  /// being read wherever they are.
  /// None yet is allowed: TopicTrigger::watch() gives them later.
  TopicTrigger trigger_on_ports(const std::string & name, const Inputs & inputs)
  {
    TopicTrigger made(name, inputs.inputs("trigger '" + name + "'"));
    triggers_.push_back(made);
    return made;
  }

  /// Runs the sequence at the rate of `schedule` until it is told to stop, as
  /// Component::run() does. An exception of a step ends the cycle where it happens and
  /// leaves run(). The state `schedule` starts in is the one its components start in; the
  /// sequence itself always runs.
  ChainReport run(const Schedule & schedule);

private:
  friend struct detail::RunParts;
  // A chain of the core with these stages, their code kept in `codes` (D-87).
  static crom_chain_t * make_chain(
    const std::string & name, const crom_schedule_t & schedule, std::deque<Stage> & stages,
    std::vector<Trigger> & triggers, std::deque<detail::StageCode> & codes, detail::Runner & runner);

  // A deque: what add() returns stays where it is when more are added.
  std::deque<Stage> stages_;
  std::vector<Trigger> triggers_;
};

namespace detail
{

// What a run keeps of what the code it calls threw: the first exception, thrown again
// when the run is over.
struct Runner
{
  std::mutex mutex;
  std::exception_ptr first;
  // Set with the first: the next step of anyone ends the run.
  std::atomic<bool> failed{false};

  void keep(std::exception_ptr thrown)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!first) {
      first = std::move(thrown);
      failed = true;
    }
  }

  // After a run: what a step threw, or the error of the core.
  void finish(crom_status_t status)
  {
    if (first) {
      std::rethrow_exception(first);
    }
    check(status);
  }
};

// The code of a stage, an activity or a driver, called by the core: nothing crosses into
// it but a status.
struct StageCode
{
  Runner * runner{nullptr};
  std::function<void(Cycle &)> step;
  std::function<bool(Transition)> on_transition;
  std::function<double()> rate;
  std::function<double()> at_most_rate;

  static double rate_fn(void * user) noexcept
  {
    auto * code = static_cast<StageCode *>(user);
    return code->ask(code->rate);
  }

  static double at_most_rate_fn(void * user) noexcept
  {
    auto * code = static_cast<StageCode *>(user);
    return code->ask(code->at_most_rate);
  }

  // What throws is no rate: the run ends, and the exception leaves run().
  double ask(const std::function<double()> & asked) noexcept
  {
    try {
      return asked();
    } catch (...) {
      runner->keep(std::current_exception());
      return std::numeric_limits<double>::quiet_NaN();
    }
  }

  static crom_status_t step_fn(void * user, crom_step_t * step, const crom_tick_t * tick) noexcept
  {
    auto * code = static_cast<StageCode *>(user);
    if (code->runner->failed) {
      // Something threw already (the code of a transition): the run ends here.
      return CROM_ERR_INTERNAL;
    }
    try {
      Cycle cycle(step, *tick);
      code->step(cycle);
      return CROM_OK;
    } catch (...) {
      code->runner->keep(std::current_exception());
      return CROM_ERR_INTERNAL;
    }
  }

  static bool transition_fn(void * user, std::int32_t transition) noexcept
  {
    auto * code = static_cast<StageCode *>(user);
    try {
      return !code->on_transition || code->on_transition(static_cast<Transition>(transition));
    } catch (...) {
      // Failed: refused, the run ends, and the exception leaves run().
      code->runner->keep(std::current_exception());
      fail_transition();
      return false;
    }
  }
};

struct ChainDeleter
{
  void operator()(crom_chain_t * handle) const noexcept {crom_chain_destroy(handle);}
};

struct ActivityDeleter
{
  void operator()(crom_activity_t * handle) const noexcept {crom_activity_destroy(handle);}
};

}  // namespace detail

inline crom_chain_t * Sequence::make_chain(
  const std::string & name, const crom_schedule_t & schedule, std::deque<Stage> & stages,
  std::vector<Trigger> & triggers, std::deque<detail::StageCode> & codes, detail::Runner & runner)
{
  crom_chain_t * made = nullptr;
  detail::check(crom_chain_create(name.c_str(), &schedule, &made));
  std::unique_ptr<crom_chain_t, detail::ChainDeleter> chained(made);
  // Its triggers, made again for this run: those of a run before are of a chain that is gone.
  for (auto & trigger : triggers) {
    auto & state = *trigger.state_;
    // One of a component is its component's, made once (D-161).
    if (state.shared) {
      continue;
    }
    state.live.store(nullptr, std::memory_order_release);
    crom_trigger_destroy(state.made);
    state.made = nullptr;
    if (state.on_inputs) {
      const std::lock_guard<std::mutex> held(state.inputs_lock);
      std::vector<const crom_in_t *> inputs(state.inputs.begin(), state.inputs.end());
      detail::check(
        crom_chain_trigger_on_ports(chained.get(), state.name.c_str(), inputs.data(), inputs.size(), &state.made));
      // Inside the lock: a watch() from now on goes to this one too.
      state.live.store(state.made, std::memory_order_release);
    } else if (state.topics.empty()) {
      detail::check(crom_chain_trigger(chained.get(), state.name.c_str(), &state.made));
    } else {
      std::vector<const char *> topics;
      for (const auto & topic : state.topics) {
        topics.push_back(topic.c_str());
      }
      detail::check(
        crom_chain_trigger_on(chained.get(), state.name.c_str(), topics.data(), topics.size(), &state.made));
    }
    state.live.store(state.made, std::memory_order_release);
  }
  // The handles of the triggers a stage names: only those of this sequence have one of
  // this chain.
  const auto handles_of = [&triggers](const std::vector<Trigger> & named) {
      std::vector<crom_trigger_t *> handles;
      for (const auto & trigger : named) {
        const bool own = trigger.state().shared || std::any_of(
          triggers.begin(), triggers.end(),
          [&trigger](const Trigger & mine) {return mine.state_ == trigger.state_;});
        if (!own) {
          throw Error(
                  Status::Argument, "the trigger '" + trigger.name() + "' is not of this sequence");
        }
        handles.push_back(trigger.state_->made);
      }
      return handles;
    };
  std::size_t number = 0;
  for (auto & stage : stages) {
    ++number;
    const auto ports = Inputs::ports(
      stage.ports_, "chain '" + name + "', step " + std::to_string(number) + " (component '" +
      crom_component_name(stage.component_) + "')");
    auto & code = codes.emplace_back();
    code.runner = &runner;
    code.step = stage.step_;
    code.on_transition = stage.on_transition_;
    code.rate = stage.rate_;
    code.at_most_rate = stage.at_most_rate_;
    crom_stage_t c = CROM_STAGE_INIT;
    c.component = stage.component_;
    c.cycle = stage.cycle_ ? stage.cycle_->c_str() : nullptr;
    c.period_ns = stage.period_ ? stage.period_->count() : 0;
    c.deadline_ns = stage.deadline_ ? stage.deadline_->count() : 0;
    c.start_state = stage.start_ ? static_cast<std::int32_t>(*stage.start_) : 0;
    c.ports = ports.data();
    c.port_count = ports.size();
    c.step = &detail::StageCode::step_fn;
    c.transition = stage.on_transition_ ? &detail::StageCode::transition_fn : nullptr;
    c.user = &code;
    const auto raises = handles_of(stage.raises_);
    const auto on = handles_of(stage.on_);
    c.raises = raises.data();
    c.raises_count = raises.size();
    c.on = on.data();
    c.on_count = on.size();
    c.at_most_every_ns = stage.at_most_ ? stage.at_most_->count() : 0;
    c.rate = stage.rate_ ? &detail::StageCode::rate_fn : nullptr;
    c.at_most_rate = stage.at_most_rate_ ? &detail::StageCode::at_most_rate_fn : nullptr;
    c.on_new_data = stage.on_new_data_;
    detail::check(
      stage.on_request_ ? crom_chain_add_on_request(chained.get(), &c) : crom_chain_add(chained.get(), &c));
  }
  return chained.release();
}

inline ChainReport Sequence::run(const Schedule & schedule)
{
  // The core runs the sequence and calls each step back (D-87): the same engine as a chain.
  detail::Runner runner;
  std::deque<detail::StageCode> codes;
  std::unique_ptr<crom_chain_t, detail::ChainDeleter> chained(
    make_chain("sequence", schedule.c_, stages_, triggers_, codes, runner));
  crom_run_report_t whole = CROM_RUN_REPORT_INIT;
  std::vector<crom_run_report_t> each(stages_.size(), CROM_RUN_REPORT_INIT);
  const crom_status_t status = crom_chain_run(chained.get(), &whole, each.data(), each.size());
  runner.finish(status);
  ChainReport report;
  report.whole = Component::report_from(whole);
  for (const auto & stage : each) {
    report.stages.push_back(Component::report_from(stage));
  }
  return report;
}

namespace detail
{
// An activity of a component or of the process, made in the core when it is made (D-161):
// its component keeps it until a run takes it.
struct ActivityState
{
  std::string name;
  StageCode code;
  std::unique_ptr<crom_activity_t, ActivityDeleter> handle;
  // Its component, which keeps it and runs it; nullptr for one of the process (D-124).
  crom_component_t * component{nullptr};
  // Taken by a run: it does not run again.
  bool ran{false};
  // The triggers its schedule names, alive while it is.
  std::vector<std::shared_ptr<const void>> kept;
  // What it is for an error ("activity 'a' of component '/c'"), and what its schedule names,
  // given to the core when a run takes it (D-179): its ports may be connected after.
  std::string whose;
  std::vector<PortRef> ports;
  std::vector<PortRef> data_of;
  std::vector<crom_trigger_t *> raises;
  std::vector<crom_trigger_t *> on;
  // Given its step: the core has it.
  bool bound{false};
};

// A step given as a callable: with the cycle, or without it.
template<typename Step>
std::function<void(Cycle &)> as_step(Step && step)
{
  if constexpr (std::is_invocable_v<std::decay_t<Step> &, Cycle &>) {
    return std::function<void(Cycle &)>(std::forward<Step>(step));
  } else {
    static_assert(
      std::is_invocable_v<std::decay_t<Step> &>, "a step is called with the cycle (Cycle &), or with nothing");
    return [f = std::forward<Step>(step)](Cycle &) mutable {f();};
  }
}

// Makes an activity of `component` (nullptr: of the process) in the core, or its declared
// schedule (D-174): its ports and its step are given when a run takes it (bind()).
inline std::shared_ptr<ActivityState> make_activity(
  crom_component_t * component, const std::string & whose, const std::string & name, const Schedule & schedule,
  std::function<void(Cycle &)> step, bool declared = false)
{
  if (!step) {
    throw Error(Status::Argument, "activity '" + name + "': it needs its step");
  }
  auto state = std::make_shared<ActivityState>();
  state->name = name;
  state->whose = whose;
  state->component = component;
  state->code.step = std::move(step);
  state->code.rate = schedule.rate_;
  state->kept = schedule.kept_;
  state->ports = schedule.ports_;
  state->data_of = schedule.data_of_;
  state->raises = schedule.raises_;
  state->on = schedule.on_;
  crom_activity_t * made = nullptr;
  check(
    declared ? crom_component_schedule(component, &schedule.c_, nullptr, &made) :
    crom_activity_create(component, name.c_str(), &schedule.c_, nullptr, &made));
  state->handle.reset(made);
  if (!schedule.topics_.empty()) {
    std::vector<const char *> topics;
    for (const auto & topic : schedule.topics_) {topics.push_back(topic.c_str());}
    check(crom_activity_on_topics(made, topics.data(), topics.size()));
  }
  return state;
}

// Gives the core what the schedule of `state` names, found now, and its step (D-179): told
// what else wakes it, then given its step (D-162). Once.
inline void bind(ActivityState & state)
{
  if (state.bound) {
    return;
  }
  const auto ports = Inputs::ports(state.ports, state.whose);
  const auto data_of = Inputs::inputs(state.data_of, state.whose);
  crom_stage_t c = CROM_STAGE_INIT;
  c.rate = state.code.rate ? &StageCode::rate_fn : nullptr;
  c.ports = ports.data();
  c.port_count = ports.size();
  c.step = &StageCode::step_fn;
  c.user = &state.code;
  c.raises = state.raises.data();
  c.raises_count = state.raises.size();
  c.on = state.on.data();
  c.on_count = state.on.size();
  if (!data_of.empty()) {
    check(crom_activity_on_new_data_of(state.handle.get(), data_of.data(), data_of.size()));
  }
  check(crom_activity_set_step(state.handle.get(), &c));
  state.bound = true;
}

// What a chain is: its name, its schedule and its steps.
struct ChainState
{
  std::string name;
  Schedule schedule;
  Sequence steps;
};
}  // namespace detail

/// One way something runs, with its schedule, in a thread the core makes (D-161):
///
///   - an activity of a component, made with Component::activity(): a step (a method or a
///     lambda) and when it runs. Its component keeps it: keeping this handle is optional;
///   - an activity of the process (D-124), for a program of ROS 2 without a CROM component:
///     `crom::Activity control("control", crom::every(2ms), step)`;
///   - a chain: steps of several components, in order, in one thread (what Chain and
///     Sequence were): `crom::Activity rt("rt", schedule); rt.add(sensors, &Sensors::read)`.
///
/// Run with crom::run(). Copies are the same activity.
class Activity
{
public:
  /// Nothing yet: a member that is given its activity later.
  Activity() = default;

  /// An activity of the process (D-124), with its step: run it with crom::run(activity).
  template<typename Step, typename = std::enable_if_t<!std::is_member_function_pointer_v<std::decay_t<Step>>>>
  Activity(const std::string & name, const Schedule & schedule, Step && step)
  : one_(detail::make_activity(nullptr, "activity '" + name + "'", name, schedule, detail::as_step(std::forward<Step>(step)))) {}

  /// An activity of the process whose step is a method of `object`, which must outlive
  /// the run (D-179): `activity_ = crom::Activity("talker", crom::hz(1.0), &Talker::publish,
  /// this);`, in a class of ROS 2 that keeps it as a member. The method takes the cycle
  /// (`Cycle &`) or nothing.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Activity(const std::string & name, const Schedule & schedule, R (M::* method)(), O * object)
  : Activity(name, schedule, bound(name, method, object, [method, object] {(object->*method)();})) {}
  /// The same, with a const method.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Activity(const std::string & name, const Schedule & schedule, R (M::* method)() const, const O * object)
  : Activity(name, schedule, bound(name, method, object, [method, object] {(object->*method)();})) {}
  /// The same, with a method that takes the cycle.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Activity(const std::string & name, const Schedule & schedule, R (M::* method)(Cycle &), O * object)
  : Activity(
      name, schedule, bound(name, method, object, [method, object](Cycle & cycle) {(object->*method)(cycle);})) {}

  /// A chain called `name`, with its schedule: steps of components are added in order with
  /// add(), and it runs in one thread.
  Activity(const std::string & name, const Schedule & schedule)
  : chain_(std::make_shared<detail::ChainState>(detail::ChainState{name, schedule, Sequence()})) {}

  /// Its name.
  const std::string & name() const
  {
    if (one_) {
      return one_->name;
    }
    if (chain_) {
      return chain_->name;
    }
    throw Error(Status::Argument, "an activity that is nothing yet has no name");
  }

  /// Whether it is an activity (not nothing yet).
  explicit operator bool() const {return one_ || chain_;}

  /// Adds a step of `component` at the end of the chain, with its ports, as Sequence::add()
  /// does: the step returns a Stage, to say more of it (`.hz()`, `.on()`, `.cycle()`...).
  template<typename Step, typename = std::enable_if_t<detail::callable_not_method<Step>>>
  Sequence::Stage & add(Component & component, const Inputs & ports, Step && step)
  {
    return steps().add(component, ports, std::forward<Step>(step));
  }

  /// Adds a callable step and transition handler with an explicit set of ports.
  template<typename Step, typename OnTransition,
    typename = std::enable_if_t<detail::callable_not_method<Step>&& detail::callable_not_method<OnTransition>>>
  Sequence::Stage & add(Component & component, const Inputs & ports, Step && step, OnTransition && on_transition)
  {
    return steps().add(component, ports, std::forward<Step>(step), std::forward<OnTransition>(on_transition));
  }

  /// Adds a callable step using the ports declared by the component.
  template<typename Step,
    typename = std::enable_if_t<!std::is_same_v<std::decay_t<Step>, Inputs>&& detail::callable_not_method<Step>>>
  Sequence::Stage & add(Component & component, Step && step)
  {
    return steps().add(component, std::forward<Step>(step));
  }

  /// A method of the component as its step (D-157): `rt.add(controller, &Controller::cycle_rt)`.
  template<typename C, typename M, typename R,
    typename = std::enable_if_t<std::is_base_of_v<Component, C>&& std::is_base_of_v<M, C>>>
  Sequence::Stage & add(C & component, const Inputs & ports, R (M::* method)(Cycle &))
  {
    return steps().add(component, ports, method);
  }

  /// Adds a component method as a step using the component's declared ports.
  template<typename C, typename M, typename R,
    typename = std::enable_if_t<std::is_base_of_v<Component, C>&& std::is_base_of_v<M, C>>>
  Sequence::Stage & add(C & component, R (M::* method)(Cycle &))
  {
    return steps().add(component, method);
  }

  /// A method of `object` as the step of `component`: `rt.add(sensors, *this, &System::sense_rt)`.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Sequence::Stage & add(Component & component, const Inputs & ports, O & object, R (M::* method)(Cycle &))
  {
    return steps().add(component, ports, object, method);
  }

  /// Adds an object method as a step using the component's declared ports.
  template<typename O, typename M, typename R, typename = std::enable_if_t<std::is_base_of_v<M, O>>>
  Sequence::Stage & add(Component & component, O & object, R (M::* method)(Cycle &))
  {
    return steps().add(component, object, method);
  }

  /// A component written as a class, its step() overridden (D-157): `rt.add(motor)`.
  template<typename C, typename = std::enable_if_t<std::is_base_of_v<Component, C>>>
  Sequence::Stage & add(C & component, const Inputs & ports)
  {
    return steps().add(component, ports);
  }

  /// Adds the component using its overridden step() and declared ports.
  template<typename C, typename = std::enable_if_t<std::is_base_of_v<Component, C>>>
  Sequence::Stage & add(C & component)
  {
    return steps().add(component);
  }

  /// Adds a callable step and transition handler using the component's declared ports.
  template<typename Step, typename OnTransition,
    typename = std::enable_if_t<!std::is_same_v<std::decay_t<Step>, Inputs>&& detail::callable_not_method<Step>&&
    detail::callable_not_method<OnTransition>>>
  Sequence::Stage & add(Component & component, Step && step, OnTransition && on_transition)
  {
    return steps().add(component, std::forward<Step>(step), std::forward<OnTransition>(on_transition));
  }

  /// A trigger between the steps of this chain (D-144): a step raises it and the steps after
  /// it that run on it run in that same cycle. Between activities, Component::trigger().
  Trigger trigger(const std::string & name) {return steps().trigger(name);}

  /// A trigger by data of this chain (D-156).
  TopicTrigger trigger(const std::string & name, std::vector<std::string> topics)
  {
    return steps().trigger(name, std::move(topics));
  }

  /// A trigger by data of this chain on what `inputs` read, following them when they move
  /// (D-162): `rt.trigger_on_ports("sensor_data", crom::Inputs(scan, imu))`.
  TopicTrigger trigger_on_ports(const std::string & name, const Inputs & inputs)
  {
    return steps().trigger_on_ports(name, inputs);
  }

  /// Runs this chain alone, in this thread, until it is told to stop.
  ChainReport run_alone() {return steps().run(chain()->schedule);}

private:
  friend class Component;
  template<typename ... T>
  friend RunReports run(T & ...);
  friend struct detail::RunParts;
  explicit Activity(std::shared_ptr<detail::ActivityState> one)
  : one_(std::move(one)) {}

  // The step of a method and its object, both there (D-179).
  template<typename Method, typename Object, typename Step>
  static Step bound(const std::string & name, Method method, Object * object, Step step)
  {
    if (method == nullptr || object == nullptr) {
      throw Error(Status::Argument, "activity '" + name + "': a method step needs its method and its object");
    }
    return step;
  }

  const std::shared_ptr<detail::ChainState> & chain() const
  {
    if (!chain_) {
      throw Error(Status::Argument, "only a chain takes steps: make it with Activity(name, schedule)");
    }
    return chain_;
  }
  Sequence & steps() {return chain()->steps;}

  std::shared_ptr<detail::ActivityState> one_;
  std::shared_ptr<detail::ChainState> chain_;
};

/// What a run did (D-161): one report per activity (those its components kept first, in
/// the order they were made, then those given), and one per chain.
struct RunReports
{
  /// Report of each activity run.
  std::vector<RunReport> activities;
  /// Each chain, as a whole and each of its steps.
  std::vector<ChainReport> chains;
};

/// A chain for people: the whole, then each step on its own line.
inline std::ostream & operator<<(std::ostream & out, const ChainReport & report)
{
  out << report.whole;
  for (std::size_t i = 0; i < report.stages.size(); ++i) {
    out << "\n  stage " << i << ": " << report.stages[i];
  }
  return out;
}

/// The reports of a run for people: each activity, then each chain.
inline std::ostream & operator<<(std::ostream & out, const RunReports & reports)
{
  const char * between = "";
  for (std::size_t i = 0; i < reports.activities.size(); ++i, between = "\n") {
    out << between << "activity " << i << ": " << reports.activities[i];
  }
  for (std::size_t i = 0; i < reports.chains.size(); ++i, between = "\n") {
    out << between << "chain " << i << ": " << reports.chains[i];
  }
  return out;
}

template<typename Step, typename>
Activity Component::activity(const std::string & name, const Schedule & schedule, Step && step)
{
  auto state = detail::make_activity(
    handle_.get(), "activity '" + name + "' of " + whose(this->name()), name, schedule,
    detail::as_step(std::forward<Step>(step)));
  activities_.push_back(state);
  return Activity(state);
}

template<typename M, typename R, typename>
Activity Component::activity(const std::string & name, const Schedule & schedule, R (M::* method)(Cycle &))
{
  if (method == nullptr) {
    throw Error(Status::Argument, "activity '" + name + "': a method step needs its method");
  }
  auto * object = dynamic_cast<M *>(this);
  if (object == nullptr) {
    throw Error(Status::Argument, "activity '" + name + "': the method is not of this component's class");
  }
  return activity(name, schedule, [object, method](Cycle & cycle) {(object->*method)(cycle);});
}

template<typename O, typename M, typename R, typename>
Activity Component::activity(
  const std::string & name, const Schedule & schedule, O & object, R (M::* method)(Cycle &))
{
  if (method == nullptr) {
    throw Error(Status::Argument, "activity '" + name + "': a method step needs its method");
  }
  O * target = &object;
  return activity(name, schedule, [target, method](Cycle & cycle) {(target->*method)(cycle);});
}

namespace detail
{
// The code of the component of the process for its transitions (D-124, D-161).
inline std::function<bool(Transition)> & process_transitions()
{
  static std::function<bool(Transition)> code;
  return code;
}

// The state a run of the activities of the process starts it in; 0: active.
inline std::int32_t & process_start()
{
  static std::int32_t state = 0;
  return state;
}
}  // namespace detail

/// Code for the transitions of the component of the process (D-124), in a run of its
/// activities and chains: whether it accepts each (`crom lifecycle set /program ...`).
inline void set_on_transition(std::function<bool(Transition)> code)
{
  detail::process_transitions() = std::move(code);
}

/// The state a run of the activities of the process starts it in (D-124, D-161): active
/// unless said. One that starts unconfigured or inactive waits to be taken further
/// (`crom lifecycle set /program ...`).
inline void start_in(State state)
{
  if (state == State::Finalized) {
    throw Error(Status::Argument, "the process starts unconfigured, inactive or active");
  }
  detail::process_start() = static_cast<std::int32_t>(state);
}

/// One of what crom::run() takes, in a container that mixes them (D-179): a component, an
/// activity or a chain, by reference, never a copy (a component is never copied nor
/// moved). What it refers to must outlive the run:
///
///     std::vector<crom::Runnable> all{logger_1, logger_2, rt};
///     crom::run(all);
///     crom::run({logger_1, logger_2, rt});
class Runnable
{
public:
  /// A component (every activity it made).
  template<typename C, typename = std::enable_if_t<std::is_base_of_v<Component, C>>>
  Runnable(C & component);  // NOLINT(runtime/explicit): what a list of them is made of
  /// An activity or a chain.
  Runnable(Activity & activity);  // NOLINT(runtime/explicit)

private:
  friend struct detail::RunParts;
  std::function<void(detail::RunParts &)> take_;
};

namespace detail
{
// What a run is given: components, activities of the process and chains.
struct RunParts
{
  std::vector<Component *> components;
  // Of each component: whether its class overrides on_transition() (D-157).
  std::vector<bool> overrides;
  std::vector<std::shared_ptr<ActivityState>> activities;
  std::vector<std::shared_ptr<ChainState>> chains;
  std::vector<std::shared_ptr<ActivityState>> of_components;

  template<typename C, typename = std::enable_if_t<std::is_base_of_v<Component, C>>>
  void take(C & component)
  {
    components.push_back(&component);
    // Known here, from the type: a class that does not override it has no code of its own.
    overrides.push_back(!std::is_same_v<decltype(&C::on_transition), bool (Component::*)(Transition)>);
  }
  void take(Activity & activity)
  {
    if (activity.one_ && activity.one_->component != nullptr) {
      // Of a component: its component runs it, and must be in the run.
      of_components.push_back(activity.one_);
    } else if (activity.one_) {
      activities.push_back(activity.one_);
    } else if (activity.chain_) {
      chains.push_back(activity.chain_);
    } else {
      throw Error(Status::Argument, "a run is given an activity that is nothing yet");
    }
  }

  // Of a container (D-179).
  void take(const Runnable & one) {one.take_(*this);}
  void take(const std::vector<Runnable> & all)
  {
    for (const auto & one : all) {
      take(one);
    }
  }

  RunReports run();
};

inline RunReports RunParts::run()
{
  for (auto & state : of_components) {
    const bool there = std::any_of(
      components.begin(), components.end(),
      [&state](Component * c) {return c->handle_.get() == state->component;});
    if (!there) {
      throw Error(
              Status::Argument, "activity '" + state->name +
              "' is run by its component: give the component to crom::run()");
    }
    if (state->ran) {
      throw Error(Status::Argument, "activity '" + state->name + "' already ran");
    }
  }
  Runner runner;
  // After the run, however it ends, each component holds its own code again in the core.
  struct OwnCodeBack
  {
    const std::vector<Component *> & components;
    ~OwnCodeBack()
    {
      for (Component * component : components) {
        crom_component_on_transition(
          component->handle_.get(), &TransitionCode::call, component->own_code_.get());
      }
    }
  } own_code_back{components};
  // The activities the components keep run first, in the order they were made; then the
  // activities given.
  std::vector<ActivityState *> kept;
  for (std::size_t i = 0; i < components.size(); ++i) {
    Component * component = components[i];
    for (auto & state : component->activities_) {
      if (!state->ran) {
        state->code.runner = &runner;
        kept.push_back(state.get());
      }
    }
    // Without code of its own (none given, on_transition() not overridden) its transitions
    // are simply made, and it offers the services of a managed node only if it does not
    // start active (D-136, D-157): the core holds no code of it during the run.
    if (!component->transition_code_ && !overrides[i]) {
      check(crom_component_on_transition(component->handle_.get(), nullptr, nullptr));
    }
  }
  std::vector<crom_activity_t *> given;
  for (auto & state : activities) {
    state->code.runner = &runner;
    given.push_back(state->handle.get());
  }
  // What their schedules name is found now, whatever the order it was made in (D-179).
  for (ActivityState * state : kept) {
    bind(*state);
  }
  for (auto & state : activities) {
    bind(*state);
  }
  std::deque<StageCode> codes;
  std::vector<std::unique_ptr<crom_chain_t, ChainDeleter>> made_chains;
  std::vector<crom_chain_t *> chain_handles;
  std::size_t room = kept.size() + given.size();
  for (auto & chain : chains) {
    made_chains.emplace_back(
      Sequence::make_chain(
        chain->name, chain->schedule.c_, chain->steps.stages_, chain->steps.triggers_, codes, runner));
    chain_handles.push_back(made_chains.back().get());
    room += 1 + chain->steps.size();
  }
  std::vector<crom_run_report_t> reports(room, CROM_RUN_REPORT_INIT);
  crom_status_t status;
  if (!components.empty()) {
    std::vector<crom_component_t *> handles;
    for (Component * component : components) {
      handles.push_back(component->handle_.get());
    }
    status = crom_run_components(
      handles.data(), handles.size(), given.data(), given.size(), chain_handles.data(), chain_handles.size(), reports.data(),
      reports.size());
  } else {
    // Activities and chains of the process (D-124); none given, what it keeps.
    auto & code = codes.emplace_back();
    code.runner = &runner;
    code.on_transition = process_transitions();
    status = crom_run(
      nullptr, process_start(), code.on_transition ? &StageCode::transition_fn : nullptr, &code, given.data(), given.size(),
      chain_handles.data(), chain_handles.size(), reports.data(), reports.size());
  }
  for (ActivityState * state : kept) {
    state->ran = true;
  }
  for (auto & state : activities) {
    state->ran = true;
  }
  // What the code of a component threw in a transition the run made leaves run().
  for (Component * component : components) {
    if (auto thrown = component->own_code_->take()) {
      runner.keep(thrown);
    }
  }
  runner.finish(status);
  RunReports out;
  std::size_t at = 0;
  for (; at < kept.size() + given.size(); ++at) {
    out.activities.push_back(Component::report_from(reports[at]));
  }
  for (auto & chain : chains) {
    ChainReport report;
    report.whole = Component::report_from(reports[at++]);
    for (std::size_t i = 0; i < chain->steps.size(); ++i) {
      report.stages.push_back(Component::report_from(reports[at++]));
    }
    out.chains.push_back(report);
  }
  return out;
}
}  // namespace detail

inline Activity Component::schedule(const Schedule & schedule)
{
  Schedule own = schedule;
  // A class takes part in its transitions because it may have code for them: it offers the
  // services by its start, unless its schedule says (D-157).
  if (own.c_.lifecycle_services == CROM_LIFECYCLE_SERVICES_BY_RULE) {
    own.c_.lifecycle_services = CROM_LIFECYCLE_SERVICES_BY_START;
  }
  auto state = detail::make_activity(
    handle_.get(), whose(name()) + " (its schedule)", name(), own, [this](Cycle & cycle) {step(cycle);}, true);
  activities_.push_back(state);
  declared_ = state;
  return Activity(state);
}

inline RunReport Component::run(const Schedule & schedule, const Inputs & inputs)
{
  Schedule with = schedule;
  Inputs::merge(with.ports_, inputs.refs_);
  this->schedule(with);
  return run();
}

inline RunReport Component::run()
{
  // C++ cannot tell here whether on_transition() was overridden: a class takes part (D-157).
  return run_declared(true);
}

inline RunReport Component::run_declared(bool overrides)
{
  if (!declared_ || declared_->ran) {
    throw Error(
            Status::Argument, "component '" + name() +
            "' declares no schedule: schedule(...) in its constructor, or crom::run(component) for its activities");
  }
  detail::RunParts parts;
  parts.components.push_back(this);
  parts.overrides.push_back(overrides);
  auto reports = parts.run();
  declared_.reset();
  return reports.activities.at(0);
}

/// Runs what it is given until one of its activities ends, or until SIGINT or SIGTERM
/// (D-161): components (every activity each one made), activities of the process and
/// chains, each in a thread the core makes, or the one whose schedule says
/// in_calling_thread() in this thread (a run of one activity runs it here). This thread
/// drives the life cycle of each component: from the state it says (Component::start_in())
/// and with its code (Component::on_transition()). What a step throws ends the run and
/// leaves it, once everything stopped.
///
///     MyNode node;
///     crom::run(node);
///     crom::run(sensors, localizer, controller, rt);
template<typename ... T>
RunReports run(T & ... things)
{
  static_assert(sizeof...(T) > 0, "crom::run(): what it runs");
  detail::RunParts parts;
  (parts.take(things), ...);
  return parts.run();
}

/// crom::run() of a list written in place, components, activities and chains mixed
/// (D-179): `crom::run({logger_1, logger_2, rt})`.
inline RunReports run(std::initializer_list<Runnable> things)
{
  detail::RunParts parts;
  for (const auto & one : things) {
    parts.take(one);
  }
  return parts.run();
}

template<typename C, typename>
Runnable::Runnable(C & component)
: take_([&component](detail::RunParts & parts) {parts.take(component);}) {}

inline Runnable::Runnable(Activity & activity)
: take_([&activity](detail::RunParts & parts) {parts.take(activity);}) {}

namespace detail
{
// An event loop of the next run (D-178): `serve` waits for events from outside CROM (an
// executor of ROS 2) in a thread of CROM until `stop` makes it return; `stop` is called when
// the run ends, and again every 20 ms until `serve` returned. It follows no life cycle.
// What crom_ros2 builds on; it lives until the run ends.
class EventLoop
{
public:
  EventLoop(
    Component * component, const std::string & name, const std::string & role, std::function<void()> serve,
    std::function<void()> stop)
  : serve_(std::move(serve)), stop_(std::move(stop))
  {
    crom_event_loop_t * made = nullptr;
    check(
      crom_event_loop_create(
        component ? component->handle_.get() : nullptr, name.c_str(), role.c_str(), &EventLoop::serve_fn,
        &EventLoop::stop_fn, this, &made));
    handle_.reset(made);
  }
  EventLoop(const EventLoop &) = delete;
  EventLoop & operator=(const EventLoop &) = delete;

  // What its code threw, thrown again here; nothing if it threw nothing.
  void rethrow() const
  {
    if (error_) {
      std::rethrow_exception(error_);
    }
  }

private:
  struct Deleter
  {
    void operator()(crom_event_loop_t * h) const noexcept {crom_event_loop_destroy(h);}
  };
  static bool serve_fn(void * user)
  {
    auto * self = static_cast<EventLoop *>(user);
    try {
      self->serve_();
      return true;
    } catch (...) {
      self->error_ = std::current_exception();
      return false;
    }
  }
  static void stop_fn(void * user)
  {
    try {
      static_cast<EventLoop *>(user)->stop_();
    } catch (...) {
    }
  }

  std::function<void()> serve_;
  std::function<void()> stop_;
  std::exception_ptr error_;
  std::unique_ptr<crom_event_loop_t, Deleter> handle_;
};
}  // namespace detail

/// What time it is by the clock of the domain (the system's, a simulator's or a
/// recording's), for a program without a component (D-124). Inside a step, cycle.now().
inline Time now()
{
  std::int64_t ns = 0;
  detail::check(crom_now_ns(nullptr, &ns));
  return Time::from_nanoseconds(ns);
}

/// Says `message` as the component of the process (D-124), for a program without a
/// component of its own: a step of a crom::Activity, a callback, main. On the standard error in
/// the format of ROS 2, in the black box and on /rosout, as the node named after the program
/// (D-189). It allocates nothing and never waits, also in a real-time step
/// (D-186). `crom::info("%d of %zu left", n, size)`, as a component says things.
inline void log(Level level, std::string_view message)
{
  detail::check(crom_log_n(nullptr, static_cast<std::int32_t>(level), message.data(), message.size()));
}
/// Says a debug message as the process; see crom::log.
inline void debug(std::string_view message) {log(Level::Debug, message);}
/// Says an informational message as the process; see crom::log.
inline void info(std::string_view message) {log(Level::Info, message);}
/// Says a warning as the process; see crom::log.
inline void warn(std::string_view message) {log(Level::Warn, message);}
/// Says an error as the process; see crom::log.
inline void error(std::string_view message) {log(Level::Error, message);}
/// Says a fatal-severity message as the process; see crom::log.
inline void fatal(std::string_view message) {log(Level::Fatal, message);}

/// The same with a format, as printf takes it, in a buffer of its own: nothing allocated.
template<typename First, typename ... Rest>
void log(Level level, const char * format, First first, Rest ... rest)
{
  std::array<char, detail::LOG_LINE + 1> text{};
  const std::size_t length = detail::printed(text, format, first, rest ...);
  log(level, std::string_view(text.data(), length));
}
/// Says a formatted debug message as the process.
template<typename First, typename ... Rest>
void debug(const char * format, First first, Rest ... rest) {log(Level::Debug, format, first, rest ...);}
/// Says a formatted informational message as the process.
template<typename First, typename ... Rest>
void info(const char * format, First first, Rest ... rest) {log(Level::Info, format, first, rest ...);}
/// Says a formatted warning as the process.
template<typename First, typename ... Rest>
void warn(const char * format, First first, Rest ... rest) {log(Level::Warn, format, first, rest ...);}
/// Says a formatted error as the process.
template<typename First, typename ... Rest>
void error(const char * format, First first, Rest ... rest) {log(Level::Error, format, first, rest ...);}
/// Says a formatted fatal-severity message as the process.
template<typename First, typename ... Rest>
void fatal(const char * format, First first, Rest ... rest) {log(Level::Fatal, format, first, rest ...);}

/// Leaves out the messages of the process less serious than `level`.
inline void set_log_level(Level level)
{
  detail::check(crom_log_set_level(nullptr, static_cast<std::int32_t>(level)));
}

namespace detail
{
struct SharedDeleter
{
  void operator()(crom_shared_t * h) const noexcept {crom_shared_destroy(h);}
};
struct SharedWriterDeleter
{
  void operator()(crom_shared_writer_t * h) const noexcept {crom_shared_writer_destroy(h);}
};
struct SharedReaderDeleter
{
  void operator()(crom_shared_reader_t * h) const noexcept {crom_shared_reader_destroy(h);}
};
struct MailboxDeleter
{
  void operator()(crom_mailbox_t * h) const noexcept {crom_mailbox_destroy(h);}
};
struct MailboxSenderDeleter
{
  void operator()(crom_mailbox_sender_t * h) const noexcept {crom_mailbox_sender_destroy(h);}
};
struct MailboxReceiverDeleter
{
  void operator()(crom_mailbox_receiver_t * h) const noexcept {crom_mailbox_receiver_destroy(h);}
};

// The encoded size of `message`, to reserve room for messages like it.
template<typename T>
std::size_t encoded_size(const T & message)
{
  return cdr::encode(message, nullptr, 0);
}
}  // namespace detail

namespace detail
{
// The room of a shared value or a mailbox: `given` bytes, or the largest message of the
// type (the core says which, and why when it cannot); the prototype must fit in it.
template<typename T>
std::size_t room_of(const std::string & name, const T & prototype, std::size_t given)
{
  std::size_t room = 0;
  check(crom_type_room(name.c_str(), Wire<T>::type::TYPE, given, &room));
  if (room < encoded_size(prototype)) {
    throw Error(Status::TooLarge, name + ": the prototype does not fit in " + std::to_string(room) + " bytes");
  }
  return room;
}
}  // namespace detail

template<typename T>
class SharedWriter;
template<typename T>
class SharedReader;

namespace detail
{
// The values of a Shared, one per buffer of the core (2 and one per reader): the core says
// which one the writer fills and which one each reader looks at, never the same.
template<typename T>
struct SharedValues
{
  static constexpr std::size_t kBuffers = 18;
  std::array<std::optional<T>, kBuffers> buffers;
};
}  // namespace detail

/// The latest value of something, between the activities of a component (D-87): one
/// writer, up to 16 readers, and nobody ever waits. Of any type that can be copied
/// (D-145): the values stay in the program as they are, never encoded, and the core only
/// says which one is the latest and which ones are being looked at.
///
///     crom::Shared<Twist> target("target");
///     auto writer = target.writer();   // give it to one activity: writer.publish(twist)
///     auto reader = target.reader();   // to another: reader.get() holds still in a step
template<typename T>
class Shared
{
public:
  /// `prototype`: what the writer's own copy is before it first publishes.
  explicit Shared(const std::string & name, const T & prototype = T{})
  : values_(std::make_shared<detail::SharedValues<T>>()), prototype_(prototype)
  {
    crom_shared_t * made = nullptr;
    detail::check(crom_shared_create(name.c_str(), 0, &made));
    handle_ = std::shared_ptr<crom_shared_t>(made, detail::SharedDeleter{});
  }

  /// Its writer: there is one.
  SharedWriter<T> writer()
  {
    crom_shared_writer_t * made = nullptr;
    detail::check(crom_shared_writer(handle_.get(), &made));
    return SharedWriter<T>(made, values_, prototype_);
  }

  /// One more reader.
  SharedReader<T> reader()
  {
    crom_shared_reader_t * made = nullptr;
    detail::check(crom_shared_reader(handle_.get(), &made));
    return SharedReader<T>(made, values_);
  }

private:
  std::shared_ptr<crom_shared_t> handle_;
  std::shared_ptr<detail::SharedValues<T>> values_;
  T prototype_;
};

/// The writer of a Shared.
template<typename T>
class SharedWriter : public detail::Anchored<SharedWriter<T>>
{
public:
  /// Makes `value` the latest; its number. Never waits; copies `value` over one published
  /// before that nobody looks at any more, so it allocates only if that copy does. From
  /// another activity while its own runs: Status::Activity.
  std::uint64_t publish(const T & value)
  {
    std::uint32_t idx = 0;
    detail::check(crom_shared_begin(handle_.get(), &idx));
    std::optional<T> & buffer = values_->buffers.at(idx);
    if (buffer) {
      *buffer = value;
    } else {
      buffer.emplace(value);
    }
    std::uint64_t seq = 0;
    detail::check(crom_shared_commit(handle_.get(), &seq));
    return seq;
  }

  /// Fills the next value in place and makes it the latest; its number. `fill` gets a
  /// value published before that nobody looks at any more (a new `T` the first times), not
  /// the latest one, to overwrite whole: a large value is published without a copy of it.
  /// If `fill` throws, nothing is published.
  template<typename Fill>
  std::uint64_t fill(Fill && fill)
  {
    std::uint32_t idx = 0;
    detail::check(crom_shared_begin(handle_.get(), &idx));
    std::optional<T> & buffer = values_->buffers.at(idx);
    if (!buffer) {
      buffer.emplace();
    }
    fill(*buffer);
    std::uint64_t seq = 0;
    detail::check(crom_shared_commit(handle_.get(), &seq));
    return seq;
  }

  /// Its own copy, to change in parts: what it last published with publish() (the
  /// prototype before).
  T & write() {return value_;}

  /// Makes its own copy the latest value; its number.
  std::uint64_t publish() {return publish(value_);}

private:
  friend class Shared<T>;
  friend class Inputs;
  SharedWriter(
    crom_shared_writer_t * handle, std::shared_ptr<detail::SharedValues<T>> values, const T & prototype)
  : handle_(handle), values_(std::move(values)), value_(prototype) {}
  crom_port_t port_() const {return crom_port_t{CROM_PORT_SHARED_WRITER, handle_.get()};}
  // What it is and how it is had, for an error of a run that names it (D-179).
  static constexpr const char * what_ = "a shared writer";
  static constexpr const char * how_ = "Shared::writer()";

  std::unique_ptr<crom_shared_writer_t, detail::SharedWriterDeleter> handle_;
  std::shared_ptr<detail::SharedValues<T>> values_;
  T value_;
};

/// A reader of a Shared: the latest value, in place, held still for a whole step.
template<typename T>
class SharedReader : public detail::Anchored<SharedReader<T>>
{
public:
  /// The latest value, nullptr before the first; in a step, the one of the start of its
  /// cycle. It is not a copy: valid, and unchanged whatever the writer does, until the next
  /// call or the end of the reader.
  const T * get()
  {
    std::uint32_t idx = 0;
    bool available = false;
    detail::check(crom_shared_pin(handle_.get(), &idx, &seq_, &available));
    if (!available) {
      return nullptr;
    }
    return &*values_->buffers.at(idx);
  }

  /// The latest value. Throws Status::Argument before the first: for a value that must
  /// be there.
  const T & value()
  {
    const T * latest = get();
    if (latest == nullptr) {
      throw Error(Status::Argument, "a shared state was read before its first value");
    }
    return *latest;
  }

  /// The number of the value get() gave last (0: none yet).
  std::uint64_t seq() const {return seq_;}

private:
  friend class Shared<T>;
  friend class Inputs;
  SharedReader(crom_shared_reader_t * handle, std::shared_ptr<detail::SharedValues<T>> values)
  : handle_(handle), values_(std::move(values)) {}
  crom_port_t port_() const {return crom_port_t{CROM_PORT_SHARED_READER, handle_.get()};}
  // What it is and how it is had, for an error of a run that names it (D-179).
  static constexpr const char * what_ = "a shared reader";
  static constexpr const char * how_ = "Shared::reader()";

  std::unique_ptr<crom_shared_reader_t, detail::SharedReaderDeleter> handle_;
  std::shared_ptr<detail::SharedValues<T>> values_;
  std::uint64_t seq_{0};
};

template<typename T>
class MailboxSender;
template<typename T>
class MailboxReceiver;

/// Notices between the activities of a component (D-87): any sends, the one that holds the
/// receiver takes them in order, each once, and sending never waits (send() says false
/// when it is full). `capacity` messages at a time, of any type that can be copied or
/// moved (D-145): they stay in the program as they are, never encoded.
///
///     crom::Mailbox<Notice> notices("notices", 8);
///     auto sender = notices.sender();      // anybody: sender.send(notice)
///     auto receiver = notices.receiver();  // one: receiver.drain([](const Notice & n) {...})
template<typename T>
class Mailbox
{
public:
  /// Not made yet (D-160): a member declared empty and given its mailbox later, by
  /// assignment. Used before that, it throws, saying how to make it.
  Mailbox() = default;

  /// Whether it is made (D-160).
  bool made() const {return handle_ != nullptr;}
  explicit operator bool() const {return made();}

  /// Creates a named bounded mailbox with the supplied capacity.
  Mailbox(const std::string & name, std::size_t capacity)
  : cells_(std::make_shared<std::vector<std::optional<T>>>(capacity))
  {
    crom_mailbox_t * made = nullptr;
    detail::check(crom_mailbox_create(name.c_str(), capacity, 0, &made));
    handle_ = std::shared_ptr<crom_mailbox_t>(made, detail::MailboxDeleter{});
  }

  /// A sender: as many as wanted. Take it once, where the component is made, and keep it:
  /// each call makes a new one.
  MailboxSender<T> sender()
  {
    crom_mailbox_sender_t * made = nullptr;
    detail::check(crom_mailbox_sender(live_(), &made));
    return MailboxSender<T>(made, cells_);
  }

  /// Its receiver: there is one, taken once (a second call throws). Take it where the
  /// component is made and keep it; the step uses the receiver it kept. A step woken by
  /// its messages: `crom::on_new_data(receiver)` (D-179).
  MailboxReceiver<T> receiver()
  {
    crom_mailbox_receiver_t * made = nullptr;
    detail::check(crom_mailbox_receiver(live_(), &made));
    return MailboxReceiver<T>(made, cells_);
  }

private:
  // Its handle, or what to do when it is not made (D-160).
  crom_mailbox_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a mailbox that is not made: give it Mailbox<T>(name, capacity) before using it");
    }
    return handle_.get();
  }

  std::shared_ptr<crom_mailbox_t> handle_;
  std::shared_ptr<std::vector<std::optional<T>>> cells_;
};

/// A sender to a Mailbox.
template<typename T>
class MailboxSender : public detail::Anchored<MailboxSender<T>>
{
public:
  /// Not given its mailbox yet (D-179): a member declared empty and assigned
  /// `mailbox.sender()` later, as In and Out (D-160). Used before that, it throws.
  MailboxSender() = default;

  /// Whether it was given its mailbox.
  bool connected() const {return handle_ != nullptr;}
  /// Whether it was given its mailbox.
  explicit operator bool() const {return connected();}

  /// Sends `message`: false if the mailbox is full (nothing was sent). Never waits. A
  /// sender may be used from several threads at once.
  bool send(T message)
  {
    std::uint64_t pos = 0;
    std::uint32_t cell = 0;
    bool claimed = false;
    detail::check(crom_mailbox_claim(live_(), &pos, &cell, &claimed));
    if (!claimed) {
      return false;
    }
    // The cell is this sender's until it commits: nobody else looks at it.
    cells_->at(cell).emplace(std::move(message));
    detail::check(crom_mailbox_commit(live_(), pos));
    return true;
  }

private:
  friend class Mailbox<T>;
  friend class Inputs;
  MailboxSender(crom_mailbox_sender_t * handle, std::shared_ptr<std::vector<std::optional<T>>> cells)
  : handle_(handle), cells_(std::move(cells)) {}
  crom_port_t port_() const {return crom_port_t{CROM_PORT_MAILBOX_SENDER, handle_.get()};}
  // What it is and how it is had, for an error of a run that names it (D-179).
  static constexpr const char * what_ = "a mailbox sender";
  static constexpr const char * how_ = "Mailbox::sender()";

  crom_mailbox_sender_t * live_() const
  {
    if (!handle_) {
      throw Error(
              Status::Argument,
              "a mailbox sender that was not given its mailbox: assign it mailbox.sender() before the run");
    }
    return handle_.get();
  }

  std::unique_ptr<crom_mailbox_sender_t, detail::MailboxSenderDeleter> handle_;
  std::shared_ptr<std::vector<std::optional<T>>> cells_;
};

/// The receiver of a Mailbox.
template<typename T>
class MailboxReceiver : public detail::Anchored<MailboxReceiver<T>>
{
public:
  /// Not given its mailbox yet (D-179): a member declared empty and assigned
  /// `mailbox.receiver()` later, as In and Out (D-160). Used before that, it throws.
  MailboxReceiver() = default;

  /// Whether it was given its mailbox.
  bool connected() const {return handle_ != nullptr;}
  /// Whether it was given its mailbox.
  explicit operator bool() const {return connected();}

  /// The next message, in the order they were sent; nothing when there is none.
  std::optional<T> take()
  {
    std::uint32_t cell = 0;
    bool available = false;
    detail::check(crom_mailbox_peek(live_(), &cell, &available));
    if (!available) {
      return std::nullopt;
    }
    // Sent and not released: no sender touches it.
    std::optional<T> message = std::move(cells_->at(cell));
    cells_->at(cell).reset();
    detail::check(crom_mailbox_release(live_(), nullptr));
    return message;
  }

  /// Hands every message that arrived to `each`, in order, each once; how many there were.
  template<typename Each>
  std::size_t drain(Each && each)
  {
    std::size_t taken = 0;
    while (const std::optional<T> message = take()) {
      ++taken;
      each(static_cast<const T &>(*message));
    }
    return taken;
  }

private:
  friend class Mailbox<T>;
  friend class Inputs;
  MailboxReceiver(crom_mailbox_receiver_t * handle, std::shared_ptr<std::vector<std::optional<T>>> cells)
  : handle_(handle), cells_(std::move(cells)) {}
  crom_port_t port_() const {return crom_port_t{CROM_PORT_MAILBOX_RECEIVER, handle_.get()};}
  // What it is and how it is had, for an error of a run that names it (D-179).
  static constexpr const char * what_ = "a mailbox receiver";
  static constexpr const char * how_ = "Mailbox::receiver()";

  crom_mailbox_receiver_t * live_() const
  {
    if (!handle_) {
      throw Error(
              Status::Argument,
              "a mailbox receiver that was not given its mailbox: assign it mailbox.receiver() before the run");
    }
    return handle_.get();
  }

  std::unique_ptr<crom_mailbox_receiver_t, detail::MailboxReceiverDeleter> handle_;
  std::shared_ptr<std::vector<std::optional<T>>> cells_;
};

/// What a guarded state measured.
struct GuardedStats
{
  /// Times it was used.
  std::uint64_t uses = 0;
  /// How many of them found it held by another and waited.
  std::uint64_t waits = 0;
  /// The longest wait.
  std::chrono::nanoseconds max_wait{0};
  /// The longest it was held.
  std::chrono::nanoseconds max_hold{0};
  /// Holds longer than its declared most (D-139).
  std::uint64_t hold_overruns = 0;
};

/// Large state that activities share and change in parts (D-98): a costmap, a particle
/// filter. Reached only inside with(), which holds it: no other activity reaches it
/// meanwhile, and one of higher priority that waits raises the holder to its priority
/// until it is done. Only the activities given use it while they run; before and after,
/// any thread. A with() inside another (of this one or of another) throws: guarded states
/// never lock each other. Copies are the same state.
///
///     auto costmap = base.guarded("costmap", Costmap(2000, 2000));      // shared by its activities
///     costmap.with([&](Costmap & c) {c.paint(cell);});                 // in map's step
///     double cost = costmap.with([&](const Costmap & c) {return c.at(cell);});
template<typename T>
class Guarded
{
public:
  /// Not made yet (D-160): a member declared empty and given its state later, by
  /// assignment (Component::guarded()). Used before that, it throws, saying how to make it.
  Guarded() = default;

  /// Whether it holds a state (D-160).
  bool made() const {return handle_ != nullptr;}
  explicit operator bool() const {return made();}

  /// A guarded state of no component: any thread uses it. One that activities share is
  /// made with Component::guarded(), which shares it among the activities of the component
  /// and the chains with a step of it (D-161); Component::uses() adds other components.
  Guarded(const std::string & name, T value)
  : value_(std::make_shared<T>(std::move(value)))
  {
    crom_guarded_t * made = nullptr;
    detail::check(crom_guarded_create(name.c_str(), &made));
    handle_ = std::shared_ptr<crom_guarded_t>(made, [](crom_guarded_t * h) {crom_guarded_destroy(h);});
  }

  /// Runs `f` with the state, holding it, and returns what `f` returns (a value: the state
  /// is not reached outside). What `f` throws leaves here, once the state is given back,
  /// and poisons it (D-168): from then on with() throws Error(Status::Poisoned) until
  /// recover().
  template<typename F>
  auto with(F && f)
  {
    return hold(std::forward<F>(f), &crom_guarded_with);
  }

  /// Brings back a state that an exception inside with() poisoned: `f` gets it as it was
  /// left, to check it or build it again, and from then on with() reaches it as before.
  /// Said in the log.
  template<typename F>
  auto recover(F && f)
  {
    return hold(std::forward<F>(f), &crom_guarded_recover);
  }

  /// Declares the most any with() holds it, before its users run: the blocking `crom check`
  /// counts on (D-139). A longer hold is counted (stats().hold_overruns) and said.
  void max_hold(std::chrono::nanoseconds most)
  {
    detail::check(crom_guarded_set_max_hold(live_(), most.count()));
  }

  /// Declares the most `holder` holds it (0: it never holds it), over max_hold() for that
  /// holder, before its users run: an activity ("/component:activity"), a chain by its name,
  /// or a component ("/component") for its own thread, its cycle or the one that makes its
  /// transitions (D-139). What `crom check` counts for that holder, and watched as max_hold().
  void max_hold_of(const std::string & holder, std::chrono::nanoseconds most)
  {
    detail::check(crom_guarded_set_max_hold_of(handle_.get(), holder.c_str(), most.count()));
  }

  /// What it measured.
  GuardedStats stats() const
  {
    crom_guarded_stats_t c = CROM_GUARDED_STATS_INIT;
    detail::check(crom_guarded_stats(live_(), &c));
    return GuardedStats{
      c.uses, c.waits, std::chrono::nanoseconds(c.max_wait_ns), std::chrono::nanoseconds(c.max_hold_ns),
      c.hold_overruns};
  }

private:
  friend class Component;

  // Runs `f` holding the state through `enter` (with or recover); what `f` throws poisons it.
  template<typename F>
  auto hold(F && f, crom_status_t (*enter)(const crom_guarded_t *, void (*)(void *), void *))
  {
    // An lvalue callable makes F a reference: the call goes through a pointer to what it is.
    using Fn = std::remove_reference_t<F>;
    using R = std::invoke_result_t<Fn &, T &>;
    static_assert(!std::is_reference_v<R>, "with() reaches the state only inside: return a copy");
    struct Call
    {
      Fn * f;
      T * value;
      const crom_guarded_t * handle;
      std::conditional_t<std::is_void_v<R>, bool, std::optional<R>> result{};
      std::exception_ptr thrown{};
      static void body(void * user)
      {
        auto * call = static_cast<Call *>(user);
        try {
          if constexpr (std::is_void_v<R>) {
            (*call->f)(*call->value);
          } else {
            call->result.emplace((*call->f)(*call->value));
          }
        } catch (...) {
          call->thrown = std::current_exception();
          // It did not finish: the state may be half updated.
          crom_guarded_poison(call->handle);
        }
      }
    };
    Call call{&f, value_.get(), live_()};
    detail::check(enter(live_(), &Call::body, &call));
    if (call.thrown) {
      std::rethrow_exception(call.thrown);
    }
    if constexpr (!std::is_void_v<R>) {
      return std::move(*call.result);
    }
  }

  // Its handle, or what to do when it is not made (D-160).
  crom_guarded_t * live_() const
  {
    if (!handle_) {
      throw Error(Status::Argument, "a guarded state that is not made: give it component.guarded(name, value) before using it");
    }
    return handle_.get();
  }

  // Of a component, as it made it (D-161).
  Guarded(crom_guarded_t * made, T value)
  : value_(std::make_shared<T>(std::move(value))),
    handle_(made, [](crom_guarded_t * h) {crom_guarded_destroy(h);}) {}

  std::shared_ptr<T> value_;
  std::shared_ptr<crom_guarded_t> handle_;
};

template<typename T>
Guarded<T> Component::guarded(const std::string & name, T value)
{
  crom_guarded_t * made = nullptr;
  detail::check(crom_component_guarded(handle_.get(), name.c_str(), &made));
  return Guarded<T>(made, std::move(value));
}

template<typename T>
void Component::uses(const Guarded<T> & guarded)
{
  detail::check(crom_component_uses_guarded(handle_.get(), guarded.handle_.get()));
}

inline Trigger Component::trigger(const std::string & name)
{
  Trigger made(name);
  detail::check(crom_component_trigger(handle_.get(), name.c_str(), &made.state_->made));
  made.state_->shared = true;
  made.state_->live.store(made.state_->made, std::memory_order_release);
  return made;
}

/// Lets something through at most once per period: a message that a step would otherwise
/// repeat in every cycle.
///
///     static crom::Throttle rarely(2s);
///     if (rarely()) {component.warn("no map yet");}
///
/// The first time is let through. It measures real time, and may be shared by threads.
/// It is the core's (crom_throttle_*): this only adapts it.
class Throttle
{
public:
  CROM_SMART_PTR_DEFINITIONS(Throttle)

  /// Creates a throttle with the minimum time between allowed calls.
  explicit Throttle(std::chrono::nanoseconds period)
  {
    crom_throttle_t * created = nullptr;
    detail::check(crom_throttle_create(period.count(), &created));
    handle_.reset(created);
  }

  /// Whether a period went by since the last time it said yes.
  bool operator()() {return crom_throttle_allow(handle_.get());}

private:
  struct Deleter
  {
    void operator()(crom_throttle_t * t) const {crom_throttle_destroy(t);}
  };
  std::unique_ptr<crom_throttle_t, Deleter> handle_;
};

/// Keeps a period without drift: sleep() waits until the next tick, not "what is left". If
/// one or more ticks already passed, it does not sleep, counts them as missed and goes on
/// from now. It is the core's (crom_rate_*): this only adapts it.
class Rate
{
public:
  CROM_SMART_PTR_DEFINITIONS(Rate)

  /// Creates a rate. The first tick is one period from now.
  /// @param hz Positive, finite number of cycles per second.
  /// @throws Error If the frequency is invalid or its reciprocal cannot be used as a period.
  explicit Rate(double hz)
  {
    crom_rate_t * created = nullptr;
    detail::check(crom_rate_create_hz(hz, &created));
    handle_.reset(created);
  }

  /// Creates a rate with a caller-supplied tick interval.
  /// @param period Positive interval in nanoseconds.
  /// @throws Error If the period is zero or negative.
  explicit Rate(std::chrono::nanoseconds period)
  {
    crom_rate_t * created = nullptr;
    detail::check(crom_rate_create(period.count(), &created));
    handle_.reset(created);
  }

  /// The configured interval between ticks.
  std::chrono::nanoseconds period() const
  {
    return std::chrono::nanoseconds(crom_rate_period_ns(handle_.get()));
  }

  /// Sleeps until the next tick or shutdown. When behind schedule, counts the missed
  /// ticks and sets the next tick one period from now.
  void sleep() {detail::check(crom_rate_sleep(handle_.get()));}

  /// Total ticks missed since creation, initially zero.
  std::uint64_t missed() const {return crom_rate_missed(handle_.get());}

private:
  struct Deleter
  {
    void operator()(crom_rate_t * r) const {crom_rate_destroy(r);}
  };
  std::unique_ptr<crom_rate_t, Deleter> handle_;
};


/// Rewiring the components of the domain while they run, from outside: what each of
/// their ports reads or writes, and pointing ports elsewhere (as `crom remap` does). A
/// port does what it is asked the next time it is read or written, between cycles in a
/// component that runs them.
namespace remote
{

/// A port of a component, as seen from outside.
struct Port
{
  bool output{false};        ///< It writes a topic.
  std::string declared;      ///< The name it was declared with: what names it in a rule.
  std::string current;       ///< Where it points now.
  std::string ros_type;      ///< Its type.
  /// What it is: in, out (a topic it reads or writes), server, client (a service),
  /// action_server or action_client (an action, moved with all its parts).
  std::string kind;
};

/// A component that can be rewired, and its ports.
struct Component
{
  std::string node;          ///< Its full name.
  std::uint32_t pid{0};      ///< Its process.
  std::vector<Port> ports;   ///< Its ports.
  std::string machine;       ///< The machine it runs on (`machine:/node` names it there).
};

/// What a rule did.
struct Remapped
{
  bool output{false};        ///< It writes a topic.
  std::string port;          ///< The port, by the name it was declared with.
  std::string before;        ///< Where it pointed.
  std::string now;           ///< Where it points now.
  std::string kind;          ///< What it is, as Port::kind says.
};

namespace detail
{

/// An answer of the core, freed when it goes.
using Answer = std::unique_ptr<crom_remote_t, decltype(&crom_remote_free)>;

inline std::vector<Remapped> remapped(crom_remote_t * answer, const crom_remote_change_t * list, std::size_t count)
{
  const Answer owned(answer, &crom_remote_free);
  std::vector<Remapped> out;
  out.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const crom_remote_change_t & change = *CROM_AT(list, i);
    const std::string kind = change.kind;
    out.push_back(Remapped{kind == "out", change.port, change.before, change.now, kind});
  }
  return out;
}

}  // namespace detail

/// The components of the domain that can be rewired, and their ports: of every machine if
/// this one has a daemon.
inline std::vector<Component> ports()
{
  crom_remote_t * answer = nullptr;
  const crom_remote_component_t * list = nullptr;
  std::size_t count = 0;
  crom::detail::check(crom_remote_ports(&answer, &list, &count));
  const detail::Answer owned(answer, &crom_remote_free);
  std::vector<Component> out;
  out.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const crom_remote_component_t & given = *CROM_AT(list, i);
    Component component{given.node, given.pid, {}, given.machine};
    for (std::size_t j = 0; j < given.port_count; ++j) {
      const crom_remote_port_t & p = *CROM_AT(given.ports, j);
      const std::string kind = p.kind;
      component.ports.push_back(Port{kind == "out", p.declared, p.current, p.ros_type, kind});
    }
    out.push_back(std::move(component));
  }
  return out;
}

/// Points ports of component `node` elsewhere: each rule is {port, topic}, the port by the
/// name it was declared with. Inputs switch only once their new topic has data within
/// `when_ready`, if it is not zero. All or nothing: on failure nothing changed, and the
/// exception says why for each rule.
inline std::vector<Remapped> remap(
  const std::string & node, const std::vector<std::pair<std::string, std::string>> & rules,
  std::chrono::nanoseconds when_ready = std::chrono::nanoseconds::zero(),
  std::chrono::nanoseconds timeout = std::chrono::seconds(5))
{
  std::vector<crom_remote_rule_t> given;
  given.reserve(rules.size());
  for (const auto & [port, topic] : rules) {
    given.push_back(crom_remote_rule_t{port.c_str(), topic.c_str()});
  }
  crom_remote_t * answer = nullptr;
  const crom_remote_change_t * list = nullptr;
  std::size_t count = 0;
  crom::detail::check(
    crom_remote_remap(
      node.c_str(), given.data(), given.size(), crom::detail::to_ns(when_ready),
      crom::detail::to_ns(timeout), &answer, &list, &count));
  return detail::remapped(answer, list, count);
}

/// What remap() would do with these rules, without doing it (D-149): the same checks, where
/// the component runs, and nothing changed. On a problem the exception says why for each
/// rule. A remap checks again.
inline std::vector<Remapped> check(
  const std::string & node, const std::vector<std::pair<std::string, std::string>> & rules,
  std::chrono::nanoseconds when_ready = std::chrono::nanoseconds::zero(),
  std::chrono::nanoseconds timeout = std::chrono::seconds(5))
{
  std::vector<crom_remote_rule_t> given;
  given.reserve(rules.size());
  for (const auto & [port, topic] : rules) {
    given.push_back(crom_remote_rule_t{port.c_str(), topic.c_str()});
  }
  crom_remote_t * answer = nullptr;
  const crom_remote_change_t * list = nullptr;
  std::size_t count = 0;
  crom::detail::check(
    crom_remote_check(
      node.c_str(), given.data(), given.size(), crom::detail::to_ns(when_ready),
      crom::detail::to_ns(timeout), &answer, &list, &count));
  return detail::remapped(answer, list, count);
}

/// Points every port of component `node` back where it was declared.
inline std::vector<Remapped> reset(const std::string & node, std::chrono::nanoseconds timeout = std::chrono::seconds(5))
{
  crom_remote_t * answer = nullptr;
  const crom_remote_change_t * list = nullptr;
  std::size_t count = 0;
  crom::detail::check(
    crom_remote_reset(node.c_str(), crom::detail::to_ns(timeout), &answer, &list, &count));
  return detail::remapped(answer, list, count);
}

}  // namespace remote

/// The clock of the domain, from outside (D-125): what `crom clock pin|unpin` and
/// `crom fault clock-reset` do. A pin lasts while the daemon of the domain lives.
namespace clock
{

/// Keeps the clock with `which` ("system", "sim", "gazebo" or "gazebo <world>").
inline void pin(const std::string & which) {detail::check(crom_clock_pin(which.c_str()));}

/// Back to following /clock while a node publishes it.
inline void unpin() {detail::check(crom_clock_pin(nullptr));}

/// The pin, if there is one.
inline std::optional<std::string> pinned()
{
  char * text = nullptr;
  detail::check(crom_clock_pinned(&text));
  if (text == nullptr) {
    return std::nullopt;
  }
  std::string said(text);
  crom_string_free(text);
  return said;
}

/// The epochs of the clock before and after a restart.
struct Restarted
{
  /// Domain clock epoch before the restart.
  std::uint32_t before{0};
  /// Domain clock epoch after the restart.
  std::uint32_t after{0};
};

/// Starts the time of the domain again, as the system's.
inline Restarted restart()
{
  Restarted done;
  detail::check(crom_clock_restart(&done.before, &done.after));
  return done;
}

}  // namespace clock

}  // namespace crom

#endif  // CROM__CROM_HPP_
