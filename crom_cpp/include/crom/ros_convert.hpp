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

// A message of CROM and the one of ROS 2 (rosidl) with the same name, one from the other
// (D-93), for a program that has rclcpp and CROM in it:
//
//   #include "crom/ros/geometry_msgs/msg/twist.hpp"   // includes both types
//   geometry_msgs::msg::Twist ros = crom::to_ros(cmd);    // cmd: crom::geometry_msgs::msg::Twist
//   auto cmd = crom::from_ros(ros);                       // a crom::geometry_msgs::msg::Twist
//
// Field by field, a copy: what crosses from one world to the other, at its border. This
// header includes nothing of ROS 2; the generated headers under crom/ros/ do.

#ifndef CROM__ROS_CONVERT_HPP_
#define CROM__ROS_CONVERT_HPP_

#include <cstddef>
#include <string>

#include "crom/cdr.hpp"
#include <type_traits>
#include <utility>

namespace crom
{
namespace ros_detail
{

// The ROS 2 type of a CROM message (`type`), with `to` and `from`: generated for each one.
template<typename Crom>
struct Ros;

// The CROM type of a ROS 2 message (`type`): generated for each one.
template<typename Ros2>
struct CromOf;

template<typename T, typename = void>
struct is_message : std::false_type {};
template<typename T>
struct is_message<T, std::void_t<typename Ros<T>::type>> : std::true_type {};

template<typename T, typename = void>
struct is_ros_message : std::false_type {};
template<typename T>
struct is_ros_message<T, std::void_t<typename CromOf<T>::type>> : std::true_type {};

// A sequence or an array: anything iterable that is not a string.
template<typename T, typename = void>
struct is_sequence : std::false_type {};
template<typename T>
struct is_sequence<T, std::void_t<
    typename T::value_type, decltype(std::declval<const T &>().begin()),
    decltype(std::declval<const T &>().size())>>
  : std::bool_constant<!std::is_same_v<T, std::string>> {};

// Whether it grows (a vector, a bounded vector) or has a size of its own (an array).
template<typename T, typename = void>
struct grows : std::false_type {};
template<typename T>
struct grows<T, std::void_t<decltype(std::declval<T &>().push_back(std::declval<typename T::value_type>()))>>
  : std::true_type {};

template<typename From, typename To>
void to_ros_into(const From & from, To & to);
template<typename From, typename To>
void from_ros_into(const From & from, To & to);

template<bool ToRos, typename From, typename To>
void copy_sequence(const From & from, To & to)
{
  if constexpr (grows<To>::value) {
    to.clear();
    for (const auto & element : from) {
      typename To::value_type value{};
      if constexpr (ToRos) {to_ros_into(element, value);} else {from_ros_into(element, value);}
      to.push_back(std::move(value));
    }
  } else {
    std::size_t i = 0;
    for (const auto & element : from) {
      if (i == to.size()) {break;}
      if constexpr (ToRos) {to_ros_into(element, to[i]);} else {from_ros_into(element, to[i]);}
      ++i;
    }
  }
}

template<typename From, typename To>
void to_ros_into(const From & from, To & to)
{
  if constexpr (std::is_same_v<From, std::string> && std::is_same_v<To, std::u16string>) {
    // A wstring: UTF-8 in CROM, UTF-16 in rosidl.
    to.clear();
    cdr::for_each_utf16(from, [&to](char16_t unit) {to.push_back(unit);});
  } else if constexpr (is_message<From>::value) {
    to = Ros<From>::to(from);
  } else if constexpr (is_sequence<From>::value) {
    copy_sequence<true>(from, to);
  } else {
    to = static_cast<To>(from);
  }
}

template<typename From, typename To>
void from_ros_into(const From & from, To & to)
{
  if constexpr (std::is_same_v<From, std::u16string> && std::is_same_v<To, std::string>) {
    to.clear();
    if (!cdr::append_utf16(from.data(), from.size(), to)) {
      cdr::fail("a wstring of ROS 2 that is not UTF-16");
    }
  } else if constexpr (is_ros_message<From>::value) {
    to = Ros<typename CromOf<From>::type>::from(from);
  } else if constexpr (is_sequence<From>::value) {
    copy_sequence<false>(from, to);
  } else {
    to = static_cast<To>(from);
  }
}

}  // namespace ros_detail

/// The ROS 2 (rosidl) message with the content of `message`, a message of CROM.
template<typename Message>
typename ros_detail::Ros<Message>::type to_ros(const Message & message)
{
  return ros_detail::Ros<Message>::to(message);
}

/// The CROM message with the content of `message`, a message of ROS 2 (rosidl).
template<typename RosMessage>
typename ros_detail::CromOf<RosMessage>::type from_ros(const RosMessage & message)
{
  return ros_detail::Ros<typename ros_detail::CromOf<RosMessage>::type>::from(message);
}

}  // namespace crom

#endif  // CROM__ROS_CONVERT_HPP_
