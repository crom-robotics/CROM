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

#ifndef CROM__MACROS_HPP_
#define CROM__MACROS_HPP_

#include <memory>
#include <type_traits>
#include <utility>

// Smart pointer names inside a class, as rclcpp gives them:
//
//   class Planner : public crom::Component
//   {
//   public:
//     CROM_SMART_PTR_DEFINITIONS(Planner)
//     ...
//   };
//
//   Planner::SharedPtr planner = Planner::make_shared("planner");
//
// A class derived from one that has them must use the macro too: otherwise its
// make_shared() is the one of the base class, which makes a base object.

/// SharedPtr and ConstSharedPtr.
#define CROM_SHARED_PTR_ALIASES(...) \
  using SharedPtr = std::shared_ptr<__VA_ARGS__>; \
  using ConstSharedPtr = std::shared_ptr<const __VA_ARGS__>;

/// make_shared(args...): std::make_shared of this class. It exists only for arguments a
/// public constructor takes, so that a wrong call fails here and traits can ask for it.
#define CROM_MAKE_SHARED_DEFINITION(...) \
  template<typename ... CromArgs, \
    std::enable_if_t<std::is_constructible<__VA_ARGS__, CromArgs && ...>::value, int> = 0> \
  static std::shared_ptr<__VA_ARGS__> make_shared(CromArgs && ... args) \
  { \
    return std::make_shared<__VA_ARGS__>(std::forward<CromArgs>(args)...); \
  }

/// SharedPtr, ConstSharedPtr and make_shared().
#define CROM_SHARED_PTR_DEFINITIONS(...) \
  CROM_SHARED_PTR_ALIASES(__VA_ARGS__) \
  CROM_MAKE_SHARED_DEFINITION(__VA_ARGS__)

/// WeakPtr and ConstWeakPtr.
#define CROM_WEAK_PTR_ALIASES(...) \
  using WeakPtr = std::weak_ptr<__VA_ARGS__>; \
  using ConstWeakPtr = std::weak_ptr<const __VA_ARGS__>;

/// Same as CROM_WEAK_PTR_ALIASES: weak pointers need nothing to be made.
#define CROM_WEAK_PTR_DEFINITIONS(...) CROM_WEAK_PTR_ALIASES(__VA_ARGS__)

/// UniquePtr.
#define CROM_UNIQUE_PTR_ALIASES(...) \
  using UniquePtr = std::unique_ptr<__VA_ARGS__>;

/// make_unique(args...): std::make_unique of this class. It exists only for arguments a
/// public constructor takes, so that a wrong call fails here and traits can ask for it.
#define CROM_MAKE_UNIQUE_DEFINITION(...) \
  template<typename ... CromArgs, \
    std::enable_if_t<std::is_constructible<__VA_ARGS__, CromArgs && ...>::value, int> = 0> \
  static std::unique_ptr<__VA_ARGS__> make_unique(CromArgs && ... args) \
  { \
    return std::make_unique<__VA_ARGS__>(std::forward<CromArgs>(args)...); \
  }

/// UniquePtr and make_unique().
#define CROM_UNIQUE_PTR_DEFINITIONS(...) \
  CROM_UNIQUE_PTR_ALIASES(__VA_ARGS__) \
  CROM_MAKE_UNIQUE_DEFINITION(__VA_ARGS__)

/// Only the names of the pointers, without make_shared() or make_unique(): for a class
/// that is not made directly (abstract, or with private constructors).
#define CROM_SMART_PTR_ALIASES_ONLY(...) \
  CROM_SHARED_PTR_ALIASES(__VA_ARGS__) \
  CROM_WEAK_PTR_ALIASES(__VA_ARGS__) \
  CROM_UNIQUE_PTR_ALIASES(__VA_ARGS__)

/// Everything: SharedPtr, ConstSharedPtr, WeakPtr, ConstWeakPtr, UniquePtr, make_shared()
/// and make_unique().
#define CROM_SMART_PTR_DEFINITIONS(...) \
  CROM_SHARED_PTR_DEFINITIONS(__VA_ARGS__) \
  CROM_WEAK_PTR_DEFINITIONS(__VA_ARGS__) \
  CROM_UNIQUE_PTR_DEFINITIONS(__VA_ARGS__)

#endif  // CROM__MACROS_HPP_
