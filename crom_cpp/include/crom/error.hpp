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

#ifndef CROM__ERROR_HPP_
#define CROM__ERROR_HPP_

#include <stdexcept>
#include <string>

namespace crom
{

/// What went wrong. The values are those of `crom_status_t` in the C interface.
enum class Status : int
{
  Argument = 1,      ///< A value that makes no sense where it was given.
  Name = 2,          ///< A node, namespace or topic name breaks the ROS naming rules.
  Domain = 3,        ///< Bad ROS_DOMAIN_ID or CROM_SHM_DIR.
  Type = 4,          ///< The message type is not installed or its definition is invalid.
  TypeMismatch = 5,  ///< The topic exists with another type.
  TooLarge = 6,      ///< The message does not fit in the buffers of the topic.
  Message = 7,       ///< The message could not be encoded or decoded.
  Shm = 8,           ///< Shared memory failure (for example, no reader place left).
  Io = 9,            ///< File system failure.
  Internal = 10,     ///< A defect inside CROM was contained.
  Unanswered = 11,   ///< A request got no answer: nobody serves, or it did not come in time.
  WouldBlock = 12,   ///< A call that waits was made inside a step, which must not wait.
  Transform = 13,    ///< A transform between two frames is not known, or not at that instant.
  Closed = 14,       ///< The system is sealed and this is not in the seal (`crom seal`).
  Activity = 15,     ///< A port used outside the activity it belongs to.
  Mode = 16,         ///< The modes of the system: none, no such mode, nobody to take a change.
  Poisoned = 17,     ///< A guarded state left half updated by code that did not finish.
  Lost = 18          ///< Answers of a client overwritten before it took them (D-171).
};

/// Every failure of the CROM API.
class Error : public std::runtime_error
{
public:
  /// Creates a CROM exception with a status code and diagnostic string.
  /// @param status Code identifying the kind of failure.
  /// @param what Diagnostic message returned by what().
  Error(Status status, const std::string & what)
  : std::runtime_error(what), status_(status) {}

  /// The kind of failure.
  Status status() const noexcept {return status_;}

private:
  Status status_;
};

}  // namespace crom

#endif  // CROM__ERROR_HPP_
