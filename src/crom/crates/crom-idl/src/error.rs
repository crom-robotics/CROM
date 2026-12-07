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

//! Error type of the crate.

use std::fmt;

/// Everything that can go wrong reading and resolving interfaces.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// Syntax or semantic error in an interface file.
    Parse {
        /// Full type name being parsed, e.g. `std_msgs/msg/Header`.
        interface: String,
        /// 1-based line number.
        line: usize,
        /// What is wrong.
        message: String,
    },
    /// A type name is not of the form `pkg/kind/Name`.
    InvalidTypeName(String),
    /// No interface file found for the type.
    NotFound(String),
    /// A type contains itself, directly or through other types.
    Cycle(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Parse { interface, line, message } => {
                write!(f, "{interface}:{line}: {message}")
            }
            Error::InvalidTypeName(n) => write!(f, "invalid type name '{n}'"),
            Error::NotFound(n) => write!(f, "interface '{n}' not found"),
            Error::Cycle(n) => write!(f, "type '{n}' contains itself"),
        }
    }
}

impl std::error::Error for Error {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_name_what_failed() {
        let e = Error::Parse { interface: "a/msg/B".into(), line: 7, message: "bad".into() };
        assert_eq!(e.to_string(), "a/msg/B:7: bad");
        assert_eq!(Error::InvalidTypeName("x".into()).to_string(), "invalid type name 'x'");
        assert_eq!(Error::NotFound("a/msg/B".into()).to_string(), "interface 'a/msg/B' not found");
        assert_eq!(Error::Cycle("a/msg/B".into()).to_string(), "type 'a/msg/B' contains itself");
        let _: &dyn std::error::Error = &e;
    }
}
