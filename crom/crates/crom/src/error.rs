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

//! Errors of the user API.

use std::fmt;

/// A message that cannot be encoded or decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MessageError(pub String);

impl fmt::Display for MessageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl std::error::Error for MessageError {}

/// Everything the user API can report.
#[derive(Debug)]
pub enum Error {
    /// A node, namespace or topic name breaks the ROS rules.
    Name(crom_core::names::NameError),
    /// Bad `ROS_DOMAIN_ID` or `CROM_SHM_DIR`.
    Domain(crom_core::domain::DomainError),
    /// The message type is not installed or its definition is invalid.
    Type(crom_idl::Error),
    /// The topic exists with another type.
    TypeMismatch {
        /// Topic involved.
        topic: String,
        /// Type this component asked for.
        requested: String,
    },
    /// What was asked of a port cannot be: its options contradict each other or its type.
    Options {
        /// Topic involved.
        topic: String,
        /// Why.
        reason: String,
    },
    /// The message does not fit in the topic's buffers.
    TooLarge {
        /// Topic involved.
        topic: String,
        /// Size of the message.
        len: usize,
        /// Size of the buffers.
        capacity: usize,
    },
    /// A message could not be encoded or decoded.
    Message {
        /// Topic involved.
        topic: String,
        /// What went wrong.
        reason: String,
    },
    /// A request got no answer: nobody serves, or the answer did not come in time.
    Unanswered {
        /// Service or action involved.
        name: String,
        /// What happened.
        reason: String,
    },
    /// Calls of a client that will never be answered (D-171), and why ([`Loss`]): its answers
    /// were overwritten before it took them, its server lost its requests, or the answers were
    /// lost on the link between machines. The answers left are still handed out.
    Lost {
        /// Service or action involved.
        name: String,
        /// How many calls were lost.
        count: u64,
        /// Why they were lost.
        cause: Loss,
    },
    /// A call that waits was made inside a step, which must not wait: it would break the
    /// pace of the component. Nothing was sent.
    WouldBlock {
        /// Service, action or topic involved.
        name: String,
        /// The call, and what to use in a step instead.
        what: String,
    },
    /// A remapping rule of the command line (`--ros-args -r from:=to`) that cannot be read,
    /// or a remapping asked from outside (`crom remap`) that could not be done (`rule` empty).
    Remap {
        /// The rule as written.
        rule: String,
        /// What is wrong with it.
        reason: String,
    },
    /// The system is sealed (`crom seal`, D-48) and this is not in what was sealed: a
    /// component, a port, or a remapping. Nothing was made or changed. Also work waited for
    /// in quiet that the end of its run left undone (D-180).
    Closed {
        /// Why: the seal, with its fingerprint, or the run that ended.
        reason: String,
    },
    /// The modes of the system (D-105): not there, no such mode, nobody to take a change.
    Mode(String),
    /// A value given to the library that is not one it can take (a rate of no hertz, a
    /// period of zero): says what and why.
    Argument(String),
    /// A parameter cannot be declared or set like that.
    Parameter {
        /// Parameter involved.
        name: String,
        /// What is wrong.
        reason: String,
    },
    /// A port used by an activity it does not belong to (D-87): written from another
    /// thread while its activity runs, or given to a second activity.
    Activity {
        /// Its topic.
        port: String,
        /// What happened.
        what: String,
    },
    /// The cycles of a component cannot be set up like that.
    Cycle {
        /// Component involved.
        name: String,
        /// What is wrong.
        reason: String,
    },
    /// Code for a transition refuses it (`crom::refuse`, D-136): the component stays where
    /// it was. Any other error of that code is a failure, which ends the run.
    Refused(String),
    /// A guarded state that a panic left in the middle of an update (D-168): nobody reaches
    /// it until its owner calls [`crate::Guarded::recover`].
    Poisoned {
        /// The guarded state.
        name: String,
    },
    /// Shared memory failure.
    Shm(crom_shm::Error),
    /// File system failure.
    Io(std::io::Error),
}

/// Why calls of a client were lost ([`Error::Lost`], D-171).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Loss {
    /// Its answers were overwritten in its reply topic before it took them: it asked more than
    /// its server keeps for it without looking.
    Overwritten,
    /// Its server lost its requests, overwritten before it took them: it called faster than
    /// the server serves (also the gateway asking a server on another machine for it).
    ByServer,
    /// Its answers were lost on the link between machines: asked of a server on another
    /// machine, no answer came back (D-175).
    OnLink,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Name(e) => write!(f, "{e}"),
            Error::Mode(why) => write!(f, "modes: {why}"),
            Error::Domain(e) => write!(f, "{e}"),
            Error::Type(e) => write!(f, "message type: {e}"),
            Error::TypeMismatch { topic, requested } => {
                write!(f, "topic '{topic}' exists with a type other than '{requested}'")
            }
            Error::Options { topic, reason } => write!(f, "topic '{topic}': {reason}"),
            Error::TooLarge { topic, len, capacity } => {
                write!(f, "message of {len} bytes does not fit in topic '{topic}' (capacity {capacity})")
            }
            Error::Message { topic, reason } => write!(f, "topic '{topic}': {reason}"),
            Error::Unanswered { name, reason } => write!(f, "{name}: {reason}"),
            Error::Lost { name, count, cause: Loss::Overwritten } => write!(
                f,
                "{name}: {count} answer(s) overwritten before they were taken: it asked more than its server \
                 keeps for it without looking (history in the options the service is served with)"
            ),
            Error::Lost { name, count, cause: Loss::ByServer } => write!(
                f,
                "{name}: {count} request(s) lost by the server, overwritten before it took them: the client \
                 called faster than the server serves (history in the options the client is made with)"
            ),
            Error::Lost { name, count, cause: Loss::OnLink } => write!(
                f,
                "{name}: {count} answer(s) lost on the link between machines: asked of a server on another \
                 machine, no answer came back (a link cut or congested; counted by the gateway)"
            ),
            Error::WouldBlock { name, what } => {
                write!(f, "{name}: {what}: a step must not wait, or it loses its pace")
            }
            Error::Parameter { name, reason } => write!(f, "parameter '{name}': {reason}"),
            Error::Argument(reason) => write!(f, "{reason}"),
            Error::Closed { reason } => write!(f, "{reason}"),
            Error::Remap { rule, reason } if rule.is_empty() => write!(f, "remapping: {reason}"),
            Error::Remap { rule, reason } => write!(f, "remapping rule '{rule}': {reason}"),
            Error::Activity { port, what } => write!(f, "{port}: {what}"),
            Error::Cycle { name, reason } => write!(f, "the cycles of '{name}': {reason}"),
            Error::Shm(e) => write!(f, "shared memory: {e}"),
            Error::Io(e) => write!(f, "{e}"),
            Error::Refused(why) => write!(f, "refused: {why}"),
            Error::Poisoned { name } => write!(
                f,
                "guarded state '{name}': a panic inside with() left it half updated; recover() it to use it again"
            ),
        }
    }
}

impl std::error::Error for Error {}

impl From<crom_core::names::NameError> for Error {
    fn from(e: crom_core::names::NameError) -> Self {
        Error::Name(e)
    }
}

// A remapping rule says so as one; a parameter or its file, as a parameter.
impl From<crom_core::ros_args::RosArgsError> for Error {
    fn from(e: crom_core::ros_args::RosArgsError) -> Self {
        let named = if e.arg.is_empty() { e.flag.clone() } else { e.arg.clone() };
        let reason = e.why;
        match e.flag.as_str() {
            "-r" | "--remap" => Error::Remap { rule: named, reason },
            _ => Error::Parameter { name: named, reason },
        }
    }
}

impl From<crom_core::domain::DomainError> for Error {
    fn from(e: crom_core::domain::DomainError) -> Self {
        Error::Domain(e)
    }
}

impl From<crom_idl::Error> for Error {
    fn from(e: crom_idl::Error) -> Self {
        Error::Type(e)
    }
}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // `?` must turn each lower-level error into the matching variant.
    #[test]
    fn conversions_keep_the_cause() {
        let e: Error = crom_core::names::NameError("x".into()).into();
        assert!(matches!(e, Error::Name(_)));
        let e: Error = crom_core::domain::DomainError::InvalidDir("x".into()).into();
        assert!(matches!(e, Error::Domain(_)) && e.to_string().contains("CROM_SHM_DIR"));
        let e: Error = crom_idl::Error::Cycle("a/msg/B".into()).into();
        assert!(matches!(e, Error::Type(_)) && e.to_string().contains("a/msg/B"));
        let e: Error = std::io::Error::other("disk full").into();
        assert!(matches!(e, Error::Io(_)) && e.to_string().contains("disk full"));
        let _: &dyn std::error::Error = &e;
        let _: &dyn std::error::Error = &MessageError("m".into());
    }
}
