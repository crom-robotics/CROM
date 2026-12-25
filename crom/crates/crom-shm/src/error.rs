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

//! Error type of the store.

use std::fmt;
use std::io;

/// Result alias of this crate.
pub type Result<T> = std::result::Result<T, Error>;

/// Everything that can go wrong in the store.
#[derive(Debug)]
pub enum Error {
    /// The slot name is empty, too long or contains NUL.
    InvalidName,
    /// The writer configuration is out of range.
    InvalidConfig(&'static str),
    /// No writer has created the slot.
    NotFound,
    /// A live writer already owns the slot.
    AlreadyExists,
    /// The file is not a CROM segment of the expected kind.
    BadMagic,
    /// The segment was written by an incompatible version.
    BadVersion {
        /// Version found in the file.
        found: u32,
    },
    /// The file is shorter than its header claims.
    Truncated,
    /// A sample of this reader is still held by somebody it was lent to (D-115): no other is
    /// taken until it is given back.
    Held,
    /// The segment contents are inconsistent.
    Corrupt(&'static str),
    /// The segment belongs to a slot with another name.
    NameMismatch,
    /// The slot holds another type.
    TypeMismatch,
    /// The payload does not fit in the slot.
    PayloadTooLarge {
        /// Requested length.
        len: usize,
        /// Slot capacity.
        capacity: usize,
    },
    /// Every reader entry of the slot is taken.
    TooManyReaders,
    /// Every buffer is latest or pinned (slot has too few buffers).
    NoFreeBuffer,
    /// The sequence counter reached its maximum.
    SeqExhausted,
    /// A bounded read was overtaken by a publication at every try (D-177): nothing was read,
    /// and the sample it missed is still there for the next read.
    Busy,
    /// Operating system error.
    Io(io::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidName => write!(f, "invalid slot name"),
            Self::InvalidConfig(why) => write!(f, "invalid configuration: {why}"),
            Self::NotFound => write!(f, "slot not found"),
            Self::AlreadyExists => write!(f, "slot already has a live writer"),
            Self::BadMagic => write!(f, "not a CROM segment"),
            Self::BadVersion { found } => write!(f, "unsupported segment version {found}"),
            Self::Truncated => write!(f, "segment file is truncated"),
            Self::Held => write!(f, "a sample of this reader is still held: it is given back first"),
            Self::Corrupt(why) => write!(f, "corrupt segment: {why}"),
            Self::NameMismatch => write!(f, "segment belongs to another slot"),
            Self::TypeMismatch => write!(f, "slot holds another type"),
            Self::PayloadTooLarge { len, capacity } => {
                write!(f, "payload of {len} bytes exceeds capacity {capacity}")
            }
            Self::TooManyReaders => write!(
                f,
                "the writer has no place for another reader: it admits as many as it was created for \
                 (max_readers in the options of the output, {} by default)",
                crate::layout::DEFAULT_MAX_READERS
            ),
            Self::NoFreeBuffer => write!(f, "no free buffer in the slot"),
            Self::SeqExhausted => write!(f, "sequence counter exhausted"),
            Self::Busy => write!(f, "the read was overtaken by its writer at every try"),
            Self::Io(err) => write!(f, "I/O error: {err}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(err) => Some(err),
            _ => None,
        }
    }
}

impl From<io::Error> for Error {
    fn from(err: io::Error) -> Self {
        if err.kind() == io::ErrorKind::NotFound {
            Self::NotFound
        } else {
            Self::Io(err)
        }
    }
}
