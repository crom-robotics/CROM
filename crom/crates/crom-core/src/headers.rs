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

//! Where the headers of a type are, found once from its definition (D-131), and the moving
//! of their stamps to this machine's clock (D-28): the one way of doing it, for every way into
//! the domain (the gateway of `cromd`, `crom_dds_bridge`: D-197).

use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::timeline::{self, Change, Clocks};

/// The type of a header.
pub const HEADER_TYPE: &str = "std_msgs/msg/Header";

/// Where the stamp of a header that is the first field of a message is.
pub const FIRST_STAMP_AT: usize = 4;

/// How long a definition that could not be read waits before it is read again.
const RETRY: Duration = Duration::from_secs(5);

/// Where a type has its headers: most messages need no walk to find the first one.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum HeaderLayout {
    /// None at all: nothing to look for.
    Without,
    /// Its first field is one: its stamp right after the encapsulation.
    First,
    /// Somewhere else: found by walking the message.
    Inside,
}

/// Where the headers of the type described are.
pub fn header_layout(description: &crom_idl::TypeDescription) -> HeaderLayout {
    let main = &description.type_description;
    let is_header = |name: &str| name == HEADER_TYPE;
    let first_is = main.fields.first().is_some_and(|f| f.ty.type_id() == 1 && is_header(f.ty.nested_type_name()));
    if is_header(&main.type_name) || first_is {
        HeaderLayout::First
    } else if description.referenced_type_descriptions.iter().any(|t| is_header(&t.type_name)) {
        HeaderLayout::Inside
    } else {
        HeaderLayout::Without
    }
}

enum State {
    // Not looked for yet.
    Unknown,
    // Its definition could not be read, at that time.
    Missing(Instant),
    Known(crom_idl::cdr::Codec, HeaderLayout),
}

/// The headers of one type, its definition read the first time it is needed.
pub struct TypeHeaders {
    ros_type: String,
    interfaces: crom_idl::ShareDirs,
    state: Mutex<State>,
}

impl std::fmt::Debug for TypeHeaders {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TypeHeaders").field("ros_type", &self.ros_type).finish_non_exhaustive()
    }
}

impl TypeHeaders {
    /// The headers of `ros_type`, whose definition is looked for in `interfaces`.
    pub fn new(ros_type: &str, interfaces: crom_idl::ShareDirs) -> Self {
        TypeHeaders { ros_type: ros_type.to_string(), interfaces, state: Mutex::new(State::Unknown) }
    }

    fn with<R>(&self, f: impl FnOnce(Option<(&crom_idl::cdr::Codec, HeaderLayout)>) -> R) -> R {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        // A definition that could not be read (being installed, or written at that very
        // moment) is read again a while later, not given up for good.
        let retry = match &*state {
            State::Unknown => true,
            State::Missing(since) => since.elapsed() >= RETRY,
            State::Known(..) => false,
        };
        if retry {
            let mut registry = crom_idl::Registry::new(self.interfaces.clone());
            let layout = registry.description(&self.ros_type).map(|d| header_layout(&d));
            *state = match (crom_idl::cdr::Codec::new(&mut registry, &self.ros_type), layout) {
                (Ok(codec), Ok(layout)) => State::Known(codec, layout),
                _ => State::Missing(Instant::now()),
            };
        }
        match &*state {
            State::Known(codec, layout) => f(Some((codec, *layout))),
            _ => f(None),
        }
    }

    /// Every header of `bytes`: a walk of the message, for when their stamps are moved.
    pub fn all(&self, bytes: &[u8]) -> Vec<usize> {
        self.with(|known| match known {
            Some((_, HeaderLayout::Without)) | None => Vec::new(),
            Some((codec, _)) => codec.find(bytes, HEADER_TYPE).unwrap_or_default(),
        })
    }

    /// The first header of `bytes`, without walking the message where its type has it first.
    pub fn first(&self, bytes: &[u8]) -> Option<usize> {
        self.with(|known| match known? {
            (_, HeaderLayout::Without) => None,
            (_, HeaderLayout::First) => (bytes.len() >= FIRST_STAMP_AT + 8).then_some(FIRST_STAMP_AT),
            (codec, HeaderLayout::Inside) => codec.find(bytes, HEADER_TYPE).ok()?.first().copied(),
        })
    }
}

/// Moves the stamps of the headers of `bytes`, sent at `sent` by the clock of publisher `gid`,
/// to this machine's clock, when that clock is known to be off (D-28). `live`: just sent, not
/// part of a past asked for, so its first header says which clock its stamps go by. What it
/// learnt of the clocks outside is returned, to be said.
pub fn move_stamps(
    clocks: &Mutex<Clocks>,
    headers: &TypeHeaders,
    bytes: &mut [u8],
    gid: [u8; 16],
    sent: i64,
    live: bool,
) -> Vec<Change> {
    let Some(first) = headers.first(bytes) else { return Vec::new() };
    let (shift, changes) = {
        let mut clocks = clocks.lock().unwrap_or_else(|e| e.into_inner());
        let changes = if live { clocks.judge(gid, timeline::stamp_at(bytes, first), sent) } else { Vec::new() };
        (clocks.shift(&gid), changes)
    };
    // Moved (a clock off by more than a little): every header, found by a walk.
    if let Some(shift) = shift {
        timeline::shift_stamps(bytes, &headers.all(bytes), shift);
    }
    changes
}
