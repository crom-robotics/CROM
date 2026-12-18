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

//! The shared memory of a domain, looked at from outside (D-125): what `crom topic echo`,
//! `crom bag record` and the daemon look at, for any tool. Nothing here reads a message:
//! only who writes, who reads, and what changed.

use crate::picture::SlotInfo;
use crate::{Domain, Error};

pub use crate::system::refused_by;

/// A count that changes whenever a writer comes to the domain or leaves it: a tool that
/// follows the topics looks again only when it changed. One atomic load.
#[derive(Debug)]
pub struct Changes(crom_shm::Epoch);

impl Changes {
    /// The count of `domain`.
    pub fn open(domain: &Domain) -> Result<Changes, Error> {
        crom_shm::Epoch::open(domain.shm_dir()).map(Changes).map_err(Error::Shm)
    }

    /// Its value now.
    pub fn value(&self) -> u32 {
        self.0.value()
    }
}

/// The shared memory of `topic` in `domain`: each of its writers (by id) and its slot, with
/// the readers in it. Empty if nobody writes it.
pub fn slots(domain: &Domain, topic: &str) -> Vec<(String, SlotInfo)> {
    let base = domain.shm_dir();
    let mut found = Vec::new();
    for writer in crom_shm::writers(base, topic).unwrap_or_default() {
        let Ok(slot) = crom_shm::slot_name(topic, &writer) else { continue };
        if let Ok(info) = crom_shm::inspect(base, &slot) {
            found.push((writer, info));
        }
    }
    found
}
