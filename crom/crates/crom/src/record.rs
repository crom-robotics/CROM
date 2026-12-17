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

//! The record of an endpoint on disk, told to the daemon of the domain when it comes and
//! when it goes (D-96): the daemon sleeps until something changes instead of looking every
//! few milliseconds. Every record of the core is made here.

use crom_core::endpoint::{EndpointFile, EndpointRecord};
use crom_shm::Epoch;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, Weak};

// One bell per domain in a process, shared by its records.
pub(crate) fn bell(base: &Path) -> Option<Arc<Epoch>> {
    static BELLS: Mutex<Option<HashMap<PathBuf, Weak<Epoch>>>> = Mutex::new(None);
    let mut bells = BELLS.lock().unwrap_or_else(|e| e.into_inner());
    let map = bells.get_or_insert_with(HashMap::new);
    if let Some(bell) = map.get(base).and_then(Weak::upgrade) {
        return Some(bell);
    }
    let bell = Arc::new(Epoch::open(base).ok()?);
    map.retain(|_, b| b.strong_count() > 0);
    map.insert(base.to_path_buf(), Arc::downgrade(&bell));
    Some(bell)
}

/// A record present on disk for as long as this value lives, the daemon told of both.
#[derive(Debug)]
pub(crate) struct Announced {
    file: Option<EndpointFile>,
    bell: Option<Arc<Epoch>>,
}

impl Announced {
    /// Writes the record into `endpoints` (the records directory of a domain) and rings.
    pub(crate) fn publish(endpoints: &Path, record: &EndpointRecord) -> std::io::Result<Announced> {
        let file = EndpointFile::publish(endpoints, record)?;
        // The bell lives in the directory of the domain, the parent of its records.
        let bell = endpoints.parent().and_then(bell);
        if let Some(bell) = &bell {
            bell.ring_daemon();
        }
        Ok(Announced { file: Some(file), bell })
    }
}

impl Drop for Announced {
    fn drop(&mut self) {
        // Gone first, then told.
        drop(self.file.take());
        if let Some(bell) = &self.bell {
            bell.ring_daemon();
        }
    }
}
