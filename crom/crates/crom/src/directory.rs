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

//! The counter of a domain, opened once per process and shared by all that it has in it. The
//! writers of its topics are followed by the discoverer of the process (D-170,
//! `crom_shm::discoverer`), never by the threads that read them.

use crom_shm::{Epoch, Error};
use std::path::Path;
use std::sync::{Arc, Mutex, MutexGuard, Weak};

// The domains this process uses.
static DOMAINS: Mutex<Vec<Weak<Directory>>> = Mutex::new(Vec::new());

/// The counter of a domain, shared by all that this process has in it.
#[derive(Debug)]
pub(crate) struct Directory {
    epoch: Epoch,
}

fn hold<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

impl Directory {
    /// The one of `base`. Known by its counter: a domain made again is another one.
    pub(crate) fn of(base: &Path) -> Result<Arc<Directory>, Error> {
        let epoch = Epoch::open(base)?;
        let mut domains = hold(&DOMAINS);
        if let Some(known) = domains.iter().filter_map(Weak::upgrade).find(|d| d.epoch.id() == epoch.id()) {
            return Ok(known);
        }
        let made = Arc::new(Directory { epoch });
        domains.retain(|d| d.strong_count() > 0);
        domains.push(Arc::downgrade(&made));
        Ok(made)
    }

    /// The counter of the domain.
    pub(crate) fn epoch(&self) -> &Epoch {
        &self.epoch
    }
}
