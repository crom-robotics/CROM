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

//! The writers of every topic of a domain, known once per process: its directory is read
//! once per change, not once per input, and never inside a real-time step (D-152). A step
//! that needs a newer look asks for it and goes on with what is known; the loop that is
//! waiting between cycles takes it.

use crom_shm::{Epoch, Error};
use std::cell::Cell;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, TryLockError, Weak};

// The domains this process uses.
static DOMAINS: Mutex<Vec<Weak<Directory>>> = Mutex::new(Vec::new());

thread_local! {
    // Whether a step of this thread asked for a look: its own loop takes it, no other.
    static WANTED: Cell<bool> = const { Cell::new(false) };
}

/// How much whoever looks can afford.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Look {
    /// Reads the directory if it changed, waiting for whoever is reading it.
    Now,
    /// Between real-time cycles: reads it, but waits for nobody.
    Idle,
    /// Inside a real-time step: only what is known.
    Known,
}

/// The writers of a topic when the counter of the domain said `epoch`.
#[derive(Debug)]
pub(crate) struct Present {
    pub(crate) epoch: u32,
    pub(crate) writers: Option<Arc<[String]>>,
}

#[derive(Debug, Default)]
struct Listed {
    epoch: Option<u32>,
    writers: HashMap<String, Arc<[String]>>,
}

/// The directory of a domain, shared by all that this process has in it.
#[derive(Debug)]
pub(crate) struct Directory {
    base: PathBuf,
    epoch: Epoch,
    // Held while the directory is read, so that it is read once.
    reading: Mutex<()>,
    // Held only to look or to put another in its place.
    listed: Mutex<Listed>,
    wanted: AtomicBool,
}

fn hold<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

fn try_hold<T>(mutex: &Mutex<T>) -> Option<MutexGuard<'_, T>> {
    match mutex.try_lock() {
        Ok(guard) => Some(guard),
        Err(TryLockError::Poisoned(e)) => Some(e.into_inner()),
        Err(TryLockError::WouldBlock) => None,
    }
}

impl Directory {
    /// The one of `base`. Known by its counter: a domain made again is another one.
    pub(crate) fn of(base: &Path) -> Result<Arc<Directory>, Error> {
        let epoch = Epoch::open(base)?;
        let mut domains = hold(&DOMAINS);
        if let Some(known) = domains.iter().filter_map(Weak::upgrade).find(|d| d.epoch.id() == epoch.id()) {
            return Ok(known);
        }
        let made = Arc::new(Directory {
            base: base.to_path_buf(),
            epoch,
            reading: Mutex::new(()),
            listed: Mutex::default(),
            wanted: AtomicBool::new(false),
        });
        domains.retain(|d| d.strong_count() > 0);
        domains.push(Arc::downgrade(&made));
        Ok(made)
    }

    /// The counter of the domain.
    pub(crate) fn epoch(&self) -> &Epoch {
        &self.epoch
    }

    /// The writers of the topic of `key` (`crom_shm::topic_key`) as they are now; `None` if
    /// finding out takes more than `look` affords: it is asked for, and known later.
    pub(crate) fn writers(&self, key: &str, look: Look) -> Result<Option<Present>, Error> {
        let known = match look {
            Look::Known => false,
            Look::Now => self.read(hold(&self.reading)).map(|()| true)?,
            Look::Idle => match try_hold(&self.reading) {
                Some(turn) => self.read(turn).map(|()| true)?,
                None => false,
            },
        };
        let listed = if look == Look::Known { try_hold(&self.listed) } else { Some(hold(&self.listed)) };
        if let Some(listed) = listed {
            if let Some(epoch) = listed.epoch.filter(|epoch| known || *epoch == self.epoch.value()) {
                return Ok(Some(Present { epoch, writers: listed.writers.get(key).cloned() }));
            }
        }
        self.wanted.store(true, Ordering::SeqCst);
        WANTED.with(|wanted| wanted.set(true));
        Ok(None)
    }

    // Reads the directory, unless what is known is up to date.
    fn read(&self, _turn: MutexGuard<'_, ()>) -> Result<(), Error> {
        // Loaded before looking: a change during the reading is seen next time.
        let epoch = self.epoch.value();
        if hold(&self.listed).epoch == Some(epoch) {
            return Ok(());
        }
        let writers = crom_shm::slots(&self.base)?.into_iter().map(|(key, ids)| (key, ids.into())).collect();
        let old = std::mem::replace(&mut *hold(&self.listed), Listed { epoch: Some(epoch), writers });
        drop(old);
        Ok(())
    }
}

/// Between cycles: takes the looks that the steps of this thread asked for, if any.
pub(crate) fn serve() {
    if !WANTED.with(|wanted| wanted.replace(false)) {
        return;
    }
    let asked: Vec<_> =
        hold(&DOMAINS).iter().filter_map(Weak::upgrade).filter(|d| d.wanted.swap(false, Ordering::SeqCst)).collect();
    for directory in asked {
        // Somebody else is at it: what it finds serves too. A failure is told to who reads.
        if let Some(turn) = try_hold(&directory.reading) {
            let _ = directory.read(turn);
        }
    }
}
