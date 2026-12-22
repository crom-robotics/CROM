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

//! The record of who did what (D-140), kept on disk by the daemon: the ring of the domain
//! lives in memory and comes round; what it held goes to pieces in
//! `$XDG_STATE_HOME/crom/audit/<domain>` as it comes. Asleep until an entry is written.

use crate::blackbox::Pieces;
use crom::Domain;
use crom_shm::blackbox::BoxRing;
use crom_shm::boxring::Read;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

// Each piece on disk; the newest few are kept (crom::blackbox::disk::PIECES).
const PIECE: u64 = 1 << 20;

/// The thread that keeps the record of a domain on disk.
pub(crate) struct Keeper {
    stop: Arc<AtomicBool>,
    ring: Arc<BoxRing>,
    worker: Option<crom_shm::Worker>,
}

impl Keeper {
    /// Starts keeping the record of `domain`.
    pub(crate) fn start(domain: &Domain) -> std::io::Result<Keeper> {
        let ring = BoxRing::open_named(domain.shm_dir(), crom_shm::names::AUDIT, crom::audit::RING_BYTES)
            .map_err(|e| std::io::Error::other(e.to_string()))?;
        let ring = Arc::new(ring);
        let dir = crom::audit::dir(domain);
        if domain.in_default_dir() {
            use std::os::unix::fs::DirBuilderExt;
            std::fs::DirBuilder::new().recursive(true).mode(0o700).create(&dir)?;
        } else {
            // Inside the domain: never made again once removed (D-142).
            crom_shm::files::subdir(&dir)?;
        }
        let mut pieces = Pieces::open(&dir, PIECE)?;
        let stop = Arc::new(AtomicBool::new(false));
        let (r, halt) = (ring.clone(), stop.clone());
        let worker = crom_shm::Worker::spawn("crom-audit", move |_| {
            let pulse = crate::health::register("audit", || {});
            let mut at = r.archived();
            if at > r.cursor() {
                at = 0;
            }
            let mut seen = r.important();
            loop {
                pulse.answer();
                let ending = halt.load(Ordering::SeqCst);
                if !ending {
                    r.wait_important(seen, Duration::from_secs(1));
                }
                seen = r.important();
                loop {
                    match r.read(at) {
                        Read::Good(record, next) => {
                            pieces.push(&record);
                            at = next;
                        }
                        Read::NotYet if at < r.cursor() => match r.resync(at + 1) {
                            Some(next) => at = next,
                            None => break,
                        },
                        Read::NotYet => break,
                        Read::Bad => at = r.resync(at).unwrap_or_else(|| r.cursor()),
                    }
                }
                // Synced: what was done must survive a fall of the machine.
                if pieces.flush(true).is_ok() {
                    r.set_archived(at);
                }
                if ending {
                    return;
                }
            }
        })?;
        Ok(Keeper { stop, ring, worker: Some(worker) })
    }

    /// Why its thread ended, if a panic ended it.
    pub(crate) fn died(&self) -> Option<String> {
        self.worker.as_ref().and_then(crom_shm::Worker::died)
    }
}

impl Drop for Keeper {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        self.ring.alarm();
        drop(self.worker.take());
    }
}
