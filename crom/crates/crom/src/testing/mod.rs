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

//! Testing what uses CROM as CROM tests itself (D-125 Ext-7): a domain of its own for each
//! test, a daemon of pretend, and waits that say what they waited for.
//!
//! ```no_run
//! let t = crom::testing::TestDomain::new();
//! let domain = t.domain();
//! crom::testing::wait_until(|| true, "nothing", std::time::Duration::from_secs(1));
//! let _daemon = crom::testing::FakeDaemon::of(&domain);
//! ```
//!
//! Never the domain of the user, never one shared with another test: each `TestDomain` has
//! its own directory in `/dev/shm`, removed when it is dropped.

pub mod msg;

use crate::Domain;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

/// A directory of its own in `/dev/shm` for one domain, removed when dropped.
#[derive(Debug)]
pub struct TestDomain {
    /// The directory.
    pub dir: PathBuf,
    /// The number of the domain.
    pub id: u32,
}

impl TestDomain {
    /// A new one, never shared with another test of any process.
    pub fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let n = N.fetch_add(1, Ordering::Relaxed);
        let dir = PathBuf::from(format!("/dev/shm/crom-test-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir, id: 100 + (std::process::id() + n) % 100 }
    }

    /// Its directory, made private, and its number, kept when it goes: for whoever removes
    /// the directory (the bindings' tests, D-163).
    pub fn keep(mut self) -> (PathBuf, u32) {
        let _ = self.domain();
        // Its path moves out: dropped without one, it removes nothing (and leaks nothing).
        (std::mem::take(&mut self.dir), self.id)
    }

    /// The domain, made private (its directory exists).
    pub fn domain(&self) -> Domain {
        let domain = Domain::with_dir(self.id, &self.dir).expect("a domain in /dev/shm");
        let _ = domain.ensure_private();
        domain
    }
}

impl Default for TestDomain {
    fn default() -> Self {
        TestDomain::new()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        if !self.dir.as_os_str().is_empty() {
            let _ = std::fs::remove_dir_all(&self.dir);
        }
    }
}

/// Runs `f` when dropped, also when a panic unwinds: see [`crom_shm::guard::defer`].
pub use crom_shm::guard::{defer, Defer};

/// Asks the components `nodes` of `domain` to shut down if dropped while a panic unwinds: a
/// run a test ends by a transition, or that ends by its own stages, never outlives a failed
/// assertion, and the scope that joins it returns (`let _end = shutdown_on_panic(&d, &["/a"]);`
/// before the run is spawned). Nothing here panics again.
pub fn shutdown_on_panic<'a>(domain: &'a Domain, nodes: &'a [&'a str]) -> Defer<impl FnOnce() + 'a> {
    defer(move || {
        if std::thread::panicking() {
            for node in nodes {
                let _ = crate::manage::transition(domain, node, crate::Transition::Shutdown, Duration::from_secs(5));
            }
        }
    })
}

/// Waits until `condition` is true, at most `timeout`; if it never is, panics saying `what`
/// it waited for.
pub fn wait_until(mut condition: impl FnMut() -> bool, what: &str, timeout: Duration) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if condition() {
            return;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(condition(), "timed out after {timeout:?} waiting for {what}");
}

/// A daemon of pretend: it holds the lock of the daemon of a domain, as `cromd` does, so
/// that what needs one finds one (a pin of the clock), without doing anything a daemon
/// does. Let go when dropped.
#[derive(Debug)]
pub struct FakeDaemon {
    // Held while it lives: what makes it a daemon to the others.
    _lock: crom_shm::FileLock,
}

impl FakeDaemon {
    /// Holds the lock of the daemon of `domain`, or says why it cannot (a daemon holds it).
    pub fn try_of(domain: &Domain) -> Result<FakeDaemon, crate::Error> {
        let lock = crom_shm::FileLock::try_acquire(&domain.daemon_lock())
            .map_err(crate::Error::Io)?
            .ok_or_else(|| crate::Error::Argument("a daemon holds the lock of this domain".into()))?;
        Ok(FakeDaemon { _lock: lock })
    }

    /// Holds the lock of the daemon of `domain`; panics if a daemon holds it already.
    pub fn of(domain: &Domain) -> FakeDaemon {
        let lock = crom_shm::FileLock::try_acquire(&domain.daemon_lock())
            .expect("the lock of the daemon")
            .expect("no daemon in a test domain");
        FakeDaemon { _lock: lock }
    }
}
