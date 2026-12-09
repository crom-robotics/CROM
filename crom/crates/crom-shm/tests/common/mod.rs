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

//! Shared helpers of the integration tests.
#![allow(dead_code)]

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

/// Type hash used by most tests.
pub const HASH: [u8; 32] = [7; 32];

static COUNTER: AtomicU32 = AtomicU32::new(0);

/// A unique directory under /dev/shm that must be empty when dropped.
pub struct TestDir(PathBuf);

impl TestDir {
    pub fn new(tag: &str) -> Self {
        let n = COUNTER.fetch_add(1, Ordering::SeqCst);
        let path = PathBuf::from(format!("/dev/shm/crom-shm-test-{}-{n}-{tag}", std::process::id()));
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }

    pub fn path(&self) -> &Path {
        &self.0
    }

    /// Sorted names of the files in the directory.
    pub fn files(&self) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(&self.0)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            // The change counter of the directory stays for as long as the directory.
            .filter(|name| name != ".epoch" && name != "lifelines")
            .collect();
        names.sort();
        names
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let left = self.files();
        let _ = std::fs::remove_dir_all(&self.0);
        if !std::thread::panicking() {
            assert!(left.is_empty(), "leftover files: {left:?}");
        }
    }
}

/// Payload whose every byte depends on `seq`, with `seq` in the first 8 bytes.
pub fn fill(buf: &mut [u8], seq: u64) {
    buf.fill((seq % 251) as u8);
    if buf.len() >= 8 {
        buf[..8].copy_from_slice(&seq.to_le_bytes());
    }
}

/// Checks a payload written by `fill`; returns a description of the damage.
pub fn check(buf: &[u8], seq: u64) -> Result<(), String> {
    let body = if buf.len() >= 8 {
        let found = u64::from_le_bytes(buf[..8].try_into().unwrap());
        if found != seq {
            return Err(format!("embedded seq {found} != {seq}"));
        }
        &buf[8..]
    } else {
        buf
    };
    match body.iter().position(|&b| b != (seq % 251) as u8) {
        Some(at) => Err(format!("torn payload at byte {} of seq {seq}", at + 8)),
        None => Ok(()),
    }
}

/// Length used for sample `seq`: sweeps 0..=capacity including both ends.
pub fn len_for(seq: u64, capacity: usize) -> usize {
    match seq % 5 {
        0 => capacity,
        1 => 0,
        _ => (seq as usize).wrapping_mul(2_654_435_761) % (capacity + 1),
    }
}

/// How many readers of the directory announce they are blocked in `wait`.
///
/// Reads the `waiting` word (offset 12) of every hazard file, as the writer does.
pub fn blocked_readers(dir: &TestDir) -> usize {
    dir.files()
        .iter()
        .filter(|name| name.rsplit('.').next().is_some_and(|ext| ext.starts_with('h')))
        .filter(|name| {
            let bytes = std::fs::read(dir.path().join(name)).unwrap_or_default();
            bytes.len() >= 16 && bytes[12..16] != [0; 4]
        })
        .count()
}

/// Waits until exactly `n` readers are blocked (or about to: both must work).
pub fn wait_until_blocked(dir: &TestDir, n: usize) {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
    while blocked_readers(dir) != n {
        assert!(std::time::Instant::now() < deadline, "{} readers blocked, expected {n}", blocked_readers(dir));
        std::thread::sleep(std::time::Duration::from_micros(200));
    }
}
