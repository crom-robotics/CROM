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

//! A reader its writer has not taken yet (D-170): it reads nothing, its waits end at their
//! time or when the writer closes, and a reader whose segment cannot be mapped is looked at
//! again. The discoverer of a process is one, so this binary has one test, which holds it
//! with a job of its own.
#![cfg(not(loom))]

mod common;

use common::{TestDir, HASH};
use crom_shm::discoverer::{Change, Job};
use crom_shm::{Reader, Writer, WriterConfig};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

// Blocks the discoverer at its next run while held.
#[derive(Default)]
struct Hold {
    held: AtomicBool,
    inside: AtomicBool,
    lock: Mutex<()>,
    gone: Condvar,
}

impl Job for Hold {
    fn run(&self, _: &Change<'_>) -> Option<Duration> {
        let mut lock = self.lock.lock().unwrap();
        while self.held.load(Ordering::SeqCst) {
            self.inside.store(true, Ordering::SeqCst);
            lock = self.gone.wait(lock).unwrap();
        }
        self.inside.store(false, Ordering::SeqCst);
        None
    }
}

impl Hold {
    // Held, once the discoverer is inside.
    fn hold(&self) {
        self.held.store(true, Ordering::SeqCst);
        crom_shm::discoverer::poke();
        let start = Instant::now();
        while !self.inside.load(Ordering::SeqCst) {
            assert!(start.elapsed() < Duration::from_secs(10), "the discoverer was never held");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    fn let_go(&self) {
        let _lock = self.lock.lock().unwrap();
        self.held.store(false, Ordering::SeqCst);
        self.gone.notify_all();
    }
}

// Lets the discoverer go on any way out of the test.
struct LetGo(Arc<Hold>);

impl Drop for LetGo {
    fn drop(&mut self) {
        self.0.let_go();
    }
}

fn writer(dir: &TestDir, name: &str) -> Writer {
    Writer::create(dir.path(), name, &HASH, WriterConfig::new(64, 4)).unwrap()
}

#[test]
fn a_reader_not_taken_reads_nothing_and_its_waits_end() {
    let dir = TestDir::new("held");
    let mut first = writer(&dir, "/held");
    let hold = Arc::new(Hold::default());
    let job: Arc<dyn Job> = hold.clone();
    crom_shm::discoverer::join(dir.path(), &job).unwrap();
    let _go = LetGo(hold.clone());
    first.set(b"a", 0).unwrap();

    // Not taken: nothing read, and a wait ends at its time, not at the message there.
    hold.hold();
    let mut reader = Reader::register(dir.path(), "/held", &HASH).unwrap();
    assert!(!reader.taken());
    assert!(reader.try_get().unwrap().is_none());
    let start = Instant::now();
    assert!(!reader.wait(Duration::from_millis(30)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(30));

    // A writer that closes wakes who waits to be taken: what it left is read.
    let waiting = std::thread::spawn(move || {
        let start = Instant::now();
        let taken = reader.wait_taken(Duration::from_secs(30));
        (reader, taken, start.elapsed())
    });
    std::thread::sleep(Duration::from_millis(50));
    drop(first);
    let (mut reader, taken, took) = waiting.join().unwrap();
    assert!(taken && took < Duration::from_secs(10), "{took:?}");
    assert_eq!(reader.try_get().unwrap().map(|s| s.seq()), Some(1));
    hold.let_go();

    // A reader whose segment cannot be mapped is looked at again until it can.
    let second = writer(&dir, "/again");
    hold.hold();
    let reader = Reader::register(dir.path(), "/again", &HASH).unwrap();
    let hazard = std::fs::read_dir(dir.path())
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .find(|p| {
            p.to_string_lossy().contains("again") && p.extension().is_some_and(|e| e.to_string_lossy().starts_with('h'))
        })
        .expect("the segment of the reader");
    let aside = hazard.with_extension("aside");
    std::fs::rename(&hazard, &aside).unwrap();
    hold.let_go();
    std::thread::sleep(Duration::from_millis(100));
    assert!(!reader.taken(), "taken without its segment");
    std::fs::rename(&aside, &hazard).unwrap();
    assert!(reader.wait_taken(Duration::from_secs(10)));
    drop(second);
}
