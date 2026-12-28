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

//! Watchers of a slot (D-156): woken by its publications as a reader is, they read nothing and
//! are not readers.

#![cfg(not(loom))]

mod common;

use std::time::{Duration, Instant};

use common::{wait_until_blocked, TestDir, HASH};
use crom_shm::{inspect, Reader, Watcher, Writer, WriterConfig};

const SLOT: &str = "/watched";
const PROMPT: Duration = Duration::from_secs(5);

fn slot(dir: &TestDir, max_readers: u32) -> Writer {
    Writer::create(dir.path(), SLOT, &HASH, WriterConfig::new(256, max_readers)).unwrap()
}

#[test]
fn a_watcher_sees_the_newest_sequence_and_is_not_a_reader() {
    let dir = TestDir::new("watcher");
    let mut writer = slot(&dir, 4);
    let mut watcher = Watcher::open(dir.path(), SLOT).unwrap();
    assert_eq!(watcher.latest(), 0);
    assert!(!watcher.closed());
    writer.set(b"a", 1).unwrap();
    writer.set(b"b", 2).unwrap();
    assert_eq!(watcher.latest(), 2);
    // Not a reader: not counted by its writer nor listed; counted as a watcher.
    assert_eq!(writer.readers(), 0);
    let _reader = Reader::connect(dir.path(), SLOT, &HASH).unwrap();
    assert_eq!(writer.readers(), 1);
    let info = inspect(dir.path(), SLOT).unwrap();
    assert_eq!((info.readers.len(), info.watchers), (1, 1));
    // Whatever the type: it reads none.
    let other = Writer::create(dir.path(), "/other", &[7; 32], WriterConfig::new(64, 2)).unwrap();
    assert!(Watcher::open(dir.path(), "/other").is_ok());
    assert!(format!("{watcher:?}").contains("latest: 2"));
    // At once when something is newer than what was seen; not when nothing is.
    let started = Instant::now();
    assert!(Watcher::wait_any(std::slice::from_mut(&mut watcher), &[1], None, None, &[], PROMPT).unwrap());
    assert!(!Watcher::wait_any(std::slice::from_mut(&mut watcher), &[2], None, None, &[], Duration::from_millis(20))
        .unwrap());
    assert!(started.elapsed() < PROMPT);
    drop(other);
    // Its writer closes the slot: said, and a wait ends.
    drop(writer);
    assert!(watcher.closed());
    assert!(!Watcher::wait_any(std::slice::from_mut(&mut watcher), &[2], None, None, &[], PROMPT).unwrap());
    assert!(Watcher::open(dir.path(), "/nowhere").is_err());
}

#[test]
fn the_writer_wakes_a_watcher_that_sleeps_on_several_slots() {
    let dir = TestDir::new("wake");
    let mut first = slot(&dir, 2);
    let mut second = Writer::create(dir.path(), "/second", &HASH, WriterConfig::new(256, 2)).unwrap();
    first.set(b"x", 1).unwrap();
    let mut watchers = vec![Watcher::open(dir.path(), SLOT).unwrap(), Watcher::open(dir.path(), "/second").unwrap()];
    let seen = [watchers[0].latest(), watchers[1].latest()];
    let sleeper = std::thread::spawn(move || {
        let started = Instant::now();
        let woke = Watcher::wait_any(&mut watchers, &seen, None, None, &[], Duration::from_secs(60)).unwrap();
        (woke, started.elapsed())
    });
    // Asleep in the kernel, then woken by the second slot's writer once its table has the
    // watcher (D-170): before that, the watcher sleeps on the registry, and the writer wakes
    // nobody (a loaded machine runs the discoverer later; 16.18: ordered by what it says).
    wait_until_blocked(&dir, 2);
    let deadline = Instant::now() + Duration::from_secs(30);
    while second.scanned_readers() < 1 {
        assert!(Instant::now() < deadline, "the discoverer never took the watcher");
        std::thread::sleep(Duration::from_millis(1));
    }
    second.set(b"y", 1).unwrap();
    let (woke, took) = sleeper.join().unwrap();
    assert!(woke && took < PROMPT, "{woke} after {took:?}");
    assert!(second.wake_count() >= 1, "the writer woke it");
    // Nobody sleeps: publishing wakes nobody (no system call on the path of the writer).
    let before = first.wake_count();
    first.set(b"z", 2).unwrap();
    assert_eq!(first.wake_count(), before);
}

#[test]
fn a_watcher_takes_a_place_of_the_readers() {
    let dir = TestDir::new("places");
    let _writer = slot(&dir, 1);
    let _watcher = Watcher::open(dir.path(), SLOT).unwrap();
    assert!(Reader::connect(dir.path(), SLOT, &HASH).is_err(), "the only place is the watcher's");
}

#[test]
fn a_bell_wakes_who_waits_on_it_and_a_ring_before_the_wait_is_not_lost() {
    // D-161: a trigger raised in one thread for an activity that waits in another.
    use crom_shm::{Bell, Reader};
    let bell = std::sync::Arc::new(Bell::new());
    let seen = bell.rung();
    // Rung before the wait: seen at once.
    bell.ring();
    assert!(Reader::wait_any_or::<&Reader>(&[], None, None, &[(&bell, seen)], Duration::from_secs(60)).unwrap());
    // Rung while it sleeps: it wakes.
    let seen = bell.rung();
    let ringer = {
        let bell = bell.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(30));
            bell.ring();
        })
    };
    let start = std::time::Instant::now();
    assert!(Reader::wait_any_or::<&Reader>(&[], None, None, &[(&bell, seen)], Duration::from_secs(60)).unwrap());
    assert!(start.elapsed() < Duration::from_secs(5));
    ringer.join().unwrap();
    // Nobody rings: the wait ends at its timeout, saying nothing came.
    let seen = bell.rung();
    assert!(!Reader::wait_any_or::<&Reader>(&[], None, None, &[(&bell, seen)], Duration::from_millis(20)).unwrap());
}
