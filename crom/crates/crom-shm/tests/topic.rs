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

//! Topics with several writers: slot names, the directory epoch and waiting on many slots.
#![cfg(not(loom))]

mod common;

use std::sync::mpsc;
use std::time::{Duration, Instant};

use common::{TestDir, HASH};
use crom_shm::{slot_name, valid_writer_id, writers, Epoch, Error, Reader, Writer, WriterConfig};

/// Far longer than any test needs; a wait that lasts this long is a lost wake-up.
const LONG: Duration = Duration::from_secs(120);
/// Generous bound for "returned promptly" on a loaded machine.
const PROMPT: Duration = Duration::from_secs(5);
/// Hard limit of any blocking step of a test.
const HARD: Duration = Duration::from_secs(60);

fn writer(dir: &TestDir, topic: &str, id: &str) -> Writer {
    Writer::create(dir.path(), &slot_name(topic, id).unwrap(), &HASH, WriterConfig::new(64, 4)).unwrap()
}

fn reader(dir: &TestDir, topic: &str, id: &str) -> Reader {
    Reader::connect(dir.path(), &slot_name(topic, id).unwrap(), &HASH).unwrap()
}

/// Runs `body` on a thread and fails the test if it does not finish in time.
fn within<T: Send + 'static>(limit: Duration, body: impl FnOnce() -> T + Send + 'static) -> T {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let _ = tx.send(body());
    });
    rx.recv_timeout(limit).expect("blocked past the hard limit")
}

#[test]
fn writer_ids() {
    for good in ["a", "0", "gw", "1234-0", "A_b-9", &"x".repeat(64)] {
        assert!(valid_writer_id(good), "{good:?}");
        assert_eq!(slot_name("/t", good).unwrap(), format!("/t#{good}"));
    }
    for bad in ["", " ", "a b", "a.b", "a#b", "a/b", "a%b", "ñ", "a\0", &"x".repeat(65)] {
        assert!(!valid_writer_id(bad), "{bad:?}");
        assert!(matches!(slot_name("/t", bad), Err(Error::InvalidName)), "{bad:?}");
    }
    // The topic itself cannot carry the separator, be empty or be too long for a file name.
    assert!(matches!(slot_name("/a#b", "w"), Err(Error::InvalidName)));
    assert!(matches!(slot_name("", "w"), Err(Error::InvalidName)));
    assert!(matches!(slot_name(&format!("/{}", "t".repeat(250)), "w"), Err(Error::InvalidName)));
}

#[test]
fn listing_the_writers_of_a_topic() {
    let dir = TestDir::new("listing");
    assert!(writers(dir.path(), "/scan").unwrap().is_empty());
    assert!(writers(&dir.path().join("missing"), "/scan").unwrap().is_empty(), "a missing directory has none");
    // A file where the directory should be: an error, not "no writers".
    std::fs::write(dir.path().join("file"), b"x").unwrap();
    assert!(matches!(writers(&dir.path().join("file"), "/scan"), Err(Error::Io(_))));
    assert!(matches!(crom_shm::writers_of(&dir.path().join("file"), ["/scan"]), Err(Error::Io(_))));
    std::fs::remove_file(dir.path().join("file")).unwrap();
    assert!(matches!(writers(dir.path(), "/a#b"), Err(Error::InvalidName)));
    assert!(matches!(writers(dir.path(), ""), Err(Error::InvalidName)));

    let b = writer(&dir, "/scan", "b");
    let a = writer(&dir, "/scan", "a");
    let gw = writer(&dir, "/scan", "gw");
    // Topics whose names start or end alike are other topics.
    let _longer = writer(&dir, "/scan2", "a");
    let _nested = writer(&dir, "/scan/front", "a");
    let _shorter = writer(&dir, "/sca", "n");
    // A reader adds files to the slot, not writers to the topic.
    let _reader = reader(&dir, "/scan", "a");
    assert_eq!(writers(dir.path(), "/scan").unwrap(), ["a", "b", "gw"]);
    assert_eq!(writers(dir.path(), "/scan2").unwrap(), ["a"]);
    assert_eq!(writers(dir.path(), "/scan/front").unwrap(), ["a"]);
    assert_eq!(writers(dir.path(), "/sca").unwrap(), ["n"]);
    assert!(writers(dir.path(), "/s").unwrap().is_empty());

    drop(b);
    assert_eq!(writers(dir.path(), "/scan").unwrap(), ["a", "gw"]);
    drop((a, gw));
    assert!(writers(dir.path(), "/scan").unwrap().is_empty());
}

#[test]
fn files_that_are_not_slots_are_not_writers() {
    let dir = TestDir::new("garbage");
    let _w = writer(&dir, "/t", "real");
    let stray = ["%2Ft%23.data", "%2Ft%23a.b.data", "%2Ft%23bad id.data", "%2Ft%23x.dat", "%2Ft.data", "%2Ft%23"];
    for name in stray {
        std::fs::write(dir.path().join(name), b"x").unwrap();
    }
    assert_eq!(writers(dir.path(), "/t").unwrap(), ["real"]);
    for name in stray {
        std::fs::remove_file(dir.path().join(name)).unwrap();
    }
}

// Verifies SR-24.
#[test]
fn the_epoch_moves_when_slots_come_and_go() {
    let dir = TestDir::new("epoch");
    let epoch = Epoch::open(dir.path()).unwrap();
    let other = Epoch::open(dir.path()).unwrap();
    let start = epoch.value();
    assert_eq!(other.value(), start, "every mapping sees the same counter");
    assert!(format!("{epoch:?}").contains("Epoch"));

    let w = writer(&dir, "/t", "a");
    let created = epoch.value();
    assert_ne!(created, start, "a new slot");
    // Publishing and reading are not changes of the directory.
    let mut w = w;
    w.set(b"x", 1).unwrap();
    let mut r = reader(&dir, "/t", "a");
    assert!(r.get().is_some());
    drop(r);
    assert_eq!((epoch.value(), other.value()), (created, created));

    drop(w);
    let closed = epoch.value();
    assert_ne!(closed, created, "a slot closed");
    other.bump();
    assert_eq!(epoch.value(), closed.wrapping_add(1));
    // Removing nothing changes nothing.
    assert!(!crom_shm::remove_stale(dir.path(), &slot_name("/t", "a").unwrap()).unwrap());
    assert_eq!(epoch.value(), closed.wrapping_add(1));
}

#[test]
fn opening_the_epoch_makes_its_file_and_never_its_directory() {
    let dir = TestDir::new("epochdir");
    let nested = dir.path().join("deeper/still");
    // A domain that is not there is not made (D-142).
    assert!(Epoch::open(&nested).is_err());
    assert!(!dir.path().join("deeper").exists());
    std::fs::create_dir_all(&nested).unwrap();
    let epoch = Epoch::open(&nested).unwrap();
    assert_eq!(epoch.value(), 0);
    epoch.bump();
    assert_eq!(Epoch::open(&nested).unwrap().value(), 1, "the value lives in the file");
    drop(epoch);
    std::fs::remove_dir_all(dir.path().join("deeper")).unwrap();
    // A path that is a file cannot hold an epoch.
    std::fs::write(dir.path().join("file"), b"x").unwrap();
    assert!(Epoch::open(&dir.path().join("file")).is_err());
    std::fs::remove_file(dir.path().join("file")).unwrap();
}

#[test]
fn waiting_on_the_epoch() {
    let dir = TestDir::new("epochwait");
    let epoch = Epoch::open(dir.path()).unwrap();
    let seen = epoch.value();
    // Nothing changes: the timeout is the bound.
    let start = Instant::now();
    assert!(!epoch.wait(seen, Duration::from_millis(60)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(50), "{:?}", start.elapsed());
    assert!(!epoch.wait(seen, Duration::ZERO).unwrap());
    // Already changed: no sleep.
    epoch.bump();
    let start = Instant::now();
    assert!(epoch.wait(seen, LONG).unwrap());
    assert!(start.elapsed() < PROMPT);

    // A bump from elsewhere wakes the sleeper.
    let seen = epoch.value();
    let path = dir.path().to_path_buf();
    let bumper = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(60));
        Epoch::open(&path).unwrap().bump();
    });
    let start = Instant::now();
    let changed = within(HARD, move || {
        let changed = epoch.wait(seen, LONG).unwrap();
        (changed, epoch)
    });
    assert!(changed.0);
    assert!(start.elapsed() < PROMPT, "{:?}", start.elapsed());
    bumper.join().unwrap();
}

#[test]
fn the_current_sample_is_the_one_pinned() {
    let dir = TestDir::new("current");
    let mut w = writer(&dir, "/t", "a");
    let mut r = reader(&dir, "/t", "a");
    assert!(r.current().is_none(), "nothing read yet");
    w.set(b"first", 11).unwrap();
    assert!(r.current().is_none(), "published but not read");

    let (seq, stamp, time) = {
        let s = r.get().unwrap();
        assert_eq!(s.bytes(), b"first");
        (s.seq(), s.stamp(), s.write_time())
    };
    let c = r.current().unwrap();
    assert_eq!((c.bytes(), c.seq(), c.stamp(), c.write_time()), (&b"first"[..], seq, stamp, time));

    // The writer moves on, many times over; what the reader holds does not change.
    for i in 0..20u8 {
        w.set(&[i; 40], 12).unwrap();
    }
    let c = r.current().unwrap();
    assert_eq!((c.bytes(), c.seq(), c.stamp()), (&b"first"[..], 1, 11));
    assert!(r.updated());
    // A new read replaces it.
    assert_eq!(r.get().unwrap().seq(), 21);
    let c = r.current().unwrap();
    assert_eq!((c.bytes(), c.seq()), (&[19u8; 40][..], 21));
    // An empty payload is a sample too.
    w.set(b"", 13).unwrap();
    r.get().unwrap();
    assert_eq!(r.current().unwrap().bytes(), b"");
    // Released: nothing is held.
    r.release();
    assert!(r.current().is_none());
    // It outlives the writer.
    r.get().unwrap();
    drop(w);
    assert_eq!(r.current().unwrap().stamp(), 13);
}

#[test]
fn wait_any_returns_at_once_when_something_is_pending() {
    let dir = TestDir::new("anypending");
    let _a = writer(&dir, "/t", "a");
    let mut b = writer(&dir, "/t", "b");
    let (ra, mut rb) = (reader(&dir, "/t", "a"), reader(&dir, "/t", "b"));
    b.set(b"x", 1).unwrap();
    let start = Instant::now();
    assert!(Reader::wait_any(&[&ra, &rb], None, LONG).unwrap());
    assert!(Reader::wait_any(&[&ra, &rb], None, Duration::ZERO).unwrap());
    assert!(start.elapsed() < PROMPT);
    assert_eq!(b.wake_count(), 0, "nobody slept");
    // Once read, there is nothing pending any more.
    rb.get().unwrap();
    assert!(!Reader::wait_any(&[&ra, &rb], None, Duration::ZERO).unwrap());
}

#[test]
fn wait_any_times_out() {
    let dir = TestDir::new("anytimeout");
    let _a = writer(&dir, "/t", "a");
    let _b = writer(&dir, "/t", "b");
    let (ra, rb) = (reader(&dir, "/t", "a"), reader(&dir, "/t", "b"));
    let epoch = Epoch::open(dir.path()).unwrap();
    for with_epoch in [false, true] {
        let e = with_epoch.then(|| (&epoch, epoch.value()));
        let start = Instant::now();
        assert!(!Reader::wait_any(&[&ra, &rb], e, Duration::from_millis(80)).unwrap());
        let took = start.elapsed();
        assert!(took >= Duration::from_millis(70) && took < PROMPT, "{took:?}");
    }
    // No slots at all: with an epoch it sleeps on it, without one it just sleeps.
    for with_epoch in [false, true] {
        let e = with_epoch.then(|| (&epoch, epoch.value()));
        let start = Instant::now();
        assert!(!Reader::wait_any::<&Reader>(&[], e, Duration::from_millis(60)).unwrap());
        let took = start.elapsed();
        assert!(took >= Duration::from_millis(50) && took < PROMPT, "{took:?}");
    }
}

#[test]
fn wait_any_is_woken_by_whichever_writer_publishes() {
    let dir = TestDir::new("anywoken");
    let ids = ["a", "b", "c", "d"];
    let mut ws: Vec<Writer> = ids.iter().map(|id| writer(&dir, "/t", id)).collect();
    let mut rs: Vec<Reader> = ids.iter().map(|id| reader(&dir, "/t", id)).collect();
    for round in 0..12 {
        let who = (round * 3 + 1) % ids.len();
        let start = Instant::now();
        let (woken, back) = std::thread::scope(|scope| {
            let publisher = scope.spawn(|| {
                std::thread::sleep(Duration::from_millis(30));
                ws[who].set(&[round as u8], 0).unwrap();
            });
            let refs: Vec<&Reader> = rs.iter().collect();
            let woken = Reader::wait_any(&refs, None, LONG).unwrap();
            publisher.join().unwrap();
            (woken, start.elapsed())
        });
        assert!(woken);
        assert!(back >= Duration::from_millis(20) && back < PROMPT, "{back:?}");
        // Exactly the slot that was written has news.
        let updated: Vec<usize> = rs.iter().enumerate().filter(|(_, r)| r.updated()).map(|(i, _)| i).collect();
        assert_eq!(updated, [who]);
        assert_eq!(rs[who].get().unwrap().bytes(), [round as u8]);
    }
    // Each publication found a sleeper: a wake-up system call each, and none without one.
    let wakes: u64 = ws.iter().map(Writer::wake_count).sum();
    assert_eq!(wakes, 12);
    for w in &mut ws {
        w.set(b"quiet", 0).unwrap();
    }
    assert_eq!(ws.iter().map(Writer::wake_count).sum::<u64>(), 12, "nobody was waiting");
}

// Verifies SR-24.
#[test]
fn wait_any_ends_when_the_epoch_moves() {
    let dir = TestDir::new("anyepoch");
    let _a = writer(&dir, "/t", "a");
    let ra = reader(&dir, "/t", "a");
    let epoch = Epoch::open(dir.path()).unwrap();
    let seen = epoch.value();
    let start = Instant::now();
    std::thread::scope(|scope| {
        scope.spawn(|| {
            std::thread::sleep(Duration::from_millis(40));
            // A new writer in the directory.
            let late = writer(&dir, "/t", "late");
            std::thread::sleep(Duration::from_millis(100));
            drop(late);
        });
        // Not updated, but the caller must look at the directory again.
        assert!(!Reader::wait_any(&[&ra], Some((&epoch, seen)), LONG).unwrap());
    });
    assert!(start.elapsed() < PROMPT, "{:?}", start.elapsed());
    assert_ne!(epoch.value(), seen);
    // With a stale value it does not even sleep.
    let start = Instant::now();
    assert!(!Reader::wait_any(&[&ra], Some((&epoch, seen)), LONG).unwrap());
    assert!(start.elapsed() < PROMPT);
}

// Verifies SR-24.
#[test]
fn wait_any_ends_when_a_writer_closes_and_skips_closed_slots_afterwards() {
    let dir = TestDir::new("anyclosed");
    let a = writer(&dir, "/t", "a");
    let mut b = writer(&dir, "/t", "b");
    let (ra, rb) = (reader(&dir, "/t", "a"), reader(&dir, "/t", "b"));
    let start = Instant::now();
    std::thread::scope(|scope| {
        scope.spawn(|| {
            std::thread::sleep(Duration::from_millis(40));
            drop(a);
        });
        assert!(!Reader::wait_any(&[&ra, &rb], None, LONG).unwrap(), "a close is not data");
    });
    assert!(start.elapsed() < PROMPT, "{:?}", start.elapsed());
    assert!(!ra.writer_alive());

    // The closed slot no longer ends the wait: the live one does, when it publishes.
    let start = Instant::now();
    assert!(!Reader::wait_any(&[&ra, &rb], None, Duration::from_millis(60)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(50));
    std::thread::scope(|scope| {
        scope.spawn(|| {
            std::thread::sleep(Duration::from_millis(40));
            b.set(b"alive", 0).unwrap();
        });
        assert!(Reader::wait_any(&[&ra, &rb], None, LONG).unwrap());
    });
    // Only closed slots: nothing can wake it, the timeout is the bound.
    drop(b);
    let start = Instant::now();
    let mut rb = rb;
    rb.get().unwrap();
    assert!(!Reader::wait_any(&[&ra, &rb], None, Duration::from_millis(60)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(50) && start.elapsed() < PROMPT);
}

#[test]
fn wait_any_handles_more_slots_than_the_kernel_takes_at_once() {
    // Beyond 128 words the kernel call is not used: the wait polls and still works.
    let dir = TestDir::new("anymany");
    const N: usize = 140;
    let mut ws: Vec<Writer> = (0..N).map(|i| writer(&dir, "/many", &format!("w{i}"))).collect();
    let rs: Vec<Reader> = (0..N).map(|i| reader(&dir, "/many", &format!("w{i}"))).collect();
    let refs: Vec<&Reader> = rs.iter().collect();
    let start = Instant::now();
    assert!(!Reader::wait_any(&refs, None, Duration::from_millis(60)).unwrap());
    assert!(start.elapsed() >= Duration::from_millis(50) && start.elapsed() < PROMPT);
    let start = Instant::now();
    std::thread::scope(|scope| {
        scope.spawn(|| {
            std::thread::sleep(Duration::from_millis(40));
            ws[N - 1].set(b"last one", 0).unwrap();
        });
        assert!(Reader::wait_any(&refs, None, LONG).unwrap());
    });
    assert!(start.elapsed() < PROMPT, "{:?}", start.elapsed());
    assert!(rs[N - 1].updated());
}

// With an epoch, more words than the kernel takes: the wait is polled, and a new writer of
// the topic still ends it.
// A file whose name is not text is not a writer, and does not hide the others.
// Verifies SR-24.
#[test]
fn a_name_that_is_not_text_is_not_a_writer() {
    use std::os::unix::ffi::OsStrExt;
    let dir = TestDir::new("listbytes");
    let _w = writer(&dir, "/scan", "w1");
    let odd = dir.path().join(std::ffi::OsStr::from_bytes(b"%2Fscan%23\xff\xfe.data"));
    std::fs::write(&odd, b"x").unwrap();
    assert_eq!(writers(dir.path(), "/scan").unwrap(), ["w1"]);
    std::fs::remove_file(odd).unwrap();
}

// Verifies SR-24.
#[test]
fn wait_any_on_more_slots_than_the_kernel_takes_still_ends_when_the_epoch_moves() {
    let dir = TestDir::new("anymanyepoch");
    const N: usize = 140;
    let _ws: Vec<Writer> = (0..N).map(|i| writer(&dir, "/many", &format!("w{i}"))).collect();
    let rs: Vec<Reader> = (0..N).map(|i| reader(&dir, "/many", &format!("w{i}"))).collect();
    let refs: Vec<&Reader> = rs.iter().collect();
    let epoch = Epoch::open(dir.path()).unwrap();
    let seen = epoch.value();
    let start = Instant::now();
    std::thread::scope(|scope| {
        scope.spawn(|| {
            std::thread::sleep(Duration::from_millis(40));
            epoch.bump();
        });
        assert!(!Reader::wait_any(&refs, Some((&epoch, seen)), LONG).unwrap());
    });
    assert!(start.elapsed() < PROMPT, "{:?}", start.elapsed());
}

// Verifies SR-16.
#[test]
fn many_waiters_on_many_slots_lose_no_wake_up() {
    // Readers block on all slots while writers publish at random: every publication
    // must be seen without waiting for a timeout.
    let dir = TestDir::new("anystress");
    const WRITERS: usize = 3;
    const ROUNDS: u64 = 400;
    let ids = ["a", "b", "c"];
    let mut ws: Vec<Writer> = ids.iter().map(|id| writer(&dir, "/s", id)).collect();
    std::thread::scope(|scope| {
        let mut waiters = Vec::new();
        for _ in 0..3 {
            let mut rs: Vec<Reader> = ids.iter().map(|id| reader(&dir, "/s", id)).collect();
            waiters.push(scope.spawn(move || {
                let mut seen = [0u64; WRITERS];
                let start = Instant::now();
                while seen.iter().any(|s| *s < ROUNDS) {
                    assert!(start.elapsed() < HARD, "stuck at {seen:?}");
                    let refs: Vec<&Reader> = rs.iter().collect();
                    // A lost wake-up would show as a wait that lasts until this timeout.
                    let t = Instant::now();
                    let woken = Reader::wait_any(&refs, None, Duration::from_secs(20)).unwrap();
                    assert!(woken && t.elapsed() < Duration::from_secs(10), "lost wake-up at {seen:?}");
                    for (i, r) in rs.iter_mut().enumerate() {
                        if r.updated() {
                            let seq = r.get().unwrap().seq();
                            assert!(seq > seen[i]);
                            seen[i] = seq;
                        }
                    }
                }
            }));
        }
        scope.spawn(move || {
            for n in 0..ROUNDS {
                for (i, w) in ws.iter_mut().enumerate() {
                    w.set(&n.to_le_bytes(), 0).unwrap();
                    if (n as usize + i) % 7 == 0 {
                        std::thread::sleep(Duration::from_micros(200));
                    }
                }
            }
            // Keep the slots open until every waiter has the last sample.
            std::thread::sleep(Duration::from_millis(500));
        });
        for w in waiters {
            w.join().unwrap();
        }
    });
}
