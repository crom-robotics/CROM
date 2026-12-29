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

//! The lock that keeps a single daemon per domain: exclusive, and gone with its owner.
#![cfg(not(loom))]

mod common;

use common::TestDir;
use crom_shm::FileLock;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

// Verifies SR-20.
#[test]
fn one_holder_at_a_time() {
    // It counts on the lock being free the moment it is dropped.
    let _alone = alone();
    let dir = TestDir::new("lock");
    let path = dir.path().join("the.lock");
    assert!(!FileLock::is_held(&path).unwrap(), "nobody holds a lock that does not exist");
    assert!(!path.exists(), "asking does not create it");

    let first = FileLock::try_acquire(&path).unwrap().expect("free");
    assert!(FileLock::is_held(&path).unwrap());
    assert!(FileLock::try_acquire(&path).unwrap().is_none(), "even for another handle of this process");
    assert!(FileLock::is_held(&path).unwrap(), "asking did not release it");
    assert!(format!("{first:?}").contains("FileLock"));

    drop(first);
    assert!(!FileLock::is_held(&path).unwrap());
    let again = FileLock::try_acquire(&path).unwrap().expect("free again");
    // Only its owner can open the file.
    use std::os::unix::fs::PermissionsExt;
    assert_eq!(std::fs::metadata(&path).unwrap().permissions().mode() & 0o777, 0o600);
    drop(again);
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn errors_are_reported() {
    let dir = TestDir::new("lock-errors");
    // A directory cannot be locked as a file, and a path through a file does not exist.
    assert!(FileLock::try_acquire(dir.path()).is_err());
    assert!(FileLock::acquire(dir.path()).is_err());
    std::fs::write(dir.path().join("file"), "x").unwrap();
    assert!(FileLock::try_acquire(&dir.path().join("file/inside")).is_err());
    assert!(FileLock::is_held(&dir.path().join("file/inside")).is_err());
    assert!(FileLock::try_acquire(&dir.path().join("missing/dir/lock")).is_err());
    assert!(FileLock::acquire(&dir.path().join("missing/dir/lock")).is_err());
    std::fs::remove_file(dir.path().join("file")).unwrap();
}

// A process started while a lock is held carries a copy of its handle until it runs its
// own program, and the lock lasts that little longer. Tests that count on a lock being
// free the moment it is dropped do not overlap with tests that start processes.
static NO_PROCESS_STARTS: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn alone() -> std::sync::MutexGuard<'static, ()> {
    NO_PROCESS_STARTS.lock().unwrap_or_else(|e| e.into_inner())
}

// Asking whether it is held takes nothing: it never makes the one acquiring it fail.
#[test]
fn asking_does_not_get_in_the_way_of_acquiring() {
    let _alone = alone();
    let dir = TestDir::new("lock-ask");
    let path = dir.path().join("the.lock");
    drop(FileLock::try_acquire(&path).unwrap().expect("free"));
    let done = std::sync::atomic::AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, std::sync::atomic::Ordering::Relaxed));
        let askers: Vec<_> = (0..4)
            .map(|_| {
                scope.spawn(|| {
                    let mut asked = 0u64;
                    while !done.load(std::sync::atomic::Ordering::Relaxed) {
                        FileLock::is_held(&path).unwrap();
                        asked += 1;
                    }
                    asked
                })
            })
            .collect();
        let refused = (0..5000).find(|_| FileLock::try_acquire(&path).unwrap().is_none());
        // The askers are stopped before anything is asserted: a failure must not leave them running.
        done.store(true, std::sync::atomic::Ordering::Relaxed);
        let asked: u64 = askers.into_iter().map(|h| h.join().unwrap()).sum();
        assert_eq!(refused, None, "somebody asking made the lock look taken");
        assert!(asked > 1000, "the askers hardly ran: {asked}");
    });
    std::fs::remove_file(&path).unwrap();
}

// Verifies SR-20.
#[test]
fn many_threads_race_for_it_and_one_wins() {
    let _alone = alone();
    let dir = TestDir::new("lock-race");
    let path = dir.path().join("the.lock");
    for _ in 0..20 {
        let barrier = std::sync::Barrier::new(8);
        let winners: Vec<Option<FileLock>> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..8)
                .map(|_| {
                    scope.spawn(|| {
                        barrier.wait();
                        FileLock::try_acquire(&path).unwrap()
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        assert_eq!(winners.iter().filter(|w| w.is_some()).count(), 1);
    }
    std::fs::remove_file(&path).unwrap();
}

// Entry point of the helper process of the next test. Does nothing in a normal run.
#[test]
fn lock_holder_entry() {
    let Ok(path) = std::env::var("CROM_LOCK_TEST_PATH") else { return };
    let _lock = FileLock::try_acquire(std::path::Path::new(&path)).unwrap().expect("free");
    println!("locked");
    std::thread::sleep(Duration::from_secs(120));
}

// Verifies SR-20.
#[test]
fn the_lock_of_a_killed_process_is_free() {
    let _alone = alone();
    let dir = TestDir::new("lock-kill");
    let path = dir.path().join("the.lock");
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "lock_holder_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_LOCK_TEST_PATH", &path)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(30);
    while !FileLock::is_held(&path).unwrap() {
        assert!(Instant::now() < deadline, "the child never took the lock");
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(FileLock::try_acquire(&path).unwrap().is_none(), "held by another process");
    child.kill().unwrap();
    child.wait().unwrap();
    // No stale state: the kernel released it with the process.
    assert!(!FileLock::is_held(&path).unwrap());
    assert!(FileLock::try_acquire(&path).unwrap().is_some());
    std::fs::remove_file(&path).unwrap();
}

// A waiter gets the lock only once its holder lets go, woken by the kernel (D-188).
#[test]
fn acquire_waits_until_the_holder_lets_go() {
    use std::sync::atomic::{AtomicBool, Ordering};
    let dir = TestDir::new("lock-wait");
    let path = dir.path().join("the.lock");
    let held = FileLock::try_acquire(&path).unwrap().expect("free");
    let released = AtomicBool::new(false);
    std::thread::scope(|s| {
        let waiter = s.spawn(|| {
            let got = FileLock::acquire(&path).unwrap();
            assert!(released.load(Ordering::SeqCst), "taken while held");
            drop(got);
        });
        released.store(true, Ordering::SeqCst);
        drop(held);
        waiter.join().unwrap();
    });
    assert!(!FileLock::is_held(&path).unwrap());
    // Free: taken at once.
    drop(FileLock::acquire(&path).unwrap());
    std::fs::remove_file(&path).unwrap();
}

// Verifies SR-20.
#[test]
fn a_waiter_is_woken_when_the_holding_process_is_killed() {
    let _alone = alone();
    let dir = TestDir::new("lock-wait-kill");
    let path = dir.path().join("the.lock");
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "lock_holder_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_LOCK_TEST_PATH", &path)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(30);
    while !FileLock::is_held(&path).unwrap() {
        assert!(Instant::now() < deadline, "the child never took the lock");
        std::thread::sleep(Duration::from_millis(5));
    }
    std::thread::scope(|s| {
        let waiter = s.spawn(|| FileLock::acquire(&path).unwrap());
        child.kill().unwrap();
        child.wait().unwrap();
        drop(waiter.join().unwrap());
    });
    std::fs::remove_file(&path).unwrap();
}
