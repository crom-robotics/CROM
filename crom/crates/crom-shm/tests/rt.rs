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

//! Real-time scheduling of a thread: entered whole or not at all, and undone on the way out.
#![cfg(not(loom))]

use crom_shm::rt::{current_cpu, current_priority, priority_for, RealTime, MAX_PRIORITY};
use std::io::ErrorKind;
use std::process::{Command, Stdio};

// Whether this machine lets us ask for real time at all (a build farm usually does not).
// With CROM_REQUIRE_RT set (the CI), a machine without it is a failure, not a skip.
fn permitted() -> bool {
    let entered = std::thread::spawn(|| RealTime::enter(1, None).map(drop)).join().unwrap();
    let ok = entered.is_ok();
    assert!(
        ok || std::env::var_os("CROM_REQUIRE_RT").is_none(),
        "CROM_REQUIRE_RT: this machine does not allow real time: {entered:?}"
    );
    ok
}

#[test]
fn shorter_deadlines_get_higher_priorities() {
    for (deadline_ns, priority) in [
        (0, 90),
        (1, 90),
        (100_000, 90),
        (1_000_000, 80),
        (5_000_000, 73),
        (10_000_000, 70),
        (100_000_000, 60),
        (1_000_000_000, 50),
        (86_400_000_000_000, 1),
        (u64::MAX, 1),
    ] {
        assert_eq!(priority_for(deadline_ns), priority, "{deadline_ns} ns");
    }
    // Never out of range, and never higher for a longer deadline.
    let mut previous = MAX_PRIORITY;
    let mut deadline = 1u64;
    while deadline < u64::MAX / 3 {
        let priority = priority_for(deadline);
        assert!((1..=MAX_PRIORITY).contains(&priority) && priority <= previous, "{deadline}: {priority}");
        previous = priority;
        deadline = deadline * 3 / 2 + 1;
    }
}

// Verifies SR-23.
#[test]
fn what_makes_no_sense_is_refused_and_changes_nothing() {
    std::thread::spawn(|| {
        for bad in [0, -1, 91, 99, i32::MAX, i32::MIN] {
            let error = RealTime::enter(bad, None).unwrap_err();
            assert_eq!(error.kind(), ErrorKind::InvalidInput, "{bad}");
        }
        let error = RealTime::enter(10, Some(usize::MAX)).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidInput);
        // A processor that does not exist (or is not ours) is refused by the system.
        assert!(RealTime::enter(10, Some(1023)).is_err());
        assert_eq!(current_priority(), None, "a refusal left the thread in real time");
    })
    .join()
    .unwrap();
}

#[test]
fn a_thread_enters_real_time_and_goes_back() {
    if !permitted() {
        println!("skipped: this machine does not allow real-time scheduling");
        return;
    }
    std::thread::spawn(|| {
        assert_eq!(current_priority(), None);
        let here = current_cpu().expect("a processor");
        {
            let rt = RealTime::enter(37, None).unwrap();
            assert_eq!((rt.priority(), current_priority()), (37, Some(37)));
            // Entering again, deeper, and leaving in order.
            {
                let inner = RealTime::enter(MAX_PRIORITY, Some(here)).unwrap();
                assert_eq!((inner.priority(), current_priority()), (MAX_PRIORITY, Some(MAX_PRIORITY)));
                assert_eq!(current_cpu(), Some(here));
            }
            assert_eq!(current_priority(), Some(37), "the outer scheduling is back");
        }
        assert_eq!(current_priority(), None, "ordinary scheduling is back");
    })
    .join()
    .unwrap();
    // Other threads were never touched.
    assert_eq!(current_priority(), None);
}

// Entry point of the helper process of the next test. Does nothing in a normal run.
#[test]
fn forbidden_entry() {
    if std::env::var("CROM_RT_TEST_FORBIDDEN").is_err() {
        return;
    }
    // From here on this process may not ask for real time.
    let none = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
    assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_RTPRIO, &none) }, 0);
    let before = current_cpu();
    let error = RealTime::enter(50, before).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::PermissionDenied, "{error}");
    // Which limit is named depends on which one this machine hits first.
    let text = error.to_string();
    assert!(text.contains("ulimit -r") || text.contains("ulimit -l"), "the error does not say what to do: {error}");
    assert_eq!(current_priority(), None);
    println!("refused as expected");
}

// Entry point of the helper process of the test after the next. Does nothing in a normal run.
#[test]
fn limited_memory_entry() {
    if std::env::var("CROM_RT_TEST_MEMLOCK").is_err() {
        return;
    }
    let small = libc::rlimit { rlim_cur: 1 << 20, rlim_max: 1 << 20 };
    assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_MEMLOCK, &small) }, 0);
    let error = RealTime::enter(50, None).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::PermissionDenied, "{error}");
    assert!(error.to_string().contains("ulimit -l unlimited"), "the error does not say what to do: {error}");
    assert_eq!(current_priority(), None);
    // The process was not left with its memory locked: it can still grow past the limit.
    let big = vec![1u8; 8 << 20];
    assert_eq!(big.iter().map(|b| u64::from(*b)).sum::<u64>(), 8 << 20);
    println!("refused as expected");
}

// Verifies SR-23.
#[test]
fn where_it_is_not_allowed_the_error_says_what_to_do() {
    // Root, or a program with the capability, is allowed whatever the limit says.
    let output = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "forbidden_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_RT_TEST_FORBIDDEN", "1")
        .stderr(Stdio::piped())
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&output.stdout).to_string() + &String::from_utf8_lossy(&output.stderr);
    if text.contains("unwrap_err") {
        println!("skipped: this user is allowed real time whatever the limit says");
        return;
    }
    assert!(output.status.success() && text.contains("refused as expected"), "{text}");
}

// Verifies SR-23.
#[test]
fn a_limit_on_locked_memory_is_refused_before_it_hurts() {
    let output = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "limited_memory_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_RT_TEST_MEMLOCK", "1")
        .stderr(Stdio::piped())
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&output.stdout).to_string() + &String::from_utf8_lossy(&output.stderr);
    if text.contains("unwrap_err") {
        println!("skipped: this user may lock memory whatever the limit says");
        return;
    }
    assert!(output.status.success() && text.contains("refused as expected"), "{text}");
}

// Minor page faults of the calling thread (field 10 of /proc/thread-self/stat).
fn minor_faults() -> u64 {
    let stat = std::fs::read_to_string("/proc/thread-self/stat").unwrap();
    // After the name in parentheses, which may hold spaces.
    let rest = &stat[stat.rfind(')').unwrap() + 2..];
    rest.split(' ').nth(7).unwrap().parse().unwrap()
}

#[inline(never)]
fn use_stack(bytes: usize) {
    let mut big = [0u8; 200 * 1024];
    for page in big.iter_mut().take(bytes).step_by(4096) {
        *page = 2;
    }
    std::hint::black_box(&mut big);
}

// Verifies SR-23.
#[test]
fn the_stack_a_step_uses_is_there_before_it_runs() {
    // D-46: what entering real time touches does not fault again; without it, it does.
    std::thread::Builder::new()
        .stack_size(2 << 20)
        .spawn(|| {
            // (Whether a fresh stack faults the first time is not asserted: glibc may hand a
            // thread the stack of one that ended, already touched.)
            crom_shm::rt::prefault_stack();
            let before = minor_faults();
            use_stack(200 * 1024);
            let after = minor_faults() - before;
            assert!(after <= 2, "the stack faulted again after it was touched: {after} faults");
        })
        .unwrap()
        .join()
        .unwrap();
}

// The processors the calling thread may run on, as the kernel says.
fn allowed() -> String {
    let status = std::fs::read_to_string("/proc/thread-self/status").unwrap();
    status.lines().find(|l| l.starts_with("Cpus_allowed_list")).unwrap().to_string()
}

// A guard kept for an owner that moves (D-168, I08): dropped on another thread it does not
// give that thread back, and its own stays as it is; dropped on its own, it gives it back.
#[test]
fn a_kept_guard_gives_back_only_the_thread_that_took_it() {
    use crom_shm::rt::{Kept, Pinned};
    std::thread::spawn(|| {
        let (before, cpu) = (allowed(), current_cpu().unwrap_or(0));
        let kept = Kept::pinned(Pinned::enter(cpu).unwrap());
        assert!(kept.here() && kept.cpu() == Some(cpu) && kept.priority().is_none());
        let pinned = allowed();
        assert_ne!(pinned, before, "tied to one processor");
        let elsewhere = std::thread::spawn(move || {
            let theirs = allowed();
            assert!(!kept.here());
            drop(kept);
            (theirs, allowed())
        })
        .join()
        .unwrap();
        assert_eq!(elsewhere.0, elsewhere.1, "another thread is not given back");
        assert_eq!(allowed(), pinned, "still tied: its guard stays with this thread");
    })
    .join()
    .unwrap();
    std::thread::spawn(|| {
        let before = allowed();
        let kept = Kept::pinned(Pinned::enter(current_cpu().unwrap_or(0)).unwrap());
        assert_ne!(allowed(), before);
        drop(kept);
        assert_eq!(allowed(), before, "given back where it was taken");
    })
    .join()
    .unwrap();
}

// Entry point of the helper process of the test after the next. Does nothing in a normal run.
#[test]
fn locked_once_entry() {
    if std::env::var("CROM_RT_TEST_LOCK_ONCE").is_err() {
        return;
    }
    // A process with a lot of memory, as a robot's is.
    let big = vec![1u8; 1 << 30];
    let enter = || {
        std::thread::spawn(|| {
            let start = std::time::Instant::now();
            let rt = RealTime::enter(10, None).unwrap();
            let took = start.elapsed();
            drop(rt);
            took
        })
        .join()
        .unwrap()
    };
    let (first, second, third) = (enter(), enter(), enter());
    println!("entered in {first:?}, then {second:?} and {third:?}");
    std::hint::black_box(&big);
}

// The memory of the process is locked by the first thread that enters real time; the others
// do not walk all of it again while the first ones already run their cycles.
#[test]
fn the_memory_of_a_process_is_locked_once() {
    if !permitted() {
        println!("skipped: this machine does not allow real time");
        return;
    }
    let output = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "locked_once_entry", "--nocapture", "--test-threads=1"])
        .env("CROM_RT_TEST_LOCK_ONCE", "1")
        .stderr(Stdio::piped())
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&output.stdout).to_string();
    assert!(output.status.success(), "{text}{}", String::from_utf8_lossy(&output.stderr));
    let times: Vec<f64> = text
        .split_once("entered in ")
        .map(|(_, rest)| rest.lines().next().unwrap_or(""))
        .unwrap_or("")
        .split([',', ' '])
        .filter_map(|w| {
            w.strip_suffix("ms")
                .and_then(|n| n.parse().ok())
                .or_else(|| w.strip_suffix("µs").and_then(|n| n.parse::<f64>().ok()).map(|u| u / 1000.0))
        })
        .collect();
    assert_eq!(times.len(), 3, "{text}");
    println!("{}", text.lines().find(|l| l.contains("entered in")).unwrap_or(""));
    // Locking a gigabyte takes milliseconds; a thread after the first one does not.
    assert!(times[1] < 1.0 && times[2] < 1.0, "a later thread locked the memory again: {text}");
}
