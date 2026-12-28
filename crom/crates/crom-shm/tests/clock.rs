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

//! The clock of a base directory: who drives it, what it says, and waiting on it.

use crom_shm::{monotonic_now_ns, release_abandoned_clock, system_now_ns, ClockReader, ClockSource, ClockWriter};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::{Duration, Instant};

struct Dir(PathBuf);

impl Dir {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-clock-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        // The domain is there: its clock is opened in it, never makes it (D-142).
        std::fs::create_dir_all(&dir).unwrap();
        Dir(dir)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

const T0: i64 = 1_000_000_000_000_000_000;
const MS: i64 = 1_000_000;

#[test]
fn nobody_drives_it_and_it_is_the_clock_of_the_system() {
    let dir = Dir::new();
    let clock = ClockReader::open(&dir.0).unwrap();
    let state = clock.state();
    assert_eq!((state.source, state.epoch), (ClockSource::System, 0));
    let (before, now, after) = (system_now_ns(), clock.now_ns(), system_now_ns());
    assert!(before <= now && now <= after);
    // An instant of the system clock is reached by waiting for it.
    let begun = Instant::now();
    let woke = clock.sleep_until(system_now_ns() + 30 * MS, Duration::from_secs(5)).unwrap();
    assert_eq!(woke.source, ClockSource::System);
    assert!(begun.elapsed() >= Duration::from_millis(29) && begun.elapsed() < Duration::from_secs(2));
    // One that is past is not waited for, and the longest wait is respected.
    let begun = Instant::now();
    clock.sleep_until(system_now_ns() - 1, Duration::from_secs(5)).unwrap();
    clock.sleep_until(i64::MAX, Duration::from_millis(20)).unwrap();
    assert!(begun.elapsed() >= Duration::from_millis(19) && begun.elapsed() < Duration::from_secs(2));
    // Nothing to give back.
    assert!(!release_abandoned_clock(&dir.0).unwrap());
    assert_eq!(ClockSource::System.name(), "system");
    assert_eq!(ClockSource::Simulation.name(), "sim");
    assert_eq!(ClockSource::Replay.name(), "replay");
}

#[test]
fn a_source_says_what_time_it_is_and_how_fast_it_goes() {
    let dir = Dir::new();
    let clock = ClockReader::open(&dir.0).unwrap();
    let source = ClockWriter::claim(&dir.0, ClockSource::Simulation, T0, 0.0).unwrap().unwrap();
    let state = clock.state();
    assert_eq!((state.source, state.epoch, state.base_ns, state.pace), (ClockSource::Simulation, 1, T0, 0.0));
    // Time stands still until the source speaks.
    std::thread::sleep(Duration::from_millis(20));
    assert_eq!(clock.now_ns(), T0);
    source.set(T0 + 10 * MS, 0.0);
    assert_eq!(clock.now_ns(), T0 + 10 * MS);
    assert_eq!(clock.state().epoch, 1, "the passing of time is not a reset");

    // With a pace it goes on by itself: twice as fast as the clock on the wall.
    source.set(T0 + 20 * MS, 2.0);
    let (mono, first) = (monotonic_now_ns(), clock.now_ns());
    std::thread::sleep(Duration::from_millis(50));
    let (elapsed, second) = (monotonic_now_ns() - mono, clock.now_ns());
    assert!(second - first >= 100 * MS, "{} ns in {elapsed} ns", second - first);
    assert!(second - first <= 2 * elapsed as i64 + MS, "{} ns in {elapsed} ns", second - first);
    assert!(first >= T0 + 20 * MS);
    assert_eq!(clock.state().epoch, 1);

    // Back in time is a reset, said or not; so is the source leaving.
    source.set(T0, 0.0);
    assert_eq!((clock.now_ns(), clock.state().epoch), (T0, 2));
    source.reset(T0 + 5 * MS, 1.0);
    assert_eq!(clock.state().epoch, 3);
    // A pace that is not one stops the clock instead of breaking it.
    for nonsense in [f64::NAN, f64::INFINITY, -1.0] {
        source.set(T0 + 50 * MS, nonsense);
        assert_eq!(clock.state().pace, 0.0);
        assert_eq!(clock.now_ns(), T0 + 50 * MS);
    }
    // The ends of time do not overflow.
    source.reset(i64::MAX - 5, 1000.0);
    std::thread::sleep(Duration::from_millis(2));
    assert_eq!(clock.now_ns(), i64::MAX);
    source.reset(i64::MIN, 0.0);
    assert_eq!(clock.now_ns(), i64::MIN);

    let epoch = clock.state().epoch;
    drop(source);
    let state = clock.state();
    assert_eq!((state.source, state.epoch), (ClockSource::System, epoch + 1));
    assert!((clock.now_ns() - system_now_ns()).abs() < 1_000_000_000);
}

// Verifies SR-20.
#[test]
fn one_source_at_a_time() {
    let dir = Dir::new();
    let first = ClockWriter::claim(&dir.0, ClockSource::Replay, T0, 1.0).unwrap().unwrap();
    assert!(ClockWriter::claim(&dir.0, ClockSource::Simulation, 0, 0.0).unwrap().is_none());
    // The one that was refused changed nothing, and a live source is not taken for dead.
    let clock = ClockReader::open(&dir.0).unwrap();
    assert_eq!(clock.state().source, ClockSource::Replay);
    assert!(!release_abandoned_clock(&dir.0).unwrap());
    assert_eq!(clock.state().source, ClockSource::Replay);
    drop(first);
    let second = ClockWriter::claim(&dir.0, ClockSource::Simulation, T0, 0.0).unwrap().unwrap();
    assert_eq!(clock.state().source, ClockSource::Simulation);
    drop(second);
}

// Verifies SR-20.
#[test]
fn a_source_that_was_killed_does_not_stop_time_for_ever() {
    let dir = Dir::new();
    let clock = ClockReader::open(&dir.0).unwrap();
    let source = ClockWriter::claim(&dir.0, ClockSource::Simulation, T0, 0.0).unwrap().unwrap();
    // Gone without a word: the page still says its time, which stands still.
    std::mem::forget(source);
    assert_eq!(clock.now_ns(), T0);
    // (Forgetting it keeps its lock in this process: a second directory, where the lock
    // is really free, shows what the others see when the process is gone.)
    let other = Dir::new();
    {
        let abandoned = ClockWriter::claim(&other.0, ClockSource::Simulation, T0, 0.0).unwrap().unwrap();
        // The page as a killed source leaves it, with the lock released by the kernel.
        let page = std::fs::read(other.0.join(".clock")).unwrap();
        drop(abandoned);
        std::fs::write(other.0.join(".clock"), page).unwrap();
    }
    let clock = ClockReader::open(&other.0).unwrap();
    assert_eq!((clock.state().source, clock.now_ns()), (ClockSource::Simulation, T0));
    let epoch = clock.state().epoch;
    assert!(release_abandoned_clock(&other.0).unwrap());
    assert_eq!((clock.state().source, clock.state().epoch), (ClockSource::System, epoch + 1));
    assert!(!release_abandoned_clock(&other.0).unwrap());

    // Killed in the middle of writing: readers go by the system clock, and the next
    // source puts the page right.
    let torn = Dir::new();
    drop(ClockReader::open(&torn.0).unwrap());
    let mut page = std::fs::read(torn.0.join(".clock")).unwrap();
    page[0] = 1;
    page[4] = 1;
    std::fs::write(torn.0.join(".clock"), &page).unwrap();
    let clock = ClockReader::open(&torn.0).unwrap();
    assert_eq!(clock.state().source, ClockSource::System);
    assert!((clock.now_ns() - system_now_ns()).abs() < 1_000_000_000);
    assert!(release_abandoned_clock(&torn.0).unwrap());
    let source = ClockWriter::claim(&torn.0, ClockSource::Replay, T0, 0.0).unwrap().unwrap();
    assert_eq!((clock.state().source, clock.now_ns()), (ClockSource::Replay, T0));
    drop(source);
    // Killed while it gave the clock back (no source, but halfway): released too.
    let torn = Dir::new();
    drop(ClockReader::open(&torn.0).unwrap());
    let mut page = std::fs::read(torn.0.join(".clock")).unwrap();
    page[0] = 1;
    page[4] = 0;
    std::fs::write(torn.0.join(".clock"), &page).unwrap();
    assert!(release_abandoned_clock(&torn.0).unwrap());
}

// A pace that makes no sense, given by a source, is stored as time standing still.
// Verifies SR-20.
#[test]
fn a_pace_that_makes_no_sense_is_kept_as_time_standing_still() {
    let dir = Dir::new();
    let clock = ClockReader::open(&dir.0).unwrap();
    let source = ClockWriter::claim(&dir.0, ClockSource::Simulation, T0, 1.0).unwrap().unwrap();
    // Given by the source, such a pace is stored as time standing still.
    for pace in [f64::NAN, -2.0, 1.0] {
        source.set_pace(pace);
        let expected = if pace == 1.0 { 1.0 } else { 0.0 };
        assert_eq!(clock.state().pace, expected, "{pace}");
    }
    drop(source);
}

// A source that lets the clock run between what it is told moves it forward, never back,
// and that is never a reset (D-148).
#[test]
fn advancing_never_takes_time_back_nor_resets_it() {
    let dir = Dir::new();
    let clock = ClockReader::open(&dir.0).unwrap();
    let source = ClockWriter::claim(&dir.0, ClockSource::Simulation, T0, 0.0).unwrap().unwrap();
    let epoch = clock.state().epoch;
    // Forward: there, at that pace.
    source.advance(T0 + 1_000, 0.0);
    assert_eq!((clock.now_ns(), clock.state().epoch), (T0 + 1_000, epoch));
    // An earlier instant: the clock stays where it is, and only the pace is taken.
    source.advance(T0 + 10, 0.0);
    assert_eq!((clock.now_ns(), clock.state().epoch), (T0 + 1_000, epoch));
    // The same instant is not back.
    source.advance(T0 + 1_000, 0.0);
    assert_eq!((clock.now_ns(), clock.state().epoch), (T0 + 1_000, epoch));
    // Running: an instant the clock is already past leaves it running from where it is.
    source.advance(T0 + 2_000, 1.0);
    std::thread::sleep(Duration::from_millis(5));
    let before = clock.now_ns();
    assert!(before >= T0 + 2_000 + 5_000_000);
    source.advance(T0 + 2_000, 0.5);
    let after = clock.now_ns();
    assert!(after >= before, "time went back: {after} after {before}");
    assert_eq!((clock.state().pace, clock.state().epoch), (0.5, epoch));
    // While set() takes the same for a reset.
    source.set(T0, 0.0);
    assert_eq!((clock.now_ns(), clock.state().epoch), (T0, epoch + 1));
    // A pace that makes no sense is time standing still, as anywhere else.
    source.advance(T0 + 5, f64::NAN);
    assert_eq!((clock.now_ns(), clock.state().pace), (T0 + 5, 0.0));
    drop(source);
}

#[test]
fn whoever_waits_for_an_instant_is_woken_when_it_comes() {
    let dir = Dir::new();
    let clock = ClockReader::open(&dir.0).unwrap();
    let source = ClockWriter::claim(&dir.0, ClockSource::Simulation, T0, 0.0).unwrap().unwrap();
    // The source says its words once the sleeper is there (it may start late on a loaded
    // machine), and the time is counted from before that.
    let (begun, there) = (Instant::now(), std::sync::atomic::AtomicBool::new(false));
    std::thread::scope(|scope| {
        // Time stands still: the sleeper wakes at every word of the source, and not before.
        let sleeper = scope.spawn(|| {
            there.store(true, std::sync::atomic::Ordering::SeqCst);
            let mut wakes = 0;
            while clock.now_ns() < T0 + 30 * MS {
                clock.sleep_until(T0 + 30 * MS, Duration::from_secs(10)).unwrap();
                wakes += 1;
            }
            (wakes, begun.elapsed())
        });
        while !there.load(std::sync::atomic::Ordering::SeqCst) {
            std::thread::sleep(Duration::from_millis(1));
        }
        for tick in 1..=3 {
            std::thread::sleep(Duration::from_millis(30));
            source.set(T0 + tick * 10 * MS, 0.0);
        }
        let (wakes, took) = sleeper.join().unwrap();
        assert!((3..=4).contains(&wakes), "{wakes} wakes");
        assert!(took >= Duration::from_millis(85) && took < Duration::from_secs(5), "{took:?}");
    });
    // With a pace, the instant comes by itself: 100 ms of that time at ten times the pace.
    source.set(T0, 10.0);
    let begun = Instant::now();
    while clock.now_ns() < T0 + 100 * MS {
        clock.sleep_until(T0 + 100 * MS, Duration::from_secs(10)).unwrap();
    }
    assert!(
        begun.elapsed() >= Duration::from_millis(9) && begun.elapsed() < Duration::from_secs(1),
        "{:?}",
        begun.elapsed()
    );
    // A source that leaves wakes who waited on its time.
    source.set(T0, 0.0);
    std::thread::scope(|scope| {
        let sleeper = scope.spawn(|| clock.sleep_until(T0 + 1000 * MS, Duration::from_secs(10)).unwrap().source);
        std::thread::sleep(Duration::from_millis(30));
        drop(source);
        assert_eq!(sleeper.join().unwrap(), ClockSource::System);
    });
}

// Verifies SR-20.
#[test]
fn readers_never_see_half_a_change() {
    let dir = Dir::new();
    let source = ClockWriter::claim(&dir.0, ClockSource::Simulation, 0, 0.0).unwrap().unwrap();
    let done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, Ordering::Relaxed));
        let readers: Vec<_> = (0..3)
            .map(|_| {
                scope.spawn(|| {
                    let clock = ClockReader::open(&dir.0).unwrap();
                    let (mut reads, mut last) = (0u64, 0i64);
                    while !done.load(Ordering::Relaxed) {
                        let state = clock.state();
                        // The source writes pairs that belong together: an instant and
                        // a pace made from it (too slow to move the clock by itself).
                        assert_eq!(state.source, ClockSource::Simulation);
                        assert_eq!(state.pace, (state.base_ns % 7) as f64 * 1e-12, "{state:?}");
                        assert!(state.base_ns >= last, "time went back: {state:?}");
                        last = state.base_ns;
                        reads += 1;
                    }
                    reads
                })
            })
            .collect();
        for instant in 0..200_000i64 {
            source.set(instant, (instant % 7) as f64 * 1e-12);
        }
        done.store(true, Ordering::Relaxed);
        for reader in readers {
            assert!(reader.join().unwrap() > 0);
        }
    });
    assert_eq!(ClockReader::open(&dir.0).unwrap().state().epoch, 1);
}
