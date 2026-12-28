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

//! A cycle whose steps the caller makes, from C (D-120).

use crom_c::*;
use std::ffi::CString;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

#[test]
fn the_caller_makes_the_steps_of_a_bridged_cycle() {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = format!("/dev/shm/crom-sys-bridge-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed));
    let (name, d) = (c("node"), c(&dir));
    let mut component = null_mut();
    assert_eq!(unsafe { crom_component_create_in(name.as_ptr(), null(), 5, d.as_ptr(), &mut component) }, CROM_OK);
    let mut schedule = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_schedule_every(10_000_000, &mut schedule) }, CROM_OK);
    schedule.handle_signals = 0;
    let mut cycle = null_mut();
    assert_eq!(unsafe { crom_cycle_create(component, &schedule, &mut cycle) }, CROM_OK);
    let mut bridge = null_mut();
    assert_eq!(unsafe { crom_bridge_start(cycle, null(), 0, &mut bridge) }, CROM_OK);
    let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
    let (work, empty) = (c("work"), c(""));
    // A stretch only inside a step.
    assert_eq!(unsafe { crom_bridge_trace(bridge, work.as_ptr(), 1, 2) }, CROM_ERR_ARGUMENT);
    for n in 1..=5 {
        assert_eq!(unsafe { crom_bridge_next(bridge, 5_000_000_000, &mut tick, null_mut()) }, CROM_OK);
        assert_eq!((tick.kind, tick.cycle), (CROM_TICK_STEP, n));
        // Named in the trace of the cycle (ABI 1.1); no name, no text or no bridge: refused.
        let start = crom_monotonic_ns();
        assert_eq!(unsafe { crom_bridge_trace(bridge, work.as_ptr(), start, start + 1000) }, CROM_OK);
        assert_eq!(unsafe { crom_bridge_trace(bridge, empty.as_ptr(), start, start) }, CROM_ERR_ARGUMENT);
        assert_eq!(unsafe { crom_bridge_trace(bridge, null(), start, start) }, CROM_ERR_ARGUMENT);
        assert_eq!(unsafe { crom_bridge_trace(null(), work.as_ptr(), start, start) }, CROM_ERR_ARGUMENT);
        // What it is told of the cycles before: the third took three periods.
        assert_eq!((tick.deadline_misses > 0, tick.skipped > 0), (n > 3, n > 3), "cycle {n}: {tick:?}");
        if n == 3 {
            std::thread::sleep(std::time::Duration::from_millis(35));
        }
        assert_eq!(unsafe { crom_bridge_done(bridge, true, false) }, CROM_OK);
    }
    let traced = std::fs::read_dir(format!("{dir}/trace")).map(|d| d.count()).unwrap_or(0);
    assert!(traced > 0, "the cycle keeps a trace in {dir}");
    // Waiting no time: nothing yet, said so.
    assert_eq!(unsafe { crom_bridge_next(bridge, 0, &mut tick, null_mut()) }, CROM_OK);
    assert!(tick.kind == CROM_TICK_REST || tick.kind == CROM_TICK_STEP);
    if tick.kind == CROM_TICK_STEP {
        unsafe { crom_bridge_done(bridge, true, false) };
    }
    assert_eq!(unsafe { crom_bridge_stop(bridge) }, CROM_OK);
    loop {
        assert_eq!(unsafe { crom_bridge_next(bridge, CROM_WAIT_FOREVER, &mut tick, null_mut()) }, CROM_OK);
        if tick.kind == CROM_TICK_STOP {
            break;
        }
        unsafe { crom_bridge_done(bridge, true, false) };
    }
    assert_eq!(tick.stop, CROM_STOP_TOGETHER);
    // What makes no sense is refused.
    // And said in `error` too, for a caller in another thread (D-120); null when it went well.
    let mut error: *mut std::ffi::c_char = null_mut();
    assert_eq!(unsafe { crom_bridge_next(bridge, -1, &mut tick, &mut error) }, CROM_ERR_ARGUMENT);
    assert!(!error.is_null());
    let said = unsafe { std::ffi::CStr::from_ptr(error) }.to_string_lossy().into_owned();
    assert!(said.contains("timeout"), "{said}");
    unsafe { crom_string_free(error) };
    let mut error: *mut std::ffi::c_char = 1 as *mut std::ffi::c_char;
    assert_eq!(unsafe { crom_bridge_next(bridge, 0, &mut tick, &mut error) }, CROM_OK);
    assert!(error.is_null(), "nothing to say when it went well");
    let mut other = null_mut();
    assert_eq!(unsafe { crom_bridge_start(null_mut(), null(), 0, &mut other) }, CROM_ERR_ARGUMENT);
    assert!(other.is_null());
    let mut report = crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() };
    unsafe { crom_bridge_destroy(bridge, &mut report) };
    assert!(report.steps >= 5, "{report:?}");
    unsafe {
        crom_bridge_destroy(null_mut(), null_mut());
        crom_component_destroy(component);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// A managed bridged cycle: its transitions are answered as transitions; destroyed while it
// runs, with no report asked for, it ends.
// Verifies SR-38, SR-42.
#[test]
fn a_managed_bridge_answers_its_transitions_and_ends_when_destroyed_running() {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = format!("/dev/shm/crom-sys-bridge-m-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed));
    let (name, d) = (c("managed"), c(&dir));
    let mut component = null_mut();
    assert_eq!(unsafe { crom_component_create_in(name.as_ptr(), null(), 5, d.as_ptr(), &mut component) }, CROM_OK);
    let mut schedule = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_schedule_every(10_000_000, &mut schedule) }, CROM_OK);
    schedule.handle_signals = 0;
    schedule.managed = 1;
    let (mut cycle, mut bridge) = (null_mut(), null_mut());
    assert_eq!(unsafe { crom_cycle_create(component, &schedule, &mut cycle) }, CROM_OK);
    assert_eq!(unsafe { crom_bridge_start(cycle, null(), 0, &mut bridge) }, CROM_OK);
    let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
    let mut transitions = 0;
    let mut steps = 0;
    while steps < 3 {
        assert_eq!(unsafe { crom_bridge_next(bridge, 5_000_000_000, &mut tick, null_mut()) }, CROM_OK);
        match tick.kind {
            CROM_TICK_TRANSITION => {
                transitions += 1;
                assert_eq!(unsafe { crom_bridge_done(bridge, true, true) }, CROM_OK);
            }
            CROM_TICK_STEP => {
                steps += 1;
                assert_eq!(unsafe { crom_bridge_done(bridge, true, false) }, CROM_OK);
            }
            _ => {}
        }
    }
    assert_eq!(transitions, 2, "configure and activate, answered as transitions");
    // Not stopped: destroying it stops it, and nothing is written.
    unsafe {
        crom_bridge_destroy(bridge, null_mut());
        crom_component_destroy(component);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// A caller that must never wait inside a call (Node) is rung on a socket for each turn and
// takes it with a timeout of 0; the socket is given once.
#[test]
fn the_turns_of_a_bridge_are_rung_on_a_socket() {
    use std::io::Read;
    use std::os::fd::FromRawFd;
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = format!("/dev/shm/crom-sys-bridge-rung-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed));
    let (name, d) = (c("rung"), c(&dir));
    let mut component = null_mut();
    assert_eq!(unsafe { crom_component_create_in(name.as_ptr(), null(), 5, d.as_ptr(), &mut component) }, CROM_OK);
    let mut schedule = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_schedule_every(5_000_000, &mut schedule) }, CROM_OK);
    schedule.handle_signals = 0;
    let (mut cycle, mut bridge, mut fd, mut again) = (null_mut(), null_mut(), -1, -1);
    assert_eq!(unsafe { crom_cycle_create(component, &schedule, &mut cycle) }, CROM_OK);
    assert_eq!(unsafe { crom_bridge_start(cycle, null(), 0, &mut bridge) }, CROM_OK);
    assert_eq!(unsafe { crom_bridge_watch(bridge, &mut fd) }, CROM_OK);
    assert_eq!(unsafe { crom_bridge_watch(bridge, &mut again) }, CROM_ERR_ARGUMENT, "given once");
    assert_eq!(unsafe { crom_bridge_watch(null(), &mut again) }, CROM_ERR_ARGUMENT);
    // SAFETY: the socket was given to this test, which owns it from now on.
    let mut heard = unsafe { std::os::unix::net::UnixStream::from_raw_fd(fd) };
    heard.set_nonblocking(false).unwrap();
    heard.set_read_timeout(Some(std::time::Duration::from_secs(10))).unwrap();
    let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
    let (mut steps, mut buf) = (0, [0u8; 64]);
    while steps < 5 {
        assert!(heard.read(&mut buf).unwrap() > 0, "rung");
        assert_eq!(unsafe { crom_bridge_next(bridge, 0, &mut tick, null_mut()) }, CROM_OK);
        if tick.kind == CROM_TICK_STEP {
            steps += 1;
            assert_eq!(unsafe { crom_bridge_done(bridge, true, false) }, CROM_OK);
        }
    }
    assert_eq!(unsafe { crom_bridge_stop(bridge) }, CROM_OK);
    // The end is rung too.
    loop {
        assert!(heard.read(&mut buf).unwrap() > 0, "rung for the end");
        assert_eq!(unsafe { crom_bridge_next(bridge, 0, &mut tick, null_mut()) }, CROM_OK);
        match tick.kind {
            CROM_TICK_STOP => break,
            CROM_TICK_STEP => assert_eq!(unsafe { crom_bridge_done(bridge, true, false) }, CROM_OK),
            _ => {}
        }
    }
    unsafe {
        crom_bridge_destroy(bridge, null_mut());
        crom_component_destroy(component);
    }
    let _ = std::fs::remove_dir_all(&dir);
}
