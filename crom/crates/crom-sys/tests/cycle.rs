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

//! The cycles of a component through the C interface: good use and misuse.

use crom_c::*;
use std::ffi::{c_void, CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const TYPE: &str = "std_msgs/msg/String";
const MS: i64 = 1_000_000;

// The request to shut down belongs to the process: the tests that look at it, or that
// must not be stopped by it, run one at a time.
static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());

struct Test {
    dir: PathBuf,
    component: *mut crom_component_t,
    _alone: std::sync::MutexGuard<'static, ()>,
}

impl Test {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let alone = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
        crom_shutdown_clear();
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-cycle-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        let (name, c_dir) = (c("node"), c(dir.to_str().unwrap()));
        let mut component = null_mut();
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 4, c_dir.as_ptr(), &mut component) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        Test { dir, component, _alone: alone }
    }

    fn output(&self, topic: &str) -> *mut crom_out_t {
        let (topic, ty) = (c(topic), c(TYPE));
        let mut out = null_mut();
        let status = unsafe { crom_connect_out(self.component, topic.as_ptr(), ty.as_ptr(), null(), &mut out) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        out
    }

    fn input(&self, topic: &str) -> *mut crom_in_t {
        let (topic, ty) = (c(topic), c(TYPE));
        let mut input = null_mut();
        let status = unsafe { crom_connect_in(self.component, topic.as_ptr(), ty.as_ptr(), null(), &mut input) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        input
    }
}

impl Drop for Test {
    fn drop(&mut self) {
        unsafe { crom_component_destroy(self.component) };
        crom_shutdown_clear();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

// Where a field starts in a struct (std::mem::offset_of! is newer than Rust 1.75).
macro_rules! offset {
    ($t:ty, $field:ident) => {{
        let value = <$t>::default();
        std::ptr::addr_of!(value.$field) as usize - std::ptr::addr_of!(value) as usize
    }};
}

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn schedule(period_ms: i64, max_cycles: u64) -> crom_schedule_t {
    crom_schedule_t {
        size: std::mem::size_of::<crom_schedule_t>(),
        period_ns: period_ms * MS,
        deadline_ns: 0,
        max_cycles,
        handle_signals: 0,
        pin_cpu: 0,
        realtime: CROM_REALTIME_OFF,
        cpu: 0,
        start_state: 0,
        managed: 0,
        on_miss: CROM_MISS_WARN,
        miss_after: 0,
        miss_within: 0,
        on_stale: CROM_MISS_WARN,
        stale_after: 0,
        budget_ns: 0,
        stuck_after_ns: 0,
        on_stuck: 0,
        on_daemon_lost: 0,
        daemon_lost_after_ns: 0,
        on_alloc: 0,
        lifecycle_services: 0,
        run_flags: 0,
        at_most_ns: 0,
        priority: 0,
        offset_ns: 0,
    }
}

fn create(component: *mut crom_component_t, schedule: crom_schedule_t) -> *mut crom_cycle_t {
    let mut cycle = null_mut();
    assert_eq!(unsafe { crom_cycle_create(component, &schedule, &mut cycle) }, CROM_OK, "{}", last_error());
    assert!(!cycle.is_null());
    cycle
}

fn create_named(component: *mut crom_component_t, name: &str, schedule: crom_schedule_t) -> *mut crom_cycle_t {
    let (name, mut cycle) = (std::ffi::CString::new(name).unwrap(), null_mut());
    let status = unsafe { crom_cycle_create_named(component, name.as_ptr(), &schedule, &mut cycle) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert!(!cycle.is_null());
    cycle
}

fn begin(cycle: *mut crom_cycle_t, inputs: &[*mut crom_in_t]) -> crom_tick_t {
    let mut tick = crom_tick_t {
        size: std::mem::size_of::<crom_tick_t>(),
        kind: -1,
        stop: -1,
        cycle: 99,
        now_ns: -1,
        late_ns: -1,
        time_reset: -1,
        mode_changed: -1,
        deadline_misses: 1,
        skipped: 1,
    };
    let status = unsafe { crom_cycle_begin(cycle, inputs.as_ptr(), inputs.len(), &mut tick) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    tick
}

fn end(cycle: *mut crom_cycle_t, inputs: &[*mut crom_in_t]) {
    assert_eq!(unsafe { crom_cycle_end(cycle, inputs.as_ptr(), inputs.len()) }, CROM_OK, "{}", last_error());
}

fn report(cycle: *mut crom_cycle_t) -> crom_run_report_t {
    let mut r = crom_run_report_t {
        size: std::mem::size_of::<crom_run_report_t>(),
        stop: -1,
        steps: 0,
        held: 0,
        deadline_misses: 0,
        skipped: 0,
        max_step_ns: 0,
        max_late_ns: 0,
        realtime_priority: -1,
        budget_overruns: u64::MAX,
        allocations: 0,
        name: [b'?' as std::ffi::c_char; CROM_RUN_REPORT_NAME_SIZE],
        withheld: u64::MAX,
    };
    assert_eq!(unsafe { crom_cycle_report(cycle, &mut r) }, CROM_OK, "{}", last_error());
    // Its name, NUL-terminated (D-179): the component the cycles are of; none for cycles of
    // no component (the time keeper of a sequence).
    let name = unsafe { std::ffi::CStr::from_ptr(r.name.as_ptr()) }.to_str().unwrap();
    assert!(name.is_empty() || name.starts_with('/'), "{name}");
    r
}

// The 4-byte header of a little-endian CDR message (D-163).
const HEADER: [u8; 4] = [0, 1, 0, 0];

// Publishes `text` as the payload of a CDR message.
// A std_msgs/String, as CDR: a cycle with a freshness contract has it checked (D-166).
fn set(out: *mut crom_out_t, text: &str) {
    let len = u32::try_from(text.len() + 1).unwrap().to_le_bytes();
    let message = [&HEADER[..], &len[..], text.as_bytes(), &[0]].concat();
    assert_eq!(unsafe { crom_out_set(out, message.as_ptr(), message.len(), null_mut()) }, CROM_OK, "{}", last_error());
}

type Read = unsafe extern "C" fn(*mut crom_in_t, *mut *const u8, *mut usize, *mut crom_sample_info_t, *mut bool) -> i32;

fn read(f: Read, input: *mut crom_in_t) -> Option<String> {
    let (mut data, mut len, mut info, mut available) = (
        null(),
        0usize,
        crom_sample_info_t { size: std::mem::size_of::<crom_sample_info_t>(), ..Default::default() },
        false,
    );
    assert_eq!(unsafe { f(input, &mut data, &mut len, &mut info, &mut available) }, CROM_OK, "{}", last_error());
    available.then(|| {
        let bytes = unsafe { std::slice::from_raw_parts(data, len) };
        // The text after the header and its length, without its NUL.
        let text = bytes.get(8..bytes.len().saturating_sub(1)).unwrap_or_default();
        String::from_utf8(text.to_vec()).unwrap()
    })
}

fn updated(input: *mut crom_in_t) -> bool {
    let mut flag = false;
    assert_eq!(unsafe { crom_in_updated(input, &mut flag) }, CROM_OK, "{}", last_error());
    flag
}

#[test]
fn cycles_at_a_fixed_rate_until_the_schedule_is_done() {
    let t = Test::new();
    let cycle = create(t.component, schedule(5, 20));
    let start = Instant::now();
    let mut numbers = Vec::new();
    let mut last_time = 0;
    loop {
        let tick = begin(cycle, &[]);
        if tick.kind == CROM_TICK_STOP {
            assert_eq!((tick.stop, tick.cycle), (CROM_STOP_MAX_CYCLES, 0));
            break;
        }
        assert_eq!(tick.kind, CROM_TICK_STEP);
        // How late is a latency, promised to real-time cycles only (16.18).
        assert!(tick.now_ns > last_time && tick.late_ns >= 0, "{tick:?}");
        // The time of the system never starts again by itself.
        assert_eq!(tick.time_reset, 0, "{tick:?}");
        last_time = tick.now_ns;
        numbers.push(tick.cycle);
        end(cycle, &[]);
    }
    let elapsed = start.elapsed();
    assert_eq!(numbers, (1..=20).collect::<Vec<u64>>());
    // Never sooner than its period says; later on a loaded machine.
    assert!(elapsed >= Duration::from_millis(95), "{elapsed:?}");
    let r = report(cycle);
    assert_eq!((r.stop, r.steps, r.held, r.skipped), (CROM_STOP_MAX_CYCLES, 20, 0, 0), "{r:?}");
    assert!(r.max_step_ns >= 0 && r.max_late_ns >= 0);
    // Once over, it stays over.
    assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STOP);
    unsafe { crom_cycle_destroy(cycle) };
}

#[test]
fn a_cycle_shows_a_picture_of_its_inputs() {
    let t = Test::new();
    let (out, input, other) = (t.output("/t"), t.input("/t"), t.input("/other"));
    let inputs = [input, other];
    let cycle = create(t.component, schedule(1, 0));
    set(out, "zero");
    let tick = begin(cycle, &inputs);
    assert_eq!((tick.kind, tick.cycle), (CROM_TICK_STEP, 1));
    assert!(updated(input) && !updated(other));
    // What is published during the step is for the next cycle.
    set(out, "one");
    assert_eq!(read(crom_in_latest, input).as_deref(), Some("zero"));
    assert_eq!(read(crom_in_take, input).as_deref(), Some("zero"));
    assert_eq!(read(crom_in_take, input), None, "taken once per cycle");
    assert_eq!(read(crom_in_latest, input).as_deref(), Some("zero"));
    assert_eq!(read(crom_in_latest, other), None);
    end(cycle, &inputs);
    // Outside a cycle the input follows its topic again.
    assert!(updated(input));
    let tick = begin(cycle, &inputs);
    assert_eq!((tick.kind, tick.cycle), (CROM_TICK_STEP, 2));
    assert_eq!(read(crom_in_take, input).as_deref(), Some("one"));
    end(cycle, &inputs);
    // A cycle without news says so and keeps the sample.
    assert_eq!(begin(cycle, &inputs).kind, CROM_TICK_STEP);
    assert!(!updated(input));
    assert_eq!(read(crom_in_take, input), None);
    assert_eq!(read(crom_in_latest, input).as_deref(), Some("one"));
    // A step that is never closed is closed by the next begin: its cycle counts.
    assert_eq!(begin(cycle, &inputs).cycle, 4);
    end(cycle, &inputs);
    end(cycle, &inputs);
    assert_eq!(report(cycle).steps, 4);
    unsafe {
        crom_cycle_destroy(cycle);
        crom_in_destroy(input);
        crom_in_destroy(other);
        crom_out_destroy(out);
    }
}

#[test]
fn a_step_does_not_run_on_inputs_that_break_their_contract() {
    let t = Test::new();
    let (out, input) = (t.output("/sensor"), t.input("/sensor"));
    let inputs = [input];
    assert_eq!(unsafe { crom_in_set_max_age(input, 30 * MS) }, CROM_OK);
    let cycle = create(t.component, schedule(2, 0));
    for number in 1..=3 {
        let tick = begin(cycle, &inputs);
        assert_eq!((tick.kind, tick.cycle), (CROM_TICK_HELD, number), "nothing was ever written");
    }
    set(out, "reading");
    let published = Instant::now();
    let (mut steps, mut held) = (0, 0);
    while published.elapsed() < Duration::from_millis(90) {
        match begin(cycle, &inputs).kind {
            CROM_TICK_STEP => {
                assert!(published.elapsed() < Duration::from_millis(60), "a stale sample reached the step");
                assert_eq!(read(crom_in_latest, input).as_deref(), Some("reading"));
                steps += 1;
                end(cycle, &inputs);
            }
            CROM_TICK_HELD => held += 1,
            other => panic!("unexpected tick {other}"),
        }
    }
    assert!(steps >= 5 && held >= 10, "steps {steps}, held {held}");
    let r = report(cycle);
    assert_eq!((r.steps, r.held), (steps, held + 3));
    // A broken contract is never a cycle given to the life cycle (D-182).
    assert_eq!(r.withheld, 0);
    // A caller of before D-182 gets no `withheld`, and its report is still written.
    let mut old = crom_run_report_t { size: offset!(crom_run_report_t, withheld), ..report(cycle) };
    (old.withheld, old.held) = (77, 0);
    assert_eq!(unsafe { crom_cycle_report(cycle, &mut old) }, CROM_OK, "{}", last_error());
    assert_eq!((old.held, old.withheld), (held + 3, 77));
    // Without a contract an old sample is as good as any.
    assert_eq!(unsafe { crom_in_set_max_age(input, -1) }, CROM_OK);
    assert_eq!(begin(cycle, &inputs).kind, CROM_TICK_STEP);
    end(cycle, &inputs);
    // A contract of zero only admits a sample of this very instant.
    assert_eq!(unsafe { crom_in_set_max_age(input, 0) }, CROM_OK);
    assert_eq!(begin(cycle, &inputs).kind, CROM_TICK_HELD);
    unsafe {
        crom_cycle_destroy(cycle);
        crom_in_destroy(input);
        crom_out_destroy(out);
    }
}

#[test]
fn stopping_deadlines_and_reports() {
    let t = Test::new();
    let cycle = create(
        t.component,
        crom_schedule_t {
            size: std::mem::size_of::<crom_schedule_t>(),
            period_ns: 20 * MS,
            deadline_ns: 5 * MS,
            max_cycles: 0,
            handle_signals: 0,
            pin_cpu: 0,
            realtime: CROM_REALTIME_OFF,
            cpu: 0,
            start_state: 0,
            managed: 0,
            on_miss: CROM_MISS_WARN,
            miss_after: 0,
            miss_within: 0,
            on_stale: CROM_MISS_WARN,
            stale_after: 0,
            budget_ns: 2 * MS,
            stuck_after_ns: 0,
            on_stuck: 0,
            on_daemon_lost: 0,
            daemon_lost_after_ns: 0,
            on_alloc: 0,
            lifecycle_services: 0,
            run_flags: 0,
            at_most_ns: 0,
            priority: 0,
            offset_ns: 0,
        },
    );
    let mut told = Vec::new();
    for number in 1..=3u64 {
        let tick = begin(cycle, &[]);
        assert_eq!((tick.kind, tick.cycle), (CROM_TICK_STEP, number));
        told.push((tick.deadline_misses, tick.skipped));
        if number == 2 {
            std::thread::sleep(Duration::from_millis(50));
        }
        if number == 3 {
            assert_eq!(unsafe { crom_cycle_stop(cycle) }, CROM_OK);
            assert_eq!(unsafe { crom_cycle_stop(cycle) }, CROM_OK);
        }
        end(cycle, &[]);
    }
    let tick = begin(cycle, &[]);
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_STOP, CROM_STOP_STEP));
    assert_eq!(told, [(0, 0), (0, 0), (1, 1)], "the cycles late and skipped before each one");
    let r = report(cycle);
    // Cycle 2 ran 50 ms: its own deadline, the tick at 40 ms skipped, and cycle 3 late.
    assert_eq!((r.stop, r.steps, r.held, r.skipped), (CROM_STOP_STEP, 3, 0, 1), "{r:?}");
    assert_eq!(r.deadline_misses, 2, "{r:?}");
    // Over its budget of 2 ms: cycle 2 (cycle 3 started late but its step was short); a short
    // one too when a busy machine holds it over 2 ms.
    assert!((1..=3).contains(&r.budget_overruns), "{r:?}");
    assert!(r.max_step_ns >= 50 * MS && r.max_late_ns >= 5 * MS && r.max_late_ns < 20 * MS, "{r:?}");
    unsafe { crom_cycle_destroy(cycle) };
}

#[test]
fn a_request_to_shut_down_ends_the_cycles() {
    let t = Test::new();
    let slow = crom_schedule_t {
        size: std::mem::size_of::<crom_schedule_t>(),
        period_ns: 5_000 * MS,
        deadline_ns: 0,
        max_cycles: 0,
        handle_signals: 1,
        pin_cpu: 0,
        realtime: CROM_REALTIME_OFF,
        cpu: 0,
        start_state: 0,
        managed: 0,
        on_miss: CROM_MISS_WARN,
        miss_after: 0,
        miss_within: 0,
        on_stale: CROM_MISS_WARN,
        stale_after: 0,
        budget_ns: 0,
        stuck_after_ns: 0,
        on_stuck: 0,
        on_daemon_lost: 0,
        daemon_lost_after_ns: 0,
        on_alloc: 0,
        lifecycle_services: 0,
        run_flags: 0,
        at_most_ns: 0,
        priority: 0,
        offset_ns: 0,
    };
    let cycle = create(t.component, slow);
    assert!(crom_ok());
    assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STEP);
    end(cycle, &[]);
    let asker = std::thread::spawn(|| {
        std::thread::sleep(Duration::from_millis(100));
        let reason = std::ffi::CString::new("the test is over").unwrap();
        assert_eq!(unsafe { crom_shutdown(reason.as_ptr()) }, CROM_OK);
    });
    let start = Instant::now();
    let tick = begin(cycle, &[]);
    asker.join().unwrap();
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_STOP, CROM_STOP_SHUTDOWN));
    assert!(start.elapsed() < Duration::from_secs(2), "the request waited for the next cycle");
    assert!(!crom_ok());
    assert_eq!(report(cycle).stop, CROM_STOP_SHUTDOWN);
    // What stopped it: the first cause, what it said.
    let (mut kind, mut signal, mut text) = (-1, -1, std::ptr::null_mut());
    assert_eq!(unsafe { crom_why(&mut kind, &mut signal, &mut text) }, CROM_OK);
    assert_eq!((kind, signal), (CROM_WHY_REQUESTED, 0));
    assert_eq!(unsafe { std::ffi::CStr::from_ptr(text) }.to_str().unwrap(), "the test is over");
    unsafe { crom_string_free(text) };
    assert_eq!(unsafe { crom_shutdown(std::ptr::null()) }, CROM_OK);
    let (mut kind, mut text) = (-1, std::ptr::null_mut());
    assert_eq!(unsafe { crom_why(&mut kind, &mut signal, &mut text) }, CROM_OK);
    assert_eq!(unsafe { std::ffi::CStr::from_ptr(text) }.to_str().unwrap(), "the test is over", "the first stays");
    unsafe { crom_string_free(text) };
    assert_eq!(unsafe { crom_why(std::ptr::null_mut(), &mut signal, &mut text) }, CROM_ERR_ARGUMENT);
    // New cycles do not start while the request stands, and do once it is cleared.
    let second = create_named(t.component, "second", schedule(1, 0));
    assert_eq!(begin(second, &[]).kind, CROM_TICK_STOP);
    crom_shutdown_clear();
    let (mut kind, mut text) = (-1, 1 as *mut std::ffi::c_char);
    assert_eq!(unsafe { crom_why(&mut kind, &mut signal, &mut text) }, CROM_OK);
    assert!(kind == CROM_WHY_NONE && text.is_null(), "cleared");
    let third = create_named(t.component, "third", schedule(1, 0));
    assert_eq!(begin(third, &[]).kind, CROM_TICK_STEP);
    unsafe {
        crom_cycle_destroy(cycle);
        crom_cycle_destroy(second);
        crom_cycle_destroy(third);
    }
}

#[test]
fn misuse_is_an_error_and_changes_nothing() {
    let t = Test::new();
    let input = t.input("/t");
    let good = schedule(1, 0);
    let mut cycle: *mut crom_cycle_t = null_mut();
    let untouched = crom_tick_t {
        size: std::mem::size_of::<crom_tick_t>(),
        kind: 7,
        stop: 7,
        cycle: 7,
        now_ns: 7,
        late_ns: 7,
        time_reset: 7,
        mode_changed: 7,
        deadline_misses: 7,
        skipped: 7,
    };
    let mut tick = untouched;

    // Schedules that make no sense.
    for (what, bad) in [
        ("zero period", crom_schedule_t { period_ns: 0, ..good }),
        ("negative period", crom_schedule_t { period_ns: -5, ..good }),
        ("more than a day", crom_schedule_t { period_ns: 86_401 * 1000 * MS, ..good }),
        ("negative deadline", crom_schedule_t { deadline_ns: -1, ..good }),
        ("negative budget", crom_schedule_t { budget_ns: -1, ..good }),
        ("budget over the deadline", crom_schedule_t { budget_ns: good.period_ns + 1, ..good }),
        ("what a stuck step does, unknown", crom_schedule_t { on_stuck: 7, ..good }),
        ("ending the process, but after when", crom_schedule_t { on_stuck: CROM_STUCK_EXIT, ..good }),
        ("stuck after a negative time", crom_schedule_t { stuck_after_ns: -1, ..good }),
        // What wakes a step besides its clock, and the calling thread, are of an activity.
        ("waking on data", crom_schedule_t { run_flags: CROM_RUN_ON_NEW_DATA, ..good }),
        ("waking on requests", crom_schedule_t { run_flags: CROM_RUN_ON_REQUEST, ..good }),
        ("in the calling thread", crom_schedule_t { run_flags: CROM_RUN_IN_CALLING_THREAD, ..good }),
    ] {
        assert_eq!(unsafe { crom_cycle_create(t.component, &bad, &mut cycle) }, CROM_ERR_ARGUMENT, "{what}");
        assert!(cycle.is_null() && !last_error().is_empty(), "{what}");
    }
    // A flag that is neither true nor false, as C code may leave it.
    // Aligned as the struct (a plain byte array may not be: reading it is undefined behaviour).
    #[repr(C, align(8))]
    struct Aligned([u8; std::mem::size_of::<crom_schedule_t>()]);
    let mut aligned = Aligned([0u8; std::mem::size_of::<crom_schedule_t>()]);
    let raw = &mut aligned.0;
    raw[..8].copy_from_slice(&std::mem::size_of::<crom_schedule_t>().to_ne_bytes());
    raw[8..16].copy_from_slice(&MS.to_ne_bytes());
    // Its size (8 bytes), period (8), deadline (8) and max_cycles (8) come first.
    raw[32] = 7;
    assert_eq!(unsafe { crom_cycle_create(t.component, raw.as_ptr().cast(), &mut cycle) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("handle_signals"), "{}", last_error());
    raw[32] = 0;
    raw[33] = 3;
    assert_eq!(unsafe { crom_cycle_create(t.component, raw.as_ptr().cast(), &mut cycle) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("pin_cpu"), "{}", last_error());
    for bad in [-1, 3, i32::MAX] {
        let schedule = crom_schedule_t { realtime: bad, ..good };
        assert_eq!(unsafe { crom_cycle_create(t.component, &schedule, &mut cycle) }, CROM_ERR_ARGUMENT, "{bad}");
    }

    assert_eq!(unsafe { crom_cycle_create(t.component, null(), &mut cycle) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_cycle_create(t.component, &good, null_mut()) }, CROM_ERR_ARGUMENT);

    assert!(cycle.is_null());

    let cycle = create(t.component, good);
    let inputs = [input];
    let with_null = [input, null_mut()];
    let calls = unsafe {
        [
            ("begin: cycle", crom_cycle_begin(null_mut(), inputs.as_ptr(), 1, &mut tick)),
            ("begin: inputs", crom_cycle_begin(cycle, null(), 1, &mut tick)),
            ("begin: an input", crom_cycle_begin(cycle, with_null.as_ptr(), 2, &mut tick)),
            ("begin: tick", crom_cycle_begin(cycle, inputs.as_ptr(), 1, null_mut())),
            ("begin: too many", crom_cycle_begin(cycle, inputs.as_ptr(), usize::MAX, &mut tick)),
            ("end: cycle", crom_cycle_end(null_mut(), inputs.as_ptr(), 1)),
            ("end: inputs", crom_cycle_end(cycle, null(), 1)),
            ("end: an input", crom_cycle_end(cycle, with_null.as_ptr(), 2)),
            ("stop: cycle", crom_cycle_stop(null_mut())),
            ("report: cycle", crom_cycle_report(null_mut(), &mut std::mem::zeroed())),
            ("report: out", crom_cycle_report(cycle, null_mut())),
            ("max age: input", crom_in_set_max_age(null_mut(), 5)),
        ]
    };
    for (what, status) in calls {
        assert_eq!(status, CROM_ERR_ARGUMENT, "{what}");
    }
    assert_eq!((tick.kind, tick.stop, tick.cycle, tick.now_ns, tick.late_ns), (7, 7, 7, 7, 7), "an output was touched");
    // None of that started a cycle or froze the input.
    assert_eq!(report(cycle).steps + report(cycle).held, 0);
    let first = begin(cycle, &inputs);
    assert_eq!((first.kind, first.cycle), (CROM_TICK_STEP, 1));
    end(cycle, &inputs);
    // The same input twice is one input looked at twice, not a crash.
    let twice = [input, input];
    assert_eq!(begin(cycle, &twice).kind, CROM_TICK_STEP);
    end(cycle, &twice);
    // No inputs at all, with or without a pointer.
    assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, &mut tick) }, CROM_OK);
    assert_eq!(unsafe { crom_cycle_end(cycle, null(), 0) }, CROM_OK);
    unsafe {
        crom_cycle_destroy(cycle);
        crom_cycle_destroy(null_mut());
        crom_in_destroy(input);
    }
}

#[test]
fn real_time_when_asked_for() {
    let t = Test::new();
    let permitted = std::thread::spawn(|| crom::rt::RealTime::enter(1, None).is_ok()).join().unwrap();
    let component = t.component as usize;
    // In a thread of its own: real time belongs to the thread that runs the cycles.
    std::thread::spawn(move || {
        let component = component as *mut crom_component_t;
        let asked =
            crom_schedule_t { deadline_ns: MS, realtime: CROM_REALTIME_IF_PERMITTED, max_cycles: 2, ..schedule(5, 0) };
        let cycle = create(component, asked);
        assert_eq!(report(cycle).realtime_priority, 0, "nothing ran yet");
        assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STEP);
        assert_eq!(crom::rt::current_priority(), permitted.then_some(80));
        end(cycle, &[]);
        assert_eq!(report(cycle).realtime_priority, if permitted { 80 } else { 0 });
        unsafe { crom_cycle_destroy(cycle) };
        assert_eq!(crom::rt::current_priority(), None, "the thread was left in real time");

        // Required and tied to a processor that is not there: nothing runs.
        let impossible = crom_schedule_t { realtime: CROM_REALTIME_REQUIRED, pin_cpu: 1, cpu: 1023, ..schedule(5, 0) };
        let cycle = create(component, impossible);
        let mut tick = crom_tick_t {
            size: std::mem::size_of::<crom_tick_t>(),
            kind: 7,
            stop: 7,
            cycle: 7,
            now_ns: 7,
            late_ns: 7,
            time_reset: 7,
            mode_changed: 7,
            deadline_misses: 7,
            skipped: 7,
        };
        assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, &mut tick) }, CROM_ERR_IO, "{}", last_error());
        assert!(tick.kind == 7 && !last_error().is_empty());
        unsafe { crom_cycle_destroy(cycle) };
        assert_eq!(crom::rt::current_priority(), None);
    })
    .join()
    .unwrap();
}

#[test]
fn stretches_of_a_step_go_to_the_trace() {
    let t = Test::new();
    let cycle = create(t.component, schedule(1, 0));
    let (plan, long) = (c("plan"), c(&"x".repeat(200)));
    assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STEP);
    let start = crom_monotonic_ns();
    assert!(start > 0 && crom_monotonic_ns() >= start);
    let calls = unsafe {
        [
            ("a stretch", crom_cycle_trace(cycle, plan.as_ptr(), start, start + 500), CROM_OK),
            ("ends before it starts", crom_cycle_trace(cycle, plan.as_ptr(), start, start - 1), CROM_OK),
            ("a long name", crom_cycle_trace(cycle, long.as_ptr(), start, start + 1), CROM_OK),
            ("no cycle", crom_cycle_trace(null_mut(), plan.as_ptr(), 0, 1), CROM_ERR_ARGUMENT),
            ("no name", crom_cycle_trace(cycle, null(), 0, 1), CROM_ERR_ARGUMENT),
            ("an empty name", crom_cycle_trace(cycle, c("").as_ptr(), 0, 1), CROM_ERR_ARGUMENT),
            ("not text", crom_cycle_trace(cycle, [0xffu8 as i8, 0].as_ptr().cast(), 0, 1), CROM_ERR_ARGUMENT),
        ]
    };
    for (what, status, expected) in calls {
        assert_eq!(status, expected, "{what}: {}", last_error());
    }
    end(cycle, &[]);
    let mut found = crom_shm::scan_traces(&t.dir.join("trace")).unwrap();
    assert_eq!(found.len(), 1);
    let mut spans = Vec::new();
    found[0].1.read(|s| spans.push((s.name.to_string(), s.end_ns - s.start_ns)));
    assert_eq!(found[0].1.owner(), "/node");
    assert_eq!(spans[0], ("plan".to_string(), 500));
    assert_eq!(spans[1], ("plan".to_string(), 0), "an end before the start is a stretch of no length");
    assert_eq!((spans[2].0.len(), spans[2].1), (63, 1));
    assert_eq!(spans[3].0, "step");
    unsafe { crom_cycle_destroy(cycle) };
    assert!(crom_shm::scan_traces(&t.dir.join("trace")).unwrap().is_empty());
}

#[test]
fn stages_of_one_cycle_run_in_order_on_fresh_pictures() {
    let t = Test::new();
    let (first_out, second_in) = (t.output("/a"), t.input("/a"));
    // The cycle that keeps the time has no component; each stage has its own.
    let whole = create(null_mut(), schedule(2, 3));
    let (first, second) = (create(t.component, schedule(2, 0)), create_named(t.component, "second", schedule(2, 0)));
    let mut seen = Vec::new();
    loop {
        let tick = begin(whole, &[]);
        if tick.kind == CROM_TICK_STOP {
            break;
        }
        let mut stage = crom_tick_t {
            size: std::mem::size_of::<crom_tick_t>(),
            kind: -1,
            stop: -1,
            cycle: 0,
            now_ns: 0,
            late_ns: 0,
            time_reset: 0,
            mode_changed: 0,
            deadline_misses: 0,
            skipped: 0,
        };
        // First stage: publishes the number of the cycle.
        assert_eq!(
            unsafe { crom_cycle_begin_within(first, whole, null(), 0, &mut stage) },
            CROM_OK,
            "{}",
            last_error()
        );
        assert_eq!((stage.kind, stage.cycle), (CROM_TICK_STEP, tick.cycle));
        set(first_out, &tick.cycle.to_string());
        end(first, &[]);
        // Second stage: its picture already holds what the first one just published.
        let inputs = [second_in];
        assert_eq!(unsafe { crom_cycle_begin_within(second, whole, inputs.as_ptr(), 1, &mut stage) }, CROM_OK);
        seen.push(read(crom_in_latest, second_in).unwrap());
        end(second, &inputs);
        end(whole, &[]);
    }
    assert_eq!(seen, ["1", "2", "3"]);
    assert_eq!((report(whole).steps, report(first).steps, report(second).steps), (3, 3, 3));
    // Misuse.
    let mut tick = crom_tick_t {
        size: std::mem::size_of::<crom_tick_t>(),
        kind: 7,
        stop: 7,
        cycle: 7,
        now_ns: 7,
        late_ns: 7,
        time_reset: 7,
        mode_changed: 7,
        deadline_misses: 7,
        skipped: 7,
    };
    let calls = unsafe {
        [
            ("no stage", crom_cycle_begin_within(null_mut(), whole, null(), 0, &mut tick)),
            ("no whole", crom_cycle_begin_within(first, null(), null(), 0, &mut tick)),
            ("itself", crom_cycle_begin_within(first, first, null(), 0, &mut tick)),
            ("no tick", crom_cycle_begin_within(first, whole, null(), 0, null_mut())),
            ("no inputs", crom_cycle_begin_within(first, whole, null(), 1, &mut tick)),
        ]
    };
    for (what, status) in calls {
        assert_eq!(status, CROM_ERR_ARGUMENT, "{what}");
    }
    assert_eq!(tick.kind, 7);
    unsafe {
        crom_cycle_destroy(first);
        crom_cycle_destroy(second);
        crom_cycle_destroy(whole);
        crom_in_destroy(second_in);
        crom_out_destroy(first_out);
    }
}

fn begin_within(cycle: *mut crom_cycle_t, whole: *mut crom_cycle_t) -> crom_tick_t {
    let mut tick = crom_tick_t {
        size: std::mem::size_of::<crom_tick_t>(),
        kind: -1,
        stop: -1,
        cycle: 99,
        now_ns: -1,
        late_ns: -1,
        time_reset: -1,
        mode_changed: -1,
        deadline_misses: 1,
        skipped: 1,
    };
    let status = unsafe { crom_cycle_begin_within(cycle, whole, null(), 0, &mut tick) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    tick
}

#[test]
fn a_component_has_cycles_with_a_name_besides_its_main_ones() {
    let t = Test::new();
    let main = create(t.component, schedule(5, 0));
    let fast = create_named(t.component, "fast", schedule(1, 0));
    // The fast ones follow: nothing runs until the main cycles made the component active.
    let mut tick = crom_tick_t {
        size: std::mem::size_of::<crom_tick_t>(),
        kind: -1,
        stop: -1,
        cycle: 0,
        now_ns: 0,
        late_ns: 0,
        time_reset: 0,
        mode_changed: 0,
        deadline_misses: 0,
        skipped: 0,
    };
    let whole = create(null_mut(), schedule(1, 0));
    assert_eq!(begin(whole, &[]).kind, CROM_TICK_STEP);
    assert_eq!(begin_within(fast, whole).kind, CROM_TICK_REST);
    end(whole, &[]);
    assert_eq!(begin(main, &[]).kind, CROM_TICK_STEP);
    end(main, &[]);
    assert_eq!(begin(fast, &[]).kind, CROM_TICK_STEP);
    end(fast, &[]);
    assert_eq!((report(main).steps, report(fast).steps), (1, 1));

    // One with each name at a time, and names a person can type.
    let mut other = null_mut();
    let good = schedule(1, 0);
    let named = |name: &str, other: &mut *mut crom_cycle_t| {
        let name = c(name);
        unsafe { crom_cycle_create_named(t.component, name.as_ptr(), &good, other) }
    };
    assert_eq!(named("fast", &mut other), CROM_ERR_ARGUMENT);
    assert!(last_error().contains("already has a cycle 'fast'"), "{}", last_error());
    assert_eq!(unsafe { crom_cycle_create(t.component, &good, &mut other) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("already has a main cycle"), "{}", last_error());
    for bad in ["", "two words", "a:b", "a/b"] {
        assert_eq!(named(bad, &mut other), CROM_ERR_ARGUMENT, "{bad}");
        assert!(last_error().contains("not a name for a cycle"), "{bad}: {}", last_error());
    }
    let name = c("slow");
    unsafe {
        // A NULL component is the component of the process (D-124, tests/process.rs).
        assert_eq!(crom_cycle_create_named(t.component, null(), &good, &mut other), CROM_ERR_ARGUMENT);
        assert_eq!(crom_cycle_create_named(t.component, name.as_ptr(), null(), &mut other), CROM_ERR_ARGUMENT);
        assert_eq!(crom_cycle_create_named(t.component, name.as_ptr(), &good, null_mut()), CROM_ERR_ARGUMENT);
    }
    assert!(other.is_null(), "a refused call wrote a cycle");
    let _ = &mut tick;
    // A name is free again once its cycles are destroyed.
    unsafe { crom_cycle_destroy(fast) };
    let again = create_named(t.component, "fast", schedule(1, 0));
    unsafe {
        crom_cycle_destroy(again);
        crom_cycle_destroy(main);
        crom_cycle_destroy(whole);
    }
}

#[test]
fn a_component_follows_the_life_cycle_of_another() {
    let t = Test::new();
    let c_dir = c(t.dir.to_str().unwrap());
    let make = |name: &str| {
        let (name, mut made) = (c(name), null_mut());
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 4, c_dir.as_ptr(), &mut made) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        made
    };
    let state = |component: *mut crom_component_t| {
        let mut now = -1;
        assert_eq!(unsafe { crom_component_state(component, &mut now) }, CROM_OK, "{}", last_error());
        now
    };
    let (follower, busy) = (make("follower"), make("busy"));
    assert_eq!(unsafe { crom_component_follow(follower, t.component) }, CROM_OK, "{}", last_error());
    assert_eq!((state(t.component), state(follower)), (CROM_STATE_UNCONFIGURED, CROM_STATE_UNCONFIGURED));

    // Its cycles rest until the main cycles of the leader make it active.
    let whole = create(null_mut(), schedule(1, 0));
    let leader = create(t.component, schedule(1, 0));
    let following = create(follower, schedule(1, 0));
    assert_eq!(begin(whole, &[]).kind, CROM_TICK_STEP);
    assert_eq!(begin_within(following, whole).kind, CROM_TICK_REST);
    assert_eq!(begin_within(leader, whole).kind, CROM_TICK_STEP);
    end(leader, &[]);
    assert_eq!((state(t.component), state(follower)), (CROM_STATE_ACTIVE, CROM_STATE_ACTIVE));
    assert_eq!(begin_within(following, whole).kind, CROM_TICK_STEP);
    end(following, &[]);
    end(whole, &[]);

    // Misuse: itself, twice, with cycles already, nobody, and no place for the answer.
    let cycle = create(busy, schedule(1, 0));
    let mut none = 7;
    unsafe {
        assert_eq!(crom_component_follow(follower, follower), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_follow(follower, t.component), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("already follows"), "{}", last_error());
        assert_eq!(crom_component_follow(busy, t.component), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("already has cycles"), "{}", last_error());
        assert_eq!(crom_component_follow(null_mut(), t.component), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_follow(busy, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_state(null_mut(), &mut none), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_state(busy, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(none, 7);
        crom_cycle_destroy(cycle);
        crom_cycle_destroy(following);
        crom_cycle_destroy(leader);
        crom_cycle_destroy(whole);
        crom_component_destroy(follower);
        crom_component_destroy(busy);
    }
}

#[test]
fn a_stage_with_a_longer_period_goes_at_its_own_rate() {
    let t = Test::new();
    let whole = create(null_mut(), schedule(2, 7));
    let every = create(t.component, schedule(2, 0));
    let third = create_named(t.component, "third", schedule(6, 0));
    let hurried = create_named(t.component, "hurried", schedule(1, 0));
    let mut kinds = Vec::new();
    loop {
        let tick = begin(whole, &[]);
        if tick.kind == CROM_TICK_STOP {
            break;
        }
        assert_eq!(begin_within(every, whole).kind, CROM_TICK_STEP);
        end(every, &[]);
        let stage = begin_within(third, whole);
        kinds.push(stage.kind);
        if stage.kind == CROM_TICK_STEP {
            end(third, &[]);
        }
        // More often than its sequence: an error that says so, every time.
        let mut none = crom_tick_t {
            size: std::mem::size_of::<crom_tick_t>(),
            kind: 7,
            stop: 7,
            cycle: 7,
            now_ns: 7,
            late_ns: 7,
            time_reset: 7,
            mode_changed: 7,
            deadline_misses: 7,
            skipped: 7,
        };
        let status = unsafe { crom_cycle_begin_within(hurried, whole, null(), 0, &mut none) };
        assert_eq!(status, CROM_ERR_ARGUMENT);
        assert!(last_error().contains("more often than its sequence"), "{}", last_error());
        assert_eq!(none.kind, 7);
        end(whole, &[]);
    }
    // Exact while the sequence lost no cycle; never more often than its rate.
    let steps = kinds.iter().filter(|kind| **kind == CROM_TICK_STEP).count();
    assert!(kinds.iter().all(|kind| *kind == CROM_TICK_STEP || *kind == CROM_TICK_REST), "{kinds:?}");
    assert!((1..=3).contains(&steps), "{kinds:?}");
    if report(whole).skipped == 0 {
        let (s, r) = (CROM_TICK_STEP, CROM_TICK_REST);
        assert_eq!(kinds, [s, r, r, s, r, r, s]);
    }
    assert_eq!((report(every).steps, report(third).steps), (7, steps as u64));
    assert_eq!(report(hurried).steps, 0);
    unsafe {
        crom_cycle_destroy(every);
        crom_cycle_destroy(third);
        crom_cycle_destroy(hurried);
        crom_cycle_destroy(whole);
    }
}

// A binding that is handed a transition and begins again without answering it: the
// transition counts as refused, and the component does not move on as if it were made.
// Verifies SR-38.
#[test]
fn a_transition_never_answered_counts_as_refused() {
    let t = Test::new();
    let cycle = create(t.component, crom_schedule_t { managed: 1, ..schedule(2, 0) });
    let tick = begin(cycle, &[]);
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_TRANSITION, CROM_TRANSITION_CONFIGURE));
    // Not answered: begun again, it waits unconfigured; somebody shuts it down meanwhile.
    let domain = crom::Domain::with_dir(4, &t.dir).unwrap();
    let asker = std::thread::spawn(move || {
        let start = std::time::Instant::now();
        while crom::manage::look(&domain, "/node").ok().and_then(|l| l.state) != Some(crom::State::Unconfigured) {
            assert!(start.elapsed() < std::time::Duration::from_secs(10), "never seen unconfigured");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let _ =
            crom::manage::transition(&domain, "/node", crom::Transition::Shutdown, std::time::Duration::from_secs(5));
    });
    let again = begin(cycle, &[]);
    assert_eq!((again.kind, again.stop), (CROM_TICK_TRANSITION, CROM_TRANSITION_SHUTDOWN), "not activated");
    assert_eq!(unsafe { crom_cycle_transition_done(cycle, true) }, CROM_OK);
    asker.join().unwrap();
    unsafe { crom_cycle_destroy(cycle) };
}

// A stage begun again without being ended is ended first; one with its own number of
// cycles stops at it, and says so to whoever drives it.
// Verifies SR-27.
#[test]
fn a_stage_begun_again_is_ended_first_and_stops_at_its_own_count() {
    let t = Test::new();
    let whole = create(null_mut(), schedule(2, 0));
    let stage = create(t.component, schedule(2, 2));
    assert_eq!(begin(whole, &[]).kind, CROM_TICK_STEP);
    assert_eq!(begin_within(stage, whole).kind, CROM_TICK_STEP);
    // Not ended: begun again, it ends the step first, and that is its second.
    assert_eq!(begin_within(stage, whole).kind, CROM_TICK_STEP);
    end(whole, &[]);
    assert_eq!(begin(whole, &[]).kind, CROM_TICK_STEP);
    assert_eq!(begin_within(stage, whole).kind, CROM_TICK_STOP, "its two cycles are done");
    end(whole, &[]);
    unsafe {
        crom_cycle_destroy(stage);
        crom_cycle_destroy(whole);
    }
}

#[test]
fn a_stage_is_handed_its_transitions() {
    let t = Test::new();
    let whole = create(null_mut(), schedule(2, 0));
    let managed = crom_schedule_t { managed: 1, ..schedule(2, 0) };
    let stage = create(t.component, managed);
    assert_eq!(begin(whole, &[]).kind, CROM_TICK_STEP);
    // To where it starts, one transition at a time, in this same cycle of the sequence.
    let tick = begin_within(stage, whole);
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_TRANSITION, CROM_TRANSITION_CONFIGURE));
    assert_eq!(unsafe { crom_cycle_transition_done(stage, true) }, CROM_OK);
    let tick = begin_within(stage, whole);
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_TRANSITION, CROM_TRANSITION_ACTIVATE));
    // Refused: the component stays inactive, and rests.
    assert_eq!(unsafe { crom_cycle_transition_done(stage, false) }, CROM_OK);
    assert_eq!(begin_within(stage, whole).kind, CROM_TICK_REST);
    end(whole, &[]);
    assert_eq!(report(stage).steps, 0);
    unsafe {
        crom_cycle_destroy(stage);
        crom_cycle_destroy(whole);
    }
}

#[test]
fn the_threads_of_its_cycles_use_a_component_at_once() {
    let t = Test::new();
    // Handles are plain pointers: what is shared is the component behind them.
    struct Shared(*mut crom_component_t);
    unsafe impl Sync for Shared {}
    let shared = Shared(t.component);
    let main = create(t.component, schedule(1, 0));
    assert_eq!(begin(main, &[]).kind, CROM_TICK_STEP);
    end(main, &[]);
    std::thread::scope(|scope| {
        for name in ["one", "two", "three"] {
            let shared = &shared;
            scope.spawn(move || {
                let cycle = create_named(shared.0, name, schedule(1, 40));
                let (message, topic, ty) = (c(""), c(&format!("/{name}")), c(TYPE));
                loop {
                    let tick = begin(cycle, &[]);
                    if tick.kind == CROM_TICK_STOP {
                        break;
                    }
                    // What a step does with its component: the time, a word, a connection.
                    let (mut now, mut out) = (0i64, null_mut());
                    unsafe {
                        assert_eq!(crom_now_ns(shared.0, &mut now), CROM_OK);
                        assert_eq!(crom_log(shared.0, CROM_LOG_DEBUG, message.as_ptr()), CROM_OK);
                        if tick.cycle % 10 == 0 {
                            let status = crom_connect_out(shared.0, topic.as_ptr(), ty.as_ptr(), null(), &mut out);
                            assert_eq!(status, CROM_OK, "{}", last_error());
                            crom_out_destroy(out);
                        }
                    }
                    assert!(now > 0);
                    end(cycle, &[]);
                }
                assert_eq!(report(cycle).steps, 40);
                unsafe { crom_cycle_destroy(cycle) };
            });
        }
    });
    unsafe { crom_cycle_destroy(main) };
}

// What a member of a group was asked, and what it answers: its context.
struct Member {
    name: &'static str,
    component: *mut crom_component_t,
    log: *const Mutex<Vec<String>>,
    refuse: std::cell::Cell<Option<i32>>,
}

unsafe extern "C" fn on_transition(context: *mut std::ffi::c_void, transition: i32) -> bool {
    // SAFETY: the tests give a Member that outlives the component.
    let member = unsafe { &*(context as *const Member) };
    // Its component is free to use: nobody holds it while its code runs.
    let mut state = -1;
    assert_eq!(unsafe { crom_component_state(member.component, &mut state) }, CROM_OK);
    // SAFETY: the log outlives the members.
    unsafe { &*member.log }.lock().unwrap().push(format!("{}:{transition}", member.name));
    member.refuse.get() != Some(transition)
}

#[test]
fn a_group_runs_the_code_of_each_member_in_order() {
    let t = Test::new();
    let c_dir = c(t.dir.to_str().unwrap());
    let make = |name: &str| {
        let (name, mut made) = (c(name), null_mut());
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 4, c_dir.as_ptr(), &mut made) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        made
    };
    let log = Mutex::new(Vec::<String>::new());
    let said = || std::mem::take(&mut *log.lock().unwrap()).join(" ");
    let (a, b) = (make("a"), make("b"));
    let leader = Member { name: "system", component: t.component, log: &log, refuse: None.into() };
    let member_a = Member { name: "a", component: a, log: &log, refuse: None.into() };
    let member_b = Member { name: "b", component: b, log: &log, refuse: Some(CROM_TRANSITION_ACTIVATE).into() };
    let context = |m: &Member| m as *const Member as *mut std::ffi::c_void;
    unsafe {
        assert_eq!(crom_component_follow_with(a, t.component, Some(on_transition), context(&member_a)), CROM_OK);
        assert_eq!(crom_component_follow_with(b, t.component, Some(on_transition), context(&member_b)), CROM_OK);
    }
    let by_hand = |transition: i32, leader: &Member| {
        let mut made = false;
        let status = unsafe {
            crom_component_transition(t.component, transition, Some(on_transition), context(leader), &mut made)
        };
        assert_eq!(status, CROM_OK, "{}", last_error());
        made
    };
    // Up: the leader first. A refusal undoes those that made it, in reverse order.
    assert!(by_hand(CROM_TRANSITION_CONFIGURE, &leader));
    assert_eq!(said(), "system:1 a:1 b:1");
    assert!(!by_hand(CROM_TRANSITION_ACTIVATE, &leader));
    assert_eq!(said(), "system:3 a:3 b:3 a:4 system:4");
    member_b.refuse.set(None);
    assert!(by_hand(CROM_TRANSITION_ACTIVATE, &leader));
    assert_eq!(said(), "system:3 a:3 b:3");
    // Down: the followers first, in reverse order, and refused or not it is made.
    leader.refuse.set(Some(CROM_TRANSITION_DEACTIVATE));
    assert!(by_hand(CROM_TRANSITION_DEACTIVATE, &leader));
    assert_eq!(said(), "b:4 a:4 system:4");
    // The leader's code may be none; transitions that do not apply are not made.
    let mut made = true;
    assert_eq!(
        unsafe { crom_component_transition(t.component, CROM_TRANSITION_ACTIVATE, None, null_mut(), &mut made) },
        CROM_OK
    );
    assert!(made);
    assert_eq!(said(), "a:3 b:3");
    assert!(!by_hand(CROM_TRANSITION_CONFIGURE, &leader));
    assert_eq!(said(), "");

    // Asked of the cycles: the leader's cycle hands out the transitions, the code of the
    // followers runs inside them, and a refusal hands the leader the one that undoes its own.
    assert!(by_hand(CROM_TRANSITION_DEACTIVATE, {
        leader.refuse.set(None);
        &leader
    }));
    said();
    member_b.refuse.set(Some(CROM_TRANSITION_ACTIVATE));
    let whole = create(null_mut(), schedule(2, 0));
    let stage = create(t.component, crom_schedule_t { managed: 1, ..schedule(2, 0) });
    unsafe {
        let mut made = false;
        assert_eq!(
            crom_component_transition(t.component, CROM_TRANSITION_DEACTIVATE, None, null_mut(), &mut made),
            CROM_ERR_ARGUMENT
        );
        assert!(last_error().contains("a run drives its group"), "{}", last_error());
        assert_eq!(
            crom_component_transition(a, CROM_TRANSITION_DEACTIVATE, None, null_mut(), &mut made),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_component_transition(t.component, 9, None, null_mut(), &mut made), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_component_transition(t.component, CROM_TRANSITION_ACTIVATE, None, null_mut(), null_mut()),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_component_follow_with(a, t.component, None, null_mut()), CROM_ERR_ARGUMENT);
    }
    assert_eq!(begin(whole, &[]).kind, CROM_TICK_STEP);
    let tick = begin_within(stage, whole);
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_TRANSITION, CROM_TRANSITION_ACTIVATE), "from inactive");
    assert_eq!(unsafe { crom_cycle_transition_done(stage, true) }, CROM_OK);
    assert_eq!(said(), "a:3 b:3 a:4");
    let tick = begin_within(stage, whole);
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_TRANSITION, CROM_TRANSITION_DEACTIVATE), "the leader undoes");
    assert_eq!(unsafe { crom_cycle_transition_done(stage, true) }, CROM_OK);
    assert_eq!(begin_within(stage, whole).kind, CROM_TICK_REST);
    let mut state = -1;
    assert_eq!(unsafe { crom_component_state(b, &mut state) }, CROM_OK);
    assert_eq!(state, CROM_STATE_INACTIVE);
    end(whole, &[]);
    unsafe {
        crom_cycle_destroy(stage);
        crom_cycle_destroy(whole);
        crom_component_destroy(a);
        crom_component_destroy(b);
    }
}

unsafe extern "C" fn accept(_: *mut c_void, _: i32) -> bool {
    true
}

// The edges of the arguments of cycles, schedules and the process: what is not valid is
// refused, what may be left out is taken as nothing.
// Verifies SR-39, SR-41.
#[test]
fn cycles_schedules_and_the_process_refuse_what_is_not_valid() {
    let t = Test::new();
    let mut cycle = null_mut();
    // Managed is a flag: 2 is neither.
    let twice = crom_schedule_t { managed: 2, ..schedule(2, 1) };
    assert_eq!(unsafe { crom_cycle_create(t.component, &twice, &mut cycle) }, CROM_ERR_ARGUMENT);
    assert!(cycle.is_null());
    // Warnings that say when are taken as they are.
    let warned = crom_schedule_t { miss_after: 2, miss_within: 4, stale_after: 3, ..schedule(2, 1) };
    let named = c("warned");
    assert_eq!(
        unsafe { crom_cycle_create_named(t.component, named.as_ptr(), &warned, &mut cycle) },
        CROM_OK,
        "{}",
        last_error()
    );
    // A cycle cannot lead itself; it leads another.
    assert_eq!(unsafe { crom_cycle_lead(cycle, cycle) }, CROM_ERR_ARGUMENT);
    let (other_name, mut other) = (c("led"), null_mut());
    assert_eq!(
        unsafe { crom_cycle_create_named(t.component, other_name.as_ptr(), &schedule(2, 1), &mut other) },
        CROM_OK
    );
    assert_eq!(unsafe { crom_cycle_lead(cycle, other) }, CROM_OK, "{}", last_error());
    unsafe {
        crom_cycle_destroy(other);
        crom_cycle_destroy(cycle);
    }
    // A schedule shorter than the one of 1.0 is not written.
    let mut short = schedule(2, 0);
    short.size = 8;
    assert_eq!(unsafe { crom_schedule_set(&mut short, CROM_SCHEDULE_MAX_CYCLES, 3) }, CROM_ERR_ARGUMENT);
    // A component cannot follow itself, nor can nothing follow.
    assert_eq!(
        unsafe { crom_component_follow_with(t.component, t.component, Some(accept), null_mut()) },
        CROM_ERR_ARGUMENT
    );
    assert_eq!(
        unsafe { crom_component_follow_with(null_mut(), t.component, Some(accept), null_mut()) },
        CROM_ERR_ARGUMENT
    );
    // Arguments of a program: none is fine, too many are not.
    assert_eq!(unsafe { crom_init(0, null()) }, CROM_OK, "{}", last_error());
    let program = c("program");
    assert_eq!(unsafe { crom_init(0, [program.as_ptr()].as_ptr()) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_init(-1, null()) }, CROM_ERR_ARGUMENT);
    let (name, dummy, mut made) = (c("args"), c("x"), null_mut());
    let list = [dummy.as_ptr()];
    assert_eq!(
        unsafe { crom_component_create_with(name.as_ptr(), null(), list.as_ptr(), usize::MAX, &mut made) },
        CROM_ERR_ARGUMENT
    );
    assert!(made.is_null());
}

// The main cycles of the component of the process, made without naming a component.
// Verifies SR-44.
#[test]
fn the_main_cycles_of_the_process_are_made_without_a_component() {
    let _t = Test::new();
    let mut cycle = null_mut();
    let status = unsafe { crom_cycle_create_named(null_mut(), null(), &schedule(2, 1), &mut cycle) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert!(!cycle.is_null());
    unsafe { crom_cycle_destroy(cycle) };
}

// The allocations of a real-time step (Aud-4), as libcrom_watch tells them: counted by the
// cycle, only inside its steps; on_alloc stops it if asked. Callers of 1.0 still pass the
// smaller structs.
// Verifies SR-46.
#[test]
fn allocations_told_inside_a_real_time_step_are_counted_and_may_stop_it() {
    let t = Test::new();
    let mut rt = schedule(2, 10);
    rt.realtime = CROM_REALTIME_IF_PERMITTED;
    let cycle = create(t.component, rt);
    // Outside a step: nothing counts.
    crom_alloc_note();
    for n in 1..=10u64 {
        let tick = begin(cycle, &[]);
        assert_eq!(tick.kind, CROM_TICK_STEP);
        if n % 2 == 0 {
            crom_alloc_note();
        }
        end(cycle, &[]);
        crom_alloc_note();
    }
    assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STOP);
    let r = report(cycle);
    assert_eq!((r.steps, r.allocations, r.stop), (10, 5, CROM_STOP_MAX_CYCLES), "{r:?}");
    // A caller of 1.0 gets no `allocations`, and its report is still written.
    let mut old = crom_run_report_t { size: offset!(crom_run_report_t, allocations), ..report(cycle) };
    old.allocations = 77;
    old.steps = 0;
    assert_eq!(unsafe { crom_cycle_report(cycle, &mut old) }, CROM_OK, "{}", last_error());
    assert_eq!((old.steps, old.allocations), (10, 77));
    unsafe { crom_cycle_destroy(cycle) };
    // Asked to stop: the cycle after the step that allocated ends the run.
    let mut strict = rt;
    strict.on_alloc = CROM_MISS_STOP;
    strict.max_cycles = 100;
    let cycle = create(t.component, strict);
    for _ in 0..3 {
        assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STEP);
        end(cycle, &[]);
    }
    assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STEP);
    crom_alloc_note();
    end(cycle, &[]);
    let tick = begin(cycle, &[]);
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_STOP, CROM_STOP_ALLOCATED));
    assert_eq!(report(cycle).allocations, 1);
    unsafe { crom_cycle_destroy(cycle) };
    // Without real time, nothing is watched.
    let plain = create(t.component, schedule(2, 3));
    while begin(plain, &[]).kind == CROM_TICK_STEP {
        crom_alloc_note();
        end(plain, &[]);
    }
    assert_eq!(report(plain).allocations, 0);
    unsafe { crom_cycle_destroy(plain) };
    // A schedule of 1.0, without on_alloc: warn, as before.
    let old = crom_schedule_t { size: offset!(crom_schedule_t, on_alloc), on_alloc: 99, ..rt };
    let cycle = create(t.component, old);
    unsafe { crom_cycle_destroy(cycle) };
    // What is no CROM_MISS_ value is refused.
    let wrong = crom_schedule_t { on_alloc: 9, ..rt };
    let mut none = null_mut();
    assert_eq!(unsafe { crom_cycle_create(t.component, &wrong, &mut none) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("on_alloc: 9 is not a CROM_MISS_ value"), "{}", last_error());
    assert!(none.is_null());
}

// The services of a ROS 2 managed node as the schedule asks for them (D-157): by the rule
// (managed or not starting active), always or never; any other value is refused.
#[test]
fn the_schedule_says_whether_the_services_of_a_managed_node_are_offered() {
    let services = |t: &Test| {
        std::fs::read_dir(t.dir.join("endpoints"))
            .map(|entries| {
                entries
                    .filter_map(|e| std::fs::read_to_string(e.ok()?.path()).ok())
                    .filter(|text| text.contains("/node/get_state"))
                    .count()
            })
            .unwrap_or(0)
    };
    let cases = [
        // (managed, lifecycle_services, offered)
        (0, CROM_LIFECYCLE_SERVICES_BY_RULE, false),
        (1, CROM_LIFECYCLE_SERVICES_BY_RULE, true),
        (1, CROM_LIFECYCLE_SERVICES_NOT_OFFERED, false),
        (0, CROM_LIFECYCLE_SERVICES_OFFERED, true),
        // D-163: managed, starting active, offered by its start alone: not offered.
        (1, CROM_LIFECYCLE_SERVICES_BY_START, false),
    ];
    for (managed, choice, offered) in cases {
        let t = Test::new();
        let asked = crom_schedule_t { managed, lifecycle_services: choice, ..schedule(2, 1) };
        let cycle = create(t.component, asked);
        assert_eq!(services(&t) > 0, offered, "managed {managed}, lifecycle_services {choice}");
        unsafe { crom_cycle_destroy(cycle) };
    }
    let t = Test::new();
    for wrong in [4, -1] {
        let asked = crom_schedule_t { lifecycle_services: wrong, ..schedule(2, 1) };
        let mut none = null_mut();
        assert_eq!(unsafe { crom_cycle_create(t.component, &asked, &mut none) }, CROM_ERR_ARGUMENT);
        assert!(last_error().contains("is not a choice of lifecycle services"), "{}", last_error());
        assert!(none.is_null());
        assert_eq!(unsafe { crom_schedule_check(&asked) }, CROM_ERR_ARGUMENT);
    }
}

// What the component's own code (crom_component_on_transition) was asked.
static OWN_SAID: Mutex<Vec<i32>> = Mutex::new(Vec::new());

unsafe extern "C" fn own_code(_user: *mut c_void, transition: i32) -> bool {
    OWN_SAID.lock().unwrap().push(transition);
    true
}

#[test]
fn a_transition_without_code_uses_the_code_of_the_component() {
    // The core decides: no code given, the component's own; none, simply made.
    let t = Test::new();
    OWN_SAID.lock().unwrap().clear();
    let mut made = false;
    unsafe {
        assert_eq!(
            crom_component_transition(t.component, CROM_TRANSITION_CONFIGURE, None, null_mut(), &mut made),
            CROM_OK
        );
        assert!(made);
        assert_eq!(crom_component_on_transition(t.component, Some(own_code), null_mut()), CROM_OK);
        assert_eq!(
            crom_component_transition(t.component, CROM_TRANSITION_ACTIVATE, None, null_mut(), &mut made),
            CROM_OK
        );
        assert!(made);
    }
    assert_eq!(*OWN_SAID.lock().unwrap(), [CROM_TRANSITION_ACTIVATE]);
}

#[test]
fn the_words_of_states_and_transitions_are_the_core_s() {
    let word =
        |p: *const std::ffi::c_char| (!p.is_null()).then(|| unsafe { CStr::from_ptr(p) }.to_str().unwrap().to_string());
    let states: Vec<_> = (0..=5).map(|n| word(crom_state_name(n))).collect();
    assert_eq!(
        states,
        [
            None,
            Some("unconfigured".into()),
            Some("inactive".into()),
            Some("active".into()),
            Some("finalized".into()),
            None
        ]
    );
    let transitions: Vec<_> =
        [1, 2, 3, 4, 5, 60, 0, 6, 61, -1].into_iter().map(|n| word(crom_transition_name(n))).collect();
    assert_eq!(
        transitions,
        [
            Some("configure"),
            Some("cleanup"),
            Some("activate"),
            Some("deactivate"),
            Some("shutdown"),
            Some("error"),
            None,
            None,
            None,
            None
        ]
        .map(|w| w.map(str::to_string))
    );
    // The same text every time.
    assert_eq!(crom_state_name(2), crom_state_name(2));
}

// D-179: the priority given is the one used, the offset places the cycles in their period;
// both checked at the boundary.
#[test]
fn a_schedule_takes_a_priority_and_an_offset_checked() {
    let check = |s: crom_schedule_t| unsafe { crom_schedule_check(&s) };
    let mut s = schedule(10, 0);
    s.realtime = CROM_REALTIME_IF_PERMITTED;
    s.priority = 42;
    s.offset_ns = 4 * MS;
    assert_eq!(check(s), CROM_OK, "{}", last_error());
    for (priority, offset, says) in [
        (0, 10 * MS, "not within its period"),
        (0, -1, "offset_ns cannot be negative"),
        (91, 0, "not a real-time priority"),
        (-3, 0, "not a real-time priority"),
    ] {
        let mut wrong = s;
        wrong.priority = priority;
        wrong.offset_ns = offset;
        assert_eq!(check(wrong), CROM_ERR_ARGUMENT, "{priority} {offset}");
        assert!(last_error().contains(says), "{}", last_error());
    }
    let mut off = schedule(10, 0);
    off.priority = 40;
    assert_eq!(check(off), CROM_ERR_ARGUMENT);
    assert!(last_error().contains("without real time"), "{}", last_error());
}
