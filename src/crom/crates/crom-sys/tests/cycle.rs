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
use std::ffi::{CStr, CString};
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

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn schedule(period_ms: i64, max_cycles: u64) -> crom_schedule_t {
    crom_schedule_t {
        period_ns: period_ms * MS,
        deadline_ns: 0,
        max_cycles,
        handle_signals: false,
        pin_cpu: false,
        realtime: CROM_REALTIME_OFF,
        cpu: 0,
        start_state: 0,
        managed: false,
    }
}

fn create(component: *mut crom_component_t, schedule: crom_schedule_t) -> *mut crom_cycle_t {
    let mut cycle = null_mut();
    assert_eq!(unsafe { crom_cycle_create(component, &schedule, &mut cycle) }, CROM_OK, "{}", last_error());
    assert!(!cycle.is_null());
    cycle
}

fn begin(cycle: *mut crom_cycle_t, inputs: &[*mut crom_in_t]) -> crom_tick_t {
    let mut tick = crom_tick_t { kind: -1, stop: -1, cycle: 99, now_ns: -1, late_ns: -1 };
    let status = unsafe { crom_cycle_begin(cycle, inputs.as_ptr(), inputs.len(), &mut tick) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    tick
}

fn end(cycle: *mut crom_cycle_t, inputs: &[*mut crom_in_t]) {
    assert_eq!(unsafe { crom_cycle_end(cycle, inputs.as_ptr(), inputs.len()) }, CROM_OK, "{}", last_error());
}

fn report(cycle: *mut crom_cycle_t) -> crom_run_report_t {
    let mut r = crom_run_report_t {
        stop: -1,
        steps: 0,
        held: 0,
        deadline_misses: 0,
        skipped: 0,
        max_step_ns: 0,
        max_late_ns: 0,
        realtime_priority: -1,
    };
    assert_eq!(unsafe { crom_cycle_report(cycle, &mut r) }, CROM_OK, "{}", last_error());
    r
}

fn set(out: *mut crom_out_t, text: &str) {
    assert_eq!(unsafe { crom_out_set(out, text.as_ptr(), text.len(), null_mut()) }, CROM_OK, "{}", last_error());
}

type Read = unsafe extern "C" fn(*mut crom_in_t, *mut *const u8, *mut usize, *mut crom_sample_info_t, *mut bool) -> i32;

fn read(f: Read, input: *mut crom_in_t) -> Option<String> {
    let (mut data, mut len, mut info, mut available) = (null(), 0usize, crom_sample_info_t::default(), false);
    assert_eq!(unsafe { f(input, &mut data, &mut len, &mut info, &mut available) }, CROM_OK, "{}", last_error());
    available.then(|| String::from_utf8(unsafe { std::slice::from_raw_parts(data, len) }.to_vec()).unwrap())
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
        assert!(tick.now_ns > last_time && tick.late_ns >= 0 && tick.late_ns < 4 * MS, "{tick:?}");
        last_time = tick.now_ns;
        numbers.push(tick.cycle);
        end(cycle, &[]);
    }
    let elapsed = start.elapsed();
    assert_eq!(numbers, (1..=20).collect::<Vec<u64>>());
    assert!(elapsed >= Duration::from_millis(95) && elapsed < Duration::from_millis(160), "{elapsed:?}");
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
            period_ns: 20 * MS,
            deadline_ns: 5 * MS,
            max_cycles: 0,
            handle_signals: false,
            pin_cpu: false,
            realtime: CROM_REALTIME_OFF,
            cpu: 0,
            start_state: 0,
            managed: false,
        },
    );
    for number in 1..=3u64 {
        let tick = begin(cycle, &[]);
        assert_eq!((tick.kind, tick.cycle), (CROM_TICK_STEP, number));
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
    let r = report(cycle);
    // Cycle 2 ran 50 ms: its own deadline, the tick at 40 ms skipped, and cycle 3 late.
    assert_eq!((r.stop, r.steps, r.held, r.skipped), (CROM_STOP_STEP, 3, 0, 1), "{r:?}");
    assert_eq!(r.deadline_misses, 2, "{r:?}");
    assert!(r.max_step_ns >= 50 * MS && r.max_late_ns >= 5 * MS && r.max_late_ns < 20 * MS, "{r:?}");
    unsafe { crom_cycle_destroy(cycle) };
}

#[test]
fn a_request_to_shut_down_ends_the_cycles() {
    let t = Test::new();
    let slow = crom_schedule_t {
        period_ns: 5_000 * MS,
        deadline_ns: 0,
        max_cycles: 0,
        handle_signals: true,
        pin_cpu: false,
        realtime: CROM_REALTIME_OFF,
        cpu: 0,
        start_state: 0,
        managed: false,
    };
    let cycle = create(t.component, slow);
    assert!(!crom_shutdown_requested());
    assert_eq!(begin(cycle, &[]).kind, CROM_TICK_STEP);
    end(cycle, &[]);
    let asker = std::thread::spawn(|| {
        std::thread::sleep(Duration::from_millis(100));
        crom_shutdown_request();
    });
    let start = Instant::now();
    let tick = begin(cycle, &[]);
    asker.join().unwrap();
    assert_eq!((tick.kind, tick.stop), (CROM_TICK_STOP, CROM_STOP_SHUTDOWN));
    assert!(start.elapsed() < Duration::from_secs(2), "the request waited for the next cycle");
    assert!(crom_shutdown_requested());
    assert_eq!(report(cycle).stop, CROM_STOP_SHUTDOWN);
    // New cycles do not start while the request stands, and do once it is cleared.
    let second = create(t.component, schedule(1, 0));
    assert_eq!(begin(second, &[]).kind, CROM_TICK_STOP);
    crom_shutdown_clear();
    let third = create(t.component, schedule(1, 0));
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
    let untouched = crom_tick_t { kind: 7, stop: 7, cycle: 7, now_ns: 7, late_ns: 7 };
    let mut tick = untouched;

    // Schedules that make no sense.
    for (what, bad) in [
        ("zero period", crom_schedule_t { period_ns: 0, ..good }),
        ("negative period", crom_schedule_t { period_ns: -5, ..good }),
        ("more than a day", crom_schedule_t { period_ns: 86_401 * 1000 * MS, ..good }),
        ("negative deadline", crom_schedule_t { deadline_ns: -1, ..good }),
    ] {
        assert_eq!(unsafe { crom_cycle_create(t.component, &bad, &mut cycle) }, CROM_ERR_ARGUMENT, "{what}");
        assert!(cycle.is_null() && !last_error().is_empty(), "{what}");
    }
    // A flag that is neither true nor false, as C code may leave it.
    let mut raw = [0u8; std::mem::size_of::<crom_schedule_t>()];
    raw[..8].copy_from_slice(&MS.to_ne_bytes());
    // period (8 bytes), deadline (8) and max_cycles (8) come first.
    raw[24] = 7;
    assert_eq!(unsafe { crom_cycle_create(t.component, raw.as_ptr().cast(), &mut cycle) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("handle_signals"), "{}", last_error());
    raw[24] = 0;
    raw[25] = 3;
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
        let impossible =
            crom_schedule_t { realtime: CROM_REALTIME_REQUIRED, pin_cpu: true, cpu: 1023, ..schedule(5, 0) };
        let cycle = create(component, impossible);
        let mut tick = crom_tick_t { kind: 7, stop: 7, cycle: 7, now_ns: 7, late_ns: 7 };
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
    let (first, second) = (create(t.component, schedule(2, 0)), create(t.component, schedule(2, 0)));
    let mut seen = Vec::new();
    loop {
        let tick = begin(whole, &[]);
        if tick.kind == CROM_TICK_STOP {
            break;
        }
        let mut stage = crom_tick_t { kind: -1, stop: -1, cycle: 0, now_ns: 0, late_ns: 0 };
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
    let mut tick = crom_tick_t { kind: 7, stop: 7, cycle: 7, now_ns: 7, late_ns: 7 };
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
