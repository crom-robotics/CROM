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

//! Activities, loops, shared states and mailboxes through the C interface (D-87): the
//! core runs them and calls the code back.

use crom_c::*;
use std::ffi::{c_char, c_void, CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::Mutex;

const TYPE: &str = "std_msgs/msg/String";

struct TestDir(PathBuf);

impl TestDir {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-activities-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDir(dir)
    }

    fn component(&self, name: &str) -> *mut crom_component_t {
        let (name, dir) = (c(name), c(self.0.to_str().unwrap()));
        let mut component = null_mut();
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 5, dir.as_ptr(), &mut component) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        component
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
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

fn every_ms(ms: i64) -> crom_schedule_t {
    let mut schedule = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_schedule_every(ms * 1_000_000, &mut schedule) }, CROM_OK);
    schedule.handle_signals = 0;
    schedule
}

// What the steps of a test see and do, shared with their code.
#[derive(Default)]
struct Book {
    steps: AtomicU64,
    stop_after: AtomicU64,
    fail_after: AtomicU64,
    transitions: Mutex<Vec<i32>>,
    refuse: AtomicI32,
    order: Mutex<Vec<String>>,
    out: AtomicU64,
    written: Mutex<Vec<i32>>,
}

unsafe extern "C" fn count_step(user: *mut c_void, step: *mut crom_step_t, tick: *const crom_tick_t) -> crom_status_t {
    let book = unsafe { &*(user as *const Book) };
    let n = book.steps.fetch_add(1, Ordering::SeqCst) + 1;
    let tick = unsafe { &*tick };
    assert_eq!(tick.kind, CROM_TICK_STEP);
    assert!(tick.now_ns > 0 && tick.cycle >= 1);
    let name = c("work");
    assert_eq!(unsafe { crom_step_trace(step, name.as_ptr(), 1, 2) }, CROM_OK);
    if book.fail_after.load(Ordering::SeqCst) == n {
        return CROM_ERR_INTERNAL;
    }
    // Writes the output it was given, if any: an output of another activity is refused.
    let out = book.out.load(Ordering::SeqCst) as *mut crom_out_t;
    if !out.is_null() {
        let text = b"\x00\x01\x00\x00\x02\x00\x00\x00x\x00";
        let status = unsafe { crom_out_set(out, text.as_ptr(), text.len(), null_mut()) };
        book.written.lock().unwrap().push(status);
    }
    if book.stop_after.load(Ordering::SeqCst) == n {
        assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    }
    CROM_OK
}

unsafe extern "C" fn named_step(user: *mut c_void, _step: *mut crom_step_t, tick: *const crom_tick_t) -> crom_status_t {
    let (book, name) = unsafe { &*(user as *const (Book, &str)) };
    book.order.lock().unwrap().push(format!("{name}{}", unsafe { (*tick).cycle }));
    CROM_OK
}

unsafe extern "C" fn record_transition(user: *mut c_void, transition: i32) -> bool {
    let book = unsafe { &*(user as *const Book) };
    // Decided before it is noted: whoever sees it noted knows the answer was given.
    let accepted = book.refuse.load(Ordering::SeqCst) != transition;
    book.transitions.lock().unwrap().push(transition);
    accepted
}

fn stage(book: &Book, ports: &[crom_port_t]) -> crom_stage_t {
    crom_stage_t {
        size: std::mem::size_of::<crom_stage_t>(),
        component: null_mut(),
        cycle: null(),
        period_ns: 0,
        deadline_ns: 0,
        start_state: 0,
        ports: if ports.is_empty() { null() } else { ports.as_ptr() },
        port_count: ports.len(),
        step: Some(count_step),
        transition: None,
        user: book as *const Book as *mut c_void,
        raises: null(),
        raises_count: 0,
        on: null(),
        on_count: 0,
        at_most_every_ns: 0,
        rate: None,
        at_most_rate: None,
        on_new_data: false,
    }
}

fn activity(component: *mut crom_component_t, name: &str, ms: i64, stage: &crom_stage_t) -> *mut crom_activity_t {
    let (name, schedule) = (c(name), every_ms(ms));
    let mut made = null_mut();
    let status = unsafe { crom_activity_create(component, name.as_ptr(), &schedule, stage, &mut made) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    made
}

#[test]
fn activities_run_from_c_with_the_life_cycle_driven_here() {
    let t = TestDir::new();
    let component = t.component("robot");
    let (fast, slow) = (Book::default(), Book::default());
    slow.stop_after.store(5, Ordering::SeqCst);
    let a = activity(component, "fast", 1, &stage(&fast, &[]));
    let b = activity(component, "slow", 10, &stage(&slow, &[]));
    let driver = Book::default();
    let mut reports = [crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() }; 2];
    let status = unsafe {
        crom_run(
            component,
            0,
            Some(record_transition),
            &driver as *const Book as *mut c_void,
            [a, b].as_ptr(),
            2,
            null(),
            0,
            reports.as_mut_ptr(),
            2,
        )
    };
    assert_eq!(status, CROM_OK, "{}", last_error());
    // Configure and activate, from the driving thread, before any step.
    assert_eq!(*driver.transitions.lock().unwrap(), [1, 3]);
    assert_eq!((reports[0].stop, reports[1].stop), (CROM_STOP_TOGETHER, CROM_STOP_STEP));
    assert_eq!((reports[1].steps, slow.steps.load(Ordering::SeqCst)), (5, 5));
    assert!(reports[0].steps > 20 && reports[0].steps == fast.steps.load(Ordering::SeqCst));
    // Used up: a second run of the same activities is refused, and nothing is broken.
    let again = unsafe { crom_run(component, 0, None, null_mut(), [a].as_ptr(), 1, null(), 0, null_mut(), 0) };
    assert_eq!(again, CROM_ERR_ARGUMENT);
    unsafe {
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_component_destroy(component);
    }
}

#[test]
fn a_step_that_fails_ends_the_run_with_an_error_and_a_refused_start_too() {
    let t = TestDir::new();
    let component = t.component("robot");
    let book = Book::default();
    book.fail_after.store(3, Ordering::SeqCst);
    let a = activity(component, "work", 1, &stage(&book, &[]));
    let status = unsafe { crom_run(component, 0, None, null_mut(), [a].as_ptr(), 1, null(), 0, null_mut(), 0) };
    assert_ne!(status, CROM_OK);
    assert!(last_error().contains("its step failed"), "{}", last_error());
    assert_eq!(book.steps.load(Ordering::SeqCst), 3);
    // Null lists and code that is missing: refused. (No lists at all is a run of what the
    // component keeps, since 1.10: see below.)
    let nulls = unsafe { crom_run(component, 0, None, null_mut(), null(), 1, null(), 0, null_mut(), 0) };
    assert_eq!(nulls, CROM_ERR_ARGUMENT);
    let mut no_step = stage(&book, &[]);
    no_step.step = None;
    let (name, schedule) = (c("lazy"), every_ms(1));
    let mut made = null_mut();
    let refused = unsafe { crom_activity_create(component, name.as_ptr(), &schedule, &no_step, &mut made) };
    assert_eq!(refused, CROM_ERR_ARGUMENT);
    let bad_port = [crom_port_t { kind: 99, handle: 1 as *mut c_void }];
    let refused =
        unsafe { crom_activity_create(component, name.as_ptr(), &schedule, &stage(&book, &bad_port), &mut made) };
    assert_eq!(refused, CROM_ERR_ARGUMENT);
    unsafe {
        crom_activity_destroy(a);
        crom_component_destroy(component);
    }
}

#[test]
fn an_output_given_to_an_activity_is_written_only_from_its_step() {
    let t = TestDir::new();
    let component = t.component("robot");
    let (topic, ty) = (c("/owned"), c(TYPE));
    let mut out = null_mut();
    assert_eq!(unsafe { crom_connect_out(component, topic.as_ptr(), ty.as_ptr(), null(), &mut out) }, CROM_OK);
    let (owner, other) = (Book::default(), Book::default());
    owner.out.store(out as u64, Ordering::SeqCst);
    other.out.store(out as u64, Ordering::SeqCst);
    other.stop_after.store(4, Ordering::SeqCst);
    let ports = [crom_port_t { kind: CROM_PORT_OUT, handle: out.cast() }];
    let a = activity(component, "owner", 1, &stage(&owner, &ports));
    let b = activity(component, "other", 2, &stage(&other, &[]));
    let status = unsafe { crom_run(component, 0, None, null_mut(), [a, b].as_ptr(), 2, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert!(owner.written.lock().unwrap().iter().all(|s| *s == CROM_OK));
    let refused = other.written.lock().unwrap();
    assert_eq!(refused.len(), 4);
    assert!(refused.iter().all(|s| *s == CROM_ERR_ACTIVITY), "{refused:?}");
    unsafe {
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

fn add_named(chained: *mut crom_chain_t, component: *mut crom_component_t, book: &(Book, &str), cycle: Option<&CStr>) {
    let mut s = stage(&book.0, &[]);
    s.component = component;
    s.step = Some(named_step);
    s.user = book as *const (Book, &str) as *mut c_void;
    s.cycle = cycle.map_or(null(), CStr::as_ptr);
    assert_eq!(unsafe { crom_chain_add(chained, &s) }, CROM_OK, "{}", last_error());
}

#[test]
fn a_stage_on_requests_without_a_server_is_refused_when_its_chain_runs() {
    let t = TestDir::new();
    let component = t.component("asked");
    let book = (Book::default(), "a");
    let (name, mut once) = (c("asked"), every_ms(2));
    once.max_cycles = 1;
    let mut chained = null_mut();
    assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &once, &mut chained) }, CROM_OK);
    let mut s = stage(&book.0, &[]);
    s.component = component;
    s.step = Some(named_step);
    s.user = &book as *const (Book, &str) as *mut c_void;
    assert_eq!(unsafe { crom_chain_add_on_request(chained, &s) }, CROM_OK, "{}", last_error());
    assert_ne!(unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) }, CROM_OK);
    assert!(last_error().contains("no server"), "{}", last_error());
    assert!(book.0.order.lock().unwrap().is_empty(), "it never ran");
    unsafe {
        crom_chain_destroy(chained);
        crom_component_destroy(component);
    }
}

#[test]
fn loops_run_components_in_order_alone_or_in_a_run() {
    let t = TestDir::new();
    let (first, second) = (t.component("first"), t.component("second"));
    let books = [(Book::default(), "a"), (Book::default(), "b")];
    let name = c("pair");
    // Alone, in this thread, for ten cycles: each component with its main cycles.
    let mut limited = every_ms(2);
    limited.max_cycles = 10;
    let mut alone = null_mut();
    assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &limited, &mut alone) }, CROM_OK);
    add_named(alone, first, &books[0], None);
    add_named(alone, second, &books[1], None);
    // A stage faster than its loop, or without a component: refused.
    let mut fast = stage(&books[0].0, &[]);
    fast.component = first;
    fast.period_ns = 1_000_000;
    fast.cycle = b"other\0".as_ptr().cast();
    assert_eq!(unsafe { crom_chain_add(alone, &fast) }, CROM_ERR_ARGUMENT);
    let mut orphan = stage(&books[0].0, &[]);
    orphan.component = null_mut();
    assert_eq!(unsafe { crom_chain_add(alone, &orphan) }, CROM_ERR_ARGUMENT);
    let mut whole = crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() };
    let mut stages = [crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() }; 2];
    assert_eq!(unsafe { crom_chain_run(alone, &mut whole, stages.as_mut_ptr(), 2) }, CROM_OK, "{}", last_error());
    assert_eq!((whole.stop, whole.steps, stages[0].steps, stages[1].steps), (CROM_STOP_MAX_CYCLES, 10, 10, 10));
    // In each cycle, a and then b.
    let (a, b) = (books[0].0.order.lock().unwrap().clone(), books[1].0.order.lock().unwrap().clone());
    assert_eq!((a.len(), b.len()), (10, 10));
    // Used up: it runs once.
    assert_eq!(unsafe { crom_chain_run(alone, null_mut(), null_mut(), 0) }, CROM_ERR_ARGUMENT);
    unsafe { crom_chain_destroy(alone) };

    // In a run driven by a leader, which a follower follows, next to an activity that ends
    // it (new components: these two are active already).
    unsafe {
        crom_component_destroy(second);
        crom_component_destroy(first);
    }
    let (first, second) = (t.component("leader"), t.component("follower"));
    assert_eq!(unsafe { crom_component_follow(second, first) }, CROM_OK, "{}", last_error());
    let mut chained = null_mut();
    assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &every_ms(2), &mut chained) }, CROM_OK);
    let cycle = c("pair");
    add_named(chained, first, &books[0], Some(&cycle));
    add_named(chained, second, &books[1], Some(&cycle));
    let stopper = Book::default();
    stopper.stop_after.store(10, Ordering::SeqCst);
    let act = activity(first, "stopper", 3, &stage(&stopper, &[]));
    let mut reports = [crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() }; 4];
    let status = unsafe {
        crom_run(first, 0, None, null_mut(), [act].as_ptr(), 1, [chained].as_ptr(), 1, reports.as_mut_ptr(), 4)
    };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!((reports[0].stop, reports[1].stop), (CROM_STOP_STEP, CROM_STOP_TOGETHER));
    assert!(reports[1].steps > 5, "{:?}", reports[1]);
    // Then each stage of the loop.
    assert_eq!(reports[3].steps as usize, books[1].0.order.lock().unwrap().len() - 10);
    assert!(books[1].0.order.lock().unwrap().len() > 15, "second ran in the loop");
    unsafe {
        crom_activity_destroy(act);
        crom_chain_destroy(chained);
        crom_component_destroy(second);
        crom_component_destroy(first);
    }
}

// A stage that raises a trigger in the cycles it is told, and one that counts its own.
struct Raiser {
    trigger: *mut crom_trigger_t,
    in_cycles: Vec<u64>,
    now: AtomicU64,
    statuses: Mutex<Vec<i32>>,
}

unsafe extern "C" fn raise_step(user: *mut c_void, _step: *mut crom_step_t, tick: *const crom_tick_t) -> crom_status_t {
    let raiser = unsafe { &*(user as *const Raiser) };
    let cycle = unsafe { (*tick).cycle };
    raiser.now.store(cycle, Ordering::SeqCst);
    if raiser.in_cycles.contains(&cycle) {
        raiser.statuses.lock().unwrap().push(unsafe { crom_trigger_raise(raiser.trigger) });
    }
    CROM_OK
}

unsafe extern "C" fn listen_step(
    user: *mut c_void,
    _step: *mut crom_step_t,
    _tick: *const crom_tick_t,
) -> crom_status_t {
    let (raiser, ran) = unsafe { &*(user as *const (&Raiser, Mutex<Vec<u64>>)) };
    ran.lock().unwrap().push(raiser.now.load(Ordering::SeqCst));
    CROM_OK
}

// A loop of `cycles` cycles every 10 ms: a stage that raises a trigger in `raise_in` (if it
// `declares` it) and one that runs every hour and on the trigger, at most every
// `at_most_every_ns`. The cycles the second ran in, and what raising said.
fn triggered_from_c(raise_in: &[u64], cycles: u64, at_most_every_ns: i64, declares: bool) -> (Vec<u64>, Vec<i32>) {
    let t = TestDir::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let mut schedule = every_ms(10);
    schedule.max_cycles = cycles;
    let (name, news) = (c("triggered"), c("news"));
    let mut chained = null_mut();
    assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &schedule, &mut chained) }, CROM_OK);
    let mut trigger = null_mut();
    assert_eq!(unsafe { crom_chain_trigger(chained, news.as_ptr(), &mut trigger) }, CROM_OK, "{}", last_error());
    let raiser =
        Raiser { trigger, in_cycles: raise_in.to_vec(), now: AtomicU64::new(0), statuses: Mutex::new(Vec::new()) };
    let listener: (&Raiser, Mutex<Vec<u64>>) = (&raiser, Mutex::new(Vec::new()));
    let book = Book::default();
    let triggers = [trigger];
    // Something else raises it too, so that the loop is one that can run when the first
    // stage does not declare it.
    let mut first = stage(&book, &[]);
    first.component = a;
    first.step = Some(raise_step);
    first.user = &raiser as *const Raiser as *mut c_void;
    if declares {
        first.raises = triggers.as_ptr();
        first.raises_count = 1;
    }
    assert_eq!(unsafe { crom_chain_add(chained, &first) }, CROM_OK, "{}", last_error());
    if !declares {
        let mut other = stage(&book, &[]);
        other.component = a;
        other.cycle = b"other\0".as_ptr().cast();
        other.raises = triggers.as_ptr();
        other.raises_count = 1;
        assert_eq!(unsafe { crom_chain_add(chained, &other) }, CROM_OK, "{}", last_error());
    }
    let mut second = stage(&book, &[]);
    second.component = b;
    second.step = Some(listen_step);
    second.user = &listener as *const (&Raiser, Mutex<Vec<u64>>) as *mut c_void;
    second.period_ns = 3_600_000_000_000;
    second.on = triggers.as_ptr();
    second.on_count = 1;
    second.at_most_every_ns = at_most_every_ns;
    assert_eq!(unsafe { crom_chain_add(chained, &second) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) }, CROM_OK, "{}", last_error());
    // Outside a step: refused, and so is a null one.
    assert_eq!(unsafe { crom_trigger_raise(trigger) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_trigger_raise(null()) }, CROM_ERR_ARGUMENT);
    unsafe {
        crom_chain_destroy(chained);
        crom_trigger_destroy(trigger);
        crom_trigger_destroy(null_mut());
        crom_component_destroy(b);
        crom_component_destroy(a);
    }
    let ran = listener.1.lock().unwrap().clone();
    let statuses = raiser.statuses.lock().unwrap().clone();
    (ran, statuses)
}

#[test]
fn a_step_of_a_chain_runs_when_a_step_before_it_raises_its_trigger_from_c() {
    // By the clock alone, its first cycle; then in each cycle the trigger is raised in.
    assert_eq!(triggered_from_c(&[], 10, 0, true).0, [1]);
    let (ran, raised) = triggered_from_c(&[4, 5, 9], 12, 0, true);
    assert_eq!(ran, [1, 4, 5, 9]);
    assert_eq!(raised, [CROM_OK; 3]);
    // At most every 4 cycles (40 ms): what comes sooner waits, and is served.
    let all: Vec<u64> = (2..=12).collect();
    assert_eq!(triggered_from_c(&all, 14, 40_000_000, true).0, [1, 5, 9, 13]);
    // A stage that did not declare it: refused each time, and nothing is raised.
    let (ran, raised) = triggered_from_c(&[3, 4], 8, 0, false);
    assert_eq!(ran, [1]);
    assert_eq!(raised, [CROM_ERR_ARGUMENT; 2]);
}

#[test]
fn triggers_from_c_refuse_what_is_not_valid() {
    let t = TestDir::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let book = Book::default();
    let (name, news) = (c("refusing"), c("news"));
    let mut schedule = every_ms(2);
    schedule.max_cycles = 3;
    let make = || {
        let mut chained = null_mut();
        assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &schedule, &mut chained) }, CROM_OK);
        chained
    };
    // Null arguments.
    let chained = make();
    let mut trigger = null_mut();
    assert_eq!(unsafe { crom_chain_trigger(null_mut(), news.as_ptr(), &mut trigger) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_chain_trigger(chained, null(), &mut trigger) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_chain_trigger(chained, news.as_ptr(), null_mut()) }, CROM_ERR_ARGUMENT);
    assert!(trigger.is_null(), "nothing made on failure");
    assert_eq!(unsafe { crom_chain_trigger(chained, news.as_ptr(), &mut trigger) }, CROM_OK);
    // A list of triggers that says more than it has, or with a null in it.
    let mut bad = stage(&book, &[]);
    bad.component = a;
    bad.raises_count = 1;
    assert_eq!(unsafe { crom_chain_add(chained, &bad) }, CROM_ERR_ARGUMENT);
    let with_null: [*mut crom_trigger_t; 1] = [null_mut()];
    bad.raises = with_null.as_ptr();
    assert_eq!(unsafe { crom_chain_add(chained, &bad) }, CROM_ERR_ARGUMENT);
    // A negative least time.
    let triggers = [trigger];
    let mut negative = stage(&book, &[]);
    negative.component = a;
    negative.on = triggers.as_ptr();
    negative.on_count = 1;
    negative.at_most_every_ns = -1;
    assert_eq!(unsafe { crom_chain_add(chained, &negative) }, CROM_ERR_ARGUMENT);
    // A trigger nobody raises: the loop does not run.
    let mut only = stage(&book, &[]);
    only.component = a;
    assert_eq!(unsafe { crom_chain_add(chained, &only) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("a trigger no stage raises"), "{}", last_error());
    unsafe {
        crom_chain_destroy(chained);
        crom_trigger_destroy(trigger);
    }
    // A stage as a program built for 1.1 gives it: it stops before the triggers, and has none.
    let chained = make();
    let mut old = stage(&book, &[]);
    old.component = b;
    old.size = std::ptr::addr_of!(old.raises) as usize - std::ptr::addr_of!(old) as usize;
    // What follows is not read: whatever it holds.
    old.raises_count = usize::MAX;
    old.on_count = usize::MAX;
    old.at_most_every_ns = -7;
    old.rate = Some(no_rate);
    assert_eq!(unsafe { crom_chain_add(chained, &old) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) }, CROM_OK, "{}", last_error());
    assert_eq!(book.steps.load(Ordering::SeqCst), 3);
    unsafe {
        crom_chain_destroy(chained);
        crom_component_destroy(b);
        crom_component_destroy(a);
    }
}

#[test]
fn shared_states_and_mailboxes_in_bytes() {
    let name = c("state");
    let mut shared = null_mut();
    assert_eq!(unsafe { crom_shared_create(name.as_ptr(), 8, &mut shared) }, CROM_OK);
    let (mut writer, mut reader, mut second) = (null_mut(), null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_shared_writer(shared, &mut writer), CROM_OK);
        assert_eq!(crom_shared_writer(shared, &mut second), CROM_ERR_ARGUMENT, "one writer");
        assert_eq!(crom_shared_reader(shared, &mut reader), CROM_OK);
        let (mut data, mut len, mut seq, mut available) = (null(), 0usize, 0u64, true);
        assert_eq!(crom_shared_get(reader, &mut data, &mut len, &mut seq, &mut available), CROM_OK);
        assert!(!available);
        let mut number = 0;
        assert_eq!(crom_shared_publish(writer, b"hello".as_ptr(), 5, &mut number), CROM_OK);
        assert_eq!(number, 1);
        assert_eq!(crom_shared_publish(writer, b"too long!".as_ptr(), 9, null_mut()), CROM_ERR_TOO_LARGE);
        assert_eq!(crom_shared_get(reader, &mut data, &mut len, &mut seq, &mut available), CROM_OK);
        assert!(available && seq == 1);
        assert_eq!(std::slice::from_raw_parts(data, len), b"hello");
        assert_eq!(crom_shared_get(null_mut(), &mut data, &mut len, &mut seq, &mut available), CROM_ERR_ARGUMENT);
        crom_shared_reader_destroy(reader);
        crom_shared_writer_destroy(writer);
        crom_shared_destroy(shared);
    }
    let mut mailbox = null_mut();
    assert_eq!(unsafe { crom_mailbox_create(name.as_ptr(), 2, 4, &mut mailbox) }, CROM_OK);
    let (mut sender, mut receiver, mut again) = (null_mut(), null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_mailbox_sender(mailbox, &mut sender), CROM_OK);
        assert_eq!(crom_mailbox_receiver(mailbox, &mut receiver), CROM_OK);
        assert_eq!(crom_mailbox_receiver(mailbox, &mut again), CROM_ERR_ARGUMENT, "one receiver");
        let mut sent = false;
        for (word, fits) in [(&b"one"[..], true), (b"two", true), (b"six", false)] {
            assert_eq!(crom_mailbox_send(sender, word.as_ptr(), word.len(), &mut sent), CROM_OK);
            assert_eq!(sent, fits);
        }
        assert_eq!(crom_mailbox_send(sender, b"seven".as_ptr(), 5, &mut sent), CROM_ERR_TOO_LARGE);
        let (mut data, mut len, mut available) = (null(), 0usize, false);
        for expected in [&b"one"[..], b"two"] {
            assert_eq!(crom_mailbox_take(receiver, &mut data, &mut len, &mut available), CROM_OK);
            assert!(available);
            assert_eq!(std::slice::from_raw_parts(data, len), expected);
        }
        assert_eq!(crom_mailbox_take(receiver, &mut data, &mut len, &mut available), CROM_OK);
        assert!(!available);
        crom_mailbox_sender_destroy(sender);
        crom_mailbox_receiver_destroy(receiver);
        crom_mailbox_destroy(mailbox);
    }
}

#[test]
fn shared_states_and_mailboxes_whose_values_the_program_keeps() {
    // The program keeps a value per buffer: these say which (D-145).
    let name = c("kept");
    let mut shared = null_mut();
    assert_eq!(unsafe { crom_shared_create(name.as_ptr(), 0, &mut shared) }, CROM_OK);
    let (mut writer, mut reader) = (null_mut(), null_mut());
    let mut values = [0u64; 18];
    unsafe {
        assert_eq!(crom_shared_writer(shared, &mut writer), CROM_OK);
        assert_eq!(crom_shared_reader(shared, &mut reader), CROM_OK);
        let (mut idx, mut seq, mut available) = (99u32, 0u64, true);
        assert_eq!(crom_shared_pin(reader, &mut idx, &mut seq, &mut available), CROM_OK);
        assert!(!available && idx == 99, "nothing before the first");
        assert_eq!(crom_shared_commit(writer, null_mut()), CROM_ERR_ARGUMENT, "nothing begun");
        let mut kept = None;
        for number in 1..=40u64 {
            let mut free = 0u32;
            assert_eq!(crom_shared_begin(writer, &mut free), CROM_OK);
            assert!(free < 3, "one reader: three buffers");
            assert_ne!(Some(free), kept, "the buffer the reader keeps");
            values[free as usize] = number * 10;
            assert_eq!(crom_shared_commit(writer, &mut seq), CROM_OK);
            assert_eq!(seq, number);
            // The reader looks at one value in four, and keeps it meanwhile.
            if number % 4 == 1 {
                assert_eq!(crom_shared_pin(reader, &mut idx, &mut seq, &mut available), CROM_OK);
                assert!(available && seq == number);
                kept = Some(idx);
            }
            assert_eq!(values[kept.unwrap() as usize], (number - (number - 1) % 4) * 10);
        }
        assert_eq!(crom_shared_begin(null_mut(), &mut idx), CROM_ERR_ARGUMENT);
        assert_eq!(crom_shared_pin(reader, null_mut(), &mut seq, &mut available), CROM_ERR_ARGUMENT);
        crom_shared_reader_destroy(reader);
        crom_shared_writer_destroy(writer);
        crom_shared_destroy(shared);
    }
    // One of bytes has no buffers of the program.
    unsafe {
        assert_eq!(crom_shared_create(name.as_ptr(), 8, &mut shared), CROM_OK);
        assert_eq!(crom_shared_writer(shared, &mut writer), CROM_OK);
        let mut idx = 0u32;
        assert_eq!(crom_shared_begin(writer, &mut idx), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("keeps the bytes of its messages"), "{}", last_error());
        crom_shared_writer_destroy(writer);
        crom_shared_destroy(shared);
    }
    let mut mailbox = null_mut();
    assert_eq!(unsafe { crom_mailbox_create(name.as_ptr(), 2, 0, &mut mailbox) }, CROM_OK);
    let (mut sender, mut receiver) = (null_mut(), null_mut());
    let mut cells = [0u64; 2];
    unsafe {
        assert_eq!(crom_mailbox_sender(mailbox, &mut sender), CROM_OK);
        assert_eq!(crom_mailbox_receiver(mailbox, &mut receiver), CROM_OK);
        let (mut cell, mut available, mut taken) = (9u32, true, true);
        assert_eq!(crom_mailbox_peek(receiver, &mut cell, &mut available), CROM_OK);
        assert!(!available);
        assert_eq!(crom_mailbox_release(receiver, &mut taken), CROM_OK);
        assert!(!taken);
        let mut next = 1u64;
        for round in 0..5u64 {
            let (mut pos, mut claimed) = (0u64, false);
            for message in [round * 2 + 1, round * 2 + 2] {
                assert_eq!(crom_mailbox_claim(sender, &mut pos, &mut cell, &mut claimed), CROM_OK);
                assert!(claimed && cell < 2);
                cells[cell as usize] = message;
                assert_eq!(crom_mailbox_commit(sender, pos), CROM_OK);
            }
            assert_eq!(crom_mailbox_claim(sender, &mut pos, &mut cell, &mut claimed), CROM_OK);
            assert!(!claimed, "full");
            for _ in 0..2 {
                assert_eq!(crom_mailbox_peek(receiver, &mut cell, &mut available), CROM_OK);
                assert!(available);
                assert_eq!(cells[cell as usize], next, "in the order they were sent");
                next += 1;
                assert_eq!(crom_mailbox_release(receiver, null_mut()), CROM_OK);
            }
        }
        assert_eq!(crom_mailbox_commit(null_mut(), 0), CROM_ERR_ARGUMENT);
        crom_mailbox_sender_destroy(sender);
        crom_mailbox_receiver_destroy(receiver);
        crom_mailbox_destroy(mailbox);
    }
}

unsafe extern "C" fn failing_transition(user: *mut c_void, transition: i32) -> bool {
    let book = unsafe { &*(user as *const Book) };
    book.transitions.lock().unwrap().push(transition);
    // What a binding does with an exception of its language.
    assert_eq!(unsafe { crom_transition_fail(c("the map is missing").as_ptr()) }, CROM_OK);
    false
}

#[test]
fn code_for_a_transition_that_fails_goes_to_error_processing_and_ends_the_run() {
    // Refusing would leave the run waiting for ever, unconfigured: failing ends it.
    let t = TestDir::new();
    let component = t.component("robot");
    let book = Book::default();
    let a = activity(component, "work", 1, &stage(&book, &[]));
    let driver = Book::default();
    let started = std::time::Instant::now();
    let status = unsafe {
        crom_run(
            component,
            0,
            Some(failing_transition),
            &driver as *const Book as *mut c_void,
            [a].as_ptr(),
            1,
            null(),
            0,
            null_mut(),
            0,
        )
    };
    assert!(started.elapsed() < std::time::Duration::from_secs(5), "it waited");
    assert_ne!(status, CROM_OK);
    assert!(last_error().contains("its code for configure failed: the map is missing"), "{}", last_error());
    // Then its error processing, which fails too: finalized, and a new run is refused.
    assert_eq!(*driver.transitions.lock().unwrap(), [1, 60]);
    assert_eq!(book.steps.load(Ordering::SeqCst), 0);
    let again = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_ne!(again, CROM_OK);
    assert!(last_error().contains("make the component anew"), "{}", last_error());
    // Outside code for a transition it is said and forgotten; a null text is "an error".
    assert_eq!(unsafe { crom_transition_fail(null()) }, CROM_OK);
    unsafe {
        crom_activity_destroy(a);
        crom_component_destroy(component);
    }
}

// What the steps of the guarded test share: the state and what each one saw.
struct Sharing {
    guarded: AtomicU64,
    cells: AtomicU64,
    statuses: Mutex<Vec<crom_status_t>>,
    steps: AtomicU64,
    stop_after: u64,
}

unsafe extern "C" fn paint(user: *mut c_void) {
    let sharing = unsafe { &*(user as *const Sharing) };
    sharing.cells.fetch_add(1, Ordering::SeqCst);
}

unsafe extern "C" fn nested(user: *mut c_void) {
    let sharing = unsafe { &*(user as *const Sharing) };
    let guarded = sharing.guarded.load(Ordering::SeqCst) as *const crom_guarded_t;
    let status = unsafe { crom_guarded_with(guarded, Some(paint), user) };
    sharing.statuses.lock().unwrap().push(status);
}

unsafe extern "C" fn guarded_step(user: *mut c_void, step: *mut crom_step_t, _: *const crom_tick_t) -> crom_status_t {
    let sharing = unsafe { &*(user as *const Sharing) };
    let guarded = sharing.guarded.load(Ordering::SeqCst) as *const crom_guarded_t;
    let status = unsafe { crom_guarded_with(guarded, Some(paint), user) };
    sharing.statuses.lock().unwrap().push(status);
    if sharing.steps.fetch_add(1, Ordering::SeqCst) + 1 == sharing.stop_after {
        assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    }
    CROM_OK
}

fn sharing(stop_after: u64) -> Sharing {
    Sharing {
        guarded: AtomicU64::new(0),
        cells: AtomicU64::new(0),
        statuses: Mutex::new(Vec::new()),
        steps: AtomicU64::new(0),
        stop_after,
    }
}

fn sharing_stage(sharing: &Sharing) -> crom_stage_t {
    let mut s = stage(&Book::default(), &[]);
    s.step = Some(guarded_step);
    s.user = sharing as *const Sharing as *mut c_void;
    s
}

#[test]
fn a_guarded_state_is_shared_from_c_by_the_activities_declared_only() {
    let t = TestDir::new();
    let component = t.component("robot");
    let (map_side, other_side) = (sharing(20), sharing(u64::MAX));
    let map = activity(component, "map", 1, &sharing_stage(&map_side));
    let other = activity(component, "other", 1, &sharing_stage(&other_side));
    let name = c("grid");
    let mut guarded = null_mut();
    assert_eq!(unsafe { crom_guarded_create(name.as_ptr(), &mut guarded) }, CROM_OK, "{}", last_error());
    let status = unsafe { crom_guarded_share(guarded, [map].as_ptr(), 1, null(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    for side in [&map_side, &other_side] {
        side.guarded.store(guarded as u64, Ordering::SeqCst);
    }
    // Before the run, anybody; inside itself, nobody: `body` is not called.
    assert_eq!(
        unsafe { crom_guarded_with(guarded, Some(nested), &map_side as *const Sharing as *mut c_void) },
        CROM_OK
    );
    assert_eq!(*map_side.statuses.lock().unwrap(), [CROM_ERR_ACTIVITY]);
    assert!(last_error().contains("never nested"), "{}", last_error());
    assert_eq!(map_side.cells.load(Ordering::SeqCst), 0);
    map_side.statuses.lock().unwrap().clear();
    let status =
        unsafe { crom_run(component, 0, None, null_mut(), [map, other].as_ptr(), 2, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    // The declared one used it every step; the other was refused every step.
    let (mine, theirs) = (map_side.statuses.lock().unwrap().clone(), other_side.statuses.lock().unwrap().clone());
    assert_eq!(mine, vec![CROM_OK; 20]);
    assert!(!theirs.is_empty() && theirs.iter().all(|s| *s == CROM_ERR_ACTIVITY), "{theirs:?}");
    assert_eq!((map_side.cells.load(Ordering::SeqCst), other_side.cells.load(Ordering::SeqCst)), (20, 0));
    let mut stats = crom_guarded_stats_t { size: std::mem::size_of::<crom_guarded_stats_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_guarded_stats(guarded, &mut stats) }, CROM_OK);
    assert_eq!((stats.uses, stats.waits), (21, 0), "{stats:?}");
    assert!(stats.max_hold_ns > 0);
    // Activities that already ran share nothing any more; wrong arguments are refused.
    assert_eq!(unsafe { crom_guarded_share(guarded, [map].as_ptr(), 1, null(), 0) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_guarded_share(guarded, null(), 1, null(), 0) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_guarded_share(null(), null(), 0, null(), 0) }, CROM_ERR_ARGUMENT);
    // Nobody: any thread again.
    assert_eq!(unsafe { crom_guarded_share(guarded, null(), 0, null(), 0) }, CROM_OK);
    let mut late = null_mut();
    let bad = c("no good");
    assert_eq!(unsafe { crom_guarded_create(bad.as_ptr(), &mut late) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_guarded_create(name.as_ptr(), null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_guarded_with(guarded, None, null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_guarded_with(null(), Some(paint), null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_guarded_stats(guarded, null_mut()) }, CROM_ERR_ARGUMENT);
    assert!(late.is_null());
    unsafe {
        crom_guarded_destroy(guarded);
        crom_guarded_destroy(null_mut());
        crom_activity_destroy(map);
        crom_activity_destroy(other);
        crom_component_destroy(component);
    }
}

unsafe extern "C" fn declare_while_running(
    user: *mut c_void,
    step: *mut crom_step_t,
    t: *const crom_tick_t,
) -> crom_status_t {
    let sharing = unsafe { &*(user as *const Sharing) };
    let guarded = sharing.guarded.load(Ordering::SeqCst) as *const crom_guarded_t;
    if sharing.steps.load(Ordering::SeqCst) == 0 {
        // Its users run: the most it is held is said before.
        let status = unsafe { crom_guarded_set_max_hold(guarded, 1_000_000) };
        assert_eq!(status, CROM_ERR_ACTIVITY, "{}", last_error());
        assert!(last_error().contains("its most held declared while"), "{}", last_error());
    }
    unsafe { guarded_step(user, step, t) }
}

// Verifies SR-45.
#[test]
fn the_most_a_guarded_state_is_held_is_declared_from_c_and_every_longer_hold_counted() {
    let t = TestDir::new();
    let component = t.component("robot");
    let side = sharing(10);
    let mut s = sharing_stage(&side);
    s.step = Some(declare_while_running);
    let map = activity(component, "map", 1, &s);
    let name = c("grid");
    let mut guarded = null_mut();
    assert_eq!(unsafe { crom_guarded_create(name.as_ptr(), &mut guarded) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_guarded_share(guarded, [map].as_ptr(), 1, null(), 0) }, CROM_OK);
    side.guarded.store(guarded as u64, Ordering::SeqCst);
    // Zero, negative or no handle: refused, nothing declared.
    for bad in [0, -1, i64::MIN] {
        assert_eq!(unsafe { crom_guarded_set_max_hold(guarded, bad) }, CROM_ERR_ARGUMENT, "{bad}");
        assert!(last_error().contains("more than zero"), "{}", last_error());
    }
    assert_eq!(unsafe { crom_guarded_set_max_hold(null(), 1) }, CROM_ERR_ARGUMENT);
    // One nanosecond: every hold is longer.
    assert_eq!(unsafe { crom_guarded_set_max_hold(guarded, 1) }, CROM_OK, "{}", last_error());
    let status = unsafe { crom_run(component, 0, None, null_mut(), [map].as_ptr(), 1, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(*side.statuses.lock().unwrap(), vec![CROM_OK; 10]);
    let mut stats = crom_guarded_stats_t { size: std::mem::size_of::<crom_guarded_stats_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_guarded_stats(guarded, &mut stats) }, CROM_OK);
    assert_eq!((stats.uses, stats.hold_overruns), (10, 10), "{stats:?}");
    // A caller of 1.0 knows no `hold_overruns`: the library writes no further than its size.
    let mut old = crom_guarded_stats_t { size: offset!(crom_guarded_stats_t, hold_overruns), ..Default::default() };
    assert_eq!(unsafe { crom_guarded_stats(guarded, &mut old) }, CROM_OK);
    assert_eq!((old.uses, old.hold_overruns), (10, 0), "{old:?}");
    // Smaller than 1.0's: refused.
    let mut short = crom_guarded_stats_t { size: offset!(crom_guarded_stats_t, max_hold_ns), ..Default::default() };
    assert_eq!(unsafe { crom_guarded_stats(guarded, &mut short) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("smaller than the 40 of CROM 1.0"), "{}", last_error());
    // After the run, declared again: the largest the type holds.
    assert_eq!(unsafe { crom_guarded_set_max_hold(guarded, i64::MAX) }, CROM_OK, "{}", last_error());
    unsafe {
        crom_guarded_destroy(guarded);
        crom_activity_destroy(map);
        crom_component_destroy(component);
    }
}

// The most each holder holds it, from C (D-139): named as crom ps names it, of its users,
// zero for one that never holds it; a hold is watched against its own holder's most.
// Verifies SR-45.
#[test]
fn the_most_each_holder_holds_a_guarded_state_is_declared_from_c() {
    let t = TestDir::new();
    let component = t.component("robot");
    let side = sharing(10);
    let s = sharing_stage(&side);
    let map = activity(component, "map", 1, &s);
    let name = c("grid");
    let mut guarded = null_mut();
    assert_eq!(unsafe { crom_guarded_create(name.as_ptr(), &mut guarded) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_guarded_share(guarded, [map].as_ptr(), 1, null(), 0) }, CROM_OK);
    side.guarded.store(guarded as u64, Ordering::SeqCst);
    let (holder, stranger, bad) = (c("/robot:map"), c("/robot:other"), c("two words"));
    unsafe {
        assert_eq!(crom_guarded_set_max_hold_of(null(), holder.as_ptr(), 1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_guarded_set_max_hold_of(guarded, null(), 1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_guarded_set_max_hold_of(guarded, holder.as_ptr(), -1), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("cannot be negative"), "{}", last_error());
        assert_eq!(crom_guarded_set_max_hold_of(guarded, bad.as_ptr(), 1), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("names no holder"), "{}", last_error());
        assert_eq!(crom_guarded_set_max_hold_of(guarded, stranger.as_ptr(), 1), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("not one of its users"), "{}", last_error());
        // The state's most is one nanosecond; that of map, all the type holds (zero first: never).
        assert_eq!(crom_guarded_set_max_hold(guarded, 1), CROM_OK, "{}", last_error());
        assert_eq!(crom_guarded_set_max_hold_of(guarded, holder.as_ptr(), 0), CROM_OK, "{}", last_error());
        assert_eq!(crom_guarded_set_max_hold_of(guarded, holder.as_ptr(), i64::MAX), CROM_OK, "{}", last_error());
    }
    let status = unsafe { crom_run(component, 0, None, null_mut(), [map].as_ptr(), 1, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(*side.statuses.lock().unwrap(), vec![CROM_OK; 10]);
    let mut stats = crom_guarded_stats_t { size: std::mem::size_of::<crom_guarded_stats_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_guarded_stats(guarded, &mut stats) }, CROM_OK);
    assert_eq!((stats.uses, stats.hold_overruns), (10, 0), "{stats:?}");
    unsafe {
        crom_guarded_destroy(guarded);
        crom_activity_destroy(map);
        crom_component_destroy(component);
    }
}

unsafe extern "C" fn trace_unnamed(_: *mut c_void, step: *mut crom_step_t, _: *const crom_tick_t) -> crom_status_t {
    let empty = c("");
    // A span without a name is refused, and the step goes on.
    assert_eq!(unsafe { crom_step_trace(step, empty.as_ptr(), 1, 2) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    CROM_OK
}

// What activities and loops are given that is not valid is refused, saying what; outputs
// that may be null are; code that refuses a transition refuses the run.
// Verifies SR-39, SR-42.
#[test]
fn activities_and_chains_refuse_what_is_not_valid_and_take_null_outputs() {
    let t = TestDir::new();
    let component = t.component("robot");
    let book = Book::default();
    let (name, schedule) = (c("work"), every_ms(2));
    let mut made = null_mut();
    let create = |stage: *const crom_stage_t, made: &mut *mut crom_activity_t| unsafe {
        crom_activity_create(component, name.as_ptr(), &schedule, stage, made)
    };
    // A null stage (1.10, D-161): made now, its step given later; destroyed unrun.
    assert_eq!(create(null(), &mut made), CROM_OK);
    unsafe { crom_activity_destroy(made) };
    made = null_mut();
    let mut no_ports = stage(&book, &[]);
    no_ports.port_count = 1;
    assert_eq!(create(&no_ports, &mut made), CROM_ERR_ARGUMENT);
    let one = [crom_port_t { kind: 0, handle: null_mut() }];
    let mut too_many = stage(&book, &one);
    too_many.port_count = usize::MAX;
    assert_eq!(create(&too_many, &mut made), CROM_ERR_ARGUMENT);
    assert_eq!(create(&stage(&book, &one), &mut made), CROM_ERR_ARGUMENT, "a port without a handle");
    assert!(made.is_null(), "nothing made on failure");
    // A list of activities with a null in it.
    let a = activity(component, "work", 2, &stage(&book, &[]));
    let with_null = [a, null_mut()];
    let refused = unsafe { crom_run(component, 0, None, null_mut(), with_null.as_ptr(), 2, null(), 0, null_mut(), 0) };
    assert_eq!(refused, CROM_ERR_ARGUMENT);
    // Code of a stage of a loop that refuses to activate: the stage sits out, the loop runs.
    let refusing = Book::default();
    refusing.refuse.store(3, Ordering::SeqCst);
    let (picky_name, mut picky_chain) = (c("picky"), null_mut());
    let mut three = every_ms(2);
    three.max_cycles = 3;
    assert_eq!(unsafe { crom_chain_create(picky_name.as_ptr(), &three, &mut picky_chain) }, CROM_OK);
    let picky_component = t.component("picky");
    // Its step and its transitions share one user: the book that refuses.
    let mut picky = stage(&refusing, &[]);
    picky.component = picky_component;
    picky.transition = Some(record_transition);
    assert_eq!(unsafe { crom_chain_add(picky_chain, &picky) }, CROM_OK, "{}", last_error());
    let mut stage_report = [crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() }];
    let status = unsafe { crom_chain_run(picky_chain, null_mut(), stage_report.as_mut_ptr(), 1) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert!(refusing.transitions.lock().unwrap().contains(&3), "it was asked to activate");
    assert_eq!(refusing.steps.load(Ordering::SeqCst), 0, "refused: it sat out");
    unsafe {
        crom_chain_destroy(picky_chain);
        crom_component_destroy(picky_component);
    }
    // Null and null-free destructions.
    unsafe {
        crom_activity_destroy(null_mut());
        crom_chain_destroy(null_mut());
        crom_activity_destroy(a);
    }
    // A loop alone in a run (no activity), its reports not asked for, in a namespace; its
    // step names a span with nothing.
    let (ns_name, ns) = (c("inner"), c("/ns"));
    let (dir, mut nsed) = (c(t.0.to_str().unwrap()), null_mut());
    assert_eq!(unsafe { crom_component_create_in(ns_name.as_ptr(), ns.as_ptr(), 5, dir.as_ptr(), &mut nsed) }, CROM_OK);
    let (chain_name, mut chained) = (c("alone"), null_mut());
    let mut bounded = every_ms(2);
    bounded.max_cycles = 3;
    assert_eq!(unsafe { crom_chain_create(chain_name.as_ptr(), &bounded, &mut chained) }, CROM_OK);
    let mut backwards = stage(&book, &[]);
    backwards.component = nsed;
    backwards.period_ns = -1;
    assert_eq!(unsafe { crom_chain_add(chained, &backwards) }, CROM_ERR_ARGUMENT);
    // A cycle of its own: the main one is the run's, which drives the life cycle.
    let in_chain = c("in_chain");
    let mut s = stage(&book, &[]);
    s.component = nsed;
    s.cycle = in_chain.as_ptr();
    s.step = Some(trace_unnamed);
    assert_eq!(unsafe { crom_chain_add(chained, &s) }, CROM_OK, "{}", last_error());
    let status = unsafe { crom_run(nsed, 0, None, null_mut(), null(), 0, [chained].as_ptr(), 1, null_mut(), 3) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    // A loop run alone, with no report asked for.
    let (again, mut second) = (c("again"), null_mut());
    let mut limited = every_ms(2);
    limited.max_cycles = 2;
    assert_eq!(unsafe { crom_chain_create(again.as_ptr(), &limited, &mut second) }, CROM_OK);
    let mut s = stage(&book, &[]);
    s.component = component;
    assert_eq!(unsafe { crom_chain_add(second, &s) }, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_chain_run(second, null_mut(), null_mut(), 1) }, CROM_OK, "{}", last_error());
    unsafe {
        crom_chain_destroy(chained);
        crom_chain_destroy(second);
        crom_component_destroy(nsed);
        crom_component_destroy(component);
    }
}

// Where a run writes its reports: the size of the first says the step, and one shorter
// than in 1.0, not aligned, or too many to address is refused; none at all is fine.
// Verifies SR-41.
#[test]
fn the_reports_of_a_run_are_written_no_further_than_their_size() {
    let t = TestDir::new();
    let component = t.component("robot");
    let report = crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() };
    for (size, count) in
        [(8usize, 1usize), (std::mem::size_of::<crom_run_report_t>() + 1, 1), (report.size, usize::MAX / 2)]
    {
        let book = Book::default();
        let a = activity(component, "work", 2, &stage(&book, &[]));
        let mut reports = [crom_run_report_t { size, ..report }];
        let status = unsafe {
            crom_run(component, 0, None, null_mut(), [a].as_ptr(), 1, null(), 0, reports.as_mut_ptr(), count)
        };
        assert_eq!(status, CROM_ERR_ARGUMENT, "size {size}, count {count}");
        assert_eq!(book.steps.load(Ordering::SeqCst), 0, "nothing ran");
        unsafe { crom_activity_destroy(a) };
    }
    // Room for none: the run goes, and nothing is written.
    let book = Book::default();
    book.stop_after.store(2, Ordering::SeqCst);
    let a = activity(component, "work", 2, &stage(&book, &[]));
    let mut reports = [report];
    let status =
        unsafe { crom_run(component, 0, None, null_mut(), [a].as_ptr(), 1, null(), 0, reports.as_mut_ptr(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(reports[0].steps, 0, "not written");
    unsafe {
        crom_activity_destroy(a);
        crom_component_destroy(component);
    }
}

unsafe extern "C" fn rate_250(user: *mut c_void) -> f64 {
    unsafe { &*(user as *const Book) }.order.lock().unwrap().push("asked".into());
    250.0
}

unsafe extern "C" fn no_rate(_: *mut c_void) -> f64 {
    f64::NAN
}

#[test]
fn a_rate_is_asked_from_c_once_and_not_given_twice() {
    for (rate, works) in [(rate_250 as crom_rate_fn, true), (no_rate as crom_rate_fn, false)] {
        let dir = TestDir::new();
        let (component, book) = (dir.component("asker"), Book::default());
        let (name, mut chained) = (c("rt"), null_mut());
        let mut schedule = every_ms(4);
        schedule.max_cycles = 20;
        assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &schedule, &mut chained) }, CROM_OK);
        let mut given = stage(&book, &[]);
        given.component = component;
        given.rate = Some(rate);
        given.period_ns = 8_000_000;
        assert_eq!(unsafe { crom_chain_add(chained, &given) }, CROM_ERR_ARGUMENT);
        assert!(last_error().contains("given twice"), "{}", last_error());
        given.period_ns = 0;
        given.at_most_rate = Some(rate);
        given.at_most_every_ns = 8_000_000;
        assert_eq!(unsafe { crom_chain_add(chained, &given) }, CROM_ERR_ARGUMENT);
        // Asked, and not given too: taken (and refused by the loop without a trigger, below).
        given.at_most_every_ns = 0;
        let mut other = null_mut();
        assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &schedule, &mut other) }, CROM_OK);
        assert_eq!(unsafe { crom_chain_add(other, &given) }, CROM_OK, "{}", last_error());
        assert_ne!(unsafe { crom_chain_run(other, null_mut(), null_mut(), 0) }, CROM_OK);
        assert!(last_error().contains("at_most without a trigger"), "{}", last_error());
        unsafe { crom_chain_destroy(other) };
        (given.at_most_rate, given.at_most_every_ns) = (None, 0);
        assert_eq!(unsafe { crom_chain_add(chained, &given) }, CROM_OK, "{}", last_error());
        let status = unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) };
        if works {
            assert_eq!((status, book.steps.load(Ordering::SeqCst)), (CROM_OK, 20), "{}", last_error());
            assert_eq!(book.order.lock().unwrap().len(), 1);
        } else {
            assert_ne!(status, CROM_OK);
            assert!(last_error().contains("NaN is not a rate for a stage"), "{}", last_error());
        }
        unsafe {
            crom_chain_destroy(chained);
            crom_component_destroy(component);
        }
    }
}

// What a work of the test was given: whose it is, what it answers, and what became of it.
struct Given {
    component: *mut crom_component_t,
    answer: crom_status_t,
    done: AtomicU32,
    freed: AtomicU32,
}

unsafe extern "C" fn down_and_up(context: *mut c_void) -> crom_status_t {
    let given = unsafe { &*(context as *const Given) };
    given.done.fetch_add(1, Ordering::SeqCst);
    for transition in [CROM_TRANSITION_DEACTIVATE, CROM_TRANSITION_ACTIVATE] {
        let mut made = false;
        let status = unsafe { crom_component_transition(given.component, transition, None, null_mut(), &mut made) };
        assert_eq!((status, made), (CROM_OK, true), "{}", last_error());
    }
    given.answer
}

unsafe extern "C" fn count_freed(context: *mut c_void) {
    unsafe { &*(context as *const Given) }.freed.fetch_add(1, Ordering::SeqCst);
}

#[test]
fn work_left_from_c_is_done_between_cycles_and_freed_once() {
    for answer in [CROM_OK, CROM_ERR_INTERNAL] {
        let dir = TestDir::new();
        let component = dir.component("worker");
        let given = Given { component, answer, done: AtomicU32::new(0), freed: AtomicU32::new(0) };
        let context = &given as *const Given as *mut c_void;
        let leave = |work, free| unsafe { crom_component_when_quiet(component, work, free, context) };
        // Refused: what it was given is still the caller's.
        assert_eq!(leave(None, Some(count_freed)), CROM_ERR_ARGUMENT);
        let nobody = unsafe { crom_component_when_quiet(null_mut(), Some(down_and_up), Some(count_freed), context) };
        assert_eq!((nobody, given.freed.load(Ordering::SeqCst)), (CROM_ERR_ARGUMENT, 0));
        // Two: with the first failing, the second is never done, and freed all the same.
        assert_eq!(leave(Some(down_and_up), Some(count_freed)), CROM_OK, "{}", last_error());
        assert_eq!(leave(Some(down_and_up), Some(count_freed)), CROM_OK);
        // And one with nothing to free.
        assert_eq!(leave(Some(down_and_up), None), CROM_OK);
        let book = Book::default();
        let (name, mut chained) = (c("rt"), null_mut());
        let mut schedule = every_ms(2);
        schedule.max_cycles = 30;
        let mut stage = stage(&book, &[]);
        let cycle = c("rt");
        (stage.component, stage.cycle) = (component, cycle.as_ptr());
        let status = unsafe {
            assert_eq!(crom_chain_create(name.as_ptr(), &schedule, &mut chained), CROM_OK);
            assert_eq!(crom_chain_add(chained, &stage), CROM_OK, "{}", last_error());
            crom_run(component, CROM_STATE_ACTIVE, None, null_mut(), null(), 0, &chained, 1, null_mut(), 0)
        };
        let done = given.done.load(Ordering::SeqCst);
        if answer == CROM_OK {
            assert_eq!((status, done), (CROM_OK, 3), "{}", last_error());
        } else {
            assert_ne!(status, CROM_OK);
            assert!(last_error().contains("its work between cycles failed"), "{}", last_error());
            assert_eq!(done, 1);
        }
        assert_eq!(given.freed.load(Ordering::SeqCst), 2);
        unsafe {
            crom_chain_destroy(chained);
            crom_component_destroy(component);
        }
    }
}

// A transition made with no code inside work between cycles runs the component's own code
// (crom_component_on_transition), as one asked from outside: never skipped because a run
// drives the component; and a refusal going up is that code's answer.
#[test]
fn transitions_made_from_c_in_quiet_run_the_code_of_the_component() {
    let dir = TestDir::new();
    let component = dir.component("braking");
    let (code, book) = (Book::default(), Book::default());
    book.stop_after.store(30, Ordering::SeqCst);
    let user = &code as *const Book as *mut c_void;
    assert_eq!(unsafe { crom_component_on_transition(component, Some(record_transition), user) }, CROM_OK);
    let given = Given { component, answer: CROM_OK, done: AtomicU32::new(0), freed: AtomicU32::new(0) };
    let context = &given as *const Given as *mut c_void;
    assert_eq!(unsafe { crom_component_when_quiet(component, Some(down_and_up), None, context) }, CROM_OK);
    let a = activity(component, "brake", 2, &stage(&book, &[]));
    let status = unsafe { crom_run_components([component].as_ptr(), 1, null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!((status, given.done.load(Ordering::SeqCst)), (CROM_OK, 1), "{}", last_error());
    let seen = code.transitions.lock().unwrap().clone();
    assert!(seen.ends_with(&[CROM_TRANSITION_DEACTIVATE, CROM_TRANSITION_ACTIVATE]), "{seen:?}");
    // After the run too, and refused by it: not made.
    code.refuse.store(CROM_TRANSITION_ACTIVATE, Ordering::SeqCst);
    let mut made = false;
    let down = unsafe { crom_component_transition(component, CROM_TRANSITION_DEACTIVATE, None, null_mut(), &mut made) };
    assert_eq!((down, made), (CROM_OK, true), "{}", last_error());
    let up = unsafe { crom_component_transition(component, CROM_TRANSITION_ACTIVATE, None, null_mut(), &mut made) };
    assert_eq!((up, made), (CROM_OK, false), "{}", last_error());
    let mut state = 0;
    assert_eq!((unsafe { crom_component_state(component, &mut state) }, state), (CROM_OK, CROM_STATE_INACTIVE));
    unsafe {
        crom_activity_destroy(a);
        crom_component_destroy(component);
    }
}

// What a work waited for from C saw: the thread it ran in, and the transitions it made.
struct Waited {
    component: *mut crom_component_t,
    answer: crom_status_t,
    thread: Mutex<Option<std::thread::ThreadId>>,
    down_and_up: bool,
}

unsafe extern "C" fn waited_work(context: *mut c_void) -> crom_status_t {
    let waited = unsafe { &*(context as *const Waited) };
    *waited.thread.lock().unwrap() = Some(std::thread::current().id());
    if waited.down_and_up {
        for transition in [CROM_TRANSITION_DEACTIVATE, CROM_TRANSITION_ACTIVATE] {
            let mut made = false;
            let status =
                unsafe { crom_component_transition(waited.component, transition, None, null_mut(), &mut made) };
            assert_eq!((status, made), (CROM_OK, true), "{}", last_error());
        }
    }
    waited.answer
}

// Work in quiet long enough for several cycles of 1 ms to be due meanwhile.
unsafe extern "C" fn slow_work(_: *mut c_void) -> crom_status_t {
    std::thread::sleep(std::time::Duration::from_millis(5));
    CROM_OK
}

// D-182: the cycles due during work in quiet are withheld, never held: the report of each
// activity says them apart (crom_run_report_t.withheld).
#[test]
fn work_in_quiet_from_c_withholds_cycles_and_holds_none() {
    let t = TestDir::new();
    let component = t.component("robot");
    let (a_book, b_book) = (Book::default(), Book::default());
    let a = activity(component, "a", 1, &stage(&a_book, &[]));
    let b = activity(component, "b", 1, &stage(&b_book, &[]));
    let empty = crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() };
    let mut reports = [crom_run_report_t { held: u64::MAX, withheld: u64::MAX, ..empty }; 2];
    let (component_at, list) = (component as usize, [a as usize, b as usize]);
    std::thread::scope(|s| {
        let reports = &mut reports;
        let run = s.spawn(move || {
            let list = list.map(|p| p as *mut crom_activity_t);
            let component = component_at as *mut crom_component_t;
            unsafe { crom_run(component, 0, None, null_mut(), list.as_ptr(), 2, null(), 0, reports.as_mut_ptr(), 2) }
        });
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        while a_book.steps.load(Ordering::SeqCst) < 5 {
            assert!(std::time::Instant::now() < deadline, "no steps");
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        for _ in 0..3 {
            let status = unsafe { crom_component_in_quiet(component, Some(slow_work), null_mut(), 20_000_000_000) };
            assert_eq!(status, CROM_OK, "{}", last_error());
        }
        b_book.stop_after.store(b_book.steps.load(Ordering::SeqCst) + 5, Ordering::SeqCst);
        assert_eq!(run.join().unwrap(), CROM_OK, "{}", last_error());
    });
    assert!(reports.iter().all(|r| r.held == 0), "{reports:?}");
    assert!(reports.iter().map(|r| r.withheld).sum::<u64>() > 0, "{reports:?}");
    unsafe {
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_component_destroy(component);
    }
}

// D-180: crom_component_in_quiet waits for the work and gives its status; at once in the
// caller's thread with no run, in the thread of the run while one drives the component (and
// the component is not held: the work makes transitions of it); its context on the stack.
#[test]
fn work_waited_for_from_c_runs_in_quiet_and_gives_its_status() {
    let dir = TestDir::new();
    let component = dir.component("waiter");
    let second = 1_000_000_000;
    let ask = |answer, down_and_up| {
        let waited = Waited { component, answer, thread: Mutex::new(None), down_and_up };
        let status = unsafe {
            crom_component_in_quiet(component, Some(waited_work), &waited as *const Waited as *mut c_void, second * 20)
        };
        (status, waited.thread.into_inner().unwrap())
    };
    let here = std::thread::current().id();
    // Refused before anything runs.
    let context = null_mut();
    unsafe {
        assert_eq!(crom_component_in_quiet(component, None, context, second), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_in_quiet(null_mut(), Some(waited_work), context, second), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_in_quiet(component, Some(waited_work), context, 0), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_in_quiet(component, Some(waited_work), context, -1), CROM_ERR_ARGUMENT);
    }
    assert!(last_error().contains("timeout_ns must be positive"), "{}", last_error());
    // No run: at once, here; its status is given back.
    assert_eq!(ask(CROM_OK, false), (CROM_OK, Some(here)));
    assert_eq!(ask(CROM_ERR_INTERNAL, false), (CROM_ERR_INTERNAL, Some(here)));
    assert!(last_error().contains("its work in quiet gave status"), "{}", last_error());
    let book = Book::default();
    let (name, mut chained) = (c("rt"), null_mut());
    let mut schedule = every_ms(2);
    schedule.max_cycles = 100_000;
    let mut stage = stage(&book, &[]);
    let cycle = c("rt");
    (stage.component, stage.cycle) = (component, cycle.as_ptr());
    unsafe {
        assert_eq!(crom_chain_create(name.as_ptr(), &schedule, &mut chained), CROM_OK);
        assert_eq!(crom_chain_add(chained, &stage), CROM_OK, "{}", last_error());
    }
    let (component_at, chained_at) = (component as usize, chained as usize);
    std::thread::scope(|s| {
        let run = s.spawn(move || {
            let chained = chained_at as *mut crom_chain_t;
            let component = component_at as *mut crom_component_t;
            unsafe { crom_run(component, CROM_STATE_ACTIVE, None, null_mut(), null(), 0, &chained, 1, null_mut(), 0) }
        });
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        while book.steps.load(Ordering::SeqCst) < 3 {
            assert!(std::time::Instant::now() < deadline, "no steps");
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        // In the thread of the run, transitions inside, and its status.
        let (status, thread) = ask(CROM_OK, true);
        assert_eq!(status, CROM_OK, "{}", last_error());
        assert!(thread.is_some_and(|t| t != here), "{thread:?}");
        assert_eq!(ask(CROM_ERR_IO, false).0, CROM_ERR_IO);
        book.stop_after.store(book.steps.load(Ordering::SeqCst) + 20, Ordering::SeqCst);
        assert_eq!(run.join().unwrap(), CROM_OK, "{}", last_error());
    });
    // After the run, at once again.
    assert_eq!(ask(CROM_OK, false), (CROM_OK, Some(here)));
    unsafe {
        crom_chain_destroy(chained);
        crom_component_destroy(component);
    }
}

// D-156: what the step of a stage on data was told in each of its runs.
struct OnData {
    trigger: *mut crom_trigger_t,
    told: Mutex<Vec<(bool, bool, bool, bool)>>,
}

unsafe extern "C" fn on_data_step(
    user: *mut c_void,
    _step: *mut crom_step_t,
    _tick: *const crom_tick_t,
) -> crom_status_t {
    let on = unsafe { &*(user as *const OnData) };
    let (mut fired, mut first, mut second, mut far) = (false, false, false, true);
    unsafe {
        assert_eq!(crom_trigger_fired(on.trigger, &mut fired), CROM_OK);
        assert_eq!(crom_trigger_has_new(on.trigger, 0, &mut first), CROM_OK);
        assert_eq!(crom_trigger_has_new(on.trigger, 1, &mut second), CROM_OK);
        assert_eq!(crom_trigger_has_new(on.trigger, 70, &mut far), CROM_OK);
        // By name, on the core's list (D-163): the same as by place.
        // (Of a trigger on an input that moves, its first topic is /news or, later, /moved.)
        let (news, moved, other, nowhere) = (c("/news"), c("/moved"), c("/other"), c("/nowhere"));
        let (mut by_name, mut by_new_name, mut other_by_name, mut none) = (false, false, false, true);
        assert_eq!(crom_trigger_has_new_topic(on.trigger, news.as_ptr(), &mut by_name), CROM_OK);
        assert_eq!(crom_trigger_has_new_topic(on.trigger, moved.as_ptr(), &mut by_new_name), CROM_OK);
        assert_eq!(crom_trigger_has_new_topic(on.trigger, other.as_ptr(), &mut other_by_name), CROM_OK);
        assert_eq!(crom_trigger_has_new_topic(on.trigger, nowhere.as_ptr(), &mut none), CROM_OK);
        assert_eq!((by_name || by_new_name, other_by_name, none), (first, second, false));
        assert_eq!(crom_trigger_has_new_topic(on.trigger, null(), &mut none), CROM_ERR_ARGUMENT);
    }
    on.told.lock().unwrap().push((fired, first, second, far));
    CROM_OK
}

#[test]
fn a_stage_of_a_chain_runs_on_new_data_from_c() {
    let t = TestDir::new();
    let (writer, listener) = (t.component("writer"), t.component("listener"));
    let (topic, ty) = (c("/news"), c(TYPE));
    let mut out = null_mut();
    assert_eq!(unsafe { crom_connect_out(writer, topic.as_ptr(), ty.as_ptr(), null(), &mut out) }, CROM_OK);
    let mut schedule = every_ms(100);
    schedule.max_cycles = 8;
    let name = c("on_data");
    let mut chained = null_mut();
    assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &schedule, &mut chained) }, CROM_OK);
    let (news, other) = (c("/news"), c("/other"));
    let topics = [news.as_ptr(), other.as_ptr()];
    let mut trigger = null_mut();
    let data = c("data");
    let made = unsafe { crom_chain_trigger_on(chained, data.as_ptr(), topics.as_ptr(), 2, &mut trigger) };
    assert_eq!(made, CROM_OK, "{}", last_error());
    // No step raises it.
    assert_eq!(unsafe { crom_trigger_raise(trigger) }, CROM_ERR_ARGUMENT);
    let on = OnData { trigger, told: Mutex::new(Vec::new()) };
    let book = Book::default();
    let triggers = [trigger];
    let mut stage = stage(&book, &[]);
    stage.component = listener;
    stage.step = Some(on_data_step);
    stage.user = &on as *const OnData as *mut c_void;
    stage.period_ns = 3_600_000_000_000;
    stage.on = triggers.as_ptr();
    stage.on_count = 1;
    stage.at_most_every_ns = 10_000_000;
    assert_eq!(unsafe { crom_chain_add(chained, &stage) }, CROM_OK, "{}", last_error());
    // Two publications between cycles, from another thread.
    let out_address = out as usize;
    let publisher = std::thread::spawn(move || {
        for ms in [250u64, 230] {
            std::thread::sleep(std::time::Duration::from_millis(ms));
            let text = b"\x00\x01\x00\x00\x02\x00\x00\x00x\x00";
            let status = unsafe { crom_out_set(out_address as *mut crom_out_t, text.as_ptr(), text.len(), null_mut()) };
            assert_eq!(status, CROM_OK);
        }
    });
    assert_eq!(unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) }, CROM_OK, "{}", last_error());
    publisher.join().unwrap();
    let told = on.told.lock().unwrap().clone();
    // Its first run by the clock, and one for each publication: told which topic brought it.
    assert_eq!(told.iter().filter(|t| t.0).count(), 2, "{told:?}");
    assert!(told.iter().all(|(fired, first, second, far)| fired == first && !second && !far), "{told:?}");
    // Outside a step nothing is new; null arguments are refused.
    let (mut fired, mut has) = (true, true);
    unsafe {
        assert_eq!(crom_trigger_fired(trigger, &mut fired), CROM_OK);
        assert_eq!(crom_trigger_has_new(trigger, 0, &mut has), CROM_OK);
        assert!(!fired && !has);
        assert_eq!(crom_trigger_fired(null(), &mut fired), CROM_ERR_ARGUMENT);
        assert_eq!(crom_trigger_fired(trigger, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_trigger_has_new(null(), 0, &mut has), CROM_ERR_ARGUMENT);
        assert_eq!(crom_trigger_has_new(trigger, 0, null_mut()), CROM_ERR_ARGUMENT);
        crom_chain_destroy(chained);
        crom_trigger_destroy(trigger);
        crom_out_destroy(out);
        crom_component_destroy(listener);
        crom_component_destroy(writer);
    }
}

#[test]
fn a_trigger_on_ports_from_c_follows_an_input_that_moves_and_never_owns_it() {
    // D-162: two inputs the stage does not own; the first moves from /news to /moved between
    // two publications, and the trigger wakes the chain for both, on the first input.
    let t = TestDir::new();
    let (writer, listener) = (t.component("writer"), t.component("listener"));
    let ty = c(TYPE);
    let (news, moved_topic, other) = (c("/news"), c("/moved"), c("/other"));
    let (mut out_news, mut out_moved) = (null_mut(), null_mut());
    let (mut first_in, mut other_in) = (null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_connect_out(writer, news.as_ptr(), ty.as_ptr(), null(), &mut out_news), CROM_OK);
        assert_eq!(crom_connect_out(writer, moved_topic.as_ptr(), ty.as_ptr(), null(), &mut out_moved), CROM_OK);
        assert_eq!(crom_connect_in(listener, news.as_ptr(), ty.as_ptr(), null(), &mut first_in), CROM_OK);
        assert_eq!(crom_connect_in(listener, other.as_ptr(), ty.as_ptr(), null(), &mut other_in), CROM_OK);
    }
    let mut schedule = every_ms(100);
    schedule.max_cycles = 8;
    let name = c("on_ports");
    let mut chained = null_mut();
    assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &schedule, &mut chained) }, CROM_OK);
    let data = c("data");
    let mut trigger = null_mut();
    let inputs = [first_in as *const crom_in_t, other_in as *const crom_in_t];
    let made = unsafe { crom_chain_trigger_on_ports(chained, data.as_ptr(), inputs.as_ptr(), 2, &mut trigger) };
    assert_eq!(made, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_trigger_raise(trigger) }, CROM_ERR_ARGUMENT, "no step raises it");
    let on = OnData { trigger, told: Mutex::new(Vec::new()) };
    let book = Book::default();
    let triggers = [trigger];
    let mut stage = stage(&book, &[]);
    stage.component = listener;
    stage.step = Some(on_data_step);
    stage.user = &on as *const OnData as *mut c_void;
    stage.period_ns = 3_600_000_000_000;
    stage.on = triggers.as_ptr();
    stage.on_count = 1;
    stage.at_most_every_ns = 10_000_000;
    assert_eq!(unsafe { crom_chain_add(chained, &stage) }, CROM_OK, "{}", last_error());
    // A publication on /news, the input moved to /moved by its program, one on /moved.
    let (n, m, input) = (out_news as usize, out_moved as usize, first_in as usize);
    let publisher = std::thread::spawn(move || {
        let text = b"\x00\x01\x00\x00\x02\x00\x00\x00x\x00";
        std::thread::sleep(std::time::Duration::from_millis(250));
        assert_eq!(unsafe { crom_out_set(n as *mut crom_out_t, text.as_ptr(), text.len(), null_mut()) }, CROM_OK);
        std::thread::sleep(std::time::Duration::from_millis(100));
        let (to, mut switched) = (c("/moved"), false);
        assert_eq!(
            unsafe { crom_in_remap(input as *mut crom_in_t, to.as_ptr(), CROM_REMAP_AT_ONCE, &mut switched) },
            CROM_OK
        );
        assert!(switched);
        std::thread::sleep(std::time::Duration::from_millis(130));
        assert_eq!(unsafe { crom_out_set(m as *mut crom_out_t, text.as_ptr(), text.len(), null_mut()) }, CROM_OK);
    });
    assert_eq!(unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) }, CROM_OK, "{}", last_error());
    publisher.join().unwrap();
    let told = on.told.lock().unwrap().clone();
    assert_eq!(told.iter().filter(|t| t.0).count(), 2, "{told:?}");
    assert!(told.iter().all(|(fired, first, second, far)| fired == first && !second && !far), "{told:?}");
    unsafe {
        let mut refused = null_mut();
        let one = [first_in as *const crom_in_t];
        assert_eq!(
            crom_chain_trigger_on_ports(null_mut(), data.as_ptr(), one.as_ptr(), 1, &mut refused),
            CROM_ERR_ARGUMENT
        );
        let fresh = c("fresh");
        let mut again = null_mut();
        assert_eq!(crom_chain_create(fresh.as_ptr(), &schedule, &mut again), CROM_OK);
        assert_eq!(crom_chain_trigger_on_ports(again, null(), one.as_ptr(), 1, &mut refused), CROM_ERR_ARGUMENT);
        assert_eq!(crom_chain_trigger_on_ports(again, data.as_ptr(), null(), 1, &mut refused), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_chain_trigger_on_ports(again, data.as_ptr(), [null()].as_ptr(), 1, &mut refused),
            CROM_ERR_ARGUMENT
        );
        let twice = [first_in as *const crom_in_t, first_in as *const crom_in_t];
        assert_ne!(crom_chain_trigger_on_ports(again, data.as_ptr(), twice.as_ptr(), 2, &mut refused), CROM_OK);
        assert_eq!(crom_chain_trigger_on_ports(again, data.as_ptr(), one.as_ptr(), 1, null_mut()), CROM_ERR_ARGUMENT);
        assert!(refused.is_null(), "nothing made on failure");
        // Watch: other inputs, none, or a list that is not one; never on a trigger by names.
        assert_eq!(crom_trigger_watch(trigger, one.as_ptr(), 1), CROM_OK, "{}", last_error());
        assert_eq!(crom_trigger_watch(trigger, null(), 0), CROM_OK);
        assert_eq!(crom_trigger_watch(null(), one.as_ptr(), 1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_trigger_watch(trigger, null(), 1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_trigger_watch(trigger, [null()].as_ptr(), 1), CROM_ERR_ARGUMENT);
        assert_ne!(crom_trigger_watch(trigger, twice.as_ptr(), 2), CROM_OK);
        let (names, topic) = (c("names"), c("/n"));
        let mut by_names = null_mut();
        assert_eq!(crom_chain_trigger_on(again, names.as_ptr(), [topic.as_ptr()].as_ptr(), 1, &mut by_names), CROM_OK);
        assert_ne!(crom_trigger_watch(by_names, one.as_ptr(), 1), CROM_OK);
        // A chain that already ran makes no more triggers.
        assert_eq!(
            crom_chain_trigger_on_ports(chained, data.as_ptr(), one.as_ptr(), 1, &mut refused),
            CROM_ERR_ARGUMENT
        );
        crom_chain_destroy(again);
        crom_chain_destroy(chained);
        crom_trigger_destroy(by_names);
        crom_trigger_destroy(trigger);
        crom_in_destroy(first_in);
        crom_in_destroy(other_in);
        crom_out_destroy(out_news);
        crom_out_destroy(out_moved);
        crom_component_destroy(listener);
        crom_component_destroy(writer);
    }
}

#[test]
fn triggers_by_data_from_c_refuse_what_is_not_valid() {
    let t = TestDir::new();
    let a = t.component("a");
    let book = Book::default();
    let name = c("refusing_data");
    let mut schedule = every_ms(2);
    schedule.max_cycles = 2;
    let mut chained = null_mut();
    assert_eq!(unsafe { crom_chain_create(name.as_ptr(), &schedule, &mut chained) }, CROM_OK);
    let (data, scan, relative) = (c("data"), c("/scan"), c("sc an"));
    let mut trigger = null_mut();
    let one = [scan.as_ptr()];
    unsafe {
        assert_eq!(crom_chain_trigger_on(null_mut(), data.as_ptr(), one.as_ptr(), 1, &mut trigger), CROM_ERR_ARGUMENT);
        assert_eq!(crom_chain_trigger_on(chained, null(), one.as_ptr(), 1, &mut trigger), CROM_ERR_ARGUMENT);
        assert_eq!(crom_chain_trigger_on(chained, data.as_ptr(), null(), 1, &mut trigger), CROM_ERR_ARGUMENT);
        assert_eq!(crom_chain_trigger_on(chained, data.as_ptr(), one.as_ptr(), 0, &mut trigger), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_chain_trigger_on(chained, data.as_ptr(), [relative.as_ptr()].as_ptr(), 1, &mut trigger),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(
            crom_chain_trigger_on(chained, data.as_ptr(), [null()].as_ptr(), 1, &mut trigger),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_chain_trigger_on(chained, data.as_ptr(), one.as_ptr(), 1, null_mut()), CROM_ERR_ARGUMENT);
        assert!(trigger.is_null(), "nothing made on failure");
    }
    // A stage on the data of its inputs that has none: refused when the chain runs.
    let mut lonely = stage(&book, &[]);
    lonely.component = a;
    lonely.on_new_data = true;
    assert_eq!(unsafe { crom_chain_add(chained, &lonely) }, CROM_OK, "{}", last_error());
    assert_ne!(unsafe { crom_chain_run(chained, null_mut(), null_mut(), 0) }, CROM_OK);
    assert!(last_error().contains("no input"), "{}", last_error());
    unsafe {
        crom_chain_destroy(chained);
        crom_component_destroy(a);
    }
}

// ---- D-161 through the C interface (ABI 1.10) ----

fn reports2() -> [crom_run_report_t; 2] {
    [crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() }; 2]
}

#[test]
fn a_run_with_no_lists_takes_every_activity_the_component_keeps() {
    let t = TestDir::new();
    let component = t.component("robot");
    let (fast, slow, gone) = (Book::default(), Book::default(), Book::default());
    slow.stop_after.store(5, Ordering::SeqCst);
    let a = activity(component, "fast", 1, &stage(&fast, &[]));
    let b = activity(component, "slow", 5, &stage(&slow, &[]));
    // Destroyed before a run took it: no longer kept, its step never called.
    let g = activity(component, "gone", 1, &stage(&gone, &[]));
    unsafe { crom_activity_destroy(g) };
    let mut reports = reports2();
    let status = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, reports.as_mut_ptr(), 2) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(slow.steps.load(Ordering::SeqCst), 5);
    assert!(fast.steps.load(Ordering::SeqCst) > 0);
    assert_eq!(gone.steps.load(Ordering::SeqCst), 0);
    assert_eq!((reports[0].stop, reports[1].stop), (CROM_STOP_TOGETHER, CROM_STOP_STEP));
    // Taken by the run: given again, refused.
    let again = unsafe { crom_run(component, 0, None, null_mut(), [a].as_ptr(), 1, null(), 0, null_mut(), 0) };
    assert_eq!(again, CROM_ERR_ARGUMENT);
    unsafe {
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_component_destroy(component);
    }
}

#[test]
fn an_activity_made_with_no_stage_gets_its_step_later_and_once() {
    let t = TestDir::new();
    let component = t.component("robot");
    let book = Book::default();
    book.stop_after.store(3, Ordering::SeqCst);
    let (name, schedule) = (c("later"), every_ms(1));
    let mut made = null_mut();
    assert_eq!(unsafe { crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut made) }, CROM_OK);
    let given = stage(&book, &[]);
    assert_eq!(unsafe { crom_activity_set_step(made, &given) }, CROM_OK, "{}", last_error());
    assert_ne!(unsafe { crom_activity_set_step(made, &given) }, CROM_OK, "a step is given once");
    let status = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(book.steps.load(Ordering::SeqCst), 3);
    assert_ne!(unsafe { crom_activity_set_step(made, &given) }, CROM_OK, "taken by the run");
    // One never given its step: the run refuses it.
    let (lazy, mut stepless) = (c("lazy"), null_mut());
    assert_eq!(unsafe { crom_activity_create(component, lazy.as_ptr(), &schedule, null(), &mut stepless) }, CROM_OK);
    let refused = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_ne!(refused, CROM_OK);
    assert!(last_error().contains("no step"), "{}", last_error());
    unsafe {
        crom_activity_destroy(made);
        crom_activity_destroy(stepless);
        crom_component_destroy(component);
    }
}

#[test]
fn a_run_of_components_drives_each_from_its_state_with_its_code() {
    let t = TestDir::new();
    let (camera, detector) = (t.component("camera"), t.component("detector"));
    let (grab, detect, code) = (Book::default(), Book::default(), Book::default());
    grab.stop_after.store(8, Ordering::SeqCst);
    let a = activity(camera, "grab", 2, &stage(&grab, &[]));
    let b = activity(detector, "detect", 2, &stage(&detect, &[]));
    let user = &code as *const Book as *mut c_void;
    assert_eq!(unsafe { crom_component_on_transition(camera, Some(record_transition), user) }, CROM_OK);
    assert_eq!(unsafe { crom_component_start_in(detector, CROM_STATE_UNCONFIGURED) }, CROM_OK);
    assert_ne!(unsafe { crom_component_start_in(detector, 99) }, CROM_OK);
    let mut reports = reports2();
    let components = [camera, detector];
    let status = unsafe { crom_run_components(components.as_ptr(), 2, null(), 0, null(), 0, reports.as_mut_ptr(), 2) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(grab.steps.load(Ordering::SeqCst), 8);
    assert_eq!(detect.steps.load(Ordering::SeqCst), 0, "the detector waits unconfigured");
    let seen = code.transitions.lock().unwrap().clone();
    assert_eq!(seen, vec![CROM_TRANSITION_CONFIGURE, CROM_TRANSITION_ACTIVATE]);
    // The same component twice: refused, nothing locked twice.
    let twice = [camera, camera];
    assert_eq!(
        unsafe { crom_run_components(twice.as_ptr(), 2, null(), 0, null(), 0, null_mut(), 0) },
        CROM_ERR_ARGUMENT
    );
    unsafe {
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_component_destroy(camera);
        crom_component_destroy(detector);
    }
}

// A step that raises a trigger of its component in its steps, stopping after `stop_after`.
struct SharedRaiser {
    trigger: *mut crom_trigger_t,
    steps: AtomicU64,
}

unsafe extern "C" fn raise_shared_step(
    user: *mut c_void,
    step: *mut crom_step_t,
    _tick: *const crom_tick_t,
) -> crom_status_t {
    let raiser = unsafe { &*(user as *const SharedRaiser) };
    let n = raiser.steps.fetch_add(1, Ordering::SeqCst) + 1;
    if n % 2 == 0 {
        let status = unsafe { crom_trigger_raise(raiser.trigger) };
        if status != CROM_OK {
            return status;
        }
    }
    // A step after the last raise: its listener has a period to serve it before the run ends.
    if n >= 21 {
        assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    }
    CROM_OK
}

#[test]
fn a_trigger_of_the_component_wakes_an_activity_on_triggers_only() {
    let t = TestDir::new();
    let component = t.component("planner");
    let (name, mut trigger) = (c("ready"), null_mut());
    assert_eq!(unsafe { crom_component_trigger(component, name.as_ptr(), &mut trigger) }, CROM_OK);
    let raiser = SharedRaiser { trigger, steps: AtomicU64::new(0) };
    let mut raising = stage(&Book::default(), &[]);
    raising.step = Some(raise_shared_step);
    raising.user = &raiser as *const SharedRaiser as *mut c_void;
    let raises = [trigger];
    raising.raises = raises.as_ptr();
    raising.raises_count = 1;
    // In real time where permitted: a raise is served before the next one comes only then; on
    // a loaded machine raises that came before their listener ran are one (16.18). Ten
    // milliseconds apart: room for a step of the listener in an instrumented build too.
    let mut plan_schedule = every_ms(10);
    plan_schedule.realtime = CROM_REALTIME_IF_PERMITTED;
    let (pname, mut plan) = (c("plan"), null_mut());
    assert_eq!(
        unsafe { crom_activity_create(component, pname.as_ptr(), &plan_schedule, &raising, &mut plan) },
        CROM_OK
    );
    let follow = Book::default();
    let mut listening = stage(&follow, &[]);
    listening.on = raises.as_ptr();
    listening.on_count = 1;
    let mut schedule = every_ms(1000);
    schedule.run_flags = CROM_RUN_WITHOUT_CLOCK;
    schedule.realtime = CROM_REALTIME_IF_PERMITTED;
    let (fname, mut made) = (c("follow"), null_mut());
    assert_eq!(
        unsafe { crom_activity_create(component, fname.as_ptr(), &schedule, &listening, &mut made) },
        CROM_OK,
        "{}",
        last_error()
    );
    let status = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    let rt = std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap();
    let served = follow.steps.load(Ordering::SeqCst);
    assert!(if rt { served == 10 } else { (1..=10).contains(&served) }, "{served} runs for the ten raises");
    // No clock and nothing that wakes it: refused when it is given its step.
    let mut lonely = stage(&Book::default(), &[]);
    lonely.on = null();
    let (lname, mut never) = (c("never"), null_mut());
    assert_ne!(unsafe { crom_activity_create(component, lname.as_ptr(), &schedule, &lonely, &mut never) }, CROM_OK);
    unsafe {
        crom_activity_destroy(made);
        crom_activity_destroy(plan);
        crom_trigger_destroy(trigger);
        crom_component_destroy(component);
    }
}

#[test]
fn flags_and_at_most_of_a_schedule_that_cannot_be_are_refused() {
    let t = TestDir::new();
    let component = t.component("robot");
    let book = Book::default();
    let (name, mut made) = (c("odd"), null_mut());
    let mut schedule = every_ms(10);
    schedule.run_flags = 1 << 16;
    assert_eq!(
        unsafe { crom_activity_create(component, name.as_ptr(), &schedule, &stage(&book, &[]), &mut made) },
        CROM_ERR_ARGUMENT
    );
    let mut schedule = every_ms(10);
    schedule.at_most_ns = -1;
    assert_eq!(
        unsafe { crom_activity_create(component, name.as_ptr(), &schedule, &stage(&book, &[]), &mut made) },
        CROM_ERR_ARGUMENT
    );
    unsafe { crom_component_destroy(component) };
}

// A step that records the thread it runs in, stopping after `stop_after`.
unsafe extern "C" fn thread_step(
    user: *mut c_void,
    step: *mut crom_step_t,
    _tick: *const crom_tick_t,
) -> crom_status_t {
    let book = unsafe { &*(user as *const Book) };
    book.order.lock().unwrap().push(format!("{:?}", std::thread::current().id()));
    if book.steps.fetch_add(1, Ordering::SeqCst) + 1 >= book.stop_after.load(Ordering::SeqCst) {
        assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    }
    CROM_OK
}

#[test]
fn an_activity_runs_in_the_calling_thread_when_its_schedule_says_so() {
    let t = TestDir::new();
    let component = t.component("viewer");
    let (draw, record) = (Book::default(), Book::default());
    draw.stop_after.store(5, Ordering::SeqCst);
    record.stop_after.store(u64::MAX, Ordering::SeqCst);
    let mut drawing = stage(&draw, &[]);
    drawing.step = Some(thread_step);
    let mut recording = stage(&record, &[]);
    recording.step = Some(thread_step);
    let mut here = every_ms(2);
    here.run_flags = CROM_RUN_IN_CALLING_THREAD;
    let (dname, mut d) = (c("draw"), null_mut());
    assert_eq!(unsafe { crom_activity_create(component, dname.as_ptr(), &here, &drawing, &mut d) }, CROM_OK);
    let r = activity(component, "record", 2, &recording);
    let status = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    let me = format!("{:?}", std::thread::current().id());
    assert!(draw.order.lock().unwrap().iter().all(|id| *id == me));
    assert!(record.order.lock().unwrap().iter().all(|id| *id != me));
    unsafe {
        crom_activity_destroy(d);
        crom_activity_destroy(r);
        crom_component_destroy(component);
    }
}

unsafe extern "C" fn count_inside(user: *mut c_void) {
    let count = unsafe { &*(user as *const AtomicU64) };
    count.fetch_add(1, Ordering::SeqCst);
}

// A step that uses a guarded state of its component, stopping after 10.
struct Using {
    guarded: *mut crom_guarded_t,
    inside: AtomicU64,
    failed: AtomicI32,
}

unsafe extern "C" fn component_guarded_step(
    user: *mut c_void,
    step: *mut crom_step_t,
    _tick: *const crom_tick_t,
) -> crom_status_t {
    let using = unsafe { &*(user as *const Using) };
    let status = unsafe {
        crom_guarded_with(using.guarded, Some(count_inside), &using.inside as *const AtomicU64 as *mut c_void)
    };
    if status != CROM_OK {
        using.failed.store(status, Ordering::SeqCst);
    }
    if using.inside.load(Ordering::SeqCst) >= 10 {
        assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    }
    CROM_OK
}

#[test]
fn a_guarded_state_of_the_component_is_shared_by_its_activities_with_no_list() {
    let t = TestDir::new();
    let component = t.component("planner");
    let (name, mut guarded) = (c("map"), null_mut());
    assert_eq!(unsafe { crom_component_guarded(component, name.as_ptr(), &mut guarded) }, CROM_OK);
    let using = Using { guarded, inside: AtomicU64::new(0), failed: AtomicI32::new(CROM_OK) };
    let mut steps = stage(&Book::default(), &[]);
    steps.step = Some(component_guarded_step);
    steps.user = &using as *const Using as *mut c_void;
    let a = activity(component, "one", 2, &steps);
    let b = activity(component, "two", 2, &steps);
    let status = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(using.failed.load(Ordering::SeqCst), CROM_OK, "an activity of the component was refused");
    assert!(using.inside.load(Ordering::SeqCst) >= 10);
    unsafe {
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_guarded_destroy(guarded);
        crom_component_destroy(component);
    }
}

// A state of several components (D-167): each that uses it says so, and the run shares it
// among the activities of all of them.
#[test]
fn a_guarded_state_used_by_several_components_is_shared_by_the_activities_of_each() {
    let t = TestDir::new();
    let (planner, controller) = (t.component("planner"), t.component("controller"));
    let (name, mut guarded) = (c("map"), null_mut());
    assert_eq!(unsafe { crom_component_guarded(planner, name.as_ptr(), &mut guarded) }, CROM_OK);
    assert_eq!(unsafe { crom_component_uses_guarded(controller, guarded) }, CROM_OK);
    assert_eq!(unsafe { crom_component_uses_guarded(controller, guarded) }, CROM_OK, "said again: nothing changes");
    assert_eq!(unsafe { crom_component_uses_guarded(null_mut(), guarded) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_component_uses_guarded(controller, null()) }, CROM_ERR_ARGUMENT);
    let using = Using { guarded, inside: AtomicU64::new(0), failed: AtomicI32::new(CROM_OK) };
    let mut steps = stage(&Book::default(), &[]);
    steps.step = Some(component_guarded_step);
    steps.user = &using as *const Using as *mut c_void;
    let a = activity(planner, "plan", 2, &steps);
    let b = activity(controller, "follow", 2, &steps);
    // And a chain whose step is a named cycle of the controller (`/controller:rt`).
    let (chain_name, cycle) = (c("rt"), c("rt"));
    let mut chained = null_mut();
    assert_eq!(unsafe { crom_chain_create(chain_name.as_ptr(), &every_ms(2), &mut chained) }, CROM_OK);
    let mut in_chain = steps;
    in_chain.component = controller;
    in_chain.cycle = cycle.as_ptr();
    assert_eq!(unsafe { crom_chain_add(chained, &in_chain) }, CROM_OK, "{}", last_error());
    let components = [planner, controller];
    let status =
        unsafe { crom_run_components(components.as_ptr(), 2, null(), 0, [chained].as_ptr(), 1, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(using.failed.load(Ordering::SeqCst), CROM_OK, "a user of a component that uses it was refused");
    assert!(using.inside.load(Ordering::SeqCst) >= 10);
    unsafe {
        crom_chain_destroy(chained);
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_guarded_destroy(guarded);
        crom_component_destroy(planner);
        crom_component_destroy(controller);
    }
}

#[test]
fn a_step_given_later_is_a_stage_and_a_schedule_from_c_wakes_on_data_or_requests() {
    let t = TestDir::new();
    let component = t.component("robot");
    let (name, schedule) = (c("later"), every_ms(1));
    let mut made = null_mut();
    assert_eq!(unsafe { crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut made) }, CROM_OK);
    // No stage at all: refused, and it can still be given one.
    assert_eq!(unsafe { crom_activity_set_step(made, null()) }, CROM_ERR_ARGUMENT);
    // Waking on data or on requests, at most so often: what a schedule from C says.
    for flags in [CROM_RUN_ON_NEW_DATA, CROM_RUN_ON_REQUEST, CROM_RUN_ON_NEW_DATA | CROM_RUN_ON_REQUEST] {
        let mut s = every_ms(10);
        s.run_flags = flags;
        s.at_most_ns = 5_000_000;
        assert_eq!(unsafe { crom_schedule_check(&s) }, CROM_OK, "{flags:#x}: {}", last_error());
    }
    unsafe {
        crom_activity_destroy(made);
        crom_component_destroy(component);
    }
}

#[test]
fn the_code_given_to_a_run_with_no_lists_refuses_and_is_asked_again() {
    let t = TestDir::new();
    let component = t.component("picky");
    let (work, code) = (Book::default(), Book::default());
    work.stop_after.store(3, Ordering::SeqCst);
    let a = activity(component, "work", 1, &stage(&work, &[]));
    // It refuses to be activated until asked again from outside.
    code.refuse.store(CROM_TRANSITION_ACTIVATE, Ordering::SeqCst);
    let status_dir = t.0.join("status");
    let asker = {
        let code = &code as *const Book as usize;
        std::thread::spawn(move || {
            let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
            loop {
                let found = crom_shm::scan_status(&status_dir).unwrap_or_default();
                // SAFETY: the book outlives the run, which this thread ends.
                let book = unsafe { &*(code as *const Book) };
                // Inactive because it refused (its code was asked to activate), not on its way
                // there: before, a loaded machine let this thread ask first, and the run's own
                // activation then succeeded.
                let refused = book.transitions.lock().unwrap().contains(&CROM_TRANSITION_ACTIVATE);
                if let Some((path, info)) = found.into_iter().find(|(_, i)| i.name == "/picky") {
                    if refused && info.status.lifecycle == CROM_STATE_INACTIVE as u64 {
                        book.refuse.store(0, Ordering::SeqCst);
                        let asked = std::time::Duration::from_secs(10);
                        return crom_shm::request(&path, CROM_TRANSITION_ACTIVATE as u64, asked).unwrap();
                    }
                }
                assert!(std::time::Instant::now() < deadline, "it never waited inactive");
                std::thread::sleep(std::time::Duration::from_millis(2));
            }
        })
    };
    let user = &code as *const Book as *mut c_void;
    let status = unsafe { crom_run(component, 0, Some(record_transition), user, null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(asker.join().unwrap(), crom::TRANSITION_OK);
    assert_eq!(work.steps.load(Ordering::SeqCst), 3);
    let seen = code.transitions.lock().unwrap().clone();
    assert_eq!(seen, vec![CROM_TRANSITION_CONFIGURE, CROM_TRANSITION_ACTIVATE, CROM_TRANSITION_ACTIVATE]);
    unsafe {
        crom_activity_destroy(a);
        crom_component_destroy(component);
    }
}

unsafe extern "C" fn rate_of_100(_user: *mut c_void) -> f64 {
    100.0
}

#[test]
fn an_activity_asks_its_rate_and_its_most_from_c() {
    let t = TestDir::new();
    let component = t.component("robot");
    let book = Book::default();
    book.stop_after.store(3, Ordering::SeqCst);
    // Its rate asked when its component becomes active; its schedule, the most often.
    let mut given = stage(&book, &[]);
    given.rate = Some(rate_of_100);
    let a = activity(component, "asked", 1, &given);
    let status = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(book.steps.load(Ordering::SeqCst), 3);
    // The most often it runs for what wakes it, asked the same way.
    let mut most = stage(&Book::default(), &[]);
    most.at_most_rate = Some(rate_of_100);
    let b = activity(component, "most", 1, &most);
    unsafe {
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_component_destroy(component);
    }
}

#[test]
fn turns_hand_the_steps_of_two_activities_and_the_life_cycle_to_whoever_takes_them() {
    // 1.12, D-161: as Node does it. Two activities of a component starting unconfigured, and
    // its transitions, answered from this thread; the run in another.
    let t = TestDir::new();
    let component = t.component("node");
    let book = Book::default();
    let mut turns = null_mut();
    assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
    let (fast, slow, schedule, slower) = (c("fast"), c("slow"), every_ms(2), every_ms(5));
    let (mut a, mut b) = (null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_activity_create(component, fast.as_ptr(), &schedule, null(), &mut a), CROM_OK);
        assert_eq!(crom_activity_create(component, slow.as_ptr(), &slower, null(), &mut b), CROM_OK);
        let mut given = stage(&book, &[]);
        given.step = None;
        assert_eq!(crom_activity_take_turns(a, &given, turns, 1), CROM_OK, "{}", last_error());
        assert_eq!(crom_activity_take_turns(b, &given, turns, 2), CROM_OK);
        assert_ne!(crom_activity_take_turns(a, &given, turns, 1), CROM_OK, "given once");
        assert_eq!(crom_component_take_turns(component, turns, 9), CROM_OK);
        assert_eq!(crom_component_start_in(component, CROM_STATE_UNCONFIGURED), CROM_OK);
    }
    let address = component as usize;
    let run = std::thread::spawn(move || unsafe {
        crom_run(address as *mut crom_component_t, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0)
    });
    let (mut steps, mut transitions, mut asked_stop) = ([0u32; 3], Vec::new(), false);
    let span = c("work");
    let until = std::time::Instant::now() + TURNS_WITHIN;
    loop {
        let (id, tick) = next_turn(turns, until);
        match tick.kind {
            CROM_TICK_TRANSITION => {
                assert_eq!(id, 9);
                transitions.push(tick.stop);
                assert_eq!(unsafe { crom_turns_done(turns, id, true, false) }, CROM_OK);
            }
            CROM_TICK_STEP => {
                steps[id as usize] += 1;
                assert!(tick.cycle >= 1);
                assert_eq!(unsafe { crom_turns_trace(turns, id, span.as_ptr(), 1, 2) }, CROM_OK);
                // The fast one stops the run after 20 of its steps.
                let stop = id == 1 && steps[1] >= 20 && !asked_stop;
                asked_stop |= stop;
                assert_eq!(unsafe { crom_turns_done(turns, id, true, stop) }, CROM_OK);
                assert_eq!(unsafe { crom_turns_done(turns, id, true, false) }, CROM_ERR_ARGUMENT, "answered once");
            }
            CROM_TICK_REST => {
                if run.is_finished() {
                    break;
                }
            }
            other => panic!("turn {other}"),
        }
    }
    assert_eq!(run.join().unwrap(), CROM_OK, "{}", last_error());
    assert!(steps[1] >= 20 && steps[2] >= 1, "{steps:?}");
    // Configure and activate on the way up; deactivate, clean up and shut down on the way out.
    assert_eq!(&transitions[..2], &[CROM_TRANSITION_CONFIGURE, CROM_TRANSITION_ACTIVATE], "{transitions:?}");
    unsafe {
        assert_eq!(crom_turns_done(turns, 1, true, false), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_trace(turns, 1, span.as_ptr(), 1, 2), CROM_ERR_ARGUMENT, "only in a step");
        assert_eq!(crom_turns_end(turns), CROM_OK);
        let (mut id, mut tick) = (5u64, crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() });
        assert_eq!(crom_turns_next(turns, 0, &mut id, &mut tick, null_mut()), CROM_OK);
        assert_eq!((id, tick.kind), (0, CROM_TICK_STOP));
        // Over: even with no limit to the wait it says so at once.
        assert_eq!(crom_turns_next(turns, CROM_WAIT_FOREVER, &mut id, &mut tick, null_mut()), CROM_OK);
        assert_eq!(tick.kind, CROM_TICK_STOP);
        assert_eq!(crom_turns_next(null(), 0, &mut id, &mut tick, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_next(turns, 0, null_mut(), &mut tick, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_next(turns, 0, &mut id, null_mut(), null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_next(turns, -5, &mut id, &mut tick, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_done(null(), 1, true, false), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_trace(turns, 1, null(), 1, 2), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_end(null()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_create(null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_activity_take_turns(a, null(), turns, 1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_take_turns(component, null(), 1), CROM_ERR_ARGUMENT);
        crom_turns_destroy(turns);
        crom_turns_destroy(null_mut());
        crom_activity_destroy(a);
        crom_activity_destroy(b);
        crom_component_destroy(component);
    }
}

// How long a run through turns in these tests may take: past it, it is a failure, not a wait
// for ever (D-168).
const TURNS_WITHIN: std::time::Duration = std::time::Duration::from_secs(60);

// The next turn, waiting at most one second at a time and failing past `until`.
fn next_turn(turns: *mut crom_turns_t, until: std::time::Instant) -> (u64, crom_tick_t) {
    assert!(std::time::Instant::now() < until, "the turns did not end in time");
    let (mut id, mut tick) = (0u64, crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() });
    assert_eq!(unsafe { crom_turns_next(turns, 1_000_000_000, &mut id, &mut tick, null_mut()) }, CROM_OK);
    (id, tick)
}

// Takes a text the library gave (`char **error`), freeing it.
fn told_text(error: *mut c_char) -> String {
    if error.is_null() {
        return String::new();
    }
    let text = unsafe { CStr::from_ptr(error) }.to_string_lossy().into_owned();
    unsafe { crom_string_free(error.cast()) };
    text
}

#[test]
fn a_step_made_through_turns_writes_its_outputs_and_fails_with_its_reason() {
    // 1.12: the output of the activity is written by whoever makes the step, while its thread
    // waits; a failure with a reason ends the run with it, said through crom_turns_run.
    let t = TestDir::new();
    let component = t.component("writer");
    let (topic, ty) = (c("/written"), c(TYPE));
    let mut out = null_mut();
    assert_eq!(unsafe { crom_connect_out(component, topic.as_ptr(), ty.as_ptr(), null(), &mut out) }, CROM_OK);
    let mut turns = null_mut();
    assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
    let (name, schedule) = (c("write"), every_ms(2));
    let mut act = null_mut();
    let book = Book::default();
    let ports = [crom_port_t { kind: CROM_PORT_OUT, handle: out.cast() }];
    unsafe {
        assert_eq!(crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut act), CROM_OK);
        let mut given = stage(&book, &ports);
        given.step = None;
        assert_eq!(crom_activity_take_turns(act, &given, turns, 1), CROM_OK, "{}", last_error());
    }
    // Owned by the activity: from here, before the run, still writable (it does not run).
    let text = b"\x00\x01\x00\x00\x02\x00\x00\x00x\x00";
    let (t_addr, c_addr) = (turns as usize, component as usize);
    let run = std::thread::spawn(move || {
        let mut error = null_mut();
        let components = [c_addr as *mut crom_component_t];
        let status =
            unsafe { crom_turns_run(t_addr as *const crom_turns_t, components.as_ptr(), 1, null_mut(), 0, &mut error) };
        (status, told_text(error))
    });
    let mut written = 0;
    let until = std::time::Instant::now() + TURNS_WITHIN;
    loop {
        let (id, tick) = next_turn(turns, until);
        match tick.kind {
            CROM_TICK_STEP if written < 3 => {
                assert_eq!(
                    unsafe { crom_out_set(out, text.as_ptr(), text.len(), null_mut()) },
                    CROM_OK,
                    "{}",
                    last_error()
                );
                written += 1;
                assert_eq!(unsafe { crom_turns_done(turns, id, true, false) }, CROM_OK);
            }
            CROM_TICK_STEP => {
                let why = c("the camera is gone");
                assert_eq!(unsafe { crom_turns_fail(turns, id, why.as_ptr()) }, CROM_OK);
                // Answered already: refused, as such, or as over if the failure ended the run
                // first (crom.h: CROM_ERR_CLOSED once the turns are over).
                let again = unsafe { crom_turns_fail(turns, id, why.as_ptr()) };
                assert!(again == CROM_ERR_ARGUMENT || again == CROM_ERR_CLOSED, "answered: {again}");
            }
            CROM_TICK_STOP => break,
            CROM_TICK_REST => {}
            other => panic!("turn {other}"),
        }
    }
    let (status, said) = run.join().unwrap();
    assert_ne!(status, CROM_OK);
    assert!(said.contains("the camera is gone"), "{said}");
    // Outside a step of its run (the run is over, nothing lent): writable again.
    assert_eq!(unsafe { crom_out_set(out, text.as_ptr(), text.len(), null_mut()) }, CROM_OK);
    unsafe {
        assert_eq!(crom_turns_fail(null(), 1, c("x").as_ptr()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_fail(turns, 1, null()), CROM_ERR_ARGUMENT);
        let mut error = null_mut();
        assert_eq!(crom_turns_run(null(), null(), 0, null_mut(), 0, &mut error), CROM_ERR_ARGUMENT);
        assert!(told_text(error).contains("turns"));
        crom_turns_destroy(turns);
        crom_activity_destroy(act);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

#[test]
fn code_for_a_transition_that_fails_through_turns_ends_the_run_with_its_reason() {
    let t = TestDir::new();
    let component = t.component("late");
    let mut turns = null_mut();
    assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
    let (name, schedule) = (c("work"), every_ms(5));
    let mut act = null_mut();
    let book = Book::default();
    unsafe {
        assert_eq!(crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut act), CROM_OK);
        let mut given = stage(&book, &[]);
        given.step = None;
        assert_eq!(crom_activity_take_turns(act, &given, turns, 1), CROM_OK);
        // Starting active (the default): the run configures it first, and its code fails.
        assert_eq!(crom_component_take_turns(component, turns, 2), CROM_OK);
    }
    let (t_addr, c_addr) = (turns as usize, component as usize);
    let run = std::thread::spawn(move || {
        let mut error = null_mut();
        let components = [c_addr as *mut crom_component_t];
        let status =
            unsafe { crom_turns_run(t_addr as *const crom_turns_t, components.as_ptr(), 1, null_mut(), 0, &mut error) };
        (status, told_text(error))
    });
    let mut steps = 0;
    let until = std::time::Instant::now() + TURNS_WITHIN;
    loop {
        let (id, tick) = next_turn(turns, until);
        match tick.kind {
            CROM_TICK_TRANSITION if tick.stop == CROM_TRANSITION_CONFIGURE => {
                let why = c("no calibration file");
                assert_eq!(unsafe { crom_turns_fail(turns, id, why.as_ptr()) }, CROM_OK);
            }
            CROM_TICK_TRANSITION => assert_eq!(unsafe { crom_turns_done(turns, id, true, false) }, CROM_OK),
            CROM_TICK_STEP => {
                steps += 1;
                assert_eq!(unsafe { crom_turns_done(turns, id, true, false) }, CROM_OK);
            }
            CROM_TICK_STOP => break,
            CROM_TICK_REST => {}
            other => panic!("turn {other}"),
        }
    }
    let (status, said) = run.join().unwrap();
    assert_ne!(status, CROM_OK, "{said}");
    assert!(said.contains("no calibration file"), "{said}");
    assert_eq!(steps, 0, "never configured, never active");
    unsafe {
        crom_turns_destroy(turns);
        crom_activity_destroy(act);
        crom_component_destroy(component);
    }
}

#[test]
fn a_step_that_fails_through_turns_with_no_reason_is_said_to_have_failed() {
    let t = TestDir::new();
    let component = t.component("quiet");
    let mut turns = null_mut();
    assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
    let (name, schedule) = (c("work"), every_ms(2));
    let (mut act, book) = (null_mut(), Book::default());
    unsafe {
        assert_eq!(crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut act), CROM_OK);
        let mut given = stage(&book, &[]);
        given.step = None;
        assert_eq!(crom_activity_take_turns(act, &given, turns, 1), CROM_OK);
    }
    let (t_addr, c_addr) = (turns as usize, component as usize);
    let run = std::thread::spawn(move || {
        let mut error = null_mut();
        let components = [c_addr as *mut crom_component_t];
        let status =
            unsafe { crom_turns_run(t_addr as *const crom_turns_t, components.as_ptr(), 1, null_mut(), 0, &mut error) };
        (status, told_text(error))
    });
    let until = std::time::Instant::now() + TURNS_WITHIN;
    loop {
        let (id, tick) = next_turn(turns, until);
        match tick.kind {
            CROM_TICK_STEP => assert_eq!(unsafe { crom_turns_fail(turns, id, c("").as_ptr()) }, CROM_OK),
            CROM_TICK_STOP => break,
            _ => {}
        }
    }
    let (status, said) = run.join().unwrap();
    assert_ne!(status, CROM_OK);
    assert!(said.contains("it failed"), "{said}");
    unsafe {
        crom_turns_destroy(turns);
        crom_activity_destroy(act);
        crom_component_destroy(component);
    }
}

unsafe extern "C" fn half_paint(user: *mut c_void) {
    let sharing = unsafe { &*(user as *const Sharing) };
    sharing.cells.fetch_add(1, Ordering::SeqCst);
    // An exception in the code of a binding: caught, and the state said poisoned.
    let guarded = sharing.guarded.load(Ordering::SeqCst) as *const crom_guarded_t;
    sharing.statuses.lock().unwrap().push(unsafe { crom_guarded_poison(guarded) });
}

// Code that did not finish poisons the state (1.14, D-168): every use is refused until it
// is recovered; poisoning from outside its body is refused.
#[test]
fn a_guarded_state_left_half_done_is_poisoned_until_recovered() {
    let (name, mut guarded) = (c("poisoned"), null_mut());
    assert_eq!(unsafe { crom_guarded_create(name.as_ptr(), &mut guarded) }, CROM_OK);
    let shared = sharing(0);
    shared.guarded.store(guarded as u64, Ordering::SeqCst);
    let user = &shared as *const Sharing as *mut c_void;
    assert_eq!(unsafe { crom_guarded_poison(guarded) }, CROM_ERR_ACTIVITY, "from outside its body");
    assert_eq!(unsafe { crom_guarded_with(guarded, Some(half_paint), user) }, CROM_OK);
    assert_eq!(*shared.statuses.lock().unwrap(), [CROM_OK]);
    assert_eq!(unsafe { crom_guarded_with(guarded, Some(paint), user) }, CROM_ERR_POISONED);
    assert_eq!(shared.cells.load(Ordering::SeqCst), 1, "a poisoned state is not reached");
    assert_eq!(unsafe { crom_guarded_recover(guarded, None, user) }, CROM_ERR_ARGUMENT);
    // A recover whose body does not finish leaves it poisoned.
    assert_eq!(unsafe { crom_guarded_recover(guarded, Some(half_paint), user) }, CROM_OK);
    assert_eq!(unsafe { crom_guarded_with(guarded, Some(paint), user) }, CROM_ERR_POISONED);
    shared.cells.store(1, Ordering::SeqCst);
    assert_eq!(unsafe { crom_guarded_recover(guarded, Some(paint), user) }, CROM_OK);
    assert_eq!(shared.cells.load(Ordering::SeqCst), 2, "recover reaches it as it was left");
    assert_eq!(unsafe { crom_guarded_with(guarded, Some(paint), user) }, CROM_OK);
    assert_eq!(shared.cells.load(Ordering::SeqCst), 3);
    unsafe { crom_guarded_destroy(guarded) };
}

// D-174: a component that runs in one way declares its schedule from C: an activity with its
// name, kept until a run takes it, refused next to other activities.
#[test]
fn a_component_declares_its_schedule_from_c() {
    let t = TestDir::new();
    let component = t.component("talker");
    let book = Book::default();
    book.stop_after.store(4, Ordering::SeqCst);
    let schedule = every_ms(2);
    let mut own = null_mut();
    let status = unsafe { crom_component_schedule(component, &schedule, &stage(&book, &[]), &mut own) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    // Twice: said at once.
    let mut again = null_mut();
    let twice = unsafe { crom_component_schedule(component, &schedule, &stage(&book, &[]), &mut again) };
    assert_eq!(twice, CROM_ERR_ARGUMENT, "{}", last_error());
    assert!(last_error().contains("already has a schedule"), "{}", last_error());
    // No component, no schedule or nowhere to put it: refused.
    let none = unsafe { crom_component_schedule(null_mut(), &schedule, null(), &mut again) };
    assert_eq!(none, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_component_schedule(component, null(), null(), &mut again) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_component_schedule(component, &schedule, null(), null_mut()) }, CROM_ERR_ARGUMENT);
    let mut reports = [crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() }; 1];
    let status =
        unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, reports.as_mut_ptr(), reports.len()) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!((reports[0].stop, reports[0].steps), (CROM_STOP_STEP, 4));
    unsafe { crom_activity_destroy(own) };
    // Its schedule given its step later, next to an activity: the run refuses both.
    let mut later = null_mut();
    assert_eq!(unsafe { crom_component_schedule(component, &schedule, null(), &mut later) }, CROM_OK);
    assert_eq!(unsafe { crom_activity_set_step(later, &stage(&book, &[])) }, CROM_OK);
    let other = activity(component, "report", 2, &stage(&book, &[]));
    let both = unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    assert_eq!(both, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("one more activity"), "{}", last_error());
    unsafe {
        crom_activity_destroy(later);
        crom_activity_destroy(other);
        crom_component_destroy(component);
    }
}

// Every run of crom_turns_run makes its components run and ends its turns: a run that never
// ran left crom_turns_next waiting for ever (the hang of the TypeScript suite, 2026-12-25).
// CROM_TURNS_RUNS sets how many (200 by default).
#[test]
fn every_run_through_turns_runs_and_ends_its_turns() {
    let n: usize = std::env::var("CROM_TURNS_RUNS").ok().and_then(|s| s.parse().ok()).unwrap_or(200);
    let t = TestDir::new();
    let mut lost = 0;
    for i in 0..n {
        let component = t.component(&format!("q{i}"));
        let mut turns = null_mut();
        assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
        let (name, schedule) = (c("work"), every_ms(1));
        let (mut act, book) = (null_mut(), Book::default());
        unsafe {
            assert_eq!(crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut act), CROM_OK);
            let mut given = stage(&book, &[]);
            given.step = None;
            assert_eq!(crom_activity_take_turns(act, &given, turns, 1), CROM_OK);
        }
        let (t_addr, c_addr) = (turns as usize, component as usize);
        let run = std::thread::spawn(move || {
            let mut error = null_mut();
            let components = [c_addr as *mut crom_component_t];
            let status = unsafe {
                crom_turns_run(t_addr as *const crom_turns_t, components.as_ptr(), 1, null_mut(), 0, &mut error)
            };
            (status, told_text(error))
        });
        let until = std::time::Instant::now() + TURNS_WITHIN;
        loop {
            let (id, tick) = next_turn(turns, until);
            match tick.kind {
                CROM_TICK_STEP => assert_eq!(unsafe { crom_turns_done(turns, id, true, true) }, CROM_OK),
                CROM_TICK_STOP => break,
                // Over and its turns not ended: counted, and ended so the test goes on.
                _ if run.is_finished() => {
                    lost += 1;
                    unsafe { crom_turns_end(turns) };
                }
                _ => {}
            }
        }
        let (status, said) = run.join().unwrap();
        assert_eq!(status, CROM_OK, "run {i}: {said}");
        unsafe {
            crom_turns_destroy(turns);
            crom_activity_destroy(act);
            crom_component_destroy(component);
        }
    }
    assert_eq!(lost, 0, "{lost} of {n} runs left their turns waiting");
}

// What a declared schedule saw of itself: when each cycle was due (monotonic ns), the pages of
// status of its domain in each step, and its transitions.
struct Declared {
    status: PathBuf,
    due: Mutex<Vec<u64>>,
    pages: Mutex<Vec<usize>>,
    transitions: Mutex<Vec<(i32, std::thread::ThreadId)>>,
    threads: Mutex<Vec<std::thread::ThreadId>>,
}

unsafe extern "C" fn due_step(user: *mut c_void, step: *mut crom_step_t, tick: *const crom_tick_t) -> crom_status_t {
    let seen = unsafe { &*(user as *const Declared) };
    let tick = unsafe { &*tick };
    let due = crom_shm::monotonic_now_ns() - tick.late_ns as u64;
    seen.due.lock().unwrap().push(due);
    let pages = std::fs::read_dir(&seen.status).unwrap().flatten().filter(|e| e.path().extension().is_some()).count();
    seen.pages.lock().unwrap().push(pages);
    seen.threads.lock().unwrap().push(std::thread::current().id());
    if tick.cycle >= 10 {
        assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    }
    CROM_OK
}

unsafe extern "C" fn declared_transition(user: *mut c_void, transition: i32) -> bool {
    let seen = unsafe { &*(user as *const Declared) };
    seen.transitions.lock().unwrap().push((transition, std::thread::current().id()));
    true
}

// D-174: from C too, a declared schedule is one cycle, its component's, which makes its
// transitions between its steps; alone in its run it keeps its place in an order.
#[test]
fn a_declared_schedule_from_c_is_one_cycle_that_keeps_its_place_in_an_order() {
    let t = TestDir::new();
    // An order of one place, at +7 ms of 20 ms, written as `crom schedule set` writes it.
    std::fs::create_dir_all(&t.0).unwrap();
    std::fs::write(t.0.join(".schedule"), "crom-schedule\t1\norder\tc\t0\t/talker\t20000000\t7000000\n").unwrap();
    let component = t.component("talker");
    let seen = Declared {
        status: t.0.join("status"),
        due: Mutex::default(),
        pages: Mutex::default(),
        transitions: Mutex::default(),
        threads: Mutex::default(),
    };
    let user = &seen as *const Declared as *mut c_void;
    assert_eq!(unsafe { crom_component_on_transition(component, Some(declared_transition), user) }, CROM_OK);
    let book = Book::default();
    let mut given = stage(&book, &[]);
    given.step = Some(due_step);
    given.user = user;
    let (schedule, mut own) = (every_ms(50), null_mut());
    assert_eq!(unsafe { crom_component_schedule(component, &schedule, &given, &mut own) }, CROM_OK, "{}", last_error());
    // Half a period away from its place when it starts.
    let p = 20_000_000u64;
    let past = |at: u64| (at + p - 7_000_000) % p;
    std::thread::sleep(std::time::Duration::from_nanos((p / 2 + p - past(crom_shm::monotonic_now_ns())) % p));
    let mut reports = [crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() }; 1];
    let status =
        unsafe { crom_run(component, 0, None, null_mut(), null(), 0, null(), 0, reports.as_mut_ptr(), reports.len()) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(reports[0].steps, 10);
    // Each cycle due at its place, give or take the time between its start and its step.
    let off: Vec<u64> = seen.due.lock().unwrap().iter().map(|d| past(*d)).collect();
    assert!(off.iter().all(|d| *d < 1_000_000 || *d > p - 1_000_000), "{off:?}");
    // One page while it ran: the component's, no cycle that only drives it.
    assert!(seen.pages.lock().unwrap().iter().all(|n| *n == 1), "{:?}", seen.pages.lock().unwrap());
    // Its transitions made by its own cycle, in the thread of its steps.
    let steps = seen.threads.lock().unwrap();
    let made = seen.transitions.lock().unwrap();
    assert_eq!(made.iter().map(|(t, _)| *t).collect::<Vec<_>>(), [CROM_TRANSITION_CONFIGURE, CROM_TRANSITION_ACTIVATE]);
    assert!(made.iter().all(|(_, id)| *id == steps[0]), "{made:?}");
    unsafe {
        crom_activity_destroy(own);
        crom_component_destroy(component);
    }
}

// A caller that must never wait inside a call (Node): the run started with crom_turns_start,
// its turns rung on the socket of crom_turns_watch and taken with a timeout of 0, its end
// joined at once; an answer after the end says CROM_ERR_CLOSED; the socket is given once.
#[test]
fn turns_are_rung_on_a_socket_and_taken_without_waiting() {
    use std::io::Read;
    use std::os::fd::FromRawFd;
    let t = TestDir::new();
    let component = t.component("rung");
    let mut turns = null_mut();
    assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
    let (name, schedule) = (c("work"), every_ms(2));
    let (mut act, book) = (null_mut(), Book::default());
    let mut fd = -1;
    unsafe {
        assert_eq!(crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut act), CROM_OK);
        let mut given = stage(&book, &[]);
        given.step = None;
        assert_eq!(crom_activity_take_turns(act, &given, turns, 1), CROM_OK);
        assert_eq!(crom_turns_watch(turns, &mut fd), CROM_OK);
        let mut again = -1;
        assert_eq!(crom_turns_watch(turns, &mut again), CROM_ERR_ARGUMENT, "given once");
        assert_eq!(crom_turns_join(turns, null_mut()), CROM_ERR_ARGUMENT, "nothing started");
    }
    // SAFETY: the socket was given to this test, which owns it from now on.
    let mut heard = unsafe { std::os::unix::net::UnixStream::from_raw_fd(fd) };
    heard.set_nonblocking(false).unwrap();
    heard.set_read_timeout(Some(TURNS_WITHIN)).unwrap();
    let components = [component];
    unsafe {
        assert_eq!(crom_turns_start(turns, components.as_ptr(), 1, null_mut(), 0), CROM_OK);
        assert_eq!(crom_turns_start(turns, components.as_ptr(), 1, null_mut(), 0), CROM_ERR_ARGUMENT, "one run");
    }
    let (mut steps, mut buf) = (0, [0u8; 64]);
    let mut last = None;
    'run: loop {
        assert!(heard.read(&mut buf).unwrap() > 0, "rung");
        loop {
            let (mut id, mut tick) =
                (0, crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() });
            let t0 = std::time::Instant::now();
            assert_eq!(unsafe { crom_turns_next(turns, 0, &mut id, &mut tick, null_mut()) }, CROM_OK);
            assert!(t0.elapsed() < std::time::Duration::from_millis(500), "a timeout of 0 never waits");
            match tick.kind {
                CROM_TICK_STEP => {
                    steps += 1;
                    last = Some(id);
                    assert_eq!(unsafe { crom_turns_done(turns, id, true, steps == 5) }, CROM_OK);
                }
                CROM_TICK_STOP => break 'run,
                CROM_TICK_REST => break,
                other => panic!("turn {other}"),
            }
        }
    }
    let mut error = null_mut();
    assert_eq!(unsafe { crom_turns_join(turns, &mut error) }, CROM_OK, "{}", told_text(error));
    assert_eq!(steps, 5);
    unsafe {
        assert_eq!(crom_turns_done(turns, last.unwrap(), true, false), CROM_ERR_CLOSED, "the run is over");
        crom_turns_destroy(turns);
        crom_activity_destroy(act);
        crom_component_destroy(component);
    }
}

// D-162 "an activity too": an activity with no clock wakes on the data of an input it does
// not own (crom_activity_on_new_data_of), which stays the program's to read; refused once the
// activity has its step, and for a null handle.
#[test]
fn an_activity_wakes_on_the_data_of_an_input_it_does_not_own() {
    let t = TestDir::new();
    let (writer, listener) = (t.component("writer"), t.component("watcher"));
    let (ty, news) = (c(TYPE), c("/news"));
    let (mut out, mut input) = (null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_connect_out(writer, news.as_ptr(), ty.as_ptr(), null(), &mut out), CROM_OK);
        assert_eq!(crom_connect_in(listener, news.as_ptr(), ty.as_ptr(), null(), &mut input), CROM_OK);
    }
    let book = Book::default();
    book.stop_after.store(3, Ordering::SeqCst);
    let mut schedule = every_ms(1000);
    schedule.run_flags = CROM_RUN_WITHOUT_CLOCK;
    let (name, mut made) = (c("sense"), null_mut());
    let watched = [input as *const crom_in_t];
    unsafe {
        assert_eq!(crom_activity_create(listener, name.as_ptr(), &schedule, null(), &mut made), CROM_OK);
        assert_eq!(crom_activity_on_new_data_of(made, watched.as_ptr(), 1), CROM_OK, "{}", last_error());
        assert_eq!(crom_activity_on_new_data_of(null_mut(), watched.as_ptr(), 1), CROM_ERR_ARGUMENT);
        assert_eq!(crom_activity_set_step(made, &stage(&book, &[])), CROM_OK, "{}", last_error());
        assert_ne!(crom_activity_on_new_data_of(made, watched.as_ptr(), 1), CROM_OK, "after its step");
    }
    let o = out as usize;
    let done = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let over = done.clone();
    let publisher = std::thread::spawn(move || {
        let text = b"\x00\x01\x00\x00\x02\x00\x00\x00x\x00";
        while !over.load(Ordering::SeqCst) {
            std::thread::sleep(std::time::Duration::from_millis(20));
            assert_eq!(unsafe { crom_out_set(o as *mut crom_out_t, text.as_ptr(), text.len(), null_mut()) }, CROM_OK);
        }
    });
    let started = std::time::Instant::now();
    let status = unsafe { crom_run(listener, 0, None, null_mut(), null(), 0, null(), 0, null_mut(), 0) };
    done.store(true, Ordering::SeqCst);
    publisher.join().unwrap();
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(book.steps.load(Ordering::SeqCst), 3);
    assert!(started.elapsed() < std::time::Duration::from_secs(3), "woken by data: {:?}", started.elapsed());
    // Not its own: the program reads it as before.
    let mut updated = false;
    assert_eq!(unsafe { crom_in_updated(input, &mut updated) }, CROM_OK);
    unsafe {
        crom_out_destroy(out);
        crom_activity_destroy(made);
        crom_in_destroy(input);
        crom_component_destroy(listener);
        crom_component_destroy(writer);
    }
}

// Turns that ended refuse a run; turns destroyed with a run started and not joined end it and
// wait for it; an answer to an id with no turn, while the run goes on, is an argument error.
#[test]
fn turns_refuse_a_late_run_and_destroying_them_ends_the_one_they_have() {
    let t = TestDir::new();
    let component = t.component("ended");
    let mut turns = null_mut();
    assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
    let components = [component];
    unsafe {
        assert_eq!(crom_turns_end(turns), CROM_OK);
        assert_eq!(crom_turns_start(turns, components.as_ptr(), 1, null_mut(), 0), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_start(null(), components.as_ptr(), 1, null_mut(), 0), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_join(null(), null_mut()), CROM_ERR_ARGUMENT);
        let mut fd = 0;
        assert_eq!(crom_turns_watch(null(), &mut fd), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_watch(turns, null_mut()), CROM_ERR_ARGUMENT);
        crom_turns_destroy(turns);
    }
    let mut turns = null_mut();
    assert_eq!(unsafe { crom_turns_create(&mut turns) }, CROM_OK);
    let (name, schedule) = (c("work"), every_ms(2));
    let (mut act, book) = (null_mut(), Book::default());
    unsafe {
        assert_eq!(crom_activity_create(component, name.as_ptr(), &schedule, null(), &mut act), CROM_OK);
        let mut given = stage(&book, &[]);
        given.step = None;
        assert_eq!(crom_activity_take_turns(act, &given, turns, 1), CROM_OK);
        assert_eq!(crom_turns_start(turns, components.as_ptr(), 1, null_mut(), 0), CROM_OK);
        // No turn taken by 7: while the run goes on, that is an error of the caller.
        assert_eq!(crom_turns_done(turns, 7, true, false), CROM_ERR_ARGUMENT);
        assert_eq!(crom_turns_fail(turns, 7, c("x").as_ptr()), CROM_ERR_ARGUMENT);
        // Nobody takes its turns: destroying them ends the run, which is waited for.
        let t0 = std::time::Instant::now();
        crom_turns_destroy(turns);
        assert!(t0.elapsed() < TURNS_WITHIN, "the run ended with its turns");
        crom_activity_destroy(act);
        crom_component_destroy(component);
    }
}

// Waits off the caller's threads (1.14): fifty waits on inputs at once each end at their own
// deadline (none queued behind another), one with no deadline ends when data comes, and each
// end is rung on the socket and taken without waiting; what cannot be a wait is refused.
#[test]
fn waits_run_each_in_a_thread_of_their_own_and_are_rung_when_they_end() {
    use std::io::Read;
    use std::os::fd::FromRawFd;
    let t = TestDir::new();
    let (writer, reader) = (t.component("w_writer"), t.component("w_reader"));
    let ty = c(TYPE);
    let (mut waits, mut fd) = (null_mut(), -1);
    assert_eq!(unsafe { crom_waits_create(&mut waits, &mut fd) }, CROM_OK);
    // SAFETY: the socket was given to this test.
    let mut heard = unsafe { std::os::unix::net::UnixStream::from_raw_fd(fd) };
    heard.set_nonblocking(false).unwrap();
    heard.set_read_timeout(Some(std::time::Duration::from_secs(10))).unwrap();
    let mut inputs = Vec::new();
    let mut deadlines = std::collections::HashMap::new();
    let t0 = std::time::Instant::now();
    for i in 0..50 {
        let topic = c(&format!("/silent{i}"));
        let mut input = null_mut();
        assert_eq!(unsafe { crom_connect_in(reader, topic.as_ptr(), ty.as_ptr(), null(), &mut input) }, CROM_OK);
        let ms = 300 + 20 * (i % 5);
        let mut token = 0;
        let started =
            unsafe { crom_wait_start(waits, CROM_WAIT_IN, input.cast(), ms * 1_000_000, null(), 0, &mut token) };
        assert_eq!(started, CROM_OK, "{}", last_error());
        deadlines.insert(token, ms);
        inputs.push(input);
    }
    // One with no deadline, on a topic that gets data later.
    let news = c("/news_w");
    let (mut input, mut out) = (null_mut(), null_mut());
    let mut forever = 0;
    unsafe {
        assert_eq!(crom_connect_in(reader, news.as_ptr(), ty.as_ptr(), null(), &mut input), CROM_OK);
        assert_eq!(crom_connect_out(writer, news.as_ptr(), ty.as_ptr(), null(), &mut out), CROM_OK);
        assert_eq!(
            crom_wait_start(waits, CROM_WAIT_IN, input.cast(), CROM_WAIT_FOREVER, null(), 0, &mut forever),
            CROM_OK
        );
        let mut refused = 0;
        assert_eq!(crom_wait_start(waits, 42, input.cast(), 0, null(), 0, &mut refused), CROM_ERR_ARGUMENT);
        assert_eq!(crom_wait_start(waits, CROM_WAIT_IN, null_mut(), 0, null(), 0, &mut refused), CROM_ERR_ARGUMENT);
        assert_eq!(crom_wait_start(waits, CROM_WAIT_IN, input.cast(), -5, null(), 0, &mut refused), CROM_ERR_ARGUMENT);
        assert_eq!(crom_wait_start(waits, CROM_WAIT_IN, input.cast(), 0, null(), 3, &mut refused), CROM_ERR_ARGUMENT);
    }
    let (mut ended, mut buf, mut forever_ended) = (0, [0u8; 128], false);
    while ended < 50 {
        assert!(heard.read(&mut buf).unwrap() > 0, "rung");
        loop {
            let (mut token, mut last, mut status, mut code, mut taken) = (0u64, false, -1, -1, false);
            let mut error = null_mut();
            let r = unsafe {
                crom_wait_take(
                    waits,
                    &mut token,
                    &mut last,
                    &mut status,
                    &mut code,
                    null_mut(),
                    null_mut(),
                    null_mut(),
                    null_mut(),
                    null_mut(),
                    &mut error,
                    &mut taken,
                )
            };
            assert_eq!(r, CROM_OK);
            if !taken {
                break;
            }
            assert!(last && status == CROM_OK && code == 0 && error.is_null(), "{token}: nothing came, in time");
            let ms = deadlines.remove(&token).expect("one of the fifty, once");
            let took = t0.elapsed().as_millis() as i64;
            assert!(took >= ms && took < ms + 1500, "{token}: ended at {took} ms, its deadline {ms} ms");
            ended += 1;
        }
    }
    assert!(t0.elapsed() < std::time::Duration::from_secs(3), "together: {:?}", t0.elapsed());
    let mut running = 99;
    assert_eq!(unsafe { crom_waits_running(waits, &mut running) }, CROM_OK);
    assert_eq!(running, 1, "the one with no deadline still waits");
    let text = b"\x00\x01\x00\x00\x02\x00\x00\x00x\x00";
    assert_eq!(unsafe { crom_out_set(out, text.as_ptr(), text.len(), null_mut()) }, CROM_OK);
    while !forever_ended {
        assert!(heard.read(&mut buf).unwrap() > 0, "rung for the data");
        let (mut token, mut code, mut taken) = (0u64, 0, false);
        unsafe {
            crom_wait_take(
                waits,
                &mut token,
                null_mut(),
                null_mut(),
                &mut code,
                null_mut(),
                null_mut(),
                null_mut(),
                null_mut(),
                null_mut(),
                null_mut(),
                &mut taken,
            )
        };
        if taken {
            assert_eq!((token, code), (forever, 1), "ended by its event");
            forever_ended = true;
        }
    }
    unsafe {
        crom_waits_destroy(waits);
        for i in inputs {
            crom_in_destroy(i);
        }
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(reader);
        crom_component_destroy(writer);
    }
}
