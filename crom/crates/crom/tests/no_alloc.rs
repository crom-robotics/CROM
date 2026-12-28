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

//! The data path of a component in steady state does not allocate: reading, writing,
//! the picture of a cycle, its status and its trace.

use crom::{Begin, Component, Cycle, Domain, Message, MessageError, Miss, Options, Realtime, Schedule};
use crom_idl::MemorySource;
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::time::Duration;

thread_local! {
    // Counting is on only for the thread under test, and each thread counts its own.
    static TRACKING: Cell<bool> = const { Cell::new(false) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

struct Counting;

// CROM_ALLOC_BACKTRACE=1 prints where each counted allocation was made.
static BACKTRACES: std::sync::OnceLock<bool> = std::sync::OnceLock::new();

fn note() {
    if TRACKING.try_with(Cell::get).unwrap_or(false) {
        let _ = ALLOCATIONS.try_with(|n| n.set(n.get() + 1));
        if BACKTRACES.get() == Some(&true) {
            TRACKING.with(|t| t.set(false));
            eprintln!("allocation at:\n{}", std::backtrace::Backtrace::force_capture());
            TRACKING.with(|t| t.set(true));
        }
    }
}

// SAFETY: forwards every call to the system allocator unchanged.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        note();
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        note();
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        note();
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

fn allocations_in(body: impl FnOnce()) -> usize {
    BACKTRACES.get_or_init(|| std::env::var_os("CROM_ALLOC_BACKTRACE").is_some());
    let before = ALLOCATIONS.with(Cell::get);
    TRACKING.with(|t| t.set(true));
    body();
    TRACKING.with(|t| t.set(false));
    ALLOCATIONS.with(Cell::get) - before
}

// A message of fixed size, written straight into the buffer it is given.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Reading {
    count: u64,
    value: f64,
}

impl Message for Reading {
    const TYPE: &'static str = "test_msgs/msg/Reading";
    const IN_PLACE: bool = true;

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.resize(20, 0);
        self.encode_into(out).map(|_| ())
    }

    fn encode_into(&self, buf: &mut [u8]) -> Result<usize, MessageError> {
        if let Some(dst) = buf.get_mut(..20) {
            dst[..4].copy_from_slice(&crom::cdr::HEADER_LE);
            dst[4..12].copy_from_slice(&self.count.to_le_bytes());
            dst[12..20].copy_from_slice(&self.value.to_le_bytes());
        }
        Ok(20)
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let field = |o: usize| -> Result<[u8; 8], MessageError> {
            bytes.get(o..o + 8).and_then(|b| b.try_into().ok()).ok_or(MessageError(String::new()))
        };
        Ok(Reading { count: u64::from_le_bytes(field(4)?), value: f64::from_le_bytes(field(12)?) })
    }
}

fn component(dir: &str, name: &str) -> Component<MemorySource> {
    let mut source = MemorySource::new();
    source.insert(Reading::TYPE, "uint64 count\nfloat64 value");
    let domain = Domain::with_dir(7, std::path::Path::new(dir)).unwrap();
    Component::builder(name).domain(domain).interfaces(source).build().unwrap()
}

// Verifies SR-30.
#[test]
fn reading_and_writing_do_not_allocate() {
    let dir = format!("/dev/shm/crom-noalloc-{}-io", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let mut out = c.connect_out::<Reading>("/reading").unwrap();
    let mut other = c.connect_out::<Reading>("/reading").unwrap();
    let mut input = c.connect_in::<Reading>("/reading").unwrap();
    let mut bytes = c.connect_in_bytes("/reading", Reading::TYPE, Options::default()).unwrap();
    // The first round finds the writers and sizes what is reused afterwards.
    let round = |n: u64,
                 out: &mut crom::Out<Reading>,
                 other: &mut crom::Out<Reading>,
                 input: &mut crom::In<Reading>,
                 bytes: &mut crom::BytesIn| {
        out.set(&Reading { count: n, value: 0.5 }).unwrap();
        assert!(input.updated().unwrap());
        assert_eq!(input.get().unwrap().unwrap().count, n);
        assert_eq!(input.get().unwrap().unwrap().count, n);
        assert!(input.get_fresh(Duration::from_secs(60)).unwrap().is_some());
        // This writer publishes twice per round.
        assert_eq!(input.info().unwrap().seq, 2 * n - 1);
        assert!(bytes.take().unwrap().is_some());
        assert!(bytes.latest().unwrap().is_some() && !bytes.updated().unwrap());
        // Two writers at once, and one value from each.
        out.set(&Reading { count: n, value: 1.5 }).unwrap();
        other.set(&Reading { count: n, value: 2.5 }).unwrap();
        let mut sum = 0.0;
        assert_eq!(input.drain(|m, _| sum += m.value).unwrap(), 2);
        assert_eq!(sum, 4.0);
        assert!(input.has_writer() && input.writers() == 2);
    };
    round(1, &mut out, &mut other, &mut input, &mut bytes);
    let allocations = allocations_in(|| {
        for n in 2..=200 {
            round(n, &mut out, &mut other, &mut input, &mut bytes);
        }
    });
    assert_eq!(allocations, 0, "the data path allocated");
    drop((out, other, input, bytes, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies SR-30.
#[test]
fn the_cycles_of_a_component_do_not_allocate() {
    let dir = format!("/dev/shm/crom-noalloc-{}-cycle", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let mut out = c.connect_out::<Reading>("/reading").unwrap();
    let mut input = c.connect_in::<Reading>("/reading").unwrap();
    let mut starving = c.connect_in::<Reading>("/nobody").unwrap();
    input.set_max_age(Some(Duration::from_secs(60)));
    let schedule = Schedule::every(Duration::from_micros(200)).handle_signals(false);
    let mut cycle = Cycle::for_component(&c, schedule).unwrap();
    let mut held = Cycle::for_component_as(&c, "held", schedule).unwrap();
    starving.set_max_age(Some(Duration::from_secs(60)));
    let one = |n: u64,
               cycle: &mut Cycle,
               held: &mut Cycle,
               out: &mut crom::Out<Reading>,
               input: &mut crom::In<Reading>,
               starving: &mut crom::In<Reading>| {
        out.set(&Reading { count: n, value: 0.25 }).unwrap();
        let mut ports = (&mut *input,);
        match cycle.begin(&mut ports).unwrap() {
            Begin::Step(tick) => {
                assert!(tick.cycle >= 1);
                // A stretch with a name that was used before.
                let span = cycle.span("work");
                assert_eq!(ports.0.get().unwrap().unwrap().count, n);
                drop(span);
                cycle.end(&mut ports);
            }
            other => panic!("unexpected {other:?}"),
        }
        // A cycle that is held: its input never had a value.
        assert!(matches!(held.begin(&mut &mut *starving).unwrap(), Begin::Held(_)));
    };
    // The first cycles make the transitions to the starting state and name the stretch.
    one(1, &mut cycle, &mut held, &mut out, &mut input, &mut starving);
    one(2, &mut cycle, &mut held, &mut out, &mut input, &mut starving);
    let allocations = allocations_in(|| {
        for n in 3..=300 {
            one(n, &mut cycle, &mut held, &mut out, &mut input, &mut starving);
        }
    });
    assert_eq!(allocations, 0, "a cycle allocated");
    let report = cycle.report();
    assert_eq!((report.steps, report.held, held.report().held), (300, 0, 300));
    drop((cycle, held, out, input, starving, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// An input that a real-time step reads without having declared it: writers of other topics
// that come and go cost its step nothing, and its own writer is found all the same (D-152).
// Verifies SR-30.
#[test]
fn a_step_does_not_read_the_directory_when_writers_come_and_go() {
    let dir = format!("/dev/shm/crom-noalloc-{}-writers", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let mut out = c.connect_out::<Reading>("/reading").unwrap();
    let mut undeclared = c.connect_in::<Reading>("/reading").unwrap();
    let mut late = c.connect_in::<Reading>("/late").unwrap();
    let mut other = component(&dir, "other");
    let schedule = Schedule::every(Duration::from_millis(1)).realtime(Realtime::IfPermitted).handle_signals(false);
    let mut cycle = Cycle::for_component(&c, schedule).unwrap();
    let mut step = |body: &mut dyn FnMut()| match cycle.begin(&mut ()).unwrap() {
        Begin::Step(_) => {
            body();
            cycle.end(&mut ());
        }
        other => panic!("unexpected {other:?}"),
    };
    out.set(&Reading { count: 0, value: 0.5 }).unwrap();
    for _ in 0..3 {
        step(&mut || assert!(undeclared.get().unwrap().is_some() && late.get().unwrap().is_none()));
    }
    let mut allocations = 0;
    let mut comers = Vec::new();
    for n in 1..=60 {
        // One comes in each cycle, and every third one goes.
        comers.push(other.connect_out::<Reading>(&format!("/comer_{n}")).unwrap());
        if n % 3 == 0 {
            comers.remove(0);
        }
        out.set(&Reading { count: n, value: 0.5 }).unwrap();
        step(&mut || {
            allocations += allocations_in(|| {
                assert_eq!(undeclared.get().unwrap().unwrap().count, n);
                assert!(late.get().unwrap().is_none());
            });
        });
    }
    assert_eq!(allocations, 0, "a step read the directory");
    // Its own writer: found a few cycles later at most.
    let mut writer = other.connect_out::<Reading>("/late").unwrap();
    writer.set(&Reading { count: 7, value: 0.5 }).unwrap();
    let mut seen = None;
    for _ in 0..50 {
        step(&mut || seen = seen.or(late.get().unwrap().map(|r| r.count)));
    }
    assert_eq!(seen, Some(7), "a writer that came was never found");
    // Outside a step it is seen at once.
    drop(writer);
    let mut again = other.connect_out::<Reading>("/late").unwrap();
    again.set(&Reading { count: 8, value: 0.5 }).unwrap();
    assert_eq!(late.get().unwrap().map(|r| r.count), Some(8));
    drop((cycle, out, undeclared, late, comers, again, other, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// Saying that a cycle missed its deadline, or that an input keeps being stale, is done when
// the machine is already struggling: it must not allocate either.
// Verifies SR-30.
#[test]
fn saying_a_missed_deadline_or_a_stale_input_does_not_allocate() {
    let dir = format!("/dev/shm/crom-noalloc-{}-said", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let mut starving = c.connect_in::<Reading>("/nobody").unwrap();
    starving.set_max_age(Some(Duration::from_secs(60)));
    let schedule = Schedule::every(Duration::from_millis(2)).deadline(Duration::from_millis(1));
    let mut late = Cycle::for_component(&c, schedule.handle_signals(false)).unwrap();
    let mut held = Cycle::for_component_as(&c, "held", schedule.on_stale(Miss::Warn, 5).handle_signals(false)).unwrap();
    let step = |slow: bool, late: &mut Cycle, held: &mut Cycle, starving: &mut crom::In<Reading>| {
        match late.begin(&mut ()).unwrap() {
            Begin::Step(_) => {
                if slow {
                    std::thread::sleep(Duration::from_millis(3));
                }
                late.end(&mut ());
            }
            other => panic!("unexpected {other:?}"),
        }
        assert!(matches!(held.begin(&mut &mut *starving).unwrap(), Begin::Held(_)));
    };
    // The first cycles make the transitions to the starting state, on time.
    step(false, &mut late, &mut held, &mut starving);
    step(false, &mut late, &mut held, &mut starving);
    let allocations = allocations_in(|| {
        // Late twice (said once), and held long enough to be said.
        for n in 3..=10 {
            step(n == 4 || n == 6, &mut late, &mut held, &mut starving);
        }
    });
    assert_eq!(allocations, 0, "saying it allocated");
    assert!(late.report().deadline_misses >= 2);
    drop((late, held, starving, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// A step that logs (D-186): a line that fits, one too long for the console (cut), one with a
// NUL and one that is not UTF-8, on the console and on /rosout: nothing allocates.
#[test]
fn a_step_that_logs_does_not_allocate() {
    let dir = format!("/dev/shm/crom-noalloc-{}-log", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut source = MemorySource::new();
    source.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
        "rcl_interfaces/msg/Log",
        "uint8 DEBUG=10\nuint8 INFO=20\nuint8 WARN=30\nuint8 ERROR=40\nuint8 FATAL=50\n\
         builtin_interfaces/Time stamp\nuint8 level\nstring name\nstring msg\nstring file\nstring function\nuint32 line",
    );
    let domain = Domain::with_dir(7, std::path::Path::new(&dir)).unwrap();
    let mut c = Component::builder("node").domain(domain).interfaces(source).build().unwrap();
    let mut log = c.logger();
    assert!(log.publishes());
    let long = "y".repeat(3000);
    let mut cycle = Cycle::for_component(&c, Schedule::every(Duration::from_millis(1)).handle_signals(false)).unwrap();
    let mut step = |n: u32, cycle: &mut Cycle| match cycle.begin(&mut ()).unwrap() {
        Begin::Step(_) => {
            let said = allocations_in(|| {
                log.warn("a line that fits");
                log.error(&long);
                log.info("a NUL\0inside");
                log.log_bytes(crom::Level::Info, b"not \xff UTF-8");
            });
            cycle.end(&mut ());
            said
        }
        other => panic!("unexpected {other:?} at {n}"),
    };
    // The first cycles make the transitions to the starting state and warm /rosout.
    step(1, &mut cycle);
    step(2, &mut cycle);
    let allocations: usize = (3..=50).map(|n| step(n, &mut cycle)).sum();
    assert_eq!(allocations, 0, "a step that logs allocated");
    drop((cycle, log, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// Messages with strings and sequences: once what the input keeps is large enough, reading
// them reuses it (D-47).
// Verifies SR-30.
#[test]
fn reading_messages_with_strings_and_sequences_does_not_allocate() {
    use crom::testing::msg::sensor::{Header, Image, PointCloud2, PointField, Time};
    let dir = format!("/dev/shm/crom-noalloc-{}-strings", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut source = MemorySource::new();
    source
        .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
        .insert("std_msgs/msg/String", "string data")
        .insert(
            "sensor_msgs/msg/Image",
            "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\nuint32 step\nuint8[] data",
        )
        .insert("sensor_msgs/msg/PointField", "string name\nuint32 offset\nuint8 datatype\nuint32 count")
        .insert(
            "sensor_msgs/msg/PointCloud2",
            "std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\nbool is_bigendian\n\
             uint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense",
        );
    let domain = Domain::with_dir(7, std::path::Path::new(&dir)).unwrap();
    let mut c = Component::builder("node").domain(domain).interfaces(source).build().unwrap();
    let mut text_out = c.connect_out::<crom::testing::msg::StdString>("/text").unwrap();
    let mut text_in = c.connect_in::<crom::testing::msg::StdString>("/text").unwrap();
    let mut image_out = c.connect_out::<Image>("/image").unwrap();
    let mut image_in = c.connect_in::<Image>("/image").unwrap();
    let mut cloud_out = c.connect_out::<PointCloud2>("/cloud").unwrap();
    let mut cloud_in = c.connect_in::<PointCloud2>("/cloud").unwrap();
    // Two of each, of different sizes, written in turns: what was read before is reused.
    let texts =
        [crom::testing::msg::StdString::new("short"), crom::testing::msg::StdString::new("a somewhat longer text")];
    let image = |n: u32| Image {
        header: Header { stamp: Time { sec: n as i32, nanosec: 0 }, frame_id: format!("camera_{n}") },
        height: 2 + n,
        width: 3,
        encoding: if n % 2 == 0 { "rgb8".into() } else { "mono16".into() },
        is_bigendian: 0,
        step: 9,
        data: vec![n as u8; 9 * (2 + n as usize)],
    };
    let cloud = |n: u32| PointCloud2 {
        header: Header { stamp: Time::default(), frame_id: "lidar".into() },
        height: 1,
        width: n,
        fields: (0..n).map(|i| PointField::new(&format!("f{i}"), 4 * i, 7)).collect(),
        is_bigendian: false,
        point_step: 4 * n,
        row_step: 4 * n * n,
        data: vec![1; (4 * n * n) as usize],
        is_dense: true,
    };
    let (images, clouds) = ([image(1), image(2)], [cloud(2), cloud(3)]);
    let mut round = |k: usize| {
        text_out.set(&texts[k % 2]).unwrap();
        image_out.set(&images[k % 2]).unwrap();
        cloud_out.set(&clouds[k % 2]).unwrap();
        assert_eq!(text_in.get().unwrap().unwrap(), &texts[k % 2]);
        assert_eq!(image_in.get().unwrap().unwrap(), &images[k % 2]);
        assert_eq!(cloud_in.get().unwrap().unwrap(), &clouds[k % 2]);
    };
    // The first rounds make what is kept, at its largest.
    for k in 0..4 {
        round(k);
    }
    let allocations = allocations_in(|| {
        for k in 4..200 {
            round(k);
        }
    });
    assert_eq!(allocations, 0, "reading allocated");
    drop((text_out, text_in, image_out, image_in, cloud_out, cloud_in, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies SR-30.
#[test]
fn shared_states_and_mailboxes_do_not_allocate_once_warm() {
    let shared = crom::Shared::with_capacity("/state", Reading { count: 0, value: 0.0 }, 64).unwrap();
    let (mut writer, mut reader) = (shared.writer().unwrap(), shared.reader().unwrap());
    let mailbox = crom::Mailbox::with_size("/events", 4, Reading { count: 0, value: 0.0 }, 64).unwrap();
    let (mut sender, mut receiver) = (mailbox.sender(), mailbox.receiver().unwrap());
    // Warm: every buffer and cell has been used once.
    for n in 0..8 {
        writer.write().count = n;
        writer.publish().unwrap();
        reader.get().unwrap();
        sender.send(&Reading { count: n, value: 1.0 }).unwrap();
        receiver.drain(|_| {}).unwrap();
    }
    let mut seen = 0;
    let n = allocations_in(|| {
        for n in 0..1000u64 {
            writer.write().count = n;
            writer.publish().unwrap();
            seen += reader.get().unwrap().map_or(0, |r| r.count);
            sender.send(&Reading { count: n, value: 2.0 }).unwrap();
            receiver.drain(|r| seen += r.count).unwrap();
        }
    });
    assert_eq!(n, 0, "allocations in steady state");
    assert!(seen > 0);
}

#[test]
fn a_guarded_state_does_not_allocate() {
    let guarded = crom::Guarded::new("costmap", [0u8; 64], &[]).unwrap();
    guarded.with(|cells| cells[0] = 1).unwrap();
    let n = allocations_in(|| {
        for n in 0..1000u32 {
            guarded.with(|cells| cells[(n % 64) as usize] += 1).unwrap();
        }
        assert_eq!(guarded.stats().uses, 1001);
    });
    assert_eq!(n, 0, "allocations in with()");
}

// Verifies SR-30.
#[test]
fn waiting_for_data_does_not_allocate() {
    let dir = format!("/dev/shm/crom-noalloc-{}-wait", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "reader");
    let mut input = c.connect_in::<Reading>("/beat").unwrap();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let writer = {
        let (dir, stop) = (dir.clone(), stop.clone());
        std::thread::spawn(move || {
            let mut w = component(&dir, "writer");
            let mut out = w.connect_out::<Reading>("/beat").unwrap();
            let mut n = 0;
            while !stop.load(std::sync::atomic::Ordering::SeqCst) {
                n += 1;
                out.set(&Reading { count: n, value: 0.0 }).unwrap();
                std::thread::sleep(Duration::from_millis(1));
            }
        })
    };
    // The first waits find the writer and size what is reused afterwards.
    for _ in 0..20 {
        assert!(input.wait(Duration::from_secs(5)).unwrap());
        input.get().unwrap();
    }
    // Then, waiting and reading, message after message (with the liveness of the writer looked
    // at now and then, as it is between messages): nothing reserved.
    let allocations = allocations_in(|| {
        for _ in 0..300 {
            assert!(input.wait(Duration::from_secs(5)).unwrap());
            input.get().unwrap();
        }
    });
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    writer.join().unwrap();
    assert_eq!(allocations, 0, "waiting for data allocated");
    drop((input, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// Transforms that arrive, lookups between them, on them and ahead of them, and transforms
// told: a chain of four frames and a branch, once the buffers are full.
#[test]
fn transforms_do_not_allocate_once_warm() {
    let dir = format!("/dev/shm/crom-noalloc-{}-tf", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = tf_component(&dir, "node");
    let mut out = c.tf_broadcaster().unwrap();
    let mut tf = c.tf().unwrap();
    tf.tree_mut().set_cache(Duration::from_millis(200));
    let pose = |x: f64| crom::Transform::from_xy_yaw(x, 0.0, 0.1);
    out.send_static("base_link", "a_laser_with_a_long_name", pose(0.2)).unwrap();
    let mut step = |n: i64| {
        let at = |ms: i64| crom::Time::from_nanoseconds(1_000_000_000 + ms * 1_000_000);
        out.send("map", "odom", at(n * 10), pose(1.0)).unwrap();
        out.send("odom", "base_link", at(n * 10), pose(n as f64 * 0.01)).unwrap();
        tf.update().unwrap();
        assert!(n < 10 || !tf.at("map", "a_laser_with_a_long_name", at(n * 10 - 5)).unwrap().extrapolated);
        assert!(n < 10 || tf.at("/map", "a_laser_with_a_long_name", at(n * 10 + 20)).unwrap().extrapolated);
        assert!(n < 10 || tf.latest("base_link", "map").is_ok());
        assert!(n < 10 || tf.tree().at_through("base_link", at(n * 10), "base_link", at(n * 10 - 30), "map").is_ok());
    };
    (0..100).for_each(&mut step);
    assert_eq!(allocations_in(|| (100..300).for_each(&mut step)), 0);
    let _ = std::fs::remove_dir_all(&dir);
}

// The types of TF, and Reading.
fn tf_component(dir: &str, name: &str) -> Component<MemorySource> {
    let mut source = MemorySource::new();
    source
        .insert(Reading::TYPE, "uint64 count\nfloat64 value")
        .insert("tf2_msgs/msg/TFMessage", "geometry_msgs/TransformStamped[] transforms")
        .insert(
            "geometry_msgs/msg/TransformStamped",
            "std_msgs/Header header\nstring child_frame_id\nTransform transform",
        )
        .insert("geometry_msgs/msg/Transform", "Vector3 translation\nQuaternion rotation")
        .insert("geometry_msgs/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z")
        .insert("geometry_msgs/msg/Quaternion", "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1")
        .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
        .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec");
    let domain = Domain::with_dir(7, std::path::Path::new(dir)).unwrap();
    Component::builder(name).domain(domain).interfaces(source).build().unwrap()
}

fn realtime(period_us: u64) -> Schedule {
    Schedule::every(Duration::from_micros(period_us)).realtime(Realtime::IfPermitted).handle_signals(false)
}

// What EasyNav does each cycle: two real-time cycles share one TF buffer (a view per cycle),
// three writers tell transforms (more than a small sort sorts without a buffer), and each
// cycle sets a typed output and a bytes output in place. Not even between its cycles.
// Verifies SR-30.
#[test]
fn real_time_cycles_with_a_shared_tf_and_outputs_do_not_allocate() {
    let dir = format!("/dev/shm/crom-noalloc-{}-rt-tf", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = tf_component(&dir, "nav");
    let tf = c.tf().unwrap().share();
    // A short past: the buffer is full, at its steady size, within the warm-up.
    tf.with_tree(|tree| tree.set_cache(Duration::from_millis(200)));
    let (mut tf_a, mut tf_b) = (tf.clone(), tf.clone());
    let mut cmd = c.connect_out::<Reading>("/cmd").unwrap();
    let mut raw = c.connect_out_bytes("/raw", Reading::TYPE, Options::default()).unwrap();
    let mut writers: Vec<_> = ["odom", "localizer", "state"].iter().map(|n| tf_component(&dir, n)).collect();
    let mut tellers: Vec<_> = writers.iter_mut().map(|w| w.tf_broadcaster().unwrap()).collect();
    tellers[2].send_static("base_link", "laser", crom::Transform::from_xy_yaw(0.2, 0.0, 0.0)).unwrap();
    let mut chain = Cycle::for_component(&c, realtime(1000)).unwrap();
    let mut planner = Cycle::for_component_as(&c, "planner", realtime(1000)).unwrap();
    let at = |n: i64| crom::Time::from_nanoseconds(1_000_000_000 + n * 1_000_000);
    // Whether the last step found the whole tree, and from which round it must: the writers are
    // taken once the discoverer (no real time) prepared them, however long that takes.
    let (found, measured) = (std::cell::Cell::new(false), std::cell::Cell::new(i64::MAX));
    let mut round = |n: i64, counted: &mut usize| {
        // Ten messages of each writer between two cycles.
        for k in 0..10 {
            let t = n * 10 + k;
            tellers[0]
                .send("odom", "base_link", at(t), crom::Transform::from_xy_yaw(t as f64 * 0.001, 0.0, 0.0))
                .unwrap();
            tellers[1].send("map", "odom", at(t), crom::Transform::from_xy_yaw(1.0, 0.0, 0.0)).unwrap();
            tellers[2].send("base_link", "wheel", at(t), crom::Transform::from_xy_yaw(0.0, 0.1, 0.0)).unwrap();
        }
        let mut step = |cycle: &mut Cycle, tf: &mut crom::SharedTf, counted: &mut usize| {
            *counted += allocations_in(|| {
                let mut ports = (&mut *tf,);
                match cycle.begin(&mut ports).unwrap() {
                    Begin::Step(_) => {
                        let ok = ports.0.view(|v| v.at("map", "laser", at(n * 10)).is_ok());
                        found.set(ok);
                        assert!(n < measured.get() || ok);
                        cmd.set(&Reading { count: n as u64, value: 0.5 }).unwrap();
                        raw.set_with(|buf| Reading { count: n as u64, value: 1.5 }.encode_into(buf)).unwrap();
                        cycle.end(&mut ports);
                    }
                    other => panic!("unexpected {other:?}"),
                }
            });
        };
        step(&mut chain, &mut tf_a, counted);
        step(&mut planner, &mut tf_b, counted);
    };
    // The first cycles prepare real time and fill the buffer to its cache, until every writer
    // was taken (at least 100, at most 10 s).
    let (mut warm, mut n, start) = (0, 0, std::time::Instant::now());
    while n < 100 || !found.get() {
        assert!(start.elapsed() < Duration::from_secs(10), "the writers of TF were never taken");
        round(n, &mut warm);
        n += 1;
    }
    measured.set(n);
    let mut counted = 0;
    (n..n + 200).for_each(|n| round(n, &mut counted));
    assert_eq!(counted, 0, "real-time cycles with TF allocated (warm-up: {warm})");
    drop((chain, planner, tf_a, tf_b, tf, cmd, raw, tellers, writers, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// Runs `body` as the step of one real-time cycle of `cycle`, counting what the whole cycle
// allocates (its picture and what is done between cycles too).
fn counted_step(cycle: &mut Cycle, body: impl FnOnce()) -> usize {
    allocations_in(|| match cycle.begin(&mut ()).unwrap() {
        Begin::Step(_) => {
            body();
            cycle.end(&mut ());
        }
        other => panic!("unexpected {other:?}"),
    })
}

// Drains in a real-time step: writers with histories that lose messages between two cycles
// (D-171), one without history, samples refused by the core because they carry no check
// (D-110, D-166) and samples expired before they are drained (D-166). More than a sort on the
// stack holds comes each cycle, and a burst larger than any before comes late: the first
// drain, of a whole history at once, and that burst do not allocate either.
// Verifies SR-30.
#[test]
fn drains_with_losses_refusals_and_expiry_do_not_allocate() {
    let dir = format!("/dev/shm/crom-noalloc-{}-drain", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "reader");
    let mut w = component(&dir, "writers");
    let kept = Options { history: 8, ..Options::default() };
    let mut losing = w.connect_out_with::<Reading>("/r", kept.integrity()).unwrap();
    let mut keeping =
        w.connect_out_with::<Reading>("/r", Options { history: 128, ..Options::default() }.integrity()).unwrap();
    let mut bursting =
        w.connect_out_with::<Reading>("/r", Options { history: 256, ..Options::default() }.integrity()).unwrap();
    let mut latest = w.connect_out_with::<Reading>("/r", Options::default().integrity()).unwrap();
    // Written without a check: a reader with integrity refuses all of it.
    let mut unchecked = w.connect_out_with::<Reading>("/r", kept).unwrap();
    let mut expired = w.connect_out_with::<Reading>("/r", kept.integrity().valid_for(Duration::from_nanos(1))).unwrap();
    let mut input = c
        .connect_in_bytes("/r", Reading::TYPE, Options { transient_local: true, ..Options::default() }.integrity())
        .unwrap();
    let mut cycle = Cycle::for_component(&c, realtime(1000)).unwrap();
    let write = |n: u64,
                 losing: &mut crom::Out<Reading>,
                 keeping: &mut crom::Out<Reading>,
                 latest: &mut crom::Out<Reading>,
                 unchecked: &mut crom::Out<Reading>,
                 expired: &mut crom::Out<Reading>| {
        // Twelve into a history of eight: four lost each round.
        for k in 0..12 {
            losing.set(&Reading { count: n * 100 + k, value: 1.0 }).unwrap();
        }
        for k in 0..70 {
            keeping.set(&Reading { count: n * 100 + k, value: 2.0 }).unwrap();
        }
        for k in 0..3 {
            unchecked.set(&Reading { count: n * 100 + k, value: 3.0 }).unwrap();
            expired.set(&Reading { count: n * 100 + k, value: 4.0 }).unwrap();
        }
        latest.set(&Reading { count: n, value: 5.0 }).unwrap();
    };
    // A whole history waits for the first drain.
    for k in 0..64 {
        keeping.set(&Reading { count: k, value: 2.0 }).unwrap();
    }
    let (drained, lost) = (Cell::new(0usize), Cell::new(0u64));
    let drain = |input: &mut crom::BytesIn| {
        input
            .drain(|bytes, info| {
                let v = Reading::decode(bytes).unwrap().value;
                assert!(v != 3.0 && v != 4.0, "an expired or refused sample came: {v}");
                drained.set(drained.get() + 1);
                lost.set(lost.get() + info.lost);
            })
            .unwrap();
    };
    let mut warm = 0;
    for n in 0..10 {
        write(n, &mut losing, &mut keeping, &mut latest, &mut unchecked, &mut expired);
        warm += counted_step(&mut cycle, || drain(&mut input));
    }
    let first = drained.get();
    let mut counted = 0;
    for n in 10..200 {
        write(n, &mut losing, &mut keeping, &mut latest, &mut unchecked, &mut expired);
        if n == 150 {
            for k in 0..200 {
                bursting.set(&Reading { count: k, value: 6.0 }).unwrap();
            }
        }
        counted += counted_step(&mut cycle, || drain(&mut input));
    }
    let (drained, lost) = (drained.get(), lost.get());
    assert_eq!(counted, 0, "draining allocated (warm-up: {warm})");
    // Each round: eight of one history, seventy of the other, the latest value; and the burst.
    assert!(first >= 64, "the waiting history was not drained: {first}");
    assert!(drained - first >= 190 * 79 + 200, "{}", drained - first);
    assert!(lost >= 190 * 3, "losses not said: {lost}");
    assert!(input.refused() >= 190, "refusals not counted: {}", input.refused());
    drop((cycle, losing, keeping, bursting, latest, unchecked, expired, input, w, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// A client and a server, each in the step of a real-time cycle: asking, serving and taking
// the answer, every cycle, each client with its own answers (D-171).
// Verifies SR-30.
#[test]
fn services_in_real_time_steps_do_not_allocate() {
    use crom::testing::msg::{AddTwoInts, AddTwoIntsRequest, AddTwoIntsResponse};
    let dir = format!("/dev/shm/crom-noalloc-{}-service", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let service = |name: &str| {
        let mut source = MemorySource::new();
        source.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
            "service_msgs/msg/ServiceEventInfo",
            "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
        );
        source.insert("example_interfaces/srv/AddTwoInts", "int64 a\nint64 b\n---\nint64 sum");
        let domain = Domain::with_dir(7, std::path::Path::new(&dir)).unwrap();
        Component::builder(name).domain(domain).interfaces(source).build().unwrap()
    };
    let (mut server_side, mut client_side) = (service("server"), service("client"));
    let mut server = server_side.serve::<AddTwoInts>("/add").unwrap();
    let (mut client, mut other) =
        (client_side.client::<AddTwoInts>("/add").unwrap(), client_side.client::<AddTwoInts>("/add").unwrap());
    let mut serving = Cycle::for_component(&server_side, realtime(1000)).unwrap();
    let mut asking = Cycle::for_component(&client_side, realtime(1000)).unwrap();
    let add = |r: &AddTwoIntsRequest| AddTwoIntsResponse { sum: r.a + r.b };
    // The server opens the reply topic of each client outside real time first.
    while !client.server_ready() || !other.server_ready() {
        server.serve(add).unwrap();
        std::thread::sleep(Duration::from_millis(1));
    }
    let mut round = |n: i64| {
        let mut sum = 0;
        let mut allocated = counted_step(&mut asking, || {
            client.call(&AddTwoIntsRequest { a: n, b: 1 }).unwrap();
            other.call(&AddTwoIntsRequest { a: n, b: 2 }).unwrap();
        });
        allocated += counted_step(&mut serving, || assert_eq!(server.serve(add).unwrap(), 2));
        allocated += counted_step(&mut asking, || {
            sum += client.take().unwrap().map_or(0, |(_, r)| r.sum);
            sum += other.take().unwrap().map_or(0, |(_, r)| r.sum);
        });
        assert_eq!(sum, 2 * n + 3, "an answer was missing or went to the other client");
        allocated
    };
    let warm: usize = (0..10).map(&mut round).sum();
    let counted: usize = (10..200).map(&mut round).sum();
    assert_eq!(counted, 0, "services allocated (warm-up: {warm})");
    drop((serving, asking, server, client, other, server_side, client_side));
    let _ = std::fs::remove_dir_all(&dir);
}
