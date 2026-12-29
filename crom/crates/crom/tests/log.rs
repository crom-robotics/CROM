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

//! The messages of a component for people: what reaches `/rosout`, checked against the
//! definition of the ROS message, and what is left out.

use crom::msg::Log;
use crom::{Component, Domain, Level, Message, Options, Value, MAX_LOG_TEXT};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

const LOG: &str = "rcl_interfaces/msg/Log";

fn dir() -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir =
        PathBuf::from(format!("/dev/shm/crom-log-test-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

// The definitions as ROS 2 has them.
fn interfaces(with_log: bool) -> MemorySource {
    let mut source = MemorySource::new();
    source.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec");
    if with_log {
        source.insert(
            LOG,
            "uint8 DEBUG=10\nuint8 INFO=20\nuint8 WARN=30\nuint8 ERROR=40\nuint8 FATAL=50\n\
             builtin_interfaces/Time stamp\nuint8 level\nstring name\nstring msg\nstring file\nstring function\nuint32 line",
        );
    }
    source
}

fn component(dir: &PathBuf, namespace: &str, name: &str, with_log: bool) -> Component<MemorySource> {
    let domain = Domain::with_dir(7, dir).unwrap();
    Component::builder(name).namespace(namespace).domain(domain).interfaces(interfaces(with_log)).build().unwrap()
}

fn text(value: &Value) -> String {
    match value {
        Value::String(s) => s.clone(),
        other => panic!("not a string: {other:?}"),
    }
}

#[test]
fn messages_reach_rosout_as_ros_defines_them() {
    let dir = dir();
    let mut planner = component(&dir, "/robot1", "planner", true);
    let mut watcher = component(&dir, "/", "watcher", true);
    // Read with the codec built from the definition: what a ROS 2 node would decode.
    let mut rosout = watcher.connect_in_dyn("/rosout", LOG, Options::default()).unwrap();
    let mut log = planner.logger();
    log.set_console(false);
    assert_eq!((log.name(), log.publishes(), log.level()), ("robot1.planner", true, Level::Info));

    let before = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64;
    assert!(log.warn("the map is 12 s old: ñandú €"));
    let Value::Struct(fields) = rosout.get().unwrap().unwrap().clone() else { panic!("not a message") };
    let Value::Struct(stamp) = &fields[0] else { panic!("no stamp") };
    let (Value::I32(sec), Value::U32(nanosec)) = (&stamp[0], &stamp[1]) else { panic!("{stamp:?}") };
    let stamp_ns = i64::from(*sec) * 1_000_000_000 + i64::from(*nanosec);
    assert!((stamp_ns - before).abs() < 5_000_000_000, "{stamp_ns} against {before}");
    assert_eq!(fields[1], Value::U8(30));
    assert_eq!(
        (text(&fields[2]), text(&fields[3])),
        ("robot1.planner".to_string(), "the map is 12 s old: ñandú €".to_string())
    );
    assert_eq!((text(&fields[4]), text(&fields[5]), &fields[6]), (String::new(), String::new(), &Value::U32(0)));

    // Several in a row all get through, in order: the logger keeps its last messages.
    assert!(log.info("i") && log.error("e") && log.fatal("f"));
    let mut levels = Vec::new();
    let drained = rosout.drain(|message, info| {
        let Value::Struct(fields) = message else { panic!("not a message") };
        levels.push((fields[1].clone(), text(&fields[3]), info.seq));
    });
    // The warning `get` read above comes too: a drain brings every message once.
    assert_eq!(drained.unwrap(), 4);
    assert_eq!(
        levels,
        [
            (Value::U8(30), "the map is 12 s old: ñandú €".to_string(), 1),
            (Value::U8(20), "i".to_string(), 2),
            (Value::U8(40), "e".to_string(), 3),
            (Value::U8(50), "f".to_string(), 4)
        ]
    );
    // What is below the level is left out: nothing is published.
    assert!(!log.debug("noise"));
    assert!(!rosout.updated().unwrap());
    log.set_level(Level::Debug);
    assert!(log.debug("now it counts") && rosout.updated().unwrap());
    log.set_level(Level::Fatal);
    assert!(!log.error("left out") && log.fatal("not this one"));

    // A text that is too long is cut where a character ends; a NUL does not cut it short.
    log.set_level(Level::Info);
    let mut typed = watcher.connect_in::<Log>("/rosout").unwrap();
    assert!(log.info(&"€".repeat(MAX_LOG_TEXT)));
    let message = typed.get().unwrap().unwrap().clone();
    assert!(
        message.msg.len() <= MAX_LOG_TEXT
            && message.msg.len() > MAX_LOG_TEXT - 3
            && message.msg.chars().all(|c| c == '€')
    );
    assert!(log.info("before\0after"));
    assert_eq!(typed.get().unwrap().unwrap().msg, "before after");
    // Bytes from another language: one rule for NUL, and what is not UTF-8 shows as U+FFFD.
    assert!(log.log_bytes(Level::Warn, b"a\0b\xffc\xe2\x82"));
    let odd = typed.get().unwrap().unwrap().clone();
    assert_eq!((odd.msg.as_str(), odd.level), ("a b\u{FFFD}c\u{FFFD}", 30));
    assert!(log.log_bytes(Level::Info, "€ ok".as_bytes()));
    assert_eq!(typed.get().unwrap().unwrap().msg, "€ ok");
    assert!(log.log_bytes(Level::Info, b"\0") && typed.get().unwrap().unwrap().msg == " ");
    log.set_level(Level::Error);
    assert!(!log.log_bytes(Level::Warn, b"left out") && !typed.updated().unwrap());
    log.set_level(Level::Info);
    assert!(log.info(""));
    let empty = typed.get().unwrap().unwrap();
    assert_eq!((empty.msg.as_str(), empty.level), ("", 20));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_component_says_things_itself_through_one_writer() {
    let dir = dir();
    let mut planner = component(&dir, "/", "planner", true);
    let mut watcher = component(&dir, "/", "watcher", true);
    let mut rosout = watcher.connect_in::<Log>("/rosout").unwrap();
    // As in the other languages: the component says it, at each level.
    assert!(planner.info("ready") && planner.warn("late") && planner.error("lost") && planner.fatal("gone"));
    assert!(!planner.debug("noise"), "below the level");
    let mut said = Vec::new();
    assert_eq!(rosout.drain(|m, _| said.push((m.level, m.msg.clone()))).unwrap(), 4);
    assert_eq!(said, [(20, "ready".into()), (30, "late".into()), (40, "lost".into()), (50, "gone".into())]);
    // One writer of /rosout per component, from when it is made (D-179), however many times
    // it says something: the planner's and the watcher's.
    assert_eq!(rosout.writers(), 2);
    planner.set_log_level(Level::Debug);
    assert!(planner.debug("now it counts"));
    planner.set_log_level(Level::Error);
    assert!(!planner.warn("left out") && planner.error("this one"));
    assert_eq!(rosout.writers(), 2);
    let _ = std::fs::remove_dir_all(&dir);
}

// `--disable-rosout-logs`, as in ROS 2: no logger of the component writes /rosout, neither its
// own, made with it, nor one taken later; the console still gets everything.
#[test]
fn told_to_keep_off_rosout_no_logger_of_it_writes_there() {
    let dir = dir();
    let domain = Domain::with_dir(7, &dir).unwrap();
    let mut quiet = Component::builder("quiet")
        .domain(domain)
        .interfaces(interfaces(true))
        .arguments(["quiet", "--ros-args", "--disable-rosout-logs"])
        .build()
        .unwrap();
    let mut watcher = component(&dir, "/", "watcher", true);
    let mut rosout = watcher.connect_in::<Log>("/rosout").unwrap();
    assert!(quiet.info("only on the console"));
    let mut later = quiet.logger();
    assert!(!later.publishes() && later.warn("nor this"));
    assert_eq!(rosout.drain(|_, _| {}).unwrap(), 0);
    // Only the watcher writes /rosout.
    assert_eq!(rosout.writers(), 1);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn logging_never_fails_the_component() {
    let dir = dir();
    // The type of /rosout is not installed: the console still gets everything.
    let mut c = component(&dir, "/", "bare", false);
    let mut log = c.logger();
    log.set_console(false);
    assert_eq!((log.name(), log.publishes()), ("bare", false));
    assert!(log.info("still here") && log.fatal("and here") && !log.debug("not this"));
    // Two loggers of one component, and one whose component is gone.
    let mut with = component(&dir, "/", "twice", true);
    let (mut first, mut second) = (with.logger(), with.logger());
    first.set_console(false);
    second.set_console(false);
    drop(with);
    assert!(first.publishes() && second.publishes() && first.info("one") && second.info("two"));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_message_survives_the_round_trip_and_garbage_is_refused() {
    let message = Log {
        stamp_ns: 1_700_000_000_123_456_789,
        level: 40,
        name: "a.b".into(),
        msg: "it failed".into(),
        file: "src/x.rs".into(),
        function: "step".into(),
        line: 42,
    };
    let mut bytes = Vec::new();
    message.encode(&mut bytes).unwrap();
    assert_eq!(Log::decode(&bytes).unwrap(), message);
    let mut buffer = vec![0u8; bytes.len()];
    assert_eq!(message.encode_into(&mut buffer).unwrap(), bytes.len());
    assert_eq!(buffer, bytes);
    // Too small a buffer: the size it needs is told, and nothing is written past its end.
    let mut small = [0u8; 10];
    assert_eq!(message.encode_into(&mut small).unwrap(), bytes.len());
    for cut in 0..bytes.len() {
        assert!(Log::decode(&bytes[..cut]).is_err(), "a message cut at {cut} was accepted");
    }
    assert!(Log { name: "a\0b".into(), ..Log::default() }.encode(&mut Vec::new()).is_err());
    assert_eq!(
        Log::decode(&{
            let mut b = Vec::new();
            Log::default().encode(&mut b).unwrap();
            b
        })
        .unwrap(),
        Log::default()
    );
    // Times before 1970 keep their meaning.
    let old = Log { stamp_ns: -1, ..Log::default() };
    let mut bytes = Vec::new();
    old.encode(&mut bytes).unwrap();
    assert_eq!(Log::decode(&bytes).unwrap().stamp_ns, -1);
}

// The console of a process (D-186): what one thread says comes out in the order it said it,
// in its steps and outside them, a line too long is cut and says so, and what was said just
// before the process ends reaches the console.
#[test]
fn the_console_keeps_the_order_of_a_process_and_loses_nothing_at_its_end() {
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "a_process_that_says_things_and_ends", "--nocapture", "--test-threads=1"])
        .env("CROM_CONSOLE_ORDER_DIR", dir())
        .output()
        .unwrap();
    assert!(out.status.success());
    let said = String::from_utf8_lossy(&out.stderr);
    let mine: Vec<&str> = said.lines().filter(|l| l.contains("[talky]: ")).collect();
    let mut expected = vec!["before".to_string()];
    expected.extend((1..=50).map(|n| format!("step {n}")));
    expected.push("between".into());
    expected.push("zzz... [cut]".into());
    expected.push("after".into());
    let texts: Vec<&str> = mine.iter().map(|l| l.split_once("[talky]: ").unwrap().1).collect();
    assert_eq!(texts.len(), expected.len(), "{said}");
    for (i, (got, want)) in texts.iter().zip(&expected).enumerate() {
        if want.ends_with(" [cut]") {
            assert!(got.ends_with(" [cut]") && got.starts_with("zzz"), "line {i}: {got}");
            // With its end, it fills the room of a line.
            assert_eq!(mine[i].len() + 1, 1024, "{}", mine[i].len());
        } else {
            assert_eq!(got, want, "line {i}");
        }
    }
    assert!(!said.contains("lost"), "{said}");
}

#[test]
fn a_process_that_says_things_and_ends() {
    // Only as the process of the test above.
    let Some(dir) = std::env::var_os("CROM_CONSOLE_ORDER_DIR") else { return };
    let dir = PathBuf::from(dir);
    let mut c = component(&dir, "/", "talky", false);
    let mut log = c.logger();
    log.info("before");
    let schedule = crom::Schedule::every(std::time::Duration::from_millis(1)).handle_signals(false);
    let mut cycle = crom::Cycle::for_component(&c, schedule).unwrap();
    let mut n = 0;
    while n < 50 {
        if let crom::Begin::Step(_) = cycle.begin(&mut ()).unwrap() {
            n += 1;
            log.info(&format!("step {n}"));
            cycle.end(&mut ());
        }
    }
    log.info("between");
    log.info(&"z".repeat(3000));
    log.info("after");
    // The end of its run, and the process ends at once, nothing else dropped: what it said
    // reaches the console all the same.
    drop(cycle);
    let _ = std::fs::remove_dir_all(&dir);
    std::process::exit(0);
}

// The console is the standard error of the process as it is when a line is written: a
// program (a test that captures it) that redirects its descriptor 2 after the first line sees
// the next ones there, said outside a step or queued from one (D-186).
#[test]
fn a_redirected_standard_error_gets_the_lines_said_after() {
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "a_process_that_redirects_its_standard_error", "--nocapture", "--test-threads=1"])
        .env("CROM_CONSOLE_REDIRECT_DIR", dir())
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{said}\n{}", String::from_utf8_lossy(&out.stderr));
    let captured = said.split_once("CAPTURED\n").map(|(_, c)| c).unwrap_or_else(|| panic!("{said}"));
    assert!(!captured.contains("before the redirection"), "{captured}");
    assert!(captured.contains("[redirected]: after the redirection"), "{captured}");
    assert!(captured.contains("[redirected]: from a step"), "{captured}");
}

#[test]
fn a_process_that_redirects_its_standard_error() {
    use std::os::fd::AsRawFd;
    // Only as the process of the test above.
    let Some(dir) = std::env::var_os("CROM_CONSOLE_REDIRECT_DIR") else { return };
    let dir = PathBuf::from(dir);
    let mut c = component(&dir, "/", "redirected", false);
    let mut log = c.logger();
    log.info("before the redirection");
    let path = dir.with_extension("stderr");
    let file = std::fs::File::create(&path).unwrap();
    // SAFETY: descriptors of this process, valid for the calls.
    let saved = unsafe { libc::dup(2) };
    assert!(saved >= 0 && unsafe { libc::dup2(file.as_raw_fd(), 2) } == 2);
    log.info("after the redirection");
    let schedule = crom::Schedule::every(std::time::Duration::from_millis(1)).handle_signals(false);
    let mut cycle = crom::Cycle::for_component(&c, schedule).unwrap();
    loop {
        if let crom::Begin::Step(_) = cycle.begin(&mut ()).unwrap() {
            log.info("from a step");
            cycle.end(&mut ());
            break;
        }
    }
    drop(cycle);
    // SAFETY: as above.
    assert!(unsafe { libc::dup2(saved, 2) } == 2);
    println!("CAPTURED\n{}", std::fs::read_to_string(&path).unwrap());
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_dir_all(&dir);
}
