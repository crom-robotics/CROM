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

//! What the system costs (D-154): `/proc` and `/sys` read from kept files, rates between two
//! readings, and `crom usage --json` of a running component.

use crom::picture::{CycleStatus, StatusInfo};
use crom::system::json::{parse, Value};
use crom::system::usage::{self, Reading, Ticks};
use crom::system::{shape, View, Watch};
use crom::testing::msg::StdString;
use crom::{Component, Domain, Schedule};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

struct Scratch(PathBuf);

impl Scratch {
    fn new(what: &str) -> Scratch {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!(
            "crom-usage-{what}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Scratch(dir)
    }

    fn put(&self, path: &str, text: &str) {
        let p = self.0.join(path);
        std::fs::create_dir_all(p.parent().unwrap()).unwrap();
        std::fs::write(p, text).unwrap();
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(9, self.0.join("shm")).unwrap()
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

const STAT: &str = "cpu  100 0 100 700 100 0 0 0 0 0\n\
cpu0 50 0 50 350 50 0 0 0 0 0\n\
cpu1 50 0 50 350 50 0 0 0 0 0\n\
intr 1 2 3\nctxt 99\n";

const MEMINFO: &str = "MemTotal:        8000000 kB\nMemFree:         1000000 kB\nMemAvailable:    6000000 kB\n";

const NET: &str = "Inter-|   Receive                                                |  Transmit\n \
face |bytes    packets errs drop fifo frame compressed multicast|bytes    packets errs drop fifo colls carrier compressed\n    \
lo: 999999 1 0 0 0 0 0 0 999999 1 0 0 0 0 0 0\n  \
eth0: 1000 10 0 0 0 0 0 0 2000 20 0 0 0 0 0 0\n \
wlan0: 500 5 0 0 0 0 0 0 100 1 0 0 0 0 0 0\n";

// A process whose name holds a space and parentheses: fields are counted from the last ')'.
fn pid_stat(utime: u64, stime: u64, faults: u64, threads: u64, start: u64) -> String {
    format!(
        "4242 (my (odd) node) S 1 4242 4242 0 -1 4194304 10 0 {faults} 0 {utime} {stime} 0 0 20 0 {threads} 0 {start} 1000 100"
    )
}

const PID_STATUS: &str =
    "Name:\tnode\nThreads:\t3\nVmRSS:\t   2048 kB\nvoluntary_ctxt_switches:\t10\nnonvoluntary_ctxt_switches:\t5\n";

fn cycle(pid: u32, name: &str, role: &str, status: CycleStatus) -> StatusInfo {
    StatusInfo { name: name.into(), pid, alive: true, status, cause: String::new(), role: role.into(), stuck: None }
}

fn empty_view(s: &Scratch) -> View {
    View::take(&s.domain()).unwrap()
}

fn a_machine(s: &Scratch) {
    s.put("proc/stat", STAT);
    s.put("proc/meminfo", MEMINFO);
    s.put("proc/net/dev", NET);
    s.put("sys/devices/system/cpu/isolated", "1\n");
    s.put("sys/class/thermal/thermal_zone0/temp", "45000\n");
    s.put("sys/class/thermal/thermal_zone1/temp", "61500\n");
    // A zone that says nothing sensible, and one that cannot be read as a number.
    s.put("sys/class/thermal/thermal_zone2/temp", "999999\n");
    s.put("sys/class/thermal/thermal_zone3/temp", "hot\n");
    s.put("sys/class/thermal/cooling_device0/temp", "90000\n");
    s.put("proc/4242/stat", &pid_stat(100, 50, 2, 3, 777));
    s.put("proc/4242/status", PID_STATUS);
}

fn num(v: &Value, k: &str) -> Option<f64> {
    v.get(k).and_then(Value::as_f64)
}

fn first_machine(answer: &Value) -> &Value {
    &answer.get("machines").and_then(Value::as_list).unwrap()[0]
}

#[test]
fn proc_stat_gives_all_cores_and_each_one() {
    let (all, cores) = usage::stat(STAT);
    assert_eq!(all, Some(Ticks { busy: 200, total: 1000 }));
    assert_eq!(cores, vec![Ticks { busy: 100, total: 500 }; 2]);
    // Cores out of order are put in order; lines that are not cores, or too short, are not.
    let (all, cores) = usage::stat("cpu1 9 0 0 1\ncpu0 1 0 0 9\ncpux 1 1 1 1\ncpu2 1 2\nprocs 3\n");
    assert_eq!(all, None);
    assert_eq!(cores, vec![Ticks { busy: 1, total: 10 }, Ticks { busy: 9, total: 10 }]);
    // An old kernel with four columns only.
    assert_eq!(usage::stat("cpu 3 0 1 6\n").0, Some(Ticks { busy: 4, total: 10 }));
    assert_eq!(usage::stat(""), (None, Vec::new()));
}

#[test]
fn processor_lists_as_the_kernel_writes_them() {
    let list = |t: &str| usage::cpu_list(t).into_iter().collect::<Vec<_>>();
    assert_eq!(list("0-2,5\n"), vec![0, 1, 2, 5]);
    assert_eq!(list(""), Vec::<u32>::new());
    assert_eq!(list("\n"), Vec::<u32>::new());
    assert_eq!(list("3"), vec![3]);
    // Backwards, absurd or not numbers: not believed.
    assert_eq!(list("5-2,x,1-y,0-99999"), Vec::<u32>::new());
}

#[test]
fn memory_network_and_a_process_are_read_from_their_files() {
    let m = usage::meminfo(MEMINFO);
    assert_eq!((m["MemTotal"], m["MemAvailable"]), (8_000_000, 6_000_000));
    assert!(usage::meminfo("nonsense\nA: x kB\n").is_empty());
    // Every interface but lo.
    assert_eq!(usage::net(NET), Some((1500, 2100)));
    assert_eq!(usage::net("h1\nh2\n  lo: 1 0 0 0 0 0 0 0 1\n"), None);
    assert_eq!(usage::net("h1\nh2\n eth0: 1 2\n"), None);
    assert_eq!(usage::pid_stat(&pid_stat(100, 50, 2, 3, 777)), Some((150, 2, 3, 777)));
    assert_eq!(usage::pid_stat("4242 (cut"), None);
    assert_eq!(usage::pid_stat("4242 (short) S 1 2"), None);
}

#[test]
fn a_machine_read_from_kept_files() {
    let s = Scratch::new("read");
    a_machine(&s);
    let mut view = empty_view(&s);
    view.cycles.push(cycle(4242, "/node", "chain rt", CycleStatus::default()));
    // A cycle of a process that is gone: no process for it.
    view.cycles.push(cycle(5151, "/gone", "", CycleStatus::default()));
    // Shared memory: a file, and one inside a directory.
    s.put("shm/slot", &"x".repeat(10_000));
    s.put("shm/status/page", "y");
    let r = usage::read("lab", &usage::Seen::of_view(&view), usage::shm_taken(&s.0.join("shm")), &s.0);
    assert!(r.local);
    // The daemon of the domain is one of its processes, marked.
    view.outside = Some(crom_core::graph::GraphSnapshot { daemon_pid: 4242, host: "me".into(), entries: Vec::new() });
    let with_daemon = usage::read("lab", &usage::Seen::of_view(&view), usage::shm_taken(&s.0.join("shm")), &s.0);
    assert!(with_daemon.processes[0].daemon);
    assert_eq!(r.cores.len(), 2);
    assert_eq!(r.isolated.iter().copied().collect::<Vec<_>>(), vec![1]);
    assert_eq!((r.memory_total, r.memory_available), (Some(8_192_000_000), Some(6_144_000_000)));
    assert_eq!(r.network, Some((1500, 2100)));
    assert_eq!(r.temperature, Some(61.5));
    assert!(r.shm.is_some_and(|b| b >= 10_000), "{:?}", r.shm);
    assert_eq!(r.processes.len(), 1);
    let p = &r.processes[0];
    assert_eq!((p.pid, p.start, p.cpu_ticks, p.faults), (4242, 777, 150, 2));
    assert_eq!((p.memory, p.threads, p.switches), (Some(2_097_152), Some(3), Some(5)));
    assert_eq!(p.nodes, vec!["/node".to_string()]);
    assert!(!p.daemon);
}

#[test]
fn a_machine_that_says_nothing_is_not_known_never_zero() {
    let s = Scratch::new("bare");
    // Only a process, whose status cannot be read: threads from its stat.
    s.put("proc/4242/stat", &pid_stat(1, 1, 0, 7, 9));
    let mut view = empty_view(&s);
    view.cycles.push(cycle(4242, "/node", "", CycleStatus::default()));
    let r = usage::read("lab", &usage::Seen::of_view(&view), usage::shm_taken(&s.0.join("nowhere")), &s.0);
    assert!(r.cores.is_empty() && r.all.is_none() && r.isolated.is_empty());
    assert_eq!((r.memory_total, r.memory_available, r.shm, r.network, r.temperature), (None, None, None, None, None));
    assert_eq!((r.processes[0].threads, r.processes[0].memory, r.processes[0].switches), (Some(7), None, None));
    let v = parse(&shape::say(&shape::USAGE, &usage::answer(&[], &[r], Value::List(Vec::new())))).unwrap();
    let m = first_machine(&v);
    for k in ["interval", "cpu", "temperature"] {
        assert_eq!(m.get(k), Some(&Value::Null), "{k}");
    }
    let mem = m.get("memory").unwrap();
    assert_eq!(
        (mem.get("total"), mem.get("shm"), mem.get("crom")),
        (Some(&Value::Null), Some(&Value::Null), Some(&Value::Int(0)))
    );
    // Said as not known in a terminal too.
    let text = usage::text(&v);
    assert!(text.contains("? of ?") && text.contains("in ?/s"), "{text}");
}

fn reading(mono_ns: u64, cpu: (u64, u64), net: (u64, u64), proc_: (u32, u64, u64), steps: u64) -> Reading {
    let s = Scratch::new("r");
    s.put("proc/stat", &format!("cpu {} 0 0 {} 0\ncpu0 {} 0 0 {} 0\n", cpu.0, cpu.1 - cpu.0, cpu.0, cpu.1 - cpu.0));
    s.put(&format!("proc/{}/stat", proc_.0), &pid_stat(proc_.2, 0, 0, 1, proc_.1));
    let mut view = empty_view(&s);
    let st = CycleStatus {
        period_ns: 10_000_000,
        steps,
        cpu: 1,
        rt_priority: 80,
        watched: 1,
        updated_mono_ns: mono_ns,
        ..CycleStatus::default()
    };
    view.cycles.push(cycle(proc_.0, "/node", "chain rt", st));
    let mut r = usage::read("lab", &usage::Seen::of_view(&view), usage::shm_taken(&s.0), &s.0);
    r.mono_ns = mono_ns;
    r.network = Some(net);
    r
}

#[test]
fn rates_come_from_two_readings_and_never_go_negative() {
    let before = reading(1_000_000_000, (100, 1000), (0, 0), (7, 5, 100), 0);
    let now = reading(3_000_000_000, (600, 2000), (4000, 2000), (7, 5, 300), 200);
    let v = usage::answer(std::slice::from_ref(&before), std::slice::from_ref(&now), Value::List(Vec::new()));
    shape::check(&v, &shape::USAGE).unwrap();
    let m = first_machine(&v);
    assert_eq!(num(m, "interval"), Some(2.0));
    assert_eq!(num(m, "cpu"), Some(0.5));
    let core = &m.get("cores").and_then(Value::as_list).unwrap()[0];
    assert_eq!((num(core, "busy"), core.get("rt")), (Some(0.5), Some(&Value::Bool(true))));
    let net = m.get("network").unwrap();
    assert_eq!((num(net, "in"), num(net, "out")), (Some(2000.0), Some(1000.0)));
    let p = &m.get("processes").and_then(Value::as_list).unwrap()[0];
    // 200 ticks in 2 s: one core busy the whole time.
    assert_eq!(num(p, "cpu"), Some(1.0));
    assert_eq!(num(p, "faults"), Some(0.0));
    let c = &m.get("cycles").and_then(Value::as_list).unwrap()[0];
    assert_eq!((num(c, "steps"), num(c, "allocations"), num(c, "core")), (Some(100.0), Some(0.0), Some(0.0)));
    assert_eq!(c.get("role").and_then(Value::as_str), Some("chain rt"));

    // The process restarted (another start): no rate across the two runs.
    let restarted = reading(3_000_000_000, (600, 2000), (4000, 2000), (7, 6, 300), 200);
    let m = usage::machine(Some(&before), &restarted);
    let p = &m.get("processes").and_then(Value::as_list).unwrap()[0];
    assert_eq!(p.get("cpu"), Some(&Value::Null));
    // Counters that went back (the machine restarted, a page written again): null.
    let back = reading(3_000_000_000, (50, 500), (0, 0), (7, 5, 50), 0);
    let later = usage::machine(Some(&now), &back);
    assert_eq!(later.get("cpu"), Some(&Value::Null));
    assert_eq!(later.get("network").unwrap().get("in"), Some(&Value::Null));
    let c = &later.get("cycles").and_then(Value::as_list).unwrap()[0];
    assert_eq!(c.get("steps"), Some(&Value::Null));
    // No time between the two: nothing is a rate.
    let same = usage::machine(Some(&now), &now);
    assert_eq!((same.get("interval"), same.get("cpu")), (Some(&Value::Null), Some(&Value::Null)));
    // Another machine's reading is never the one before.
    let mut elsewhere = before.clone();
    elsewhere.machine = "other".into();
    let v = usage::answer(&[elsewhere], &[now], Value::List(Vec::new()));
    assert_eq!(first_machine(&v).get("interval"), Some(&Value::Null));
}

#[test]
fn allocations_not_watched_are_not_known() {
    let mut before = reading(1_000_000_000, (1, 2), (0, 0), (7, 5, 1), 0);
    let mut now = reading(2_000_000_000, (2, 4), (0, 0), (7, 5, 2), 10);
    for r in [&mut before, &mut now] {
        r.cycles[0].status.watched = 0;
        r.cycles[0].alive = false;
    }
    let m = usage::machine(Some(&before), &now);
    let c = &m.get("cycles").and_then(Value::as_list).unwrap()[0];
    assert_eq!((c.get("allocations"), c.get("state").and_then(Value::as_str)), (Some(&Value::Null), Some("dead")));
    // A dead cycle holds no core for real time.
    let core = &m.get("cores").and_then(Value::as_list).unwrap()[0];
    assert_eq!(core.get("rt"), Some(&Value::Bool(false)));
}

#[test]
fn the_terminal_shows_bars_and_marks() {
    let before = reading(1_000_000_000, (100, 1000), (0, 0), (7, 5, 100), 0);
    let mut now = reading(2_000_000_000, (600, 2000), (5_000_000, 2_000), (7, 5, 150), 100);
    now.isolated.insert(0);
    now.temperature = Some(50.0);
    now.memory_total = Some(2_000_000_000);
    now.memory_available = Some(500_000_000);
    let silent = Value::List(vec![Value::obj(vec![
        ("host", Value::Str("robot".into())),
        ("gone_for", Value::Null),
        ("why", Value::Str("no answer in 2 s".into())),
    ])]);
    let v = usage::answer(&[before], &[now], silent);
    shape::check(&v, &shape::USAGE).unwrap();
    let text = usage::text(&v);
    for want in [
        "(this machine)",
        "50 %",
        "isolated, real time",
        "1.5 GB of 2.0 GB",
        "5.0 MB/s",
        "50 °C",
        "/node (chain rt) running",
        "steps 100/s",
        "crom@robot: no answer (no answer in 2 s)",
    ] {
        assert!(text.contains(want), "{want} not in\n{text}");
    }
    assert!(text.contains("░"), "{text}");
}

#[test]
fn a_running_component_seen_look_after_look() {
    let s = Scratch::new("live");
    let domain = s.domain();
    let stop = Arc::new(AtomicBool::new(false));
    let mut c = Component::builder("cyclic").domain(domain.clone()).build().unwrap();
    let mut out = c.connect_out::<StdString>("/chatter").unwrap();
    let stopping = stop.clone();
    let talker = std::thread::spawn(move || {
        let _ = c.run(Schedule::hz(100.0).handle_signals(false), &mut out, |ctx, out| {
            out.set(&StdString::new(format!("hello {}", ctx.number())))?;
            if stopping.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    let deadline = Instant::now() + Duration::from_secs(10);
    while !View::take(&domain).unwrap().cycles.iter().any(|c| c.name.starts_with("/cyclic")) {
        assert!(Instant::now() < deadline, "the cycle never showed");
        std::thread::sleep(Duration::from_millis(10));
    }
    let mut watch = Watch::new(&domain).unwrap();
    let first = parse(&watch.usage().unwrap()).unwrap();
    assert_eq!(first_machine(&first).get("interval"), Some(&Value::Null));
    std::thread::sleep(Duration::from_millis(300));
    let second = parse(&watch.usage().unwrap()).unwrap();
    stop.store(true, Ordering::SeqCst);
    talker.join().unwrap();
    assert_eq!(second.get("version"), Some(&Value::Int(1)));
    let m = first_machine(&second);
    assert!(num(m, "interval").is_some_and(|i| i > 0.2), "{}", m.line());
    assert!(!m.get("cores").and_then(Value::as_list).unwrap().is_empty());
    // This test's own process holds the component.
    let me = i64::from(std::process::id());
    let p = m.get("processes").and_then(Value::as_list).unwrap().iter().find(|p| p.get("pid") == Some(&Value::Int(me)));
    let p = p.unwrap_or_else(|| panic!("no process {me} in {}", m.line()));
    assert!(num(p, "cpu").is_some() && num(p, "memory").is_some_and(|b| b > 0.0), "{}", p.line());
    let c = m
        .get("cycles")
        .and_then(Value::as_list)
        .unwrap()
        .iter()
        .find(|c| c.get("node").and_then(Value::as_str) == Some("/cyclic"));
    let c = c.unwrap_or_else(|| panic!("no cycle in {}", m.line()));
    // About 100 steps a second.
    assert!(num(c, "steps").is_some_and(|n| (30.0..300.0).contains(&n)), "{}", c.line());
    assert!(Path::new(&s.0).exists());
}

#[test]
fn a_reading_travels_whole_and_a_bad_one_is_left_out() {
    let mut r = reading(5_000_000_000, (10, 100), (7, 9), (42, 3, 77), 12);
    r.isolated.insert(0);
    r.temperature = Some(48.5);
    r.memory_total = Some(1000);
    r.shm = None;
    r.processes[0].nodes = vec!["/a b".into(), "/c".into()];
    r.cycles[0].cause = "late\tby a lot".into();
    let text = usage::encode(&r);
    let back = usage::decode(&text).unwrap();
    assert!(!back.local, "what comes from elsewhere is not this machine");
    assert_eq!(
        (back.machine.as_str(), back.mono_ns, back.all, back.network),
        (r.machine.as_str(), r.mono_ns, r.all, r.network)
    );
    assert_eq!(
        (back.cores.clone(), back.isolated.clone(), back.temperature),
        (r.cores.clone(), r.isolated.clone(), Some(48.5))
    );
    assert_eq!((back.memory_total, back.memory_available, back.shm), (Some(1000), r.memory_available, None));
    assert_eq!(back.processes, r.processes);
    assert_eq!(back.cycles, r.cycles);
    // The processor a cycle is tied to travels too (D-154), so its core is marked there.
    assert_eq!(back.cycles[0].status.cpu, 1);
    // Several, with the silent lines of the daemon first; one broken does not hide the others.
    let mut other = r.clone();
    other.machine = "robot".into();
    let all = format!("silent\trover\t-\n{}usage\tbroken\t1\ncore\tx\t2\n{}", usage::encode(&r), usage::encode(&other));
    let read: Vec<String> = usage::decode_all(&all).into_iter().map(|r| r.machine).collect();
    assert_eq!(read, vec![r.machine.clone(), "robot".to_string()]);
    // What a newer machine adds is left; what is wrong refuses the reading.
    assert!(usage::decode(&format!("{text}gpu\t1\t2\n")).is_ok());
    for wrong in [
        "core\t1\n",
        "memory\tx\t-\t-\n",
        "temperature\thot\n",
        "process\t1\n",
        "process\tx\t1\t0\t1\t-\t-\t-\t0\n",
        "cycle\t/a\t1\t1\t\t\t1 2\n",
        "network\t1\tx\n",
        "all\t1\n",
    ] {
        assert!(usage::decode(&format!("{text}{wrong}")).is_err(), "{wrong:?}");
    }
    assert!(usage::decode("picture\tx\t1\n").is_err());
    assert!(usage::decode("").is_err());
}

#[test]
fn only_one_machine_or_why_not() {
    let a = reading(1, (1, 2), (0, 0), (7, 5, 1), 0);
    let mut b = a.clone();
    b.machine = "robot".into();
    let silent = Value::List(vec![Value::obj(vec![
        ("host", Value::Str("rover".into())),
        ("gone_for", Value::Null),
        ("why", Value::Str("no answer".into())),
    ])]);
    let v = usage::answer(&[], &[a.clone(), b], silent);
    let one = usage::only(v.clone(), "robot").unwrap();
    assert_eq!(one.get("machines").and_then(Value::as_list).map(<[Value]>::len), Some(1));
    assert_eq!(one.get("silent").and_then(Value::as_list).map(<[Value]>::len), Some(0));
    // A silent machine is named: no figures, and why.
    let quiet = usage::only(v.clone(), "rover").unwrap();
    assert_eq!(quiet.get("machines").and_then(Value::as_list).map(<[Value]>::len), Some(0));
    assert!(usage::text(&quiet).contains("crom@rover: no answer"));
    let wrong = usage::only(v, "nowhere").unwrap_err();
    assert!(wrong.contains(&a.machine) && wrong.contains("robot") && wrong.contains("rover"), "{wrong}");
    assert!(usage::only(Value::Null, "robot").is_err());
}

#[test]
fn a_reader_keeps_what_it_read_and_counts_shared_memory_at_most_every_few_seconds() {
    let s = Scratch::new("reader");
    a_machine(&s);
    let domain = s.domain();
    std::fs::create_dir_all(domain.shm_dir()).unwrap();
    s.put("shm/slot", &"x".repeat(5_000));
    let mut reader = usage::Reader::at(&domain, &s.0);
    let (first, daemon) = reader.read();
    assert!(daemon.is_none() && first.local && first.shm.is_some_and(|b| b >= 5_000), "{:?}", first.shm);
    assert_eq!(first.temperature, Some(61.5));
    // More memory taken right after: the count is the one of a moment ago, not walked again.
    s.put("shm/other", &"y".repeat(50_000));
    let (again, _) = reader.read();
    assert_eq!(first.shm, again.shm);
    assert!(usage::SHM_EVERY >= Duration::from_secs(1));
    // A daemon that serves the domain names this machine, and is one of its processes.
    let me = std::process::id();
    let snapshot = crom_core::graph::GraphSnapshot { daemon_pid: me, host: "robot-x".into(), entries: Vec::new() };
    snapshot.write(domain.shm_dir()).unwrap();
    s.put(&format!("proc/{me}/stat"), &pid_stat(1, 1, 0, 2, 3));
    let (named, daemon) = reader.read();
    assert_eq!((named.machine.as_str(), daemon.map(|g| g.host)), ("robot-x", Some("robot-x".to_string())));
    assert!(named.processes.iter().any(|p| p.pid == me && p.daemon), "{:?}", named.processes);
}
