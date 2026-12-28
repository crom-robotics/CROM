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

//! `--crom-describe`: this test binary runs itself as the program to describe, one
//! program per test (`program` with `CROM_TEST_PROGRAM`), and reads what it says.

use crom::yaml::{parse, Yaml};
use crom::{Component, Cycle, Options, ParamOptions, Schedule, State};
use crom_idl::MemorySource;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const PROGRAM: &str = "CROM_TEST_PROGRAM";

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert("t/msg/Text", "string data")
        .insert(
            "service_msgs/msg/ServiceEventInfo",
            "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
        )
        .insert("t/srv/Add", "int64 a\nint64 b\n---\nint64 sum")
        .insert("unique_identifier_msgs/msg/UUID", "uint8[16] uuid")
        .insert("action_msgs/msg/GoalInfo", "unique_identifier_msgs/UUID goal_id\nbuiltin_interfaces/Time stamp")
        .insert("action_msgs/msg/GoalStatus", "int8 STATUS_UNKNOWN=0\nGoalInfo goal_info\nint8 status")
        .insert("action_msgs/msg/GoalStatusArray", "GoalStatus[] status_list")
        .insert("action_msgs/srv/CancelGoal", "GoalInfo goal_info\n---\nint8 return_code\nGoalInfo[] goals_canceling")
        .insert("t/action/Count", "int32 order\n---\nint32[] sequence\n---\nint32[] sequence");
    s
}

// The domain the programs would join if they were not describing themselves.
fn real_domain() -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    PathBuf::from(format!("/dev/shm/crom-describe-test-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)))
}

fn component(name: &str) -> Component<MemorySource> {
    let dir = std::env::var("CROM_TEST_DOMAIN").unwrap();
    let domain = crom::Domain::with_dir(9, dir).unwrap();
    Component::builder(name).domain(domain).interfaces(interfaces()).build().unwrap()
}

fn text_in(c: &mut Component<MemorySource>, topic: &str) -> crom::DynIn {
    c.connect_in_dyn(topic, "t/msg/Text", Options::default()).unwrap()
}

fn text_out(c: &mut Component<MemorySource>, topic: &str) -> crom::DynOut {
    c.connect_out_dyn(topic, "t/msg/Text", Options::default()).unwrap()
}

fn hz(rate: f64) -> Schedule {
    Schedule::hz(rate)
}

fn never<P>(_: &crom::Ctx<'_>, _: &mut P) -> Result<(), crom::Error> {
    panic!("a step ran")
}

// The programs. Each runs as it would without describing itself; none of their steps
// may ever run.
fn run_program(which: &str) {
    match which {
        "controller" => {
            let mut c = component("controller");
            let mut scan = text_in(&mut c, "/scan");
            scan.set_max_age(Some(Duration::from_millis(150)));
            let mut odom = text_in(&mut c, "odom");
            odom.set_max_age(Some(Duration::from_micros(1500)));
            // In real time it reads only writers that help it (D-177).
            let _plain = c.connect_in_dyn("/plain", "t/msg/Text", Options::default().wait_free()).unwrap();
            let good_for = Options::default().local().valid_for(Duration::from_millis(300));
            let mut cmd = c.connect_out_dyn("/cmd_vel", "t/msg/Text", good_for).unwrap();
            let _speed = c.param("max_speed", 1.5).unwrap();
            let _gain = c.param_with("gain", 2_i64, ParamOptions::new().range(0.0, 10.0).read_only()).unwrap();
            let _label = c.param("label", "a \"quoted\" one".to_string()).unwrap();
            let _ids = c.param("ids", vec![1_i64, 2]).unwrap();
            let schedule = hz(100.0).deadline(Duration::from_millis(5));
            c.run(schedule, (&mut scan, &mut odom, &mut cmd), never).unwrap();
        }
        "two_components" => {
            // A group: the second comes later than the first starts, with two cycles.
            let first = std::thread::spawn(|| {
                let mut c = component("first");
                let mut out = text_out(&mut c, "/first");
                c.run(hz(10.0), &mut out, never).unwrap();
            });
            std::thread::sleep(Duration::from_millis(200));
            let mut c = component("second");
            let mut input = text_in(&mut c, "/first");
            let fast_in = text_in(&mut c, "/fast");
            let mut fast = Cycle::for_component_as(&c, "fast", hz(1000.0).start_in(State::Inactive)).unwrap();
            let _thread = std::thread::spawn(move || {
                let mut fast_in = fast_in;
                let _ = fast.begin(&mut &mut fast_in);
            });
            c.run(hz(4.0), &mut input, never).unwrap();
            first.join().unwrap();
        }
        "services" => {
            let mut c = component("server");
            let _add = c.serve_bytes("/add", "t/srv/Add", Options::default()).unwrap();
            let _ask = c.client_bytes("ask", "t/srv/Add", Options::default()).unwrap();
            let _count = c.serve_action_bytes("/count", "t/action/Count", Options::default()).unwrap();
            let _other = c.action_client_bytes("other_count", "t/action/Count", Options::default()).unwrap();
            c.on_transition(|_| Ok(()));
            c.run(hz(1.0), (), never).unwrap();
        }
        "noisy" => {
            println!("something the program prints");
            let mut c = component("noisy");
            let mut out = text_out(&mut c, "/noise");
            println!("more of it");
            c.run(hz(1.0), &mut out, never).unwrap();
        }
        "no_cycle" => {
            let mut c = component("quick");
            let _out = text_out(&mut c, "/quick");
            println!("done without cycles");
        }
        "own_loop" => {
            // A loop of its own, as a beginner writes it: no cycle of CROM.
            let mut c = component("looper");
            let mut out = text_out(&mut c, "/chained");
            let value = crom::Value::Struct(vec![crom::Value::String("tick".into())]);
            loop {
                out.set(&value).unwrap();
                println!("published");
                std::thread::sleep(Duration::from_millis(100));
            }
        }
        "chatty" => {
            // A loop of its own that prints without a pause, from two threads.
            let mut c = component("chatty");
            let _out = text_out(&mut c, "/said");
            std::thread::spawn(|| loop {
                println!("talking");
            });
            loop {
                println!("talking");
            }
        }
        "waits" => {
            let mut c = component("asker");
            let mut ask = c.client_bytes("/nobody_serves", "t/srv/Add", Options::default()).unwrap();
            while !ask.server_ready() {
                std::thread::sleep(Duration::from_millis(10));
            }
            panic!("a server appeared");
        }
        "sequence" => {
            let sensor = component("sensor");
            let mut controller = component("controller");
            let mut reading = text_in(&mut controller, "/reading");
            reading.set_max_age(Some(Duration::from_millis(30)));
            let mut sequence = crom::Sequence::new();
            sequence.add(&sensor, (), never).unwrap();
            sequence.add(&controller, &mut reading, never).unwrap().cycle("fast").hz(50.0);
            sequence.run(hz(100.0)).unwrap();
        }
        "activities" => {
            // An activity that owns an output and a shared reader; a loop whose stage owns
            // an output (D-87).
            let mut base = component("base");
            let cmd = text_out(&mut base, "/cmd");
            let speed = crom::SharedBytes::new("speed", 64).unwrap();
            let mut control = base.activity("control", hz(500.0)).unwrap();
            control.step((cmd, speed.reader().unwrap()), never).unwrap();
            let mut sensor = component("sensor");
            let scan = text_out(&mut sensor, "/scan");
            let filter = component("filter");
            let mut rt = crom::Chain::new("rt", hz(200.0));
            // A stage that runs on a trigger the one before it may raise (D-144).
            let news = rt.trigger("news");
            rt.add(&sensor, scan, never).unwrap().cycle("rt").raises(&news);
            rt.add(&filter, (), never).unwrap().cycle("rt").hz(50.0).on(&news).at_most(100.0);
            // A guarded state the activity and the loop share (D-98).
            let grid = crom::Guarded::new("grid", 0u8, &[control.owner(), rt.owner()]).unwrap();
            grid.max_hold(std::time::Duration::from_micros(300)).unwrap();
            // And one nobody is declared for: anybody's, so of every cycle (a blackboard).
            let board = crom::Guarded::new("board", 0u8, &[]).unwrap();
            board.max_hold(std::time::Duration::from_micros(50)).unwrap();
            // And a family (D-150): one of it, already made, is said with it.
            let states = crom::Guarded::new("state*", 0u8, &[]).unwrap();
            states.max_hold(std::time::Duration::from_micros(700)).unwrap();
            let _pose = crom::Guarded::new("state_pose", 0u8, &[]).unwrap();
            crom::run(&[&base], vec![control], vec![rt]).unwrap();
        }
        "shared_state" => {
            // A state of several components (EasyNav's navigation state): each says it uses it.
            let base = component("base");
            let sensor = component("sensor");
            let lone = component("lone");
            let mut control = base.activity("control", hz(500.0)).unwrap();
            control.step((), never).unwrap();
            let mut idle = lone.activity("idle", hz(10.0)).unwrap();
            idle.step((), never).unwrap();
            let mut rt = crom::Chain::new("rt", hz(200.0));
            rt.add(&sensor, (), never).unwrap().cycle("rt");
            let grid = base.guarded("grid", 0u8).unwrap();
            sensor.uses(&grid);
            let board = crom::Guarded::new("board*", 0u8, &[]).unwrap();
            board.max_hold(Duration::from_micros(80)).unwrap();
            // Per holder (D-139): the activity never holds it, the chain holds it longer, and
            // the transitions of base (its own thread) shorter.
            board.max_hold_of("/base:control", Duration::ZERO).unwrap();
            board.max_hold_of("rt", Duration::from_micros(120)).unwrap();
            board.max_hold_of("/base", Duration::from_micros(30)).unwrap();
            base.uses(&board);
            sensor.uses(&board);
            crom::run(&[&base, &sensor, &lone], vec![control, idle], vec![rt]).unwrap();
        }
        // D-174: a declared schedule is the component's own cycle, as a run of the component by
        // its clock (D-173 rule 3).
        "declared" | "own_cycle" => {
            let mut c = component("listener");
            let input = text_in(&mut c, "/chatter");
            let out = text_out(&mut c, "/heard");
            let schedule = hz(10.0).on_new_data().at_most(50.0).deadline(Duration::from_millis(20));
            if which == "declared" {
                let mut own = c.schedule(schedule).unwrap();
                own.step((input, out), never).unwrap();
                crom::run(&[&c], vec![own], vec![]).unwrap();
            } else {
                c.run(schedule, (input, out), never).unwrap();
            }
        }
        "single_activity" => {
            // 8.25 rule 1: one activity owns every topic of its component, named or not; of two,
            // each owns what it names.
            let mut one = component("one");
            let _a = text_in(&mut one, "/a");
            let _b = text_out(&mut one, "/b");
            let mut alone = one.activity("alone", hz(10.0)).unwrap();
            alone.step((), never).unwrap();
            let mut two = component("two");
            let _c = text_out(&mut two, "/c");
            let mut first = two.activity("first", hz(10.0)).unwrap();
            first.step((), never).unwrap();
            let mut second = two.activity("second", hz(5.0)).unwrap();
            second.step((), never).unwrap();
            crom::run(&[&one, &two], vec![alone, first, second], vec![]).unwrap();
        }
        "asked_rates" => {
            // Stages whose rates are asked (D-147): one that can be, and one that cannot yet.
            let (a, b, late) = (component("a"), component("b"), component("late"));
            let mut sequence = crom::Sequence::new();
            let news = sequence.trigger("news");
            sequence.add(&a, (), never).unwrap().raises(&news);
            sequence.add(&b, (), never).unwrap().hz_from(|| 20.0).on(&news).at_most_from(|| 40.0);
            sequence.add(&late, (), never).unwrap().hz_from(|| 0.0);
            sequence.run(hz(100.0)).unwrap();
        }
        "on_requests" => {
            // Steps woken by requests (D-181): without at_most no least gap is said; with it, its
            // gap, also when at_most is said before on_request; one on data keeps the period of
            // its chain as its gap.
            let (mut s, mut l, mut d) = (component("served"), component("limited"), component("data"));
            let served = s.serve_bytes("/add", "t/srv/Add", Options::default()).unwrap();
            let limited = l.serve_bytes("/sum", "t/srv/Add", Options::default()).unwrap();
            let input = text_in(&mut d, "/chatter");
            let mut chain = crom::Chain::new("serve", hz(10.0));
            chain.add(&s, served, never).unwrap().on_request();
            chain.add(&l, limited, never).unwrap().on_request().at_most(20.0);
            chain.add(&d, input, never).unwrap().on_new_data();
            chain.run_alone().unwrap();
        }
        "slow_start" => {
            let mut c = component("slow");
            let mut out = text_out(&mut c, "/slow");
            // Loading a map, say: nothing declared for a while.
            std::thread::sleep(Duration::from_millis(1500));
            c.run(hz(20.0), &mut out, never).unwrap();
        }
        other => panic!("no program {other}"),
    }
}

#[test]
fn program() {
    if let Ok(which) = std::env::var(PROGRAM) {
        run_program(&which);
    }
}

struct Described {
    output: Output,
    took: Duration,
    real: PathBuf,
}

impl Drop for Described {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.real);
    }
}

impl Described {
    fn stdout(&self) -> String {
        String::from_utf8_lossy(&self.output.stdout).into_owned()
    }
}

fn describe(which: &str, how: &[(&str, &str)], args: &[&str]) -> Described {
    let real = real_domain();
    let mut c = Command::new(std::env::current_exe().unwrap());
    c.args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .args(args)
        .env(PROGRAM, which)
        .env("CROM_TEST_DOMAIN", &real)
        .env_remove("CROM_DESCRIBE")
        .stdin(Stdio::null());
    for (k, v) in how {
        c.env(k, v);
    }
    let started = Instant::now();
    let mut child = c.stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().unwrap();
    // Read while it runs: a program that prints a lot must never wait for us to read.
    let drain = |mut from: Box<dyn std::io::Read + Send>| {
        std::thread::spawn(move || {
            let mut all = Vec::new();
            let _ = from.read_to_end(&mut all);
            all
        })
    };
    let out = drain(Box::new(child.stdout.take().unwrap()));
    let err = drain(Box::new(child.stderr.take().unwrap()));
    let deadline = started + Duration::from_secs(20);
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break status;
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            panic!("{which} did not describe itself in 20 s");
        }
        std::thread::sleep(Duration::from_millis(20));
    };
    let output = Output { status, stdout: out.join().unwrap(), stderr: err.join().unwrap() };
    Described { output, took: started.elapsed(), real }
}

fn get<'a>(node: &'a Yaml, path: &[&str]) -> Option<&'a Yaml> {
    let mut at = node;
    for key in path {
        let Yaml::Map(entries) = at else { return None };
        at = &entries.iter().find(|(k, _)| k == key)?.1;
    }
    Some(at)
}

fn scalar<'a>(node: &'a Yaml, path: &[&str]) -> &'a str {
    match get(node, path) {
        Some(Yaml::Scalar(s)) => s,
        other => panic!("{path:?}: {other:?}"),
    }
}

fn keys(node: &Yaml, path: &[&str]) -> Vec<String> {
    match get(node, path) {
        Some(Yaml::Map(entries)) => entries.iter().map(|(k, _)| k.clone()).collect(),
        other => panic!("{path:?}: {other:?}"),
    }
}

// The description in `text`, after whatever else the program wrote before it.
fn description(text: &str) -> Yaml {
    let start = text.find("# What this program declares").unwrap_or_else(|| panic!("no description in {text:?}"));
    parse(&text[start..]).unwrap()
}

fn nothing_left(real: &Path) {
    // The real domain was not touched, and the domain of the description is gone.
    assert!(!real.exists() || std::fs::read_dir(real).unwrap().next().is_none(), "{}", real.display());
    let leftovers: Vec<_> = std::fs::read_dir("/dev/shm")
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.starts_with("crom-describe-") && !n.starts_with("crom-describe-test-"))
        .collect();
    // Other tests may be describing at the same time: only those of finished children count.
    for name in leftovers {
        let pid: u32 = name.split('-').nth(2).and_then(|p| p.parse().ok()).unwrap_or(0);
        assert!(Path::new(&format!("/proc/{pid}")).exists(), "left behind: {name}");
    }
}

#[test]
fn a_component_says_its_cycle_ports_and_parameters_and_nothing_runs() {
    for how in [&[("CROM_DESCRIBE", "1")][..], &[][..]] {
        let args: &[&str] = if how.is_empty() { &["--", "--crom-describe"] } else { &[] };
        let d = describe("controller", how, args);
        assert!(d.output.status.success(), "{how:?}: {}", String::from_utf8_lossy(&d.output.stderr));
        assert!(d.took < Duration::from_secs(5), "{:?}", d.took);
        let y = description(&d.stdout());
        assert_eq!(scalar(&y, &["crom__describe", "version"]), "3");
        // What runs it: this test binary.
        let exe = std::env::current_exe().unwrap();
        let exe = exe.file_name().unwrap().to_string_lossy();
        assert_eq!(crom::yaml::unquoted(scalar(&y, &["crom__describe", "program"])), exe);
        let c = ["/controller", "crom"];
        assert_eq!(scalar(&y, &[c[0], c[1], "cycle", "period"]), "10ms");
        assert_eq!(scalar(&y, &[c[0], c[1], "cycle", "deadline"]), "5ms");
        assert_eq!(keys(&y, &[c[0], c[1], "inputs"]), ["/odom", "/plain", "/scan"]);
        assert_eq!(scalar(&y, &[c[0], c[1], "inputs", "/scan", "type"]), "t/msg/Text");
        assert!(scalar(&y, &[c[0], c[1], "inputs", "/scan", "hash"]).starts_with("RIHS01_"));
        assert_eq!(scalar(&y, &[c[0], c[1], "inputs", "/scan", "max_age"]), "150ms");
        assert_eq!(scalar(&y, &[c[0], c[1], "inputs", "/odom", "max_age"]), "1500us");
        // Without a contract, none is said.
        assert!(get(&y, &[c[0], c[1], "inputs", "/plain", "max_age"]).is_none());
        // Wait-free reads, where asked (D-177).
        assert_eq!(scalar(&y, &[c[0], c[1], "inputs", "/plain", "wait_free"]), "true");
        assert!(get(&y, &[c[0], c[1], "inputs", "/scan", "wait_free"]).is_none());
        assert_eq!(keys(&y, &[c[0], c[1], "outputs"]), ["/cmd_vel"]);
        assert_eq!(scalar(&y, &[c[0], c[1], "outputs", "/cmd_vel", "local"]), "true");
        assert_eq!(scalar(&y, &[c[0], c[1], "outputs", "/cmd_vel", "valid_for"]), "300ms");
        assert!(get(&y, &[c[0], c[1], "outputs", "/scan"]).is_none());
        // Limits under crom, values as a parameter file has them.
        assert_eq!(keys(&y, &[c[0], c[1], "parameters"]), ["gain"]);
        assert_eq!(
            get(&y, &[c[0], c[1], "parameters", "gain", "range"]),
            Some(&Yaml::List(vec!["0.0".into(), "10.0".into()]))
        );
        assert_eq!(scalar(&y, &[c[0], c[1], "parameters", "gain", "read_only"]), "true");
        let p = [c[0], "ros__parameters"];
        assert_eq!(keys(&y, &p), ["gain", "ids", "label", "max_speed"]);
        assert_eq!(scalar(&y, &[p[0], p[1], "max_speed"]), "1.5");
        assert_eq!(scalar(&y, &[p[0], p[1], "gain"]), "2");
        assert_eq!(crom::yaml::unquoted(scalar(&y, &[p[0], p[1], "label"])), "a \"quoted\" one");
        assert_eq!(get(&y, &[p[0], p[1], "ids"]), Some(&Yaml::List(vec!["1".into(), "2".into()])));
        // Nothing of the services every node has.
        assert!(get(&y, &[c[0], c[1], "services"]).is_none(), "{}", d.stdout());
        nothing_left(&d.real);
    }
}

#[test]
fn every_component_of_the_process_is_there_also_one_made_after_the_first_started() {
    let d = describe("two_components", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let y = description(&d.stdout());
    assert_eq!(keys(&y, &[]), ["crom__describe", "/first", "/second"]);
    assert_eq!(scalar(&y, &["/first", "crom", "cycle", "period"]), "100ms");
    assert_eq!(scalar(&y, &["/first", "crom", "cycle", "deadline"]), "100ms");
    assert_eq!(keys(&y, &["/first", "crom", "outputs"]), ["/first"]);
    assert_eq!(scalar(&y, &["/second", "crom", "cycle", "period"]), "250ms");
    assert_eq!(keys(&y, &["/second", "crom", "cycles"]), ["fast"]);
    assert_eq!(scalar(&y, &["/second", "crom", "cycles", "fast", "period"]), "1ms");
    assert_eq!(scalar(&y, &["/second", "crom", "cycles", "fast", "deadline"]), "1ms");
    assert_eq!(scalar(&y, &["/second", "crom", "cycles", "fast", "start"]), "inactive");
    assert_eq!(keys(&y, &["/second", "crom", "inputs"]), ["/fast", "/first"]);
    assert!(get(&y, &["/second", "ros__parameters"]).is_none());
    nothing_left(&d.real);
}

#[test]
fn activities_and_chains_say_what_is_their_own() {
    let d = describe("activities", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let text = d.stdout();
    let y = description(&text);
    assert_eq!(keys(&y, &["/base", "crom", "cycles"]), ["control"], "{text}");
    assert_eq!(scalar(&y, &["/base", "crom", "cycles", "control", "period"]), "2ms");
    let owns = |path: &[&str]| match get(&y, path) {
        Some(Yaml::List(items)) => items.iter().map(|i| crom::yaml::unquoted(i).into_owned()).collect::<Vec<_>>(),
        other => panic!("{path:?}: {other:?} in {text}"),
    };
    assert_eq!(owns(&["/base", "crom", "cycles", "control", "owns"]), ["output /cmd", "shared reader speed"]);
    assert_eq!(owns(&["/sensor", "crom", "cycles", "rt", "chains"]), ["rt"]);
    assert_eq!(owns(&["/sensor", "crom", "cycles", "rt", "owns"]), ["output /scan"]);
    // The triggers of the loop: who may raise them, who runs on them and how often at most.
    assert_eq!(owns(&["/sensor", "crom", "cycles", "rt", "raises"]), ["news"]);
    assert_eq!(owns(&["/filter", "crom", "cycles", "rt", "sources"]), ["chain trigger news"]);
    assert_eq!(scalar(&y, &["/filter", "crom", "cycles", "rt", "min_gap"]), "10ms", "{text}");
    assert_eq!(scalar(&y, &["/filter", "crom", "cycles", "rt", "period"]), "20ms", "{text}");
    assert!(get(&y, &["/sensor", "crom", "cycles", "rt", "sources"]).is_none(), "{text}");
    // A step of a chain runs by the thread of its chain: its contract says how (D-167).
    assert_eq!(scalar(&y, &["/sensor", "crom", "cycles", "rt", "deadline"]), "5ms", "{text}");
    // What they may hold: the activity by its cycle, the loop by each of its stages, with the
    // most each is held where declared (D-139). A guarded state nobody was declared for may be
    // held by any thread of the process: open.
    let held = |node: &str, cycle: &str| keys(&y, &[node, "crom", "cycles", cycle, "locks"]);
    for (node, cycle) in [("/base", "control"), ("/sensor", "rt"), ("/filter", "rt")] {
        assert_eq!(held(node, cycle), ["board", "grid", "state*"], "{text}");
        assert_eq!(scalar(&y, &[node, "crom", "cycles", cycle, "locks", "grid"]), "300us", "{text}");
        assert_eq!(scalar(&y, &[node, "crom", "cycles", cycle, "locks", "board"]), "50us open", "{text}");
        assert_eq!(scalar(&y, &[node, "crom", "cycles", cycle, "locks", "state*"]), "700us open", "{text}");
    }
    nothing_left(&d.real);
}

// A state used by several components is declared in full: their cycles hold it, nobody
// else's, and it is not open (D-167).
#[test]
fn a_state_used_by_several_components_is_held_by_their_cycles_only() {
    let d = describe("shared_state", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let text = d.stdout();
    let y = description(&text);
    for (node, cycle, board) in [("/base", "control", "0ns"), ("/sensor", "rt", "120us")] {
        assert_eq!(keys(&y, &[node, "crom", "cycles", cycle, "locks"]), ["board*", "grid"], "{text}");
        assert_eq!(scalar(&y, &[node, "crom", "cycles", cycle, "locks", "board*"]), board, "{text}");
        assert_eq!(scalar(&y, &[node, "crom", "cycles", cycle, "locks", "grid"]), "unknown", "{text}");
    }
    assert!(get(&y, &["/lone", "crom", "cycles", "idle", "locks"]).is_none(), "{text}");
    // The thread that drives the life cycles holds what the transitions of each use (8.9):
    // what was declared for the component, or for the state.
    for (node, board) in [("/base", "30us"), ("/sensor", "80us")] {
        assert_eq!(keys(&y, &[node, "crom", "transitions", "locks"]), ["board*", "grid"], "{text}");
        assert_eq!(scalar(&y, &[node, "crom", "transitions", "locks", "board*"]), board, "{text}");
        assert_eq!(scalar(&y, &[node, "crom", "transitions", "locks", "grid"]), "unknown", "{text}");
    }
    assert!(get(&y, &["/lone", "crom", "transitions"]).is_none(), "{text}");
    nothing_left(&d.real);
}

#[test]
fn a_declared_schedule_is_described_as_the_cycle_of_its_component() {
    let of = |which: &str| {
        let d = describe(which, &[("CROM_DESCRIBE", "1")], &[]);
        assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
        let text = d.stdout();
        nothing_left(&d.real);
        // One cycle, `/listener` (no `/listener:listener`), and no cycle that only drives.
        let y = description(&text);
        assert_eq!(scalar(&y, &["/listener", "crom", "cycle", "period"]), "100ms", "{text}");
        assert!(get(&y, &["/listener", "crom", "cycles"]).is_none(), "{text}");
        assert!(!text.contains("listener:listener"), "{text}");
        // The program line names the test that ran: only the components are compared.
        text.split_once("\n/listener:").map(|(_, rest)| rest.to_string()).unwrap_or_else(|| panic!("{text}"))
    };
    // The same, and every port of the component is its own (8.25 rule 1), given to its step or not.
    let declared = of("declared");
    assert!(declared.contains("      owns: [\"input /chatter\", \"output /heard\"]\n"), "{declared}");
    assert_eq!(declared, of("own_cycle"));
}

#[test]
fn a_single_activity_owns_every_topic_of_its_component() {
    let d = describe("single_activity", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let text = d.stdout();
    let y = description(&text);
    let owns = |path: &[&str]| match get(&y, path) {
        Some(Yaml::List(items)) => items.iter().map(|i| crom::yaml::unquoted(i).into_owned()).collect::<Vec<_>>(),
        other => panic!("{path:?}: {other:?} in {text}"),
    };
    assert_eq!(owns(&["/one", "crom", "cycles", "alone", "owns"]), ["input /a", "output /b"]);
    // Of two, neither is given what the other may name.
    for activity in ["first", "second"] {
        assert!(get(&y, &["/two", "crom", "cycles", activity, "owns"]).is_none(), "{text}");
    }
    nothing_left(&d.real);
}

#[test]
fn a_rate_that_is_asked_is_said_as_it_would_be_now() {
    let d = describe("asked_rates", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let text = d.stdout();
    let y = description(&text);
    let of = |node: &str, key: &str| scalar(&y, &[node, "crom", "cycle", key]).to_string();
    assert_eq!((of("/b", "period"), of("/b", "min_gap")), ("50ms".into(), "25ms".into()), "{text}");
    // One it cannot give yet: that of its sequence.
    assert_eq!(of("/late", "period"), "10ms", "{text}");
    nothing_left(&d.real);
}

#[test]
fn a_step_on_requests_without_at_most_says_no_least_gap() {
    let d = describe("on_requests", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let text = d.stdout();
    let y = description(&text);
    let gap = |node: &str| {
        get(&y, &[node, "crom", "cycle", "min_gap"])
            .map(|_| scalar(&y, &[node, "crom", "cycle", "min_gap"]).to_string())
    };
    assert_eq!(gap("/served"), None, "{text}");
    assert_eq!(gap("/limited").as_deref(), Some("50ms"), "{text}");
    assert_eq!(gap("/data").as_deref(), Some("100ms"), "{text}");
    nothing_left(&d.real);
}

#[test]
fn services_and_actions_are_said_by_name_without_their_parts() {
    let d = describe("services", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let y = description(&d.stdout());
    let s = ["/server", "crom"];
    assert_eq!(keys(&y, &[s[0], s[1], "services"]), ["/add"]);
    assert_eq!(scalar(&y, &[s[0], s[1], "services", "/add", "type"]), "t/srv/Add");
    assert!(scalar(&y, &[s[0], s[1], "services", "/add", "hash"]).starts_with("RIHS01_"));
    assert_eq!(keys(&y, &[s[0], s[1], "clients"]), ["/ask"]);
    assert_eq!(keys(&y, &[s[0], s[1], "actions"]), ["/count"]);
    assert_eq!(scalar(&y, &[s[0], s[1], "actions", "/count", "type"]), "t/action/Count");
    assert_eq!(keys(&y, &[s[0], s[1], "action_clients"]), ["/other_count"]);
    // A managed component has the services of its life cycle: not part of what it declares.
    assert!(get(&y, &[s[0], s[1], "inputs"]).is_none(), "{}", d.stdout());
    assert!(get(&y, &[s[0], s[1], "outputs"]).is_none(), "{}", d.stdout());
    nothing_left(&d.real);
}

#[test]
fn to_a_file_the_description_is_alone_whatever_the_program_prints() {
    let dir = real_domain();
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("noisy.yaml");
    let d = describe("noisy", &[("CROM_DESCRIBE", file.to_str().unwrap())], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    assert!(d.stdout().contains("something the program prints"));
    assert!(!d.stdout().contains("What this program declares"));
    let text = std::fs::read_to_string(&file).unwrap();
    assert!(text.starts_with("# What this program declares"), "{text}");
    assert_eq!(keys(&parse(&text).unwrap(), &["/noisy", "crom", "outputs"]), ["/noise"]);
    let _ = std::fs::remove_dir_all(&dir);

    // A file that cannot be written: said, and a failure.
    let d = describe("noisy", &[("CROM_DESCRIBE", "/nonexistent/dir/d.yaml")], &[]);
    assert_eq!(d.output.status.code(), Some(1));
    let err = String::from_utf8_lossy(&d.output.stderr);
    assert!(err.contains("crom: --crom-describe: cannot write /nonexistent/dir/d.yaml"), "{err}");
    nothing_left(&d.real);
}

#[test]
fn to_a_directory_each_process_writes_its_own_file_whole() {
    let dir = real_domain().with_extension("dir");
    std::fs::create_dir_all(&dir).unwrap();
    let target = format!("{}/", dir.display());
    let one = describe("noisy", &[("CROM_DESCRIBE", &target)], &[]);
    let two = describe("controller", &[("CROM_DESCRIBE", &target)], &[]);
    for d in [&one, &two] {
        assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
        assert!(!d.stdout().contains("What this program declares"));
    }
    let mut names: Vec<String> =
        std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
    names.sort();
    // One file per process, named by its pid, and nothing half written.
    assert_eq!(names.len(), 2, "{names:?}");
    assert!(names.iter().all(|n| n.ends_with(".yaml") && n.trim_end_matches(".yaml").parse::<u32>().is_ok()));
    let mut components: Vec<String> = names
        .iter()
        .flat_map(|n| keys(&parse(&std::fs::read_to_string(dir.join(n)).unwrap()).unwrap(), &[]))
        .filter(|k| k != "crom__describe")
        .collect();
    components.sort();
    assert_eq!(components, ["/controller", "/noisy"]);
    let _ = std::fs::remove_dir_all(&dir);

    // A directory that is not there: said, and a failure.
    let d = describe("noisy", &[("CROM_DESCRIBE", "/nonexistent/dir/")], &[]);
    assert_eq!(d.output.status.code(), Some(1));
    let err = String::from_utf8_lossy(&d.output.stderr);
    assert!(err.contains("crom: --crom-describe: cannot write /nonexistent/dir/"), "{err}");
    nothing_left(&d.real);
}

#[test]
fn a_program_that_never_starts_a_cycle_says_nothing_and_ends_as_it_would() {
    let d = describe("no_cycle", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success());
    assert!(d.stdout().contains("done without cycles"));
    assert!(!d.stdout().contains("What this program declares"));
}

#[test]
fn without_being_asked_nothing_changes() {
    for value in ["", "0"] {
        let d = describe("no_cycle", &[("CROM_DESCRIBE", value)], &[]);
        assert!(d.output.status.success());
        // It joined the domain it was given.
        assert!(d.real.join("endpoints").exists() || d.real.exists(), "{value:?}");
    }
}

#[test]
fn a_program_with_a_loop_of_its_own_is_described_once_it_is_quiet_and_stopped() {
    let d = describe("own_loop", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    assert!(d.took >= Duration::from_secs(3) && d.took < Duration::from_secs(8), "{:?}", d.took);
    let y = description(&d.stdout());
    assert_eq!(keys(&y, &["/looper", "crom", "outputs"]), ["/chained"]);
    assert!(get(&y, &["/looper", "crom", "cycle"]).is_none());
    // It ran meanwhile, in its own domain, and stopped there.
    let before = &d.stdout()[..d.stdout().find("# What this program declares").unwrap()];
    assert!(before.matches("published").count() >= 20, "{before}");
    assert!(!d.stdout()[d.stdout().find("# What").unwrap()..].contains("published"));
    nothing_left(&d.real);
}

#[test]
fn what_a_program_prints_never_lands_inside_or_after_its_description() {
    let d = describe("chatty", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let out = d.stdout();
    let y = description(&out);
    assert_eq!(keys(&y, &["/chatty", "crom", "outputs"]), ["/said"]);
    let after = &out[out.find("# What this program declares").unwrap()..];
    assert!(!after.contains("talking"), "{after}");
    nothing_left(&d.real);
}

#[test]
fn a_program_waiting_for_what_is_not_there_is_described_too() {
    let d = describe("waits", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let y = description(&d.stdout());
    assert_eq!(keys(&y, &["/asker", "crom", "clients"]), ["/nobody_serves"]);
    nothing_left(&d.real);
}

#[test]
fn a_sequence_says_every_stage_with_its_cycle() {
    let d = describe("sequence", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    assert!(d.took < Duration::from_secs(3), "{:?}", d.took);
    let y = description(&d.stdout());
    assert_eq!(keys(&y, &[]), ["crom__describe", "/controller", "/sensor"]);
    assert_eq!(scalar(&y, &["/sensor", "crom", "cycle", "period"]), "10ms");
    assert!(get(&y, &["/controller", "crom", "cycle"]).is_none());
    assert_eq!(scalar(&y, &["/controller", "crom", "cycles", "fast", "period"]), "20ms");
    assert_eq!(scalar(&y, &["/controller", "crom", "inputs", "/reading", "max_age"]), "30ms");
    nothing_left(&d.real);
}

#[test]
fn a_program_that_takes_its_time_to_start_its_cycle_is_described_whole() {
    let d = describe("slow_start", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success(), "{}", String::from_utf8_lossy(&d.output.stderr));
    let y = description(&d.stdout());
    assert_eq!(scalar(&y, &["/slow", "crom", "cycle", "period"]), "50ms");
    assert_eq!(keys(&y, &["/slow", "crom", "outputs"]), ["/slow"]);
    nothing_left(&d.real);
}

#[test]
fn what_killed_describing_programs_left_is_cleaned_up() {
    // A process that is gone, and the domain it would have left.
    let mut gone = Command::new("true").spawn().unwrap();
    let pid = gone.id();
    gone.wait().unwrap();
    let left = PathBuf::from(format!("/dev/shm/crom-describe-{pid}-1"));
    std::fs::create_dir_all(left.join("endpoints")).unwrap();
    // One of a process that is alive stays.
    let alive = PathBuf::from(format!("/dev/shm/crom-describe-{}-1", std::process::id()));
    std::fs::create_dir_all(&alive).unwrap();
    let d = describe("controller", &[("CROM_DESCRIBE", "1")], &[]);
    assert!(d.output.status.success());
    assert!(!left.exists());
    assert!(alive.exists());
    std::fs::remove_dir_all(&alive).unwrap();
}
