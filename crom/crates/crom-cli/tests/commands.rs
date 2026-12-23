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

//! `crom` as it is typed: each command, run as a process on a domain with two components
//! and no daemon, says what it should, with its exit status.

use crom::{Component, Domain, Options, Value};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Instant;

const TEXT: &str = "t/msg/Text";
const ID: u32 = 83;

struct Place {
    dir: PathBuf,
}

impl Place {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let n = N.fetch_add(1, Ordering::Relaxed);
        let dir = PathBuf::from(format!("/dev/shm/crom-cli-commands-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Place { dir }
    }

    fn component(&self, namespace: &str, name: &str) -> Component<MemorySource> {
        let mut s = MemorySource::new();
        s.insert(TEXT, "string data");
        let domain = Domain::with_dir(ID, &self.dir).unwrap();
        Component::builder(name).namespace(namespace).domain(domain).interfaces(s).build().unwrap()
    }

    // `crom <words>`: whether it went well, and what it said (out, then err).
    fn crom(&self, words: &str) -> (bool, String, String) {
        let words = words.replace("DIR", &self.dir.display().to_string());
        let started = Instant::now();
        let out = Command::new(env!("CARGO_BIN_EXE_crom"))
            .args(words.split_whitespace())
            .env("ROS_DOMAIN_ID", ID.to_string())
            .env("CROM_SHM_DIR", &self.dir)
            .env("CROM_AUTOSTART", "0")
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", self.dir.join("no-security"))
            .env("NO_COLOR", "1")
            // What the black box keeps goes here, not to the home of whoever runs the tests.
            .env("XDG_STATE_HOME", self.dir.join("state"))
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .output()
            .unwrap();
        let (stdout, stderr) =
            (String::from_utf8_lossy(&out.stdout).into_owned(), String::from_utf8_lossy(&out.stderr).into_owned());
        eprintln!(
            "=== crom {words} ({} ms, {}):\n{stdout}--- err:\n{stderr}",
            started.elapsed().as_millis(),
            out.status
        );
        (out.status.success(), stdout, stderr)
    }

    // `crom <words>` goes well, and says all of `what` on its output.
    fn says(&self, words: &str, what: &[&str]) -> String {
        let (ok, out, err) = self.crom(words);
        assert!(ok, "crom {words} failed: {err}");
        for w in what {
            assert!(out.contains(w), "crom {words} does not say '{w}':\n{out}");
        }
        out
    }

    // `crom <words>` fails with status 1 and says `why` on its errors, nothing on its output.
    fn refuses(&self, words: &str, why: &str) {
        let (ok, out, err) = self.crom(words);
        assert!(!ok && out.is_empty(), "crom {words} did not fail: {out}");
        assert!(err.starts_with("crom: ") && err.contains(why), "crom {words}: {err}");
    }

    // Two components: /talker writes /chatter, /robot/listener reads it.
    fn two(&self) -> (Component<MemorySource>, Component<MemorySource>, crom::DynOut, crom::DynIn) {
        let mut talker = self.component("/", "talker");
        let mut listener = self.component("/robot", "listener");
        let mut out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
        let input = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
        out.set(&Value::Struct(vec![Value::String("hello".into())])).unwrap();
        (talker, listener, out, input)
    }
}

impl Drop for Place {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

const NO_DAEMON: &str = "cromd is not running";

#[test]
fn what_runs_is_seen_by_every_listing() {
    let p = Place::new();
    let _two = p.two();
    let pid = std::process::id().to_string();
    p.says("ps", &["/robot/listener  local", "/talker          local", &pid, NO_DAEMON]);
    p.says("ps --json", &["\"daemon\":false", "\"node\":\"/talker\",\"where\":\"local\""]);
    p.says("top --once --period 0.05", &["/chatter  t/msg/Text  1   1", "14 B", NO_DAEMON]);
    p.says("top --once --json --period 0.05", &["\"topic\":\"/chatter\",\"type\":\"t/msg/Text\",\"writers\":1"]);
    // What it costs (D-154): this process holds both components.
    p.says("usage --once --period 0.1", &["(this machine)", "cpu ", "memory ", "/robot/listener /talker"]);
    p.says(
        "usage --once --json --period 0.1",
        &["\"version\":1", "\"local\":true", "\"nodes\":[\"/robot/listener\",\"/talker\"]"],
    );
    // The graph, every way it is drawn: not a terminal, so once and not live.
    for words in ["graph", "graph --table"] {
        p.says(words, &["/talker  /chatter  /robot/listener  shm", NO_DAEMON]);
    }
    p.says("graph --once", &["/talker", "─/chatter─", "/robot/listener", "2 components and nodes, 1 links"]);
    p.says("graph --dot", &["digraph crom {", "\"/talker\" -> \"/robot/listener\" [label=\"/chatter (shm)\"];"]);
    p.says(
        "graph --json",
        &["{\"from\":\"/talker\",\"topic\":\"/chatter\",\"to\":\"/robot/listener\",\"via\":\"shm\"}"],
    );
    // Why, of a full name and of a relative one.
    for words in ["why /chatter", "why chatter"] {
        p.says(words, &["/chatter: problems found", "writer /talker: 1 publications", "read by /robot/listener"]);
    }
    p.says("why /nothing", &["/nothing: nobody declares this topic"]);
    // The listings of ROS 2, as text and as what the core says.
    assert_eq!(p.says("topic list", &[]), "/chatter\n");
    assert_eq!(p.says("topic list -t", &[]), "/chatter [t/msg/Text]\n");
    p.says("topic list --json", &["{\"name\":\"/chatter\",\"types\":[\"t/msg/Text\"],\"origins\":[\"crom\"]}"]);
    p.says(
        "topic info /chatter",
        &["Type: t/msg/Text", "Publishers: 1\n  /talker (pid", "Subscribers: 1\n  /robot/listener"],
    );
    p.says("topic info /chatter --json", &["\"topic\":\"/chatter\"", "\"publishers\":[{"]);
    assert_eq!(p.says("node list", &[]), "/robot/listener\n/talker\n");
    p.says("node list --json", &["{\"name\":\"/talker\",\"origin\":\"crom\",\"machine\":\"local\"}"]);
    assert_eq!(p.says("service list", &[]), "");
    assert_eq!(p.says("action list -t", &[]), "");
    p.says("service list --json", &["\"services\":[]"]);
    p.says("action list --json", &["\"actions\":[]"]);
    // No cycles run: no life cycles to list, and none to get or set.
    p.says("lifecycle list", &["COMPONENT  WHERE  PID  STATE"]);
    p.says("lifecycle list --json", &["\"components\":[]"]);
    p.refuses("lifecycle get /talker", "no component called '/talker' runs cycles here");
    p.refuses("lifecycle get /talker --json", "no component called '/talker' runs cycles here");
    p.refuses("lifecycle set /talker configure", "no local component called '/talker' is running cycles");
    p.refuses("param get /talker x --timeout 0.1", "/talker has no parameters");
}

#[test]
fn a_domain_with_nothing_declared_says_so_and_does_not_fail() {
    let p = Place::new();
    p.says("ps", &["COMPONENT", NO_DAEMON]);
    p.says("clock", &["Source: system", "Daemon: none"]);
    p.says("clock --json", &["\"source\":\"system\"", "\"daemon\":null"]);
    p.says("schedule", &["no schedule"]);
    p.says("fault list", &["no faults"]);
    p.says("blackbox", &["the black box is off"]);
    p.says("blackbox incidents", &["no incidents kept"]);
    p.says("blackbox incidents --json", &["\"incidents\":[]"]);
    p.says("seal", &["domain 83 is not sealed"]);
    p.says("trace stats", &["no spans"]);
    p.says("trace gantt", &["no spans"]);
    p.says("daemon", &["no cromd serves domain 83"]);
    p.says("daemon stop", &["nothing to stop"]);
    // What needs a daemon, or a table nobody loaded, is an error that says what to do.
    p.refuses("mode", "no modes in this domain here (crom mode load)");
    p.refuses("mode --json", "no modes in this domain here");
    p.refuses("mode log", "no modes in this domain here");
    p.refuses("mode set safe_stop", "no cromd serves this domain here");
    p.refuses("restart", "nothing is restarted in this domain (crom restart load)");
    p.refuses("clock pin sim", "a pin lasts as long as the daemon");
    p.refuses("clock unpin", "a pin lasts as long as the daemon");
}

#[test]
fn what_is_changed_from_the_command_line_reads_back() {
    let p = Place::new();
    let _two = p.two();
    // Faults: made, listed, cleared by topic and all.
    p.says("fault /chatter drop 50%", &["fault: /chatter drop 50% (seed 1), until cleared"]);
    p.says("fault /chatter delay 20ms", &["fault: /chatter delay 20ms"]);
    let listed = p.says("fault list", &["/chatter  drop 50%", "/chatter  delay 20ms"]);
    assert_eq!(listed.lines().count(), 2, "{listed}");
    p.says("fault clear /chatter", &["no faults on /chatter"]);
    p.says("fault list", &["no faults"]);
    p.says("fault clock reset", &["the time of domain 83 started again (epoch 0 -> "]);
    p.says("fault clear", &["no faults"]);
    // The black box: on, a mark, off; kept where the state of this user goes.
    p.says("blackbox on", &["the black box is on", "state/crom/blackbox/83"]);
    p.says("blackbox", &["nothing in the black box"]);
    p.says("blackbox mark testing", &["marked: an incident is kept in 5 s"]);
    p.says("blackbox off", &["the black box is off; what it kept stays in"]);
    p.says("blackbox", &["the black box is off"]);
    // Modes the domain has, with no daemon to keep them: shown, in ps too, cleared.
    let domain = Domain::with_dir(ID, &p.dir).unwrap();
    std::fs::write(domain.modes_table(), "mode\tnominal\nactive\tnominal\t/talker\nmode\tsafe_stop\n").unwrap();
    p.says("mode", &["1. nominal (initial): /talker", "2. safe_stop (safe)"]);
    p.says("mode --json", &["nominal", "safe_stop"]);
    p.says("ps", &["mode: none yet (no cromd keeps the modes)", "/talker"]);
    p.refuses("mode set flying", "no mode 'flying' (there are: nominal, safe_stop)");
    p.says("mode clear", &["no modes: the components are left as they are"]);
    p.refuses("mode", "no modes in this domain here");
    // The rest of the tables: cleared, said.
    p.says("schedule clear", &["no schedule"]);
    p.says("restart clear", &["nothing restarted any more"]);
    p.says("seal --off", &["domain 83 was not sealed"]);
}

#[test]
fn help_and_mistakes() {
    let p = Place::new();
    for words in ["--help", "help", "-h"] {
        p.says(words, &["ps", "topic list", "mode"]);
    }
    let topic = p.says("topic --help", &["topic list [-t] [--json]", "topic echo <topic>"]);
    assert!(!topic.contains("mode set"), "only the forms of topic: {topic}");
    p.refuses("why", "why: needs <topic>");
    p.refuses("why /chatter --json", "why: unexpected argument '--json'");
    p.refuses("ps extra", "ps: unexpected argument 'extra'");
    p.refuses("bogus", "unknown command 'bogus'");
    p.refuses("completion", "completion: say the shell");
    p.refuses("completion tcsh", "completion: say the shell");
    p.refuses("bag info DIR/nothing.mcap", "cannot open");
    for shell in ["bash", "zsh", "fish"] {
        p.says(&format!("completion {shell}"), &["crom __complete"]);
    }
    assert!(p.says("__complete 0 to", &[]).contains("topic"));
    p.says("sbom", &["\"spdxVersion\":\"SPDX-2.3\""]);
    p.says("generate ts --out DIR/ts --answers", &["/ts/answers.ts"]);
    assert!(std::fs::read_to_string(p.dir.join("ts/answers.ts")).unwrap().contains("export"));
}

// `crom __complete`, as the shell asks while `words` are typed, the last one half.
fn complete(p: &Place, words: &[&str]) -> Vec<String> {
    let out = Command::new(env!("CARGO_BIN_EXE_crom"))
        .arg("__complete")
        .arg((words.len() - 1).to_string())
        .args(words)
        .env("ROS_DOMAIN_ID", ID.to_string())
        .env("CROM_SHM_DIR", &p.dir)
        .env("CROM_AUTOSTART", "0")
        .env("HOME", p.dir.join("home"))
        .env_remove("XDG_CONFIG_HOME")
        .env_remove("CROM_ROUTERS_FILE")
        .output()
        .unwrap();
    assert!(out.status.success(), "completion never fails");
    String::from_utf8_lossy(&out.stdout).lines().map(str::to_string).collect()
}

#[test]
fn completion_offers_what_the_domain_has_now() {
    let p = Place::new();
    let _two = p.two();
    let domain = Domain::with_dir(ID, &p.dir).unwrap();
    std::fs::write(domain.modes_table(), "mode\tnominal\nmode\tsafe_stop\n").unwrap();
    std::fs::create_dir_all(p.dir.join("home/.config/crom")).unwrap();
    std::fs::write(p.dir.join("home/.config/crom/routers"), "7 tcp/kobuki.local:7447 kobuki\n").unwrap();
    // A component that runs cycles and has a parameter.
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let runner = {
        // With the types installed here: its parameters are served as ROS 2 serves them.
        let domain = Domain::with_dir(ID, &p.dir).unwrap();
        let (mut robot, stop) = (Component::builder("robot").domain(domain).build().unwrap(), stop.clone());
        std::thread::spawn(move || {
            let _speed = robot.param("max_speed", 1.0).unwrap();
            let schedule = crom::Schedule::every(std::time::Duration::from_millis(2)).handle_signals(false);
            robot
                .run(schedule, (), |ctx, _| {
                    if stop.load(Ordering::SeqCst) {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap();
        })
    };
    let deadline = Instant::now() + std::time::Duration::from_secs(20);
    while complete(&p, &["lifecycle", "get", ""]).is_empty() {
        assert!(Instant::now() < deadline, "/robot never ran its cycles");
    }
    // Where ROS 2 is installed (rcl_interfaces), its parameters are offered by name.
    let ros = std::env::var_os("AMENT_PREFIX_PATH").is_some();
    while ros && !complete(&p, &["param", "get", "/robot", ""]).contains(&"max_speed".to_string()) {
        assert!(Instant::now() < deadline, "the parameters of /robot never came");
    }
    let topics = complete(&p, &["topic", "info", ""]);
    assert!(topics.contains(&"/chatter".to_string()), "{topics:?}");
    assert_eq!(complete(&p, &["topic", "info", "/ch"]), ["/chatter"]);
    assert_eq!(complete(&p, &["topic", "echo", "/chatter", ""]), ["t/msg/Text"], "the types of that topic");
    assert_eq!(complete(&p, &["mode", "set", ""]), ["nominal", "safe_stop"]);
    assert_eq!(complete(&p, &["mode", "set", "sa"]), ["safe_stop"]);
    assert_eq!(complete(&p, &["lifecycle", "get", ""]), ["/robot"], "only what runs cycles");
    if ros {
        assert_eq!(complete(&p, &["param", "get", ""]), ["/robot"], "only what has parameters");
    }
    assert!(complete(&p, &["remap", ""]).contains(&"/talker".to_string()));
    assert_eq!(complete(&p, &["remap", "/talker", ""]), ["/chatter:="]);
    assert_eq!(complete(&p, &["remap", "nobody", ""]), Vec::<String>::new());
    assert_eq!(complete(&p, &["shell", ""]), ["kobuki"], "the machines deployed to");
    assert_eq!(complete(&p, &["env", "ko"]), ["kobuki"]);
    // What is installed here, where ROS 2 is.
    let types = complete(&p, &["generate", "cpp", "--out", "x", "std_msgs/msg/Str"]);
    let packages = complete(&p, &["generate", "cpp", "--out", "x", "--package", "std_"]);
    if !types.is_empty() {
        assert_eq!(types, ["std_msgs/msg/String"]);
        assert!(
            packages.contains(&"std_msgs".to_string()) && packages.iter().all(|p| p.starts_with("std_")),
            "{packages:?}"
        );
    }
    stop.store(true, Ordering::SeqCst);
    runner.join().unwrap();
    // Gone: nothing to offer of it, and no error.
    assert_eq!(complete(&p, &["lifecycle", "get", ""]), Vec::<String>::new());
}
