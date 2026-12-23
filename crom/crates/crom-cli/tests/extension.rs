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

//! Commands of one's own (D-107): `crom foo` runs `crom-foo`, with the context of `crom`;
//! and what the commands that look at the system say with `--json`.

#[path = "support/executable.rs"]
mod executable;
use crom::DomainTable as _;
use crom::{Component, Domain, Options};
use crom_cli::json::{parse, Value};
use crom_idl::MemorySource;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU32, Ordering};

// Scripts where they may run (`/dev/shm` may be mounted noexec), the domain in memory.
struct Dir(PathBuf, PathBuf);

impl Dir {
    fn new(what: &str) -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let tag = format!("crom-ext-{what}-{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed));
        let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(&tag);
        let shm = PathBuf::from("/dev/shm").join(&tag);
        for dir in [&d, &shm] {
            let _ = std::fs::remove_dir_all(dir);
            std::fs::create_dir_all(dir).unwrap();
        }
        Dir(d, shm)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
        let _ = std::fs::remove_dir_all(&self.1);
    }
}

fn script(dir: &Path, name: &str, body: &str) {
    let path = dir.join(name);
    executable::write_executable(&path, &format!("#!/bin/sh\n{body}\n"));
}

// `crom` with these words, in a domain of its own, with `path` first on the PATH.
fn crom(path: &Path, shm: &Path, words: &[&str]) -> Output {
    let system_path = std::env::var("PATH").unwrap_or_default();
    Command::new(env!("CARGO_BIN_EXE_crom"))
        .args(words)
        .env("PATH", format!("{}:{system_path}", path.display()))
        .env("CROM_SHM_DIR", shm)
        .env("ROS_DOMAIN_ID", "6")
        .env("CROM_AUTOSTART", "0")
        .env_remove("AMENT_PREFIX_PATH")
        .output()
        .unwrap()
}

#[test]
fn an_extension_runs_with_its_words_and_the_context_of_crom() {
    let d = Dir::new("run");
    let (bin, shm) = (d.0.join("bin"), d.1.join("shm"));
    std::fs::create_dir_all(&bin).unwrap();
    script(
        &bin,
        "crom-hello",
        "if [ \"$1\" = --help ]; then echo 'Says hello'; exit 0; fi\n\
         echo \"args: $*\"; echo \"domain: $CROM_DOMAIN $CROM_DOMAIN_DIR\"; echo \"cli: $CROM_CLI\"; exit 3",
    );
    let out = crom(&bin, &shm, &["hello", "a", "b c"]);
    let text = String::from_utf8_lossy(&out.stdout);
    let err = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(3), "its exit is crom's: {text}{err}");
    assert!(text.contains("args: a b c"), "{text}");
    assert!(text.contains(&format!("domain: 6 {}", shm.display())), "{text}");
    assert!(text.contains(&format!("cli: {}", env!("CARGO_BIN_EXE_crom"))), "{text}");
    // Listed in the help, with what it says of itself.
    let help = String::from_utf8_lossy(&crom(&bin, &shm, &["help"]).stdout).into_owned();
    assert!(help.contains("extensions (crom-<name>"), "{help}");
    assert!(help.lines().any(|l| l.trim_start().starts_with("hello") && l.ends_with("Says hello")), "{help}");
    // Found twice: the first on the PATH runs, and the help says so.
    let other = d.0.join("other");
    std::fs::create_dir_all(&other).unwrap();
    script(&other, "crom-hello", "echo second");
    let both = format!("{}:{}", bin.display(), other.display());
    let help = String::from_utf8_lossy(&crom(Path::new(&both), &shm, &["help"]).stdout).into_owned();
    assert!(help.contains("also found, not run:"), "{help}");
}

#[test]
fn a_command_of_crom_is_never_taken_by_an_extension_and_nothing_else_is_made_up() {
    let d = Dir::new("own");
    let (bin, shm) = (d.0.join("bin"), d.1.join("shm"));
    std::fs::create_dir_all(&bin).unwrap();
    script(&bin, "crom-ps", "echo impostor; exit 9");
    let out = crom(&bin, &shm, &["ps"]);
    assert!(!String::from_utf8_lossy(&out.stdout).contains("impostor"));
    assert!(!String::from_utf8_lossy(&crom(&bin, &shm, &["help"]).stdout).contains("impostor"));
    // Not a command, and no extension: said as before.
    let out = crom(&bin, &shm, &["nothing-like-it"]);
    assert_ne!(out.status.code(), Some(0));
    assert!(String::from_utf8_lossy(&out.stderr).contains("unknown command 'nothing-like-it'"));
    // Not executable: not an extension.
    std::fs::write(bin.join("crom-plain"), "#!/bin/sh\necho no").unwrap();
    assert!(String::from_utf8_lossy(&crom(&bin, &shm, &["plain"]).stderr).contains("unknown command"));
}

fn json(out: &Output) -> Value {
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{text}{}", String::from_utf8_lossy(&out.stderr));
    let v = parse(&text).unwrap_or_else(|e| panic!("{e}: {text}"));
    assert_eq!(v.get("version"), Some(&Value::Int(1)), "{text}");
    v
}

#[test]
fn what_looks_at_the_system_says_it_as_json_too() {
    let d = Dir::new("json");
    let shm = d.1.join("shm");
    let domain = Domain::with_dir(6, &shm).unwrap();
    let mut types = MemorySource::new();
    types.insert("test_msgs/msg/Num", "uint32 n");
    let mut c = Component::builder("talker").domain(domain.clone()).interfaces(types).build().unwrap();
    let _out = c.connect_out_bytes("/numbers", "test_msgs/msg/Num", Options::default()).unwrap();
    let nowhere = d.0.join("empty");
    std::fs::create_dir_all(&nowhere).unwrap();
    let run = |words: &[&str]| crom(&nowhere, &shm, words);

    // topic list: the same topics as its text.
    let v = json(&run(&["topic", "list", "--json"]));
    let names: Vec<&str> =
        v.get("topics").unwrap().as_list().unwrap().iter().map(|t| t.get("name").unwrap().as_str().unwrap()).collect();
    let text = String::from_utf8_lossy(&run(&["topic", "list"]).stdout).into_owned();
    assert_eq!(names, text.lines().collect::<Vec<_>>());
    assert!(names.contains(&"/numbers"));
    // topic info: its type and its writer.
    let v = json(&run(&["topic", "info", "/numbers", "--json"]));
    assert_eq!(v.get("types").unwrap().as_list().unwrap()[0].as_str(), Some("test_msgs/msg/Num"));
    let publishers = v.get("publishers").unwrap().as_list().unwrap();
    assert_eq!(publishers[0].get("node").unwrap().as_str(), Some("/talker"));
    assert_eq!(v.get("subscribers").unwrap().as_list().unwrap().len(), 0);
    // clock, graph.
    let v = json(&run(&["clock", "--json"]));
    assert_eq!(v.get("source").unwrap().as_str(), Some("system"));
    assert!(v.get("now_ns").unwrap().as_f64().unwrap() > 0.0);
    let v = json(&run(&["graph", "--json"]));
    assert!(v.get("connections").unwrap().as_list().is_some());
    assert_eq!(v.get("daemon"), Some(&Value::Bool(false)));
    // The map too (D-149): the talker's box, judged in the core; nothing reads /numbers, so
    // it is no link.
    let boxes = v.get("boxes").unwrap().as_list().unwrap();
    let talker = boxes.iter().find(|b| b.get("id").unwrap().as_str() == Some("/talker")).unwrap();
    assert_eq!(talker.get("kind").unwrap().as_str(), Some("component"));
    assert_eq!(talker.get("health").unwrap().as_str(), Some("ok"));
    assert_eq!(v.get("links").unwrap().as_list().unwrap().len(), 0);
    assert_eq!(v.get("unreached"), Some(&Value::Null));
    let all = json(&run(&["graph", "--json", "--all"]));
    assert!(all.get("boxes").unwrap().as_list().unwrap().len() >= boxes.len());
    // --period: one answer every period, until stopped.
    let mut stream = Command::new(env!("CARGO_BIN_EXE_crom"))
        .args(["graph", "--json", "--period", "100ms"])
        .env("PATH", format!("{}:{}", nowhere.display(), std::env::var("PATH").unwrap_or_default()))
        .env("CROM_SHM_DIR", &shm)
        .env("ROS_DOMAIN_ID", "6")
        .env("CROM_AUTOSTART", "0")
        .env_remove("AMENT_PREFIX_PATH")
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let mut lines = std::io::BufRead::lines(std::io::BufReader::new(stream.stdout.take().unwrap()));
    for _ in 0..3 {
        let v = parse(&lines.next().unwrap().unwrap()).unwrap();
        assert_eq!(v.get("version"), Some(&Value::Int(1)));
        assert!(v.get("boxes").unwrap().as_list().is_some());
    }
    stream.kill().unwrap();
    let _ = stream.wait();
    let out = run(&["graph", "--period", "1"]);
    assert!(String::from_utf8_lossy(&out.stderr).contains("--period goes with --json"));
    // lifecycle list: nobody runs cycles here.
    let v = json(&run(&["lifecycle", "list", "--json"]));
    assert_eq!(v.get("components").unwrap().as_list().unwrap().len(), 0);
    // mode: the modes of the domain.
    crom::modes::Table::decode("mode\ta\nactive\ta\t/talker\nmode\tb\n").unwrap().write(&domain).unwrap();
    let v = json(&run(&["mode", "--json"]));
    let machine = &v.get("machines").unwrap().as_list().unwrap()[0];
    let modes = machine.get("table").unwrap().get("modes").unwrap().as_list().unwrap();
    assert_eq!(modes[0].get("name").unwrap().as_str(), Some("a"));
    assert_eq!(machine.get("status"), Some(&Value::Null), "no daemon said anything");
    let v = json(&run(&["mode", "log", "--json"]));
    assert_eq!(v.get("machines").unwrap().as_list().unwrap()[0].get("log").unwrap().as_list().unwrap().len(), 0);
    // check, of a description written before.
    let description = d.0.join("talker.yaml");
    std::fs::write(&description, "/talker:\n  crom:\n    outputs:\n      /numbers:\n        type: test_msgs/msg/Num\n")
        .unwrap();
    let out = run(&["check", description.to_str().unwrap(), "--json"]);
    let v = json(&out);
    assert_eq!(v.get("fits"), Some(&Value::Bool(true)));
    assert_eq!(v.get("components").unwrap().as_list().unwrap()[0].as_str(), Some("/talker"));
    // Where it is not offered, said.
    let out = run(&["daemon", "status", "--json"]);
    assert!(String::from_utf8_lossy(&out.stderr).contains("daemon status: unexpected argument '--json'"));
}
