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

//! The map of a system as `crom graph --json` says it (D-149): boxes and links with their
//! health, judged once in the core; rates only when there were two looks.

use crom::system::json::{parse, Value};
use crom::system::map::{model, BoxKind, Health, LinkKind};
use crom::system::{answer, View, Watch};
use crom::testing::msg::StdString;
use crom::{Component, Domain, Schedule};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-map-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(9, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component {
        Component::builder(name).domain(self.domain()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(10));
    }
}

// A talker at 100 Hz on /chatter, read by a listener that also waits for /orphan, which
// nobody writes.
struct System {
    t: TestDomain,
    stop: Arc<AtomicBool>,
    talker: Option<std::thread::JoinHandle<()>>,
    _listener: Component,
    _inputs: (crom::In<StdString>, crom::In<StdString>),
}

impl System {
    fn new() -> System {
        let t = TestDomain::new();
        let stop = Arc::new(AtomicBool::new(false));
        let mut c = t.component("talker");
        let mut out = c.connect_out_with::<StdString>("/chatter", crom::Options::with_capacity(64)).unwrap();
        let stopping = stop.clone();
        // In real time where permitted: its rate and its health are then what it says
        // (a loaded machine makes a talker of no real time late, and the map says so: 16.18).
        let talker = std::thread::spawn(move || {
            let schedule = Schedule::hz(100.0).handle_signals(false).realtime(crom::Realtime::IfPermitted);
            let _ = c.run(schedule, &mut out, |ctx, out| {
                out.set(&StdString::new(format!("hello {}", ctx.number())))?;
                if stopping.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            });
        });
        let mut listener = t.component("listener");
        let chatter = listener.connect_in::<StdString>("/chatter").unwrap();
        let orphan = listener.connect_in::<StdString>("/orphan").unwrap();
        let domain = t.domain();
        // Its readers taken by their writers (the discoverer, of no real time, does it).
        assert!(crom_shm::discoverer::settle(domain.shm_dir(), Duration::from_secs(30)));
        // Running, not only there: a cycle is listed from before its first transitions.
        eventually("the talker's cycle", || {
            View::take_all(&domain)
                .ok()
                .filter(|v| v.cycles.iter().any(|c| c.name.starts_with("/talker") && c.status.steps > 0))
        });
        System { t, stop, talker: Some(talker), _listener: listener, _inputs: (chatter, orphan) }
    }
}

impl Drop for System {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.talker.take() {
            let _ = t.join();
        }
    }
}

fn find<'a>(list: &'a Value, field: &str, value: &str) -> &'a Value {
    list.as_list()
        .unwrap()
        .iter()
        .find(|x| x.get(field).and_then(Value::as_str) == Some(value))
        .unwrap_or_else(|| panic!("no {field} = {value} in {}", list.line()))
}

fn text<'a>(v: &'a Value, field: &str) -> &'a str {
    v.get(field).and_then(Value::as_str).unwrap_or_else(|| panic!("no text {field} in {}", v.line()))
}

#[test]
fn the_map_says_boxes_and_links_with_their_health_and_no_rate_from_one_look() {
    let s = System::new();
    let v = parse(&answer(&s.t.domain(), "graph", None).unwrap()).unwrap();
    assert_eq!(v.get("version"), Some(&Value::Int(1)));
    assert_eq!(v.get("daemon"), Some(&Value::Bool(false)));
    assert_eq!(v.get("unreached"), Some(&Value::Null));
    assert_eq!(v.get("silent").and_then(Value::as_list).map(<[Value]>::len), Some(0));
    // The connections, as before: kept.
    assert!(v.get("connections").and_then(Value::as_list).is_some_and(|c| !c.is_empty()));

    let boxes = v.get("boxes").unwrap();
    let talker = find(boxes, "id", "/talker");
    assert_eq!(text(talker, "kind"), "component");
    assert_eq!(text(talker, "health"), "ok", "{}", talker.line());
    let lines = talker.get("lines").unwrap().as_list().unwrap();
    assert_eq!(lines[0].as_str(), Some("/talker"));
    assert!(lines[1].as_str().unwrap().starts_with("running 100 Hz"), "{}", talker.line());
    assert_eq!(text(find(boxes, "id", "/listener"), "health"), "ok");
    let nobody = find(boxes, "kind", "nobody");
    assert_eq!(text(nobody, "health"), "idle");

    let links = v.get("links").unwrap();
    let chatter = find(links, "name", "/chatter");
    assert_eq!((text(chatter, "kind"), text(chatter, "from"), text(chatter, "to")), ("topic", "/talker", "/listener"));
    assert_eq!(text(chatter, "health"), "ok");
    assert_eq!(chatter.get("rate"), Some(&Value::Null), "one look: not known, never zero");
    assert_eq!(chatter.get("back_rate"), Some(&Value::Null));
    let orphan = find(links, "name", "/orphan");
    assert_eq!(text(orphan, "from"), text(nobody, "id"));
    assert_eq!(text(orphan, "health"), "idle");
    assert!(orphan.get("detail").unwrap().as_list().unwrap().iter().any(|l| l.as_str() == Some("  nobody writes it")));
}

#[test]
fn two_looks_give_the_rates_between_them() {
    let s = System::new();
    let mut watch = Watch::new(&s.t.domain()).unwrap();
    std::thread::sleep(Duration::from_millis(500));
    let v = parse(&watch.graph(false).unwrap()).unwrap();
    let chatter = find(v.get("links").unwrap(), "name", "/chatter");
    let rate = chatter.get("rate").and_then(Value::as_f64).unwrap();
    assert!((60.0..140.0).contains(&rate), "{rate}");
    assert_eq!(chatter.get("back_rate").and_then(Value::as_f64), Some(0.0), "a topic has nothing back");
    // The next look compares with this one.
    std::thread::sleep(Duration::from_millis(300));
    let again = parse(&watch.graph(true).unwrap()).unwrap();
    let rate = find(again.get("links").unwrap(), "name", "/chatter").get("rate").and_then(Value::as_f64).unwrap();
    assert!((60.0..140.0).contains(&rate), "{rate}");
}

#[test]
fn the_map_is_the_one_the_terminal_draws() {
    let s = System::new();
    let domain = s.t.domain();
    let before = View::take_all(&domain).unwrap();
    std::thread::sleep(Duration::from_millis(200));
    let now = View::take_all(&domain).unwrap();
    let map = model(Some(&before), &now, false);
    let talker = map.boxes.iter().find(|b| b.id == "/talker").unwrap();
    // A cycle of no real time may be late on a busy machine (16.18): then, and only then, a
    // warning that says so.
    let late = talker.detail.iter().any(|l| l.contains("(just now:"));
    assert_eq!(talker.kind, BoxKind::Component);
    assert_eq!(talker.health, if late { Health::Warn } else { Health::Ok }, "{:?}", talker.detail);
    let chatter = map.links.iter().find(|l| l.name == "/chatter").unwrap();
    assert_eq!((chatter.kind, chatter.health), (LinkKind::Topic, Health::Ok));
    assert!(chatter.rate > 0.0);
    assert!(Health::Bad > Health::Warn && Health::Warn > Health::Outside && Health::Idle > Health::Ok, "worst last");
}

#[test]
fn a_component_restarted_under_its_name_drops_what_its_dead_run_left() {
    let s = System::new();
    let mut now = View::take_all(&s.t.domain()).unwrap();
    // The listener's earlier run, dead, left it reading /old.
    // Its subscription, not the /rosout every component has (D-179).
    let mut left = now.records.iter().find(|r| r.node == "listener" && r.topic != "/rosout").unwrap().clone();
    left.pid = u32::MAX;
    left.topic = "/old".to_string();
    now.records.push(left.clone());
    let map = model(None, &now, false);
    assert!(map.links.iter().all(|l| l.name != "/old"), "the dead run's link is not drawn");
    let listener = map.boxes.iter().find(|b| b.id == "/listener").unwrap();
    assert_eq!(listener.health, Health::Ok);
    assert!(!listener.detail[0].contains(&u32::MAX.to_string()), "{:?}", listener.detail);

    // All of a component dead: still drawn, as dead.
    left.node = "ghost".to_string();
    now.records.push(left);
    let map = model(None, &now, false);
    assert_eq!(map.boxes.iter().find(|b| b.id == "/ghost").unwrap().health, Health::Bad);
    assert!(map.links.iter().any(|l| l.name == "/old" && l.to == "/ghost"));
}

// D-149: the traces of a time, as any tool gets them: the figures of each span, and the
// spans themselves to draw.
#[test]
fn the_traces_of_a_time_are_answers_of_the_core() {
    let s = System::new();
    let domain = s.t.domain();
    let stats = parse(&answer(&domain, "trace stats", Some("400ms")).unwrap()).unwrap();
    let talker = find(stats.get("spans").unwrap(), "span", "/talker");
    assert!(talker.get("count").and_then(Value::as_f64).unwrap() >= 20.0, "{}", talker.line());
    let hz = talker.get("hz").and_then(Value::as_f64).unwrap();
    assert!((50.0..150.0).contains(&hz), "{hz}");
    // Only the last of them: what the rings held before is not given.
    let count = talker.get("count").and_then(Value::as_f64).unwrap();
    assert!(count <= 60.0, "{count} steps in 400 ms at 100 Hz");
    let spans = parse(&answer(&domain, "trace spans", Some("200ms")).unwrap()).unwrap();
    assert_eq!(spans.get("left_out"), Some(&Value::Int(0)));
    let list = spans.get("spans").unwrap().as_list().unwrap();
    let mine: Vec<&Value> = list.iter().filter(|x| x.get("span").and_then(Value::as_str) == Some("/talker")).collect();
    assert!(mine.len() >= 10, "{}", spans.line());
    let start = mine[0].get("start_ns").and_then(Value::as_f64).unwrap();
    let end = mine[0].get("end_ns").and_then(Value::as_f64).unwrap();
    assert!(end >= start && mine[0].get("scheduled_ns").and_then(Value::as_f64).is_some());
    // More than the most, or not a time: said, nothing followed.
    let long = answer(&domain, "trace stats", Some("31s")).unwrap_err();
    assert_eq!(long, "'trace stats': at most 30 s of traces at once");
    assert!(answer(&domain, "trace spans", Some("soon")).unwrap_err().starts_with("'trace spans': "));
}

// A node ROS 2 hides (its name starts with `_`, as the node of the modes of each daemon) is not
// a box of the map, nor an end of its links, unless every topic is asked for.
#[test]
fn a_hidden_node_is_left_out_of_the_map_unless_every_topic_is_asked_for() {
    use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
    let t = TestDomain::new();
    let mut here = t.component("here");
    let _scan = here.connect_out::<StdString>("/scan").unwrap();
    let _mode = here.connect_in::<StdString>("/crom/mode").unwrap();
    let entry = |kind: GraphKind, node: &str, name: &str| GraphEntry {
        kind,
        host: String::new(),
        session: "s1".into(),
        node: node.into(),
        name: name.into(),
        ros_type: if name.is_empty() { String::new() } else { "std_msgs/msg/String".into() },
    };
    let entries = vec![
        entry(GraphKind::Node, "/camera", ""),
        entry(GraphKind::Node, "/_crom_lab", ""),
        entry(GraphKind::Publisher, "/_crom_lab", "/crom/mode"),
        entry(GraphKind::Subscription, "/camera", "/scan"),
    ];
    GraphSnapshot { daemon_pid: std::process::id(), host: "me".into(), entries }.write(t.domain().shm_dir()).unwrap();
    let view = View::take(&t.domain()).unwrap();
    let ids = |all: bool| model(None, &view, all).boxes.iter().map(|b| b.id.clone()).collect::<Vec<_>>();
    let plain = ids(false);
    assert!(!plain.iter().any(|b| b.contains("_crom_lab")), "{plain:?}");
    // What it writes is written all the same: nobody is said to be missing.
    assert!(!plain.iter().any(|b| b.contains("nobody")), "{plain:?}");
    assert!(ids(true).iter().any(|b| b.contains("_crom_lab")));
    // A component of its own with such a name, as the supervisor of the modes is: the same.
    let mut supervisor = t.component("_crom_me");
    let _watch = supervisor.connect_in::<StdString>("/scan").unwrap();
    let _says = supervisor.connect_out::<StdString>("/crom/mode").unwrap();
    let view = View::take(&t.domain()).unwrap();
    let ids = |all: bool| model(None, &view, all).boxes.iter().map(|b| b.id.clone()).collect::<Vec<_>>();
    let links =
        |all: bool| model(None, &view, all).links.iter().map(|l| format!("{}->{}", l.from, l.to)).collect::<Vec<_>>();
    assert!(!ids(false).iter().any(|b| b.contains("_crom_me")), "{:?}", ids(false));
    assert!(!links(false).iter().any(|l| l.contains("_crom_me")), "{:?}", links(false));
    assert!(!ids(false).iter().any(|b| b.contains("nobody")), "{:?}", ids(false));
    assert!(
        ids(true).iter().any(|b| b == "/_crom_me") && links(true).iter().any(|l| l == "/here->/_crom_me"),
        "{:?}",
        links(true)
    );
}
