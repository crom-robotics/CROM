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

//! `crom graph`, the live map: what it says of a system (the model), where it puts it (the
//! layout) and how it draws it.

use crom::{Component, Domain, Options, Value};
use crom_cli::livegraph::layout::{self, cells, fit, Layout};
use crom_cli::livegraph::model::{self, BoxKind, Health, Link, LinkKind, Model, NodeBox};
use crom_cli::livegraph::render::{self, Color, Motion, Selected};
use crom_cli::livegraph::{self as live, Key};
use crom_cli::View;
use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
use crom_idl::MemorySource;
use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

const TEXT: &str = "t/msg/Text";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-livegraph-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(5, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        Component::builder(name).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }

    fn view(&self) -> View {
        View::take(&self.domain()).unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert(TEXT, "string data").insert("t/msg/Count", "uint64 value");
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
        "service_msgs/msg/ServiceEventInfo",
        "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
    );
    s.insert("t/srv/Ask", "string question\n---\nstring answer");
    s
}

fn text(s: &str) -> Value {
    Value::Struct(vec![Value::String(s.to_string())])
}

fn box_of<'a>(model: &'a Model, id: &str) -> &'a NodeBox {
    model.boxes.iter().find(|b| b.id == id).unwrap_or_else(|| panic!("no box {id} in {:?}", ids(model)))
}

fn ids(model: &Model) -> Vec<&str> {
    model.boxes.iter().map(|b| b.id.as_str()).collect()
}

fn link_of<'a>(model: &'a Model, name: &str) -> &'a Link {
    model.links.iter().find(|l| l.name == name).unwrap_or_else(|| panic!("no link {name}"))
}

#[test]
fn a_writer_and_its_reader_are_two_boxes_and_a_live_line() {
    let t = TestDomain::new();
    let mut talker = t.component("talker");
    let mut listener = t.component("listener");
    let mut out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    let mut input = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
    out.set(&text("hello")).unwrap();
    input.get().unwrap();
    let before = t.view();
    std::thread::sleep(Duration::from_millis(50));
    for i in 0..10 {
        out.set(&text(&format!("hello {i}"))).unwrap();
    }
    let now = t.view();
    let model = model::model(Some(&before), &now, false);
    assert_eq!(ids(&model), ["/listener", "/talker"]);
    assert_eq!(box_of(&model, "/talker").kind, BoxKind::Component);
    assert_eq!(box_of(&model, "/talker").health, Health::Ok);
    assert_eq!(model.links.len(), 1);
    let chatter = link_of(&model, "/chatter");
    assert_eq!((chatter.kind, chatter.from.as_str(), chatter.to.as_str()), (LinkKind::Topic, "/talker", "/listener"));
    assert!(chatter.rate > 0.0, "ten messages in the window: {}", chatter.rate);
    assert_eq!(chatter.health, Health::Ok);
    // Without a moment before, nothing is measured.
    assert_eq!(link_of(&model::model(None, &now, false), "/chatter").rate, 0.0);
}

#[test]
fn reading_what_nobody_writes_is_grey_and_says_so() {
    let t = TestDomain::new();
    let mut lonely = t.component("lonely");
    let _input = lonely.connect_in_dyn("/scan", TEXT, Options::default()).unwrap();
    let model = model::model(None, &t.view(), false);
    let scan = link_of(&model, "/scan");
    // A goal or an initial pose nobody has sent yet: waiting, not wrong.
    assert_eq!(scan.health, Health::Idle);
    assert_eq!(box_of(&model, &scan.from).kind, BoxKind::Nobody);
    assert_eq!(scan.to, "/lonely");
    assert!(scan.detail.iter().any(|l| l.contains("nobody writes it")), "{:?}", scan.detail);
    assert_eq!(box_of(&model, "/lonely").health, Health::Ok, "waiting for a goal is no fault of the reader");
}

#[test]
fn a_topic_nobody_reads_is_no_line_and_types_that_disagree_are_red() {
    let t = TestDomain::new();
    let mut a = t.component("a");
    let mut b = t.component("b");
    let mut c = t.component("c");
    let mut unread = a.connect_out_dyn("/diagnostics_of_a", TEXT, Options::default()).unwrap();
    unread.set(&text("x")).unwrap();
    let mut mixed = a.connect_out_dyn("/mixed", TEXT, Options::default()).unwrap();
    mixed.set(&text("x")).unwrap();
    let _reader = b.connect_in_dyn("/mixed", TEXT, Options::default()).unwrap();
    // A reader of another type: refused by CROM when it connects, or red on the map.
    let other = c.connect_in_dyn("/mixed", "t/msg/Count", Options::default());
    let model = model::model(None, &t.view(), false);
    assert!(model.links.iter().all(|l| l.name != "/diagnostics_of_a"));
    assert!(box_of(&model, "/a").detail.iter().any(|l| l.contains("/diagnostics_of_a (nobody reads it)")));
    if other.is_ok() {
        assert!(model.links.iter().filter(|l| l.name == "/mixed").all(|l| l.health == Health::Bad));
    } else {
        assert_eq!(link_of(&model, "/mixed").health, Health::Ok);
    }
}

#[test]
fn the_topics_of_every_component_are_hidden_unless_asked_for() {
    let t = TestDomain::new();
    let mut a = t.component("a");
    let mut b = t.component("b");
    let mut log = a.connect_out_dyn("/rosout", TEXT, Options::default()).unwrap();
    log.set(&text("hi")).unwrap();
    let _reader = b.connect_in_dyn("/rosout", TEXT, Options::default()).unwrap();
    assert!(model::model(None, &t.view(), false).links.is_empty());
    assert_eq!(model::model(None, &t.view(), true).links.len(), 1);
    assert!(model::is_infrastructure("/parameter_events") && model::is_infrastructure("/fib/_action/status"));
    assert!(!model::is_infrastructure("/scan"));
}

#[test]
fn a_client_and_its_server_are_joined_and_a_client_alone_is_red() {
    let t = TestDomain::new();
    let mut oracle = t.component("oracle");
    let mut asker = t.component("asker");
    let mut stranger = t.component("stranger");
    let _server = oracle.serve_bytes("/ask", "t/srv/Ask", Options::default()).unwrap();
    let _client = asker.client_bytes("/ask", "t/srv/Ask", Options::default()).unwrap();
    let _orphan = stranger.client_bytes("/nobody_answers", "t/srv/Ask", Options::default()).unwrap();
    let model = model::model(None, &t.view(), false);
    let ask = link_of(&model, "/ask");
    assert_eq!((ask.kind, ask.from.as_str(), ask.to.as_str()), (LinkKind::Service, "/asker", "/oracle"));
    assert_eq!(ask.health, Health::Idle, "nothing asked yet");
    let orphan = link_of(&model, "/nobody_answers");
    assert_eq!(orphan.health, Health::Bad);
    assert_eq!(box_of(&model, &orphan.to).kind, BoxKind::Nobody);
}

#[test]
fn nodes_outside_are_boxes_of_their_own_kind() {
    let t = TestDomain::new();
    let mut local = t.component("local");
    let _client = local.client_bytes("/plan_path", "t/srv/Ask", Options::default()).unwrap();
    // Of ROS 2 nodes the daemon knows no machine: that is what tells them apart.
    let entry = |kind, node: &str, name: &str| GraphEntry {
        kind,
        host: String::new(),
        session: format!("s-{node}"),
        node: node.into(),
        name: name.into(),
        ros_type: "t/srv/Ask".into(),
    };
    GraphSnapshot {
        daemon_pid: std::process::id(),
        host: "here".into(),
        entries: vec![
            entry(GraphKind::Node, "/planner", ""),
            entry(GraphKind::ServiceServer, "/planner", "/plan_path"),
            // A node outside with nothing to do with this system is left out.
            entry(GraphKind::Node, "/unrelated", ""),
        ],
    }
    .write(&t.dir)
    .unwrap();
    let model = model::model(None, &t.view(), false);
    assert!(model.daemon);
    let outside: Vec<&NodeBox> = model.boxes.iter().filter(|b| b.kind == BoxKind::Ros2).collect();
    assert_eq!(outside.len(), 1, "{:?}", ids(&model));
    assert_eq!((outside[0].health, outside[0].lines[0].as_str()), (Health::Outside, "/planner"));
    let plan = link_of(&model, "/plan_path");
    assert_eq!((plan.from.as_str(), plan.to.as_str()), ("/local", outside[0].id.as_str()));
}

#[test]
fn a_component_whose_cycles_are_held_is_yellow() {
    let t = TestDomain::new();
    let mut worker = t.component("worker");
    let thread = std::thread::spawn(move || {
        let mut input = worker.connect_in_dyn("/never", TEXT, Options::default()).unwrap();
        input.set_max_age(Some(Duration::from_millis(10)));
        // Held cycles do not run the step, so it cannot stop itself: a limited run.
        let schedule = crom::Schedule::hz(100.0).unwrap().max_cycles(60).handle_signals(false);
        worker.run(schedule, &mut input, |_, _| Ok(())).unwrap()
    });
    std::thread::sleep(Duration::from_millis(150));
    let before = t.view();
    std::thread::sleep(Duration::from_millis(150));
    let model = model::model(Some(&before), &t.view(), false);
    let worker = box_of(&model, "/worker");
    assert_eq!(worker.health, Health::Warn, "{:?}", worker.detail);
    assert!(worker.lines[1].starts_with("held"), "{:?}", worker.lines);
    let report = thread.join().unwrap();
    assert_eq!(report.steps, 0, "never on data that breaks its contract");
}

// A model of boxes and links, without a system: for the layout.
fn synthetic(names: &[&str], links: &[(&str, &str, &str)]) -> Model {
    let boxes = names
        .iter()
        .map(|n| NodeBox {
            id: n.to_string(),
            kind: BoxKind::Component,
            lines: vec![n.to_string(), "running 10 Hz".into()],
            health: Health::Ok,
            detail: vec![],
        })
        .collect();
    let links = links
        .iter()
        .map(|(name, from, to)| Link {
            kind: LinkKind::Topic,
            name: name.to_string(),
            from: from.to_string(),
            to: to.to_string(),
            health: Health::Ok,
            rate: 10.0,
            back_rate: 0.0,
            detail: vec![],
        })
        .collect();
    Model { boxes, links, daemon: true, unreached: None, silent: Vec::new() }
}

// Everything a good layout promises.
fn check(model: &Model, l: &Layout) {
    let inside =
        |x: usize, y: usize| l.boxes.iter().any(|b| x >= b.x && x < b.x + b.width && y >= b.y && y < b.y + b.height);
    for (i, a) in l.boxes.iter().enumerate() {
        assert!(a.x + a.width <= l.width && a.y + a.height <= l.height, "box {i} out of the picture");
        for b in &l.boxes[i + 1..] {
            let apart = a.x + a.width <= b.x || b.x + b.width <= a.x || a.y + a.height <= b.y || b.y + b.height <= a.y;
            assert!(apart, "boxes overlap: {a:?} {b:?}");
        }
    }
    for (k, route) in l.routes.iter().enumerate() {
        let link = &model.links[k];
        let Some(route) = route else {
            assert_eq!(link.from, link.to, "only a link to itself has no route");
            continue;
        };
        let from = &l.boxes[model.boxes.iter().position(|b| b.id == link.from).unwrap()];
        let to = &l.boxes[model.boxes.iter().position(|b| b.id == link.to).unwrap()];
        let (start, end) = (route.points[0], *route.points.last().unwrap());
        assert_eq!(start.0, from.x + from.width, "{} leaves by the right side of its source", link.name);
        assert!(start.1 > from.y && start.1 < from.y + from.height - 1);
        assert_eq!(end.0 + 1, to.x, "{} reaches the left side of its target", link.name);
        assert!(end.1 > to.y && end.1 < to.y + to.height - 1);
        for pair in route.points.windows(2) {
            assert!(pair[0].0 == pair[1].0 || pair[0].1 == pair[1].1, "{}: a diagonal segment", link.name);
        }
        let path = cells(route);
        for &(x, y) in &path {
            assert!(!inside(x, y), "{} goes through a box at ({x}, {y})", link.name);
            assert!(x < l.width && y < l.height);
        }
    }
    // Runs of different links never share a cell, unless they are one bus (same source,
    // kind and name), which branches.
    let bus = |k: usize| {
        let l = &model.links[k];
        (l.from.clone(), l.kind, l.name.clone())
    };
    for vertical in [false, true] {
        let mut seen: std::collections::BTreeMap<(usize, usize), usize> = std::collections::BTreeMap::new();
        for (k, route) in l.routes.iter().enumerate() {
            let Some(route) = route else { continue };
            let path = cells(route);
            for w in path.windows(2).filter(|w| (w[0].0 == w[1].0) == vertical) {
                for cell in [w[0], w[1]] {
                    if let Some(&other) = seen.get(&cell) {
                        assert!(bus(other) == bus(k), "links {other} and {k} run together at {cell:?}");
                    }
                    seen.insert(cell, k);
                }
            }
        }
    }
}

#[test]
fn a_pipeline_goes_from_left_to_right() {
    let model = synthetic(
        &["/sensor", "/filter", "/controller"],
        &[("/raw", "/sensor", "/filter"), ("/filtered", "/filter", "/controller")],
    );
    let l = layout::layout(&model);
    check(&model, &l);
    let x = |id: &str| l.boxes[model.boxes.iter().position(|b| b.id == id).unwrap()].x;
    assert!(x("/sensor") < x("/filter") && x("/filter") < x("/controller"));
}

#[test]
fn links_that_skip_columns_go_back_or_loop_never_cross_a_box() {
    let model = synthetic(
        &["/a", "/b", "/c", "/d", "/e"],
        &[
            ("/ab", "/a", "/b"),
            ("/bc", "/b", "/c"),
            ("/cd", "/c", "/d"),
            ("/ad", "/a", "/d"), // skips two columns
            ("/da", "/d", "/a"), // goes back: a cycle
            ("/ce", "/c", "/e"),
            ("/ae", "/a", "/e"),
            ("/self", "/b", "/b"), // reads what it writes
            ("/b2", "/a", "/b"),   // a second link between the same boxes
        ],
    );
    let l = layout::layout(&model);
    check(&model, &l);
}

#[test]
fn many_readers_of_one_writer() {
    let names: Vec<String> = (0..8).map(|i| format!("/reader_{i}")).chain(["/writer".to_string()]).collect();
    let refs: Vec<&str> = names.iter().map(String::as_str).collect();
    let links: Vec<(String, String, String)> =
        (0..8).map(|i| (format!("/topic_{}", i % 3), "/writer".to_string(), format!("/reader_{i}"))).collect();
    let link_refs: Vec<(&str, &str, &str)> =
        links.iter().map(|(a, b, c)| (a.as_str(), b.as_str(), c.as_str())).collect();
    let model = synthetic(&refs, &link_refs);
    check(&model, &layout::layout(&model));
}

#[test]
fn an_empty_system_is_an_empty_picture() {
    let model = Model::default();
    let l = layout::layout(&model);
    assert!(l.boxes.is_empty() && l.routes.is_empty());
    let canvas = render::draw(&model, &l, None, Motion { t: 0.0, on: true });
    assert!(canvas.lines(0, 80, false).iter().all(|line| line.is_empty()));
}

#[test]
fn long_names_are_cut() {
    assert_eq!(fit("short", 10), "short");
    assert_eq!(fit("/a/very/long/name/of/a/topic", 10), "/a/very/l…");
    assert_eq!(fit("anything", 0), "");
    let name = "/a_component_with_a_name_much_longer_than_any_box_should_ever_be";
    let model = synthetic(&[name], &[]);
    let l = layout::layout(&model);
    assert_eq!(l.boxes[0].width, layout::MAX_BOX_WIDTH);
    let text = render::draw(&model, &l, None, Motion { t: 0.0, on: false }).lines(0, 200, false).join("\n");
    assert!(text.contains('…'), "{text}");
}

#[test]
fn the_picture_has_the_names_the_lines_and_the_colours_of_health() {
    let mut model = synthetic(&["/sensor", "/controller"], &[("/scan", "/sensor", "/controller")]);
    model.boxes[1].health = Health::Bad;
    model.links[0].health = Health::Warn;
    let l = layout::layout(&model);
    let canvas = render::draw(&model, &l, None, Motion { t: 0.0, on: false });
    let plain = canvas.lines(0, canvas.width, false).join("\n");
    for part in ["/sensor", "/controller", "/scan", "▶", "╭", "╯"] {
        assert!(plain.contains(part), "{part} missing in\n{plain}");
    }
    assert!(!plain.contains('\x1b'), "no colours asked for");
    let colours: BTreeSet<Color> = canvas.cells.iter().flatten().map(|c| c.color).collect();
    assert!(colours.contains(&Color::Red) && colours.contains(&Color::Yellow) && colours.contains(&Color::Green));
    let painted = canvas.lines(0, canvas.width, true).join("\n");
    assert!(painted.contains("\x1b[0;31") && painted.contains("\x1b[0;33"));
}

#[test]
fn services_and_actions_are_drawn_with_their_own_lines() {
    let mut model = synthetic(
        &["/client", "/server", "/pilot", "/robot"],
        &[("/ask", "/client", "/server"), ("/go", "/pilot", "/robot")],
    );
    model.links[0].kind = LinkKind::Service;
    model.links[1].kind = LinkKind::Action;
    let l = layout::layout(&model);
    let plain = render::draw(&model, &l, None, Motion { t: 0.0, on: false }).lines(0, 200, false).join("\n");
    assert!(plain.contains('═'), "{plain}");
    assert!(plain.contains('≡'), "{plain}");
}

#[test]
fn what_flows_moves_along_its_line() {
    let model = synthetic(&["/a", "/b"], &[("/t", "/a", "/b")]);
    let l = layout::layout(&model);
    let at = |t: f64| {
        let canvas = render::draw(&model, &l, None, Motion { t, on: true });
        canvas
            .cells
            .iter()
            .enumerate()
            .flat_map(|(y, row)| row.iter().enumerate().filter(|(_, c)| c.ch == '*').map(move |(x, _)| (x, y)))
            .collect::<Vec<_>>()
    };
    let first = at(0.0);
    assert_eq!(first.len(), 1, "one mark on a link with traffic");
    assert_ne!(at(0.3), first, "it moves");
    assert!(
        at(0.0).len() == 1
            && render::draw(&model, &l, None, Motion { t: 0.0, on: false }).cells.iter().flatten().all(|c| c.ch != '*')
    );
    // Nothing flows, nothing moves.
    let mut quiet = model.clone();
    quiet.links[0].rate = 0.0;
    assert!(render::draw(&quiet, &l, None, Motion { t: 1.0, on: true }).cells.iter().flatten().all(|c| c.ch != '*'));
}

#[test]
fn what_is_chosen_stands_out() {
    let model = synthetic(&["/a", "/b"], &[("/t", "/a", "/b")]);
    let l = layout::layout(&model);
    let canvas = render::draw(&model, &l, Some(Selected::Box(0)), Motion { t: 0.0, on: false });
    assert!(canvas.cells.iter().flatten().any(|c| c.reverse), "the name of the chosen box");
    let canvas = render::draw(&model, &l, Some(Selected::Link(0)), Motion { t: 0.0, on: false });
    assert!(canvas.cells.iter().flatten().any(|c| c.bold && c.ch == '─'), "the chosen line");
}

#[test]
fn keys_from_the_terminal() {
    assert_eq!(live::keys(b"q"), [Key::Char('q')]);
    assert_eq!(live::keys(b"\t\x1b[Z"), [Key::Next, Key::Previous]);
    assert_eq!(live::keys(b"\x1b[A\x1b[B\x1b[C\x1b[D"), [Key::Up, Key::Down, Key::Right, Key::Left]);
    assert_eq!(live::keys(b"/ab\x7f\r"), [Key::Char('/'), Key::Char('a'), Key::Char('b'), Key::Erase, Key::Enter]);
    assert_eq!(live::keys(b"\x1b"), [Key::Escape]);
    assert!(live::keys(b"").is_empty());
}

#[test]
fn once_is_a_picture_with_its_legend() {
    let t = TestDomain::new();
    let mut talker = t.component("talker");
    let mut listener = t.component("listener");
    let mut out = talker.connect_out_dyn("/chatter", TEXT, Options::default()).unwrap();
    let _input = listener.connect_in_dyn("/chatter", TEXT, Options::default()).unwrap();
    out.set(&text("hi")).unwrap();
    let picture = live::picture(None, &t.view(), false, false);
    assert!(picture.contains("/talker") && picture.contains("/listener") && picture.contains("/chatter"), "{picture}");
    assert!(picture.contains("2 components and nodes, 1 links"), "{picture}");
    assert!(picture.contains("cromd is not running"), "no daemon in a test domain");
    assert!(!picture.contains('\x1b'));
    // A filter keeps what matches and what it connects to.
    let (model, _) = live::map(None, &t.view(), false, "listener");
    assert_eq!(model.boxes.len(), 2, "the listener and who feeds it");
    let (model, _) = live::map(None, &t.view(), false, "nothing_like_this");
    assert!(model.boxes.is_empty() && model.links.is_empty());
}

#[test]
fn a_reader_that_has_not_read_yet_is_joined_to_its_writer() {
    let t = TestDomain::new();
    let mut talker = t.component("talker");
    let mut sleepy = t.component("sleepy");
    let mut out = talker.connect_out_dyn("/news", TEXT, Options::default()).unwrap();
    out.set(&text("first")).unwrap();
    let _input = sleepy.connect_in_dyn("/news", TEXT, Options::default()).unwrap();
    let model = model::model(None, &t.view(), false);
    let news = link_of(&model, "/news");
    assert_eq!((news.from.as_str(), news.to.as_str()), ("/talker", "/sleepy"), "joined to who writes it");
    assert!(matches!(news.health, Health::Ok | Health::Idle), "{:?}", news.health);
    assert!(model.boxes.iter().all(|b| b.kind != BoxKind::Nobody), "somebody writes it");
}

#[test]
fn what_nobody_writes_comes_from_one_box() {
    let t = TestDomain::new();
    let mut nav = t.component("nav");
    let _goal = nav.connect_in_dyn("/goal_pose", TEXT, Options::default()).unwrap();
    let _pose = nav.connect_in_dyn("/initialpose", TEXT, Options::default()).unwrap();
    let model = model::model(None, &t.view(), false);
    let nobody: Vec<&NodeBox> = model.boxes.iter().filter(|b| b.kind == BoxKind::Nobody).collect();
    assert_eq!(nobody.len(), 1, "{:?}", ids(&model));
    assert_eq!(nobody[0].health, Health::Idle);
    for topic in ["/goal_pose", "/initialpose"] {
        assert!(nobody[0].detail.iter().any(|l| l.contains(topic)), "{:?}", nobody[0].detail);
    }
    // Both from the same box to the same box: one line, that says how many it stands for.
    assert_eq!(model.links.len(), 1, "{:?}", model.links);
    assert_eq!(model.links[0].from, nobody[0].id);
    assert!(model.links[0].name.ends_with(" +1"), "{}", model.links[0].name);
}

#[test]
fn topics_between_the_same_two_boxes_are_one_line() {
    let t = TestDomain::new();
    let mut base = t.component("base");
    let mut nav = t.component("nav");
    let mut odom = base.connect_out_dyn("/odom", TEXT, Options::default()).unwrap();
    let mut scan = base.connect_out_dyn("/scan", TEXT, Options::default()).unwrap();
    let mut tf = base.connect_out_dyn("/tf", TEXT, Options::default()).unwrap();
    let mut inputs: Vec<_> =
        ["/odom", "/scan", "/tf"].iter().map(|n| nav.connect_in_dyn(n, TEXT, Options::default()).unwrap()).collect();
    for o in [&mut odom, &mut scan, &mut tf] {
        o.set(&text("x")).unwrap();
    }
    for i in &mut inputs {
        i.get().unwrap();
    }
    let model = model::model(None, &t.view(), false);
    assert_eq!(model.links.len(), 1, "{:?}", model.links);
    let link = &model.links[0];
    assert_eq!(link.name, "/odom +2");
    for topic in ["/odom", "/scan", "/tf"] {
        assert!(link.detail.iter().any(|l| l.starts_with(topic)), "{topic} in {:?}", link.detail);
    }
}

#[test]
fn one_topic_to_many_readers_is_one_bus_that_branches() {
    // /tf from the robot to three readers in two columns: one port, one track, a T where
    // it branches.
    let model = synthetic(
        &["/robot", "/localizer", "/mapper", "/planner"],
        &[
            ("/tf", "/robot", "/localizer"),
            ("/tf", "/robot", "/mapper"),
            ("/map", "/mapper", "/planner"),
            ("/tf", "/robot", "/planner"),
        ],
    );
    let l = layout::layout(&model);
    check(&model, &l);
    let tf: Vec<usize> = (0..model.links.len()).filter(|&k| model.links[k].name == "/tf").collect();
    let starts: BTreeSet<(usize, usize)> = tf.iter().map(|&k| l.routes[k].as_ref().unwrap().points[0]).collect();
    assert_eq!(starts.len(), 1, "one port for the bus: {starts:?}");
    let robot = &l.boxes[0];
    assert_eq!(robot.height, 2 + 2, "one port, two lines of text: {robot:?}");
    let picture = render::draw(&model, &l, None, Motion { t: 0.0, on: false }).lines(0, l.width, false).join("\n");
    assert!(picture.contains('├') || picture.contains('┬') || picture.contains('┤'), "{picture}");
    assert_eq!(picture.matches("/tf").count(), 1, "the name once, on the bus: {picture}");
}

#[test]
fn lines_that_cross_and_lines_that_branch_are_told_apart() {
    // Two buses: a crossing where they meet, a T only where one branches.
    let model = synthetic(
        &["/a", "/b", "/c", "/d"],
        &[("/x", "/a", "/d"), ("/y", "/b", "/c"), ("/x", "/a", "/c"), ("/z", "/c", "/d")],
    );
    let l = layout::layout(&model);
    check(&model, &l);
    let canvas = render::draw(&model, &l, None, Motion { t: 0.0, on: false });
    // Every line cell joins what is next to it: no line ends in the middle of nowhere.
    let at = |x: usize, y: usize| canvas.cells.get(y).and_then(|r| r.get(x)).map_or(' ', |c| c.ch);
    for y in 0..canvas.height {
        for x in 0..canvas.width {
            let ch = at(x, y);
            let up = "│┼├┤┬┴┘└┐┌".contains(ch);
            if "┬┼├┤┐┌".contains(ch) && up {
                assert!(
                    "│┼├┤┴┘└▶".contains(at(x, y + 1)) || at(x, y + 1) == '*',
                    "{ch} at ({x}, {y}) goes down to nothing"
                );
            }
        }
    }
}

#[test]
fn a_driver_in_a_loop_goes_first() {
    // driver → sensors → controller → driver: the box that writes most more than it reads
    // starts the picture, and the loop closes back to it.
    let model = synthetic(
        &["/controller", "/driver", "/sensors"],
        &[
            ("/scan", "/driver", "/sensors"),
            ("/odom", "/driver", "/sensors"),
            ("/imu", "/driver", "/controller"),
            ("/points", "/sensors", "/controller"),
            ("/cmd_vel", "/controller", "/driver"),
        ],
    );
    let l = layout::layout(&model);
    check(&model, &l);
    let column = |id: &str| l.boxes[model.boxes.iter().position(|b| b.id == id).unwrap()].column;
    assert_eq!((column("/driver"), column("/sensors"), column("/controller")), (0, 1, 2));
}

#[test]
fn a_cut_name_keeps_how_many_more_it_stands_for() {
    assert_eq!(fit("/odometry/filtered +2", 20), "/odometry/filter… +2");
    assert_eq!(fit("/odometry/filtered +2", 21), "/odometry/filtered +2");
    assert_eq!(fit("/a +12", 4), "/a …");
    assert_eq!(fit("version +x", 6), "versi…", "not a count");
    assert_eq!(fit("+3", 1), "…");
    for room in 0..25 {
        assert!(fit("/a/long/topic/name +7", room).chars().count() <= room, "room {room}");
    }
}

// The live map without a terminal: what each key does, how the picture is kept in sight,
// and what a frame shows.

fn press(state: &mut live::State, model: &Model, keys: &[Key]) -> bool {
    keys.iter().any(|k| state.key(k.clone(), model))
}

#[test]
fn tab_chooses_boxes_then_links_round_and_round() {
    let model = synthetic(&["/a", "/b", "/c"], &[("/t", "/a", "/b")]);
    let mut s = live::State::default();
    let mut seen = Vec::new();
    for _ in 0..5 {
        assert!(!s.key(Key::Next, &model));
        seen.push(s.selected.unwrap());
    }
    assert_eq!(seen, [Selected::Box(0), Selected::Box(1), Selected::Box(2), Selected::Link(0), Selected::Box(0)]);
    s.key(Key::Previous, &model);
    assert_eq!(s.selected, Some(Selected::Link(0)), "back from the first is the last");
    s.key(Key::Previous, &model);
    assert_eq!(s.selected, Some(Selected::Box(2)));
    // Nothing chosen: backwards starts from the last.
    let mut s = live::State::default();
    s.key(Key::Previous, &model);
    assert_eq!(s.selected, Some(Selected::Link(0)));
    // A choice no longer in the model: forwards starts again from the first.
    s.selected = Some(Selected::Box(9));
    s.key(Key::Next, &model);
    assert_eq!(s.selected, Some(Selected::Box(0)));
    // Nothing to choose: nothing chosen.
    let empty = synthetic(&[], &[]);
    s.key(Key::Next, &empty);
    assert_eq!(s.selected, None);
    s.selected = Some(Selected::Box(0));
    s.key(Key::Previous, &empty);
    assert_eq!(s.selected, None);
}

#[test]
fn keys_move_pause_show_all_and_quit() {
    let model = synthetic(&["/a"], &[]);
    let mut s = live::State::default();
    assert!(!press(&mut s, &model, &[Key::Right, Key::Char('l'), Key::Down, Key::Char('j'), Key::Char('j')]));
    assert_eq!(s.scroll, (16, 12));
    press(&mut s, &model, &[Key::Left, Key::Char('k')]);
    assert_eq!(s.scroll, (8, 8));
    // Never past the top left corner.
    press(&mut s, &model, &[Key::Char('h'), Key::Left, Key::Up, Key::Up, Key::Up]);
    assert_eq!(s.scroll, (0, 0));
    press(&mut s, &model, &[Key::Char('p'), Key::Char('a')]);
    assert!(s.paused && s.all);
    press(&mut s, &model, &[Key::Char('p'), Key::Char('a')]);
    assert!(!s.paused && !s.all);
    // Keys that do nothing do nothing.
    let before = s.clone();
    press(&mut s, &model, &[Key::Char('z'), Key::Enter, Key::Erase]);
    assert_eq!(s, before);
    assert!(s.key(Key::Char('q'), &model), "q ends it");
}

#[test]
fn a_filter_is_typed_after_a_slash() {
    let model = synthetic(&["/a", "/b"], &[("/t", "/a", "/b")]);
    let mut s = live::State { selected: Some(Selected::Box(1)), ..live::State::default() };
    s.key(Key::Char('/'), &model);
    assert_eq!(s.typing.as_deref(), Some(""));
    // While typing, every key is a letter: q does not end it, a does not show all.
    assert!(!press(&mut s, &model, &[Key::Char('s'), Key::Char('q'), Key::Char('a'), Key::Char('n')]));
    assert!(!s.all);
    press(&mut s, &model, &[Key::Erase, Key::Char('\u{1}'), Key::Next, Key::Right]);
    assert_eq!((s.typing.as_deref(), s.scroll), (Some("sqa"), (0, 0)), "Tab, arrows and control keys are not typed");
    press(&mut s, &model, &[Key::Erase, Key::Erase, Key::Char('c'), Key::Char('a'), Key::Char('n')]);
    s.key(Key::Enter, &model);
    assert_eq!((s.filter.as_str(), s.typing.as_ref(), s.selected), ("scan", None, None), "applied, choice forgotten");
    // Typed again from what it was; Escape leaves it as it was.
    s.key(Key::Char('/'), &model);
    assert_eq!(s.typing.as_deref(), Some("scan"));
    press(&mut s, &model, &[Key::Erase, Key::Escape]);
    assert_eq!((s.filter.as_str(), s.typing.as_ref()), ("scan", None));
    // Escape, not typing: no choice and no filter.
    s.key(Key::Next, &model);
    s.key(Key::Escape, &model);
    assert_eq!((s.filter.as_str(), s.selected), ("", None));
}

#[test]
fn the_chosen_box_is_kept_in_sight_and_the_picture_within_its_edges() {
    let names: Vec<String> = (0..12).map(|i| format!("/node_{i:02}")).collect();
    let names: Vec<&str> = names.iter().map(String::as_str).collect();
    let chain: Vec<(String, &str, &str)> =
        names.windows(2).map(|w| (format!("/t{}", &w[0][6..]), w[0], w[1])).collect();
    let links: Vec<(&str, &str, &str)> = chain.iter().map(|(t, a, b)| (t.as_str(), *a, *b)).collect();
    let model = synthetic(&names, &links);
    let l = layout::layout(&model);
    let (cols, rows) = (40, 10);
    assert!(l.width > cols, "a picture wider than the terminal: {}", l.width);
    // The last box chosen: the picture moves to it.
    let last = names.len() - 1;
    let mut s = live::State { selected: Some(Selected::Box(last)), ..live::State::default() };
    s.fit(&model, &l, cols, rows);
    let p = &l.boxes[last];
    assert!(s.scroll.0 <= p.x && p.x < s.scroll.0 + cols, "{:?} not in sight from {:?}", p, s.scroll);
    // Moved too far: back to the edge.
    s.selected = None;
    s.scroll = (10_000, 10_000);
    s.fit(&model, &l, cols, rows);
    assert_eq!(s.scroll, (l.width - cols, l.height.saturating_sub(rows)));
    // The first chosen again: back to the left.
    s.selected = Some(Selected::Box(0));
    s.fit(&model, &l, cols, rows);
    assert_eq!(s.scroll.0, l.boxes[0].x.saturating_sub(2));
    // A link chosen does not move it; a choice that went away is forgotten.
    s.selected = Some(Selected::Link(0));
    let scroll = s.scroll;
    s.fit(&model, &l, cols, rows);
    assert_eq!((s.selected, s.scroll), (Some(Selected::Link(0)), scroll));
    let fewer = synthetic(&names[..2], &links[..1]);
    s.selected = Some(Selected::Link(3));
    s.fit(&fewer, &layout::layout(&fewer), cols, rows);
    assert_eq!(s.selected, None);
    s.selected = Some(Selected::Box(5));
    s.fit(&fewer, &layout::layout(&fewer), cols, rows);
    assert_eq!(s.selected, None);
    // A picture smaller than the terminal never moves.
    s.scroll = (7, 7);
    s.fit(&fewer, &layout::layout(&fewer), 200, 100);
    assert_eq!(s.scroll, (0, 0));
}

#[test]
fn a_frame_has_its_title_picture_legend_and_pane() {
    let mut model = synthetic(&["/a", "/b"], &[("/t", "/a", "/b")]);
    model.boxes[0].detail = vec!["/a: a component".into(), "running 10 Hz".into()];
    model.links[0].detail = vec!["first line, replaced".into(), "10 Hz".into()];
    let l = layout::layout(&model);
    let still = render::Motion { t: 0.0, on: false };
    let (cols, rows) = (100, 30);
    let lines = |frame: &str| frame.split("\r\n").count();
    let mut s = live::State::default();
    let f = live::frame(7, &model, &l, &s, still, (cols, rows));
    assert!(f.starts_with("\x1b[H\x1b[1m crom graph — domain 7\x1b[0m"), "{f:?}");
    assert_eq!(lines(&f), 1 + live::picture_rows(rows) + 1 + 6);
    assert!(f.contains("2 components and nodes, 1 links") && f.contains("\x1b[32m3 fine\x1b[0m"), "{f:?}");
    assert!(f.contains("Tab/Shift-Tab: choose a box or a link"), "the keys, with nothing chosen");
    // Paused and filtered: said in the title.
    s.paused = true;
    s.filter = "/t".into();
    let f = live::frame(7, &model, &l, &s, still, (cols, rows));
    assert!(f.contains("domain 7  [paused]  [filter: /t]"), "{f:?}");
    // What is chosen fills the pane: a box, its own lines; a link, what it is first.
    s.selected = Some(Selected::Box(0));
    assert!(live::frame(7, &model, &l, &s, still, (cols, rows)).contains("/a: a component\x1b[K\r\nrunning 10 Hz"));
    s.selected = Some(Selected::Link(0));
    let f = live::frame(7, &model, &l, &s, still, (cols, rows));
    assert!(f.contains("topic /t: /a → /b\x1b[K\r\n10 Hz") && !f.contains("replaced"), "{f:?}");
    for (kind, said) in [(LinkKind::Service, "service /t"), (LinkKind::Action, "action /t")] {
        model.links[0].kind = kind;
        assert!(live::frame(7, &model, &l, &s, still, (cols, rows)).contains(said), "{said}");
    }
    // While a filter is typed, the pane says so.
    s.typing = Some("sc".into());
    assert!(live::frame(7, &model, &l, &s, still, (cols, rows)).contains("filter: sc_   (Enter: apply, Esc: cancel)"));
    // A terminal too small: three rows of picture at least, every line cut to its width.
    let f = live::frame(7, &model, &l, &s, still, (20, 4));
    assert_eq!(lines(&f), 1 + 3 + 1 + 6);
    assert_eq!(live::picture_rows(4), 3);
    // Without a daemon, unreached, and machines that told nothing: the legend says why.
    model.daemon = false;
    assert!(live::frame(7, &model, &l, &s, still, (cols, rows)).contains("cromd is not running"));
    model.daemon = true;
    model.unreached = Some("no router at tcp/localhost:7447".into());
    model.silent = vec![crom::remote::Silent { host: "robot".into(), gone_for: None }];
    let f = live::frame(7, &model, &l, &s, still, (cols, rows));
    assert!(
        f.contains("\x1b[33m   (no router at tcp/localhost:7447)")
            && f.contains("(crom@robot: no answer, it did not answer")
    );
    // The same legend, with and without colours, for crom graph --once.
    let t = TestDomain::new();
    let plain = live::picture(None, &t.view(), false, false);
    assert!(
        plain.contains("0 components and nodes, 0 links: 0 fine 0 to look at 0 wrong 0 quiet")
            && !plain.contains('\x1b')
    );
    let painted = live::picture(None, &t.view(), false, true);
    assert!(painted.contains("\x1b[32m0 fine\x1b[0m") && painted.contains("\x1b[33m0 to look at"), "{painted:?}");
}
