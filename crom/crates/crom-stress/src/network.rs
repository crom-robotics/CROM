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

//! Network: two machines (network namespaces joined by a veth pair, `ns.rs`) each with its
//! domain, its cromd and its Zenoh router, the link under netem and cut at seeded moments;
//! and the bridge to ROS 2 nodes on the other machine under load. No root: the bench is root
//! only in a user namespace of its own.

use crate::check::{judge_history_losses, judge_reads, reads};
use crate::fleet::Scn;
use crate::jsonl::{as_u64, f64_of, int, list_of, str_of, text, u64_of, Value};
use crate::ns::Lab;
use crate::roles::first_of;
use crate::scale::{pairs, port};
use crate::wire::Histogram;
use crate::worker::{component, now_ns, say, until_exit, Timeline, Worker};
use crom::testing::msg::{Fibonacci, FibonacciFeedback, FibonacciGoal, FibonacciResult, FibonacciSequence};
use crom::{ActionEvent, GoalId, GoalStatus};
use std::collections::HashMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};

fn secs(s: f64) -> Duration {
    Duration::from_secs_f64(s)
}

/// The roles this module serves.
pub const ROLES: &[&str] = &["goal_server", "goal_client"];

/// Runs role `role`.
pub fn run(role: &str, w: &mut Worker) -> Result<(), String> {
    match role {
        "goal_server" => goal_server(w),
        "goal_client" => goal_client(w),
        other => Err(format!("unknown role {other}")),
    }
}

// The first `order` numbers of Fibonacci: what a goal of that order ends with.
fn fibonacci(order: usize) -> Vec<i32> {
    let mut s: Vec<i32> = Vec::with_capacity(order);
    for i in 0..order {
        let next = if i < 2 { i as i32 } else { s[i - 1].wrapping_add(s[i - 2]) };
        s.push(next);
    }
    s
}

/// An action server pursuing many goals at once: one number more each `step_ms`, as news,
/// and the whole sequence as result; a goal of order 0 is refused.
fn goal_server(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let step = Duration::from_millis(u64_of(&a, "step_ms").max(1));
    let mut c = component(str_of(&a, "name"))?;
    let mut server = c.serve_action_goals::<Fibonacci>(str_of(&a, "action")).map_err(|e| e.to_string())?;
    // Per goal pursued: its order, how far it got, when it moves next.
    let mut goals: HashMap<GoalId, (usize, usize, Instant)> = HashMap::new();
    let (mut accepted, mut rejected, mut succeeded, mut repeated) = (0u64, 0u64, 0u64, 0u64);
    let (mut errors, mut first_error) = (0u64, String::new());
    let mut seen: HashMap<GoalId, ()> = HashMap::new();
    say("ready");
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        match w.control.poll().as_deref() {
            Some("exit") => break,
            Some("status") => say(&format!("status {}", int(succeeded).line().trim_end())),
            _ => {}
        }
        let mut failed = |e: crom::Error, errors: &mut u64| {
            *errors += 1;
            if first_error.is_empty() {
                first_error = e.to_string();
            }
        };
        loop {
            match server.take_goal() {
                Ok(Some((id, goal))) => {
                    if seen.insert(id, ()).is_some() {
                        repeated += 1;
                    }
                    let r = if goal.order <= 0 {
                        rejected += 1;
                        server.reject(id)
                    } else {
                        accepted += 1;
                        goals.insert(id, (goal.order as usize, 0, Instant::now() + step));
                        server.accept(id)
                    };
                    if let Err(e) = r {
                        failed(e, &mut errors);
                    }
                }
                Ok(None) => break,
                Err(e) => {
                    failed(e, &mut errors);
                    break;
                }
            }
        }
        let now = Instant::now();
        let mut done = Vec::new();
        for (id, (order, at, next)) in goals.iter_mut() {
            if now < *next {
                continue;
            }
            *at += 1;
            *next = now + step;
            let so_far = FibonacciSequence { sequence: fibonacci(*at) };
            let r = if *at >= *order {
                done.push(*id);
                server.succeed(*id, &FibonacciResult(so_far))
            } else {
                server.feedback(*id, &FibonacciFeedback(so_far))
            };
            if let Err(e) = r {
                failed(e, &mut errors);
            }
        }
        for id in done {
            goals.remove(&id);
            succeeded += 1;
        }
        if let Err(e) = server.poll() {
            failed(e, &mut errors);
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    w.log.event(
        "final",
        vec![
            ("accepted", int(accepted)),
            ("rejected", int(rejected)),
            ("succeeded", int(succeeded)),
            ("repeated", int(repeated)),
            ("pursued_at_end", int(goals.len() as u64)),
            ("errors", int(errors)),
            ("first_error", text(first_error)),
        ],
    );
    Ok(())
}

// A goal sent and what came of it.
struct Sent {
    order: usize,
    at: Instant,
    asked_ns: u64,
    decided: u32,
    finished: u32,
    news: u64,
    given_up: bool,
}

/// An action client sending a goal every `period_ms` (orders from the seed, 0 now and then:
/// to be refused), at most `window` pending, giving a goal up after `timeout_ms`. Every
/// goal must be decided once and end once, with the right result.
fn goal_client(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let period = Duration::from_millis(u64_of(&a, "period_ms").max(1));
    let window = u64_of(&a, "window").max(1) as usize;
    let timeout = Duration::from_millis(u64_of(&a, "timeout_ms").max(100));
    let mut c = component(str_of(&a, "name"))?;
    let mut client = c.action_client::<Fibonacci>(str_of(&a, "action")).map_err(|e| e.to_string())?;
    let deadline = Instant::now() + Duration::from_secs(u64_of(&a, "ready_secs").max(20));
    while !client.server_ready() {
        if Instant::now() > deadline {
            return Err("no server for the goal client".into());
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    say("ready");
    let mut sent: HashMap<GoalId, Sent> = HashMap::new();
    let (mut goals, mut succeeded, mut rejected, mut wrong, mut twice, mut unexpected) = (0u64, 0, 0, 0, 0, 0u64);
    let (mut timed_out, mut late, mut lost, mut told_lost, mut errors) = (0u64, 0u64, 0u64, 0u64, 0u64);
    let mut first_wrong = String::new();
    let mut first_error = String::new();
    let mut timeouts: Vec<Value> = Vec::new();
    let mut ends = Timeline::default();
    let mut latency = Histogram::default();
    let mut next = Instant::now();
    let mut going = false;
    let mut finishing: Option<Instant> = None;
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        match w.control.poll().as_deref() {
            Some("go") => {
                going = true;
                next = Instant::now();
            }
            Some("finish") => finishing = Some(Instant::now() + timeout),
            Some("exit") => break,
            _ => {}
        }
        let open = |s: &Sent| !s.given_up && (s.decided == 0 || (s.order > 0 && s.finished == 0));
        let pending = sent.values().filter(|s| open(s)).count();
        if going && finishing.is_none() && Instant::now() >= next && pending < window {
            next += period;
            let order = if w.rng.below(8) == 0 { 0 } else { w.rng.range(1, 8) as usize };
            match client.send_goal(&FibonacciGoal { order: order as i32 }) {
                Ok(id) => {
                    goals += 1;
                    let s = Sent {
                        order,
                        at: Instant::now(),
                        asked_ns: now_ns(),
                        decided: 0,
                        finished: 0,
                        news: 0,
                        given_up: false,
                    };
                    sent.insert(id, s);
                }
                Err(e) => {
                    errors += 1;
                    if first_error.is_empty() {
                        first_error = e.to_string();
                    }
                }
            }
        }
        loop {
            match client.take() {
                Ok(Some(ev)) => {
                    let id = match &ev {
                        ActionEvent::Accepted(id)
                        | ActionEvent::Rejected(id)
                        | ActionEvent::Feedback(id, _)
                        | ActionEvent::Finished(id, _, _)
                        | ActionEvent::Lost(id) => *id,
                    };
                    let Some(s) = sent.get_mut(&id) else {
                        unexpected += 1;
                        continue;
                    };
                    if s.given_up && !matches!(ev, ActionEvent::Feedback(..)) {
                        late += 1;
                    }
                    match ev {
                        ActionEvent::Accepted(_) | ActionEvent::Rejected(_) => {
                            s.decided += 1;
                            if s.decided > 1 {
                                twice += 1;
                            }
                            if matches!(ev, ActionEvent::Rejected(_)) {
                                rejected += 1;
                                if s.order > 0 {
                                    wrong += 1;
                                    first_of(&mut first_wrong, format!("goal of order {} refused", s.order));
                                }
                                ends.arrived(s.at.elapsed().as_nanos() as u64);
                            } else if s.order == 0 {
                                wrong += 1;
                                first_of(&mut first_wrong, "goal of order 0 accepted".to_string());
                            }
                        }
                        ActionEvent::Feedback(_, f) => {
                            s.news += 1;
                            if f.0.sequence != fibonacci(f.0.sequence.len()) {
                                wrong += 1;
                                first_of(&mut first_wrong, format!("news {:?}", f.0.sequence));
                            }
                        }
                        ActionEvent::Finished(_, status, r) => {
                            s.finished += 1;
                            ends.arrived(s.at.elapsed().as_nanos() as u64);
                            if s.finished > 1 {
                                twice += 1;
                            } else if status == GoalStatus::Succeeded && r.0.sequence == fibonacci(s.order) {
                                succeeded += 1;
                                latency.add(s.at.elapsed().as_nanos() as u64);
                            } else {
                                wrong += 1;
                                let got = &r.0.sequence;
                                first_of(&mut first_wrong, format!("result {status:?} of order {}: {got:?}", s.order));
                            }
                        }
                        ActionEvent::Lost(_) => lost += 1,
                    }
                }
                Ok(None) => break,
                // Told, not silent (D-171): answers of the goals' services lost on the way.
                Err(crom::Error::Lost { count, .. }) => told_lost += count,
                Err(e) => {
                    errors += 1;
                    if first_error.is_empty() {
                        first_error = e.to_string();
                    }
                    break;
                }
            }
        }
        for s in sent.values_mut() {
            if open(s) && s.at.elapsed() > timeout {
                s.given_up = true;
                timed_out += 1;
                if timeouts.len() < 4096 {
                    // When asked and given up, and how far it got: decided, news, its order.
                    let got = [s.decided, s.news as u32, s.order as u32].map(|n| int(u64::from(n)));
                    timeouts.push(Value::List([int(s.asked_ns), int(now_ns())].into_iter().chain(got).collect()));
                }
            }
        }
        if let Some(until) = finishing {
            let still = sent.values().filter(|s| open(s)).count();
            if still == 0 || Instant::now() >= until {
                let news: u64 = sent.values().map(|s| s.news).sum();
                let mut fields = vec![
                    ("goals", int(goals)),
                    ("succeeded", int(succeeded)),
                    ("rejected", int(rejected)),
                    ("wrong", int(wrong)),
                    ("first_wrong", text(first_wrong.clone())),
                    ("twice", int(twice)),
                    ("unexpected", int(unexpected)),
                    ("timed_out", int(timed_out)),
                    ("late", int(late)),
                    ("lost", int(lost)),
                    ("told_lost", int(told_lost)),
                    ("open", int(still as u64)),
                    ("news", int(news)),
                    ("timeouts", Value::List(timeouts.clone())),
                    ("errors", int(errors)),
                    ("first_error", text(first_error.clone())),
                    ("p50_us", Value::Num(latency.quantile(0.5) as f64 / 1e3)),
                    ("p99_us", Value::Num(latency.quantile(0.99) as f64 / 1e3)),
                    ("max_us", Value::Num(latency.max() as f64 / 1e3)),
                ];
                fields.extend(ends.fields());
                w.log.event("summary", fields);
                say("done");
                return until_exit(w, || Value::Null);
            }
        }
        let _ = client.wait(Duration::from_millis(2));
    }
    Ok(())
}

// ---------- the scenarios ----------

/// The router of `rmw_zenoh`: `CROM_STRESS_ZENOHD`, or found in the ROS 2 installation.
fn zenohd() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("CROM_STRESS_ZENOHD") {
        return Some(PathBuf::from(p));
    }
    let prefixes = std::env::var_os("AMENT_PREFIX_PATH").unwrap_or_default();
    std::env::split_paths(&prefixes).map(|p| p.join("lib/rmw_zenoh_cpp/rmw_zenohd")).find(|p| p.is_file())
}

/// Why `two_machines` cannot run here.
pub fn two_machines_needs() -> Option<String> {
    crate::ns::net_unavailable().or_else(|| {
        zenohd().is_none().then(|| "no rmw_zenohd (source ROS 2 with rmw_zenoh_cpp, or CROM_STRESS_ZENOHD)".into())
    })
}

/// Why `ros2_bridge_load` cannot run here.
pub fn ros2_bridge_needs() -> Option<String> {
    two_machines_needs().or_else(|| {
        let mut c = std::process::Command::new("python3");
        c.args(["-c", "import rclpy, std_msgs.msg, example_interfaces.srv"]);
        crate::ns::run(&mut c, secs(30.0))
            .err()
            .map(|e| format!("no rclpy with std_msgs and example_interfaces (source ROS 2): {e}"))
    })
}

/// The router's port on each machine.
const ROUTER_PORT: u16 = 7447;

/// Two machines, `a` (the scenario's domain) and `b`, joined by `va`/`vb`, each with its
/// router (a's connects to b's) and its daemon.
struct Net {
    lab: Lab,
    b: usize,
    routers: Vec<usize>,
}

const ADDRESS: [&str; 2] = ["10.77.0.1", "10.77.0.2"];
const DEV: [&str; 2] = ["va", "vb"];

fn two_machines_up(scn: &mut Scn, daemons: bool) -> Result<Net, String> {
    let zenohd = zenohd().ok_or("no rmw_zenohd")?;
    let lab = Lab::new(&["crom-a", "crom-b"], scn.left() + secs(180.0))?;
    lab.link((0, DEV[0], ADDRESS[0]), (1, DEV[1], ADDRESS[1]))?;
    let b = scn.add_machine("b")?;
    let ros_log = scn.dir.join("ros_log").to_string_lossy().into_owned();
    for (m, name) in [(0, "a"), (b, "b")] {
        let env = [
            ("CROM_ZENOH_ROUTER", format!("tcp/127.0.0.1:{ROUTER_PORT}")),
            ("ROS_LOG_DIR", ros_log.clone()),
            ("RMW_IMPLEMENTATION", "rmw_zenoh_cpp".to_string()),
        ];
        scn.place(m, name, lab.enter(m), &env);
    }
    let mut routers = Vec::new();
    for (m, name) in [(0usize, "a"), (b, "b")] {
        // a's router reaches b's; each listens on its machine for its own daemon and nodes.
        let mut config = format!("listen/endpoints=[\"tcp/0.0.0.0:{ROUTER_PORT}\"];scouting/multicast/enabled=false");
        if m == 0 {
            config.push_str(&format!(";connect/endpoints=[\"tcp/{}:{ROUTER_PORT}\"]", ADDRESS[1]));
        }
        if wait_before_close_ns() != WAIT_BEFORE_CLOSE_NS {
            config.push_str(&format!("{WAIT_BEFORE_CLOSE_KEY}={}", wait_before_close_ns() / 1000));
        }
        // Its log (on its stdout) kept in `router_<name>.out`: it says when the link between
        // routers closes (wait_before_close) and is made again.
        let out = scn.dir.join(format!("router_{name}.out")).to_string_lossy().into_owned();
        let argv = ["sh", "-c", "exec \"$0\" >\"$1\"", &zenohd.to_string_lossy(), &out].map(String::from);
        let log = std::env::var("CROM_STRESS_ROUTER_LOG").unwrap_or_else(|_| ROUTER_LOG.into());
        let env = [("ZENOH_CONFIG_OVERRIDE", config), ("RUST_LOG", log)];
        routers.push(scn.program_on(m, &format!("router_{name}"), &argv, &env)?);
        lab.wait_listen(m, ROUTER_PORT, secs(15.0))?;
    }
    if daemons {
        scn.start_cromd_on(0)?;
        scn.start_cromd_on(b)?;
    }
    Ok(Net { lab, b, routers })
}

/// A profile of the link: what netem does to what each side sends.
fn netem_profile(rng: &mut crate::wire::Rng, k: usize) -> String {
    if k == 0 {
        return "delay 20ms 5ms distribution normal loss 0.3% duplicate 1% reorder 5% 50%".to_string();
    }
    // TCP under loss carries about MSS / RTT * 1.22 / sqrt(loss): at 0.3 % and 40 ms each
    // way some 350 KB/s (measured with `ss`: some 300 KB/s), kept at twice what
    // `two_machines` sends, so that a loss or a cut does not leave the link behind its load.
    let delay = rng.range(1, 40);
    // netem takes a distribution only with some jitter.
    let jitter = rng.range(1, (delay / 3).max(1));
    let loss = rng.range(0, 3) as f64 / 10.0;
    let dup = rng.range(0, 3);
    let reorder = rng.range(0, 10);
    format!("delay {delay}ms {jitter}ms distribution normal loss {loss}% duplicate {dup}% reorder {reorder}% 50%")
}

fn set_netem(net: &Net, spec: &str) -> Result<(), String> {
    net.lab.netem(0, DEV[0], spec)?;
    net.lab.netem(1, DEV[1], spec)
}

/// A cut of the link: when it went down and came up again (monotonic ns).
#[derive(Debug, Clone, Copy)]
struct Cut {
    down: u64,
    up: u64,
}

/// The lease of the links between routers (`rmw_zenohd`'s configuration): a cut shorter than
/// it keeps the link, a longer one closes it.
const LEASE_NS: u64 = 60_000_000_000;

/// How long a router waits to push what may not be dropped (queries, replies, declarations,
/// and what the gateway publishes with `Block`) on a link that takes nothing, before it closes
/// the link (`rmw_zenohd`'s `block.wait_before_close`). A cut shorter than it loses nothing.
const WAIT_BEFORE_CLOSE_NS: u64 = 5_000_000_000;
const WAIT_BEFORE_CLOSE_KEY: &str = ";transport/link/tx/queue/congestion_control/block/wait_before_close";

/// The routers' `wait_before_close` in this run: `CROM_STRESS_WAIT_BEFORE_CLOSE_MS`, or
/// `rmw_zenohd`'s.
fn wait_before_close_ns() -> u64 {
    std::env::var("CROM_STRESS_WAIT_BEFORE_CLOSE_MS")
        .ok()
        .and_then(|v| v.parse::<u64>().ok())
        .map_or(WAIT_BEFORE_CLOSE_NS, |ms| ms * 1_000_000)
}

/// What the routers log: warnings, and each time the link between them is made.
const ROUTER_LOG: &str = "warn,zenoh::net::runtime=info,zenoh::net::runtime::orchestrator=debug";

/// How many times router `a` made the link to `b` again after the first, from its log.
fn links_remade(scn: &Scn) -> u64 {
    let log = std::fs::read_to_string(scn.dir.join("router_a.out")).unwrap_or_default();
    (log.matches("Successfully connected to configured peer").count() as u64).saturating_sub(1)
}

/// How long after a cut heals fresh communication must be back. Within the lease the link
/// stays and TCP resends what is pending: its wait doubles while the link is down, so its next
/// try comes at most one doubled wait after the heal, about the cut plus the wait it had
/// before it (twice the cut); then the backlog drains (5 s). Past the lease the routers connect
/// again, retried every 4 s at most, and announce everything again (10 s).
fn resume_bound_ns(cut: &Cut) -> u64 {
    let length = cut.up - cut.down;
    if length < LEASE_NS {
        2 * length + 5 * SECOND
    } else {
        10 * SECOND
    }
}

// When fresh communication came back after `cut` on a channel, from its silences and stale
// stretches: ns from the heal to the first arrival after it, or past the backlog drained from
// there (stale arrivals) when there was one; `None` if nothing came after it.
fn resumed_after(cut: &Cut, silences: &[Value], stale: &[Value], last_arrival: u64) -> Option<u64> {
    if last_arrival < cut.up {
        return None;
    }
    let (silences, stale) = (spans(silences), spans(stale));
    let first = silences.iter().find(|(from, to)| *from <= cut.up && *to > cut.up).map_or(cut.up, |s| s.1);
    let fresh = stale
        .iter()
        .filter(|(from, to)| *from <= first + crate::worker::SILENCE_NS && *to >= first)
        .map(|s| s.1)
        .fold(first, u64::max);
    Some(fresh - cut.up)
}

// Spans `[from, to]` of a list of pairs.
fn spans(v: &[Value]) -> Vec<(u64, u64)> {
    v.iter()
        .filter_map(|p| match p.as_list() {
            Some([a, b, ..]) => Some((as_u64(a), as_u64(b))),
            _ => None,
        })
        .collect()
}

const SECOND: u64 = 1_000_000_000;

/// Two machines with their domains, daemons and routers, the link with netem and cut at
/// seeded moments: topics with history and latest-only, services and actions both ways.
pub fn two_machines(scn: &mut Scn) -> Result<(), String> {
    let net = two_machines_up(scn, true)?;
    let b = net.b;
    let full = scn.full();
    // A clean link first, then netem (profiles changed now and then at the full level) and cuts.
    let (rate, clean_secs, run_secs, ncuts) = if full { (200.0, 60.0, 600.0, 20usize) } else { (100.0, 6.0, 46.0, 3) };
    let net_port = |topic: &str, tid: u64, more: Vec<(&str, Value)>| {
        let mut m = vec![("network", Value::Bool(true))];
        m.extend(more);
        port(topic, tid, m)
    };
    let hist = |n: u64| vec![("history", int(n)), ("mode", text("drain")), ("timeline", Value::Bool(true))];
    let latest = || vec![("timeline", Value::Bool(true))];
    // a writes 1 (history), 2 (latest only), 3 (big, elastic, lent to Zenoh); b writes 11, 12.
    let a_outs = vec![
        net_port("/net/ab/hist", 1, vec![("history", int(256))]),
        net_port("/net/ab/latest", 2, vec![]),
        // At 2 Hz, some 64 KB/s: with the rest, under half of what the lossy link carries, so
        // that what piles up during a cut drains in a moment once it heals. Measured
        // (2026-12-28, `ss` in the namespace of router a): under the profiles of
        // `netem_profile` TCP keeps a window of 10 to 15 segments, some 300 KB/s; at 5 Hz
        // (160 KB/s, near 300 KB/s in all) a loss left the window at 1 to 4 segments, regained
        // over some 12 s while the backlog grew, and a cut of 1 s took 10 to 20 s to come back.
        net_port(
            "/net/ab/big",
            3,
            vec![("history", int(64)), ("min", int(16 << 10)), ("max", int(48 << 10)), ("every", int(rate as u64 / 2))],
        ),
    ];
    let b_outs =
        vec![net_port("/net/ba/hist", 11, vec![("history", int(256))]), net_port("/net/ba/latest", 12, vec![])];
    let a_ins = vec![net_port("/net/ba/hist", 11, hist(256)), net_port("/net/ba/latest", 12, latest())];
    let b_ins = vec![
        net_port("/net/ab/hist", 1, hist(256)),
        net_port("/net/ab/latest", 2, latest()),
        net_port("/net/ab/big", 3, hist(64)),
    ];
    let node = |id: u64, outs: Vec<Value>, ins: Vec<Value>, expect: &[(u64, u64)]| {
        Value::obj(vec![
            ("id", int(id)),
            ("rate", Value::Num(rate)),
            ("latency", Value::Bool(true)),
            ("outs", Value::List(outs)),
            ("ins", Value::List(ins)),
            ("expect", pairs(expect)),
            ("finish_secs", Value::Num(30.0)),
        ])
    };
    let ta = scn.spawn_on(0, "topics_a", "pubsub", node(1, a_outs, a_ins, &[(11, 2), (12, 2)]))?;
    let tb = scn.spawn_on(b, "topics_b", "pubsub", node(2, b_outs, b_ins, &[(1, 1), (2, 1), (3, 1)]))?;
    // On a, a reader of a's own topic: the local path, untouched by the network.
    let local = Value::obj(vec![
        ("id", int(0)),
        ("ins", Value::List(vec![port("/net/ab/hist", 1, vec![("history", int(256)), ("mode", text("drain"))])])),
        ("expect", pairs(&[(1, 1)])),
    ]);
    let la = scn.spawn_on(0, "local_a", "pubsub", local)?;
    let server =
        |svc: &str| Value::obj(vec![("services", Value::List(vec![text(svc)])), ("network", Value::Bool(true))]);
    let sa = scn.spawn_on(0, "server_a", "server", server("/net/add_a"))?;
    let sb = scn.spawn_on(b, "server_b", "server", server("/net/add_b"))?;
    let gs = scn.spawn_on(
        0,
        "goals_a",
        "goal_server",
        Value::obj(vec![("action", text("/net/fib")), ("step_ms", int(20))]),
    )?;
    scn.expect_all(&[sa, sb, gs], "ready", secs(10.0))?;
    let asker = |svc: &str, id: u64| {
        Value::obj(vec![
            ("service", text(svc)),
            ("id", int(id)),
            ("network", Value::Bool(true)),
            ("rate", Value::Num(50.0)),
            ("window", int(32)),
            ("timeout_ms", int(2000)),
            ("ready_secs", int(40)),
        ])
    };
    let ab = scn.spawn_on(b, "asker_b", "asker", asker("/net/add_a", 1))?;
    let aa = scn.spawn_on(0, "asker_a", "asker", asker("/net/add_b", 2))?;
    let gc = scn.spawn_on(
        b,
        "goals_b",
        "goal_client",
        Value::obj(vec![
            ("action", text("/net/fib")),
            ("period_ms", int(100)),
            ("window", int(16)),
            ("timeout_ms", int(4000)),
            ("ready_secs", int(40)),
        ]),
    )?;
    let set_up = Instant::now();
    scn.expect_all(&[ab, aa, gc], "ready", secs(45.0))?;
    scn.send_all(&[ta, tb, gc], "go");
    scn.expect_all(&[ta, tb, la], "ready", secs(45.0))?;
    scn.metric("discovery_across_machines_ms", int(set_up.elapsed().as_millis() as u64));
    let all = [ta, tb, la, sa, sb, gs, ab, aa, gc];
    let mut watched: Vec<usize> = all.to_vec();
    watched.extend(&net.routers);
    let clean_from = now_ns();
    scn.run_for(secs(clean_secs), &watched)?;
    scn.steady_from_now();
    let mut profiles = vec![netem_profile(&mut scn.rng, 0)];
    let lossy_from = now_ns();
    set_netem(&net, &profiles[0])?;
    let start = Instant::now();
    let total = secs(run_secs - clean_secs);
    // Cuts at seeded moments, apart enough to see each heal. Short ones and long ones in
    // turn: a short cut (under the routers' wait_before_close) keeps the link and loses
    // nothing; a long one closes it (what was held back is lost and counted) and the routers
    // make it again. At the full level one of them past the lease.
    let slot = (run_secs - clean_secs) / (ncuts as f64 + 1.0);
    let past_lease = scn.rng.below(ncuts as u64) as usize;
    let wait = wait_before_close_ns() as f64 / 1e9;
    let mut plan = Vec::new();
    let mut at = 0.0;
    for k in 0..ncuts {
        let (shortest, longest) = if k % 2 == 0 {
            (0.5, (wait - 1.0).max(0.6))
        } else if full {
            (wait + 1.0, (slot * 0.6).min(20.0).max(wait + 2.0))
        } else {
            (wait + 1.0, wait + 3.0)
        };
        let mut length = shortest + (scn.rng.below(1000) as f64 / 1000.0) * (longest - shortest);
        if full && k == past_lease {
            length = 70.0;
        }
        at = f64::max(at, slot * (k as f64 + 0.6) + (scn.rng.below(1000) as f64 / 1000.0) * slot * 0.2);
        plan.push((at, length));
        // The next one once this one is over: a link made again takes some 10 s.
        let after = if length > wait { 12.0 } else { 5.0 };
        at += length + f64::max(slot * 0.5, after);
    }
    // Cuts, and changes of profile as cuts that last nothing: what may disturb the link.
    let mut cuts = Vec::new();
    let mut changes = vec![Cut { down: lossy_from, up: now_ns() }];
    let mut next_profile = 60.0;
    for (at, length) in plan {
        scn.run_for(secs(at).saturating_sub(start.elapsed()), &watched)?;
        if full && start.elapsed().as_secs_f64() >= next_profile {
            next_profile += 60.0;
            let p = netem_profile(&mut scn.rng, profiles.len());
            let t = now_ns();
            set_netem(&net, &p)?;
            changes.push(Cut { down: t, up: now_ns() });
            profiles.push(p);
        }
        let down = now_ns();
        net.lab.set_link(0, DEV[0], false)?;
        scn.run_for(secs(length), &watched)?;
        net.lab.set_link(0, DEV[0], true)?;
        cuts.push(Cut { down, up: now_ns() });
    }
    // Time to come back after the last cut, whatever the plan left: the end stops asking.
    let last = cuts.last().map_or(0, resume_bound_ns);
    scn.run_for(total.saturating_sub(start.elapsed()).max(Duration::from_nanos(last + SECOND)), &watched)?;
    scn.steady_until_now();
    // While a cut lasts and until everything is back, the bridges of the other side are away
    // (nobody outside listens): what the daemons hold then is not judged as growth.
    for c in &cuts {
        let ago = |ns: u64| Duration::from_nanos(now_ns().saturating_sub(ns));
        scn.unsettled(ago(c.down), ago((c.up + resume_bound_ns(c)).min(now_ns())));
    }
    // The end: the last of everything must arrive, every request be told.
    scn.send(ta, &format!("finish {}", pairs(&[(11, 2), (12, 2)]).line().trim_end()));
    scn.send(tb, &format!("finish {}", pairs(&[(1, 1), (2, 1), (3, 1)]).line().trim_end()));
    scn.send(la, &format!("finish {}", pairs(&[(1, 1)]).line().trim_end()));
    scn.send_all(&[ab, aa, gc], "finish");
    scn.expect_all(&[ta, tb, la, ab, aa, gc], "done", secs(60.0))?;
    judge_two_machines(scn, &[ta, tb, la], &[ab, aa], gc, (clean_from, lossy_from), &cuts, &changes);
    let mut finals = vec![("server_a", sa), ("server_b", sb), ("goals_a", gs)];
    scn.stop_all(secs(10.0));
    finals.retain(|(_, i)| scn.event(*i, "final").is_none());
    scn.check(
        "every server left its account",
        finals.is_empty(),
        finals.iter().map(|(n, _)| *n).collect::<Vec<_>>().join(", "),
    );
    let gf = scn.event(gs, "final").unwrap_or(Value::Null);
    scn.check(
        "the action server took every goal once, without error",
        u64_of(&gf, "repeated") + u64_of(&gf, "errors") == 0,
        gf.line().trim_end().to_string(),
    );
    scn.metric("netem", Value::List(profiles.into_iter().map(text).collect()));
    scn.metric("cuts_ms", Value::List(cuts.iter().map(|c| int((c.up - c.down) / 1_000_000)).collect()));
    scn.metric("cuts_at_ns", Value::List(cuts.iter().map(|c| Value::List(vec![int(c.down), int(c.up)])).collect()));
    scn.metric("wait_before_close_ms", int(wait_before_close_ns() / 1_000_000));
    scn.metric("router_links_remade", int(links_remade(scn)));
    drop(net);
    Ok(())
}

// What a channel's arrivals say: its name, silences, stale stretches and last arrival.
type Channel = (String, Vec<Value>, Vec<Value>, u64);

// The channels whose arrivals tell when communication came back.
fn channels(scn: &Scn, nodes: &[usize], askers: &[usize], goals: usize) -> Vec<Channel> {
    let of = |name: String, v: &Value| {
        (name, list_of(v, "silences").to_vec(), list_of(v, "stale").to_vec(), u64_of(v, "last_arrival_ns"))
    };
    let mut out = Vec::new();
    for &i in nodes {
        let Some(s) = scn.event(i, "summary") else { continue };
        for input in list_of(&s, "ins").iter().filter(|input| input.get("silences").is_some()) {
            out.push(of(format!("{} topic {}", scn.procs[i].name, u64_of(input, "tid")), input));
        }
    }
    for &i in askers.iter().chain([&goals]) {
        let s = scn.event(i, "summary").unwrap_or(Value::Null);
        out.push(of(format!("{} answers", scn.procs[i].name), &s));
    }
    out
}

fn judge_two_machines(
    scn: &mut Scn,
    nodes: &[usize],
    askers: &[usize],
    goals: usize,
    clean: (u64, u64),
    cuts: &[Cut],
    changes: &[Cut],
) {
    let r = reads(scn, nodes, nodes);
    judge_reads(scn, &r, true);
    // After each cut heals, everything comes back within its bound.
    let (mut resume, mut silent_after) = (Vec::new(), Vec::new());
    for (name, silences, stale, last) in channels(scn, nodes, askers, goals) {
        for (k, c) in cuts.iter().enumerate() {
            match resumed_after(c, &silences, &stale, last) {
                Some(t) => resume.push((name.clone(), k, t)),
                None => silent_after.push(name.clone()),
            }
        }
    }
    let late: Vec<String> = resume
        .iter()
        .filter(|(_, k, t)| *t > resume_bound_ns(&cuts[*k]))
        .map(|(what, k, t)| {
            format!("{what} after cut {k}: {} ms (bound {} ms)", t / 1_000_000, resume_bound_ns(&cuts[*k]) / 1_000_000)
        })
        .collect();
    scn.check(
        "after each cut heals, fresh communication resumes within twice the cut plus 5 s (10 s past the lease)",
        late.is_empty() && silent_after.is_empty() && !resume.is_empty(),
        if late.is_empty() && silent_after.is_empty() {
            let worst = resume.iter().map(|r| r.2).max().unwrap_or(0);
            format!(
                "{} channels x {} cuts, slowest {} ms",
                resume.len() / cuts.len().max(1),
                cuts.len(),
                worst / 1_000_000
            )
        } else {
            format!("{}; nothing after a cut: {}", late.join("; "), silent_after.join(", "))
        },
    );
    let per_cut: Vec<Value> = cuts
        .iter()
        .enumerate()
        .map(|(k, c)| {
            let (slowest, which) = resume.iter().filter(|r| r.1 == k).fold((0u64, String::new()), |a, r| {
                if r.2 >= a.0 {
                    (r.2, r.0.clone())
                } else {
                    a
                }
            });
            Value::obj(vec![
                ("cut_ms", int((c.up - c.down) / 1_000_000)),
                ("slowest_resume_ms", int(slowest / 1_000_000)),
                ("slowest", text(which)),
            ])
        })
        .collect();
    scn.metric("resume_after_cuts", Value::List(per_cut));
    // Over the clean link, from its start until netem; what was written or asked then, and
    // ended then.
    let in_clean = |from: u64, to: u64| from >= clean.0 && to < clean.1;
    // Around a cut or a change of netem: from 1 s before it, to 1 s after the slowest channel
    // came back.
    let mut windows: Vec<(u64, u64)> = cuts
        .iter()
        .enumerate()
        .map(|(k, c)| {
            let back = resume.iter().filter(|r| r.1 == k).map(|r| r.2).max().unwrap_or(resume_bound_ns(c));
            (c.down.saturating_sub(SECOND), c.up + back + SECOND)
        })
        .collect();
    // What a cut under the routers' wait_before_close disturbs, apart from the long ones and
    // the changes of netem: it must lose nothing.
    let long_or_change: Vec<(u64, u64)> = windows
        .iter()
        .zip(cuts)
        .filter(|(_, c)| c.up - c.down >= wait_before_close_ns())
        .map(|(w, _)| *w)
        .chain(changes.iter().map(|c| (c.down.saturating_sub(SECOND), c.up + SECOND)))
        .collect();
    let short: Vec<(u64, u64)> =
        windows.iter().zip(cuts).filter(|(_, c)| c.up - c.down < wait_before_close_ns()).map(|(w, _)| *w).collect();
    let overlaps = |set: &[(u64, u64)], from: u64, to: u64| set.iter().any(|(a, b)| from <= *b && to >= *a);
    windows.extend(changes.iter().map(|c| (c.down.saturating_sub(SECOND), c.up + SECOND)));
    let near = |from: u64, to: u64| windows.iter().any(|(a, b)| from <= *b && to >= *a);
    // Topics with history lose nothing over the clean link nor away from a cut or a change of
    // netem: the gateway waits for the link instead of letting Zenoh drop them (D-175). Near
    // one what is lost is counted, every message (below).
    let (mut clean_lost, mut around, mut elsewhere, mut latest_skipped) = (Vec::new(), 0u64, 0u64, 0u64);
    let (mut lost_away, mut lost_short) = (Vec::new(), Vec::new());
    let mut latency_p99 = Vec::new();
    for &i in nodes {
        let name = scn.procs[i].name.clone();
        let Some(s) = scn.event(i, "summary") else { continue };
        for input in list_of(&s, "ins") {
            let tid = u64_of(input, "tid");
            // The topics written with history: 1, 3 and 11.
            if matches!(tid, 1 | 3 | 11) {
                for g in list_of(input, "gap_spans") {
                    let Some([a, b, sa, sb]) = g.as_list() else { continue };
                    let (lost, sa, sb) = (as_u64(b) - as_u64(a) - 1, as_u64(sa), as_u64(sb));
                    if in_clean(sa, sb) {
                        clean_lost.push(format!("{name} topic {tid}: {lost} after number {}", as_u64(a)));
                    } else if near(sa, sb) {
                        around += lost;
                        if overlaps(&short, sa, sb) && !overlaps(&long_or_change, sa, sb) {
                            lost_short.push(format!("{name} topic {tid}: {lost} after number {}", as_u64(a)));
                        }
                    } else {
                        elsewhere += lost;
                        lost_away.push(format!("{name} topic {tid}: {lost} after number {}", as_u64(a)));
                    }
                }
            } else {
                latest_skipped += u64_of(input, "gaps");
            }
            if let Some(Value::List(l)) = input.get("latency") {
                if let Some(p) = l.first() {
                    latency_p99.push(format!("{tid}:{:.0}", f64_of(p, "p99_us") / 1e3));
                }
            }
        }
    }
    scn.check("over a clean link topics with history lose nothing", clean_lost.is_empty(), clean_lost.join("; "));
    scn.check(
        "under netem away from cuts and changes topics with history lose nothing",
        lost_away.is_empty(),
        lost_away.iter().take(6).cloned().collect::<Vec<_>>().join("; "),
    );
    scn.check(
        "cuts shorter than the routers' wait_before_close lose nothing of topics with history",
        lost_short.is_empty(),
        lost_short.iter().take(6).cloned().collect::<Vec<_>>().join("; "),
    );
    // Every one lost is counted where it is read, and said by its drain (D-175, D-171).
    judge_history_losses(scn, &r, &[1, 3, 11]);
    let counted: u64 = r.drained.iter().filter(|(tid, _, _)| matches!(tid, 1 | 3 | 11)).map(|d| d.2).sum();
    scn.metric("history_lost_around_cuts_and_changes", int(around));
    scn.metric("history_lost_elsewhere_under_netem", int(elsewhere));
    scn.metric("history_lost_counted", int(counted));
    scn.metric("latest_only_skipped", int(latest_skipped));
    scn.metric("p99_latency_ms_by_topic", text(latency_p99.join(" ")));
    // Services: every request answered once and right, or given up or told lost (D-171), and
    // over the clean link every one answered.
    let mut problems = Vec::new();
    for &i in askers {
        let name = scn.procs[i].name.clone();
        let s = scn.event(i, "summary").unwrap_or(Value::Null);
        let (sent, answered, timed_out) = (u64_of(&s, "sent"), u64_of(&s, "answered"), u64_of(&s, "timed_out"));
        if sent == 0 || answered + timed_out != sent || u64_of(&s, "lost") > 0 {
            problems.push(format!(
                "{name}: {sent} sent, {answered} answered, {timed_out} given up, {} untold",
                u64_of(&s, "lost")
            ));
        }
        for k in ["wrong", "unexpected", "errors"] {
            if u64_of(&s, k) > 0 {
                problems.push(format!("{name}: {} {k} {}", u64_of(&s, k), str_of(&s, "first_error")));
            }
        }
        let timeouts = spans(list_of(&s, "timeouts"));
        let clean_given_up = timeouts.iter().filter(|(from, to)| in_clean(*from, *to)).count();
        let told_clean = list_of(&s, "told_at").iter().map(as_u64).filter(|t| in_clean(*t, *t)).count();
        if clean_given_up + told_clean > 0 {
            problems.push(format!("{name}: over the clean link {clean_given_up} given up, {told_clean} told lost"));
        }
        let away = timeouts.iter().filter(|(from, to)| !in_clean(*from, *to) && !near(*from, *to)).count();
        scn.metric(&format!("{name}_answered"), int(answered));
        scn.metric(&format!("{name}_given_up"), text(format!("{timed_out} ({away} away from a cut or change)")));
        scn.metric(&format!("{name}_late"), int(u64_of(&s, "late")));
        scn.metric(&format!("{name}_told_lost"), int(u64_of(&s, "lost_told")));
        scn.metric(&format!("{name}_p99_ms"), Value::Num(f64_of(&s, "p99_us") / 1e3));
    }
    scn.check(
        "every request answered once and right, or given up or told lost; over a clean link, answered",
        problems.is_empty(),
        problems.join("; "),
    );
    // Actions: every goal decided once and ended once, right, or given up; over the clean link, ended.
    let g = scn.event(goals, "summary").unwrap_or(Value::Null);
    let timeouts = spans(list_of(&g, "timeouts"));
    let clean_given_up = timeouts.iter().filter(|(from, to)| in_clean(*from, *to)).count();
    let ok = u64_of(&g, "goals") > 0
        && u64_of(&g, "wrong") + u64_of(&g, "twice") + u64_of(&g, "unexpected") + u64_of(&g, "errors") == 0
        && u64_of(&g, "open") == 0
        && u64_of(&g, "succeeded") + u64_of(&g, "rejected") + u64_of(&g, "timed_out") >= u64_of(&g, "goals")
        && clean_given_up == 0;
    scn.check(
        "every goal decided and ended once, right, or given up; over a clean link, ended",
        ok,
        format!(
            "{} goals, {} succeeded, {} refused, {} given up ({clean_given_up} over the clean link), {} late, {} wrong, {} twice, {} open {} {}",
            u64_of(&g, "goals"),
            u64_of(&g, "succeeded"),
            u64_of(&g, "rejected"),
            u64_of(&g, "timed_out"),
            u64_of(&g, "late"),
            u64_of(&g, "wrong"),
            u64_of(&g, "twice"),
            u64_of(&g, "open"),
            str_of(&g, "first_error"),
            str_of(&g, "first_wrong")
        ),
    );
    scn.metric("goal_news", int(u64_of(&g, "news")));
    scn.metric("goal_answers_told_lost", int(u64_of(&g, "told_lost")));
}

// ---------- the bridge to ROS 2 ----------

/// The ROS 2 nodes of `ros2_bridge_load`, written next to its logs.
const NODES_PY: &str = include_str!("../ros2/nodes.py");

/// The clients of one phase of `ros2_bridge_load`: a CROM client of the ROS 2 server, a
/// ROS 2 client of the CROM server, and the reference, a ROS 2 client on CROM's machine of the
/// ROS 2 server across the same link.
struct Askers {
    crom: usize,
    ros: usize,
    reference: usize,
}

// The ROS 2 nodes' program line for `role` with `args`.
fn py(script: &std::path::Path, role: &str, args: Value) -> Vec<String> {
    vec![
        "python3".to_string(),
        "-u".to_string(),
        script.to_string_lossy().into_owned(),
        role.to_string(),
        args.line().trim_end().to_string(),
    ]
}

fn start_askers(scn: &mut Scn, b: usize, script: &std::path::Path, phase: &str) -> Result<Askers, String> {
    let ros_env: Vec<(&str, String)> = vec![("ROS_DOMAIN_ID", scn.domain_id.to_string())];
    let crom = scn.spawn_on(
        0,
        &format!("crom_asker_{phase}"),
        "asker",
        Value::obj(vec![
            ("service", text("/ros/add")),
            ("id", int(1)),
            ("network", Value::Bool(true)),
            ("rate", Value::Num(100.0)),
            ("window", int(32)),
            ("timeout_ms", int(3000)),
            ("ready_secs", int(40)),
        ]),
    )?;
    let client = |service: &str, id: u64| {
        Value::obj(vec![
            ("service", text(service)),
            ("id", int(id)),
            ("rate", Value::Num(100.0)),
            ("timeout_ms", int(3000)),
        ])
    };
    let ros =
        scn.program_on(b, &format!("ros_client_{phase}"), &py(script, "client", client("/crom/add", 7)), &ros_env)?;
    let reference =
        scn.program_on(0, &format!("ros_reference_{phase}"), &py(script, "client", client("/ros/add", 8)), &ros_env)?;
    scn.expect_all(&[crom, ros, reference], "ready", secs(45.0))?;
    scn.send(crom, "go");
    scn.send_all(&[ros, reference], "go");
    Ok(Askers { crom, ros, reference })
}

// Ends the clients of a phase; per client: (name, sent, unanswered, wrong or repeated).
fn finish_askers(scn: &mut Scn, a: &Askers) -> Result<Vec<(String, u64, u64, u64)>, String> {
    scn.send_all(&[a.crom, a.ros, a.reference], "finish");
    scn.expect_all(&[a.crom, a.ros, a.reference], "done", secs(30.0))?;
    let mut out = Vec::new();
    let c = scn.event(a.crom, "summary").unwrap_or(Value::Null);
    let bad = u64_of(&c, "wrong") + u64_of(&c, "unexpected") + u64_of(&c, "errors");
    out.push((scn.procs[a.crom].name.clone(), u64_of(&c, "sent"), u64_of(&c, "sent") - u64_of(&c, "answered"), bad));
    for i in [a.ros, a.reference] {
        let line = scn.expect(i, "summary ", secs(5.0)).unwrap_or_default();
        let r = crate::jsonl::parse(line.trim_start_matches("summary ")).unwrap_or(Value::Null);
        out.push((
            scn.procs[i].name.clone(),
            u64_of(&r, "sent"),
            u64_of(&r, "sent") - u64_of(&r, "answered"),
            u64_of(&r, "wrong"),
        ));
    }
    for (name, sent, unanswered, _) in &out {
        scn.metric(&format!("{name}_unanswered"), text(format!("{unanswered} of {sent}")));
    }
    Ok(out)
}

// The clients of a phase leave, and the daemon lets go of what it held for them (their reply
// topics, their lifelines, their links).
fn askers_leave(scn: &mut Scn, a: &Askers) {
    for i in [a.crom, a.ros, a.reference] {
        scn.stop(i, secs(10.0));
    }
}

/// CROM on one machine, ROS 2 nodes (rclpy, `rmw_zenoh`) on the other: topics relayed both
/// ways by ROS 2 under load, services both ways, first over a clean link, then under netem
/// beside a ROS 2 client asking across the same link, the reference.
pub fn ros2_bridge_load(scn: &mut Scn) -> Result<(), String> {
    let net = two_machines_up(scn, false)?;
    let b = net.b;
    scn.start_cromd_on(0)?;
    let full = scn.full();
    // The big messages at 5 Hz: what the lossy link carries (netem_profile).
    let (rate, big_rate, clean_secs, netem_secs) =
        if full { (500.0, 5.0, 60.0, 300.0) } else { (200.0, 5.0, 5.0, 8.0) };
    let script = scn.dir.join("nodes.py");
    std::fs::write(&script, NODES_PY).map_err(|e| format!("{}: {e}", script.display()))?;
    let ros_env: Vec<(&str, String)> = vec![("ROS_DOMAIN_ID", scn.domain_id.to_string())];
    // ROS 2 on b: two relays (small and big messages) and a server.
    let relay = |from: &str, to: &str, depth: u64| {
        Value::obj(vec![("from", text(from)), ("to", text(to)), ("depth", int(depth))])
    };
    let r1 = scn.program_on(b, "ros_relay", &py(&script, "relay", relay("/ros/in", "/ros/out", 1000)), &ros_env)?;
    let r2 =
        scn.program_on(b, "ros_relay_big", &py(&script, "relay", relay("/ros/big_in", "/ros/big_out", 100)), &ros_env)?;
    let rs = scn.program_on(
        b,
        "ros_server",
        &py(&script, "server", Value::obj(vec![("service", text("/ros/add"))])),
        &ros_env,
    )?;
    scn.expect_all(&[r1, r2, rs], "ready", secs(30.0))?;
    // CROM on a: writers to ROS 2, a reader of what comes back, a server.
    let writer = |id: u64, rate: f64, out: Value| {
        Value::obj(vec![
            ("id", int(id)),
            ("rate", Value::Num(rate)),
            ("outs", Value::List(vec![out])),
            ("finish_secs", Value::Num(2.0)),
        ])
    };
    let net_port = |topic: &str, tid: u64, more: Vec<(&str, Value)>| {
        let mut m = vec![("network", Value::Bool(true))];
        m.extend(more);
        port(topic, tid, m)
    };
    let w =
        scn.spawn_on(0, "crom_writer", "pubsub", writer(1, rate, net_port("/ros/in", 1, vec![("history", int(256))])))?;
    let big = net_port("/ros/big_in", 2, vec![("history", int(64)), ("min", int(32 << 10)), ("max", int(64 << 10))]);
    let wb = scn.spawn_on(0, "crom_writer_big", "pubsub", writer(2, big_rate, big))?;
    let back = |tid: u64, topic: &str| {
        net_port(topic, tid, vec![("history", int(1024)), ("mode", text("drain")), ("timeline", Value::Bool(true))])
    };
    let rd = scn.spawn_on(
        0,
        "crom_reader",
        "pubsub",
        Value::obj(vec![
            ("id", int(0)),
            ("latency", Value::Bool(true)),
            ("ins", Value::List(vec![back(1, "/ros/out"), back(2, "/ros/big_out")])),
            ("finish_secs", Value::Num(30.0)),
        ]),
    )?;
    let server = Value::obj(vec![("services", Value::List(vec![text("/crom/add")])), ("network", Value::Bool(true))]);
    let cs = scn.spawn_on(0, "crom_server", "server", server)?;
    scn.expect(cs, "ready", secs(10.0))?;
    let set_up = Instant::now();
    scn.send_all(&[w, wb], "go");
    scn.expect(rd, "ready", secs(45.0))?;
    scn.metric("discovery_ms", int(set_up.elapsed().as_millis() as u64));
    // The ROS 2 graph sees the CROM components, as the ROS 2 tools show it.
    let graph = net.lab.sh(
        b,
        &format!(
            "ROS_DOMAIN_ID={} RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_LOG_DIR={} timeout -s KILL 30 ros2 node list --no-daemon",
            scn.domain_id,
            scn.dir.join("ros_log").display()
        ),
    );
    let seen: Vec<&str> = ["crom_writer", "crom_writer_big", "crom_reader", "crom_server"]
        .into_iter()
        .filter(|n| graph.as_ref().is_ok_and(|g| g.lines().any(|l| l.trim_end().ends_with(&format!("/{n}")))))
        .collect();
    scn.check(
        "ros2 node list shows the CROM components",
        seen.len() == 4,
        match &graph {
            Ok(g) => format!("{} of 4 seen among {} nodes", seen.len(), g.lines().count()),
            Err(e) => e.clone(),
        },
    );
    let mut watched = vec![w, wb, rd, cs, r1, r2, rs];
    watched.extend(&net.routers);
    // A clean link: every request answered, both ways.
    let askers = start_askers(scn, b, &script, "clean")?;
    scn.steady_from_now();
    scn.run_for(secs(clean_secs), &watched)?;
    let clean = finish_askers(scn, &askers)?;
    // From the clean clients leaving to the netem ones being ready the daemon holds what a
    // set of clients needs for none, then for one: judged only while one set is there.
    let changing = Instant::now();
    askers_leave(scn, &askers);
    let bad: Vec<String> = clean
        .iter()
        .filter(|(_, sent, unanswered, wrong)| *sent == 0 || unanswered + wrong > 0)
        .map(|(name, sent, unanswered, wrong)| format!("{name}: {unanswered} of {sent} unanswered, {wrong} wrong"))
        .collect();
    scn.check(
        "over a clean link every request is answered once and right, both ways",
        bad.is_empty(),
        if bad.is_empty() { format!("{} requests", clean.iter().map(|c| c.1).sum::<u64>()) } else { bad.join("; ") },
    );
    // Under netem: no worse than two ROS 2 nodes over the same link.
    let mut profiles = vec![netem_profile(&mut scn.rng, 0)];
    set_netem(&net, &profiles[0])?;
    let askers = start_askers(scn, b, &script, "netem")?;
    scn.unsettled(changing.elapsed(), Duration::ZERO);
    let start = Instant::now();
    while start.elapsed() < secs(netem_secs) {
        let slice = if full { secs(60.0) } else { secs(netem_secs) };
        scn.run_for(slice.min(secs(netem_secs).saturating_sub(start.elapsed())), &watched)?;
        if full && start.elapsed() < secs(netem_secs) {
            let p = netem_profile(&mut scn.rng, profiles.len());
            set_netem(&net, &p)?;
            profiles.push(p);
        }
    }
    let lossy = finish_askers(scn, &askers)?;
    scn.steady_until_now();
    askers_leave(scn, &askers);
    let share = |c: &(String, u64, u64, u64)| c.2 as f64 / c.1.max(1) as f64;
    let reference = share(&lossy[2]);
    let worse: Vec<String> = lossy[..2]
        .iter()
        .filter(|c| c.1 == 0 || c.3 > 0 || share(c) > reference + chance(reference, c.1, lossy[2].1))
        .map(|c| format!("{}: {} of {} unanswered, {} wrong", c.0, c.2, c.1, c.3))
        .collect();
    scn.check(
        "under netem a request crossing the bridge is lost no more often than between two ROS 2 nodes",
        worse.is_empty(),
        format!(
            "{}; ROS 2 to ROS 2 {:.1} % unanswered",
            if worse.is_empty() {
                lossy[..2].iter().map(|c| format!("{} {:.1} %", c.0, 100.0 * share(c))).collect::<Vec<_>>().join(", ")
            } else {
                worse.join("; ")
            },
            100.0 * reference
        ),
    );
    scn.send_all(&[w, wb], "finish");
    scn.expect_all(&[w, wb], "done", secs(20.0))?;
    scn.send(rd, &format!("finish {}", pairs(&[(1, 1), (2, 2)]).line().trim_end()));
    scn.expect(rd, "done", secs(60.0))?;
    // What crossed: written by CROM, relayed by ROS 2, read back by CROM, whole and in order.
    let r = reads(scn, &[rd], &[w, wb]);
    judge_reads(scn, &r, true);
    // What the relays published and never came is counted lost on the way back (D-175): each
    // is a message that did not come back. Lost on the way out, in ROS 2, CROM cannot see (a
    // relay numbers what it got).
    let over: Vec<String> = r
        .drained
        .iter()
        .filter(|(_, skipped, counted)| counted > skipped)
        .map(|(tid, skipped, counted)| format!("topic {tid}: {counted} counted, {skipped} not back"))
        .collect();
    scn.check("what is counted lost coming from ROS 2 did not come back", over.is_empty(), over.join("; "));
    scn.metric(
        "crom_ros_crom_lost",
        text(
            r.drained
                .iter()
                .map(|(tid, skipped, counted)| format!("topic {tid}: {skipped} not back, {counted} counted"))
                .collect::<Vec<_>>()
                .join("; "),
        ),
    );
    let s = scn.event(rd, "summary").unwrap_or(Value::Null);
    let written: HashMap<u64, u64> =
        crate::check::finals(scn, &[w, wb]).into_iter().map(|((_, t), n)| (t, n)).collect();
    let mut back_counts = Vec::new();
    for input in list_of(&s, "ins") {
        let tid = u64_of(input, "tid");
        let n = written.get(&tid).copied().unwrap_or(0);
        back_counts.push(format!("topic {tid}: {} of {n} back", u64_of(input, "got")));
        if let Some(Value::List(l)) = input.get("latency") {
            if let Some(p) = l.first() {
                scn.metric(&format!("round_trip_p50_ms_topic{tid}"), Value::Num(f64_of(p, "p50_us") / 1e3));
                scn.metric(&format!("round_trip_p99_ms_topic{tid}"), Value::Num(f64_of(p, "p99_us") / 1e3));
            }
        }
    }
    scn.metric("crom_ros_crom", text(back_counts.join("; ")));
    scn.metric("netem", Value::List(profiles.into_iter().map(text).collect()));
    scn.untested.push(dds_bridge_untested());
    drop(net);
    Ok(())
}

// How much more often one of two clients may lose requests by chance alone: three standard
// deviations of the difference of two shares of `n` and `m` requests around `p`, and half a
// percent.
fn chance(p: f64, n: u64, m: u64) -> f64 {
    let p = p.clamp(0.01, 0.99);
    3.0 * (p * (1.0 - p) * (1.0 / n.max(1) as f64 + 1.0 / m.max(1) as f64)).sqrt() + 0.005
}

// What is said of `crom_dds_bridge`, which this bench does not start.
fn dds_bridge_untested() -> String {
    "crom_dds_bridge: not started by the bench (a colcon-built C++ program with rclcpp on a DDS middleware; \
     the bench is one cargo crate)"
        .to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_netem_profile_has_jitter_for_its_distribution() {
        let mut rng = crate::wire::Rng::new(7);
        for k in 0..2000 {
            let p = netem_profile(&mut rng, k);
            let words: Vec<&str> = p.split_whitespace().collect();
            assert_eq!(words[0], "delay", "{p}");
            assert!(words[2].trim_end_matches("ms").parse::<u64>().unwrap() >= 1, "{p}");
        }
    }

    #[test]
    fn chance_shrinks_with_more_requests() {
        let few = chance(0.1, 600, 800);
        assert!((0.05..0.06).contains(&few), "{few}");
        assert!(chance(0.1, 60_000, 80_000) < 0.01);
        // No loss in the reference still leaves room for one or two by chance.
        assert!(chance(0.0, 1000, 1000) > 0.01);
    }

    #[test]
    fn fibonacci_starts_at_zero_and_one() {
        assert_eq!(fibonacci(0), Vec::<i32>::new());
        assert_eq!(fibonacci(1), vec![0]);
        assert_eq!(fibonacci(7), vec![0, 1, 1, 2, 3, 5, 8]);
    }

    #[test]
    fn a_cut_within_the_lease_waits_for_tcp_and_past_it_for_the_routers() {
        let cut = |secs: u64| Cut { down: SECOND, up: SECOND + secs * SECOND };
        assert_eq!(resume_bound_ns(&cut(2)), 9 * SECOND);
        assert_eq!(resume_bound_ns(&cut(59)), 123 * SECOND);
        assert_eq!(resume_bound_ns(&cut(70)), 10 * SECOND);
    }

    #[test]
    fn resuming_is_read_from_the_silence_across_the_heal() {
        let c = Cut { down: 1_000, up: 2_000 };
        let silences = vec![Value::List(vec![int(900), int(2_500)])];
        assert_eq!(resumed_after(&c, &silences, &[], 3_000), Some(500));
        assert_eq!(resumed_after(&c, &[], &[], 3_000), Some(0));
        assert_eq!(resumed_after(&c, &silences, &[], 1_500), None);
        // A backlog drained from the first arrival on: fresh only after it.
        let stale = vec![Value::List(vec![int(2_500), int(2_900)])];
        assert_eq!(resumed_after(&c, &silences, &stale, 3_000), Some(900));
        // A stale stretch long before is not this cut's.
        let old = vec![Value::List(vec![int(100), int(200)])];
        assert_eq!(resumed_after(&c, &silences, &old, 3_000), Some(500));
    }
}
