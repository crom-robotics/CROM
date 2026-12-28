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

//! The workers of the dynamics scenarios: writers that move between topics, readers that
//! switch (by themselves or asked from outside), components with a life cycle and
//! parameters, the processes that drive them, and those born and dying in a loop.
//!
//! Messages carry, in the upper bits of their flags, the visit of their writer (how many
//! times it moved) or the level a component saw; their number counts within the visit.

use crate::jsonl::{as_u64, bool_of, f64_of, int, list_of, str_of, text, u64_of, Value};
use crate::wire::{self, Head, Histogram};
use crate::worker::{component, now_ns, say, until_exit, Worker};
use crom::testing::msg::{AddTwoInts, AddTwoIntsRequest};
use crom::{BytesIn, BytesOut, Options, ParamValue, State, Transition};
use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The roles this module serves.
pub const ROLES: &[&str] =
    &["mover", "switcher", "comp", "conductor", "setter", "moder", "watch", "asker", "churner", "ephemeral"];

/// Runs role `role`.
pub fn run(role: &str, w: &mut Worker) -> Result<(), String> {
    match role {
        "mover" => mover(w),
        "switcher" => switcher(w),
        "comp" => comp(w),
        "conductor" => conductor(w),
        "setter" => setter(w),
        "moder" => moder(w),
        "watch" => watch(w),
        "asker" => asker(w),
        "churner" => churner(w),
        "ephemeral" => ephemeral(w),
        other => Err(format!("unknown role {other}")),
    }
}

/// The bits of the flags below the visit or level.
pub const LOW_BITS: u32 = 8;

fn strings(v: &Value, name: &str) -> Vec<String> {
    list_of(v, name).iter().filter_map(Value::as_str).map(str::to_string).collect()
}

fn ms_range(v: &Value, name: &str, lo: u64, hi: u64) -> (u64, u64) {
    match list_of(v, name) {
        [a, b] => (as_u64(a), as_u64(b).max(as_u64(a))),
        _ => (lo, hi),
    }
}

pub(crate) fn first_of(slot: &mut String, e: impl std::fmt::Display) {
    if slot.is_empty() {
        *slot = e.to_string();
    }
}

fn list_u64(v: &[u64]) -> Value {
    Value::List(v.iter().map(|n| int(*n)).collect())
}

// ---------- remaps ----------

/// A writer that moves its output from topic to topic while it writes.
fn mover(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let id = u64_of(&a, "id") as u32;
    let topics = strings(&a, "topics");
    if topics.len() < 2 {
        return Err("a mover needs two topics or more".into());
    }
    let mut tid = u64_of(&a, "start") as usize % topics.len();
    let rate = f64_of(&a, "rate").max(1.0);
    let (lo, hi) = ms_range(&a, "move_ms", 50, 300);
    let (min, max) = (u64_of(&a, "min").max(wire::MIN_TOTAL as u64), u64_of(&a, "max").max(wire::MIN_TOTAL as u64));
    let fixed = bool_of(&a, "fixed");
    let mut o = Options::with_capacity(u64_of(&a, "capacity") as usize).local();
    o.history = u64_of(&a, "history") as u32;
    o.fixed = fixed;
    let mut c = component(str_of(&a, "name"))?;
    let mut t0 = now_ns();
    let mut port = c.connect_out_bytes(&topics[tid], wire::TYPE, o).map_err(|e| e.to_string())?;
    // When the slot of the visit was there for sure: after the call that made it.
    let mut up = now_ns();
    let (mut visit, mut seq, mut t_pub) = (0u32, 0u64, up);
    let (mut written, mut errors, mut moves, mut move_errors) = (0u64, 0u64, 0u64, 0u64);
    let mut first_error = String::new();
    let mut buffer = Vec::new();
    let (mut writing, mut moving) = (bool_of(&a, "go"), bool_of(&a, "go"));
    let period = Duration::from_secs_f64(1.0 / rate);
    let mut next = Instant::now();
    let mut next_move = Instant::now() + Duration::from_millis(w.rng.range(lo, hi));
    let mut max_set_ns = 0u64;
    say("ready");
    let visit_ev = |w: &mut Worker, tid: usize, visit: u32, (t0, up): (u64, u64), t1: u64, seq: u64| {
        w.log.event(
            "visit",
            vec![
                ("tid", int(tid as u64)),
                ("visit", int(u64::from(visit))),
                ("t0", int(t0)),
                ("up", int(up)),
                ("t1", int(t1)),
                ("last", int(seq)),
            ],
        );
    };
    let summary =
        |id: u32, written, errors, moves, move_errors, first_error: &str, tid, visit: u32, seq, max_set_ns| {
            vec![
                ("id", int(u64::from(id))),
                ("written", int(written)),
                ("errors", int(errors)),
                ("moves", int(moves)),
                ("move_errors", int(move_errors)),
                ("first_error", text(first_error)),
                ("tid", int(tid as u64)),
                ("visit", int(u64::from(visit))),
                ("seq", int(seq)),
                ("max_set_us", int(max_set_ns / 1000)),
            ]
        };
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        while let Some(cmd) = w.control.poll() {
            match cmd.as_str() {
                "go" => {
                    writing = true;
                    moving = true;
                    next = Instant::now();
                }
                "calm" => {
                    moving = false;
                    say(&format!("calm {tid}"));
                }
                "finish" => {
                    writing = false;
                    moving = false;
                    let total = w.rng.range(min, max) as usize;
                    let head = Head {
                        writer: id,
                        topic: tid as u32,
                        flags: (visit << LOW_BITS) | wire::FINAL,
                        seq: seq + 1,
                        stamp: now_ns(),
                    };
                    buffer.resize(total.max(wire::MIN_TOTAL), 0);
                    wire::encode(&mut buffer, total, &head);
                    match port.set(&buffer) {
                        Ok(_) => {
                            seq += 1;
                            written += 1;
                            t_pub = now_ns();
                        }
                        Err(e) => {
                            errors += 1;
                            first_of(&mut first_error, e);
                        }
                    }
                    visit_ev(w, tid, visit, (t0, up), t_pub, seq);
                    let s = summary(id, written, errors, moves, move_errors, &first_error, tid, visit, seq, max_set_ns);
                    w.log.event("summary", s);
                    say("done");
                }
                "exit" => {
                    let s = summary(id, written, errors, moves, move_errors, &first_error, tid, visit, seq, max_set_ns);
                    w.log.event("final", s);
                    return Ok(());
                }
                _ => {}
            }
        }
        let now = Instant::now();
        if moving && now >= next_move {
            next_move = now + Duration::from_millis(w.rng.range(lo, hi));
            let to = (tid + 1 + w.rng.below(topics.len() as u64 - 1) as usize) % topics.len();
            let before = now_ns();
            match port.remap(&topics[to]) {
                Ok(()) => {
                    visit_ev(w, tid, visit, (t0, up), t_pub, seq);
                    moves += 1;
                    visit += 1;
                    tid = to;
                    seq = 0;
                    t0 = before;
                    up = now_ns();
                    t_pub = up;
                }
                Err(e) => {
                    move_errors += 1;
                    first_of(&mut first_error, e);
                }
            }
        }
        if writing && now >= next {
            next += period;
            if now > next + Duration::from_millis(100) {
                next = now;
            }
            let total = w.rng.range(min, max) as usize;
            let head = Head { writer: id, topic: tid as u32, flags: visit << LOW_BITS, seq: seq + 1, stamp: now_ns() };
            let t = Instant::now();
            let r = if fixed && w.rng.below(2) == 0 {
                port.set_with(|buf| {
                    if buf.len() >= total.max(wire::MIN_TOTAL) {
                        Ok(wire::encode(buf, total, &head))
                    } else {
                        Ok(total.max(wire::MIN_TOTAL))
                    }
                })
            } else {
                buffer.resize(total.max(wire::MIN_TOTAL), 0);
                wire::encode(&mut buffer, total, &head);
                port.set(&buffer)
            };
            max_set_ns = max_set_ns.max(t.elapsed().as_nanos() as u64);
            match r {
                Ok(_) => {
                    seq += 1;
                    written += 1;
                    t_pub = now_ns();
                }
                Err(e) => {
                    errors += 1;
                    first_of(&mut first_error, e);
                }
            }
        }
        let wake = if writing { next } else { Instant::now() + Duration::from_millis(2) };
        let left = wake.saturating_duration_since(Instant::now()).min(Duration::from_millis(2));
        if left > Duration::from_micros(200) {
            std::thread::sleep(left - Duration::from_micros(100));
        }
    }
}

// What a reader saw of one writer in one visit, within one attachment.
#[derive(Clone, Copy)]
struct Seen {
    first: u64,
    last: u64,
    count: u64,
}

// One stay of a reader on one topic.
struct Attachment {
    tid: usize,
    t0: u64,
    last_drain: u64,
    maxgap: u64,
    gaps: u64,
    // Per writer, its last (visit, number).
    last: HashMap<u32, (u32, u64)>,
    seen: BTreeMap<(u32, u32), Seen>,
}

impl Attachment {
    fn new(tid: usize, t0: u64) -> Self {
        Attachment { tid, t0, last_drain: t0, maxgap: 0, gaps: 0, last: HashMap::new(), seen: BTreeMap::new() }
    }

    fn event(&self, t1: u64) -> Vec<(&'static str, Value)> {
        let seen = self
            .seen
            .iter()
            .map(|((w, v), s)| list_u64(&[u64::from(*w), u64::from(*v), s.first, s.last, s.count]))
            .collect();
        vec![
            ("tid", int(self.tid as u64)),
            ("t0", int(self.t0)),
            ("t1", int(t1)),
            ("maxgap_us", int(self.maxgap / 1000)),
            ("gaps", int(self.gaps)),
            ("seen", Value::List(seen)),
        ]
    }
}

#[derive(Default)]
struct SwitchStats {
    got: u64,
    bad: u64,
    first_bad: String,
    wrong: u64,
    first_wrong: String,
    dup: u64,
    back: u64,
    gaps: u64,
    errors: u64,
    first_error: String,
    finals: BTreeMap<(usize, u32), u64>,
}

// One message read on the topic `tid` within attachment `at`.
fn judge(st: &mut SwitchStats, at: &mut Attachment, bytes: &[u8]) {
    st.got += 1;
    let h = match wire::verify(bytes) {
        Ok(h) => h,
        Err(b) => {
            st.bad += 1;
            first_of(&mut st.first_bad, format!("{} ({} bytes)", b.name(), bytes.len()));
            return;
        }
    };
    if h.topic as usize != at.tid {
        st.wrong += 1;
        first_of(&mut st.first_wrong, format!("topic {} read on {}", h.topic, at.tid));
        return;
    }
    let visit = h.flags >> LOW_BITS;
    if h.flags & wire::FINAL != 0 {
        st.finals.insert((at.tid, h.writer), h.seq);
    }
    match at.last.get(&h.writer).copied() {
        Some((v, s)) if (visit, h.seq) == (v, s) => st.dup += 1,
        Some((v, s)) if (visit, h.seq) < (v, s) => st.back += 1,
        prev => {
            if let Some((v, s)) = prev {
                if v == visit && h.seq > s + 1 {
                    at.gaps += h.seq - s - 1;
                    st.gaps += h.seq - s - 1;
                }
            }
            at.last.insert(h.writer, (visit, h.seq));
            let e = at.seen.entry((h.writer, visit)).or_insert(Seen { first: h.seq, last: h.seq, count: 0 });
            e.last = h.seq;
            e.count += 1;
        }
    }
}

/// A reader that switches its input from topic to topic: by itself (`self`) or when asked
/// from outside (`led`).
fn switcher(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let topics = strings(&a, "topics");
    let led = str_of(&a, "mode") == "led";
    let (lo, hi) = ms_range(&a, "switch_ms", 50, 300);
    let when_ready_every = u64_of(&a, "when_ready_every");
    let mut tid = u64_of(&a, "start") as usize % topics.len().max(1);
    let mut c = component(str_of(&a, "name"))?;
    let o = Options::default().local();
    let mut port = c.connect_in_bytes(&topics[tid], wire::TYPE, o).map_err(|e| e.to_string())?;
    let mut at = Attachment::new(tid, now_ns());
    let mut st = SwitchStats::default();
    let (mut switches, mut led_switches, mut not_ready, mut switch_errors) = (0u64, 0u64, 0u64, 0u64);
    let mut led_tids: Vec<u64> = Vec::new();
    let mut switching = bool_of(&a, "go");
    let mut next_switch = Instant::now() + Duration::from_millis(w.rng.range(lo, hi));
    let mut want: Option<(Vec<(usize, u32)>, Instant)> = None;
    let mut heads: Vec<Vec<u8>> = Vec::new();
    let tid_of = |topic: &str| topics.iter().position(|t| t == topic);
    let end = |w: &mut Worker, at: &Attachment, t1: u64| w.log.event("attach", at.event(t1));
    let summary = |st: &SwitchStats,
                   switches,
                   led_switches,
                   not_ready,
                   switch_errors,
                   led_tids: &[u64],
                   tid,
                   miss: &[(usize, u32)]| {
        vec![
            ("got", int(st.got)),
            ("bad", int(st.bad)),
            ("first_bad", text(st.first_bad.clone())),
            ("wrong_topic", int(st.wrong)),
            ("first_wrong", text(st.first_wrong.clone())),
            ("dup", int(st.dup)),
            ("back", int(st.back)),
            ("gaps", int(st.gaps)),
            ("errors", int(st.errors)),
            ("first_error", text(st.first_error.clone())),
            ("switches", int(switches)),
            ("led_switches", int(led_switches)),
            ("not_ready", int(not_ready)),
            ("switch_errors", int(switch_errors)),
            ("led_tids", list_u64(led_tids)),
            ("tid", int(tid as u64)),
            ("missing_finals", Value::List(miss.iter().map(|(t, w)| list_u64(&[*t as u64, u64::from(*w)])).collect())),
        ]
    };
    say("ready");
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        while let Some(cmd) = w.control.poll() {
            let (word, rest) = cmd.split_once(' ').unwrap_or((cmd.as_str(), ""));
            match word {
                "go" => switching = true,
                "calm" => {
                    switching = false;
                    say(&format!("calm {tid}"));
                }
                "finish" => {
                    let pairs: Vec<(usize, u32)> = crate::jsonl::parse(rest)
                        .ok()
                        .and_then(|v| v.as_list().map(<[Value]>::to_vec))
                        .unwrap_or_default()
                        .iter()
                        .filter_map(|p| match p.as_list() {
                            Some([t, w]) => Some((as_u64(t) as usize, as_u64(w) as u32)),
                            _ => None,
                        })
                        .collect();
                    want = Some((pairs, Instant::now() + Duration::from_secs(5)));
                }
                "exit" => {
                    end(w, &at, at.last_drain);
                    let s = summary(&st, switches, led_switches, not_ready, switch_errors, &led_tids, tid, &[]);
                    w.log.event("final", s);
                    return Ok(());
                }
                _ => {}
            }
        }
        // One look: what it read is judged once it knows on which topic it was read.
        let start = now_ns();
        heads.clear();
        let r = port.drain(|b, _| heads.push(b.to_vec()));
        let after = tid_of(port.topic());
        if after != Some(tid) {
            // Moved from outside by this very look: what it read is of the new topic.
            let Some(new) = after else { return Err(format!("moved to an unknown topic {}", port.topic())) };
            end(w, &at, at.last_drain);
            tid = new;
            led_switches += 1;
            led_tids.push(new as u64);
            at = Attachment::new(tid, now_ns());
        } else {
            at.maxgap = at.maxgap.max(start.saturating_sub(at.last_drain));
            at.last_drain = start;
        }
        let got_any = !heads.is_empty();
        for b in &heads {
            judge(&mut st, &mut at, b);
        }
        if let Err(e) = r {
            st.errors += 1;
            first_of(&mut st.first_error, e);
        }
        if let Some((pairs, deadline)) = &want {
            let miss: Vec<(usize, u32)> = pairs.iter().filter(|p| !st.finals.contains_key(p)).copied().collect();
            if miss.is_empty() || Instant::now() >= *deadline {
                let s = summary(&st, switches, led_switches, not_ready, switch_errors, &led_tids, tid, &miss);
                end(w, &at, at.last_drain);
                at = Attachment::new(tid, at.last_drain);
                w.log.event("summary", s);
                want = None;
                say("done");
            }
        }
        if !led && switching && Instant::now() >= next_switch && topics.len() > 1 {
            next_switch = Instant::now() + Duration::from_millis(w.rng.range(lo, hi));
            let to = (tid + 1 + w.rng.below(topics.len() as u64 - 1) as usize) % topics.len();
            let ready = when_ready_every > 0 && (switches + not_ready) % when_ready_every == when_ready_every - 1;
            let r = if ready {
                port.remap_when_ready(&topics[to], Duration::from_millis(50))
            } else {
                port.remap(&topics[to]).map(|()| true)
            };
            match r {
                Ok(true) => {
                    end(w, &at, at.last_drain);
                    tid = to;
                    switches += 1;
                    at = Attachment::new(tid, now_ns());
                }
                Ok(false) => not_ready += 1,
                Err(e) => {
                    switch_errors += 1;
                    first_of(&mut st.first_error, e);
                }
            }
        }
        if !got_any {
            let _ = port.wait(Duration::from_millis(1));
        }
    }
}

// ---------- components with a life cycle and parameters ----------

#[derive(Default)]
struct Life {
    state: Option<State>,
    ok: BTreeMap<&'static str, u64>,
    refused: BTreeMap<&'static str, u64>,
    // Transitions that did not start from where it was, as its code saw them.
    out_of_place: u64,
    first_out_of_place: String,
}

fn counts(m: &BTreeMap<&'static str, u64>) -> Value {
    Value::Obj(m.iter().map(|(k, v)| (k.to_string(), int(*v))).collect())
}

// Per parameter: the last value seen in a step, how often it went back.
#[derive(Default, Clone)]
struct Watched {
    last: i64,
    back: u64,
    changes: u64,
}

/// A component that runs cycles: managed (code for its transitions, which may refuse),
/// with integer parameters it watches in every step, writing what it saw.
fn comp(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let id = u64_of(&a, "id") as u32;
    let tid = u64_of(&a, "tid") as u32;
    let period = Duration::from_micros((f64_of(&a, "period_ms").max(0.1) * 1000.0) as u64);
    let refuse_one_in = u64_of(&a, "refuse_one_in");
    let mut c = component(str_of(&a, "name"))?;
    let names = strings(&a, "params");
    let mut params = Vec::new();
    for n in &names {
        params.push((n.clone(), c.param(n, 0i64).map_err(|e| e.to_string())?, Watched::default()));
    }
    let mut pairs = Vec::new();
    for k in list_of(&a, "pairs").iter().map(as_u64) {
        let pa = c.param(&format!("a{k}"), 0i64).map_err(|e| e.to_string())?;
        let pb = c.param(&format!("b{k}"), 0i64).map_err(|e| e.to_string())?;
        pairs.push((k, pa, pb, Watched::default()));
    }
    let mut level = c.param("level", 0i64).map_err(|e| e.to_string())?;
    let mut own = c.param("own", 0i64).map_err(|e| e.to_string())?;
    // Another handle of the level, for the thread that answers `status`.
    let level_seen = Arc::new(AtomicU64::new(0));
    let mut level_now = c.param_declared("level").map_err(|e| e.to_string())?;
    let o = Options::default().local();
    let mut out = c.connect_out_bytes(str_of(&a, "topic"), wire::TYPE, o).map_err(|e| e.to_string())?;
    let life = Arc::new(Mutex::new(Life { state: Some(State::Unconfigured), ..Life::default() }));
    let active = Arc::new(AtomicBool::new(false));
    let start = match str_of(&a, "start") {
        "inactive" => State::Inactive,
        "unconfigured" => State::Unconfigured,
        _ => State::Active,
    };
    c.start_in(start);
    if bool_of(&a, "managed") {
        let (life, active) = (life.clone(), active.clone());
        let mut rng = crate::wire::Rng::new(u64_of(&a, "seed") ^ 0x5eed);
        c.on_transition(move |t| {
            let mut l = life.lock().unwrap_or_else(|e| e.into_inner());
            if t == Transition::Activate && refuse_one_in > 0 && rng.below(refuse_one_in) == 0 {
                *l.refused.entry(t.name()).or_insert(0) += 1;
                return Err(crom::refuse("the stress bench says no"));
            }
            *l.ok.entry(t.name()).or_insert(0) += 1;
            let to = l.state.and_then(|s| t.from(s));
            if to.is_none() {
                l.out_of_place += 1;
                let said = format!("{} from {:?}", t.name(), l.state);
                first_of(&mut l.first_out_of_place, said);
            }
            l.state = to;
            active.store(to == Some(State::Active), Ordering::SeqCst);
            Ok(())
        });
    } else {
        active.store(true, Ordering::SeqCst);
    }
    let steps = Arc::new(AtomicU64::new(0));
    // Commands in a thread of their own: an inactive component runs no step.
    let rx = w.control.detach();
    let (seen, counted) = (level_seen.clone(), steps.clone());
    let listener = crom::Worker::spawn("commands", move |_| {
        while let Ok(cmd) = rx.recv() {
            match cmd.as_str() {
                "exit" => break,
                "status" => {
                    let v = Value::obj(vec![
                        (
                            "level",
                            match level_now.get() {
                                ParamValue::Integer(n) => Value::Int(*n),
                                _ => Value::Null,
                            },
                        ),
                        ("level_in_step", int(seen.load(Ordering::SeqCst))),
                        ("steps", int(counted.load(Ordering::SeqCst))),
                    ]);
                    say(&format!("status {}", v.line().trim_end()));
                }
                _ => {}
            }
        }
        crom::shutdown("told to exit");
    })
    .map_err(|e| e.to_string())?;
    let (mut seq, mut written, mut write_errors, mut inactive_steps) = (0u64, 0u64, 0u64, 0u64);
    let (mut pair_split, mut own_errors) = (0u64, 0u64);
    let (mut first_error, mut first_split) = (String::new(), String::new());
    say("ready");
    let schedule = crom::Schedule::every(period);
    let report = c.run(schedule, (), |_, _| {
        steps.fetch_add(1, Ordering::SeqCst);
        if !active.load(Ordering::SeqCst) {
            inactive_steps += 1;
        }
        for (_, p, seen) in params.iter_mut() {
            let v = *p.get();
            if v < seen.last {
                seen.back += 1;
            } else if v > seen.last {
                seen.changes += 1;
            }
            seen.last = v;
        }
        for (k, pa, pb, seen) in pairs.iter_mut() {
            let (va, vb) = (*pa.get(), *pb.get());
            if va != vb {
                pair_split += 1;
                first_of(&mut first_split, format!("a{k}={va} b{k}={vb}"));
            }
            if va < seen.last {
                seen.back += 1;
            } else if va > seen.last {
                seen.changes += 1;
            }
            seen.last = va;
        }
        let lv = *level.get();
        level_seen.store(lv.max(0) as u64, Ordering::SeqCst);
        let next = *own.get() + 1;
        if own.set(next).is_err() {
            own_errors += 1;
        }
        let flags = (lv.clamp(0, 0xff_ffff) as u32) << LOW_BITS;
        let head = Head { writer: id, topic: tid, flags, seq: seq + 1, stamp: now_ns() };
        match out.set(&wire::message(wire::MIN_TOTAL + 8, &head)) {
            Ok(_) => {
                seq += 1;
                written += 1;
            }
            Err(e) => {
                write_errors += 1;
                first_of(&mut first_error, e);
            }
        }
        Ok(())
    });
    drop(listener);
    let stop = match &report {
        Ok(r) => format!("{:?}", r.stop),
        Err(e) => format!("error: {e}"),
    };
    let l = life.lock().unwrap_or_else(|e| e.into_inner());
    let watched = |name: &str, last: i64, back: u64, changes: u64, now: i64| {
        Value::obj(vec![
            ("name", text(name)),
            ("seen", Value::Int(last)),
            ("back", int(back)),
            ("changes", int(changes)),
            ("now", Value::Int(now)),
        ])
    };
    let mut ps: Vec<Value> =
        params.iter_mut().map(|(n, p, s)| watched(n, s.last, s.back, s.changes, *p.get())).collect();
    for (k, pa, pb, s) in pairs.iter_mut() {
        let (va, vb) = (*pa.get(), *pb.get());
        ps.push(watched(&format!("pair{k}"), s.last, s.back, s.changes, if va == vb { va } else { -1 }));
    }
    w.log.event(
        "final",
        vec![
            ("id", int(u64::from(id))),
            ("stop", text(stop)),
            ("steps", int(steps.load(Ordering::SeqCst))),
            ("inactive_steps", int(inactive_steps)),
            ("ok", counts(&l.ok)),
            ("refused", counts(&l.refused)),
            ("out_of_place", int(l.out_of_place)),
            ("first_out_of_place", text(l.first_out_of_place.clone())),
            ("state", text(l.state.map_or("none", State::name))),
            ("params", Value::List(ps)),
            ("pair_split", int(pair_split)),
            ("first_split", text(first_split)),
            ("own_errors", int(own_errors)),
            ("level", Value::Int(*level.get())),
            ("written", int(written)),
            ("write_errors", int(write_errors)),
            ("first_error", text(first_error)),
        ],
    );
    report.map(|_| ()).map_err(|e| e.to_string())
}

const WALK: [Transition; 4] =
    [Transition::Configure, Transition::Activate, Transition::Deactivate, Transition::Cleanup];

// A request of a change of state, as `ros2 lifecycle set` sends it.
fn change_state_request(t: Transition) -> Vec<u8> {
    let mut out = Vec::new();
    let mut wr = crom::msg::cdr::Writer::new(&mut out);
    wr.u8(t as u8);
    let _ = wr.string(t.name());
    out
}

fn empty_request() -> Vec<u8> {
    let mut out = Vec::new();
    crom::msg::cdr::Writer::new(&mut out).u8(0);
    out
}

// Asks and waits for the answer to that very request.
fn ask_bytes(client: &mut crom::BytesClient, request: &[u8], timeout: Duration) -> Result<Vec<u8>, String> {
    let number = client.call(request).map_err(|e| e.to_string())?;
    let deadline = Instant::now() + timeout;
    loop {
        while let Some((answered, bytes)) = client.take().map_err(|e| e.to_string())? {
            if answered == number {
                return Ok(bytes.to_vec());
            }
        }
        if Instant::now() >= deadline {
            return Err(format!("no answer from {} in {timeout:?}", client.name()));
        }
        client.wait(Duration::from_millis(5)).map_err(|e| e.to_string())?;
    }
}

/// Drives the life cycle of a component at a rate: through its status page (`page`, as
/// `crom lifecycle set`) or the services of ROS 2 (`services`).
fn conductor(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let node = str_of(&a, "node").to_string();
    let services = str_of(&a, "via") == "services";
    let rate = f64_of(&a, "rate").max(1.0);
    let count = u64_of(&a, "count");
    let check = bool_of(&a, "check_state");
    let any = bool_of(&a, "any");
    let timeout = Duration::from_secs(2);
    let mut c = component(str_of(&a, "name"))?;
    let domain = c.domain().clone();
    let small = Options { capacity: 2048, ..Options::default() };
    let mut tools = if services {
        let change = c
            .client_bytes(&format!("{node}/change_state"), "lifecycle_msgs/srv/ChangeState", small)
            .map_err(|e| e.to_string())?;
        let get = c
            .client_bytes(&format!("{node}/get_state"), "lifecycle_msgs/srv/GetState", small)
            .map_err(|e| e.to_string())?;
        Some((change, get))
    } else {
        None
    };
    // Waits for the component.
    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        let up = match tools.as_mut() {
            Some((change, get)) => change.server_ready() && get.server_ready(),
            None => crom::manage::look(&domain, &node).is_ok(),
        };
        if up {
            break;
        }
        if Instant::now() > deadline {
            return Err(format!("{node} never came up for the conductor"));
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    let state_now = |tools: &mut Option<(crom::BytesClient, crom::BytesClient)>| -> Result<Option<State>, String> {
        match tools.as_mut() {
            Some((_, get)) => {
                let answer = ask_bytes(get, &empty_request(), timeout)?;
                let mut r = crom::msg::cdr::Reader::new(&answer).map_err(|e| e.0)?;
                Ok(State::from_code(u64::from(r.u8().map_err(|e| e.0)?)))
            }
            None => crom::manage::look(&domain, &node).map(|l| l.state).map_err(|e| e.to_string()),
        }
    };
    say("ready");
    loop {
        match w.control.wait(Duration::from_millis(100)).as_deref() {
            Some("go") => break,
            Some("exit") => return Ok(()),
            _ if w.too_old() => return Err("never told to go".into()),
            _ => {}
        }
    }
    let mut believed = state_now(&mut tools)?;
    let mut ok: BTreeMap<&'static str, u64> = BTreeMap::new();
    let (mut failed, mut invalid, mut bad, mut mismatch, mut asked) = (0u64, 0u64, 0u64, 0u64, 0u64);
    let (mut first_bad, mut first_mismatch) = (String::new(), String::new());
    let mut latency = Histogram::default();
    let period = Duration::from_secs_f64(1.0 / rate);
    let mut next = Instant::now();
    while asked < count {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        if let Some("exit") = w.control.poll().as_deref() {
            return Ok(());
        }
        let t = if any {
            WALK[w.rng.below(4) as usize]
        } else {
            let valid: Vec<Transition> =
                WALK.iter().copied().filter(|t| believed.and_then(|s| t.from(s)).is_some()).collect();
            if valid.is_empty() {
                first_of(&mut first_bad, format!("no transition from {believed:?}"));
                bad += 1;
                break;
            }
            valid[w.rng.below(valid.len() as u64) as usize]
        };
        asked += 1;
        let began = Instant::now();
        match tools.as_mut() {
            None => match crom::manage::transition(&domain, &node, t, timeout) {
                Ok((before, after)) => {
                    latency.add(began.elapsed().as_nanos() as u64);
                    *ok.entry(t.name()).or_insert(0) += 1;
                    if check {
                        let now = state_now(&mut tools)?;
                        if before != believed || now != after {
                            mismatch += 1;
                            first_of(
                                &mut first_mismatch,
                                format!(
                                    "{}: believed {believed:?}, was {before:?}, now {now:?} not {after:?}",
                                    t.name()
                                ),
                            );
                        }
                    }
                    believed = after;
                }
                Err(crom::manage::Refused::Invalid(_, s, _)) => {
                    latency.add(began.elapsed().as_nanos() as u64);
                    invalid += 1;
                    if check && !any {
                        mismatch += 1;
                        first_of(
                            &mut first_mismatch,
                            format!("{} invalid from {s:?}, believed {believed:?}", t.name()),
                        );
                    }
                    believed = s;
                }
                Err(crom::manage::Refused::Failed(_, s, _)) => {
                    latency.add(began.elapsed().as_nanos() as u64);
                    failed += 1;
                    if check && s != believed {
                        mismatch += 1;
                        first_of(&mut first_mismatch, format!("{} refused in {s:?}, believed {believed:?}", t.name()));
                    }
                }
                Err(e) => {
                    bad += 1;
                    first_of(&mut first_bad, e);
                    believed = state_now(&mut tools).unwrap_or(believed);
                }
            },
            Some((change, _)) => {
                let answer = ask_bytes(change, &change_state_request(t), timeout);
                let done =
                    answer.and_then(|b| crom::msg::cdr::Reader::new(&b).and_then(|mut r| r.bool()).map_err(|e| e.0));
                match done {
                    Ok(made) => {
                        latency.add(began.elapsed().as_nanos() as u64);
                        let now = state_now(&mut tools)?;
                        let expected = if made { believed.and_then(|s| t.from(s)) } else { believed };
                        if made {
                            *ok.entry(t.name()).or_insert(0) += 1;
                        } else if believed.and_then(|s| t.from(s)).is_some() {
                            failed += 1;
                        } else {
                            invalid += 1;
                        }
                        if check && now != expected {
                            mismatch += 1;
                            first_of(
                                &mut first_mismatch,
                                format!("{} {made}: believed {believed:?}, now {now:?}", t.name()),
                            );
                        }
                        believed = now;
                    }
                    Err(e) => {
                        bad += 1;
                        first_of(&mut first_bad, e);
                        believed = state_now(&mut tools).unwrap_or(believed);
                    }
                }
            }
        }
        next += period;
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else if now > next + Duration::from_millis(100) {
            next = now;
        }
    }
    w.log.event(
        "summary",
        vec![
            ("asked", int(asked)),
            ("ok", counts(&ok)),
            ("failed", int(failed)),
            ("invalid", int(invalid)),
            ("bad", int(bad)),
            ("first_bad", text(first_bad)),
            ("mismatch", int(mismatch)),
            ("first_mismatch", text(first_mismatch)),
            ("p50_us", Value::Num(latency.quantile(0.5) as f64 / 1e3)),
            ("max_us", Value::Num(latency.max() as f64 / 1e3)),
        ],
    );
    say("done");
    until_exit(w, || Value::Null)
}

/// Changes parameters of a component as fast as it answers: `s<k>` alone, and `a<k>` with
/// `b<k>` in one request, always growing.
fn setter(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let node = str_of(&a, "node").to_string();
    let k = u64_of(&a, "k");
    let secs = Duration::from_secs_f64(f64_of(&a, "secs").max(0.1));
    let manager = str_of(&a, "via") == "manager";
    let timeout = Duration::from_secs(5);
    let mut c = component(str_of(&a, "name"))?;
    let (s, pa, pb) = (format!("s{k}"), format!("a{k}"), format!("b{k}"));
    // Its parameters served before it starts.
    let deadline = Instant::now() + Duration::from_secs(20);
    while crom::manage::get_parameter(&mut c, &node, &s, Duration::from_secs(2)).is_err() {
        if Instant::now() > deadline {
            return Err(format!("{node} never served its parameters"));
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let mgr = if manager { Some(c.manager().map_err(|e| e.to_string())?) } else { None };
    say("ready");
    loop {
        match w.control.wait(Duration::from_millis(100)).as_deref() {
            Some("go") => break,
            Some("exit") => return Ok(()),
            _ if w.too_old() => return Err("never told to go".into()),
            _ => {}
        }
    }
    let (mut v, mut sets, mut ok, mut errors) = (0i64, 0u64, 0u64, 0u64);
    let (mut last_s, mut last_pair) = (0i64, 0i64);
    let mut first_error = String::new();
    let mut latency = Histogram::default();
    let end = Instant::now() + secs;
    while Instant::now() < end {
        if let Some("exit") = w.control.poll().as_deref() {
            return Ok(());
        }
        v += 1;
        let pair = v % 2 == 0;
        let values: Vec<(&str, ParamValue)> = if pair {
            vec![(pa.as_str(), ParamValue::Integer(v)), (pb.as_str(), ParamValue::Integer(v))]
        } else {
            vec![(s.as_str(), ParamValue::Integer(v))]
        };
        sets += 1;
        let t = Instant::now();
        let r = match &mgr {
            Some(m) => match m.set_parameters(&node, &values).wait(timeout) {
                Ok(crom::manage::AskedOutcome::Done) => Ok(()),
                Ok(other) => Err(format!("{other:?}")),
                Err(e) => Err(e.to_string()),
            },
            None => crom::manage::set_parameters(&mut c, &node, &values, timeout),
        };
        latency.add(t.elapsed().as_nanos() as u64);
        match r {
            Ok(()) => {
                ok += 1;
                if pair {
                    last_pair = v;
                } else {
                    last_s = v;
                }
            }
            Err(e) => {
                errors += 1;
                first_of(&mut first_error, e);
            }
        }
    }
    let back = crom::manage::get_parameters(&mut c, &node, &[&s, &pa, &pb], timeout);
    let (read, read_error) = match back {
        Ok(vals) => (
            vals.iter()
                .map(|p| match p {
                    Some(ParamValue::Integer(n)) => Value::Int(*n),
                    _ => Value::Null,
                })
                .collect(),
            String::new(),
        ),
        Err(e) => (Vec::new(), e),
    };
    w.log.event(
        "summary",
        vec![
            ("k", int(k)),
            ("sets", int(sets)),
            ("ok", int(ok)),
            ("errors", int(errors)),
            ("first_error", text(first_error)),
            ("last_s", Value::Int(last_s)),
            ("last_pair", Value::Int(last_pair)),
            ("read", Value::List(read)),
            ("read_error", text(read_error)),
            ("p50_us", Value::Num(latency.quantile(0.5) as f64 / 1e3)),
            ("max_us", Value::Num(latency.max() as f64 / 1e3)),
        ],
    );
    say("done");
    until_exit(w, || Value::Null)
}

/// Asks for modes at random, as fast as it is told, and watches the epoch of the modes.
fn moder(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let modes = strings(&a, "modes");
    let secs = Duration::from_secs_f64(f64_of(&a, "secs").max(0.1));
    let (lo, hi) = ms_range(&a, "gap_ms", 2, 20);
    let by_send = str_of(&a, "via") == "send";
    let c = component(str_of(&a, "name"))?;
    let domain = c.domain().clone();
    let handle = c.modes().map_err(|e| e.to_string())?;
    say("ready");
    loop {
        match w.control.wait(Duration::from_millis(100)).as_deref() {
            Some("go") => break,
            Some("exit") => return Ok(()),
            _ if w.too_old() => return Err("never told to go".into()),
            _ => {}
        }
    }
    let (first_epoch, mut epoch, mut epoch_back) = (c.mode_epoch(), c.mode_epoch(), 0u64);
    let mut requests = Vec::new();
    let mut numbers: Vec<u64> = Vec::new();
    let (mut send_errors, mut first_error) = (0u64, String::new());
    let end = Instant::now() + secs;
    while Instant::now() < end {
        let m = &modes[w.rng.below(modes.len() as u64) as usize];
        if by_send {
            match crom::modes::send(&domain, None, m, "crom_stress moder") {
                Ok((_, n)) => numbers.push(n),
                Err(e) => {
                    send_errors += 1;
                    first_of(&mut first_error, e);
                }
            }
        } else {
            requests.push((m.clone(), handle.set_because(m, "stress")));
        }
        let e = c.mode_epoch();
        if e < epoch {
            epoch_back += 1;
        }
        epoch = epoch.max(e);
        std::thread::sleep(Duration::from_millis(w.rng.range(lo, hi)));
    }
    say("stormed");
    // Waits for the outcome of each of its requests.
    loop {
        match w.control.wait(Duration::from_millis(100)).as_deref() {
            Some("finish") => break,
            Some("exit") => return Ok(()),
            _ if w.too_old() => return Err("never told to finish".into()),
            _ => {}
        }
    }
    let deadline = Instant::now() + Duration::from_secs(10);
    let mut outcomes: BTreeMap<String, u64> = BTreeMap::new();
    let mut first_bad = String::new();
    for (mode, r) in &requests {
        let said = loop {
            match r.outcome() {
                Ok(Some(o)) => break Ok(o),
                Ok(None) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(10)),
                Ok(None) => break Err("no outcome".to_string()),
                Err(e) => break Err(e.to_string()),
            }
        };
        let key = match &said {
            Ok(crom::modes::ModeOutcome::Reached) => "reached".to_string(),
            Ok(crom::modes::ModeOutcome::NotReached { how, .. }) => how.word().to_string(),
            Err(e) => {
                first_of(&mut first_bad, format!("{mode}: {e}"));
                "error".to_string()
            }
        };
        if !matches!(key.as_str(), "reached" | "superseded") {
            first_of(&mut first_bad, format!("{mode}: {said:?}"));
        }
        *outcomes.entry(key).or_insert(0) += 1;
    }
    let e = c.mode_epoch();
    if e < epoch {
        epoch_back += 1;
    }
    let increasing = numbers.windows(2).all(|p| p[0] < p[1]);
    w.log.event(
        "summary",
        vec![
            ("asked", int((requests.len() + numbers.len()) as u64)),
            ("numbers", list_u64(&numbers)),
            ("numbers_increase", Value::Bool(increasing)),
            ("send_errors", int(send_errors)),
            ("first_error", text(first_error)),
            ("outcomes", Value::Obj(outcomes.into_iter().map(|(k, v)| (k, int(v))).collect())),
            ("first_bad", text(first_bad)),
            ("first_epoch", int(u64::from(first_epoch))),
            ("last_epoch", int(u64::from(e))),
            ("epoch_back", int(epoch_back)),
        ],
    );
    say("done");
    until_exit(w, || Value::Null)
}

/// Reads the outputs of components, and from a mark on, says what does not belong to the
/// mode reached: a level that is not the mode's, or a component that should be still.
fn watch(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let mut c = component(str_of(&a, "name"))?;
    let o = Options::default().local();
    let mut ins: Vec<(u32, BytesIn)> = Vec::new();
    for (i, t) in strings(&a, "topics").iter().enumerate() {
        ins.push((i as u32, c.connect_in_bytes(t, wire::TYPE, o).map_err(|e| e.to_string())?));
    }
    let mut got = vec![0u64; ins.len()];
    let (mut bad, mut stale, mut still, mut after_mark) = (0u64, 0u64, 0u64, 0u64);
    let mut first = String::new();
    let mut mark: Option<(u64, u64, Vec<u32>)> = None;
    say("ready");
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        while let Some(cmd) = w.control.poll() {
            let (word, rest) = cmd.split_once(' ').unwrap_or((cmd.as_str(), ""));
            match word {
                "epoch" => say(&format!("epoch {}", c.mode_epoch())),
                "mark" => {
                    let v = crate::jsonl::parse(rest).unwrap_or(Value::Null);
                    let active = list_of(&v, "active").iter().map(|t| as_u64(t) as u32).collect();
                    mark = Some((u64_of(&v, "t_ns"), u64_of(&v, "level"), active));
                    say("marked");
                }
                "finish" => {
                    w.log.event(
                        "summary",
                        vec![
                            ("got", list_u64(&got)),
                            ("bad", int(bad)),
                            ("after_mark", int(after_mark)),
                            ("stale_level", int(stale)),
                            ("from_still", int(still)),
                            ("first", text(first.clone())),
                            ("epoch", int(u64::from(c.mode_epoch()))),
                        ],
                    );
                    say("done");
                }
                "exit" => return Ok(()),
                _ => {}
            }
        }
        let mut any = false;
        for (i, port) in ins.iter_mut() {
            let r = port.drain(|b, _| {
                any = true;
                got[*i as usize] += 1;
                match wire::verify(b) {
                    Err(e) => {
                        bad += 1;
                        first_of(&mut first, e.name());
                    }
                    Ok(h) => {
                        if let Some((t, level, active)) = &mark {
                            if h.stamp > *t {
                                after_mark += 1;
                                if !active.contains(&h.topic) {
                                    still += 1;
                                    first_of(&mut first, format!("component {} wrote after the mark", h.topic));
                                } else if u64::from(h.flags >> LOW_BITS) != *level {
                                    stale += 1;
                                    first_of(
                                        &mut first,
                                        format!("component {} saw level {}", h.topic, h.flags >> LOW_BITS),
                                    );
                                }
                            }
                        }
                    }
                }
            });
            if let Err(e) = r {
                bad += 1;
                first_of(&mut first, e);
            }
        }
        if !any {
            std::thread::sleep(Duration::from_micros(500));
        }
    }
}

// ---------- components born and dying ----------

/// A client that asks without end, a window of requests in flight, until told to finish.
/// With `rate` it asks at that pace instead of as fast as answered; with `timeout_ms` a
/// request not answered in time is given up (`timed_out`, as an application would) and an
/// answer that comes after is `late`; `network` lets its service cross machines.
fn asker(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let window = u64_of(&a, "window").max(1) as usize;
    let id = u64_of(&a, "id") as i64;
    let rate = f64_of(&a, "rate");
    let timeout = Duration::from_millis(u64_of(&a, "timeout_ms"));
    let mut c = component(str_of(&a, "name"))?;
    let base = if bool_of(&a, "network") { Options::default() } else { Options::default().local() };
    let o = Options { history: window as u32 + 4, ..base };
    let mut client = c.client_with::<AddTwoInts>(str_of(&a, "service"), o).map_err(|e| e.to_string())?;
    let ready_within = Duration::from_secs(u64_of(&a, "ready_secs").max(20));
    let deadline = Instant::now() + ready_within;
    while !client.server_ready() {
        if Instant::now() > deadline {
            return Err("no server for the asker".into());
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    say("ready");
    // Per request: the sum expected and when it was asked.
    let mut inflight: HashMap<u64, (i64, Instant, u64)> = HashMap::new();
    let mut given_up: HashMap<u64, (i64, Instant)> = HashMap::new();
    let (mut sent, mut answered, mut wrong, mut unexpected, mut errors) = (0u64, 0u64, 0u64, 0u64, 0u64);
    let (mut timed_out, mut late, mut lost_told) = (0u64, 0u64, 0u64);
    // When each request given up was asked and given up (ns), for the scenario to place.
    let mut timeouts: Vec<Value> = Vec::new();
    let mut told_at: Vec<Value> = Vec::new();
    let mut answers = crate::worker::Timeline::default();
    let mut first_error = String::new();
    let mut last_progress = Instant::now();
    let mut longest_wait = Duration::ZERO;
    let mut finishing: Option<Instant> = None;
    let mut next_ask = Instant::now();
    let mut latency = Histogram::default();
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        match w.control.poll().as_deref() {
            Some("finish") => {
                finishing = Some(Instant::now() + timeout.max(Duration::from_secs(5)));
            }
            Some("exit") => break,
            _ => {}
        }
        let mut busy = false;
        while finishing.is_none() && inflight.len() < window && (rate <= 0.0 || Instant::now() >= next_ask) {
            sent += 1;
            let req = AddTwoIntsRequest { a: (id << 32) | sent as i64, b: (w.rng.next_u64() >> 33) as i64 };
            match client.call(&req) {
                Ok(seq) => {
                    inflight.insert(seq, (req.a.wrapping_add(req.b), Instant::now(), now_ns()));
                    busy = true;
                }
                Err(e) => {
                    errors += 1;
                    first_of(&mut first_error, e);
                    break;
                }
            }
            if rate > 0.0 {
                next_ask += Duration::from_secs_f64(1.0 / rate);
                // Far behind (a full window): the pace taken again from now.
                if Instant::now() > next_ask + Duration::from_secs(1) {
                    next_ask = Instant::now();
                }
            }
        }
        loop {
            match client.take() {
                Ok(Some((seq, r))) => {
                    busy = true;
                    match inflight.remove(&seq) {
                        Some((sum, at, _)) => {
                            answers.arrived(at.elapsed().as_nanos() as u64);
                            answered += 1;
                            latency.add(at.elapsed().as_nanos() as u64);
                            if r.sum != sum {
                                wrong += 1;
                            }
                            longest_wait = longest_wait.max(last_progress.elapsed());
                            last_progress = Instant::now();
                        }
                        None => match given_up.remove(&seq) {
                            Some((sum, at)) => {
                                answers.arrived(at.elapsed().as_nanos() as u64);
                                late += 1;
                                if r.sum != sum {
                                    wrong += 1;
                                }
                            }
                            None => unexpected += 1,
                        },
                    }
                }
                Ok(None) => break,
                Err(crom::Error::Lost { count, .. }) => {
                    // Told, not silent: answers overwritten before it looked, or requests its
                    // server lost.
                    lost_told += count;
                    if told_at.len() < 4096 {
                        told_at.push(int(now_ns()));
                    }
                }
                Err(e) => {
                    errors += 1;
                    first_of(&mut first_error, e);
                    break;
                }
            }
        }
        if !timeout.is_zero() {
            let old: Vec<u64> = inflight.iter().filter(|(_, v)| v.1.elapsed() > timeout).map(|(k, _)| *k).collect();
            for seq in old {
                if let Some((sum, at, asked)) = inflight.remove(&seq) {
                    timed_out += 1;
                    given_up.insert(seq, (sum, at));
                    if timeouts.len() < 4096 {
                        timeouts.push(Value::List(vec![int(asked), int(now_ns())]));
                    }
                }
            }
        }
        if inflight.is_empty() {
            last_progress = Instant::now();
        }
        if let Some(until) = finishing {
            if inflight.is_empty() || Instant::now() >= until {
                longest_wait =
                    longest_wait.max(if inflight.is_empty() { Duration::ZERO } else { last_progress.elapsed() });
                let mut fields = vec![
                    ("sent", int(sent)),
                    ("answered", int(answered)),
                    ("wrong", int(wrong)),
                    ("unexpected", int(unexpected)),
                    ("lost", int(inflight.len() as u64)),
                    ("timed_out", int(timed_out)),
                    ("late", int(late)),
                    ("lost_told", int(lost_told)),
                    // What the core counted it was told (D-171): the same.
                    ("core_lost", int(client.lost())),
                    ("told_at", Value::List(told_at.clone())),
                    ("timeouts", Value::List(timeouts.clone())),
                    ("errors", int(errors)),
                    ("first_error", text(first_error.clone())),
                    ("longest_wait_ms", int(longest_wait.as_millis() as u64)),
                    ("p50_us", Value::Num(latency.quantile(0.5) as f64 / 1e3)),
                    ("p99_us", Value::Num(latency.quantile(0.99) as f64 / 1e3)),
                    ("max_us", Value::Num(latency.max() as f64 / 1e3)),
                ];
                fields.extend(answers.fields());
                w.log.event("summary", fields);
                say("done");
                return until_exit(w, || Value::Null);
            }
        }
        if !busy {
            let nap = if rate > 0.0 {
                next_ask.saturating_duration_since(Instant::now()).min(Duration::from_millis(2))
            } else {
                Duration::from_micros(300)
            };
            std::thread::sleep(nap.max(Duration::from_micros(100)));
        }
    }
    Ok(())
}

// One life of a component made and dropped in the churner: ports, a client asking once, a
// server; an error says what failed.
fn one_life(name: &str, i: u64, a: &Value) -> Result<(), String> {
    let mut c = component(name)?;
    let o = Options { history: 4, ..Options::default().local() };
    let mut out = c.connect_out_bytes(&format!("/stress/ch/c{}", i % 4), wire::TYPE, o).map_err(|e| e.to_string())?;
    let head = Head { writer: 900 + (i % 8) as u32, topic: 0, flags: 0, seq: 1, stamp: now_ns() };
    out.set(&wire::message(128, &head)).map_err(|e| e.to_string())?;
    let mut input =
        c.connect_in_bytes(str_of(a, "data"), wire::TYPE, Options::default().local()).map_err(|e| e.to_string())?;
    if let Some((b, _)) = input.take().map_err(|e| e.to_string())? {
        wire::verify(b).map_err(|e| format!("a message read {}", e.name()))?;
    }
    let mut client = c.client::<AddTwoInts>(str_of(a, "service")).map_err(|e| e.to_string())?;
    let r = client
        .ask_within(&AddTwoIntsRequest { a: i as i64, b: 1 }, Duration::from_secs(5))
        .map_err(|e| e.to_string())?;
    if r.sum != i as i64 + 1 {
        return Err(format!("wrong sum {}", r.sum));
    }
    let _server = c.serve::<AddTwoInts>(&format!("/stress/ch/own{}", i % 2)).map_err(|e| e.to_string())?;
    Ok(())
}

/// Makes and drops components in a loop, in one process that lives long.
fn churner(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let (mut lives, mut errors, mut first_error) = (0u64, 0u64, String::new());
    let mut longest = Duration::ZERO;
    // Its descriptors between two lives: after warm-up they never grow.
    let fds = || std::fs::read_dir("/proc/self/fd").map(|d| d.count() as u64).unwrap_or(0);
    let warm = u64_of(&a, "warm").max(1);
    let (mut fds_warm, mut fds_most) = (0u64, 0u64);
    let mut going = false;
    say("ready");
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        match w.control.poll().as_deref() {
            Some("go") => going = true,
            Some("finish") => {
                going = false;
                w.log.event(
                    "summary",
                    vec![
                        ("lives", int(lives)),
                        ("errors", int(errors)),
                        ("first_error", text(first_error.clone())),
                        ("longest_ms", int(longest.as_millis() as u64)),
                        ("fds_warm", int(fds_warm)),
                        ("fds_most", int(fds_most)),
                    ],
                );
                say("done");
            }
            Some("exit") => return Ok(()),
            _ => {}
        }
        if !going {
            std::thread::sleep(Duration::from_millis(5));
            continue;
        }
        let t = Instant::now();
        if let Err(e) = one_life(&format!("churn{}", lives % 8), lives, &a) {
            errors += 1;
            first_of(&mut first_error, e);
        }
        longest = longest.max(t.elapsed());
        lives += 1;
        if lives == warm {
            fds_warm = fds();
        } else if lives > warm {
            fds_most = fds_most.max(fds());
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// A process that lives a moment: writes, reads, asks; then leaves by itself.
fn ephemeral(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let id = u64_of(&a, "id") as u32;
    let life = Duration::from_millis(u64_of(&a, "life_ms").max(10));
    let mut c = component(str_of(&a, "name"))?;
    let mut out: Option<(BytesOut, u32)> = None;
    if let Some(topic) = a.get("topic").and_then(Value::as_str) {
        let o = Options { history: 32, ..Options::default().local() };
        out = Some((c.connect_out_bytes(topic, wire::TYPE, o).map_err(|e| e.to_string())?, u64_of(&a, "tid") as u32));
    }
    let mut input =
        c.connect_in_bytes(str_of(&a, "data"), wire::TYPE, Options::default().local()).map_err(|e| e.to_string())?;
    let mut client = c.client::<AddTwoInts>(str_of(&a, "service")).map_err(|e| e.to_string())?;
    say("ready");
    let (mut written, mut read, mut read_bad, mut answered, mut wrong, mut errors) =
        (0u64, 0u64, 0u64, 0u64, 0u64, 0u64);
    let mut first_error = String::new();
    let end = Instant::now() + life;
    let mut seq = 0u64;
    while Instant::now() < end {
        if let Some("exit") = w.control.poll().as_deref() {
            break;
        }
        if let Some((port, tid)) = out.as_mut() {
            let head = Head { writer: id, topic: *tid, flags: 0, seq: seq + 1, stamp: now_ns() };
            match port.set(&wire::message(wire::MIN_TOTAL + 64, &head)) {
                Ok(_) => {
                    seq += 1;
                    written += 1;
                }
                Err(e) => {
                    errors += 1;
                    first_of(&mut first_error, e);
                }
            }
        }
        match input.take() {
            Ok(Some((b, _))) => {
                read += 1;
                if wire::verify(b).is_err() {
                    read_bad += 1;
                }
            }
            Ok(None) => {}
            Err(e) => {
                errors += 1;
                first_of(&mut first_error, e);
            }
        }
        if answered < 3 {
            match client.ask_within(&AddTwoIntsRequest { a: i64::from(id), b: answered as i64 }, Duration::from_secs(5))
            {
                Ok(r) => {
                    answered += 1;
                    if r.sum != i64::from(id) + answered as i64 - 1 {
                        wrong += 1;
                    }
                }
                Err(e) => {
                    errors += 1;
                    first_of(&mut first_error, e);
                }
            }
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    // Its records, as the domain has them before it leaves: nobody takes away those of a
    // process that lives.
    let pid = format!("{}-", std::process::id());
    let records = std::fs::read_dir(c.domain().endpoints_dir())
        .map(|d| d.flatten().filter(|e| e.file_name().to_string_lossy().starts_with(&pid)).count())
        .unwrap_or(0);
    w.log.event(
        "summary",
        vec![
            ("records", int(records as u64)),
            ("written", int(written)),
            ("read", int(read)),
            ("read_bad", int(read_bad)),
            ("answered", int(answered)),
            ("wrong", int(wrong)),
            ("errors", int(errors)),
            ("first_error", text(first_error)),
        ],
    );
    say("done");
    Ok(())
}
