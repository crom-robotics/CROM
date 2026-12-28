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

//! The processes of a scenario: the same binary, `crom_stress worker <role> <json>`.
//!
//! Commands arrive as lines on stdin (`go`, `finish [json]`, `status`, `exit`); the end of
//! stdin is `exit`. Answers go as lines to stdout (`ready`, `done`, `status <json>`, ...).
//! What a worker did and saw goes to its JSON lines log.

use crate::jsonl::{self, bool_of, f64_of, int, list_of, str_of, text, u64_of, Log, Value};
use crate::wire::{self, Head, Histogram, Rng};
use crom::testing::msg::{AddTwoInts, AddTwoIntsRequest, AddTwoIntsResponse};
use crom::{BytesIn, BytesOut, Component, Options};
use std::collections::{BTreeMap, HashMap};
use std::io::{BufRead, Write};
use std::sync::mpsc::{channel, Receiver};
use std::time::{Duration, Instant};

/// Commands from the orchestrator, one per line of stdin.
pub(crate) struct Control {
    rx: Receiver<String>,
}

impl Control {
    fn start() -> Control {
        let (tx, rx) = channel();
        let reader = crom::Worker::spawn("commands", move |_| {
            for line in std::io::stdin().lock().lines() {
                let Ok(l) = line else { break };
                if tx.send(l).is_err() {
                    break;
                }
            }
            // Nobody to obey any more: the orchestrator is gone or done.
            let _ = tx.send("exit".to_string());
        });
        match reader {
            // Blocked on stdin until the end: never joined, it ends with the process.
            Ok(reader) => std::mem::forget(reader),
            // Deaf: it lives out its life and says why.
            Err(e) => eprintln!("crom_stress worker: cannot read its commands: {e}"),
        }
        Control { rx }
    }

    pub(crate) fn poll(&self) -> Option<String> {
        self.rx.try_recv().ok()
    }

    pub(crate) fn wait(&self, timeout: Duration) -> Option<String> {
        self.rx.recv_timeout(timeout).ok()
    }

    // The commands, for a thread of their own; this one hears nothing more.
    pub(crate) fn detach(&mut self) -> Receiver<String> {
        std::mem::replace(&mut self.rx, channel().1)
    }
}

pub(crate) fn say(line: &str) {
    let mut out = std::io::stdout().lock();
    let _ = writeln!(out, "{line}");
    let _ = out.flush();
}

pub(crate) struct Worker {
    pub(crate) args: Value,
    pub(crate) log: Log,
    pub(crate) control: Control,
    start: Instant,
    life: Duration,
    pub(crate) rng: Rng,
}

impl Worker {
    pub(crate) fn too_old(&self) -> bool {
        self.start.elapsed() > self.life
    }
}

/// Runs a worker; its exit code.
pub fn main(role: &str, args: &str) -> i32 {
    let args = match jsonl::parse(args) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("crom_stress worker: bad arguments: {e}");
            return 2;
        }
    };
    // A message read wrong is kept next to the logs, whole, to tell where it changed.
    if let Some(dir) = std::path::Path::new(str_of(&args, "log")).parent() {
        crate::wire::keep_bad_in(dir, str_of(&args, "name"));
    }
    let log = match Log::create(std::path::Path::new(str_of(&args, "log"))) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("crom_stress worker: cannot create its log: {e}");
            return 2;
        }
    };
    let life = Duration::from_secs(u64_of(&args, "life").max(5));
    let rng = Rng::new(u64_of(&args, "seed"));
    let mut w = Worker { args, log, control: Control::start(), start: Instant::now(), life, rng };
    w.log.event("start", vec![("role", text(role)), ("pid", int(u64::from(std::process::id())))]);
    let result = match role {
        "pubsub" => pubsub(&mut w),
        "server" => server(&mut w),
        "client" => client(&mut w),
        "hog" => hog(&mut w),
        other if crate::roles::ROLES.contains(&other) => crate::roles::run(other, &mut w),
        other if crate::network::ROLES.contains(&other) => crate::network::run(other, &mut w),
        other => Err(format!("unknown role {other}")),
    };
    match result {
        Ok(()) => {
            w.log.event("exit", vec![]);
            0
        }
        Err(e) => {
            w.log.event("fatal", vec![("error", text(e.clone()))]);
            say(&format!("fatal {e}"));
            3
        }
    }
}

pub(crate) fn component(name: &str) -> Result<Component, String> {
    let domain = crom::Domain::from_env().map_err(|e| e.to_string())?;
    Component::builder(name).domain(domain).build().map_err(|e| e.to_string())
}

// The options of a port from its description; a topic stays on this machine unless it says
// `network`.
pub(crate) fn options(d: &Value) -> Options {
    let o = Options::with_capacity(u64_of(d, "capacity") as usize);
    let mut o = if bool_of(d, "network") { o } else { o.local() };
    if let Some(n) = d.get("max_readers").map(jsonl::as_u64) {
        o.max_readers = n as u32;
    }
    o.wait_free_readers = u64_of(d, "wait_free") as u32;
    o.history = u64_of(d, "history") as u32;
    o.fixed = bool_of(d, "fixed");
    o
}

pub(crate) fn now_ns() -> u64 {
    crom::monotonic_now_ns()
}

// The refusal of a reader with no place left, as the store says it.
fn is_crowded(e: &str) -> bool {
    e.contains("no place for another reader")
}

struct OutPort {
    port: BytesOut,
    tid: u32,
    fixed: bool,
    in_place: bool,
    sizes: Vec<u64>,
    repeat: u64,
    next: u64,
    min: u64,
    max: u64,
    seq: u64,
    crom_seq: u64,
    written: u64,
    errors: u64,
    first_error: String,
    max_set_ns: u64,
    buffer: Vec<u8>,
    // Written one round in `every`.
    every: u64,
}

impl OutPort {
    fn done(&self) -> bool {
        !self.sizes.is_empty() && self.next >= self.sizes.len() as u64 * self.repeat
    }

    fn size(&mut self, rng: &mut Rng) -> usize {
        if self.sizes.is_empty() {
            rng.range(self.min, self.max) as usize
        } else {
            let i = (self.next / self.repeat) as usize;
            self.sizes[i.min(self.sizes.len() - 1)] as usize
        }
    }

    // Writes one message of `total` bytes; the result of CROM.
    fn put(&mut self, writer: u32, total: usize, flags: u32) -> Result<u64, String> {
        let head = Head { writer, topic: self.tid, flags, seq: self.seq + 1, stamp: now_ns() };
        let t = Instant::now();
        let r = if self.in_place {
            self.port.set_with(|buf| {
                if buf.len() >= total.max(wire::MIN_TOTAL) {
                    Ok(wire::encode(buf, total, &head))
                } else {
                    Ok(total.max(wire::MIN_TOTAL))
                }
            })
        } else {
            self.buffer.resize(total.max(wire::MIN_TOTAL), 0);
            wire::encode(&mut self.buffer, total, &head);
            self.port.set(&self.buffer)
        };
        self.max_set_ns = self.max_set_ns.max(t.elapsed().as_nanos() as u64);
        r.map_err(|e| e.to_string())
    }

    fn write(&mut self, writer: u32, rng: &mut Rng, flags: u32) {
        let total = self.size(rng);
        match self.put(writer, total, flags) {
            Ok(s) => {
                self.seq += 1;
                self.crom_seq = s;
                self.written += 1;
            }
            Err(e) => {
                self.errors += 1;
                if self.first_error.is_empty() {
                    self.first_error = e;
                }
            }
        }
        self.next += 1;
    }

    fn summary(&self) -> Value {
        Value::obj(vec![
            ("tid", int(u64::from(self.tid))),
            ("topic", text(self.port.topic())),
            ("written", int(self.written)),
            ("seq", int(self.seq)),
            ("errors", int(self.errors)),
            ("first_error", text(self.first_error.clone())),
            ("max_set_us", int(self.max_set_ns / 1000)),
            ("readers", int(self.port.readers() as u64)),
            ("capacity", int(self.port.capacity() as u64)),
        ])
    }
}

#[derive(Default)]
struct InStats {
    got: u64,
    gaps: u64,
    dup: u64,
    back: u64,
    bad: BTreeMap<&'static str, u64>,
    wrong_topic: u64,
    refused_seen: u64,
    errors: u64,
    first_error: String,
    crowded: u64,
    said_crowded: bool,
    last: HashMap<u32, u64>,
    finals: BTreeMap<u32, u64>,
    max_size: u64,
    sizes: BTreeMap<u64, u64>,
    latency: [Histogram; 2],
    first_bad: String,
    // What the drains said was lost, with the message after it (D-171).
    said_lost: u64,
    // With a timeline: when what was skipped was written, and when nothing came.
    timeline: Option<Timeline>,
}

/// What a reader saw over time, for the network: the stamps around each skip (when what was
/// lost was written), the silences (nothing came for longer than `SILENCE_NS`) and the stale
/// stretches (what came was older than `STALE_NS`: a backlog being drained).
#[derive(Default)]
pub(crate) struct Timeline {
    stamps: HashMap<u32, u64>,
    // (number before, number after, stamp before, stamp after)
    gaps: Vec<[u64; 4]>,
    last_ns: u64,
    // (last arrival, next arrival)
    silences: Vec<[u64; 2]>,
    // (first stale arrival, last one)
    stale: Vec<[u64; 2]>,
    stale_now: Option<[u64; 2]>,
}

/// A silence: this long without an arrival.
pub(crate) const SILENCE_NS: u64 = 150_000_000;
/// Stale: what arrives this much after it was sent.
pub(crate) const STALE_NS: u64 = 500_000_000;
// At most this many of each kept.
const TIMELINE_MOST: usize = 4096;

impl Timeline {
    /// Something sent `age` ns ago arrived now.
    pub(crate) fn arrived(&mut self, age: u64) {
        let now = now_ns();
        if self.last_ns > 0 && now - self.last_ns > SILENCE_NS && self.silences.len() < TIMELINE_MOST {
            self.silences.push([self.last_ns, now]);
        }
        self.last_ns = now;
        match (age > STALE_NS, self.stale_now.as_mut()) {
            (true, Some(stretch)) => stretch[1] = now,
            (true, None) => self.stale_now = Some([now, now]),
            (false, _) => {
                if let Some(stretch) = self.stale_now.take() {
                    if self.stale.len() < TIMELINE_MOST {
                        self.stale.push(stretch);
                    }
                }
            }
        }
    }

    fn message(&mut self, writer: u32, last: u64, h: &wire::Head) {
        if h.seq <= last {
            return;
        }
        let before = self.stamps.insert(writer, h.stamp).unwrap_or(0);
        if last > 0 && h.seq > last + 1 && self.gaps.len() < TIMELINE_MOST {
            self.gaps.push([last, h.seq, before, h.stamp]);
        }
    }

    /// Its fields in a summary.
    pub(crate) fn fields(&self) -> Vec<(&'static str, Value)> {
        let rows =
            |v: &[[u64; 2]]| Value::List(v.iter().map(|r| Value::List(r.iter().map(|n| int(*n)).collect())).collect());
        vec![
            (
                "gap_spans",
                Value::List(self.gaps.iter().map(|r| Value::List(r.iter().map(|n| int(*n)).collect())).collect()),
            ),
            ("silences", rows(&self.silences)),
            ("stale", rows(&self.stale.iter().copied().chain(self.stale_now).collect::<Vec<_>>())),
            ("last_arrival_ns", int(self.last_ns)),
        ]
    }
}

impl InStats {
    fn on(&mut self, tid: u32, bytes: &[u8], latency: bool) {
        self.got += 1;
        self.max_size = self.max_size.max(bytes.len() as u64);
        match wire::verify(bytes) {
            Err(b) => {
                *self.bad.entry(b.name()).or_insert(0) += 1;
                if self.first_bad.is_empty() {
                    self.first_bad = format!("{} ({} bytes)", b.name(), bytes.len());
                }
            }
            Ok(h) => {
                if h.topic != tid {
                    self.wrong_topic += 1;
                }
                if h.flags & wire::REFUSED != 0 {
                    self.refused_seen += 1;
                }
                if let Some(t) = self.timeline.as_mut() {
                    t.arrived(now_ns().saturating_sub(h.stamp));
                    t.message(h.writer, self.last.get(&h.writer).copied().unwrap_or(0), &h);
                }
                let last = self.last.entry(h.writer).or_insert(0);
                if h.seq == *last {
                    self.dup += 1;
                } else if h.seq < *last {
                    self.back += 1;
                } else {
                    if *last > 0 {
                        self.gaps += h.seq - *last - 1;
                    }
                    *last = h.seq;
                }
                if h.flags & wire::FINAL != 0 {
                    self.finals.insert(h.writer, h.seq);
                }
                *self.sizes.entry(bytes.len() as u64).or_insert(0) += 1;
                if latency {
                    let phase = usize::from(h.flags & wire::PHASE2 != 0);
                    self.latency[phase].add(now_ns().saturating_sub(h.stamp));
                }
            }
        }
    }

    fn error(&mut self, e: String) {
        if is_crowded(&e) {
            self.crowded += 1;
        } else {
            self.errors += 1;
        }
        if self.first_error.is_empty() {
            self.first_error = e;
        }
    }
}

struct InPort {
    // None while its writer has no place for it: tried again.
    port: Option<BytesIn>,
    topic: String,
    options: Options,
    next_try: Instant,
    tid: u32,
    drain: bool,
    st: InStats,
}

impl InPort {
    fn new(c: &mut Component, d: &Value) -> Result<InPort, String> {
        let mut i = InPort {
            port: None,
            topic: str_of(d, "topic").to_string(),
            options: options(d),
            next_try: Instant::now(),
            tid: u64_of(d, "tid") as u32,
            drain: str_of(d, "mode") == "drain",
            st: InStats { timeline: bool_of(d, "timeline").then(Timeline::default), ..InStats::default() },
        };
        // Refused for want of a place is not fatal: tried again while it runs.
        match i.connect(c) {
            Err(e) if !is_crowded(&e) => Err(e),
            _ => Ok(i),
        }
    }

    fn connect(&mut self, c: &mut Component) -> Result<(), String> {
        match c.connect_in_bytes(&self.topic, wire::TYPE, self.options) {
            Ok(p) => {
                self.port = Some(p);
                Ok(())
            }
            Err(e) => {
                let e = e.to_string();
                self.refused(e.clone());
                self.next_try = Instant::now() + Duration::from_millis(50);
                Err(e)
            }
        }
    }

    fn refused(&mut self, e: String) {
        if is_crowded(&e) && !self.st.said_crowded {
            self.st.said_crowded = true;
            say(&format!("refused {} {e}", self.tid));
        }
        self.st.error(e);
    }

    // Reads what is new; whether something was.
    fn read(&mut self, c: &mut Component, latency: bool) -> bool {
        if self.port.is_none() && (Instant::now() < self.next_try || self.connect(c).is_err()) {
            return false;
        }
        let Some(port) = self.port.as_mut() else { return false };
        let tid = self.tid;
        let st = &mut self.st;
        let r = if self.drain {
            port.drain(|b, i| {
                st.said_lost += i.lost;
                st.on(tid, b, latency)
            })
            .map(|n| n > 0)
        } else {
            match port.take() {
                Ok(Some((b, _))) => {
                    st.on(tid, b, latency);
                    Ok(true)
                }
                Ok(None) => Ok(false),
                Err(e) => Err(e),
            }
        };
        match r {
            Ok(got) => got,
            Err(e) => {
                self.refused(e.to_string());
                false
            }
        }
    }

    fn summary(&self) -> Value {
        let st = &self.st;
        let mut fields = self.counts();
        if let Some(t) = &st.timeline {
            fields.extend(t.fields());
        }
        Value::obj(fields)
    }

    fn counts(&self) -> Vec<(&'static str, Value)> {
        let st = &self.st;
        let lat = |h: &Histogram| {
            Value::obj(vec![
                ("count", int(h.count())),
                ("p50_us", Value::Num(h.quantile(0.5) as f64 / 1e3)),
                ("p90_us", Value::Num(h.quantile(0.9) as f64 / 1e3)),
                ("p99_us", Value::Num(h.quantile(0.99) as f64 / 1e3)),
                ("p999_us", Value::Num(h.quantile(0.999) as f64 / 1e3)),
                ("max_us", Value::Num(h.max() as f64 / 1e3)),
            ])
        };
        vec![
            ("tid", int(u64::from(self.tid))),
            ("topic", text(self.topic.clone())),
            ("got", int(st.got)),
            ("gaps", int(st.gaps)),
            // What the core counted lost, and what the drains said of it (D-171).
            ("drain", Value::Bool(self.drain)),
            ("lost", int(self.port.as_ref().map_or(0, BytesIn::lost))),
            ("said_lost", int(st.said_lost)),
            ("dup", int(st.dup)),
            ("back", int(st.back)),
            ("bad", Value::Obj(st.bad.iter().map(|(k, v)| (k.to_string(), int(*v))).collect())),
            ("first_bad", text(st.first_bad.clone())),
            ("wrong_topic", int(st.wrong_topic)),
            ("refused_seen", int(st.refused_seen)),
            ("errors", int(st.errors)),
            ("crowded", int(st.crowded)),
            ("first_error", text(st.first_error.clone())),
            (
                "finals",
                Value::List(st.finals.iter().map(|(w, s)| Value::List(vec![int(u64::from(*w)), int(*s)])).collect()),
            ),
            ("writers", int(st.last.len() as u64)),
            ("max_size", int(st.max_size)),
            ("sizes", int(st.sizes.len() as u64)),
            ("latency", Value::List(st.latency.iter().map(lat).collect())),
        ]
    }
}

// The finals expected: (tid, writer) pairs.
fn expected(v: &Value) -> Vec<(u32, u32)> {
    v.as_list()
        .unwrap_or(&[])
        .iter()
        .filter_map(|p| match p.as_list() {
            Some([t, w]) => Some((jsonl::as_u64(t) as u32, jsonl::as_u64(w) as u32)),
            _ => None,
        })
        .collect()
}

// The finals not seen. An input that drains sees every writer's; one that takes the
// latest value sees the last of them only, so one of its topic's writers is enough.
fn missing(ins: &[InPort], want: &[(u32, u32)]) -> Vec<(u32, u32)> {
    let mut out = Vec::new();
    for i in ins {
        let wanted: Vec<u32> = want.iter().filter(|(t, _)| *t == i.tid).map(|(_, w)| *w).collect();
        let seen = |w: &u32| i.st.finals.contains_key(w);
        if i.drain || wanted.len() <= 1 {
            out.extend(wanted.iter().filter(|w| !seen(w)).map(|w| (i.tid, *w)));
        } else if !wanted.iter().any(seen) {
            out.extend(wanted.iter().map(|w| (i.tid, *w)));
        }
    }
    out
}

// What a pubsub writes about itself.
fn pubsub_summary(
    writer: u32,
    outs: &[OutPort],
    ins: &[InPort],
    probes: &[Value],
    missing: &[(u32, u32)],
) -> Vec<(&'static str, Value)> {
    vec![
        ("id", int(u64::from(writer))),
        ("outs", Value::List(outs.iter().map(OutPort::summary).collect())),
        ("ins", Value::List(ins.iter().map(InPort::summary).collect())),
        ("probes", Value::List(probes.to_vec())),
        (
            "missing_finals",
            Value::List(
                missing.iter().map(|(t, w)| Value::List(vec![int(u64::from(*t)), int(u64::from(*w))])).collect(),
            ),
        ),
    ]
}

// The probes of the limits of the outputs: what must be refused, cleanly.
fn probe(c: &mut Component, outs: &mut [OutPort], writer: u32, which: &[Value]) -> Vec<Value> {
    let mut found = Vec::new();
    for p in which.iter().filter_map(Value::as_str) {
        match p {
            "max_readers" => {
                let o = Options { max_readers: 70_000, ..Options::default().local() };
                let r = c.connect_out_bytes("/stress/probe_max_readers", wire::TYPE, o);
                found.push(Value::obj(vec![
                    ("probe", text(p)),
                    ("refused", Value::Bool(r.is_err())),
                    ("error", text(r.err().map(|e| e.to_string()).unwrap_or_default())),
                ]));
            }
            "too_large" => {
                for o in outs.iter_mut().filter(|o| o.fixed) {
                    let before = o.crom_seq;
                    let cap = o.port.capacity();
                    let mut errors = Vec::new();
                    let was = o.in_place;
                    for in_place in [false, true] {
                        o.in_place = in_place;
                        if let Err(e) = o.put(writer, cap + 1, wire::REFUSED) {
                            errors.push(e);
                        }
                    }
                    o.in_place = was;
                    // The next one good takes the next number: nothing was published.
                    let total = o.min.max(wire::MIN_TOTAL as u64) as usize;
                    let next = o.put(writer, total, 0);
                    if next.is_ok() {
                        o.seq += 1;
                        o.written += 1;
                    }
                    let next = next.unwrap_or(0);
                    o.crom_seq = next;
                    found.push(Value::obj(vec![
                        ("probe", text(p)),
                        ("tid", int(u64::from(o.tid))),
                        ("capacity", int(cap as u64)),
                        ("refused", int(errors.len() as u64)),
                        ("too_large", Value::Bool(errors.iter().all(|e| e.contains("does not fit")))),
                        ("errors", Value::List(errors.into_iter().map(text).collect())),
                        ("seq_before", int(before)),
                        ("seq_after", int(next)),
                    ]));
                }
            }
            "not_cdr" => {
                for o in outs.iter_mut() {
                    let r = o.port.set(b"\x00\x00\x00\x00 not CDR");
                    found.push(Value::obj(vec![
                        ("probe", text(p)),
                        ("tid", int(u64::from(o.tid))),
                        ("refused", Value::Bool(r.is_err())),
                        ("error", text(r.err().map(|e| e.to_string()).unwrap_or_default())),
                    ]));
                }
            }
            _ => {}
        }
    }
    found
}

fn pubsub(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let writer = u64_of(&a, "id") as u32;
    let latency = bool_of(&a, "latency");
    let mut c = component(str_of(&a, "name"))?;
    let mut outs = Vec::new();
    for d in list_of(&a, "outs") {
        let port = c.connect_out_bytes(str_of(d, "topic"), wire::TYPE, options(d)).map_err(|e| e.to_string())?;
        outs.push(OutPort {
            port,
            tid: u64_of(d, "tid") as u32,
            fixed: bool_of(d, "fixed"),
            in_place: bool_of(d, "in_place"),
            sizes: list_of(d, "sizes").iter().map(jsonl::as_u64).collect(),
            repeat: u64_of(d, "repeat").max(1),
            next: 0,
            min: u64_of(d, "min").max(wire::MIN_TOTAL as u64),
            max: u64_of(d, "max").max(wire::MIN_TOTAL as u64),
            seq: 0,
            crom_seq: 0,
            written: 0,
            errors: 0,
            first_error: String::new(),
            max_set_ns: 0,
            buffer: Vec::new(),
            every: u64_of(d, "every").max(1),
        });
    }
    let mut ins = Vec::new();
    for d in list_of(&a, "ins") {
        ins.push(InPort::new(&mut c, d)?);
    }
    let mut want = expected(a.get("expect").unwrap_or(&Value::Null));
    let mut probes = Vec::new();
    let phases: Vec<(f64, f64)> =
        list_of(&a, "phases").iter().map(|p| (f64_of(p, "rate"), f64_of(p, "secs"))).collect();
    let mut rate = f64_of(&a, "rate");
    let mut phase = 0usize;
    let mut phase_end: Option<Instant> = None;
    let mut writing = bool_of(&a, "go");
    let mut next_tick = Instant::now();
    let stats_every = Duration::from_millis(u64_of(&a, "stats_ms").max(200));
    let mut next_stats = Instant::now() + stats_every;
    let finish_for = Duration::from_secs_f64(f64_of(&a, "finish_secs").max(2.0));
    let mut finishing: Option<Instant> = None;
    let mut said_ready = false;
    let mut said_sizes = false;
    let mut late = 0u64;
    let mut phase_counts: Vec<(u64, f64)> = Vec::new();
    let mut phase_start = Instant::now();
    let mut phase_written = 0u64;
    let single_in = outs.is_empty() && ins.len() == 1;
    let mut rounds = 0u64;
    'main: loop {
        if w.too_old() {
            w.log.event("life_exceeded", vec![]);
            return Err("lived longer than its life".into());
        }
        while let Some(cmd) = w.control.poll() {
            let (word, rest) = cmd.split_once(' ').unwrap_or((cmd.as_str(), ""));
            match word {
                "go" => {
                    writing = true;
                    next_tick = Instant::now();
                    phase_start = Instant::now();
                    if let Some(&(r, s)) = phases.first() {
                        rate = r;
                        phase_end = Some(Instant::now() + Duration::from_secs_f64(s));
                    }
                }
                "finish" => {
                    writing = false;
                    for o in outs.iter_mut() {
                        o.write(writer, &mut w.rng, wire::FINAL);
                    }
                    if !rest.is_empty() {
                        want = expected(&jsonl::parse(rest).unwrap_or(Value::Null));
                    }
                    finishing = Some(Instant::now() + finish_for);
                }
                "status" => {
                    let v = Value::obj(vec![
                        ("readers", Value::List(outs.iter().map(|o| int(o.port.readers() as u64)).collect())),
                        ("written", Value::List(outs.iter().map(|o| int(o.written)).collect())),
                        ("got", Value::List(ins.iter().map(|i| int(i.st.got)).collect())),
                    ]);
                    say(&format!("status {}", v.line().trim_end()));
                }
                "sizes" => {
                    // Sizes to write from now on, then `sizes_done` again.
                    let sizes: Vec<u64> = jsonl::parse(rest)
                        .ok()
                        .and_then(|v| v.as_list().map(|l| l.iter().map(jsonl::as_u64).collect()))
                        .unwrap_or_default();
                    for o in outs.iter_mut() {
                        o.sizes = sizes.clone();
                        o.repeat = 1;
                        o.next = 0;
                    }
                    said_sizes = false;
                    writing = true;
                    next_tick = Instant::now();
                }
                "hold" => {
                    // The largest size again and again: what must not grow any more.
                    for o in outs.iter_mut().filter(|o| !o.sizes.is_empty()) {
                        let last = o.sizes[o.sizes.len() - 1];
                        o.sizes = vec![last];
                        o.repeat = u64::MAX / 2;
                        o.next = 0;
                    }
                    writing = true;
                }
                "probe" => {
                    probes = probe(&mut c, &mut outs, writer, list_of(&a, "probes"));
                    w.log.event("probes", vec![("probes", Value::List(probes.clone()))]);
                    say("probed");
                }
                "exit" => break 'main,
                _ => {}
            }
        }
        let mut busy = false;
        if writing {
            let now = Instant::now();
            if phase_end.is_some_and(|end| now >= end) {
                phase_counts.push((phase_written, phase_start.elapsed().as_secs_f64()));
                phase_written = 0;
                phase_start = now;
                phase += 1;
                match phases.get(phase) {
                    Some(&(r, s)) => {
                        rate = r;
                        next_tick = now;
                        phase_end = Some(now + Duration::from_secs_f64(s));
                    }
                    None => {
                        writing = false;
                        phase_end = None;
                        say("phases_done");
                    }
                }
            }
            let due = rate <= 0.0 || now >= next_tick;
            if writing && due {
                let flags = if phase > 0 { wire::PHASE2 } else { 0 };
                rounds += 1;
                for o in outs.iter_mut().filter(|o| !o.done() && rounds % o.every == 0) {
                    o.write(writer, &mut w.rng, flags);
                }
                phase_written += 1;
                busy = true;
                if rate > 0.0 {
                    next_tick += Duration::from_secs_f64(1.0 / rate);
                    // Far behind: counted, and the pace taken again from now.
                    if now > next_tick + Duration::from_millis(100) {
                        late += 1;
                        next_tick = now;
                    }
                }
            }
            if !said_sizes
                && !outs.is_empty()
                && outs.iter().all(|o| o.sizes.is_empty() || o.done())
                && outs.iter().any(|o| o.done())
            {
                said_sizes = true;
                writing = false;
                probes = probe(&mut c, &mut outs, writer, list_of(&a, "probes"));
                w.log.event("probes", vec![("probes", Value::List(probes.clone()))]);
                say("sizes_done");
            }
        }
        for i in ins.iter_mut() {
            busy |= i.read(&mut c, latency);
        }
        if !said_ready && ins.iter().all(|i| i.st.got > 0) {
            said_ready = true;
            say("ready");
        }
        if let Some(deadline) = finishing {
            let miss = missing(&ins, &want);
            if miss.is_empty() || Instant::now() >= deadline {
                w.log.event("summary", pubsub_summary(writer, &outs, &ins, &probes, &miss));
                finishing = None;
                say("done");
            }
        }
        if Instant::now() >= next_stats {
            next_stats += stats_every;
            let got: u64 = ins.iter().map(|i| i.st.got).sum();
            let written: u64 = outs.iter().map(|o| o.written).sum();
            w.log.event("stats", vec![("got", int(got)), ("written", int(written))]);
        }
        if !busy {
            if writing && rate > 0.0 {
                let left = next_tick.saturating_duration_since(Instant::now());
                if left > Duration::from_micros(300) {
                    std::thread::sleep(left - Duration::from_micros(200));
                } else {
                    std::thread::yield_now();
                }
            } else if single_in {
                match ins[0].port.as_mut().map(|p| p.wait(Duration::from_millis(5))) {
                    Some(Ok(_)) => {}
                    Some(Err(e)) => {
                        ins[0].st.error(e.to_string());
                        std::thread::sleep(Duration::from_millis(1));
                    }
                    None => std::thread::sleep(Duration::from_millis(1)),
                }
            } else {
                std::thread::sleep(Duration::from_micros(300));
            }
        }
    }
    if phase_written > 0 {
        phase_counts.push((phase_written, phase_start.elapsed().as_secs_f64()));
    }
    let miss = missing(&ins, &want);
    let mut fields = pubsub_summary(writer, &outs, &ins, &probes, &miss);
    fields.push(("late", int(late)));
    fields.push((
        "phases",
        Value::List(
            phase_counts.iter().map(|(n, s)| Value::obj(vec![("rounds", int(*n)), ("secs", Value::Num(*s))])).collect(),
        ),
    ));
    w.log.event("final", fields);
    Ok(())
}

// Waits for `exit`, answering `status` with `status`.
pub(crate) fn until_exit(w: &mut Worker, status: impl Fn() -> Value) -> Result<(), String> {
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        match w.control.wait(Duration::from_millis(100)).as_deref() {
            Some("exit") => return Ok(()),
            Some("status") => say(&format!("status {}", status().line().trim_end())),
            _ => {}
        }
    }
}

fn server(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let mut c = component(str_of(&a, "name"))?;
    let mut servers = Vec::new();
    for name in list_of(&a, "services").iter().filter_map(Value::as_str) {
        let o = options(&a);
        servers.push(c.serve_with::<AddTwoInts>(name, o).map_err(|e| e.to_string())?);
    }
    let mut served = vec![0u64; servers.len()];
    let (mut errors, mut first_error) = (0u64, String::new());
    // Per client id: the highest number asked, how often out of order, how many.
    let mut order: HashMap<i64, (i64, u64, u64)> = HashMap::new();
    say("ready");
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        match w.control.poll().as_deref() {
            Some("exit") => break,
            Some("status") => {
                say(&format!("status {}", Value::List(served.iter().map(|n| int(*n)).collect()).line().trim_end()))
            }
            _ => {}
        }
        let mut any = 0;
        for (i, s) in servers.iter_mut().enumerate() {
            let order = &mut order;
            let answer = |r: &AddTwoIntsRequest| {
                // Per client, the numbers it asks with: a skipped or repeated one is told.
                let e = order.entry(r.a >> 32).or_insert((0i64, 0u64, 0u64));
                let n = r.a & 0xffff_ffff;
                if n != e.0 + 1 {
                    e.1 += 1;
                }
                e.0 = e.0.max(n);
                e.2 += 1;
                AddTwoIntsResponse { sum: r.a.wrapping_add(r.b) }
            };
            match s.serve(answer) {
                Ok(n) => {
                    served[i] += n as u64;
                    any += n;
                }
                Err(e) => {
                    errors += 1;
                    if first_error.is_empty() {
                        first_error = e.to_string();
                    }
                }
            }
        }
        if any == 0 {
            if servers.len() == 1 {
                let _ = servers[0].wait(Duration::from_millis(5));
            } else {
                std::thread::sleep(Duration::from_micros(200));
            }
        }
    }
    w.log.event(
        "final",
        vec![
            ("served", Value::List(served.iter().map(|n| int(*n)).collect())),
            // Requests overwritten before they were taken, each told to its client (D-171).
            ("lost", int(servers.iter().map(|s| s.lost()).sum())),
            ("clients", int(order.len() as u64)),
            (
                "out_of_order",
                Value::List(
                    order
                        .iter()
                        .filter(|(_, e)| e.1 > 0)
                        .map(|(c, e)| Value::List(vec![int(*c as u64), int(e.1), int(e.0 as u64), int(e.2)]))
                        .collect(),
                ),
            ),
            ("errors", int(errors)),
            ("first_error", text(first_error)),
        ],
    );
    Ok(())
}

struct Asker {
    client: crom::Client<AddTwoInts>,
    id: u64,
    sent: u64,
    inflight: HashMap<u64, (i64, Instant)>,
    answered: u64,
    wrong: u64,
    unexpected: u64,
    lost: u64,
    // Calls it was told were lost (D-171), and of them the requests its server lost.
    told: u64,
    told_requests: u64,
    last_progress: Instant,
}

fn client(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let mut c = component(str_of(&a, "name"))?;
    let per = u64_of(&a, "clients").max(1);
    let requests = u64_of(&a, "requests");
    let window = u64_of(&a, "window").max(1) as usize;
    let stall = Duration::from_secs(u64_of(&a, "stall_secs").max(5));
    let base = u64_of(&a, "id");
    let mut askers = Vec::new();
    for name in list_of(&a, "services").iter().filter_map(Value::as_str) {
        for _ in 0..per {
            let o = Options { history: window as u32 + 4, ..Options::default().local() };
            let client = c.client_with::<AddTwoInts>(name, o).map_err(|e| e.to_string())?;
            let id = base + askers.len() as u64;
            askers.push(Asker {
                client,
                id,
                sent: 0,
                inflight: HashMap::new(),
                answered: 0,
                wrong: 0,
                unexpected: 0,
                lost: 0,
                told: 0,
                told_requests: 0,
                last_progress: Instant::now(),
            });
        }
    }
    let deadline = Instant::now() + Duration::from_secs(20);
    for k in askers.iter_mut() {
        if !k.client.server_ready() {
            let base = Instant::now();
            while !k.client.server_ready() {
                if Instant::now() > deadline {
                    return Err(format!("no server for {} in {:?}", k.client.name(), base.elapsed()));
                }
                std::thread::sleep(Duration::from_millis(10));
            }
        }
    }
    say("ready");
    // Waits for `go`.
    loop {
        if w.too_old() {
            return Err("never told to go".into());
        }
        match w.control.wait(Duration::from_millis(100)).as_deref() {
            Some("go") => break,
            Some("exit") => return Ok(()),
            _ => {}
        }
    }
    let mut latency = Histogram::default();
    let (mut errors, mut first_error) = (0u64, String::new());
    for k in askers.iter_mut() {
        k.last_progress = Instant::now();
    }
    loop {
        if w.too_old() {
            return Err("lived longer than its life".into());
        }
        if let Some("exit") = w.control.poll().as_deref() {
            break;
        }
        let mut busy = false;
        let mut pending = false;
        for k in askers.iter_mut() {
            if k.answered + k.lost >= requests {
                continue;
            }
            pending = true;
            while k.inflight.len() < window && k.sent < requests {
                let b = (w.rng.next_u64() >> 33) as i64;
                let req = AddTwoIntsRequest { a: ((k.id as i64) << 32) | (k.sent as i64 + 1), b };
                match k.client.call(&req) {
                    Ok(seq) => {
                        k.inflight.insert(seq, (req.a.wrapping_add(b), Instant::now()));
                        k.sent += 1;
                        busy = true;
                    }
                    Err(e) => {
                        errors += 1;
                        if first_error.is_empty() {
                            first_error = e.to_string();
                        }
                        break;
                    }
                }
            }
            loop {
                match k.client.take() {
                    Ok(Some((seq, r))) => {
                        busy = true;
                        match k.inflight.remove(&seq) {
                            Some((sum, at)) => {
                                latency.add(at.elapsed().as_nanos() as u64);
                                k.answered += 1;
                                k.last_progress = Instant::now();
                                if r.sum != sum {
                                    k.wrong += 1;
                                }
                            }
                            None => k.unexpected += 1,
                        }
                    }
                    Ok(None) => break,
                    Err(e) => {
                        if let crom::Error::Lost { count, cause, .. } = &e {
                            k.told += count;
                            k.told_requests += if *cause == crom::Loss::ByServer { *count } else { 0 };
                        }
                        errors += 1;
                        if first_error.is_empty() {
                            first_error = e.to_string();
                        }
                        break;
                    }
                }
            }
            if !k.inflight.is_empty() && k.last_progress.elapsed() > stall {
                // What has not come in this long is lost.
                // What has not come is lost, and what was not sent will not be.
                k.lost += k.inflight.len() as u64 + (requests - k.sent);
                k.inflight.clear();
            }
        }
        if !pending {
            break;
        }
        if !busy {
            std::thread::sleep(Duration::from_micros(200));
        }
    }
    let sum = |f: fn(&Asker) -> u64| askers.iter().map(f).sum::<u64>();
    let lost: Vec<Value> = askers
        .iter()
        .filter(|k| k.lost > 0)
        .map(|k| {
            Value::obj(vec![
                ("service", text(k.client.name())),
                ("id", int(k.id)),
                ("answered", int(k.answered)),
                ("lost", int(k.lost)),
            ])
        })
        .collect();
    let fields = vec![
        ("clients", int(askers.len() as u64)),
        ("requests", int(requests * askers.len() as u64)),
        ("sent", int(sum(|k| k.sent))),
        ("answered", int(sum(|k| k.answered))),
        ("wrong", int(sum(|k| k.wrong))),
        ("unexpected", int(sum(|k| k.unexpected))),
        ("lost", int(sum(|k| k.lost))),
        ("lost_by", Value::List(lost)),
        // What it was told lost, and what the core counted (D-171).
        ("told", int(sum(|k| k.told))),
        ("told_requests", int(sum(|k| k.told_requests))),
        ("core_lost", int(sum(|k| k.client.lost()))),
        ("errors", int(errors)),
        ("first_error", text(first_error)),
        ("p50_us", Value::Num(latency.quantile(0.5) as f64 / 1e3)),
        ("p99_us", Value::Num(latency.quantile(0.99) as f64 / 1e3)),
        ("max_us", Value::Num(latency.max() as f64 / 1e3)),
    ];
    w.log.event("summary", fields);
    say("done");
    until_exit(w, || Value::Null)
}

// Opens topics until the system says no, then shows it still works and can open again.
fn hog(w: &mut Worker) -> Result<(), String> {
    let a = w.args.clone();
    let most = u64_of(&a, "most").max(1);
    let d = a.get("port").cloned().unwrap_or(Value::Null);
    let total = u64_of(&d, "size").max(wire::MIN_TOTAL as u64) as usize;
    let mut c = match component(str_of(&a, "name")) {
        Ok(c) => c,
        Err(e) => {
            // Refused before anything: still an error, not a crash.
            w.log.event("summary", vec![("component_error", text(e)), ("opened", int(0))]);
            say("ready");
            return until_exit(w, || Value::Null);
        }
    };
    // The descriptors it holds, once the discoverer is done with what changed: what its ports
    // keep, not what is held a moment (a sample at any moment also counts those).
    let base = c.domain().shm_dir().to_path_buf();
    let unsettled = std::cell::Cell::new(0u64);
    let held = || {
        unsettled.set(unsettled.get() + u64::from(!crom_shm::discoverer::settle(&base, Duration::from_secs(10))));
        std::fs::read_dir("/proc/self/fd").map(|d| d.count() as u64).unwrap_or(0)
    };
    // What each port took when it opened, and what a refused one kept (it must keep nothing).
    let (mut out_costs, mut in_costs, mut kept_by_refused) = (Vec::new(), Vec::new(), 0u64);
    // Free descriptors, of outputs [0] and inputs [1]: the fewest an open succeeded with, the
    // most one was refused with (what the discoverer holds a moment makes them overlap).
    let limit = u64_of(&a, "nofile");
    let (mut least_ok, mut most_refused) = ([u64::MAX; 2], [0u64; 2]);
    let mut outs = Vec::new();
    let mut ins = Vec::new();
    let mut first_error = String::new();
    let prefix = match str_of(&a, "prefix") {
        "" => "/stress/hog",
        p => p,
    };
    let mut before = held();
    for i in 0..most {
        let topic = format!("{prefix}/t{i}");
        match c.connect_out_bytes(&topic, wire::TYPE, options(&d)) {
            Ok(p) => {
                outs.push(p);
                let after = held();
                least_ok[0] = least_ok[0].min(limit.saturating_sub(before));
                out_costs.push(after.saturating_sub(before));
                before = after;
            }
            Err(e) => {
                let after = held();
                most_refused[0] = most_refused[0].max(limit.saturating_sub(before));
                kept_by_refused += after.saturating_sub(before);
                first_error = e.to_string();
                break;
            }
        }
        if bool_of(&a, "readers") {
            match c.connect_in_bytes(&topic, wire::TYPE, options(&d)) {
                Ok(p) => {
                    ins.push(p);
                    let after = held();
                    least_ok[1] = least_ok[1].min(limit.saturating_sub(before));
                    in_costs.push(after.saturating_sub(before));
                    before = after;
                }
                Err(e) => {
                    let after = held();
                    most_refused[1] = most_refused[1].max(limit.saturating_sub(before));
                    kept_by_refused += after.saturating_sub(before);
                    first_error = e.to_string();
                    break;
                }
            }
        }
    }
    let opened = outs.len() as u64;
    // Writes once on every one; what fails is counted.
    let (mut written, mut write_errors, mut first_write_error) = (0u64, 0u64, String::new());
    for (i, o) in outs.iter_mut().enumerate() {
        let m = wire::message(total, &Head { writer: 1, topic: i as u32, flags: 0, seq: 1, stamp: now_ns() });
        match o.set(&m) {
            Ok(_) => written += 1,
            Err(e) => {
                write_errors += 1;
                if first_write_error.is_empty() {
                    first_write_error = e.to_string();
                }
            }
        }
    }
    let mut read_ok = 0u64;
    let mut read_bad = 0u64;
    for i in ins.iter_mut() {
        if let Ok(Some((b, _))) = i.take() {
            if wire::verify(b).is_ok() {
                read_ok += 1;
            } else {
                read_bad += 1;
            }
        }
    }
    // Some given back: what they took when they opened is free again, at once.
    let back = outs.len().min(8);
    let back_ins = ins.len().min(back);
    let took: u64 =
        out_costs[outs.len() - back..].iter().sum::<u64>() + in_costs[ins.len() - back_ins..].iter().sum::<u64>();
    let full = held();
    outs.truncate(outs.len() - back);
    ins.truncate(ins.len() - back_ins);
    let freed = full.saturating_sub(held());
    // Opened again: each as a first one, or refused at the limit keeping nothing.
    let mut reopened = 0u64;
    let (mut reopen_error, mut reopen_costs) = (String::new(), Vec::new());
    let mut before = held();
    for i in 0..back {
        match c.connect_out_bytes(&format!("{prefix}/again{i}"), wire::TYPE, options(&d)) {
            Ok(p) => {
                reopened += 1;
                outs.push(p);
                let after = held();
                least_ok[0] = least_ok[0].min(limit.saturating_sub(before));
                reopen_costs.push(after.saturating_sub(before));
                before = after;
            }
            Err(e) => {
                let after = held();
                most_refused[0] = most_refused[0].max(limit.saturating_sub(before));
                kept_by_refused += after.saturating_sub(before);
                reopen_error = e.to_string();
                break;
            }
        }
    }
    let first_cost = out_costs.first().copied().unwrap_or(0);
    w.log.event(
        "summary",
        vec![
            ("opened", int(opened)),
            ("limit_hit", Value::Bool(!first_error.is_empty())),
            ("first_error", text(first_error)),
            ("written", int(written)),
            ("write_errors", int(write_errors)),
            ("first_write_error", text(first_write_error)),
            ("read_ok", int(read_ok)),
            ("read_bad", int(read_bad)),
            ("given_back", int(back as u64)),
            ("took", int(took)),
            ("freed", int(freed)),
            ("reopened", int(reopened)),
            ("reopen_error", text(reopen_error)),
            ("reopen_cost_differs", Value::Bool(reopen_costs.iter().any(|&k| k != first_cost))),
            ("kept_by_refused", int(kept_by_refused)),
            ("least_free_ok", text(format!("{least_ok:?}"))),
            ("most_free_refused", text(format!("{most_refused:?}"))),
            ("unsettled", int(unsettled.get())),
        ],
    );
    say("ready");
    until_exit(w, || Value::Null)
}
