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

//! Real time under load: a real-time chain with peers while stress-ng saturates CPU, memory
//! and I/O, judged against cyclictest under the same load and pinning; ordinary cycles under
//! the same load; a real-time chain while other processes of its domain die, are born again
//! and publish at a high rate.
//!
//! The worker `rt_cycler` is a chain of two components (sense, act) run by `crom::run`. It
//! stamps every cycle itself and keeps what CROM said of it; at its end it rebuilds CROM's
//! drift-free schedule from its own stamps and compares, cycle by cycle, which ones were
//! late.

use crate::check::{judge_reads, judge_writes, reads};
use crate::fleet::Scn;
use crate::jsonl::{self, as_u64, bool_of, f64_of, int, list_of, str_of, text, u64_of, Log, Value};
use crate::scale::{pairs, port};
use crate::wire::{self, Head, Histogram};
use crom::{BytesIn, BytesOut, Chain, Component, Ctx, Options, Realtime, Schedule};
use std::io::{BufRead, Write};
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

/// The worker roles of this module.
pub const ROLES: &[&str] = &["rt_cycler", "rt_bare"];

// Where a start or an end stamp of ours and CROM's may differ and both be right.
const BAND_NS: u64 = 30_000;
// Ordinary cycles under load: at most this share late, never a gap longer than this.
const NONRT_MOST_LATE: f64 = 0.02;
const NONRT_LONGEST_GAP_MS: u64 = 100;
// At most this many processors loaded, and this much memory stressed per vm worker.
const MOST_LOAD_CPUS: usize = 8;

fn secs(s: f64) -> Duration {
    Duration::from_secs_f64(s)
}

fn now_ns() -> u64 {
    crom::monotonic_now_ns()
}

fn say(line: &str) {
    let mut out = std::io::stdout().lock();
    let _ = writeln!(out, "{line}");
    let _ = out.flush();
}

fn us(ns: u64) -> Value {
    Value::Num(ns as f64 / 1e3)
}

// ---------------------------------------------------------------------------------------
// The worker.

/// Runs a worker of this module; its exit code.
pub fn worker(role: &str, args: &str) -> i32 {
    let args = match jsonl::parse(args) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("crom_stress worker: bad arguments: {e}");
            return 2;
        }
    };
    let mut log = match Log::create(Path::new(str_of(&args, "log"))) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("crom_stress worker: cannot create its log: {e}");
            return 2;
        }
    };
    log.event("start", vec![("role", text(role)), ("pid", int(u64::from(std::process::id())))]);
    let ran = if role == "rt_bare" { bare(&args, &mut log) } else { cycler(&args, &mut log) };
    match ran {
        Ok(()) => {
            log.event("exit", vec![]);
            0
        }
        Err(e) => {
            log.event("fatal", vec![("error", text(e.clone()))]);
            say(&format!("fatal {e}"));
            3
        }
    }
}

// What the threads of a cycler share without a lock.
#[derive(Default)]
struct Flags {
    stop: AtomicBool,
    exit: AtomicBool,
    over: AtomicBool,
    cycles: AtomicU64,
    got: AtomicU64,
    written: AtomicU64,
    // The finals expected, given with `finish` (never touched by the chain).
    expect: Mutex<String>,
}

// Reads the commands of the orchestrator; the end of stdin is `exit`.
fn control(flags: Arc<Flags>) -> Result<crom::Worker, String> {
    crom::Worker::spawn("rt_control", move |_| {
        for line in std::io::stdin().lock().lines() {
            let Ok(l) = line else { break };
            let (word, rest) = l.split_once(' ').unwrap_or((l.as_str(), ""));
            match word {
                "finish" => {
                    *flags.expect.lock().unwrap_or_else(PoisonError::into_inner) = rest.to_string();
                    flags.stop.store(true, Ordering::SeqCst);
                }
                "status" => {
                    let v = Value::obj(vec![
                        ("cycles", int(flags.cycles.load(Ordering::Relaxed))),
                        ("got", int(flags.got.load(Ordering::Relaxed))),
                        ("written", int(flags.written.load(Ordering::Relaxed))),
                    ]);
                    say(&format!("status {}", v.line().trim_end()));
                }
                "exit" => break,
                _ => {}
            }
        }
        flags.exit.store(true, Ordering::SeqCst);
        flags.stop.store(true, Ordering::SeqCst);
    })
    .map_err(|e| e.to_string())
}

// Says `ready` once cycles run and data came in; stops the chain past its life.
fn watcher(flags: Arc<Flags>, life: Duration) -> Result<crom::Worker, String> {
    crom::Worker::spawn("rt_watcher", move |stop| {
        let start = Instant::now();
        let mut ready = false;
        while !flags.over.load(Ordering::SeqCst) && !stop.stopped() {
            if !ready && flags.cycles.load(Ordering::Relaxed) >= 10 && flags.got.load(Ordering::Relaxed) > 0 {
                ready = true;
                say("ready");
            }
            if start.elapsed() > life {
                flags.stop.store(true, Ordering::SeqCst);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    })
    .map_err(|e| e.to_string())
}

const WRITERS: usize = 64;
const BAD: [&str; 5] = ["short", "prefix", "length", "magic", "checksum"];

// What the chain read, without allocating: writers come one after another (a ring).
struct InTrack {
    tid: u32,
    got: u64,
    gaps: u64,
    dup: u64,
    back: u64,
    bad: [u64; 5],
    first_bad: &'static str,
    wrong_topic: u64,
    refused_seen: u64,
    errors: u64,
    first_error: Option<String>,
    // (writer, last seq, final seq or 0)
    writers: [(u32, u64, u64); WRITERS],
    known: usize,
    max_size: u64,
    age: Histogram,
}

impl InTrack {
    fn new(tid: u32) -> Self {
        InTrack {
            tid,
            got: 0,
            gaps: 0,
            dup: 0,
            back: 0,
            bad: [0; 5],
            first_bad: "",
            wrong_topic: 0,
            refused_seen: 0,
            errors: 0,
            first_error: None,
            writers: [(0, 0, 0); WRITERS],
            known: 0,
            max_size: 0,
            age: Histogram::default(),
        }
    }

    fn on(&mut self, bytes: &[u8], now: u64) {
        self.got += 1;
        self.max_size = self.max_size.max(bytes.len() as u64);
        let h = match wire::verify(bytes) {
            Ok(h) => h,
            Err(b) => {
                if let Some(i) = BAD.iter().position(|n| *n == b.name()) {
                    self.bad[i] += 1;
                }
                if self.first_bad.is_empty() {
                    self.first_bad = b.name();
                }
                return;
            }
        };
        if h.topic != self.tid {
            self.wrong_topic += 1;
        }
        if h.flags & wire::REFUSED != 0 {
            self.refused_seen += 1;
        }
        let used = self.known.min(WRITERS);
        let at = match self.writers[..used].iter().position(|w| w.0 == h.writer) {
            Some(at) => at,
            None => {
                let at = self.known % WRITERS;
                self.writers[at] = (h.writer, 0, 0);
                self.known += 1;
                at
            }
        };
        let w = &mut self.writers[at];
        if h.seq == w.1 {
            self.dup += 1;
        } else if h.seq < w.1 {
            self.back += 1;
        } else {
            if w.1 > 0 {
                self.gaps += h.seq - w.1 - 1;
            }
            w.1 = h.seq;
        }
        if h.flags & wire::FINAL != 0 {
            w.2 = h.seq;
        }
        self.age.add(now.saturating_sub(h.stamp));
    }

    fn finals(&self) -> impl Iterator<Item = (u32, u64)> + '_ {
        self.writers[..self.known.min(WRITERS)].iter().filter(|w| w.2 > 0).map(|w| (w.0, w.2))
    }

    fn summary(&self, topic: &str) -> Value {
        Value::obj(vec![
            ("tid", int(u64::from(self.tid))),
            ("topic", text(topic)),
            ("got", int(self.got)),
            ("gaps", int(self.gaps)),
            ("dup", int(self.dup)),
            ("back", int(self.back)),
            ("bad", Value::Obj(BAD.iter().zip(self.bad).map(|(n, c)| (n.to_string(), int(c))).collect())),
            ("first_bad", text(self.first_bad)),
            ("wrong_topic", int(self.wrong_topic)),
            ("refused_seen", int(self.refused_seen)),
            ("errors", int(self.errors)),
            ("crowded", int(0)),
            ("first_error", text(self.first_error.clone().unwrap_or_default())),
            ("finals", Value::List(self.finals().map(|(w, s)| Value::List(vec![int(u64::from(w)), int(s)])).collect())),
            ("writers", int(self.known as u64)),
            ("max_size", int(self.max_size)),
            ("age_p50_us", us(self.age.quantile(0.5))),
            ("age_p99_us", us(self.age.quantile(0.99))),
            ("age_max_us", us(self.age.max())),
        ])
    }
}

// One cycle as the chain saw it.
#[derive(Clone, Copy, Default)]
struct Sample {
    start: u64,
    end: u64,
    crom_late: u64,
    // The start of the second step, and CROM's lateness of it (0, 0: not known).
    act_start: u64,
    act_late: u64,
    // Its step asked for it to be the last.
    last: bool,
    // CROM's counts of the whole chain before this cycle.
    misses_before: u64,
    skipped_before: u64,
    cpu: u32,
}

// What the two stages of the chain share; only the chain's thread takes the lock while it
// runs, so it is never contended.
struct State {
    samples: Vec<Sample>,
    most: usize,
    input: InTrack,
    out_seq: u64,
    written: u64,
    out_errors: u64,
    first_out_error: Option<String>,
    max_set_ns: u64,
    stopping: bool,
    work_ns: u64,
    sink: u64,
    // Inputs of elastic writers read in the cycle (D-177): per input, samples read, busy
    // reads, errors, the first error and its longest read.
    elastic: Vec<Elastic>,
}

#[derive(Default)]
struct Elastic {
    topic: String,
    got: u64,
    busy: u64,
    errors: u64,
    first_error: Option<String>,
    max_read_ns: u64,
}

impl Elastic {
    fn on(&mut self, input: &mut BytesIn) {
        let t = Instant::now();
        let read = input.latest().map(|got| got.is_some());
        self.max_read_ns = self.max_read_ns.max(u64::try_from(t.elapsed().as_nanos()).unwrap_or(u64::MAX));
        match read {
            Ok(true) => self.got += 1,
            Ok(false) => {}
            Err(e) => {
                self.errors += 1;
                self.first_error.get_or_insert_with(|| e.to_string());
            }
        }
        self.busy = input.busy();
    }

    fn summary(&self) -> Value {
        Value::obj(vec![
            ("topic", text(self.topic.clone())),
            ("got", int(self.got)),
            ("busy", int(self.busy)),
            ("errors", int(self.errors)),
            ("first_error", text(self.first_error.clone().unwrap_or_default())),
            ("max_read_us", us(self.max_read_ns)),
        ])
    }
}

// Burns `ns` of processor from `from`: the work of a cycle.
fn work(from: u64, ns: u64, sink: &mut u64) {
    let mut x = *sink | 1;
    while now_ns().saturating_sub(from) < ns {
        for _ in 0..64 {
            x = wire::splitmix(x);
        }
    }
    *sink = x;
}

fn cycler(a: &Value, log: &mut Log) -> Result<(), String> {
    let name = str_of(a, "name").to_string();
    let hz = f64_of(a, "hz");
    if !(1.0..=20_000.0).contains(&hz) {
        return Err(format!("rate {hz} Hz not understood"));
    }
    let period = Duration::from_nanos((1e9 / hz).round() as u64);
    let rt = bool_of(a, "rt");
    let cpu = a.get("cpu").map(as_u64).map(|c| c as usize);
    let id = u64_of(a, "id") as u32;
    let size = (u64_of(a, "size") as usize).max(wire::MIN_TOTAL);
    let work_ns = u64_of(a, "work_us") * 1000;
    let most = u64_of(a, "most_cycles").max(100) as usize;
    let life = Duration::from_secs(u64_of(a, "life").max(5));
    let (in_d, out_d) = (a.get("in").cloned().unwrap_or(Value::Null), a.get("out").cloned().unwrap_or(Value::Null));
    let (in_topic, in_tid) = (str_of(&in_d, "topic").to_string(), u64_of(&in_d, "tid") as u32);
    let (out_topic, out_tid) = (str_of(&out_d, "topic").to_string(), u64_of(&out_d, "tid") as u32);
    let domain = crom::Domain::from_env().map_err(|e| e.to_string())?;
    let build = |n: String| Component::builder(&n).domain(domain.clone()).build().map_err(|e| e.to_string());
    let mut sense = build(format!("{name}_sense"))?;
    let mut act = build(format!("{name}_act"))?;
    let options = Options { fixed: true, ..Options::with_capacity(size.max(512)).local() };
    let input: BytesIn = sense.connect_in_bytes(&in_topic, wire::TYPE, options).map_err(|e| e.to_string())?;
    let output: BytesOut = act.connect_out_bytes(&out_topic, wire::TYPE, options).map_err(|e| e.to_string())?;
    // Two topics of elastic writers, if asked (one like /tf, one that grows like the gateway's
    // writers): a third stage reads them in the same real-time cycle, bounded (D-177).
    let elastic_topics = list_of(a, "elastic").iter().filter_map(Value::as_str).map(str::to_string).collect::<Vec<_>>();
    let watch = match elastic_topics.as_slice() {
        [] => None,
        [tf, grows] => {
            let mut c = build(format!("{name}_watch"))?;
            let mut open = |t: &str| c.connect_in_bytes(t, wire::TYPE, Options::default()).map_err(|e| e.to_string());
            let ins = (open(tf)?, open(grows)?);
            Some((c, ins))
        }
        other => return Err(format!("two elastic topics, not {}", other.len())),
    };
    let (watch_component, watch_ins) = match watch {
        Some((c, ins)) => (Some(c), Some(ins)),
        None => (None, None),
    };
    // Made before the chain runs, and locked with the rest of the process when it enters
    // real time: nothing allocates inside a cycle.
    let mut samples = vec![Sample::default(); most];
    samples.clear();
    let state = State {
        samples,
        most,
        input: InTrack::new(in_tid),
        out_seq: 0,
        written: 0,
        out_errors: 0,
        first_out_error: None,
        max_set_ns: 0,
        stopping: false,
        work_ns,
        sink: 0,
        elastic: elastic_topics.iter().map(|t| Elastic { topic: t.clone(), ..Elastic::default() }).collect(),
    };
    let state = Arc::new(Mutex::new(state));
    let flags = Arc::new(Flags::default());
    // Blocked reading stdin until the end: never joined, it ends with the process.
    std::mem::forget(control(flags.clone())?);
    let _watcher = watcher(flags.clone(), life)?;
    let mut schedule = Schedule::every(period).realtime(if rt { Realtime::Required } else { Realtime::Off });
    if let Some(c) = cpu {
        schedule = schedule.cpu(c);
    }
    let mut chain = Chain::new(&name, schedule);
    let (s1, f1) = (state.clone(), flags.clone());
    chain
        .add(&sense, input, move |ctx: &Ctx<'_>, input: &mut BytesIn| {
            let start = now_ns();
            let mut s = s1.lock().unwrap_or_else(PoisonError::into_inner);
            if s.samples.len() < s.most {
                let cpu = crom::rt::current_cpu().map_or(u32::MAX, |c| c as u32);
                s.samples.push(Sample {
                    start,
                    end: 0,
                    crom_late: u64::try_from(ctx.late().as_nanos()).unwrap_or(u64::MAX),
                    act_start: 0,
                    act_late: 0,
                    last: false,
                    misses_before: ctx.deadline_misses(),
                    skipped_before: ctx.skipped(),
                    cpu,
                });
            }
            if f1.stop.load(Ordering::Relaxed) || s.samples.len() >= s.most {
                s.stopping = true;
            }
            match input.take() {
                Ok(Some((bytes, _))) => s.input.on(bytes, now_ns()),
                Ok(None) => {}
                Err(e) => {
                    s.input.errors += 1;
                    if s.input.first_error.is_none() {
                        s.input.first_error = Some(e.to_string());
                    }
                }
            }
            let (half, mut sink) = (s.work_ns / 2, s.sink);
            work(start, half, &mut sink);
            s.sink = sink;
            f1.got.store(s.input.got, Ordering::Relaxed);
            Ok(())
        })
        .map_err(|e| e.to_string())?
        .cycle("rt");
    let (s2, f2) = (state.clone(), flags.clone());
    chain
        .add(&act, output, move |ctx: &Ctx<'_>, output: &mut BytesOut| {
            let from = now_ns();
            let mut s = s2.lock().unwrap_or_else(PoisonError::into_inner);
            let (half, mut sink) = (s.work_ns - s.work_ns / 2, s.sink);
            work(from, half, &mut sink);
            s.sink = sink;
            let last = s.stopping;
            let head = Head {
                writer: id,
                topic: out_tid,
                flags: if last { wire::FINAL } else { 0 },
                seq: s.out_seq + 1,
                stamp: now_ns(),
            };
            let t = Instant::now();
            let r = output.set_with(|buf| Ok(if buf.len() >= size { wire::encode(buf, size, &head) } else { size }));
            s.max_set_ns = s.max_set_ns.max(u64::try_from(t.elapsed().as_nanos()).unwrap_or(u64::MAX));
            match r {
                Ok(_) => {
                    s.out_seq += 1;
                    s.written += 1;
                }
                Err(e) => {
                    s.out_errors += 1;
                    if s.first_out_error.is_none() {
                        s.first_out_error = Some(e.to_string());
                    }
                }
            }
            if last {
                ctx.stop();
            }
            let end = now_ns();
            if let Some(x) = s.samples.last_mut().filter(|x| x.end == 0) {
                x.end = end;
                x.act_start = from;
                x.act_late = u64::try_from(ctx.late().as_nanos()).unwrap_or(u64::MAX);
                x.last = last;
            }
            f2.cycles.store(s.samples.len() as u64, Ordering::Relaxed);
            f2.written.store(s.written, Ordering::Relaxed);
            Ok(())
        })
        .map_err(|e| e.to_string())?
        .cycle("rt");
    if let (Some(c), Some(ins)) = (&watch_component, watch_ins) {
        let s3 = state.clone();
        chain
            .add(c, ins, move |_: &Ctx<'_>, (tf, grows): &mut (BytesIn, BytesIn)| {
                let mut s = s3.lock().unwrap_or_else(PoisonError::into_inner);
                s.elastic[0].on(tf);
                s.elastic[1].on(grows);
                Ok(())
            })
            .map_err(|e| e.to_string())?
            .cycle("rt");
    }
    let mut components = vec![&sense, &act];
    components.extend(watch_component.as_ref());
    let ran = crom::run(&components, vec![], vec![chain]);
    flags.over.store(true, Ordering::SeqCst);
    let reports = ran.map_err(|e| e.to_string())?;
    let whole = reports.chains.first().map(|c| c.whole.clone()).ok_or("the run gave no report of its chain")?;
    let s = state.lock().unwrap_or_else(PoisonError::into_inner);
    let expect: Vec<(u32, u32)> = {
        let e = flags.expect.lock().unwrap_or_else(PoisonError::into_inner).clone();
        jsonl::parse(&e)
            .ok()
            .and_then(|v| v.as_list().map(<[Value]>::to_vec))
            .unwrap_or_default()
            .iter()
            .filter_map(|p| match p.as_list() {
                Some([t, w]) => Some((as_u64(t) as u32, as_u64(w) as u32)),
                _ => None,
            })
            .collect()
    };
    let missing: Vec<Value> = expect
        .iter()
        .filter(|(t, w)| *t == in_tid && !s.input.finals().any(|(fw, _)| fw == *w))
        .map(|(t, w)| Value::List(vec![int(u64::from(*t)), int(u64::from(*w))]))
        .collect();
    let deadline = u64::try_from(period.as_nanos()).unwrap_or(u64::MAX);
    let an = analyze(&s.samples, deadline, deadline, whole.deadline_misses, whole.skipped, BAND_NS, rt);
    let expected_cpu = cpu.map_or(u32::MAX, |c| c as u32);
    let off_cpu = if cpu.is_some() { s.samples.iter().filter(|x| x.cpu != expected_cpu).count() } else { 0 };
    let outs = Value::List(vec![Value::obj(vec![
        ("tid", int(u64::from(out_tid))),
        ("topic", text(out_topic.clone())),
        ("written", int(s.written)),
        ("seq", int(s.out_seq)),
        ("errors", int(s.out_errors)),
        ("first_error", text(s.first_out_error.clone().unwrap_or_default())),
        ("max_set_us", int(s.max_set_ns / 1000)),
    ])]);
    let rtv = Value::obj(vec![
        ("hz", Value::Num(hz)),
        ("period_us", us(deadline)),
        ("asked_rt", Value::Bool(rt)),
        ("priority", whole.realtime.map_or(Value::Null, |p| int(u64::try_from(p).unwrap_or(0)))),
        ("cpu", cpu.map_or(Value::Null, |c| int(c as u64))),
        ("off_cpu", int(off_cpu as u64)),
        ("stop", text(format!("{:?}", whole.stop))),
        ("crom_steps", int(whole.steps)),
        ("crom_late", int(whole.deadline_misses)),
        ("crom_skipped", int(whole.skipped)),
        ("crom_max_late_us", us(u64::try_from(whole.max_late.as_nanos()).unwrap_or(u64::MAX))),
        ("crom_max_step_us", us(u64::try_from(whole.max_step.as_nanos()).unwrap_or(u64::MAX))),
        ("crom_allocations", int(whole.allocations)),
        ("full", Value::Bool(s.samples.len() >= s.most)),
        ("sink", int(s.sink & 1)),
    ]);
    log.event(
        "summary",
        vec![
            ("id", int(u64::from(id))),
            ("outs", outs),
            ("ins", Value::List(vec![s.input.summary(&in_topic)])),
            ("elastic", Value::List(s.elastic.iter().map(Elastic::summary).collect())),
            ("missing_finals", Value::List(missing)),
            ("rt", rtv),
            ("measured", an.value()),
        ],
    );
    drop(s);
    say("done");
    // Waits for `exit`.
    let start = Instant::now();
    while !flags.exit.load(Ordering::SeqCst) {
        if start.elapsed() > life {
            return Err("lived longer than its life".into());
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    Ok(())
}

// The same cycles without CROM: a thread that sleeps until each instant and does the same
// work, beside the cyclers: what the machine allows an ordinary thread, or with `cpu` and
// `priority` a real-time one.
fn bare(a: &Value, log: &mut Log) -> Result<(), String> {
    let hz = f64_of(a, "hz");
    if !(1.0..=20_000.0).contains(&hz) {
        return Err(format!("rate {hz} Hz not understood"));
    }
    let period = Duration::from_nanos((1e9 / hz).round() as u64);
    let work_time = Duration::from_micros(u64_of(a, "work_us"));
    let rt = match (a.get("priority").map(as_u64), a.get("cpu").map(as_u64)) {
        (Some(p), Some(c)) => Some((i32::try_from(p).map_err(|_| format!("priority {p}"))?, c as usize)),
        (None, None) => None,
        _ => return Err("real time needs both priority and cpu".into()),
    };
    let life = Duration::from_secs(u64_of(a, "life").max(5));
    let flags = Arc::new(Flags::default());
    std::mem::forget(control(flags.clone())?);
    say("ready");
    let b = bare_cycle(period, work_time, rt, u64::MAX, life, &flags.stop)?;
    log.event(
        "summary",
        vec![
            ("cycles", int(b.cycles)),
            ("late", int(b.missed)),
            ("late_starts", int(b.late_starts)),
            ("skipped", int(b.skipped)),
            ("late_p50_us", us(b.start.quantile(0.5))),
            ("late_p99_us", us(b.start.quantile(0.99))),
            ("late_max_us", us(b.start.max())),
            ("sink", int(b.sink & 1)),
        ],
    );
    say("done");
    let wait = Instant::now();
    while !flags.exit.load(Ordering::SeqCst) && wait.elapsed() < life {
        std::thread::sleep(Duration::from_millis(20));
    }
    Ok(())
}

/// What the same cycles without CROM did ([`bare_cycle`]).
#[derive(Debug, Default)]
struct Bare {
    cycles: u64,
    // Ended after their period, as CROM counts a deadline miss.
    missed: u64,
    // Started too late to do their work within the period.
    late_starts: u64,
    skipped: u64,
    // How late each cycle started.
    start: Histogram,
    sink: u64,
}

// Cycles of `period` doing `work_time`, on this thread, `most` instants at most (skipped ones
// counted), until `stop` or `life`; with `rt` (priority, cpu) in real time on that processor.
fn bare_cycle(
    period: Duration,
    work_time: Duration,
    rt: Option<(i32, usize)>,
    most: u64,
    life: Duration,
    stop: &AtomicBool,
) -> Result<Bare, String> {
    let _rt = rt.map(|(p, c)| crom::rt::RealTime::enter(p, Some(c))).transpose().map_err(|e| e.to_string())?;
    let work_ns = u64::try_from(work_time.as_nanos()).unwrap_or(u64::MAX);
    let mut b = Bare::default();
    let started = Instant::now();
    let mut next = crom::rt::monotonic_now() + period;
    while b.cycles + b.skipped < most && !stop.load(Ordering::Relaxed) && started.elapsed() < life {
        crom::rt::sleep_until(next);
        let start = crom::rt::monotonic_now();
        if start < next {
            continue;
        }
        b.start.add(u64::try_from((start - next).as_nanos()).unwrap_or(u64::MAX));
        b.late_starts += u64::from(start - next + work_time > period);
        work(now_ns(), work_ns, &mut b.sink);
        let end = crom::rt::monotonic_now();
        b.cycles += 1;
        b.missed += u64::from(end - next > period);
        // As CROM does: the next instant, whole periods that went by dropped.
        next += period;
        if end >= next {
            let n = ((end - next).as_nanos() / period.as_nanos()) as u32;
            b.skipped += u64::from(n);
            next += period * n;
        }
    }
    Ok(b)
}

/// `crom_stress bare <cpu> <priority> <period_us> <work_us> <cycles>`: the same cycle without
/// CROM in real time, said as `missed=N late_starts=N worst_start_us=N cycles=N skipped=N`,
/// the reference a test judges a real-time cycle of CROM by (16.18).
pub fn bare_command(args: &[String]) -> i32 {
    let (cpu, priority, period, work, most) = match bare_args(args) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("crom_stress bare: {e}\nusage: crom_stress bare <cpu> <priority> <period_us> <work_us> <cycles>");
            return 2;
        }
    };
    // A hang detector: twice the cycles asked, and some.
    let life = period * u32::try_from(most).unwrap_or(u32::MAX) * 2 + Duration::from_secs(10);
    match bare_cycle(period, work, Some((priority, cpu)), most, life, &AtomicBool::new(false)) {
        Ok(b) => {
            println!(
                "missed={} late_starts={} worst_start_us={} cycles={} skipped={}",
                b.missed,
                b.late_starts,
                b.start.max() / 1000,
                b.cycles,
                b.skipped
            );
            0
        }
        Err(e) => {
            eprintln!("crom_stress bare: no real time: {e}");
            3
        }
    }
}

// The arguments of `crom_stress bare`: cpu, priority, period, work and cycles.
fn bare_args(args: &[String]) -> Result<(usize, i32, Duration, Duration, u64), String> {
    let [cpu, priority, period, work, cycles] = args else {
        return Err(format!("five arguments, {} given", args.len()));
    };
    let num = |what: &str, v: &str| v.parse::<u64>().map_err(|_| format!("{what} {v:?} is not a whole number"));
    let cpu = num("cpu", cpu)? as usize;
    let priority = num("priority", priority)?;
    if !(1..=crom::rt::MAX_PRIORITY as u64).contains(&priority) {
        return Err(format!("priority {priority} is not 1 to {}", crom::rt::MAX_PRIORITY));
    }
    let period = num("period_us", period)?;
    if !(50..=1_000_000).contains(&period) {
        return Err(format!("period {period} us is not 50 us to 1 s"));
    }
    let work = num("work_us", work)?;
    if work >= period {
        return Err(format!("work {work} us does not fit in a period of {period} us"));
    }
    let cycles = num("cycles", cycles)?;
    if !(1..=1_000_000).contains(&cycles) {
        return Err(format!("{cycles} cycles is not 1 to 1000000"));
    }
    Ok((cpu, priority as i32, Duration::from_micros(period), Duration::from_micros(work), cycles))
}

// ---------------------------------------------------------------------------------------
// The independent measure: CROM's schedule rebuilt from our own stamps.

/// What our stamps say of the cycles, against what CROM said of each.
#[derive(Debug, Default, Clone)]
struct Analysis {
    cycles: u64,
    // Late by CROM, cycle by cycle (from the counts each step is told), and its total.
    crom_late: u64,
    crom_late_total: u64,
    crom_skipped: u64,
    crom_skipped_told: u64,
    // Late by us: beyond the band, and within it (either answer is right).
    late_sure: u64,
    late_band: u64,
    skipped: u64,
    // Periods our stamps cannot tell dropped or not (counted in `skipped`).
    skipped_undecided: u64,
    // Cycles we found late that CROM did not count, and the other way round.
    ours_only: u64,
    crom_only: u64,
    // Outside real time: late by CROM, ended after our stamp; CROM's instant followed.
    crom_after_step: u64,
    followed: u64,
    crom_only_need_ns: u64,
    // Start latencies: CROM's later than ours (cannot be), ours later than CROM's.
    crom_started_later: u64,
    we_started_later: u64,
    disagreements: Vec<String>,
    late: Histogram,
    work: Histogram,
    crom_late_hist: Histogram,
    begin_gap: Histogram,
    jitter_max_ns: u64,
    late_mean_ns: f64,
    late_sd_ns: f64,
    longest_gap_ns: u64,
    worst: Vec<String>,
}

// Our scheduled instants: drift-free from `t0`, whole periods that went by dropped (8.2).
// With `follow` (ordinary threads), where CROM's instant is whole periods after ours, CROM
// ended the cycle before later than our stamp (preempted after the step) and dropped them:
// we follow, and count it. Per cycle: late, done after its instant, skipped, followed, and
// the periods of those our stamps cannot decide.
fn grid(samples: &[Sample], period: u64, t0: u64, follow: bool, band: u64) -> Vec<(i64, i64, u64, bool, u64)> {
    let most = ceilings(samples, period);
    let mut g = t0;
    let mut out = Vec::with_capacity(samples.len());
    for (k, s) in samples.iter().enumerate() {
        let mut late = s.start as i64 - g as i64;
        let mut followed = false;
        let mut skipped = 0;
        let mut undecided = 0;
        // What is left over whole periods is the wait from CROM's start to the step.
        let n = (most[k] - g as i64 + band as i64).max(0) as u64 / period;
        if follow && n >= 1 {
            // At least its stage's start minus its lateness, each stage starting after our
            // stamp before it: where an earlier instant also fits, the stamps cannot tell.
            let least = floor(s, k.checked_sub(1).map(|j| &samples[j])) - band as i64;
            let fits = ((g + n * period) as i64 - least.max(g as i64)).max(0) as u64 / period;
            undecided = fits.min(n);
            g += n * period;
            skipped += n;
            late -= (n * period) as i64;
            followed = true;
        }
        let took = s.end as i64 - g as i64;
        let mut next = g + period;
        // After the cycle asked to be the last no instant comes: none is skipped.
        if !s.last && s.end >= next {
            let n = (s.end - next) / period;
            skipped += n;
            next += n * period;
        }
        out.push((late, took, skipped, followed, undecided));
        g = next;
    }
    out
}

// The latest CROM's instant of each cycle can be: its stages' starts minus their lateness,
// each before our stamp in it; a later cycle's instant is a period further at least.
fn ceilings(samples: &[Sample], period: u64) -> Vec<i64> {
    let mut most: Vec<i64> = samples.iter().map(ceiling).collect();
    for k in (0..most.len().saturating_sub(1)).rev() {
        most[k] = most[k].min(most[k + 1].saturating_sub(period as i64));
    }
    most
}

// The latest CROM's instant of a cycle can be by its own stamps.
fn ceiling(s: &Sample) -> i64 {
    let sense = s.start as i64 - s.crom_late as i64;
    if s.act_start == 0 {
        sense
    } else {
        sense.min(s.act_start as i64 - s.act_late as i64)
    }
}

// The earliest: the first stage started after the cycle before ended, the second after our
// stamp in the first.
fn floor(s: &Sample, before: Option<&Sample>) -> i64 {
    let after_first = if s.act_start == 0 { i64::MIN } else { s.start as i64 - s.act_late as i64 };
    let after_before = before.map_or(i64::MIN, |b| b.end as i64 - s.crom_late as i64);
    after_first.max(after_before)
}

fn analyze(
    samples: &[Sample],
    period: u64,
    deadline: u64,
    crom_late_total: u64,
    crom_skipped: u64,
    band: u64,
    strict: bool,
) -> Analysis {
    let mut a = Analysis {
        cycles: samples.len() as u64,
        crom_late_total,
        crom_skipped,
        late: Histogram::default(),
        work: Histogram::default(),
        crom_late_hist: Histogram::default(),
        begin_gap: Histogram::default(),
        ..Analysis::default()
    };
    let samples: Vec<Sample> = samples.iter().copied().filter(|s| s.end >= s.start && s.end > 0).collect();
    let Some(first) = samples.first() else { return a };
    // The phase of the schedule: the cycle that started soonest after its instant is on it.
    // The phase of the schedule. In real time, from our stamps alone: the cycle that started
    // soonest after its instant is on it. An ordinary thread never wakes on time (the timer
    // slack): its phase is CROM's, the earliest instant CROM's lateness gives on the grid.
    let mut t0 = first.start;
    if strict {
        for _ in 0..3 {
            let m = grid(&samples, period, t0, false, band).iter().map(|x| x.0).min().unwrap_or(0);
            if m == 0 {
                break;
            }
            t0 = (t0 as i64 + m) as u64;
        }
    } else {
        let c0 = first.start.saturating_sub(first.crom_late) as i64;
        let p = period as i64;
        // CROM's instant plus the wait to the step, folded on the period: most waits are
        // short, so the bulk is the phase and the soonest of the bulk is on it.
        let mut folded: Vec<i64> = samples
            .iter()
            .map(|x| (x.start.saturating_sub(x.crom_late) as i64 - c0 + p / 2).rem_euclid(p) - p / 2)
            .collect();
        folded.sort_unstable();
        let median = folded[folded.len() / 2];
        let shift = folded.iter().copied().find(|f| *f >= median - band as i64).unwrap_or(median);
        // The first instant is never after what the stamps allow (its step may come over a
        // period after CROM began the cycle): the latest instant of the phase within them.
        let most = ceilings(&samples, period)[0] + band as i64;
        let first = c0 + shift;
        t0 = (first - ((first - most).max(0) as u64).div_ceil(period) as i64 * p) as u64;
    }
    let ours = grid(&samples, period, t0, !strict, band);
    let (mut sum, mut sum2) = (0f64, 0f64);
    for (k, (s, &(late, took, skipped, followed, undecided))) in samples.iter().zip(&ours).enumerate() {
        a.followed += u64::from(followed);
        a.skipped_undecided += undecided;
        let next = samples.get(k + 1);
        // What CROM counted in this cycle: told to the next step, or in the end.
        let crom_missed = next.map_or(crom_late_total, |n| n.misses_before).saturating_sub(s.misses_before) > 0;
        a.crom_late += u64::from(crom_missed);
        a.crom_skipped_told += next.map_or(crom_skipped, |n| n.skipped_before).saturating_sub(s.skipped_before);
        a.skipped += skipped;
        let late_ns = late.max(0) as u64;
        a.late.add(late_ns);
        a.crom_late_hist.add(s.crom_late);
        a.work.add(s.end - s.start);
        sum += late as f64;
        sum2 += (late as f64) * (late as f64);
        let d = deadline as i64;
        let b = band as i64;
        let sure = took > d + b;
        let in_band = (took - d).abs() <= b;
        a.late_sure += u64::from(sure);
        a.late_band += u64::from(in_band);
        let tell = |a: &mut Analysis, what: &str| {
            if a.disagreements.len() < 8 {
                a.disagreements.push(format!(
                    "cycle {k}: {what} (ours: started {:.1} us late, done {:.1} us after its instant; CROM: started \
                     {:.1} us late, late {crom_missed})",
                    late as f64 / 1e3,
                    took as f64 / 1e3,
                    s.crom_late as f64 / 1e3
                ));
            }
        };
        if sure && !crom_missed {
            a.ours_only += 1;
            tell(&mut a, "late by us, not by CROM");
        }
        if crom_missed && took < d - b {
            if strict {
                a.crom_only += 1;
                // CROM ends the cycle after our stamp: an interruption this long explains it.
                a.crom_only_need_ns = a.crom_only_need_ns.max((d - took).max(0) as u64);
                tell(&mut a, "late by CROM, not by us");
            } else {
                // Outside real time CROM may end the cycle well after our stamp.
                a.crom_after_step += 1;
            }
        }
        if s.crom_late as i64 > late + b {
            a.crom_started_later += 1;
            tell(&mut a, "CROM says it started later than it did");
        }
        // From CROM's start of the cycle to the step: its own work before the step, and
        // whatever took the processor meanwhile.
        a.begin_gap.add((late - s.crom_late as i64).max(0) as u64);
        if late > s.crom_late as i64 + b {
            a.we_started_later += 1;
        }
        if (sure || crom_missed) && a.worst.len() < 8 {
            a.worst.push(format!(
                "cycle {k} (at {} ns): started {:.1} us late, worked {:.1} us, done {:.1} us after its instant",
                s.start,
                late as f64 / 1e3,
                (s.end - s.start) as f64 / 1e3,
                took as f64 / 1e3
            ));
        }
        if let Some(n) = next {
            let gap = n.start.saturating_sub(s.start);
            a.longest_gap_ns = a.longest_gap_ns.max(gap);
            a.jitter_max_ns = a.jitter_max_ns.max(gap.abs_diff(period));
        }
    }
    let n = samples.len() as f64;
    a.late_mean_ns = sum / n;
    a.late_sd_ns = (sum2 / n - a.late_mean_ns * a.late_mean_ns).max(0.0).sqrt();
    a
}

impl Analysis {
    fn value(&self) -> Value {
        let q = |h: &Histogram, p: f64| us(h.quantile(p));
        Value::obj(vec![
            ("cycles", int(self.cycles)),
            ("crom_late", int(self.crom_late)),
            ("crom_late_total", int(self.crom_late_total)),
            ("crom_skipped", int(self.crom_skipped)),
            ("crom_skipped_told", int(self.crom_skipped_told)),
            ("late_sure", int(self.late_sure)),
            ("late_band", int(self.late_band)),
            ("skipped", int(self.skipped)),
            ("skipped_undecided", int(self.skipped_undecided)),
            ("ours_only", int(self.ours_only)),
            ("crom_only", int(self.crom_only)),
            ("crom_after_step", int(self.crom_after_step)),
            ("crom_only_need_us", us(self.crom_only_need_ns)),
            ("followed", int(self.followed)),
            ("crom_started_later", int(self.crom_started_later)),
            ("we_started_later", int(self.we_started_later)),
            ("disagreements", Value::List(self.disagreements.iter().cloned().map(text).collect())),
            ("late_p50_us", q(&self.late, 0.5)),
            ("late_p99_us", q(&self.late, 0.99)),
            ("late_p999_us", q(&self.late, 0.999)),
            ("late_max_us", us(self.late.max())),
            ("crom_late_max_us", us(self.crom_late_hist.max())),
            ("begin_gap_p50_us", q(&self.begin_gap, 0.5)),
            ("begin_gap_p99_us", q(&self.begin_gap, 0.99)),
            ("begin_gap_max_us", us(self.begin_gap.max())),
            ("late_mean_us", Value::Num(self.late_mean_ns / 1e3)),
            ("late_sd_us", Value::Num(self.late_sd_ns / 1e3)),
            ("jitter_max_us", us(self.jitter_max_ns)),
            ("longest_gap_us", us(self.longest_gap_ns)),
            ("work_p50_us", q(&self.work, 0.5)),
            ("work_p99_us", q(&self.work, 0.99)),
            ("work_max_us", us(self.work.max())),
            ("worst", Value::List(self.worst.iter().cloned().map(text).collect())),
        ])
    }
}

// ---------------------------------------------------------------------------------------
// The machine: processors, tools, the load and the kernel's own latency.

fn find_tool(name: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH").unwrap_or_default();
    std::env::split_paths(&path)
        .chain([PathBuf::from("/usr/sbin"), PathBuf::from("/sbin")])
        .map(|d| d.join(name))
        .find(|p| p.is_file())
}

fn cpu_list(s: &str) -> Vec<usize> {
    let mut out = Vec::new();
    for part in s.trim().split(',').filter(|p| !p.is_empty()) {
        match part.split_once('-') {
            Some((a, b)) => {
                if let (Ok(a), Ok(b)) = (a.trim().parse::<usize>(), b.trim().parse::<usize>()) {
                    out.extend(a..=b);
                }
            }
            None => out.extend(part.trim().parse::<usize>().ok()),
        }
    }
    out
}

fn status_field(name: &str) -> String {
    std::fs::read_to_string("/proc/self/status")
        .unwrap_or_default()
        .lines()
        .find_map(|l| l.strip_prefix(name).map(|v| v.trim().to_string()))
        .unwrap_or_default()
}

// What sysfs says of processor `c`: a number, or a list.
fn sys_cpu(c: usize, what: &str) -> String {
    std::fs::read_to_string(format!("/sys/devices/system/cpu/cpu{c}/{what}")).unwrap_or_default()
}

// The processor of the real-time chain (one of the fastest, never the first: it takes most
// interrupts), and those the load runs on: its siblings, then those sharing its last cache,
// fastest first.
fn choose_cpus() -> Result<(usize, Vec<usize>), String> {
    let allowed = cpu_list(&status_field("Cpus_allowed_list:"));
    if allowed.len() < 3 {
        return Err(format!("needs three processors at least, has {}", allowed.len()));
    }
    let freq = |c: usize| sys_cpu(c, "cpufreq/cpuinfo_max_freq").trim().parse::<u64>().unwrap_or(0);
    let rt = allowed.iter().copied().filter(|c| *c != allowed[0]).max_by_key(|c| (freq(*c), *c)).unwrap_or(allowed[0]);
    let siblings = cpu_list(&sys_cpu(rt, "topology/thread_siblings_list"));
    let cache = cpu_list(&sys_cpu(rt, "cache/index3/shared_cpu_list"));
    let most = MOST_LOAD_CPUS.min(allowed.len() - 2);
    let mut rest: Vec<usize> = allowed.iter().copied().filter(|c| *c != rt && !siblings.contains(c)).collect();
    rest.sort_by_key(|c| (!cache.contains(c), std::cmp::Reverse(freq(*c)), std::cmp::Reverse(*c)));
    let mut load: Vec<usize> = siblings.into_iter().filter(|c| *c != rt && allowed.contains(c)).collect();
    load.extend(rest);
    load.truncate(most);
    Ok((rt, load))
}

// Whether this user may have `priority` under SCHED_FIFO with its memory locked.
fn rt_allowed(priority: i32) -> Result<(), String> {
    let euid = status_field("Uid:").split_whitespace().nth(1).and_then(|v| v.parse::<u32>().ok());
    if euid == Some(0) {
        return Ok(());
    }
    let limits = std::fs::read_to_string("/proc/self/limits").unwrap_or_default();
    let soft = |name: &str| {
        limits
            .lines()
            .find(|l| l.starts_with(name))
            .map(|l| l[name.len()..].split_whitespace().next().unwrap_or("0").to_string())
    };
    let rtprio = soft("Max realtime priority").unwrap_or_default();
    if rtprio != "unlimited" && rtprio.parse::<i32>().unwrap_or(0) < priority {
        return Err(format!("no real-time priority {priority} for this user (ulimit -r is {rtprio})"));
    }
    let memlock = soft("Max locked memory").unwrap_or_default();
    if memlock != "unlimited" {
        return Err(format!("locked memory is limited (ulimit -l is {memlock} bytes)"));
    }
    Ok(())
}

// Busy and total jiffies of each processor.
fn cpu_times() -> Vec<(usize, u64, u64)> {
    let stat = std::fs::read_to_string("/proc/stat").unwrap_or_default();
    let mut out = Vec::new();
    for l in stat.lines() {
        let Some(rest) = l.strip_prefix("cpu") else { continue };
        let mut f = rest.split_whitespace();
        let Some(Ok(cpu)) = f.next().map(str::parse::<usize>) else { continue };
        let v: Vec<u64> = f.filter_map(|x| x.parse().ok()).collect();
        if v.len() < 5 {
            continue;
        }
        let total: u64 = v.iter().take(8).sum();
        let idle = v[3] + v[4];
        out.push((cpu, total - idle, total));
    }
    out
}

// The busy share of `cpus` between two readings.
fn busy(before: &[(usize, u64, u64)], after: &[(usize, u64, u64)], cpus: &[usize]) -> f64 {
    let (mut b, mut t) = (0u64, 0u64);
    for &(c, busy1, total1) in after.iter().filter(|x| cpus.contains(&x.0)) {
        if let Some(&(_, busy0, total0)) = before.iter().find(|x| x.0 == c) {
            b += busy1.saturating_sub(busy0);
            t += total1.saturating_sub(total0);
        }
    }
    if t == 0 {
        0.0
    } else {
        b as f64 / t as f64
    }
}

/// stress-ng saturating processors, memory and I/O, in a process group of its own: killed
/// whole when dropped.
struct Load {
    child: Child,
    pgid: u32,
    dir: PathBuf,
    cpus: Vec<usize>,
}

impl Load {
    fn start(scn: &Scn, tool: &Path, cpus: &[usize]) -> Result<Load, String> {
        let home = std::env::var_os("HOME").map(PathBuf::from).unwrap_or_else(|| PathBuf::from("."));
        // I/O on the disk, never on /tmp (which is memory).
        let dir = home.join(".cache/crom_tmp").join(format!("crom-stress-io-{}-{}", std::process::id(), scn.name));
        std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let n = cpus.len();
        let vm = (n / 3).min(2);
        let cache = usize::from(n >= 3);
        let hdd = usize::from(n >= 4);
        let cpu = n.saturating_sub(vm + cache + hdd).max(1);
        let (vm_bytes, hdd_bytes) = if scn.full() { ("512M", "256M") } else { ("256M", "64M") };
        let list: Vec<String> = cpus.iter().map(usize::to_string).collect();
        let timeout = scn.left().as_secs() + 30;
        let log = std::fs::File::create(scn.dir.join("stress-ng.log")).map_err(|e| e.to_string())?;
        let err = log.try_clone().map_err(|e| e.to_string())?;
        let mut c = Command::new(tool);
        c.args(["--taskset", &list.join(","), "--cpu", &cpu.to_string(), "--timeout", &format!("{timeout}s")]);
        if vm > 0 {
            c.args(["--vm", &vm.to_string(), "--vm-bytes", vm_bytes]);
        }
        if cache > 0 {
            c.args(["--cache", &cache.to_string()]);
        }
        if hdd > 0 {
            c.args(["--hdd", &hdd.to_string(), "--hdd-bytes", hdd_bytes]);
        }
        c.arg("--temp-path").arg(&dir).current_dir(&dir);
        c.stdin(Stdio::null()).stdout(log).stderr(err).process_group(0);
        let child = c.spawn().map_err(|e| format!("cannot start stress-ng: {e}"))?;
        let pgid = child.id();
        let mut load = Load { child, pgid, dir, cpus: cpus.to_vec() };
        // Its workers up before anything is measured.
        std::thread::sleep(Duration::from_millis(1500));
        if !load.alive() {
            return Err(format!("stress-ng ended at once: see {}", scn.dir.join("stress-ng.log").display()));
        }
        Ok(load)
    }

    fn alive(&mut self) -> bool {
        matches!(self.child.try_wait(), Ok(None))
    }

    fn describe(&self, full: bool) -> String {
        let n = self.cpus.len();
        let vm = (n / 3).min(2);
        format!(
            "stress-ng on processors {:?}: {} cpu, {vm} vm of {}, {} cache, {} hdd",
            self.cpus,
            n.saturating_sub(vm + usize::from(n >= 3) + usize::from(n >= 4)).max(1),
            if full { "512M" } else { "256M" },
            usize::from(n >= 3),
            usize::from(n >= 4)
        )
    }
}

impl Drop for Load {
    fn drop(&mut self) {
        let _ = crom::signals::kill_group(self.pgid);
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

/// What cyclictest found: the latency of the kernel alone.
#[derive(Debug, Clone, PartialEq)]
struct Kernel {
    samples: u64,
    max_us: u64,
    avg_us: u64,
    p99_us: u64,
    p999_us: u64,
    overflows: u64,
}

// The histogram output of `cyclictest -q -h N` (one thread).
fn parse_cyclictest(out: &str) -> Option<Kernel> {
    let mut hist: Vec<(u64, u64)> = Vec::new();
    let (mut max, mut avg, mut overflows, mut total) = (None, 0, 0, 0);
    for l in out.lines() {
        let l = l.trim();
        let field = |name: &str| {
            l.strip_prefix(name).and_then(|v| v.split_whitespace().next()).and_then(|v| v.parse::<u64>().ok())
        };
        if let Some(v) = field("# Max Latencies:") {
            max = Some(v);
        } else if let Some(v) = field("# Avg Latencies:") {
            avg = v;
        } else if let Some(v) = field("# Histogram Overflows:") {
            overflows = v;
        } else if let Some(v) = field("# Total:") {
            total = v;
        } else if !l.starts_with('#') {
            let mut f = l.split_whitespace();
            if let (Some(Ok(b)), Some(Ok(n))) = (f.next().map(str::parse::<u64>), f.next().map(str::parse::<u64>)) {
                hist.push((b, n));
            } else if l.starts_with("T:") {
                // The summary line, when there is no histogram.
                let after = |k: &str| {
                    l.split(k).nth(1).and_then(|v| v.split_whitespace().next()).and_then(|v| v.parse::<u64>().ok())
                };
                if max.is_none() {
                    max = after("Max:");
                }
                total = total.max(after("C:").unwrap_or(0));
            }
        }
    }
    let max = max?;
    let count: u64 = hist.iter().map(|h| h.1).sum::<u64>() + overflows;
    let samples = total.max(count);
    let at = |q: f64| {
        let rank = ((q * samples as f64).ceil() as u64).max(1);
        let mut seen = 0;
        for &(b, n) in &hist {
            seen += n;
            if seen >= rank {
                return b;
            }
        }
        max
    };
    let (p99_us, p999_us) = (at(0.99), at(0.999));
    Some(Kernel { samples, max_us: max, avg_us: avg, p99_us, p999_us, overflows })
}

// cyclictest on `cpu` (any if none) at `priority` (0: ordinary scheduling) every `period_us`, one histogram.
fn cyclictest_command(tool: &Path, cpu: Option<usize>, priority: i32, period_us: u64, seconds: u64) -> Command {
    let mut c = Command::new(tool);
    c.args(["-m", "-q", "-t", "1", "-h", "4000", "-p", &priority.to_string(), "-i", &period_us.to_string()])
        .args(["-D", &seconds.to_string()]);
    if let Some(cpu) = cpu {
        c.args(["-a", &cpu.to_string()]);
    }
    c
}

/// cyclictest started, its output kept: ended and read with [`Cyclictest::finish`].
struct Cyclictest {
    child: Child,
    out: PathBuf,
    seconds: u64,
}

impl Cyclictest {
    // On `cpu` (any if none) at `priority` (0: ordinary scheduling) every `period_us`.
    fn start(
        scn: &Scn,
        tool: &Path,
        tag: &str,
        cpu: Option<usize>,
        priority: i32,
        period_us: u64,
        seconds: u64,
    ) -> Result<Cyclictest, String> {
        let out = scn.dir.join(format!("cyclictest-{tag}.txt"));
        let file = std::fs::File::create(&out).map_err(|e| e.to_string())?;
        let err = std::fs::File::create(scn.dir.join(format!("cyclictest-{tag}.err"))).map_err(|e| e.to_string())?;
        let mut c = cyclictest_command(tool, cpu, priority, period_us, seconds);
        c.stdin(Stdio::null()).stdout(file).stderr(err).process_group(0);
        let child = c.spawn().map_err(|e| format!("cannot start cyclictest: {e}"))?;
        Ok(Cyclictest { child, out, seconds })
    }

    // Waits for its end (killed, its whole group, past its time and a grace) and reads it.
    fn finish(mut self, scn: &Scn) -> Result<Kernel, String> {
        let pgid = self.child.id();
        let deadline = Instant::now() + Duration::from_secs(self.seconds + 15);
        let status = loop {
            if let Ok(Some(s)) = self.child.try_wait() {
                break Some(s);
            }
            if Instant::now() > deadline || scn.left().is_zero() {
                let _ = crom::signals::kill_group(pgid);
                let _ = self.child.kill();
                let _ = self.child.wait();
                break None;
            }
            std::thread::sleep(Duration::from_millis(50));
        };
        let text = std::fs::read_to_string(&self.out).unwrap_or_default();
        let shown = self.out.display();
        match status {
            None => Err(format!("cyclictest did not end in {} s", self.seconds + 15)),
            Some(s) if !s.success() => Err(format!("cyclictest failed ({s}): see {shown}")),
            Some(_) => parse_cyclictest(&text).ok_or(format!("cyclictest said nothing readable: see {shown}")),
        }
    }
}

// ---------------------------------------------------------------------------------------
// Judging a cycler.

fn rt_of(s: &Value) -> Value {
    s.get("rt").cloned().unwrap_or(Value::Null)
}

fn measured(s: &Value) -> Value {
    s.get("measured").cloned().unwrap_or(Value::Null)
}

fn listed(v: &Value, name: &str) -> String {
    list_of(v, name).iter().filter_map(Value::as_str).take(4).collect::<Vec<_>>().join("; ")
}

// Whether CROM told the truth of the cycles of `m`; `rt`: the phase of the schedule is ours,
// so the start of each cycle is judged too (outside real time it is CROM's: only measured).
fn judge_truth(scn: &mut Scn, label: &str, m: &Value, rt: bool, kernel: Option<&Kernel>) {
    let (crom, total) = (u64_of(m, "crom_late"), u64_of(m, "crom_late_total"));
    let (ours_only, crom_only) = (u64_of(m, "ours_only"), u64_of(m, "crom_only"));
    // Late by CROM and not by us: CROM ends a cycle after our stamp, so it is right if
    // something took the processor that long in between, as the kernel alone did.
    let need = f64_of(m, "crom_only_need_us");
    let explained = crom_only > 0 && kernel.is_some_and(|k| k.max_us as f64 >= need);
    scn.check(
        &format!("{label}: CROM's count of late cycles is the one measured independently"),
        ours_only == 0 && (crom_only == 0 || explained) && crom == total,
        format!(
            "CROM {total} (told cycle by cycle {crom}); measured {} late and {} within {} us of the deadline; {ours_only} \
             late not counted, {crom_only} counted not late{}; outside real time {} counted that ended after our stamp \
             and {} instants followed {}",
            u64_of(m, "late_sure"),
            u64_of(m, "late_band"),
            BAND_NS / 1000,
            if explained {
                format!(" (an interruption of {need:.1} us after the step explains them: cyclictest saw longer)")
            } else {
                String::new()
            },
            u64_of(m, "crom_after_step"),
            u64_of(m, "followed"),
            listed(m, "disagreements")
        ),
    );
    // CROM's lateness is of the start of the cycle, before the step: never later than the
    // step began; how much before is measured (begin_gap), and counts in the deadline.
    let (later, earlier) = (u64_of(m, "crom_started_later"), u64_of(m, "we_started_later"));
    scn.check(
        &if rt {
            format!("{label}: CROM never says a cycle started later than its step did")
        } else {
            format!("{label}: the start of each cycle against CROM's (measured)")
        },
        later == 0 || !rt,
        format!(
            "{later} said later (beyond {} us{}); from the start of the cycle to its step: p50 {:.1} us, p99 {:.1}, \
             worst {:.1} ({earlier} cycles over {} us)",
            BAND_NS / 1000,
            if rt { "" } else { ", measured only: outside real time the phase is CROM's" },
            f64_of(m, "begin_gap_p50_us"),
            f64_of(m, "begin_gap_p99_us"),
            f64_of(m, "begin_gap_max_us"),
            BAND_NS / 1000
        ),
    );
    let (sk, csk, told) = (u64_of(m, "skipped"), u64_of(m, "crom_skipped"), u64_of(m, "crom_skipped_told"));
    // Undecided: both stages of a cycle reached their steps over a period after CROM began
    // them, so our stamps admit the instant a period earlier too (not dropped).
    let undecided = u64_of(m, "skipped_undecided");
    scn.check(
        &format!("{label}: CROM's skipped cycles are the ones measured"),
        (sk.saturating_sub(undecided)..=sk).contains(&csk) && told == csk,
        format!("CROM {csk} (told cycle by cycle {told}), measured {sk} ({undecided} of them undecided by our stamps)"),
    );
}

fn metric_num(scn: &mut Scn, name: &str, v: &Value, field: &str) {
    scn.metric(name, Value::Num(f64_of(v, field)));
}

// Whether the kernel bounds a wake-up (PREEMPT_RT says so here): where a late cycle is judged.
fn realtime_kernel() -> bool {
    std::fs::read_to_string("/sys/kernel/realtime").is_ok_and(|v| v.trim() == "1")
}

// The deadline of a real-time cycler, against what the kernel alone allows.
fn judge_rt(scn: &mut Scn, label: &str, s: &Value, kernel: Option<&Kernel>, priority: i32, cpu: usize) {
    let (rt, m) = (rt_of(s), measured(s));
    let got = rt.get("priority").map(as_u64);
    let off = u64_of(&rt, "off_cpu");
    scn.check(
        &format!("{label}: real time granted (SCHED_FIFO {priority}, processor {cpu}, memory locked)"),
        got == Some(priority as u64) && off == 0 && u64_of(&rt, "cpu") == cpu as u64,
        format!("priority {got:?}, {off} cycles off processor {cpu}"),
    );
    judge_truth(scn, label, &m, true, kernel);
    let period = f64_of(&rt, "period_us");
    // The slack of a cycle that works as it usually does (p99): a step stretched by an
    // interruption is not what the kernel alone allows.
    let work = f64_of(&m, "work_p99_us");
    let slack = period - work;
    let late = u64_of(&rt, "crom_late");
    let worst = f64_of(&m, "late_max_us");
    let k = kernel.map_or(String::from("no kernel baseline"), |k| {
        format!("cyclictest worst {} us (p99 {}, p99.9 {}, {} samples)", k.max_us, k.p99_us, k.p999_us, k.samples)
    });
    let numbers = format!(
        "{late} late of {} cycles; CROM worst start {worst:.1} us (p99 {:.1}), jitter {:.1} us, work p99 {work:.1} us \
         (worst {:.1}), slack {slack:.1} us; {k}",
        u64_of(&m, "cycles"),
        f64_of(&m, "late_p99_us"),
        f64_of(&m, "jitter_max_us"),
        f64_of(&m, "work_max_us")
    );
    let limited = kernel.is_some_and(|k| k.max_us as f64 >= slack);
    let name = format!("{label}: no late cycle where real time is granted");
    if late == 0 {
        scn.check(&name, true, numbers);
    } else if limited || !realtime_kernel() {
        // Not CROM's to pass or fail: the kernel alone went past the slack, or bounds no wake-up.
        let why = if limited { "KERNEL-LIMITED" } else { "NO REAL-TIME KERNEL" };
        let detail = format!("{why}, not judged: {numbers}; late cycles: {}", listed(&m, "worst"));
        println!("scenario {}: {label}: {detail}", scn.name);
        scn.untested.push(format!("{label}: {detail}"));
    } else {
        scn.check(&name, false, format!("{numbers}; late cycles: {}", listed(&m, "worst")));
    }
    let p = label.replace(' ', "_");
    metric_num(scn, &format!("{p}_crom_worst_start_us"), &m, "late_max_us");
    metric_num(scn, &format!("{p}_crom_p99_start_us"), &m, "late_p99_us");
    metric_num(scn, &format!("{p}_crom_start_sd_us"), &m, "late_sd_us");
    metric_num(scn, &format!("{p}_crom_jitter_max_us"), &m, "jitter_max_us");
    metric_num(scn, &format!("{p}_crom_work_max_us"), &m, "work_max_us");
    metric_num(scn, &format!("{p}_crom_begin_to_step_max_us"), &m, "begin_gap_max_us");
    scn.metric(&format!("{p}_crom_late_cycles"), int(late));
    scn.metric(&format!("{p}_slack_us"), Value::Num(slack));
    if let Some(k) = kernel {
        scn.metric(&format!("{p}_kernel_worst_us"), int(k.max_us));
        scn.metric(&format!("{p}_kernel_p99_us"), int(k.p99_us));
        scn.metric(&format!("{p}_kernel_limited"), Value::Bool(limited));
    }
    if let Some(i) = s.get("ins").and_then(Value::as_list).and_then(|l| l.first()) {
        metric_num(scn, &format!("{p}_input_age_p99_us"), i, "age_p99_us");
        metric_num(scn, &format!("{p}_input_age_max_us"), i, "age_max_us");
    }
}

// Ordinary cycles: late ones counted and bounded, never a stall.
// The bound of late cycles is NONRT_MOST_LATE plus twice the share of late cycles of the
// same cycles without CROM beside them.
fn judge_nonrt(scn: &mut Scn, label: &str, s: &Value, bare: Option<&Value>) {
    let (rt, m) = (rt_of(s), measured(s));
    judge_truth(scn, label, &m, false, None);
    let cycles = u64_of(&m, "cycles").max(1);
    let late = u64_of(&rt, "crom_late");
    let share = late as f64 / cycles as f64;
    let bshare = bare.map_or(0.0, |b| u64_of(b, "late") as f64 / u64_of(b, "cycles").max(1) as f64);
    let most = NONRT_MOST_LATE + 2.0 * bshare;
    scn.check(
        &format!("{label}: late cycles bounded"),
        share <= most,
        format!(
            "{late} late of {cycles} ({:.2} %, at most {:.2} %: {:.0} % and twice the {:.2} % of the same cycles \
             without CROM, start p99 {:.1} us); start p50 {:.1} us, p99 {:.1}, p99.9 {:.1}, worst {:.1} us",
            share * 100.0,
            most * 100.0,
            NONRT_MOST_LATE * 100.0,
            bshare * 100.0,
            bare.map_or(0.0, |b| f64_of(b, "late_p99_us")),
            f64_of(&m, "late_p50_us"),
            f64_of(&m, "late_p99_us"),
            f64_of(&m, "late_p999_us"),
            f64_of(&m, "late_max_us")
        ),
    );
    let gap = f64_of(&m, "longest_gap_us") / 1e3;
    scn.check(
        &format!("{label}: no stall (no gap between two cycles over {NONRT_LONGEST_GAP_MS} ms)"),
        gap <= NONRT_LONGEST_GAP_MS as f64,
        format!("longest gap {gap:.2} ms"),
    );
    let p = label.replace(' ', "_");
    scn.metric(&format!("{p}_late_cycles"), int(late));
    metric_num(scn, &format!("{p}_start_p99_us"), &m, "late_p99_us");
    metric_num(scn, &format!("{p}_start_max_us"), &m, "late_max_us");
    metric_num(scn, &format!("{p}_work_max_us"), &m, "work_max_us");
}

fn e2e(scn: &mut Scn, label: &str, reader: usize) {
    let Some(s) = scn.event(reader, "summary").or_else(|| scn.event(reader, "final")) else { return };
    for i in list_of(&s, "ins") {
        let Some(l) = i.get("latency").and_then(Value::as_list).and_then(|l| l.first()) else { continue };
        let tid = u64_of(i, "tid");
        let p = label.replace(' ', "_");
        scn.metric(&format!("{p}_e2e_t{tid}_p50_us"), Value::Num(f64_of(l, "p50_us")));
        scn.metric(&format!("{p}_e2e_t{tid}_p99_us"), Value::Num(f64_of(l, "p99_us")));
        scn.metric(&format!("{p}_e2e_t{tid}_max_us"), Value::Num(f64_of(l, "max_us")));
    }
}

// ---------------------------------------------------------------------------------------
// The scenarios.

struct Tools {
    stress: PathBuf,
    cyclictest: Option<PathBuf>,
}

// The tools, or why the scenario cannot run (said, not failed).
fn tools(scn: &mut Scn, rt: Option<i32>) -> Option<Tools> {
    let skip = |scn: &mut Scn, why: String| {
        println!("scenario {}: skipped: {why}", scn.name);
        scn.untested.push(format!("skipped: {why}"));
        None
    };
    let Some(stress) = find_tool("stress-ng") else { return skip(scn, "stress-ng not found".into()) };
    let cyclictest = find_tool("cyclictest");
    if let Some(p) = rt {
        if let Err(e) = rt_allowed(p) {
            return skip(scn, e);
        }
        if cyclictest.is_none() {
            scn.untested.push("cyclictest not found: no kernel baseline".into());
        }
    }
    Some(Tools { stress, cyclictest })
}

// The work of a cycle: a twentieth of its period.
fn work_us(hz: f64) -> u64 {
    ((1e6 / hz) / 20.0).round() as u64
}

// With `elastic`, the chain also reads two topics of elastic writers in its cycle (D-177).
fn cycler_args(
    id: u64,
    hz: f64,
    rt: Option<usize>,
    seconds: f64,
    input: (&str, u64),
    output: (&str, u64),
    elastic: &[String],
) -> Value {
    let mut f = vec![
        ("id", int(id)),
        ("hz", Value::Num(hz)),
        ("rt", Value::Bool(rt.is_some())),
        ("size", int(256)),
        ("work_us", int(work_us(hz))),
        ("most_cycles", int((hz * (seconds + 30.0)) as u64)),
        ("in", Value::obj(vec![("topic", text(input.0)), ("tid", int(input.1))])),
        ("out", Value::obj(vec![("topic", text(output.0)), ("tid", int(output.1))])),
    ];
    if let Some(c) = rt {
        f.push(("cpu", int(c as u64)));
    }
    if !elastic.is_empty() {
        f.push(("elastic", Value::List(elastic.iter().map(|t| text(t.as_str())).collect())));
    }
    Value::obj(f)
}

fn fixed_port(topic: &str, tid: u64) -> Value {
    port(topic, tid, vec![("min", int(256)), ("max", int(256)), ("fixed", Value::Bool(true)), ("capacity", int(512))])
}

fn writer_args(id: u64, outs: Vec<Value>, rate: f64) -> Value {
    Value::obj(vec![
        ("id", int(id)),
        ("go", Value::Bool(true)),
        ("rate", Value::Num(rate)),
        ("outs", Value::List(outs)),
    ])
}

fn reader_args(ins: Vec<Value>) -> Value {
    Value::obj(vec![
        ("id", int(0)),
        ("latency", Value::Bool(true)),
        ("ins", Value::List(ins)),
        ("finish_secs", Value::Num(5.0)),
    ])
}

// A refusal of real time by the system: the scenario cannot be tried here.
fn refused_rt(e: &str) -> bool {
    e.contains("real-time scheduling") || e.contains("memory of the process")
}

// Seconds of each phase at the full level (CROM_STRESS_RT_SECS, at most 360).
fn full_secs(default: f64) -> f64 {
    std::env::var("CROM_STRESS_RT_SECS")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .map_or(default, |s| s.clamp(5.0, 360.0))
}

// What runs while a chain does, for its seconds; the id of the last writer of its input.
type Churn<'a> = dyn FnMut(&mut Scn, f64) -> Result<u64, String> + 'a;

/// What one real-time round leaves to judge at the end.
struct Round {
    label: String,
    cycler: usize,
    kernel: Option<Kernel>,
    priority: i32,
}

// cyclictest, then the chain with its writer and reader, under `load`; `churn` runs while
// the chain does.
#[allow(clippy::too_many_arguments)]
fn rt_round(
    scn: &mut Scn,
    tools: &Tools,
    load: &mut Load,
    tag: &str,
    hz: f64,
    seconds: f64,
    kernel_secs: f64,
    cpu: usize,
    base: u64,
    churn: Option<&mut Churn<'_>>,
    elastic: &[String],
    readers: &mut Vec<usize>,
    writers: &mut Vec<usize>,
) -> Result<Option<Round>, String> {
    let period_ns = (1e9 / hz).round() as u64;
    let priority = crom::rt::priority_for(period_ns);
    let label = format!("rt {tag}");
    let before = cpu_times();
    let kernel = match &tools.cyclictest {
        Some(t) => match Cyclictest::start(scn, t, tag, Some(cpu), priority, period_ns / 1000, kernel_secs as u64)
            .and_then(|c| c.finish(scn))
        {
            Ok(k) => Some(k),
            Err(e) => {
                scn.untested.push(format!("{label}: no kernel baseline: {e}"));
                None
            }
        },
        None => None,
    };
    let after = cpu_times();
    scn.metric(
        &format!("rt_{tag}_load_busy_during_cyclictest_pct"),
        Value::Num(100.0 * busy(&before, &after, &load.cpus)),
    );
    let (tin, tout) = (base + 1, base + 2);
    let (in_topic, out_topic) = (format!("/stress/rt/{tag}/in"), format!("/stress/rt/{tag}/out"));
    let (wid, cid) = (base + 1, base + 2);
    let w =
        scn.spawn(&format!("writer_{tag}"), "pubsub", writer_args(wid, vec![fixed_port(&in_topic, tin)], 1000.0))?;
    let r = scn.spawn(&format!("reader_{tag}"), "pubsub", reader_args(vec![port(&out_topic, tout, vec![])]))?;
    scn.expect(w, "ready", secs(10.0))?;
    let c = scn.spawn(
        &format!("chain_{tag}"),
        "rt_cycler",
        cycler_args(cid, hz, Some(cpu), seconds, (&in_topic, tin), (&out_topic, tout), elastic),
    )?;
    if let Err(e) = scn.expect(c, "ready", secs(20.0)) {
        if refused_rt(&e) {
            println!("scenario {}: skipped: {e}", scn.name);
            scn.untested.push(format!("skipped: the system refused real time: {e}"));
            // It ended as it should where real time is refused: not a crash.
            scn.procs[c].killed = true;
            scn.stop(w, secs(5.0));
            scn.stop(r, secs(5.0));
            return Ok(None);
        }
        return Err(e);
    }
    scn.expect(r, "ready", secs(10.0))?;
    scn.steady_from_now();
    let before = cpu_times();
    let mut last_writer = (w, wid);
    match churn {
        Some(f) => {
            let id = f(scn, seconds)?;
            // The writer of the input was replaced: the last one is the one at the end.
            if let Some(i) = scn.procs.iter().rposition(|p| p.name.starts_with(&format!("writer_{tag}"))) {
                last_writer = (i, id.max(wid));
            }
        }
        None => scn.run_for(secs(seconds), &[w, r, c])?,
    }
    let after = cpu_times();
    scn.steady_until_now();
    scn.metric(&format!("rt_{tag}_load_busy_during_chain_pct"), Value::Num(100.0 * busy(&before, &after, &load.cpus)));
    let alive = load.alive();
    scn.check(&format!("{label}: the load ran the whole time"), alive, load.describe(scn.full()));
    let (w, wid) = last_writer;
    scn.send(w, "finish");
    scn.expect(w, "done", secs(10.0))?;
    scn.run_for(Duration::from_millis(300), &[c, r])?;
    scn.send(c, &format!("finish {}", pairs(&[(tin, wid)]).line().trim_end()));
    scn.expect(c, "done", secs(30.0))?;
    scn.send(r, &format!("finish {}", pairs(&[(tout, cid)]).line().trim_end()));
    scn.expect(r, "done", secs(15.0))?;
    readers.extend([r, c]);
    writers.extend([w, c]);
    e2e(scn, &label, r);
    Ok(Some(Round { label, cycler: c, kernel, priority }))
}

fn judge_rounds(scn: &mut Scn, rounds: &[Round], cpu: usize) {
    for round in rounds {
        match scn.event(round.cycler, "summary") {
            Some(s) => judge_rt(scn, &round.label, &s, round.kernel.as_ref(), round.priority, cpu),
            None => scn.check(&format!("{}: the chain left its summary", round.label), false, "none"),
        }
    }
}

/// A real-time chain at 1 kHz (1, 2 and 5 kHz at the full level) with a writer and a
/// reader, while stress-ng saturates the other processors, memory and I/O; cyclictest under
/// the same load and pinning first, for as long.
pub fn rt_under_load(scn: &mut Scn) -> Result<(), String> {
    let (rates, seconds): (Vec<f64>, f64) =
        if scn.full() { (vec![1000.0, 2000.0, 5000.0], full_secs(240.0)) } else { (vec![1000.0], 7.0) };
    let most = rates.iter().map(|hz| crom::rt::priority_for((1e9 / hz) as u64)).max().unwrap_or(80);
    let Some(tools) = tools(scn, Some(most)) else { return Ok(()) };
    let (cpu, cpus) = choose_cpus()?;
    let mut load = Load::start(scn, &tools.stress, &cpus)?;
    scn.metric("rt_cpu", int(cpu as u64));
    scn.metric("load", text(load.describe(scn.full())));
    let (mut readers, mut writers, mut rounds) = (Vec::new(), Vec::new(), Vec::new());
    for (k, hz) in rates.iter().enumerate() {
        let tag = format!("hz{}", *hz as u64);
        match rt_round(
            scn,
            &tools,
            &mut load,
            &tag,
            *hz,
            seconds,
            seconds,
            cpu,
            100 * (k as u64 + 1),
            None,
            &[],
            &mut readers,
            &mut writers,
        )? {
            Some(r) => rounds.push(r),
            None => return Ok(()),
        }
    }
    drop(load);
    judge_rounds(scn, &rounds, cpu);
    let r = reads(scn, &readers, &writers);
    judge_reads(scn, &r, true);
    judge_writes(scn, &writers);
    Ok(())
}

/// Ordinary cycles (no real time) at 1 kHz, 500 Hz and 250 Hz with a writer and a reader
/// under the same load: late cycles counted and bounded, no stall, data whole.
pub fn nonrt_under_load(scn: &mut Scn) -> Result<(), String> {
    let seconds = if scn.full() { full_secs(120.0) } else { 6.0 };
    let Some(tools) = tools(scn, None) else { return Ok(()) };
    let (_, cpus) = choose_cpus()?;
    let mut load = Load::start(scn, &tools.stress, &cpus)?;
    scn.metric("load", text(load.describe(scn.full())));
    let rates = [1000.0, 500.0, 250.0];
    let topic = |k: usize, dir: &str| format!("/stress/nrt/{dir}{k}");
    let outs: Vec<Value> = (0..rates.len()).map(|k| fixed_port(&topic(k, "in"), k as u64 + 1)).collect();
    let w = scn.spawn("writer", "pubsub", writer_args(1, outs, 1000.0))?;
    let ins: Vec<Value> = (0..rates.len()).map(|k| port(&topic(k, "out"), k as u64 + 11, vec![])).collect();
    let r = scn.spawn("reader", "pubsub", reader_args(ins))?;
    scn.expect(w, "ready", secs(10.0))?;
    let mut cyclers = Vec::new();
    for (k, hz) in rates.iter().enumerate() {
        let args = cycler_args(
            2000 + k as u64,
            *hz,
            None,
            seconds,
            (&topic(k, "in"), k as u64 + 1),
            (&topic(k, "out"), k as u64 + 11),
            &[],
        );
        cyclers.push(scn.spawn(&format!("cycler_{}hz", *hz as u64), "rt_cycler", args)?);
    }
    scn.expect_all(&cyclers, "ready", secs(20.0))?;
    scn.expect(r, "ready", secs(10.0))?;
    // The same cycles without CROM, beside them.
    let mut bares = Vec::new();
    for hz in rates {
        let args = Value::obj(vec![("hz", Value::Num(hz)), ("work_us", int(work_us(hz)))]);
        bares.push(scn.spawn(&format!("bare_{}hz", hz as u64), "rt_bare", args)?);
    }
    scn.expect_all(&bares, "ready", secs(10.0))?;
    scn.steady_from_now();
    let before = cpu_times();
    let mut all = cyclers.clone();
    all.extend([w, r]);
    all.extend(&bares);
    scn.run_for(secs(seconds), &all)?;
    let after = cpu_times();
    scn.steady_until_now();
    scn.metric("load_busy_pct", Value::Num(100.0 * busy(&before, &after, &load.cpus)));
    let alive = load.alive();
    scn.check("the load ran the whole time", alive, load.describe(scn.full()));
    scn.send_all(&bares, "finish");
    scn.expect_all(&bares, "done", secs(10.0))?;
    scn.send(w, "finish");
    scn.expect(w, "done", secs(10.0))?;
    scn.run_for(Duration::from_millis(300), &cyclers)?;
    let expect: Vec<(u64, u64)> = (0..rates.len()).map(|k| (k as u64 + 1, 1)).collect();
    let cmd = format!("finish {}", pairs(&expect).line().trim_end());
    scn.send_all(&cyclers, &cmd);
    scn.expect_all(&cyclers, "done", secs(30.0))?;
    let expect: Vec<(u64, u64)> = (0..rates.len()).map(|k| (k as u64 + 11, 2000 + k as u64)).collect();
    scn.send(r, &format!("finish {}", pairs(&expect).line().trim_end()));
    scn.expect(r, "done", secs(15.0))?;
    drop(load);
    for (k, &c) in cyclers.iter().enumerate() {
        let label = format!("ordinary {}hz", rates[k] as u64);
        match scn.event(c, "summary") {
            Some(s) => {
                let bare = scn.event(bares[k], "summary");
                judge_nonrt(scn, &label, &s, bare.as_ref());
            }
            None => scn.check(&format!("{label}: left its summary"), false, "none"),
        }
    }
    e2e(scn, "ordinary", r);
    let mut readers = cyclers.clone();
    readers.push(r);
    let mut writers = cyclers;
    writers.push(w);
    let rd = reads(scn, &readers, &writers);
    judge_reads(scn, &rd, true);
    judge_writes(scn, &writers);
    Ok(())
}

// The elastic inputs of the chain (D-177): both read, never an error; their busy reads and
// their longest read in a step are measured.
fn judge_elastic(scn: &mut Scn, cycler: usize) {
    let Some(summary) = scn.event(cycler, "summary") else { return };
    let elastic = list_of(&summary, "elastic").to_vec();
    let mut most_us = 0u64;
    for e in &elastic {
        let topic = str_of(e, "topic").to_string();
        let (got, busy, errors) = (u64_of(e, "got"), u64_of(e, "busy"), u64_of(e, "errors"));
        let name = topic.rsplit('/').next().unwrap_or_default().to_string();
        scn.metric(&format!("elastic_{name}_busy"), int(busy));
        most_us = most_us.max(u64_of(e, "max_read_us"));
        scn.check(
            &format!("the real-time chain reads the elastic writer of {topic}, bounded, without error"),
            got > 0 && errors == 0,
            format!("{got} read, {busy} busy, {errors} errors {}", str_of(e, "first_error")),
        );
    }
    scn.check("the chain read two elastic topics", elastic.len() == 2, format!("{}", elastic.len()));
    scn.metric("elastic_max_read_us", int(most_us));
}

/// A real-time chain under the same load while, in its domain (cromd running), the writer of
/// its input, a reader of its output and a bystander are killed and started again at random,
/// and two writers publish at 10 kHz: the chain is not disturbed.
pub fn rt_churn(scn: &mut Scn) -> Result<(), String> {
    let (hz, seconds, kernel_secs) =
        if scn.full() { (2000.0, full_secs(180.0), full_secs(60.0)) } else { (1000.0, 10.0, 5.0) };
    let priority = crom::rt::priority_for((1e9 / hz) as u64);
    let Some(tools) = tools(scn, Some(priority)) else { return Ok(()) };
    let (cpu, cpus) = choose_cpus()?;
    scn.start_cromd()?;
    let mut load = Load::start(scn, &tools.stress, &cpus)?;
    scn.metric("rt_cpu", int(cpu as u64));
    scn.metric("load", text(load.describe(scn.full())));
    // Two writers at 10 kHz and a reader of both, on topics of their own.
    let flood: Vec<String> = (0..2).map(|k| format!("/stress/rtc/flood{k}")).collect();
    let mut flooders = Vec::new();
    for (k, t) in flood.iter().enumerate() {
        flooders.push(scn.spawn(
            &format!("flood{k}"),
            "pubsub",
            writer_args(900 + k as u64, vec![port(t, 90 + k as u64, vec![])], 10_000.0),
        )?);
    }
    let ins: Vec<Value> = flood.iter().enumerate().map(|(k, t)| port(t, 90 + k as u64, vec![])).collect();
    let flood_reader = scn.spawn("flood_reader", "pubsub", reader_args(ins))?;
    // Elastic writers the chain reads in its cycle (D-177): one at 10 kHz like a busy /tf, one
    // whose messages grow, from 64 bytes to 64 KiB, like a writer of the gateway.
    let elastic = vec!["/stress/rtc/tf".to_string(), "/stress/rtc/grows".to_string()];
    let sizes = Value::List([64u64, 1024, 16 * 1024, 64 * 1024].iter().map(|n| int(*n)).collect());
    let grows = vec![("sizes", sizes), ("repeat", int(1500))];
    let tf_like = writer_args(910, vec![port(&elastic[0], 95, vec![])], 10_000.0);
    let elastic_writers = vec![
        scn.spawn("tf_like", "pubsub", tf_like)?,
        scn.spawn("grows", "pubsub", writer_args(911, vec![port(&elastic[1], 96, grows)], 1000.0))?,
    ];
    scn.expect_all(&flooders, "ready", secs(10.0))?;
    scn.expect_all(&elastic_writers, "ready", secs(10.0))?;
    scn.expect(flood_reader, "ready", secs(10.0))?;
    let tag = format!("hz{}", hz as u64);
    let (in_topic, out_topic) = (format!("/stress/rt/{tag}/in"), format!("/stress/rt/{tag}/out"));
    let (tin, tout) = (101u64, 102u64);
    let mut kills = (0u64, 0u64, 0u64);
    let mut next_id = 5000u64;
    let mut slowest_ready = Duration::ZERO;
    // What was done when, on the clock of the chain's stamps: to match its late cycles.
    let mut events: Vec<String> = Vec::new();
    let mut churn = |scn: &mut Scn, seconds: f64| -> Result<u64, String> {
        let end = Instant::now() + secs(seconds);
        let mut victim_reader: Option<usize> = None;
        let mut bystander: Option<usize> = None;
        let mut last_writer_id = 0u64;
        while Instant::now() < end {
            let pause = scn.rng.range(150, 600);
            std::thread::sleep(Duration::from_millis(pause).min(end.saturating_duration_since(Instant::now())));
            if Instant::now() >= end {
                break;
            }
            next_id += 1;
            let t = Instant::now();
            let kind = scn.rng.below(3);
            events.push(format!(
                "{} kill and start {} ({next_id})",
                now_ns(),
                ["input writer", "output reader", "bystander"][kind as usize]
            ));
            match kind {
                0 => {
                    // The writer of the chain's input: the chain finds the new one between cycles.
                    if let Some(i) = scn
                        .procs
                        .iter()
                        .rposition(|p| p.name.starts_with(&format!("writer_{tag}")) && p.status.is_none())
                    {
                        scn.kill(i);
                    }
                    let i = scn.spawn(
                        &format!("writer_{tag}_{next_id}"),
                        "pubsub",
                        writer_args(next_id, vec![fixed_port(&in_topic, tin)], 1000.0),
                    )?;
                    scn.expect(i, "ready", secs(10.0))?;
                    last_writer_id = next_id;
                    kills.0 += 1;
                }
                1 => {
                    // A reader of the chain's output: its place is given back by cromd.
                    if let Some(i) = victim_reader.take() {
                        scn.kill(i);
                        kills.1 += 1;
                    }
                    let i = scn.spawn(
                        &format!("victim_reader_{next_id}"),
                        "pubsub",
                        reader_args(vec![port(&out_topic, tout, vec![])]),
                    )?;
                    scn.expect(i, "ready", secs(10.0))?;
                    victim_reader = Some(i);
                }
                _ => {
                    // A bystander that writes and reads a topic of its own.
                    if let Some(i) = bystander.take() {
                        scn.kill(i);
                        kills.2 += 1;
                    }
                    let t = "/stress/rtc/bystander";
                    let args = Value::obj(vec![
                        ("id", int(next_id)),
                        ("go", Value::Bool(true)),
                        ("rate", Value::Num(2000.0)),
                        ("outs", Value::List(vec![port(t, 80, vec![])])),
                        ("ins", Value::List(vec![port(t, 80, vec![])])),
                    ]);
                    let i = scn.spawn(&format!("bystander_{next_id}"), "pubsub", args)?;
                    scn.expect(i, "ready", secs(10.0))?;
                    bystander = Some(i);
                }
            }
            slowest_ready = slowest_ready.max(t.elapsed());
            events.push(format!("{} ready ({next_id})", now_ns()));
        }
        Ok(last_writer_id)
    };
    let (mut readers, mut writers) = (Vec::new(), Vec::new());
    let round = rt_round(
        scn,
        &tools,
        &mut load,
        &tag,
        hz,
        seconds,
        kernel_secs,
        cpu,
        100,
        Some(&mut churn),
        &elastic,
        &mut readers,
        &mut writers,
    )?;
    let _ = std::fs::write(scn.dir.join("events.txt"), events.join("\n") + "\n");
    let Some(round) = round else { return Ok(()) };
    scn.metric("killed_input_writers", int(kills.0));
    scn.metric("killed_output_readers", int(kills.1));
    scn.metric("killed_bystanders", int(kills.2));
    scn.metric("slowest_restart_ready_ms", int(slowest_ready.as_millis() as u64));
    judge_elastic(scn, round.cycler);
    drop(load);
    judge_rounds(scn, &[round], cpu);
    let r = reads(scn, &readers, &writers);
    judge_reads(scn, &r, true);
    judge_writes(scn, &writers);
    for &f in flooders.iter().chain(&elastic_writers) {
        scn.send(f, "finish");
    }
    scn.expect_all(&elastic_writers, "done", secs(10.0))?;
    scn.expect_all(&flooders, "done", secs(10.0))?;
    scn.send(flood_reader, &format!("finish {}", pairs(&[(90, 900), (91, 901)]).line().trim_end()));
    scn.expect(flood_reader, "done", secs(15.0))?;
    let fr = reads(scn, &[flood_reader], &flooders);
    scn.check(
        "the 10 kHz writers and their reader: nothing torn, nothing out of order, no error",
        fr.bad == 0 && fr.order == 0 && fr.errors == 0 && fr.silent.is_empty() && fr.missing.is_empty(),
        format!("{} read, {} bad, {} out of order, {} errors", fr.got, fr.bad, fr.order, fr.errors),
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cycle(start: u64, end: u64, misses: u64) -> Sample {
        Sample { start, end, misses_before: misses, ..Sample::default() }
    }

    #[test]
    fn the_schedule_rebuilt_finds_the_late_cycles() {
        // 1 ms period; the third cycle works 1.5 ms: late, and the fourth starts at once.
        let p = 1_000_000;
        let s = vec![
            cycle(5_000, 105_000, 0),
            cycle(p + 6_000, p + 106_000, 0),
            cycle(2 * p + 5_000, 2 * p + 1_500_000, 0),
            cycle(2 * p + 1_510_000, 2 * p + 1_600_000, 1),
            cycle(4 * p + 5_000, 4 * p + 100_000, 1),
        ];
        let a = analyze(&s, p, p, 1, 0, BAND_NS, true);
        assert_eq!((a.late_sure, a.crom_late, a.ours_only, a.crom_only), (1, 1, 0, 0), "{:?}", a.disagreements);
        // The phase is the soonest start: 5 us after the instant is on time.
        assert_eq!(a.late.quantile(0.0), 0);
        // CROM not counting it is a disagreement.
        let a = analyze(
            &s.iter().map(|c| Sample { misses_before: 0, ..*c }).collect::<Vec<_>>(),
            p,
            p,
            0,
            0,
            BAND_NS,
            true,
        );
        assert_eq!(a.ours_only, 1);
    }

    #[test]
    fn whole_periods_that_went_by_are_skipped_as_crom_does() {
        let p = 1_000_000;
        let s = vec![cycle(0, 3_500_000, 0), cycle(3_500_100, 3_600_000, 1), cycle(4_000_010, 4_100_000, 1)];
        let a = analyze(&s, p, p, 1, 2, BAND_NS, true);
        assert_eq!(a.skipped, 2);
        assert_eq!(a.late_sure, 1);
    }

    #[test]
    fn a_first_cycle_that_reached_its_step_late_keeps_the_phase_of_crom() {
        // nonrt_under_load, seed 1: CROM began cycle 0 115.9 us late, its step came 900 us
        // later (CROM's took 1103 us, late); the next cycles start ~80 us after their instant.
        let (p, t) = (1_000_000u64, 50_000_000u64);
        let at = |k: u64, crom_late: u64, gap: u64, work: u64, misses: u64, skipped: u64| Sample {
            start: t + k * p + crom_late + gap,
            end: t + k * p + crom_late + gap + work,
            crom_late,
            misses_before: misses,
            skipped_before: skipped,
            ..Sample::default()
        };
        let mut s = vec![at(0, 115_900, 900_000, 93_000, 0, 0)];
        s.extend((1..20).map(|k| at(k, 64_000, 20_000, 90_000, 1, 0)));
        // Cycle 20 ends 2.2 periods after its instant: CROM drops one and starts cycle 22 at once.
        s.push(at(20, 64_000, 20_000, 2_116_000, 1, 0));
        s.push(at(22, 205_000, 20_000, 90_000, 2, 1));
        s.extend((23..40).map(|k| at(k, 64_000, 20_000, 90_000, 2, 1)));
        let a = analyze(&s, p, p, 2, 1, BAND_NS, false);
        assert_eq!((a.skipped, a.crom_skipped_told), (1, 1), "{:?}", a.disagreements);
        assert_eq!((a.crom_started_later, a.followed), (0, 0), "{:?}", a.disagreements);
        assert_eq!((a.late_sure, a.crom_late, a.ours_only), (2, 2, 0), "{:?}", a.disagreements);
    }

    // A cycle of a 2 ms schedule whose instant is `i`: CROM begins its stages `late` and
    // `late + 150 us` after it, our steps stamp `wait` and `act_wait` after those.
    fn on(i: u64, late: u64, wait: u64, act_wait: u64, misses: u64, skipped: u64) -> Sample {
        let start = i + late + wait;
        let act_start = i + late + wait + 150_000 + act_wait;
        Sample {
            start,
            end: act_start + 50_000,
            crom_late: late,
            act_start,
            act_late: act_start - act_wait - i,
            misses_before: misses,
            skipped_before: skipped,
            ..Sample::default()
        }
    }

    #[test]
    fn a_step_preempted_a_period_after_crom_began_its_cycle_is_no_period_dropped() {
        // nonrt_under_load, 500 Hz: the first step of cycle 10 came 2 ms after CROM began
        // it (CROM dropped nothing); its second step came at once.
        let (p, t) = (2_000_000u64, 50_000_000u64);
        let mut s: Vec<Sample> = (0..10).map(|k| on(t + k * p, 60_000, 20_000, 10_000, 0, 0)).collect();
        s.push(on(t + 10 * p, 60_000, 2_000_000, 10_000, 0, 0));
        s.push(on(t + 11 * p, 300_000, 20_000, 10_000, 1, 0));
        s.extend((12..20).map(|k| on(t + k * p, 60_000, 20_000, 10_000, 1, 0)));
        let a = analyze(&s, p, p, 1, 0, BAND_NS, false);
        assert_eq!((a.skipped, a.skipped_undecided, a.followed), (0, 0, 0), "{:?}", a.disagreements);
        assert_eq!(a.crom_started_later, 0, "{:?}", a.disagreements);
        // In the last cycle no later one bounds it: the second step bounds it alone.
        let mut last: Vec<Sample> = s[..10].to_vec();
        last.push(on(t + 10 * p, 60_000, 2_000_000, 10_000, 0, 0));
        let a = analyze(&last, p, p, 1, 0, BAND_NS, false);
        assert_eq!((a.skipped, a.skipped_undecided, a.followed), (0, 0, 0), "{:?}", a.disagreements);
    }

    #[test]
    fn a_period_crom_dropped_after_our_stamp_is_followed_and_decided() {
        // Cycle 9 ends 3.9 ms after its instant by our stamp; CROM ended it after 4 ms and
        // dropped the instant of cycle 11: cycle 10 starts at that of cycle 12.
        let (p, t) = (2_000_000u64, 50_000_000u64);
        let mut s: Vec<Sample> = (0..9).map(|k| on(t + k * p, 60_000, 20_000, 10_000, 0, 0)).collect();
        let mut slow = on(t + 9 * p, 60_000, 20_000, 10_000, 0, 0);
        slow.end = t + 9 * p + 3_900_000;
        s.push(slow);
        s.push(on(t + 11 * p, 150_000, 20_000, 10_000, 1, 1));
        s.extend((12..20).map(|k| on(t + k * p, 60_000, 20_000, 10_000, 1, 1)));
        let a = analyze(&s, p, p, 1, 1, BAND_NS, false);
        assert_eq!((a.skipped, a.skipped_undecided, a.followed), (1, 0, 1), "{:?}", a.disagreements);
        assert_eq!(a.crom_skipped_told, 1);
    }

    #[test]
    fn a_first_step_that_came_over_a_period_after_crom_began_keeps_the_phase_of_crom() {
        // nonrt_under_load, seed 1, 1000 Hz: CROM began cycle 0 98 us late and its first step
        // came 1.18 ms later (the second stage, 1.36 ms late, bounds it); cycle 20 ends 2.2 ms
        // after its instant: CROM drops the instant of cycle 21.
        let (p, t) = (1_000_000u64, 50_000_000u64);
        let mut s = vec![on(t, 98_000, 1_180_000, 10_000, 0, 0)];
        s.extend((1..20).map(|k| on(t + k * p, 64_000, 20_000, 10_000, 1, 0)));
        let mut slow = on(t + 20 * p, 64_000, 20_000, 10_000, 1, 0);
        slow.end = t + 20 * p + 2_200_000;
        s.push(slow);
        s.push(on(t + 22 * p, 205_000, 20_000, 10_000, 2, 1));
        s.extend((23..40).map(|k| on(t + k * p, 64_000, 20_000, 10_000, 2, 1)));
        let a = analyze(&s, p, p, 2, 1, BAND_NS, false);
        assert_eq!((a.skipped, a.skipped_undecided, a.crom_skipped_told), (1, 0, 1), "{:?}", a.disagreements);
        assert_eq!((a.crom_started_later, a.followed), (0, 0), "{:?}", a.disagreements);
    }

    #[test]
    fn no_period_is_skipped_after_the_cycle_that_asked_to_be_the_last() {
        // nonrt_under_load, 500 Hz: the last cycle ended 7.99 ms after its instant; CROM
        // counted the periods after it until it stopped counting them after the last cycle.
        let (p, t) = (2_000_000u64, 50_000_000u64);
        let mut s: Vec<Sample> = (0..10).map(|k| on(t + k * p, 60_000, 20_000, 10_000, 0, 0)).collect();
        let mut last = on(t + 10 * p, 60_000, 20_000, 10_000, 0, 0);
        last.end = t + 10 * p + 7_989_000;
        last.last = true;
        s.push(last);
        let a = analyze(&s, p, p, 1, 0, BAND_NS, false);
        assert_eq!((a.skipped, a.crom_late, a.late_sure), (0, 1, 1), "{:?}", a.disagreements);
        // A cycle that is not the last drops the instants that went by.
        s[10].last = false;
        assert_eq!(analyze(&s, p, p, 1, 2, BAND_NS, false).skipped, 2);
    }

    #[test]
    fn a_last_cycle_whose_two_steps_came_a_period_late_is_undecided() {
        // Both steps of the last cycle came over a period after CROM began them: nothing
        // after it says whether CROM dropped an instant before it.
        let (p, t) = (2_000_000u64, 50_000_000u64);
        let mut s: Vec<Sample> = (0..10).map(|k| on(t + k * p, 60_000, 20_000, 10_000, 0, 0)).collect();
        s.push(on(t + 10 * p, 60_000, 2_000_000, 2_000_000, 0, 0));
        let a = analyze(&s, p, p, 0, 0, BAND_NS, false);
        assert_eq!((a.skipped, a.skipped_undecided, a.followed), (1, 1, 1), "{:?}", a.disagreements);
    }

    #[test]
    fn cyclictest_histograms_are_read() {
        let out = "# Histogram\n000000 000000\n000002 000090\n000003 000009\n000045 000001\n# Total: 000000100\n\
                   # Min Latencies: 00002\n# Avg Latencies: 00002\n# Max Latencies: 00045\n# Histogram Overflows: 00000\n";
        let k = parse_cyclictest(out).unwrap();
        assert_eq!((k.samples, k.max_us, k.p99_us, k.overflows), (100, 45, 3, 0));
        assert!(parse_cyclictest("nothing").is_none());
        let line = "T: 0 (12345) P:80 I:1000 C:   5000 Min:      2 Act:    3 Avg:    3 Max:      61\n";
        assert_eq!(parse_cyclictest(line).unwrap().max_us, 61);
    }

    #[test]
    fn the_arguments_of_bare_are_checked() {
        let args = |s: &str| s.split_whitespace().map(String::from).collect::<Vec<_>>();
        let (cpu, priority, period, work, cycles) = bare_args(&args("5 80 1000 600 6000")).unwrap();
        assert_eq!((cpu, priority, cycles), (5, 80, 6000));
        assert_eq!((period, work), (Duration::from_micros(1000), Duration::from_micros(600)));
        // The limits are in.
        assert!(bare_args(&args("0 1 50 49 1")).is_ok());
        assert!(bare_args(&args("0 90 1000000 0 1000000")).is_ok());
        for bad in [
            "",
            "5 80 1000 600",
            "5 80 1000 600 6000 1",
            "x 80 1000 600 6000",
            "-1 80 1000 600 6000",
            "5 0 1000 600 6000",
            "5 91 1000 600 6000",
            "5 80 49 10 6000",
            "5 80 1000001 600 6000",
            "5 80 1000 1000 6000",
            "5 80 1000 600 0",
            "5 80 1000 600 1000001",
            "5 80 1000 600.5 6000",
        ] {
            assert!(bare_args(&args(bad)).is_err(), "{bad:?} taken");
        }
    }

    #[test]
    fn the_bare_cycle_counts_what_it_did() {
        // 20 instants of 2 ms, 100 us of work: no miss on any machine but a stalled one.
        let b = bare_cycle(
            Duration::from_millis(2),
            Duration::from_micros(100),
            None,
            20,
            secs(10.0),
            &AtomicBool::new(false),
        )
        .unwrap();
        assert_eq!(b.cycles + b.skipped, 20);
        assert_eq!(b.start.count(), b.cycles);
        // Work longer than the period: every cycle misses, starts late after the first, skips.
        let b = bare_cycle(
            Duration::from_millis(1),
            Duration::from_micros(2500),
            None,
            9,
            secs(10.0),
            &AtomicBool::new(false),
        )
        .unwrap();
        assert_eq!((b.missed, b.late_starts), (b.cycles, b.cycles));
        assert!(b.skipped >= b.cycles, "{b:?}");
        // Stopped before it starts: nothing.
        let b =
            bare_cycle(Duration::from_millis(1), Duration::ZERO, None, 9, secs(10.0), &AtomicBool::new(true)).unwrap();
        assert_eq!(b.cycles, 0);
        // A priority real time refuses is said.
        assert!(bare_cycle(
            Duration::from_millis(1),
            Duration::ZERO,
            Some((0, 0)),
            1,
            secs(1.0),
            &AtomicBool::new(false)
        )
        .is_err());
    }

    #[test]
    fn processor_lists_are_read() {
        assert_eq!(cpu_list("0-3,8,10-11\n"), vec![0, 1, 2, 3, 8, 10, 11]);
        assert_eq!(cpu_list(""), Vec::<usize>::new());
    }
}
