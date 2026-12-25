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

//! Duration: the workloads of scale and faults mixed for a long time, with the resource
//! watcher on (`watch`).

use crate::check::{judge_history_losses, judge_reads, judge_writes, reads};
use crate::faults::{dead_places, dead_slots};
use crate::fleet::{Level, Scn};
use crate::jsonl::{as_u64, int, list_of, str_of, text, u64_of, Value};
use crate::scale::{pairs, port};
use crate::watch::{period_for, Watcher};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

/// The longest soak: the whole bench at its full level fits in 8 hours.
pub const MOST: Duration = Duration::from_secs(8 * 3600);

static DURATION: OnceLock<Duration> = OnceLock::new();

fn secs(s: f64) -> Duration {
    Duration::from_secs_f64(s)
}

/// A duration as `<secs>`, `<n>s`, `<n>m` or `<n>h`; at most `MOST`.
pub fn parse_duration(s: &str) -> Result<Duration, String> {
    let (num, unit) = s.split_at(s.find(|c: char| !c.is_ascii_digit()).unwrap_or(s.len()));
    let n: u64 = num.parse().map_err(|_| format!("--duration {s}: a number, then s, m or h"))?;
    let d = match unit {
        "" | "s" => Duration::from_secs(n),
        "m" => Duration::from_secs(n.saturating_mul(60)),
        "h" => Duration::from_secs(n.saturating_mul(3600)),
        _ => return Err(format!("--duration {s}: a number, then s, m or h")),
    };
    if d < Duration::from_secs(30) {
        return Err(format!("--duration {s}: at least 30 s, to have a warm-up and a steady part"));
    }
    if d > MOST {
        return Err(format!("--duration {s}: at most 8 h"));
    }
    Ok(d)
}

/// The duration given with `--duration`, for every soak of the run.
pub fn set_duration(d: Duration) {
    let _ = DURATION.set(d);
}

/// How long the soak runs: as given, else 60 s quick and 2 h full.
pub fn duration(level: Level) -> Duration {
    DURATION.get().copied().unwrap_or(match level {
        Level::Quick => Duration::from_secs(60),
        Level::Full => Duration::from_secs(2 * 3600),
    })
}

/// Its budget: the duration, the start and the end.
pub fn budget(level: Level) -> Duration {
    let d = duration(level);
    d + Duration::from_secs(180) + d / 20
}

/// A churn of writers and readers killed and replaced, rounds of clients of a service, and
/// the daemon killed now and then, around writers, readers and a server that live the whole
/// run; then the invariants of those workloads, and resources bounded.
pub fn soak(scn: &mut Scn) -> Result<(), String> {
    let run = duration(scn.level);
    let watcher = Watcher::start(scn, period_for(run))?;
    scn.metric("duration_s", int(run.as_secs()));
    body(scn, &watcher, run)?;
    // Every process ended: what they leave and what they kept can be judged.
    watcher.finish(scn);
    Ok(())
}

struct Plan {
    churn_topics: u64,
    churn_readers: u64,
    small: u64,
    big: u64,
    requests: u64,
    pause_ms: (u64, u64),
}

fn body(scn: &mut Scn, watcher: &Watcher, run: Duration) -> Result<(), String> {
    let plan = if scn.full() {
        Plan { churn_topics: 4, churn_readers: 4, small: 16 << 10, big: 1 << 20, requests: 200, pause_ms: (200, 1500) }
    } else {
        Plan { churn_topics: 3, churn_readers: 3, small: 4 << 10, big: 256 << 10, requests: 50, pause_ms: (50, 300) }
    };
    scn.start_cromd()?;
    let start = Instant::now();
    let warm = (run / 4).clamp(Duration::from_secs(10), Duration::from_secs(20 * 60));
    let (hist, fixed) = ("/stress/soak/hist", "/stress/soak/fixed");
    let churn = |k: u64| format!("/stress/soak/c{k}");
    let mut topics = vec![hist.to_string(), fixed.to_string()];
    topics.extend((0..plan.churn_topics).map(churn));
    // Few places: a place a dead reader keeps soon refuses a new one.
    let places = 2 + plan.churn_readers + 2;
    // What lives the whole run: a writer with history and in place, two readers, a server.
    let stable_outs = vec![
        port(hist, 0, vec![("history", int(256)), ("min", int(64)), ("max", int(1024)), ("max_readers", int(places))]),
        port(
            fixed,
            1,
            vec![
                ("fixed", Value::Bool(true)),
                ("capacity", int(64 << 10)),
                ("in_place", Value::Bool(true)),
                // Few distinct sizes: the readers count each one.
                ("min", int((64 << 10) - 1023)),
                ("max", int(64 << 10)),
                ("max_readers", int(places)),
            ],
        ),
    ];
    let pubw = scn.spawn(
        "pub",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(200.0)),
            ("outs", Value::List(stable_outs)),
            ("finish_secs", Value::Num(5.0)),
        ]),
    )?;
    let server = scn.spawn(
        "server",
        "server",
        Value::obj(vec![
            ("services", Value::List(vec![text("/stress/soak/svc")])),
            ("max_readers", int(24)),
            ("history", int(4096)),
        ]),
    )?;
    scn.expect(pubw, "ready", secs(20.0))?;
    scn.expect(server, "ready", secs(20.0))?;
    // Writers of the churn topics, half fixed in place, half elastic. Few distinct sizes: the
    // readers count each one, and that count must not be what grows.
    let ladder: Vec<Value> =
        std::iter::successors(Some(plan.small), |s| (*s < plan.big).then(|| (s * 4).min(plan.big))).map(int).collect();
    let writer_args = |k: u64, id: u64| {
        let mut more = vec![("max_readers", int(places))];
        if k % 2 == 0 {
            more.extend([
                ("min", int(plan.big - 1023)),
                ("max", int(plan.big)),
                ("fixed", Value::Bool(true)),
                ("capacity", int(plan.big)),
                ("in_place", Value::Bool(true)),
            ]);
        } else {
            // Elastic with history, growing up a ladder of sizes, then held at the largest:
            // what it kept moves with it each time it grows (D-165).
            more.extend([("history", int(16)), ("sizes", Value::List(ladder.clone())), ("repeat", int(25))]);
        }
        Value::obj(vec![
            ("id", int(id)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(500.0)),
            ("outs", Value::List(vec![port(&churn(k), 10 + k, more)])),
            ("finish_secs", Value::Num(2.0)),
        ])
    };
    let mut next_id = 100u64;
    let mut writers: Vec<(u64, u64, usize)> = Vec::new();
    for k in 0..plan.churn_topics {
        let i = start_writer(scn, k, next_id, &writer_args)?;
        writers.push((k, next_id, i));
        next_id += 1;
    }
    let ins = |mode: &str| {
        let mut v = vec![port(hist, 0, vec![("mode", text(mode))]), port(fixed, 1, vec![])];
        v.extend((0..plan.churn_topics).map(|k| port(&churn(k), 10 + k, vec![("mode", text(mode))])));
        Value::List(v)
    };
    let reader_args =
        |mode: &str| Value::obj(vec![("id", int(0)), ("ins", ins(mode)), ("finish_secs", Value::Num(20.0))]);
    let sub_drain = scn.spawn("sub_drain", "pubsub", reader_args("drain"))?;
    let sub_take = scn.spawn("sub_take", "pubsub", reader_args("take"))?;
    let mut next_reader = 0u64;
    let mut readers = Vec::new();
    for _ in 0..plan.churn_readers {
        readers.push(scn.spawn(&format!("cr{next_reader}"), "pubsub", reader_args("take"))?);
        next_reader += 1;
    }
    scn.expect_all(&[sub_drain, sub_take], "ready", secs(30.0))?;
    scn.expect_all(&readers, "ready", secs(30.0))?;
    let stable = [pubw, server, sub_drain, sub_take];
    // The daemon is killed early, so that the last one lives long enough to be judged.
    let daemon_at: Vec<Duration> = if scn.full() {
        (1..).map(|k| Duration::from_secs(600 * k)).take_while(|t| *t < run * 2 / 5).collect()
    } else {
        vec![run * 12 / 100, run * 30 / 100]
    };
    let mut daemon_next = 0usize;
    let (mut writer_kills, mut reader_kills, mut rounds) = (0u64, 0u64, 0u64);
    let (mut most_dead, mut slowest_ready) = (0usize, Duration::ZERO);
    let mut problems: Vec<String> = Vec::new();
    let mut clients: Vec<usize> = Vec::new();
    let mut steady = false;
    while start.elapsed() < run {
        if !steady && start.elapsed() >= warm {
            watcher.steady_from_now();
            steady = true;
        }
        if daemon_at.get(daemon_next).is_some_and(|t| start.elapsed() >= *t) {
            daemon_next += 1;
            let k = daemon_next;
            // No daemon: a writer and a reader die meanwhile; data still flows.
            let got = |scn: &mut Scn| -> Result<u64, String> {
                Ok(scn.status(sub_take)?.get("got").and_then(Value::as_list).map_or(0, |l| l.iter().map(as_u64).sum()))
            };
            let before = got(scn)?;
            scn.kill_cromd();
            let at = scn.rng.below(writers.len() as u64) as usize;
            kill_writer(scn, &mut writers, at, &mut next_id, &writer_args)?;
            let at = scn.rng.below(readers.len() as u64) as usize;
            slowest_ready = slowest_ready.max(kill_reader(scn, &mut readers, at, &mut next_reader, &reader_args)?);
            writer_kills += 1;
            reader_kills += 1;
            scn.run_for(secs(0.3), &stable)?;
            let after = got(scn)?;
            if after <= before {
                problems.push(format!("daemon kill {k}: no data without the daemon ({before} -> {after})"));
            }
            scn.start_cromd().map_err(|e| format!("daemon kill {k}: cromd did not start again: {e}"))?;
            let left = wait_taken_back(scn, &topics, secs(10.0));
            if left != (0, 0) {
                problems.push(format!(
                    "daemon kill {k}: 10 s after the restart, {} dead slot(s) and {} dead place(s) left",
                    left.0, left.1
                ));
            }
            continue;
        }
        let pause = scn.rng.range(plan.pause_ms.0, plan.pause_ms.1);
        scn.run_for(Duration::from_millis(pause), &stable)?;
        match scn.rng.below(100) {
            0..=39 => {
                let at = scn.rng.below(writers.len() as u64) as usize;
                kill_writer(scn, &mut writers, at, &mut next_id, &writer_args)?;
                writer_kills += 1;
            }
            40..=74 => {
                let at = scn.rng.below(readers.len() as u64) as usize;
                slowest_ready = slowest_ready.max(kill_reader(scn, &mut readers, at, &mut next_reader, &reader_args)?);
                reader_kills += 1;
            }
            75..=94 => {
                // A process of clients is born, asks and dies; the server stays.
                let c = scn.spawn(
                    &format!("client{rounds}"),
                    "client",
                    Value::obj(vec![
                        ("services", Value::List(vec![text("/stress/soak/svc")])),
                        ("clients", int(4)),
                        ("requests", int(plan.requests)),
                        ("window", int(8)),
                        ("id", int(1 + rounds * 8)),
                        ("stall_secs", int(15)),
                    ]),
                )?;
                rounds += 1;
                scn.expect(c, "ready", secs(30.0))?;
                scn.send(c, "go");
                scn.expect(c, "done", secs(60.0))?;
                if !scn.stop(c, secs(10.0)) {
                    problems.push(format!("{} did not end cleanly", scn.procs[c].name));
                }
                clients.push(c);
            }
            _ => {
                let dead: usize = topics.iter().map(|t| dead_slots(scn, t) + dead_places(scn, t)).sum();
                most_dead = most_dead.max(dead);
            }
        }
    }
    watcher.steady_until_now();
    let left = wait_taken_back(scn, &topics, secs(5.0));
    scn.check(
        "the slots and places of killed writers and readers are taken back",
        left == (0, 0),
        format!("{} dead slot(s), {} dead place(s) 5 s after the last kill", left.0, left.1),
    );
    scn.check(
        "data flows without the daemon, and a daemon started again cleans after the dead",
        problems.iter().all(|p| !p.starts_with("daemon")),
        if problems.is_empty() { format!("{daemon_next} daemon kills") } else { problems.join("; ") },
    );
    // The end: last messages, then what every reader saw.
    let all_writers: Vec<usize> = std::iter::once(pubw).chain(writers.iter().map(|w| w.2)).collect();
    for &i in &all_writers {
        scn.send(i, "finish");
    }
    scn.expect_all(&all_writers, "done", secs(30.0))?;
    let mut expect: Vec<(u64, u64)> = vec![(0, 1), (1, 1)];
    expect.extend(writers.iter().map(|w| (10 + w.0, w.1)));
    let cmd = format!("finish {}", pairs(&expect).line().trim_end());
    let all_readers: Vec<usize> = [sub_drain, sub_take].into_iter().chain(readers.iter().copied()).collect();
    scn.send_all(&all_readers, &cmd);
    scn.expect_all(&all_readers, "done", secs(40.0))?;
    let r = reads(scn, &all_readers, &all_writers);
    judge_reads(scn, &r, true);
    // The topic of the writer that lives all along, with history: every skip counted (D-171).
    judge_history_losses(scn, &r, &[0]);
    judge_writes(scn, &all_writers);
    if let Some(s) = scn.event(sub_drain, "summary") {
        let gaps: u64 = list_of(&s, "ins").iter().filter(|i| u64_of(i, "tid") == 0).map(|i| u64_of(i, "gaps")).sum();
        scn.metric("history_topic_gaps_while_draining", int(gaps));
    }
    // Every request of every round answered once, rightly; the server served them all.
    scn.stop(server, secs(10.0));
    let (mut want, mut sent, mut answered, mut wrong, mut unexpected, mut lost, mut errors) = (0, 0, 0, 0, 0, 0, 0);
    let mut first = String::new();
    for &c in &clients {
        let Some(v) = scn.event(c, "summary") else {
            problems.push(format!("{} left no summary", scn.procs[c].name));
            continue;
        };
        want += u64_of(&v, "requests");
        sent += u64_of(&v, "sent");
        answered += u64_of(&v, "answered");
        wrong += u64_of(&v, "wrong");
        unexpected += u64_of(&v, "unexpected");
        lost += u64_of(&v, "lost");
        errors += u64_of(&v, "errors");
        if first.is_empty() {
            first = str_of(&v, "first_error").to_string();
        }
    }
    let (served, server_errors) = match scn.event(server, "final") {
        Some(v) => (list_of(&v, "served").iter().map(as_u64).sum::<u64>(), u64_of(&v, "errors")),
        None => (0, 1),
    };
    let total = rounds * 4 * plan.requests;
    scn.check(
        "every request answered exactly once, with the right answer",
        want == total && answered == total && wrong == 0 && unexpected == 0 && lost == 0,
        format!(
            "{answered} of {total} answered in {rounds} rounds, {wrong} wrong, {unexpected} unexpected, {lost} lost"
        ),
    );
    scn.check("every request sent served once", served == sent, format!("{served} served of {sent} sent"));
    scn.check(
        "no error asking or serving",
        errors == 0 && server_errors == 0,
        format!("{errors} {server_errors} {first}"),
    );
    let others: Vec<&String> = problems.iter().filter(|p| !p.starts_with("daemon")).collect();
    scn.check(
        "every client process ended cleanly and left its summary",
        others.is_empty(),
        others.iter().map(|s| s.as_str()).collect::<Vec<_>>().join("; "),
    );
    scn.metric("writer_kills", int(writer_kills));
    scn.metric("reader_kills", int(reader_kills));
    scn.metric("daemon_kills", int(daemon_next as u64));
    scn.metric("client_rounds", int(rounds));
    scn.metric("most_dead_slots_and_places_seen", int(most_dead as u64));
    scn.metric("slowest_new_reader_ready_ms", int(slowest_ready.as_millis() as u64));
    // Everything ends when told; the daemon cleans after the killed ones, then leaves.
    scn.stop_all(secs(10.0));
    let left = scn.wait_clean(secs(15.0));
    scn.check(
        "the daemon cleaned the domain after the processes",
        left.is_empty(),
        if left.is_empty() { "nothing left".to_string() } else { format!("{} left: {}", left.len(), left.join(", ")) },
    );
    let stopped = scn.stop_cromd();
    scn.check("cromd stopped when asked", stopped, if stopped { "" } else { "killed after 10 s" });
    Ok(())
}

// Kills churn writer `at` and starts another on its topic.
fn kill_writer(
    scn: &mut Scn,
    writers: &mut [(u64, u64, usize)],
    at: usize,
    next_id: &mut u64,
    args: &dyn Fn(u64, u64) -> Value,
) -> Result<(), String> {
    let (k, _, victim) = writers[at];
    scn.kill(victim);
    let i = start_writer(scn, k, *next_id, args)?;
    writers[at] = (k, *next_id, i);
    *next_id += 1;
    Ok(())
}

// Starts churn writer `id` on topic `k`; an elastic one, once grown, holds its largest size.
fn start_writer(scn: &mut Scn, k: u64, id: u64, args: &dyn Fn(u64, u64) -> Value) -> Result<usize, String> {
    let i = scn.spawn(&format!("cw{id}"), "pubsub", args(k, id))?;
    scn.expect(i, "ready", secs(20.0))?;
    if k % 2 == 1 {
        scn.expect(i, "sizes_done", secs(20.0))?;
        scn.send(i, "hold");
    }
    Ok(i)
}

// Kills churn reader `at` and starts another; how long the new one took to read.
fn kill_reader(
    scn: &mut Scn,
    readers: &mut [usize],
    at: usize,
    next: &mut u64,
    args: &dyn Fn(&str) -> Value,
) -> Result<Duration, String> {
    scn.kill(readers[at]);
    let i = scn.spawn(&format!("cr{next}"), "pubsub", args("take"))?;
    *next += 1;
    readers[at] = i;
    let t = Instant::now();
    scn.expect(i, "ready", secs(15.0)).map_err(|e| format!("a new reader never read: {e}"))?;
    Ok(t.elapsed())
}

// Waits up to `timeout` for no slot of a dead writer and no place of a dead reader in
// `topics`; how many are left.
fn wait_taken_back(scn: &Scn, topics: &[String], timeout: Duration) -> (usize, usize) {
    let deadline = Instant::now() + timeout;
    loop {
        let slots: usize = topics.iter().map(|t| dead_slots(scn, t)).sum();
        let places: usize = topics.iter().map(|t| dead_places(scn, t)).sum();
        if (slots, places) == (0, 0) || Instant::now() >= deadline {
            return (slots, places);
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn durations_parse_with_units_and_are_capped() {
        assert_eq!(parse_duration("90"), Ok(Duration::from_secs(90)));
        assert_eq!(parse_duration("45s"), Ok(Duration::from_secs(45)));
        assert_eq!(parse_duration("10m"), Ok(Duration::from_secs(600)));
        assert_eq!(parse_duration("2h"), Ok(Duration::from_secs(7200)));
        assert_eq!(parse_duration("8h"), Ok(MOST));
        assert!(parse_duration("9h").is_err());
        assert!(parse_duration("481m").is_err());
        assert!(parse_duration("29").is_err());
        assert!(parse_duration("10d").is_err());
        assert!(parse_duration("m").is_err());
        assert!(parse_duration("").is_err());
        assert!(parse_duration("99999999999999999999h").is_err());
    }
}
