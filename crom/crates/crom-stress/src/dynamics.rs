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

//! Dynamics: topics remapped all the time under load, components born and dying in a
//! loop, life-cycle transitions at 100 Hz, parameters changed as fast as they are taken,
//! and modes asked faster than they are reached.

use crate::check::{judge_reads, judge_writes, reads};
use crate::fleet::Scn;
use crate::jsonl::{self, as_u64, int, list_of, str_of, text, u64_of, Value};
use crate::scale::{pairs, port};
use std::collections::{BTreeMap, HashMap};
use std::time::{Duration, Instant};

fn secs(s: f64) -> Duration {
    Duration::from_secs_f64(s)
}

fn strs(v: &[String]) -> Value {
    Value::List(v.iter().map(|s| text(s.clone())).collect())
}

fn range(lo: u64, hi: u64) -> Value {
    Value::List(vec![int(lo), int(hi)])
}

// Every event `ev` in the log of worker `i`.
fn events(scn: &Scn, i: usize, ev: &str) -> Vec<Value> {
    jsonl::read(&scn.procs[i].log).into_iter().filter(|v| str_of(v, "ev") == ev).collect()
}

// A count of a map of counts (`{"activate": 3, ...}`), by name.
fn count_of(v: &Value, map: &str, name: &str) -> u64 {
    v.get(map).map_or(0, |m| u64_of(m, name))
}

fn total_of(v: &Value, map: &str) -> u64 {
    match v.get(map) {
        Some(Value::Obj(kinds)) => kinds.iter().map(|(_, n)| as_u64(n)).sum(),
        _ => 0,
    }
}

// The few first, joined.
fn few(v: &[String]) -> String {
    let shown: Vec<&str> = v.iter().take(4).map(String::as_str).collect();
    format!("{}{}", shown.join("; "), if v.len() > 4 { "; ..." } else { "" })
}

// Waits for `calm <tid>` of worker `i`: the topic it stays on.
fn calm(scn: &mut Scn, i: usize) -> Result<u64, String> {
    scn.send(i, "calm");
    let line = scn.expect(i, "calm", secs(10.0))?;
    line.split_whitespace().nth(1).and_then(|t| t.parse().ok()).ok_or(format!("{line}: no topic"))
}

/// Writers move between topics and readers switch, by themselves and asked from outside,
/// while data flows.
pub fn remap_storm(scn: &mut Scn) -> Result<(), String> {
    let (k, nmovers, nself, nled, run) = if scn.full() { (6u64, 8u64, 6u64, 3u64, 600.0) } else { (4, 4, 3, 2, 4.0) };
    let (rate, history) = (500.0, 256u64);
    let topics: Vec<String> = (0..k).map(|i| format!("/stress/rs/t{i}")).collect();
    let mut movers = Vec::new();
    for m in 0..nmovers {
        // Half elastic (they grow, and move their history), half fixed and written in place.
        let mut f = vec![
            ("id", int(m + 1)),
            ("topics", strs(&topics)),
            ("start", int(m % k)),
            ("rate", Value::Num(rate)),
            ("history", int(history)),
            ("min", int(64)),
            ("max", int(4096)),
            ("move_ms", range(40, 250)),
        ];
        if m % 2 == 1 {
            f.extend([("fixed", Value::Bool(true)), ("capacity", int(4096))]);
        }
        movers.push(scn.spawn(&format!("mover{m}"), "mover", Value::obj(f))?);
    }
    let reader = |mode: &str, start: u64| {
        Value::obj(vec![
            ("topics", strs(&topics)),
            ("start", int(start)),
            ("mode", text(mode)),
            ("switch_ms", range(40, 250)),
            ("when_ready_every", int(3)),
        ])
    };
    let mut selves = Vec::new();
    for r in 0..nself {
        selves.push(scn.spawn(&format!("self{r}"), "switcher", reader("self", r % k))?);
    }
    let mut leds = Vec::new();
    for r in 0..nled {
        leds.push(scn.spawn(&format!("led{r}"), "switcher", reader("led", (r + 1) % k))?);
    }
    let all: Vec<usize> = movers.iter().chain(&selves).chain(&leds).copied().collect();
    scn.expect_all(&all, "ready", secs(30.0))?;
    let readers: Vec<usize> = selves.iter().chain(&leds).copied().collect();
    let mut go: Vec<usize> = movers.clone();
    go.extend(&selves);
    scn.send_all(&go, "go");
    // The readers led from outside, moved by this process (`crom remap`).
    let domain = scn.domain();
    let mut led_at: Vec<u64> = (0..nled).map(|r| (r + 1) % k).collect();
    let mut led_asked: Vec<Vec<u64>> = vec![Vec::new(); nled as usize];
    let (mut remap_errors, mut first_remap_error, mut slowest_remap) = (0u64, String::new(), Duration::ZERO);
    let start = Instant::now();
    let mut steady = false;
    while start.elapsed() < secs(run) {
        let pause = scn.rng.range(30, 200);
        scn.run_for(Duration::from_millis(pause), &all)?;
        if !steady && start.elapsed() > secs(run / 3.0) {
            scn.steady_from_now();
            steady = true;
        }
        let r = scn.rng.below(nled) as usize;
        let to = (led_at[r] + 1 + scn.rng.below(k - 1)) % k;
        let declared = topics[((r as u64) + 1) as usize % k as usize].clone();
        let t = Instant::now();
        let rule = [(declared.as_str(), topics[to as usize].as_str())];
        match crom::remote::remap(&domain, &format!("/led{r}"), &rule, None, secs(5.0)) {
            Ok(_) => {
                led_at[r] = to;
                led_asked[r].push(to);
            }
            Err(e) => {
                remap_errors += 1;
                if first_remap_error.is_empty() {
                    first_remap_error = format!("led{r}: {e}");
                }
            }
        }
        slowest_remap = slowest_remap.max(t.elapsed());
    }
    scn.steady_until_now();
    // Calm: nobody moves any more; where each one stays.
    let mut final_tid: HashMap<usize, u64> = HashMap::new();
    for &i in movers.iter().chain(&selves) {
        final_tid.insert(i, calm(scn, i)?);
    }
    for (r, &i) in leds.iter().enumerate() {
        final_tid.insert(i, led_at[r]);
    }
    scn.send_all(&movers, "finish");
    scn.expect_all(&movers, "done", secs(20.0))?;
    for &i in &readers {
        let want: Vec<(u64, u64)> = movers
            .iter()
            .enumerate()
            .filter(|(_, m)| final_tid[m] == final_tid[&i])
            .map(|(n, _)| (final_tid[&i], n as u64 + 1))
            .collect();
        scn.send(i, &format!("finish {}", pairs(&want).line().trim_end()));
    }
    scn.expect_all(&readers, "done", secs(30.0))?;
    judge_switchers(scn, &readers);
    // Every remap asked from outside made, and seen by its reader, in order.
    let mut unseen = Vec::new();
    for (r, &i) in leds.iter().enumerate() {
        let said = scn.event(i, "summary").map(|v| list_of(&v, "led_tids").iter().map(as_u64).collect::<Vec<_>>());
        if said.as_ref() != Some(&led_asked[r]) {
            unseen.push(format!("led{r}: asked {:?}, saw {:?}", led_asked[r], said.unwrap_or_default()));
        }
    }
    let asked: usize = led_asked.iter().map(Vec::len).sum();
    scn.check(
        "every remap asked from outside is made at once",
        remap_errors == 0,
        format!("{asked} made, {remap_errors} failed {first_remap_error}"),
    );
    scn.check(
        "every reader moved from outside switched exactly as asked, in order",
        unseen.is_empty(),
        if unseen.is_empty() { format!("{asked} switches") } else { few(&unseen) },
    );
    judge_visits(scn, &movers, &readers, (history as f64 / rate * 1e9) as u64);
    judge_movers(scn, &movers);
    scn.metric("topics", int(k));
    scn.metric("slowest_outside_remap_ms", int(slowest_remap.as_millis() as u64));
    Ok(())
}

// What the readers that switch saw, each on its own.
fn judge_switchers(scn: &mut Scn, readers: &[usize]) {
    let (mut got, mut bad, mut wrong, mut order, mut errors, mut switch_errors) = (0, 0, 0, 0, 0, 0);
    let (mut switches, mut not_ready, mut firsts, mut missing, mut silent) = (0, 0, Vec::new(), Vec::new(), Vec::new());
    for &i in readers {
        let name = scn.procs[i].name.clone();
        let Some(s) = scn.event(i, "summary") else {
            silent.push(name);
            continue;
        };
        got += u64_of(&s, "got");
        bad += u64_of(&s, "bad");
        wrong += u64_of(&s, "wrong_topic");
        order += u64_of(&s, "dup") + u64_of(&s, "back");
        errors += u64_of(&s, "errors");
        switch_errors += u64_of(&s, "switch_errors");
        switches += u64_of(&s, "switches") + u64_of(&s, "led_switches");
        not_ready += u64_of(&s, "not_ready");
        for key in ["first_bad", "first_wrong", "first_error"] {
            if !str_of(&s, key).is_empty() {
                firsts.push(format!("{name}: {}", str_of(&s, key)));
            }
        }
        if u64_of(&s, "dup") + u64_of(&s, "back") > 0 {
            firsts.push(format!("{name}: {} repeated, {} back", u64_of(&s, "dup"), u64_of(&s, "back")));
        }
        for m in list_of(&s, "missing_finals") {
            missing.push(format!("{name}: {}", m.line().trim_end()));
        }
    }
    scn.check("no torn or corrupt message read", bad == 0, format!("{got} read, {bad} bad {}", few(&firsts)));
    scn.check(
        "after a switch only the new topic is read, and no message of another topic",
        wrong == 0,
        format!("{wrong} of another topic {}", few(&firsts)),
    );
    scn.check(
        "numbers grow per writer and visit within a stay on a topic",
        order == 0,
        format!("{order} out of order"),
    );
    scn.check(
        "no error reading or switching",
        errors == 0 && switch_errors == 0,
        format!("{errors} reading, {switch_errors} switching {}", few(&firsts)),
    );
    scn.check("every reader left its summary", silent.is_empty(), silent.join(", "));
    scn.check(
        "every reader saw the last message of the writers on its last topic",
        missing.is_empty(),
        if missing.is_empty() { "all seen".into() } else { few(&missing) },
    );
    scn.metric("messages_read", int(got));
    scn.metric("reader_switches", int(switches));
    scn.metric("switches_when_ready_without_data", int(not_ready));
}

// Visits of writers against stays of readers: a visit that began after a reader came to its
// topic and ended before it left was read whole (CROM: a writer that appears while a reader
// is there gives it all it writes, with history); and within a stay nothing is skipped.
// Excused, and counted: a reader that did not look for longer than the slot of the visit
// lived or the history covers.
fn judge_visits(scn: &mut Scn, movers: &[usize], readers: &[usize], covered_ns: u64) {
    let mut visits: Vec<(u64, u64, u64, u64, u64, u64, u64)> = Vec::new();
    for &i in movers {
        let id = scn.event(i, "summary").map_or(0, |s| u64_of(&s, "id"));
        for v in events(scn, i, "visit") {
            visits.push((
                id,
                u64_of(&v, "tid"),
                u64_of(&v, "visit"),
                u64_of(&v, "t0"),
                u64_of(&v, "up"),
                u64_of(&v, "t1"),
                u64_of(&v, "last"),
            ));
        }
    }
    let (mut inside, mut whole, mut excused, mut broken) = (0u64, 0u64, 0u64, Vec::new());
    let (mut gaps, mut gaps_excused, mut stays) = (0u64, 0u64, 0u64);
    for &i in readers {
        let name = scn.procs[i].name.clone();
        for a in events(scn, i, "attach") {
            stays += 1;
            let (tid, t0, t1) = (u64_of(&a, "tid"), u64_of(&a, "t0"), u64_of(&a, "t1"));
            let maxgap = u64_of(&a, "maxgap_us") * 1000;
            if maxgap < covered_ns {
                gaps += u64_of(&a, "gaps");
            } else {
                gaps_excused += u64_of(&a, "gaps");
            }
            let seen: HashMap<(u64, u64), (u64, u64, u64)> = list_of(&a, "seen")
                .iter()
                .filter_map(|s| match s.as_list() {
                    Some([w, v, f, l, n]) => Some(((as_u64(w), as_u64(v)), (as_u64(f), as_u64(l), as_u64(n)))),
                    _ => None,
                })
                .collect();
            for &(w, vtid, visit, v0, up, v1, last) in &visits {
                if vtid != tid || v0 <= t0 || v1 >= t1 || last == 0 {
                    continue;
                }
                inside += 1;
                let got = seen.get(&(w, visit)).copied();
                if got == Some((1, last, last)) {
                    whole += 1;
                } else if maxgap >= covered_ns.min(v1.saturating_sub(up)) {
                    excused += 1;
                } else {
                    broken.push(format!(
                        "{name} on t{tid}: writer {w} visit {visit} ({last} written, {} ms) read as {got:?} (first, last, count)",
                        (v1 - v0) / 1_000_000
                    ));
                }
            }
        }
    }
    scn.check(
        "a visit of a writer within a stay of a reader is read whole",
        broken.is_empty(),
        if broken.is_empty() {
            format!("{whole} of {inside} whole, {excused} excused (the reader did not look in time)")
        } else {
            format!("{} broken: {}", broken.len(), few(&broken))
        },
    );
    scn.check(
        "nothing skipped within a visit while the reader looks in time (history)",
        gaps == 0,
        format!("{gaps} skipped; {gaps_excused} skipped by readers that did not look in time"),
    );
    scn.metric("writer_visits", int(visits.len() as u64));
    scn.metric("reader_stays", int(stays));
    scn.metric("visits_within_stays", int(inside));
    scn.metric("visits_excused", int(excused));
}

fn judge_movers(scn: &mut Scn, movers: &[usize]) {
    let (mut written, mut errors, mut moves, mut slowest, mut first) = (0, 0, 0, 0, String::new());
    for &i in movers {
        let Some(s) = scn.event(i, "summary") else { continue };
        written += u64_of(&s, "written");
        errors += u64_of(&s, "errors") + u64_of(&s, "move_errors");
        moves += u64_of(&s, "moves");
        slowest = slowest.max(u64_of(&s, "max_set_us"));
        if first.is_empty() {
            first = str_of(&s, "first_error").to_string();
        }
    }
    scn.check(
        "every write and every move succeeded",
        errors == 0,
        format!("{written} written, {moves} moves, {errors} failed {first}"),
    );
    scn.metric("messages_written", int(written));
    scn.metric("writer_moves", int(moves));
    scn.metric("slowest_write_us", int(slowest));
}

// The longest stretch, in ms, in which the reader `i` read nothing new, by its stats.
fn longest_stall(scn: &Scn, i: usize) -> u64 {
    let (mut last_t, mut last_got, mut worst) = (None::<u64>, 0u64, 0u64);
    for s in events(scn, i, "stats") {
        let (t, got) = (u64_of(&s, "t_ms"), u64_of(&s, "got"));
        match last_t {
            None if got > 0 => last_t = Some(t),
            Some(since) if got > last_got => {
                worst = worst.max(t - since);
                last_t = Some(t);
            }
            Some(since) => worst = worst.max(t - since),
            None => {}
        }
        last_got = got;
    }
    worst
}

/// Processes born and dying in a loop (some killed), and components made and dropped in a
/// long-lived process, while others write, read, serve and ask.
pub fn churn(scn: &mut Scn) -> Result<(), String> {
    scn.start_cromd()?;
    let (total, at_once, kill_one_in) = if scn.full() { (3000u64, 8usize, 4u64) } else { (40, 4, 4) };
    let (data, svc) = ("/stress/ch/data", "/stress/ch/svc");
    let etopics: Vec<String> = (0..4).map(|i| format!("/stress/ch/e{i}")).collect();
    let writer = scn.spawn(
        "writer",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(500.0)),
            ("outs", Value::List(vec![port(data, 0, vec![])])),
        ]),
    )?;
    let reader = scn.spawn(
        "reader",
        "pubsub",
        Value::obj(vec![("id", int(0)), ("ins", Value::List(vec![port(data, 0, vec![])])), ("stats_ms", int(200))]),
    )?;
    let server = scn.spawn(
        "server",
        "server",
        // As it comes: each client is answered on a topic of its own (D-171), so no history
        // has to hold the answers to the others.
        Value::obj(vec![("services", strs(&[svc.to_string()]))]),
    )?;
    scn.expect(server, "ready", secs(20.0))?;
    let asker =
        scn.spawn("asker", "asker", Value::obj(vec![("service", text(svc)), ("window", int(4)), ("id", int(1))]))?;
    let churner = scn.spawn(
        "churner",
        "churner",
        Value::obj(vec![("data", text(data)), ("service", text(svc)), ("warm", int(20))]),
    )?;
    scn.fds_checked_inside("churner");
    let ereader = scn.spawn(
        "ereader",
        "switcher",
        Value::obj(vec![("topics", strs(&etopics)), ("mode", text("self")), ("switch_ms", range(30, 150))]),
    )?;
    let lasting = [writer, reader, server, asker, churner, ereader];
    scn.expect_all(&[writer, reader, asker, churner, ereader], "ready", secs(30.0))?;
    scn.send_all(&[churner, ereader], "go");
    // The daemon watches every live process with a descriptor of its own (a pidfd): up to
    // `at_once` born ones, and as many dead it has not noticed yet.
    scn.fds_follow_processes("cromd", 2 * at_once as u64);
    // The server holds the reply topic of each live client (its memory and its history,
    // D-171): the born ones, the asker and the churner's, and as many dead not swept yet.
    scn.fds_follow_processes("server", 3 * (2 * at_once as u64 + 2));
    let mut alive: Vec<usize> = Vec::new();
    let mut doomed: Vec<(usize, Instant)> = Vec::new();
    let (mut spawned, mut killed) = (0u64, 0u64);
    let mut slowest_ready = Duration::ZERO;
    while spawned < total || !alive.is_empty() {
        scn.all_alive(&lasting)?;
        let now = Instant::now();
        for (i, _) in doomed.iter().filter(|(_, at)| *at <= now) {
            if scn.alive(*i) {
                scn.kill(*i);
                killed += 1;
            }
        }
        doomed.retain(|(_, at)| *at > now);
        // One that left by itself is no longer watched: its number may be given to another.
        for &i in &alive {
            if !scn.alive(i) {
                scn.stop(i, Duration::ZERO);
            }
        }
        alive.retain(|&i| scn.procs[i].status.is_none());
        if spawned < total && alive.len() < at_once {
            let n = spawned;
            let life = scn.rng.range(100, 400);
            let mut f =
                vec![("id", int(1000 + n)), ("life_ms", int(life)), ("data", text(data)), ("service", text(svc))];
            if n % 3 != 2 {
                f.extend([("topic", text(etopics[(n % 4) as usize].clone())), ("tid", int(n % 4))]);
            }
            let i = scn.spawn(&format!("eph{n}"), "ephemeral", Value::obj(f))?;
            let t = Instant::now();
            scn.expect(i, "ready", secs(20.0))?;
            slowest_ready = slowest_ready.max(t.elapsed());
            if scn.rng.below(kill_one_in) == 0 {
                doomed.push((i, Instant::now() + Duration::from_millis(scn.rng.range(5, life))));
            }
            alive.push(i);
            spawned += 1;
            if spawned == total / 3 {
                scn.steady_from_now();
            }
        }
        if scn.left() < secs(30.0) {
            return Err("the scenario budget ran out while churning".into());
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    scn.steady_until_now();
    // The places the killed processes held among the readers of the long-lived writer are
    // taken back while it lives (a place lost stays lost until its writer leaves); and the
    // reply topic the server opened for each of them is closed while the server lives.
    let mut pictures = crom::picture::Reader::new(&scn.domain());
    let replies_of = |p: &crom::picture::Picture| -> Vec<crom::picture::PictureSlot> {
        let ours = |t: &str| crom::system::service_part(t) == Some((svc, crom::system::ServicePart::Replies));
        p.service_slots.iter().filter(|s| ours(&s.topic)).cloned().collect()
    };
    let deadline = Instant::now() + secs(5.0);
    let (dead, replies) = loop {
        let picture = pictures.take("here")?;
        let replies = replies_of(&picture);
        let held = crom::inspect::slots(&scn.domain(), data)
            .into_iter()
            .map(|(w, info)| crom::picture::PictureSlot { topic: data.to_string(), writer: w, info })
            .chain(replies.iter().cloned());
        let dead: Vec<String> = held
            .flat_map(|s| {
                let (t, w) = (s.topic.clone(), s.writer.clone());
                s.info
                    .readers
                    .into_iter()
                    .filter(|r| !r.alive)
                    .map(move |r| format!("{t} of {w}: pid {} pinned {:?} read {}", r.pid, r.pinned, r.read_seq))
            })
            .collect();
        if dead.is_empty() || Instant::now() >= deadline {
            break (dead, replies);
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    let reply_slots: Vec<String> = replies.iter().map(|s| format!("{}:{}", s.topic, s.info.n_buffers)).collect();
    scn.metric("server_reply_slots", Value::List(reply_slots.into_iter().map(text).collect()));
    scn.check(
        "the reader places and reply topics of killed processes are taken back while their writers live",
        dead.is_empty(),
        if dead.is_empty() { "none held".into() } else { few(&dead) },
    );
    scn.send(asker, "finish");
    scn.send(churner, "finish");
    scn.expect_all(&[asker, churner], "done", secs(20.0))?;
    calm(scn, ereader)?;
    scn.send(ereader, "finish []");
    scn.send(writer, "finish");
    scn.expect_all(&[ereader, writer], "done", secs(20.0))?;
    scn.send(reader, "finish [[0,1]]");
    scn.expect(reader, "done", secs(20.0))?;
    // The processes that lived a moment and were not killed did all they tried.
    let mut wrong_eph = Vec::new();
    let (mut ok_eph, mut silent) = (0u64, Vec::new());
    for i in 0..scn.procs.len() {
        if !scn.procs[i].name.starts_with("eph") || scn.procs[i].killed {
            continue;
        }
        let name = scn.procs[i].name.clone();
        match scn.event(i, "summary") {
            None => silent.push(name),
            Some(s) => {
                let fine = u64_of(&s, "errors") == 0
                    && u64_of(&s, "read_bad") == 0
                    && u64_of(&s, "wrong") == 0
                    && u64_of(&s, "answered") >= 1;
                if fine {
                    ok_eph += 1;
                } else {
                    wrong_eph.push(format!("{name}: {}", s.line().trim_end()));
                }
            }
        }
    }
    scn.check(
        "every process born and not killed wrote, read and asked without error",
        wrong_eph.is_empty() && silent.is_empty(),
        format!("{ok_eph} fine; {} silent {}; {}", silent.len(), silent.join(","), few(&wrong_eph)),
    );
    let a = scn.event(asker, "summary").unwrap_or(Value::Null);
    let fine = u64_of(&a, "answered") == u64_of(&a, "sent")
        && u64_of(&a, "sent") > 0
        && u64_of(&a, "wrong")
            + u64_of(&a, "unexpected")
            + u64_of(&a, "lost")
            + u64_of(&a, "lost_told")
            + u64_of(&a, "errors")
            == 0;
    scn.check("the long-lived client had every request answered once, right", fine, a.line().trim_end().to_string());
    scn.check(
        "what the long-lived client was told lost is what the core counted (D-171)",
        u64_of(&a, "lost_told") == u64_of(&a, "core_lost"),
        format!("{} told, {} counted", u64_of(&a, "lost_told"), u64_of(&a, "core_lost")),
    );
    scn.check(
        "the long-lived client never waited 2 s for an answer",
        u64_of(&a, "longest_wait_ms") < 2000,
        format!("{} ms", u64_of(&a, "longest_wait_ms")),
    );
    let c = scn.event(churner, "summary").unwrap_or(Value::Null);
    scn.check(
        "between the components it makes and drops, a process keeps no more descriptors",
        u64_of(&c, "fds_most") <= u64_of(&c, "fds_warm"),
        format!("{} after warm-up, at most {} later", u64_of(&c, "fds_warm"), u64_of(&c, "fds_most")),
    );
    scn.check(
        "components made and dropped in a loop, every one without error",
        u64_of(&c, "errors") == 0 && u64_of(&c, "lives") > 0,
        format!("{} lives, {} errors {}", u64_of(&c, "lives"), u64_of(&c, "errors"), str_of(&c, "first_error")),
    );
    judge_switchers(scn, &[ereader]);
    let r = reads(scn, &[reader], &[writer]);
    judge_reads(scn, &r, true);
    judge_writes(scn, &[writer]);
    let stall = longest_stall(scn, reader);
    scn.check("the long-lived reader never stalled (1 s without data)", stall < 1000, format!("longest {stall} ms"));
    scn.metric("processes_born", int(spawned));
    scn.metric("processes_killed", int(killed));
    scn.metric("components_made_in_one_process", int(u64_of(&c, "lives")));
    scn.metric("slowest_birth_ms", int(slowest_ready.as_millis() as u64));
    Ok(())
}

/// Life-cycle transitions at 100 Hz while data flows: through the status page, through the
/// services of ROS 2, and both at once.
pub fn lifecycle_100hz(scn: &mut Scn) -> Result<(), String> {
    let count = if scn.full() { 30_000u64 } else { 300 };
    let topic = "/stress/lc/out";
    let comp = scn.spawn(
        "lc",
        "comp",
        Value::obj(vec![
            ("id", int(1)),
            ("tid", int(0)),
            ("topic", text(topic)),
            ("period_ms", Value::Num(1.0)),
            ("managed", Value::Bool(true)),
            ("start", text("unconfigured")),
            ("refuse_one_in", int(5)),
        ]),
    )?;
    scn.expect(comp, "ready", secs(20.0))?;
    let reader = scn.spawn(
        "reader",
        "pubsub",
        Value::obj(vec![("id", int(0)), ("ins", Value::List(vec![port(topic, 0, vec![])]))]),
    )?;
    let conductor = |scn: &mut Scn, name: &str, via: &str, check: bool| {
        scn.spawn(
            name,
            "conductor",
            Value::obj(vec![
                ("node", text("/lc")),
                ("via", text(via)),
                ("rate", Value::Num(100.0)),
                ("count", int(count)),
                ("check_state", Value::Bool(check)),
                ("any", Value::Bool(!check)),
            ]),
        )
    };
    let mut phases: Vec<Vec<usize>> = Vec::new();
    let started = Instant::now();
    for (n, plan) in
        [vec![("page", true)], vec![("services", true)], vec![("page", false), ("services", false)]].iter().enumerate()
    {
        let mut these = Vec::new();
        for (via, check) in plan {
            these.push(conductor(scn, &format!("p{n}_{via}"), via, *check)?);
        }
        scn.expect_all(&these, "ready", secs(30.0))?;
        // Steady once every requester is there: each client of a service costs its server a
        // reply topic of its own while it lives (D-171).
        if n == 2 {
            scn.steady_from_now();
        }
        scn.send_all(&these, "go");
        let mut watched = these.clone();
        watched.push(comp);
        let budget = count as f64 / 100.0 * 3.0 + 30.0;
        let deadline = Instant::now() + secs(budget);
        for &i in &these {
            loop {
                scn.all_alive(&watched)?;
                if scn.expect(i, "done", Duration::from_millis(200)).is_ok() {
                    break;
                }
                if Instant::now() > deadline {
                    return Err(format!("{} not done in {budget} s", scn.procs[i].name));
                }
            }
        }
        phases.push(these);
    }
    scn.steady_until_now();
    let took = started.elapsed().as_secs_f64();
    scn.send(reader, "finish");
    scn.expect(reader, "done", secs(10.0))?;
    scn.stop(comp, secs(10.0));
    let c = scn.event(comp, "final").unwrap_or(Value::Null);
    let mut bad = Vec::new();
    let mut ok: BTreeMap<String, u64> = BTreeMap::new();
    let (mut asked, mut mismatch, mut failed_exact, mut ambiguous) = (0u64, Vec::new(), 0u64, 0u64);
    for (n, these) in phases.iter().enumerate() {
        for &i in these {
            let name = scn.procs[i].name.clone();
            let Some(s) = scn.event(i, "summary") else {
                bad.push(format!("{name}: no summary"));
                continue;
            };
            asked += u64_of(&s, "asked");
            if u64_of(&s, "bad") > 0 {
                bad.push(format!("{name}: {} {}", u64_of(&s, "bad"), str_of(&s, "first_bad")));
            }
            if u64_of(&s, "mismatch") > 0 {
                mismatch.push(format!("{name}: {} {}", u64_of(&s, "mismatch"), str_of(&s, "first_mismatch")));
            }
            if let Some(Value::Obj(kinds)) = s.get("ok") {
                for (t, v) in kinds {
                    *ok.entry(t.clone()).or_insert(0) += as_u64(v);
                }
            }
            // Through the services a refusal and a transition that does not start there
            // both say false: exact only where the conductor knows the state.
            let via_services = name.ends_with("services");
            if n == 2 && via_services {
                ambiguous += u64_of(&s, "failed") + u64_of(&s, "invalid");
            } else {
                failed_exact += u64_of(&s, "failed");
            }
        }
    }
    scn.check(
        "every transition asked is answered once, in time",
        bad.is_empty(),
        if bad.is_empty() { format!("{asked} asked") } else { few(&bad) },
    );
    scn.check(
        "the state seen after each answer is the one asked (one requester at a time)",
        mismatch.is_empty(),
        if mismatch.is_empty() { "all as asked".into() } else { few(&mismatch) },
    );
    let mut differ = Vec::new();
    for t in ["configure", "activate", "deactivate", "cleanup"] {
        let (made, said) = (count_of(&c, "ok", t), ok.get(t).copied().unwrap_or(0));
        if made != said {
            differ.push(format!("{t}: made {made}, answered done {said}"));
        }
    }
    scn.check(
        "the code of each transition ran once per transition answered done",
        differ.is_empty() && c != Value::Null,
        if differ.is_empty() { format!("{} made", total_of(&c, "ok")) } else { few(&differ) },
    );
    let refused = total_of(&c, "refused");
    scn.check(
        "every refusal of its code is told to whoever asked",
        refused >= failed_exact && refused <= failed_exact + ambiguous,
        format!("{refused} refused; {failed_exact} told refused, {ambiguous} told false through the services"),
    );
    scn.check(
        "no step ran while it was not active, and every transition started where it was",
        u64_of(&c, "inactive_steps") == 0 && u64_of(&c, "out_of_place") == 0,
        format!(
            "{} steps, {} while not active, {} out of place {}",
            u64_of(&c, "steps"),
            u64_of(&c, "inactive_steps"),
            u64_of(&c, "out_of_place"),
            str_of(&c, "first_out_of_place")
        ),
    );
    scn.check(
        "it wrote while active, and every write succeeded",
        u64_of(&c, "written") > 0 && u64_of(&c, "write_errors") == 0,
        format!(
            "{} written, {} failed {}",
            u64_of(&c, "written"),
            u64_of(&c, "write_errors"),
            str_of(&c, "first_error")
        ),
    );
    let r = reads(scn, &[reader], &[]);
    scn.check(
        "data flowed to its reader while it was active",
        r.got > 0 && r.bad == 0,
        format!("{} read, {} bad", r.got, r.bad),
    );
    scn.metric("transitions_made", int(total_of(&c, "ok")));
    scn.metric("transitions_per_s", Value::Num(asked as f64 / took.max(1e-9)));
    Ok(())
}

/// Parameters changed as fast as the component takes them, from several processes.
pub fn reconfigure(scn: &mut Scn) -> Result<(), String> {
    let (n, run) = if scn.full() { (6u64, 300.0) } else { (3, 3.0) };
    let names: Vec<String> = (0..n).map(|k| format!("s{k}")).collect();
    let comp = scn.spawn(
        "tun",
        "comp",
        Value::obj(vec![
            ("id", int(1)),
            ("tid", int(0)),
            ("topic", text("/stress/rc/out")),
            ("period_ms", Value::Num(1.0)),
            ("params", strs(&names)),
            ("pairs", Value::List((0..n).map(int).collect())),
        ]),
    )?;
    scn.expect(comp, "ready", secs(20.0))?;
    // It answers each client of its parameters on a reply topic of its own (D-171): two
    // descriptors per setter's client, as they come and go.
    scn.fds_follow_processes("tun", 2 * n);
    let mut setters = Vec::new();
    for k in 0..n {
        let via = if k % 2 == 0 { "sync" } else { "manager" };
        setters.push(scn.spawn(
            &format!("setter{k}"),
            "setter",
            Value::obj(vec![("node", text("/tun")), ("k", int(k)), ("via", text(via)), ("secs", Value::Num(run))]),
        )?);
    }
    scn.expect_all(&setters, "ready", secs(30.0))?;
    scn.send_all(&setters, "go");
    let mut all = setters.clone();
    all.push(comp);
    scn.run_for(secs(run / 3.0), &all)?;
    scn.steady_from_now();
    scn.run_for(secs(run * 2.0 / 3.0 - 0.2).max(Duration::from_millis(100)), &all)?;
    scn.steady_until_now();
    scn.expect_all(&setters, "done", secs(60.0))?;
    scn.stop(comp, secs(10.0));
    let c = scn.event(comp, "final").unwrap_or(Value::Null);
    let seen: HashMap<String, Value> =
        list_of(&c, "params").iter().map(|p| (str_of(p, "name").to_string(), p.clone())).collect();
    let (mut sets, mut errors, mut wrong, mut back, mut firsts) = (0u64, 0u64, Vec::new(), 0u64, Vec::new());
    for (k, &i) in setters.iter().enumerate() {
        let Some(s) = scn.event(i, "summary") else {
            wrong.push(format!("setter{k}: no summary"));
            continue;
        };
        sets += u64_of(&s, "sets");
        errors += u64_of(&s, "errors");
        if !str_of(&s, "first_error").is_empty() {
            firsts.push(format!("setter{k}: {}", str_of(&s, "first_error")));
        }
        let int_of = |v: &Value, key: &str| match v.get(key) {
            Some(Value::Int(x)) => *x,
            _ => i64::MIN,
        };
        let (last_s, last_pair) = (int_of(&s, "last_s"), int_of(&s, "last_pair"));
        let read: Vec<i64> = list_of(&s, "read")
            .iter()
            .map(|v| match v {
                Value::Int(x) => *x,
                _ => i64::MIN,
            })
            .collect();
        if read != [last_s, last_pair, last_pair] {
            wrong.push(format!(
                "setter{k}: set s={last_s} pair={last_pair}, read back {read:?} {}",
                str_of(&s, "read_error")
            ));
        }
        for (name, last) in [(format!("s{k}"), last_s), (format!("pair{k}"), last_pair)] {
            let p = seen.get(&name).cloned().unwrap_or(Value::Null);
            back += u64_of(&p, "back");
            let now = match p.get("now") {
                Some(Value::Int(x)) => *x,
                _ => i64::MIN,
            };
            if now != last {
                wrong.push(format!("{name}: last set {last}, the component has {now}"));
            }
        }
    }
    scn.check(
        "every change asked was taken, and answered",
        errors == 0 && sets > 0,
        format!("{sets} asked, {errors} failed {}", few(&firsts)),
    );
    scn.check(
        "the last value set is the one the component has, and the one read back",
        wrong.is_empty(),
        if wrong.is_empty() { format!("{n} setters") } else { few(&wrong) },
    );
    scn.check("a value seen in a step never goes back", back == 0, format!("{back} times"));
    scn.check(
        "parameters set in one request are seen together in a step",
        u64_of(&c, "pair_split") == 0,
        format!("{} steps saw them apart {}", u64_of(&c, "pair_split"), str_of(&c, "first_split")),
    );
    scn.check(
        "the component changed its own parameter every step meanwhile",
        u64_of(&c, "own_errors") == 0 && u64_of(&c, "steps") > 0,
        format!("{} steps, {} refused", u64_of(&c, "steps"), u64_of(&c, "own_errors")),
    );
    scn.check(
        "it wrote every step, and every write succeeded",
        u64_of(&c, "write_errors") == 0,
        format!("{} written {}", u64_of(&c, "written"), str_of(&c, "first_error")),
    );
    scn.metric("changes_per_s", Value::Num(sets as f64 / run));
    Ok(())
}

/// Modes asked faster than they are reached, from two processes; every component converges
/// to the last one.
pub fn mode_storm(scn: &mut Scn) -> Result<(), String> {
    let (ncomp, run) = if scn.full() { (6usize, 600.0) } else { (4, 3.0) };
    let comps: Vec<String> = (0..ncomp).map(|i| format!("/c{i}")).collect();
    // From all of them at work to the first one alone (the safe mode).
    let actives: Vec<Vec<usize>> = vec![
        (0..ncomp).collect(),
        (0..ncomp - 1).collect(),
        std::iter::once(0).chain(ncomp / 2..ncomp).collect(),
        vec![0],
    ];
    let names: Vec<String> = (0..actives.len()).map(|m| format!("m{m}")).collect();
    let table = crom::modes::Table {
        modes: actives
            .iter()
            .enumerate()
            .map(|(m, act)| crom::modes::Mode {
                name: names[m].clone(),
                active: act.iter().map(|&i| comps[i].clone()).collect(),
                parameters: comps.iter().map(|c| (c.clone(), "level".to_string(), (m + 1).to_string())).collect(),
                fallback: None,
            })
            .collect(),
        initial: names[actives.len() - 1].clone(),
        safe: names[actives.len() - 1].clone(),
        within: secs(5.0),
        settle: Duration::ZERO,
        rules: Vec::new(),
        on_unknown: crom::modes::OnUnknown::Keep,
    };
    let domain = scn.domain();
    crom::DomainTable::write(&table, &domain).map_err(|e| format!("the table of modes: {e}"))?;
    let mut cs = Vec::new();
    for i in 0..ncomp {
        cs.push(scn.spawn(
            &format!("c{i}"),
            "comp",
            Value::obj(vec![
                ("id", int(i as u64 + 1)),
                ("tid", int(i as u64)),
                ("topic", text(format!("/stress/ms/c{i}"))),
                ("period_ms", Value::Num(1.0)),
                ("managed", Value::Bool(true)),
                ("start", text("unconfigured")),
            ]),
        )?);
    }
    scn.expect_all(&cs, "ready", secs(20.0))?;
    let watcher = scn.spawn(
        "watch",
        "watch",
        Value::obj(vec![("topics", Value::List((0..ncomp).map(|i| text(format!("/stress/ms/c{i}"))).collect()))]),
    )?;
    scn.expect(watcher, "ready", secs(20.0))?;
    scn.start_cromd()?;
    let status = |n: u64| {
        crom::modes::ModeStatus::read(&domain).filter(|s| s.number >= n && s.phase != crom::modes::Phase::Changing)
    };
    let wait_status = |scn: &mut Scn, n: u64, what: &str| -> Result<crom::modes::ModeStatus, String> {
        let deadline = Instant::now() + secs(20.0);
        loop {
            if let Some(s) = status(n) {
                return Ok(s);
            }
            if Instant::now() > deadline {
                return Err(format!("{what}: no answer of the daemon ({:?})", crom::modes::ModeStatus::read(&domain)));
            }
            scn.all_alive(&cs)?;
            std::thread::sleep(Duration::from_millis(10));
        }
    };
    let first = wait_status(scn, 0, "the initial mode")?;
    if first.reached.as_deref() != Some(table.initial.as_str()) {
        return Err(format!("the initial mode was not reached: {first:?}"));
    }
    let epoch = |scn: &mut Scn| -> Result<u64, String> {
        scn.send(watcher, "epoch");
        let line = scn.expect(watcher, "epoch ", secs(10.0))?;
        line[6..].trim().parse::<u64>().map_err(|e| e.to_string())
    };
    let e0 = epoch(scn)?;
    let h0 = crom::modes::history(&domain);
    let mut moders = Vec::new();
    for (k, via) in ["modes", "send"].iter().enumerate() {
        moders.push(scn.spawn(
            &format!("moder{k}"),
            "moder",
            Value::obj(vec![
                ("modes", strs(&names)),
                ("secs", Value::Num(run)),
                ("gap_ms", range(2, 20)),
                ("via", text(*via)),
            ]),
        )?);
    }
    scn.expect_all(&moders, "ready", secs(20.0))?;
    scn.send_all(&moders, "go");
    scn.steady_from_now();
    let mut all = cs.clone();
    all.extend(&moders);
    all.push(watcher);
    let deadline = Instant::now() + secs(run + 30.0);
    for &i in &moders {
        loop {
            scn.all_alive(&all)?;
            if scn.expect(i, "stormed", Duration::from_millis(200)).is_ok() {
                break;
            }
            if Instant::now() > deadline {
                return Err("the moders did not end their storm".into());
            }
        }
    }
    scn.steady_until_now();
    // The last word: a mode chosen by the seed.
    let last = scn.rng.below(names.len() as u64 - 1) as usize;
    let (_, number) =
        crom::modes::send(&domain, None, &names[last], "crom_stress").map_err(|e| format!("the last mode: {e}"))?;
    let reached = wait_status(scn, number, "the last mode")?;
    let t_conv = crom::monotonic_now_ns();
    scn.check(
        "the last mode asked is the one reached",
        reached.number == number
            && reached.phase == crom::modes::Phase::Reached
            && reached.asked == names[last]
            && reached.reached.as_deref() == Some(names[last].as_str()),
        format!("asked {} as {number}: {reached:?}", names[last]),
    );
    // Every component where the last mode says, with its parameter.
    let mut off = Vec::new();
    for (i, c) in comps.iter().enumerate() {
        let want_active = actives[last].contains(&i);
        let state = crom::manage::look(&domain, c).map(|l| l.state).map_err(|e| e.to_string());
        let fine = match &state {
            Ok(Some(crom::State::Active)) => want_active,
            Ok(Some(crom::State::Inactive | crom::State::Unconfigured)) => !want_active,
            _ => false,
        };
        if !fine {
            off.push(format!("{c}: {state:?}, active wanted {want_active}"));
        }
        let level = scn.status(cs[i])?;
        if !matches!(level.get("level"), Some(Value::Int(l)) if *l == last as i64 + 1) {
            off.push(format!("{c}: level {}", level.line().trim_end()));
        }
    }
    scn.check(
        "every component converged to the last mode: at work or not, and its parameter",
        off.is_empty(),
        if off.is_empty() { format!("{} components", comps.len()) } else { few(&off) },
    );
    let mark = Value::obj(vec![
        ("t_ns", int(t_conv)),
        ("level", int(last as u64 + 1)),
        ("active", Value::List(actives[last].iter().map(|&i| int(i as u64)).collect())),
    ]);
    scn.send(watcher, &format!("mark {}", mark.line().trim_end()));
    scn.expect(watcher, "marked", secs(10.0))?;
    scn.run_for(Duration::from_millis(400), &all)?;
    scn.send(watcher, "finish");
    scn.expect(watcher, "done", secs(10.0))?;
    let w = scn.event(watcher, "summary").unwrap_or(Value::Null);
    scn.check(
        "after the last mode is reached nothing behaves as in another mode",
        u64_of(&w, "after_mark") > 0
            && u64_of(&w, "stale_level") == 0
            && u64_of(&w, "from_still") == 0
            && u64_of(&w, "bad") == 0,
        format!(
            "{} read after, {} with another level, {} from components not at work, {} bad {}",
            u64_of(&w, "after_mark"),
            u64_of(&w, "stale_level"),
            u64_of(&w, "from_still"),
            u64_of(&w, "bad"),
            str_of(&w, "first")
        ),
    );
    // The epoch counts the modes reached, each once.
    let h1 = crom::modes::history(&domain);
    if h1.len() >= crom::modes::LOG_KEPT {
        scn.untested.push("the epoch against the history: the history kept only its last changes".into());
    } else {
        let mut told = h0.iter().rev().find(|e| e.phase == crom::modes::Phase::Reached).map(|e| e.to.clone());
        let mut bumps = 0u64;
        for e in &h1[h0.len().min(h1.len())..] {
            if e.phase == crom::modes::Phase::Reached && told.as_deref() != Some(e.to.as_str()) {
                bumps += 1;
                told = Some(e.to.clone());
            }
        }
        // Told just after the status: looked at again for a moment.
        let deadline = Instant::now() + secs(2.0);
        let mut e1 = epoch(scn)?;
        while e1 < e0 + bumps && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(20));
            e1 = epoch(scn)?;
        }
        scn.check(
            "the epoch of the modes grew once per mode reached",
            e1 == e0 + bumps,
            format!("from {e0} to {e1}; {bumps} modes reached of {} changes", h1.len() - h0.len().min(h1.len())),
        );
    }
    scn.send_all(&moders, "finish");
    scn.expect_all(&moders, "done", secs(30.0))?;
    let mut wrong = Vec::new();
    let (mut asked, mut superseded) = (0u64, 0u64);
    for &i in &moders {
        let name = scn.procs[i].name.clone();
        let Some(s) = scn.event(i, "summary") else {
            wrong.push(format!("{name}: no summary"));
            continue;
        };
        asked += u64_of(&s, "asked");
        superseded += count_of(&s, "outcomes", "superseded");
        let others =
            total_of(&s, "outcomes") - count_of(&s, "outcomes", "reached") - count_of(&s, "outcomes", "superseded");
        if others > 0 || u64_of(&s, "send_errors") > 0 || !matches!(s.get("numbers_increase"), Some(Value::Bool(true)))
        {
            wrong.push(format!(
                "{name}: {} {}",
                s.get("outcomes").map(|v| v.line()).unwrap_or_default().trim_end(),
                str_of(&s, "first_bad")
            ));
        }
        if list_of(&s, "numbers").iter().map(as_u64).any(|n| n >= number) {
            wrong.push(format!("{name}: a number not below the last one {number}"));
        }
        if u64_of(&s, "epoch_back") > 0 {
            wrong.push(format!("{name}: the epoch went back"));
        }
    }
    scn.check(
        "every request was reached or superseded, numbered in order; the epoch never went back",
        wrong.is_empty(),
        if wrong.is_empty() { format!("{asked} asked, {superseded} superseded") } else { few(&wrong) },
    );
    let mut bad = Vec::new();
    for &i in &cs {
        scn.stop(i, secs(10.0));
        let c = scn.event(i, "final").unwrap_or(Value::Null);
        if u64_of(&c, "inactive_steps") + u64_of(&c, "out_of_place") + u64_of(&c, "write_errors") > 0
            || c == Value::Null
        {
            bad.push(format!("{}: {}", scn.procs[i].name, c.line().trim_end()));
        }
    }
    scn.check(
        "no component stepped while not at work, nor failed a write",
        bad.is_empty(),
        if bad.is_empty() { "none".into() } else { few(&bad) },
    );
    scn.metric("mode_requests", int(asked + 1));
    scn.metric("mode_changes", int((h1.len() - h0.len().min(h1.len())) as u64));
    Ok(())
}
