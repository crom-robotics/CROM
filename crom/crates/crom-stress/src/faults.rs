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

//! Faults: writers, readers and the daemon killed at random; few descriptors; a full
//! `/dev/shm`.

use crate::check::{judge_reads, judge_writes, reads};
use crate::fleet::Scn;
use crate::jsonl::{as_u64, bool_of, int, str_of, text, u64_of, Value};
use crate::scale::{pairs, port};
use std::time::{Duration, Instant};

fn secs(s: f64) -> Duration {
    Duration::from_secs_f64(s)
}

// Writers of the slots of `topic` that are gone.
pub(crate) fn dead_slots(scn: &Scn, topic: &str) -> usize {
    crom::inspect::slots(&scn.domain(), topic).iter().filter(|(_, s)| !s.writer_alive).count()
}

// Reader places of the slots of `topic` held by processes that are gone.
pub(crate) fn dead_places(scn: &Scn, topic: &str) -> usize {
    crom::inspect::slots(&scn.domain(), topic).iter().map(|(_, s)| s.readers.iter().filter(|r| !r.alive).count()).sum()
}

/// Writers of big messages killed at random moments and replaced; readers keep reading.
pub fn kill_writers(scn: &mut Scn) -> Result<(), String> {
    scn.start_cromd()?;
    let (topics, per_topic, kills, nreaders, small, big) = if scn.full() {
        (8u64, 3u64, 1500u64, 4u64, 64u64 << 10, 1u64 << 20)
    } else {
        (3, 2, 30, 2, 16 << 10, 256 << 10)
    };
    let topic = |k: u64| format!("/stress/kw/t{k}");
    let writer_args = |k: u64, id: u64| {
        let mut more = vec![("min", int(small)), ("max", int(big))];
        // Half of them fixed, written in place; half elastic.
        if k % 2 == 0 {
            more.extend([("fixed", Value::Bool(true)), ("capacity", int(big)), ("in_place", Value::Bool(true))]);
        }
        Value::obj(vec![
            ("id", int(id)),
            ("go", Value::Bool(true)),
            ("outs", Value::List(vec![port(&topic(k), k, more)])),
            ("finish_secs", Value::Num(2.0)),
        ])
    };
    let mut readers = Vec::new();
    for n in 0..nreaders {
        let mode = if n == 0 { "drain" } else { "take" };
        let ins: Vec<Value> = (0..topics).map(|k| port(&topic(k), k, vec![("mode", text(mode))])).collect();
        readers.push(scn.spawn(
            &format!("reader{n}"),
            "pubsub",
            Value::obj(vec![("id", int(0)), ("ins", Value::List(ins)), ("finish_secs", Value::Num(20.0))]),
        )?);
    }
    // The writers now, by slot: (topic, id, process).
    let mut next_id = 1u64;
    let mut slots: Vec<(u64, u64, usize)> = Vec::new();
    for k in 0..topics {
        for _ in 0..per_topic {
            let i = scn.spawn(&format!("w{next_id}"), "pubsub", writer_args(k, next_id))?;
            slots.push((k, next_id, i));
            next_id += 1;
        }
    }
    for &(_, _, i) in &slots {
        scn.expect(i, "ready", secs(20.0))?;
    }
    scn.expect_all(&readers, "ready", secs(30.0))?;
    let (mut most_dead, mut done) = (0usize, 0u64);
    while done < kills {
        let pause = scn.rng.range(20, 150);
        scn.run_for(Duration::from_millis(pause), &readers)?;
        let at = scn.rng.below(slots.len() as u64) as usize;
        let (k, _, victim) = slots[at];
        scn.kill(victim);
        done += 1;
        if done == kills / 3 {
            scn.steady_from_now();
        }
        let i = scn.spawn(&format!("w{next_id}"), "pubsub", writer_args(k, next_id))?;
        slots[at] = (k, next_id, i);
        next_id += 1;
        scn.expect(i, "ready", secs(20.0))?;
        let dead: usize = (0..topics).map(|k| dead_slots(scn, &topic(k))).sum();
        most_dead = most_dead.max(dead);
    }
    scn.steady_until_now();
    // What the dead left while their topics are still read.
    let deadline = Instant::now() + secs(5.0);
    let mut dead_now: usize = (0..topics).map(|k| dead_slots(scn, &topic(k))).sum();
    while dead_now > 0 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(100));
        dead_now = (0..topics).map(|k| dead_slots(scn, &topic(k))).sum();
    }
    scn.metric("kills", int(kills));
    scn.metric("most_dead_slots_while_read", int(most_dead as u64));
    scn.check(
        "the slots of killed writers are taken back while their topics are read",
        dead_now == 0,
        format!("{dead_now} left 5 s after the last kill"),
    );
    let writers: Vec<usize> = slots.iter().map(|s| s.2).collect();
    for &i in &writers {
        scn.send(i, "finish");
    }
    scn.expect_all(&writers, "done", secs(20.0))?;
    let expect: Vec<(u64, u64)> = slots.iter().map(|s| (s.0, s.1)).collect();
    let cmd = format!("finish {}", pairs(&expect).line().trim_end());
    scn.send_all(&readers, &cmd);
    scn.expect_all(&readers, "done", secs(30.0))?;
    let r = reads(scn, &readers, &writers);
    judge_reads(scn, &r, true);
    judge_writes(scn, &writers);
    Ok(())
}

/// Readers killed at random while writers publish; their places are taken back.
pub fn kill_readers(scn: &mut Scn) -> Result<(), String> {
    scn.start_cromd()?;
    let (topics, nreaders, kills) = if scn.full() { (6u64, 8u64, 1500u64) } else { (3, 4, 30) };
    let topic = |k: u64| format!("/stress/kr/t{k}");
    // Few places: without taking back those of the dead, new readers are soon refused.
    let places = nreaders + 2;
    let outs: Vec<Value> = (0..topics)
        .map(|k| {
            let mut more = vec![("min", int(4096)), ("max", int(64 << 10)), ("max_readers", int(places))];
            if k % 2 == 0 {
                more.extend([("fixed", Value::Bool(true)), ("capacity", int(64 << 10))]);
            }
            port(&topic(k), k, more)
        })
        .collect();
    let w = scn.spawn(
        "writer",
        "pubsub",
        Value::obj(vec![("id", int(1)), ("go", Value::Bool(true)), ("outs", Value::List(outs))]),
    )?;
    scn.expect(w, "ready", secs(10.0))?;
    let reader_args = || {
        let ins: Vec<Value> = (0..topics).map(|k| port(&topic(k), k, vec![])).collect();
        Value::obj(vec![("id", int(0)), ("ins", Value::List(ins)), ("finish_secs", Value::Num(10.0))])
    };
    let mut next = 0u64;
    let mut readers = Vec::new();
    for _ in 0..nreaders {
        readers.push(scn.spawn(&format!("r{next}"), "pubsub", reader_args())?);
        next += 1;
    }
    scn.expect_all(&readers, "ready", secs(20.0))?;
    let mut slowest_ready = Duration::ZERO;
    for done in 0..kills {
        let pause = scn.rng.range(20, 150);
        scn.run_for(Duration::from_millis(pause), &[w])?;
        let at = scn.rng.below(readers.len() as u64) as usize;
        scn.kill(readers[at]);
        if done == kills / 3 {
            scn.steady_from_now();
        }
        let i = scn.spawn(&format!("r{next}"), "pubsub", reader_args())?;
        next += 1;
        readers[at] = i;
        let t = Instant::now();
        scn.expect(i, "ready", secs(15.0))
            .map_err(|e| format!("after {} kills, a new reader never read: {e}", done + 1))?;
        slowest_ready = slowest_ready.max(t.elapsed());
    }
    scn.steady_until_now();
    // The writer counts the readers that live, once the dead are taken back.
    let deadline = Instant::now() + secs(5.0);
    let mut counted = Vec::new();
    while Instant::now() < deadline {
        counted = scn
            .status(w)?
            .get("readers")
            .and_then(Value::as_list)
            .map(|l| l.iter().map(as_u64).collect())
            .unwrap_or_default();
        if counted.iter().all(|&n| n == nreaders) {
            break;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    let dead: usize = (0..topics).map(|k| dead_places(scn, &topic(k))).sum();
    scn.check(
        "the places of killed readers are taken back",
        counted.iter().all(|&n| n == nreaders) && dead == 0,
        format!("writer counts {counted:?} of {nreaders} per topic; {dead} places of dead processes"),
    );
    scn.metric("kills", int(kills));
    scn.metric("slowest_new_reader_ready_ms", int(slowest_ready.as_millis() as u64));
    scn.send(w, "finish");
    scn.expect(w, "done", secs(10.0))?;
    let expect: Vec<(u64, u64)> = (0..topics).map(|k| (k, 1)).collect();
    let cmd = format!("finish {}", pairs(&expect).line().trim_end());
    scn.send_all(&readers, &cmd);
    scn.expect_all(&readers, "done", secs(20.0))?;
    let all: Vec<usize> = (1..scn.procs.len()).filter(|&i| !scn.procs[i].killed).collect();
    let r = reads(scn, &all, &[w]);
    judge_reads(scn, &r, true);
    scn.metric("places_refused_while_dead_ones_were_taken_back", int(r.crowded));
    let slowest = judge_writes(scn, &[w]);
    scn.check("writers never blocked (slowest write under 1 s)", slowest < 1_000_000, format!("{slowest} us"));
    Ok(())
}

/// The daemon killed and started again while components run.
pub fn kill_daemon(scn: &mut Scn) -> Result<(), String> {
    scn.start_cromd()?;
    let rounds = if scn.full() { 30 } else { 3 };
    let data = "/stress/kd/data";
    let dw = scn.spawn(
        "data_writer",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(500.0)),
            ("outs", Value::List(vec![port(data, 0, vec![])])),
        ]),
    )?;
    let dr = scn.spawn(
        "data_reader",
        "pubsub",
        Value::obj(vec![("id", int(0)), ("ins", Value::List(vec![port(data, 0, vec![])]))]),
    )?;
    scn.expect(dw, "ready", secs(10.0))?;
    scn.expect(dr, "ready", secs(10.0))?;
    scn.steady_from_now();
    let mut problems = Vec::new();
    let got = |scn: &mut Scn| -> Result<u64, String> {
        Ok(scn.status(dr)?.get("got").and_then(Value::as_list).and_then(|l| l.first()).map_or(0, as_u64))
    };
    for k in 0..rounds {
        let victim = format!("/stress/kd/victim{k}");
        let vw = scn.spawn(
            &format!("victim_writer{k}"),
            "pubsub",
            Value::obj(vec![
                ("id", int(100 + k)),
                ("go", Value::Bool(true)),
                ("rate", Value::Num(100.0)),
                ("outs", Value::List(vec![port(&victim, 100 + k, vec![])])),
            ]),
        )?;
        let vr = scn.spawn(
            &format!("victim_reader{k}"),
            "pubsub",
            Value::obj(vec![
                ("id", int(0)),
                ("ins", Value::List(vec![port(data, 0, vec![]), port(&victim, 100 + k, vec![])])),
            ]),
        )?;
        scn.expect(vw, "ready", secs(10.0))?;
        scn.expect(vr, "ready", secs(10.0))?;
        let before = got(scn)?;
        scn.kill_cromd();
        scn.kill(vw);
        scn.kill(vr);
        scn.run_for(Duration::from_millis(300), &[dw, dr])?;
        let after = got(scn)?;
        if after <= before {
            problems.push(format!("round {k}: no data without the daemon ({before} -> {after})"));
        }
        scn.start_cromd().map_err(|e| format!("round {k}: cromd did not start again: {e}"))?;
        let deadline = Instant::now() + secs(10.0);
        let mut left = (usize::MAX, usize::MAX);
        while Instant::now() < deadline {
            left = (crom::inspect::slots(&scn.domain(), &victim).len(), dead_places(scn, data));
            if left == (0, 0) {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        if left != (0, 0) {
            problems.push(format!(
                "round {k}: after the restart, {} slot(s) of the dead writer and {} place(s) of the dead reader left",
                left.0, left.1
            ));
        }
    }
    scn.steady_until_now();
    scn.check(
        "data flows without the daemon, and a daemon started again cleans after the dead",
        problems.is_empty(),
        if problems.is_empty() { format!("{rounds} rounds") } else { problems.join("; ") },
    );
    scn.send(dw, "finish");
    scn.expect(dw, "done", secs(10.0))?;
    scn.send(dr, "finish [[0,1]]");
    scn.expect(dr, "done", secs(10.0))?;
    let r = reads(scn, &[dr], &[dw]);
    judge_reads(scn, &r, true);
    judge_writes(scn, &[dw]);
    scn.metric("daemon_restarts", int(rounds));
    Ok(())
}

/// A process with few descriptors opening many topics: errors, never a crash; the others
/// go on.
pub fn exhaustion(scn: &mut Scn) -> Result<(), String> {
    let ok = "/stress/ex/ok";
    let hw = scn.spawn(
        "healthy_writer",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(200.0)),
            ("outs", Value::List(vec![port(ok, 0, vec![])])),
        ]),
    )?;
    let hr = scn.spawn(
        "healthy_reader",
        "pubsub",
        Value::obj(vec![("id", int(0)), ("ins", Value::List(vec![port(ok, 0, vec![])]))]),
    )?;
    scn.expect(hw, "ready", secs(10.0))?;
    scn.expect(hr, "ready", secs(10.0))?;
    let most = if scn.full() { 5000 } else { 500 };
    let mut hogs = Vec::new();
    for (name, nofile) in [("hog64", 64u64), ("hog256", 256), ("hog12", 12)] {
        let wrapper = vec!["prlimit".to_string(), format!("--nofile={nofile}:{nofile}"), "--".to_string()];
        let args = Value::obj(vec![
            ("most", int(most)),
            ("readers", Value::Bool(true)),
            ("port", Value::obj(vec![("size", int(256))])),
        ]);
        let i = scn.spawn_with(name, "hog", args, &wrapper, &[])?;
        scn.expect(i, "ready", secs(60.0))?;
        hogs.push((name, nofile, i));
    }
    scn.run_for(secs(0.5), &[hw, hr])?;
    let mut problems = Vec::new();
    for &(name, nofile, i) in &hogs {
        let Some(s) = scn.event(i, "summary") else {
            problems.push(format!("{name}: no summary"));
            continue;
        };
        let refused_early = !str_of(&s, "component_error").is_empty();
        if refused_early {
            scn.metric(&format!("{name}_component_error"), text(str_of(&s, "component_error")));
            continue;
        }
        if !bool_of(&s, "limit_hit") {
            problems
                .push(format!("{name}: opened {} topics with {nofile} descriptors and no error", u64_of(&s, "opened")));
        }
        if u64_of(&s, "write_errors") > 0 || u64_of(&s, "read_bad") > 0 {
            problems.push(format!("{name}: what it opened failed: {}", str_of(&s, "first_write_error")));
        }
        if u64_of(&s, "reopened") != u64_of(&s, "given_back") {
            problems.push(format!("{name}: could not open again after giving back: {}", str_of(&s, "reopen_error")));
        }
        scn.metric(&format!("{name}_opened"), int(u64_of(&s, "opened")));
        scn.metric(&format!("{name}_error"), text(str_of(&s, "first_error")));
    }
    scn.check(
        "few descriptors: clean errors, what was opened still works, opening again after giving back",
        problems.is_empty(),
        if problems.is_empty() { format!("{} processes", hogs.len()) } else { problems.join("; ") },
    );
    for &(_, _, i) in &hogs {
        scn.stop(i, secs(10.0));
    }
    scn.send(hw, "finish");
    scn.expect(hw, "done", secs(10.0))?;
    scn.send(hr, "finish [[0,1]]");
    scn.expect(hr, "done", secs(10.0))?;
    let r = reads(scn, &[hr], &[hw]);
    judge_reads(scn, &r, true);
    judge_writes(scn, &[hw]);
    Ok(())
}

/// The size of the tmpfs mounted at `dir`, if it is a mount point of a tmpfs (and not
/// `/dev/shm`).
pub fn dedicated_tmpfs(dir: &std::path::Path) -> Result<u64, String> {
    let dir = dir.canonicalize().map_err(|e| format!("{}: {e}", dir.display()))?;
    if dir == std::path::Path::new("/dev/shm") {
        return Err("never /dev/shm itself: mount a small dedicated tmpfs".into());
    }
    let mounts = std::fs::read_to_string("/proc/self/mountinfo").map_err(|e| e.to_string())?;
    for line in mounts.lines() {
        let fields: Vec<&str> = line.split(' ').collect();
        let Some(dash) = fields.iter().position(|f| *f == "-") else { continue };
        if fields.get(4).map(std::path::Path::new) != Some(dir.as_path()) {
            continue;
        }
        let fstype = fields.get(dash + 1).copied().unwrap_or("");
        if fstype != "tmpfs" {
            return Err(format!("{} is a {fstype}, not a tmpfs", dir.display()));
        }
        let options = fields.get(dash + 3).copied().unwrap_or("");
        let size = options.split(',').find_map(|o| o.strip_prefix("size=")).ok_or("the tmpfs has no size= option")?;
        let (num, unit) = size.split_at(size.find(|c: char| !c.is_ascii_digit()).unwrap_or(size.len()));
        let n: u64 = num.parse().map_err(|_| format!("size={size}"))?;
        let bytes = match unit {
            "" => n,
            "k" => n << 10,
            "m" => n << 20,
            "g" => n << 30,
            _ => return Err(format!("size={size} not understood")),
        };
        if bytes > 1 << 30 {
            return Err(format!("the tmpfs takes {bytes} bytes: at most 1 GiB, to fill it quickly"));
        }
        return Ok(bytes);
    }
    Err(format!("{} is not a mount point: mount a small tmpfs there (see the README)", dir.display()))
}

/// `/dev/shm` full, on a small dedicated tmpfs: errors, never a crash; nothing left.
pub fn shm_full(scn: &mut Scn) -> Result<(), String> {
    let mount = scn.domain_dir.parent().map(std::path::Path::to_path_buf).unwrap_or_default();
    let size = dedicated_tmpfs(&mount)?;
    let ok = "/stress/sf/ok";
    let hw = scn.spawn(
        "healthy_writer",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(200.0)),
            ("outs", Value::List(vec![port(ok, 0, vec![])])),
        ]),
    )?;
    let hr = scn.spawn(
        "healthy_reader",
        "pubsub",
        Value::obj(vec![("id", int(0)), ("ins", Value::List(vec![port(ok, 0, vec![])]))]),
    )?;
    scn.expect(hw, "ready", secs(10.0))?;
    scn.expect(hr, "ready", secs(10.0))?;
    let chunk = (size / 16).max(1 << 20);
    let mut fillers = Vec::new();
    // Files (no sealed memory), then sealed memory: both until the system says no.
    for (name, seal) in [("filler_files", "0"), ("filler_sealed", "1")] {
        let args = Value::obj(vec![
            ("most", int(64)),
            ("readers", Value::Bool(true)),
            ("port", Value::obj(vec![("size", int(chunk)), ("capacity", int(chunk)), ("fixed", Value::Bool(true))])),
        ]);
        let i = scn.spawn_with(name, "hog", args, &[], &[("CROM_SEAL", seal)])?;
        scn.expect(i, "ready", secs(60.0))?;
        fillers.push(i);
    }
    // An elastic output growing past what is free.
    let mut steps = Vec::new();
    let mut s = 1u64 << 20;
    while s < size * 2 {
        steps.push(int(s));
        s *= 2;
    }
    let grower = scn.spawn_with(
        "grower",
        "pubsub",
        Value::obj(vec![
            ("id", int(2)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(20.0)),
            ("outs", Value::List(vec![port("/stress/sf/grow", 1, vec![("sizes", Value::List(steps))])])),
        ]),
        &[],
        &[("CROM_SEAL", "0")],
    )?;
    scn.expect(grower, "sizes_done", secs(120.0))?;
    scn.run_for(secs(0.5), &[hw, hr, grower])?;
    let mut problems = Vec::new();
    for &i in &fillers {
        let name = scn.procs[i].name.clone();
        match scn.event(i, "summary") {
            Some(s) if bool_of(&s, "limit_hit") || !str_of(&s, "component_error").is_empty() => {
                scn.metric(&format!("{name}_error"), text(str_of(&s, "first_error")));
            }
            Some(s) => scn.metric(&format!("{name}_opened_without_error"), int(u64_of(&s, "opened"))),
            None => problems.push(format!("{name}: no summary")),
        }
    }
    scn.check("a full /dev/shm gives errors, never a crash", problems.is_empty(), problems.join("; "));
    for i in fillers.into_iter().chain([grower]) {
        scn.stop(i, secs(10.0));
    }
    scn.send(hw, "finish");
    scn.expect(hw, "done", secs(10.0))?;
    scn.send(hr, "finish [[0,1]]");
    scn.expect(hr, "done", secs(10.0))?;
    let r = reads(scn, &[hr], &[hw]);
    judge_reads(scn, &r, true);
    judge_writes(scn, &[hw]);
    Ok(())
}
