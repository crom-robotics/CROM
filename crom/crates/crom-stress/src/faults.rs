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
use crate::fleet::{Bench, Level, Scn};
use crate::jsonl::{as_u64, bool_of, int, list_of, str_of, text, u64_of, Value};
use crate::scale::{pairs, port};
use std::os::unix::process::ExitStatusExt;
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
            ("nofile", int(nofile)),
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
        // Exact, whatever the moment of the refusal: what a port given back took is free at
        // once, and a refused open keeps nothing. How many fit again is not a promise: an open
        // needs a descriptor or two for a moment, and so does the discoverer of the process
        // when the domain changes (other processes open and close too), so the refusal comes
        // with one free or with two. Said, not judged.
        if u64_of(&s, "freed") != u64_of(&s, "took") {
            problems.push(format!(
                "{name}: gave back {} descriptors of the {} its ports took",
                u64_of(&s, "freed"),
                u64_of(&s, "took")
            ));
        }
        if u64_of(&s, "kept_by_refused") > 0 {
            problems.push(format!("{name}: refused opens kept {} descriptors", u64_of(&s, "kept_by_refused")));
        }
        scn.metric(&format!("{name}_least_free_opened"), text(str_of(&s, "least_free_ok")));
        scn.metric(&format!("{name}_most_free_refused"), text(str_of(&s, "most_free_refused")));
        if u64_of(&s, "reopened") == 0 || bool_of(&s, "reopen_cost_differs") {
            problems.push(format!(
                "{name}: could not open again as at first after giving back: {}",
                str_of(&s, "reopen_error")
            ));
        }
        if u64_of(&s, "unsettled") > 0 {
            problems.push(format!("{name}: its discoverer was not done within 10 s {} times", u64_of(&s, "unsettled")));
        }
        scn.metric(&format!("{name}_reopened"), int(u64_of(&s, "reopened")));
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

/// Runs `shm_full` again, this bench inside a mount namespace of its own where it mounts a
/// small tmpfs (16 MiB quick, 64 MiB full) and takes it as `--shm-mount`: no root, nothing
/// of the machine touched. Whether its invariants held; `None` if it could not be tried.
pub fn shm_full_in_own_tmpfs(bench: &Bench, budget: Duration) -> Result<Option<bool>, String> {
    if let Some(why) = crate::ns::mount_unavailable() {
        println!("scenario shm_full : UNTESTED ({why}; or give --shm-mount DIR, a small tmpfs mounted with sudo)");
        return Ok(None);
    }
    let at = bench.out.join("shm_full-tmpfs");
    let _ = std::fs::remove_dir_all(&at);
    std::fs::create_dir_all(&at).map_err(|e| format!("{}: {e}", at.display()))?;
    let size: u64 = if bench.level == Level::Full { 64 << 20 } else { 16 << 20 };
    let level = if bench.level == Level::Full { "full" } else { "quick" };
    let mut inner = std::process::Command::new(&bench.exe);
    inner.args(["run", "shm_full", "--level", level, "--seed", &bench.seed.to_string(), "--out"]);
    inner.arg(&bench.out).arg("--shm-mount").arg(&at);
    if let Some(c) = &bench.cromd {
        inner.arg("--cromd").arg(c);
    }
    let mut child = crate::ns::in_own_tmpfs(&at, size, &mut inner)
        .spawn()
        .map_err(|e| format!("cannot run shm_full in a mount namespace: {e}"))?;
    // Its own watchdog ends it past its budget; this one only if that one did not.
    let deadline = Instant::now() + budget + secs(90.0);
    let status = loop {
        if let Ok(Some(s)) = child.try_wait() {
            break Some(s);
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            break None;
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let _ = std::fs::remove_dir(&at);
    let report = crate::jsonl::read(&bench.out.join("shm_full").join("report.json"));
    match (status, report.first()) {
        (Some(_), Some(r)) => Ok(Some(bool_of(r, "pass"))),
        (Some(s), None) if s.success() => Ok(None),
        (s, _) => {
            eprintln!("crom_stress: shm_full in its own tmpfs ended without a report ({s:?})");
            Ok(Some(false))
        }
    }
}

// An error that says shared memory ran out (CROM's own words, or the system's).
fn says_no_room(e: &str) -> bool {
    e.contains("no room in shared memory") || e.contains("No space left")
}

// Writes `path` until the file system is full; the bytes written.
fn fill_up(path: &std::path::Path) -> u64 {
    use std::io::Write;
    let Ok(mut f) = std::fs::File::create(path) else { return 0 };
    let block = vec![0u8; 4096];
    let mut n = 0u64;
    while f.write_all(&block).is_ok() {
        n += block.len() as u64;
    }
    // A last partial page, to the very last byte.
    while f.write_all(&block[..1]).is_ok() {
        n += 1;
    }
    n
}

// The bytes the files of `dir` take.
fn bytes_in(dir: &std::path::Path) -> u64 {
    let Ok(entries) = std::fs::read_dir(dir) else { return 0 };
    entries
        .flatten()
        .map(|e| match e.file_type() {
            Ok(t) if t.is_dir() => bytes_in(&e.path()),
            _ => e.metadata().map(|m| m.len()).unwrap_or(0),
        })
        .sum()
}

/// `/dev/shm` full, on a small dedicated tmpfs: processes racing to fill it get clear
/// errors, what was admitted works (no SIGBUS), an elastic output growing past the free space
/// is refused and goes on, a writer and a reader beside them are not touched, a component of
/// a domain first used while it is full is refused, and once space comes back as much can be
/// opened again; nothing left.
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
    // An elastic output writing small messages before shared memory fills.
    let small = 64u64 << 10;
    let grower = scn.spawn_with(
        "grower",
        "pubsub",
        Value::obj(vec![
            ("id", int(2)),
            ("go", Value::Bool(true)),
            ("rate", Value::Num(100.0)),
            (
                "outs",
                Value::List(vec![port(
                    "/stress/sf/grow",
                    1,
                    vec![("sizes", Value::List(vec![int(small)])), ("repeat", int(3))],
                )]),
            ),
        ]),
        &[],
        &[("CROM_SEAL", "0")],
    )?;
    scn.expect(grower, "sizes_done", secs(30.0))?;
    let before = scn.status(grower)?.get("written").and_then(Value::as_list).and_then(|l| l.first()).map_or(0, as_u64);
    let chunk = (size / 256).max(16 << 10);
    let hog = |most: u64, prefix: &str| {
        Value::obj(vec![
            ("most", int(most)),
            ("readers", Value::Bool(true)),
            ("prefix", text(prefix)),
            ("port", Value::obj(vec![("size", int(chunk)), ("capacity", int(chunk)), ("fixed", Value::Bool(true))])),
        ])
    };
    // Files racing for the last bytes, from several processes at once; and sealed memory,
    // which lives outside this tmpfs (memfd) and leaves only its records in it.
    let racers = if scn.full() { 8 } else { 4 };
    let mut fillers = Vec::new();
    for k in 0..racers {
        let args = hog(1024, &format!("/stress/sf/racer{k}"));
        fillers.push(scn.spawn_with(&format!("filler{k}"), "hog", args, &[], &[("CROM_SEAL", "0")])?);
    }
    let sealed = scn.spawn_with("filler_sealed", "hog", hog(64, "/stress/sf/sealed"), &[], &[("CROM_SEAL", "1")])?;
    scn.expect_all(&fillers, "ready", secs(60.0))?;
    scn.expect(sealed, "ready", secs(60.0))?;
    // Full: every racer was told, clearly, and what it was given works.
    let (mut told, mut opened, mut problems) = (Vec::new(), 0u64, Vec::new());
    for &i in &fillers {
        let name = scn.procs[i].name.clone();
        let Some(s) = scn.event(i, "summary") else {
            problems.push(format!("{name}: no summary"));
            continue;
        };
        opened += u64_of(&s, "opened");
        let e = str_of(&s, "first_error").to_string();
        if !bool_of(&s, "limit_hit") || !says_no_room(&e) {
            problems.push(format!(
                "{name}: opened {} without being told shared memory ran out ({e})",
                u64_of(&s, "opened")
            ));
        }
        if u64_of(&s, "write_errors") + u64_of(&s, "read_bad") > 0 {
            problems.push(format!("{name}: an admitted topic failed: {}", str_of(&s, "first_write_error")));
        }
        told.push(e);
    }
    scn.check(
        "processes racing to fill shared memory get a clear error, and what was admitted works",
        problems.is_empty() && opened > 0,
        if problems.is_empty() {
            format!("{racers} racers, {opened} topics of {chunk} bytes admitted")
        } else {
            problems.join("; ")
        },
    );
    if let Some(e) = told.first() {
        scn.metric("error_when_full", text(e.clone()));
    }
    scn.metric("topics_admitted", int(opened));
    if let Some(s) = scn.event(sealed, "summary") {
        scn.metric("sealed_opened", int(u64_of(&s, "opened")));
        scn.metric("sealed_error", text(str_of(&s, "first_error")));
    }
    // The last bytes taken by something else (a file, as any program could leave).
    let rest = mount.join("crom-stress-rest");
    let filled = fill_up(&rest);
    scn.metric("bytes_filled_by_another_program", int(filled));
    // The elastic output grows past what is left, then writes small messages again.
    let mut steps = Vec::new();
    let mut s = small * 2;
    while s < size * 2 {
        steps.push(int(s));
        s *= 2;
    }
    steps.extend([int(small), int(small), int(small)]);
    scn.send(grower, &format!("sizes {}", Value::List(steps).line().trim_end()));
    scn.expect(grower, "sizes_done", secs(60.0))?;
    // A component of a domain first used now, while shared memory is full: refused.
    let late = mount.join(format!("crom-stress-{}-late", std::process::id()));
    let late_env = [("CROM_SHM_DIR", late.to_str().unwrap_or_default()), ("CROM_SEAL", "0")];
    let latecomer = scn.spawn_with("latecomer", "hog", hog(1, "/stress/sf/late"), &[], &late_env)?;
    let late_said = scn.expect(latecomer, "ready", secs(20.0));
    let ls = scn.event(latecomer, "summary").unwrap_or(Value::Null);
    let late_error = format!("{}{}", str_of(&ls, "component_error"), str_of(&ls, "first_error"));
    scn.stop(latecomer, secs(10.0));
    scn.check(
        "a component of a domain first used while shared memory is full is refused clearly",
        late_said.is_ok() && says_no_room(&late_error),
        match &late_said {
            Ok(_) => format!("opened {}: {late_error}", u64_of(&ls, "opened")),
            Err(e) => e.clone(),
        },
    );
    let _ = std::fs::remove_dir_all(&late);
    scn.run_for(secs(0.3), &[hw, hr, grower])?;
    let _ = std::fs::remove_file(&rest);
    for i in fillers.iter().copied().chain([sealed, grower]) {
        scn.stop(i, secs(10.0));
    }
    let g = scn.event(grower, "final").and_then(|f| list_of(&f, "outs").first().cloned()).unwrap_or(Value::Null);
    let ge = str_of(&g, "first_error").to_string();
    let after = u64_of(&g, "written").saturating_sub(before);
    scn.check(
        "an elastic output growing past the free space is refused, clearly, and keeps writing what fits",
        u64_of(&g, "errors") > 0 && says_no_room(&ge) && after >= 3,
        format!("{after} written after filling, {} refused: {ge}", u64_of(&g, "errors")),
    );
    let sigbus: Vec<String> =
        scn.procs.iter().filter(|p| p.status.and_then(|s| s.signal()) == Some(7)).map(|p| p.name.clone()).collect();
    scn.check("no SIGBUS", sigbus.is_empty(), sigbus.join(", "));
    // Space back: once the fillers are gone, as much can be opened again.
    let deadline = Instant::now() + secs(10.0);
    while bytes_in(&mount) > size / 4 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(50));
    }
    let again = (opened / 2).max(1);
    let refill = scn.spawn_with("refill", "hog", hog(again, "/stress/sf/refill"), &[], &[("CROM_SEAL", "0")])?;
    scn.expect(refill, "ready", secs(60.0))?;
    let r = scn.event(refill, "summary").unwrap_or(Value::Null);
    scn.check(
        "once space comes back, as much is admitted again and works",
        u64_of(&r, "opened") == again && u64_of(&r, "write_errors") + u64_of(&r, "read_bad") == 0,
        format!("{} of {again} opened {}", u64_of(&r, "opened"), str_of(&r, "first_error")),
    );
    scn.stop(refill, secs(10.0));
    scn.send(hw, "finish");
    scn.expect(hw, "done", secs(10.0))?;
    scn.send(hr, "finish [[0,1]]");
    scn.expect(hr, "done", secs(10.0))?;
    let r = reads(scn, &[hr], &[hw]);
    judge_reads(scn, &r, true);
    judge_writes(scn, &[hw]);
    Ok(())
}
