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

//! Scale: many topics, every reader place, the largest messages, many services, the
//! highest rate.

use crate::check::{judge_reads, judge_writes, reads};
use crate::fleet::Scn;
use crate::jsonl::{as_u64, bool_of, f64_of, int, list_of, str_of, text, u64_of, Value};
use crate::wire::MIN_TOTAL;
use std::time::Duration;

fn secs(s: f64) -> Duration {
    Duration::from_secs_f64(s)
}

/// A port of a pubsub.
pub fn port(topic: &str, tid: u64, more: Vec<(&str, Value)>) -> Value {
    let mut f = vec![("topic", text(topic)), ("tid", int(tid))];
    f.extend(more);
    Value::obj(f)
}

/// Finals expected: (topic id, writer id) pairs.
pub fn pairs(p: &[(u64, u64)]) -> Value {
    Value::List(p.iter().map(|(t, w)| Value::List(vec![int(*t), int(*w)])).collect())
}

/// P processes of T topics each, every topic read by R others.
pub fn many_topics(scn: &mut Scn) -> Result<(), String> {
    let (p, t, r, run, rate) = if scn.full() { (32u64, 200u64, 4u64, 60.0, 50.0) } else { (4, 25, 2, 3.0, 100.0) };
    let r = r.min(p - 1);
    let topic = |k: u64, j: u64| format!("/stress/mt/p{k}/t{j}");
    let mut nodes = Vec::new();
    for k in 0..p {
        let outs: Vec<Value> =
            (0..t).map(|j| port(&topic(k, j), k * t + j, vec![("min", int(64)), ("max", int(512))])).collect();
        let mut ins = Vec::new();
        let mut expect = Vec::new();
        for d in 1..=r {
            let q = (k + d) % p;
            for j in 0..t {
                ins.push(port(&topic(q, j), q * t + j, vec![]));
                expect.push((q * t + j, q + 1));
            }
        }
        let args = Value::obj(vec![
            ("id", int(k + 1)),
            ("rate", Value::Num(rate)),
            ("outs", Value::List(outs)),
            ("ins", Value::List(ins)),
            ("expect", pairs(&expect)),
            ("finish_secs", Value::Num(20.0)),
        ]);
        nodes.push(scn.spawn(&format!("node{k}"), "pubsub", args)?);
    }
    scn.send_all(&nodes, "go");
    scn.expect_all(&nodes, "ready", secs(if scn.full() { 180.0 } else { 30.0 }))?;
    scn.run_for(secs(run / 3.0), &nodes)?;
    scn.steady_from_now();
    scn.run_for(secs(run * 2.0 / 3.0), &nodes)?;
    scn.steady_until_now();
    scn.send_all(&nodes, "finish");
    scn.expect_all(&nodes, "done", secs(60.0))?;
    let seen = reads(scn, &nodes, &nodes);
    judge_reads(scn, &seen, true);
    judge_writes(scn, &nodes);
    scn.metric("processes", int(p));
    scn.metric("topics", int(p * t));
    scn.metric("readers_per_topic", int(r));
    Ok(())
}

/// One topic read up to the limit of its writer, and one more refused.
pub fn max_readers(scn: &mut Scn) -> Result<(), String> {
    let limit = u64::from(crom::Options::default().max_readers);
    let rounds = if scn.full() { 20 } else { 1 };
    let procs = 4u64;
    let per = limit / procs;
    let topic = "/stress/mr";
    let w = scn.spawn(
        "writer",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("rate", Value::Num(200.0)),
            ("go", Value::Bool(true)),
            ("outs", Value::List(vec![port(topic, 0, vec![])])),
            ("probes", Value::List(vec![text("max_readers")])),
        ]),
    )?;
    scn.expect(w, "ready", secs(10.0))?;
    let mut problems = Vec::new();
    let reader = |n: u64| {
        Value::obj(vec![("id", int(0)), ("ins", Value::List((0..n).map(|_| port(topic, 0, vec![])).collect()))])
    };
    for round in 0..rounds {
        let mut probers = Vec::new();
        for k in 0..procs {
            probers.push(scn.spawn(&format!("r{round}_p{k}"), "pubsub", reader(per))?);
        }
        scn.expect_all(&probers, "ready", secs(20.0))?;
        if round == 0 {
            scn.steady_from_now();
        }
        let readers = |scn: &mut Scn| -> Result<u64, String> {
            Ok(scn.status(w)?.get("readers").and_then(Value::as_list).and_then(|l| l.first()).map_or(0, as_u64))
        };
        let full = readers(scn)?;
        if full != per * procs {
            problems.push(format!("round {round}: the writer counts {full} readers of {}", per * procs));
        }
        // One more: refused, cleanly.
        let extra = scn.spawn(&format!("r{round}_extra"), "pubsub", reader(1))?;
        match scn.expect(extra, "refused", secs(10.0)) {
            Ok(line) if line.contains("no place for another reader") => {}
            Ok(line) => problems.push(format!("round {round}: refused with '{line}'")),
            Err(e) => problems.push(format!("round {round}: one more reader was not refused: {e}")),
        }
        // A place given back is taken by the one refused.
        if !scn.stop(probers[0], secs(10.0)) {
            problems.push(format!("round {round}: a reader did not end cleanly"));
        }
        if let Err(e) = scn.expect(extra, "ready", secs(10.0)) {
            problems.push(format!("round {round}: the place given back was not taken: {e}"));
        }
        let now = readers(scn)?;
        if now != per * (procs - 1) + 1 {
            problems.push(format!("round {round}: the writer counts {now} readers of {}", per * (procs - 1) + 1));
        }
        for &i in probers.iter().skip(1).chain(std::iter::once(&extra)) {
            scn.send(i, "finish");
            scn.expect(i, "done", secs(10.0))?;
            scn.stop(i, secs(10.0));
        }
        let deadline = std::time::Instant::now() + secs(5.0);
        while readers(scn)? != 0 && std::time::Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(50));
        }
        let left = readers(scn)?;
        if left != 0 {
            problems.push(format!("round {round}: {left} readers still counted after they all left"));
        }
    }
    scn.steady_until_now();
    scn.check(
        "readers up to the limit, one more refused cleanly, a place given back reused",
        problems.is_empty(),
        if problems.is_empty() { format!("limit {limit}, {rounds} round(s)") } else { problems.join("; ") },
    );
    scn.send(w, "probe");
    scn.expect(w, "probed", secs(10.0))?;
    let probe = scn.event(w, "probes").and_then(|p| list_of(&p, "probes").first().cloned()).unwrap_or(Value::Null);
    scn.check(
        "an output with more readers than a slot can have is refused",
        bool_of(&probe, "refused"),
        str_of(&probe, "error").to_string(),
    );
    scn.send(w, "finish");
    scn.expect(w, "done", secs(10.0))?;
    let readers: Vec<usize> = (1..scn.procs.len()).collect();
    let r = reads(scn, &readers, &[w]);
    let crowded_ok = r.crowded >= rounds;
    scn.check("each extra reader was told why", crowded_ok, format!("{} refusals", r.crowded));
    judge_reads(scn, &r, false);
    judge_writes(scn, &[w]);
    scn.metric("limit", int(limit));
    Ok(())
}

/// Messages up to the capacity of a fixed output, an elastic one growing, and what is too
/// large refused.
pub fn big_messages(scn: &mut Scn) -> Result<(), String> {
    let (fixed_cap, elastic_max, n) =
        if scn.full() { (16u64 << 20, 64u64 << 20, 200u64) } else { (1u64 << 20, 1u64 << 20, 30u64) };
    let mut sizes: Vec<Value> = (0..n).map(|_| int(scn.rng.range(MIN_TOTAL as u64, fixed_cap))).collect();
    sizes.push(int(fixed_cap));
    let mut steps = Vec::new();
    let mut s = 1024u64;
    while s < elastic_max {
        steps.push(int(s));
        s *= 4;
    }
    steps.push(int(elastic_max));
    let outs = vec![
        port(
            "/stress/big/fixed",
            0,
            vec![
                ("fixed", Value::Bool(true)),
                ("capacity", int(fixed_cap)),
                ("wait_free", int(2)),
                ("in_place", Value::Bool(true)),
                ("sizes", Value::List(sizes)),
                ("repeat", int(2)),
            ],
        ),
        port("/stress/big/elastic", 1, vec![("sizes", Value::List(steps)), ("repeat", int(3))]),
    ];
    let ins = || Value::List(vec![port("/stress/big/fixed", 0, vec![]), port("/stress/big/elastic", 1, vec![])]);
    let mut readers = Vec::new();
    for k in 0..2 {
        readers.push(scn.spawn(&format!("reader{k}"), "pubsub", Value::obj(vec![("id", int(0)), ("ins", ins())]))?);
    }
    let w = scn.spawn(
        "writer",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("rate", Value::Num(50.0)),
            ("go", Value::Bool(true)),
            ("outs", Value::List(outs)),
            ("probes", Value::List(vec![text("too_large"), text("not_cdr")])),
        ]),
    )?;
    scn.expect_all(&readers, "ready", secs(30.0))?;
    let all: Vec<usize> = readers.iter().copied().chain([w]).collect();
    let budget = if scn.full() { 600.0 } else { 60.0 };
    scn.expect(w, "sizes_done", secs(budget))?;
    // Grown to the largest: from now on nothing grows.
    scn.send(w, "hold");
    scn.run_for(secs(if scn.full() { 5.0 } else { 1.0 }), &all)?;
    scn.steady_from_now();
    scn.run_for(secs(if scn.full() { 20.0 } else { 2.0 }), &all)?;
    scn.steady_until_now();
    scn.send(w, "finish");
    scn.expect(w, "done", secs(20.0))?;
    scn.send_all(&readers, "finish [[0,1],[1,1]]");
    scn.expect_all(&readers, "done", secs(30.0))?;
    let probes: Vec<Value> = scn.event(w, "probes").map(|p| list_of(&p, "probes").to_vec()).unwrap_or_default();
    let too_large: Vec<&Value> = probes.iter().filter(|p| str_of(p, "probe") == "too_large").collect();
    let ok = !too_large.is_empty()
        && too_large.iter().all(|p| {
            u64_of(p, "refused") == 2
                && bool_of(p, "too_large")
                && u64_of(p, "seq_after") == u64_of(p, "seq_before") + 1
        });
    let detail: Vec<String> = too_large.iter().map(|p| p.line().trim_end().to_string()).collect();
    scn.check("a message larger than a fixed output is refused and nothing published", ok, detail.join("; "));
    let not_cdr: Vec<&Value> = probes.iter().filter(|p| str_of(p, "probe") == "not_cdr").collect();
    scn.check(
        "bytes that are not CDR are refused",
        not_cdr.len() == 2 && not_cdr.iter().all(|p| bool_of(p, "refused")),
        format!("{} outputs", not_cdr.len()),
    );
    let r = reads(scn, &readers, &[w]);
    let fixed_seen = r.max_size.get(&0).copied().unwrap_or(0);
    let elastic_seen = r.max_size.get(&1).copied().unwrap_or(0);
    scn.check(
        "the largest messages were read whole",
        fixed_seen == fixed_cap && elastic_seen == elastic_max,
        format!("fixed {fixed_seen} of {fixed_cap}, elastic {elastic_seen} of {elastic_max}"),
    );
    judge_reads(scn, &r, true);
    judge_writes(scn, &[w]);
    Ok(())
}

/// S servers, each asked by C clients with many requests in flight.
pub fn many_services(scn: &mut Scn) -> Result<(), String> {
    let (s, c, requests, window) = if scn.full() { (16u64, 64u64, 10_000u64, 16u64) } else { (4, 16, 50, 8) };
    let nproc = s;
    let per = c.div_ceil(nproc);
    let clients_per_service = per * nproc;
    let services: Vec<Value> = (0..s).map(|i| text(format!("/stress/svc{i}"))).collect();
    let mut servers = Vec::new();
    for (i, name) in services.iter().enumerate() {
        servers.push(scn.spawn(
            &format!("server{i}"),
            "server",
            // Each client is answered on a topic of its own (D-171): room for its own window
            // of requests in flight, several times over, whatever the others ask.
            Value::obj(vec![("services", Value::List(vec![name.clone()])), ("history", int(window * 4))]),
        )?);
    }
    scn.expect_all(&servers, "ready", secs(20.0))?;
    let mut clients = Vec::new();
    for j in 0..nproc {
        clients.push(scn.spawn(
            &format!("clients{j}"),
            "client",
            Value::obj(vec![
                ("services", Value::List(services.clone())),
                ("clients", int(per)),
                ("requests", int(requests)),
                ("window", int(window)),
                ("id", int(1 + j * per * s)),
                ("stall_secs", int(15)),
            ]),
        )?);
    }
    scn.expect_all(&clients, "ready", secs(30.0))?;
    let start = std::time::Instant::now();
    scn.send_all(&clients, "go");
    scn.steady_from_now();
    let budget = if scn.full() { 1800.0 } else { 60.0 };
    scn.expect_all(&clients, "done", secs(budget))?;
    let took = start.elapsed().as_secs_f64();
    scn.steady_until_now();
    let all: Vec<usize> = servers.iter().chain(&clients).copied().collect();
    scn.all_alive(&all)?;
    for &i in &servers {
        scn.stop(i, secs(10.0));
    }
    let (mut want, mut answered, mut wrong, mut unexpected, mut lost, mut errors) = (0, 0, 0, 0, 0, 0);
    let (mut told, mut told_requests, mut core_lost) = (0, 0, 0);
    let mut sent = 0;
    let mut first = String::new();
    let (mut p50, mut p99) = (0.0f64, 0.0f64);
    for &i in &clients {
        let Some(v) = scn.event(i, "summary") else { continue };
        want += u64_of(&v, "requests");
        sent += u64_of(&v, "sent");
        answered += u64_of(&v, "answered");
        wrong += u64_of(&v, "wrong");
        unexpected += u64_of(&v, "unexpected");
        lost += u64_of(&v, "lost");
        told += u64_of(&v, "told");
        told_requests += u64_of(&v, "told_requests");
        core_lost += u64_of(&v, "core_lost");
        errors += u64_of(&v, "errors");
        if first.is_empty() {
            first = str_of(&v, "first_error").to_string();
        }
        p50 = p50.max(f64_of(&v, "p50_us"));
        p99 = p99.max(f64_of(&v, "p99_us"));
    }
    let mut served = 0;
    let (mut server_errors, mut server_lost) = (0, 0);
    for &i in &servers {
        if let Some(v) = scn.event(i, "final") {
            served += list_of(&v, "served").iter().map(as_u64).sum::<u64>();
            server_errors += u64_of(&v, "errors");
            server_lost += u64_of(&v, "lost");
        }
    }
    // A loss is never silent (D-171): what the core counted is what the clients were told,
    // and what the servers lost is what their clients were told of their requests.
    scn.check(
        "every loss counted by the core was told, and none happened",
        core_lost == told && server_lost == told_requests && told == 0,
        format!(
            "{told} told ({told_requests} requests), {core_lost} counted by the clients, {server_lost} by the servers"
        ),
    );
    let total = s * clients_per_service * requests;
    scn.check(
        "every request answered exactly once, with the right answer",
        want == total && answered == total && wrong == 0 && unexpected == 0 && lost == 0,
        format!("{answered} of {total} answered, {wrong} wrong, {unexpected} unexpected, {lost} lost"),
    );
    scn.check("every request sent served once", served == sent, format!("{served} served of {sent} sent"));
    scn.check(
        "no error asking or serving",
        errors == 0 && server_errors == 0,
        format!("{errors} {server_errors} {first}"),
    );
    scn.metric("requests", int(total));
    scn.metric("requests_per_s", Value::Num(total as f64 / took.max(1e-9)));
    scn.metric("worst_client_p50_us", Value::Num(p50));
    scn.metric("worst_client_p99_us", Value::Num(p99));
    Ok(())
}

/// One writer as fast as it can, then paced at 10 kHz, with several readers.
pub fn high_rate(scn: &mut Scn) -> Result<(), String> {
    let run = if scn.full() { 30.0 } else { 2.0 };
    let topic = "/stress/hr";
    let mut readers = Vec::new();
    for k in 0..3 {
        readers.push(scn.spawn(
            &format!("reader{k}"),
            "pubsub",
            Value::obj(vec![
                ("id", int(0)),
                ("latency", Value::Bool(true)),
                ("ins", Value::List(vec![port(topic, 0, vec![])])),
            ]),
        )?);
    }
    let phases = Value::List(vec![
        Value::obj(vec![("rate", Value::Num(0.0)), ("secs", Value::Num(run))]),
        Value::obj(vec![("rate", Value::Num(10_000.0)), ("secs", Value::Num(run))]),
    ]);
    let w = scn.spawn(
        "writer",
        "pubsub",
        Value::obj(vec![
            ("id", int(1)),
            ("phases", phases),
            ("outs", Value::List(vec![port(topic, 0, vec![("min", int(64)), ("max", int(64))])])),
        ]),
    )?;
    scn.expect(w, "ready", secs(10.0))?;
    scn.send(w, "go");
    scn.expect_all(&readers, "ready", secs(10.0))?;
    scn.steady_from_now();
    scn.expect(w, "phases_done", secs(run * 2.0 + 30.0))?;
    scn.steady_until_now();
    let all: Vec<usize> = readers.iter().copied().chain([w]).collect();
    scn.all_alive(&all)?;
    scn.send(w, "finish");
    scn.expect(w, "done", secs(10.0))?;
    scn.send_all(&readers, "finish [[0,1]]");
    scn.expect_all(&readers, "done", secs(10.0))?;
    scn.stop(w, secs(10.0));
    let r = reads(scn, &readers, &[w]);
    judge_reads(scn, &r, true);
    judge_writes(scn, &[w]);
    if let Some(v) = scn.event(w, "final") {
        let rates: Vec<Value> = list_of(&v, "phases")
            .iter()
            .map(|p| Value::Num(u64_of(p, "rounds") as f64 / f64_of(p, "secs").max(1e-9)))
            .collect();
        scn.metric("write_rate_hz_flat_out_then_paced", Value::List(rates));
    }
    for &i in &readers {
        if let Some(v) = scn.event(i, "summary") {
            if let Some(input) = list_of(&v, "ins").first() {
                let name = format!("{}_latency_flat_out_then_paced", scn.procs[i].name);
                scn.metric(&name, Value::List(list_of(input, "latency").to_vec()));
            }
        }
    }
    Ok(())
}
