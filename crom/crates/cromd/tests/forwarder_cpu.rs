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

//! D-134 alone in its process: it looks at the processors of every forwarder thread, and
//! the other gateway tests would make theirs meanwhile.

#![allow(dead_code, unused_imports)]

include!("support/gateway_fixture.rs");

fn allowed_cpus(name: &str) -> Vec<String> {
    let mut out = Vec::new();
    for task in std::fs::read_dir("/proc/self/task").unwrap().flatten() {
        if std::fs::read_to_string(task.path().join("comm")).unwrap_or_default().trim() == name {
            let status = std::fs::read_to_string(task.path().join("status")).unwrap_or_default();
            if let Some(list) = status.lines().find_map(|l| l.strip_prefix("Cpus_allowed_list:")) {
                out.push(list.trim().to_string());
            }
        }
    }
    out
}

#[test]
fn a_forwarder_runs_on_the_processor_its_writer_is_tied_to() {
    // D-134: the forwarder wakes on a processor that is awake and has the message in its cache.
    let f = Fixture::new();
    let all = std::fs::read_to_string("/proc/self/status")
        .unwrap()
        .lines()
        .find_map(|l| l.strip_prefix("Cpus_allowed_list:").map(|v| v.trim().to_string()))
        .unwrap();
    // The last processor this process may use.
    let cpu: usize = all.rsplit([',', '-']).next().unwrap().parse().unwrap();
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let (done, c) = (stop.clone(), f.component("/", "tied_writer"));
    let writer = std::thread::spawn(move || {
        let mut c = c;
        let mut out = c.connect_out::<Text>("/tied_out").unwrap();
        let schedule = crom::Schedule::every(Duration::from_millis(10)).unwrap().cpu(cpu).handle_signals(false);
        c.run(schedule, &mut out, |ctx, out| {
            out.set(&Text(format!("tied {}", ctx.cycle())))?;
            if done.load(Ordering::Relaxed) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    });
    let (_token, _sub, rx) = f.external_subscriber("/tied_out", TEXT);
    rx.recv_timeout(TIMEOUT).expect("data from the tied writer");
    eventually("the forwarder to go to the processor of its writer", || {
        (allowed_cpus("cromd-forward") == [cpu.to_string()]).then_some(())
    });
    // The writer goes: its forwarder with it.
    stop.store(true, Ordering::Relaxed);
    writer.join().unwrap();
    f.wait_stats("the forwarder to go", |s| s.outbound == 0);

    // A writer that is not tied: its forwarder may run anywhere, as before.
    let mut free = f.component("/", "free_writer");
    let mut out = free.connect_out::<Text>("/free_out").unwrap();
    let (_token2, _sub2, rx2) = f.external_subscriber("/free_out", TEXT);
    // Volatile: what is written before its forwarder starts does not go; written until one does.
    eventually("data from the free writer", || {
        out.set(&Text("free".into())).unwrap();
        rx2.recv_timeout(Duration::from_millis(50)).ok()
    });
    std::thread::sleep(Duration::from_millis(1500));
    // The forwarder of the writer that went is gone; the one left is not tied.
    assert_eq!(allowed_cpus("cromd-forward"), [all]);
}
