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

//! The resource watcher of the duration dimension: any scenario may start one. It samples,
//! from `/proc`, the memory, descriptors and threads of every process the bench started
//! (workers and cromd, found as its children), and what the scenario holds in its domain
//! directory and in `/dev/shm`; it writes the series and judges that they stop growing.
//!
//! Memory is judged as two things: the process's own (anonymous RSS: where a leak of the
//! heap shows) and how many segments of shared memory it maps (where a leak of mappings
//! shows). The total RSS also counts the pages of mapped segments a reader happened to touch,
//! which go up and down with the slots alive: it is written in the series, not judged.
//!
//! The growth rule. The steady part of each process's life is cut into equal windows and
//! the floor (the smallest sample) of each window is taken: allocator noise and transient
//! buffers raise peaks, never every sample of a window, so a floor moves only when memory
//! (or a descriptor, a thread, a file) is kept. A process grows when its last floor is
//! above its first by more than a tolerance (one-off plateau shifts: an arena added, pages
//! of a mapped segment touched late), or when, for RSS and the bytes of the domain, the
//! floor rises in every window: a slow leak under the tolerance, which unrelated noise
//! almost never produces over many consecutive windows.

use crate::fleet::Scn;
use crate::jsonl::{int, text};
use std::collections::BTreeMap;
use std::io::Write;
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Windows of the steady part, and samples each one needs at least.
const WINDOWS: usize = 8;
const PER_WINDOW: usize = 4;

/// One sample of a process.
#[derive(Debug, Clone, Copy)]
struct Sample {
    t: f64,
    rss_kb: u64,
    anon_kb: u64,
    shmem_kb: u64,
    maps: u64,
    fds: u64,
    threads: u64,
}

/// One process seen: a pid and its start time, so a reused pid is another one.
#[derive(Debug, Clone)]
struct Seen {
    name: String,
    pid: u32,
    samples: Vec<Sample>,
}

/// One sample of what the scenario holds on the file system.
#[derive(Debug, Clone, Copy)]
struct Files {
    t: f64,
    entries: u64,
    kib: u64,
    shm_outside: u64,
    procs: u64,
}

#[derive(Debug, Default)]
struct State {
    procs: BTreeMap<(u32, u64), Seen>,
    files: Vec<Files>,
    steady: (Option<f64>, Option<f64>),
}

/// Watches the resources of a scenario until `finish`.
pub struct Watcher {
    state: Arc<Mutex<State>>,
    start: Instant,
    every: Duration,
    domain_dir: PathBuf,
    sampler: Option<crom::Worker>,
}

/// The sampling period for a run of `run`: about 3600 samples, between 0.5 s and 4 s.
pub fn period_for(run: Duration) -> Duration {
    Duration::from_secs_f64((run.as_secs_f64() / 3600.0).clamp(0.5, 4.0))
}

impl Watcher {
    /// Starts sampling every `every`; the series go to `resources.csv` and `files.csv` in
    /// the scenario's directory.
    pub fn start(scn: &Scn, every: Duration) -> Result<Watcher, String> {
        let state = Arc::new(Mutex::new(State::default()));
        let start = Instant::now();
        let open = |name: &str| {
            let path = scn.dir.join(name);
            std::fs::File::create(&path).map_err(|e| format!("{}: {e}", path.display()))
        };
        let mut procs_csv = std::io::BufWriter::new(open("resources.csv")?);
        let mut files_csv = std::io::BufWriter::new(open("files.csv")?);
        let _ = writeln!(procs_csv, "t_s,name,pid,rss_kib,anon_kib,shmem_kib,shm_maps,fds,threads");
        let _ = writeln!(files_csv, "t_s,domain_entries,domain_kib,shm_outside,processes");
        let (s, dir) = (state.clone(), scn.domain_dir.clone());
        let sampler = crom::Worker::spawn("crom-stress-watch", move |stop| loop {
            let t = start.elapsed().as_secs_f64();
            let kids = children();
            let mut g = s.lock().unwrap_or_else(|e| e.into_inner());
            for &pid in &kids {
                let Some((started, sample)) = sample(pid, t) else { continue };
                let seen = g.procs.entry((pid, started)).or_insert_with(|| Seen {
                    name: name_of(pid),
                    pid,
                    samples: Vec::new(),
                });
                let _ = writeln!(
                    procs_csv,
                    "{t:.2},{},{pid},{},{},{},{},{},{}",
                    seen.name, sample.rss_kb, sample.anon_kb, sample.shmem_kb, sample.maps, sample.fds, sample.threads
                );
                seen.samples.push(sample);
            }
            let (entries, kib) = usage(&dir);
            let pids: Vec<u32> = g.procs.values().map(|p| p.pid).collect();
            let outside = shm_outside(&dir, &pids).len() as u64;
            let f = Files { t, entries, kib, shm_outside: outside, procs: kids.len() as u64 };
            let _ = writeln!(files_csv, "{t:.2},{entries},{kib},{outside},{}", f.procs);
            g.files.push(f);
            drop(g);
            let _ = procs_csv.flush();
            let _ = files_csv.flush();
            if stop.sleep(every) {
                return;
            }
        })
        .map_err(|e| e.to_string())?;
        Ok(Watcher { state, start, every, domain_dir: scn.domain_dir.clone(), sampler: Some(sampler) })
    }

    /// From now on nothing may grow (the warm-up is over).
    pub fn steady_from_now(&self) {
        let t = self.start.elapsed().as_secs_f64();
        self.state.lock().unwrap_or_else(|e| e.into_inner()).steady.0 = Some(t);
    }

    /// Until now nothing could grow.
    pub fn steady_until_now(&self) {
        let t = self.start.elapsed().as_secs_f64();
        self.state.lock().unwrap_or_else(|e| e.into_inner()).steady.1 = Some(t);
    }

    /// Stops sampling and records in `scn` whether resources stopped growing and, once
    /// every process of the scenario ended, that nothing named after them is left in
    /// `/dev/shm`. Call it after the scenario's processes ended.
    pub fn finish(mut self, scn: &mut Scn) {
        // Stopped and joined; a sampler that broke is a bench failure, said.
        let died = self.sampler.take().and_then(|w| {
            w.stop_handle().stop();
            let deadline = Instant::now() + Duration::from_secs(10);
            while !w.finished() && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(10));
            }
            w.died()
        });
        if let Some(why) = died {
            scn.check("the resource watcher sampled to the end", false, why);
        }
        let g = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let (Some(from), Some(until)) = g.steady else {
            scn.check(
                "memory, shared memory mappings, descriptors and threads stop growing after warm-up",
                false,
                "no steady window marked",
            );
            return;
        };
        let warm = from;
        let min_span = ((until - from) / 4.0).max(self.every.as_secs_f64() * (WINDOWS * PER_WINDOW) as f64);
        let mut bad = Vec::new();
        let mut judged = 0usize;
        // Per kind: the longest steady life judged, what it was at its start and end.
        let mut kinds: BTreeMap<String, (f64, String)> = BTreeMap::new();
        let mut short = 0usize;
        for p in g.procs.values() {
            let (Some(first), Some(last)) = (p.samples.first(), p.samples.last()) else { continue };
            // Its own warm-up too: a process started late (cromd again) warms as long.
            let a = from.max(first.t + warm);
            let b = until.min(last.t);
            let s: Vec<Sample> = p.samples.iter().copied().filter(|x| x.t >= a && x.t <= b).collect();
            if b - a < min_span || s.len() < WINDOWS * PER_WINDOW {
                short += 1;
                continue;
            }
            judged += 1;
            let series = |f: fn(&Sample) -> u64| floors(&s.iter().map(f).collect::<Vec<_>>(), WINDOWS);
            let (af, mf, ff, tf) =
                (series(|x| x.anon_kb), series(|x| x.maps), series(|x| x.fds), series(|x| x.threads));
            let rf = series(|x| x.rss_kb);
            let tag = format!("{} (pid {})", p.name, p.pid);
            if let Some(why) = stops_growing(&af, |f| (8 * 1024).max(f / 10), |f| 1024u64.max(f / 50)) {
                bad.push(format!("{tag}: anonymous RSS KiB {why}"));
            }
            if let Some(why) = grows(&mf, |_| 8, None::<fn(u64) -> u64>) {
                bad.push(format!("{tag}: shared memory mappings {why}"));
            }
            if let Some(why) = grows(&ff, |_| 2, None::<fn(u64) -> u64>) {
                bad.push(format!("{tag}: descriptors {why}"));
            }
            if let Some(why) = grows(&tf, |_| 1, None::<fn(u64) -> u64>) {
                bad.push(format!("{tag}: threads {why}"));
            }
            let span = b - a;
            let line = format!(
                "anon {}->{} KiB, shm maps {}->{}, RSS {}->{} KiB, fds {}->{}, threads {}->{} over {:.0} s",
                af[0],
                af[WINDOWS - 1],
                mf[0],
                mf[WINDOWS - 1],
                rf[0],
                rf[WINDOWS - 1],
                ff[0],
                ff[WINDOWS - 1],
                tf[0],
                tf[WINDOWS - 1],
                span
            );
            let k = kind(&p.name);
            let longer = match kinds.get(&k) {
                Some((s, _)) => span > *s,
                None => true,
            };
            if longer {
                kinds.insert(k, (span, line));
            }
        }
        // What the scenario holds in its domain stops growing too.
        let files: Vec<Files> = g.files.iter().copied().filter(|f| f.t >= from && f.t <= until).collect();
        let mut files_line = String::from("too few samples");
        let mut files_bad = Vec::new();
        if files.len() >= WINDOWS * PER_WINDOW {
            let ent: Vec<u64> = files.iter().map(|f| f.entries).collect();
            let kib: Vec<u64> = files.iter().map(|f| f.kib).collect();
            let out: Vec<u64> = files.iter().map(|f| f.shm_outside).collect();
            let (ef, kf, of) = (floors(&ent, WINDOWS), floors(&kib, WINDOWS), floors(&out, WINDOWS));
            if let Some(why) = grows(&ef, |f| 4u64.max(f / 10), None::<fn(u64) -> u64>) {
                files_bad.push(format!("entries {why}"));
            }
            if let Some(why) = grows(&kf, |f| (16 * 1024).max(f / 10), Some(|f: u64| 1024u64.max(f / 50))) {
                files_bad.push(format!("KiB {why}"));
            }
            if let Some(why) = grows(&of, |_| 0, None::<fn(u64) -> u64>) {
                files_bad.push(format!("/dev/shm outside it: entries {why}"));
            }
            files_line = format!(
                "entries {}->{}, {}->{} KiB, {}->{} in /dev/shm outside it",
                ef[0],
                ef[WINDOWS - 1],
                kf[0],
                kf[WINDOWS - 1],
                of[0],
                of[WINDOWS - 1]
            );
        }
        let pids: Vec<u32> = g.procs.values().map(|p| p.pid).collect();
        let samples: usize = g.procs.values().map(|p| p.samples.len()).sum();
        let procs = g.procs.len();
        drop(g);
        bad.sort();
        scn.check(
            "memory, shared memory mappings, descriptors and threads stop growing after warm-up",
            bad.is_empty() && judged > 0,
            if bad.is_empty() {
                format!("{judged} processes judged over their steady life, {short} too short-lived to judge")
            } else {
                bad.join("; ")
            },
        );
        scn.check(
            "what the scenario holds in its domain directory and /dev/shm stops growing",
            files_bad.is_empty() && files.len() >= WINDOWS * PER_WINDOW,
            if files_bad.is_empty() { files_line.clone() } else { files_bad.join("; ") },
        );
        for (k, (_, line)) in &kinds {
            scn.metric(&format!("resources_{k}"), text(line.clone()));
        }
        scn.metric("resources_domain", text(files_line));
        scn.metric("processes_seen", int(procs as u64));
        scn.metric("resource_samples", int(samples as u64));
        scn.metric("sample_period_s", crate::jsonl::Value::Num(self.every.as_secs_f64()));
        // Nothing named after a process of the scenario is left in /dev/shm.
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut left = shm_outside(&self.domain_dir, &pids);
        while !left.is_empty() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(100));
            left = shm_outside(&self.domain_dir, &pids);
        }
        scn.check(
            "nothing of the scenario's processes left in /dev/shm",
            left.is_empty(),
            if left.is_empty() { "nothing left".to_string() } else { left.join(", ") },
        );
    }
}

// The floor of each of `windows` equal windows of `v`: what stays (see the growth rule).
pub(crate) fn floors(v: &[u64], windows: usize) -> Vec<u64> {
    let n = v.len();
    (0..windows).map(|k| v[k * n / windows..(k + 1) * n / windows].iter().copied().min().unwrap_or(0)).collect()
}

// Why the floors `f` grow: past `tol` of the first, or rising in every window by more than
// `slow` in all (when given).
pub(crate) fn grows(f: &[u64], tol: impl Fn(u64) -> u64, slow: Option<impl Fn(u64) -> u64>) -> Option<String> {
    let (first, last) = (f[0], f[f.len() - 1]);
    let shown = || f.iter().map(u64::to_string).collect::<Vec<_>>().join(" ");
    if last > first + tol(first) {
        return Some(format!("grew {first} -> {last} (floors {})", shown()));
    }
    if let Some(slow) = slow {
        if f.windows(2).all(|w| w[1] > w[0]) && last > first + slow(first) {
            return Some(format!("rose in every window {first} -> {last} (floors {})", shown()));
        }
    }
    None
}

// Why the floors `f` of a heap do not stop growing. A heap may step once (an allocator that
// keeps big blocks after the first are freed) and then hold: past `tol` it grows only while
// still rising in the second half by more than `slow`; rising in every window grows too.
fn stops_growing(f: &[u64], tol: impl Fn(u64) -> u64, slow: impl Fn(u64) -> u64) -> Option<String> {
    let why = grows(f, &tol, Some(&slow))?;
    let (first, mid, last) = (f[0], f[f.len() / 2], f[f.len() - 1]);
    let held = last <= first + tol(first) || last <= mid + slow(mid);
    if held && !why.starts_with("rose") {
        return None;
    }
    Some(why)
}

// The kind of a process: its name without a trailing number.
fn kind(name: &str) -> String {
    let k = name.trim_end_matches(|c: char| c.is_ascii_digit()).trim_end_matches(['-', '_']);
    if k.is_empty() {
        name.to_string()
    } else {
        k.to_string()
    }
}

// The children of this process, from every thread that may have started one.
fn children() -> Vec<u32> {
    let mut out = Vec::new();
    let Ok(tasks) = std::fs::read_dir("/proc/self/task") else { return out };
    for t in tasks.flatten() {
        if let Ok(s) = std::fs::read_to_string(t.path().join("children")) {
            out.extend(s.split_whitespace().filter_map(|p| p.parse::<u32>().ok()));
        }
    }
    out.sort_unstable();
    out.dedup();
    out
}

// Its start time (to tell a reused pid) and a sample; none for a zombie or one gone.
fn sample(pid: u32, t: f64) -> Option<(u64, Sample)> {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    // After the name, which may hold spaces: state is field 3, start time field 22.
    let rest = &stat[stat.rfind(')')? + 2..];
    let fields: Vec<&str> = rest.split_whitespace().collect();
    if fields.first() == Some(&"Z") {
        return None;
    }
    let started = fields.get(19)?.parse::<u64>().ok()?;
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).ok()?;
    let field = |name: &str| {
        status
            .lines()
            .find(|l| l.starts_with(name))
            .and_then(|l| l.split_whitespace().nth(1))
            .and_then(|v| v.parse::<u64>().ok())
            .unwrap_or(0)
    };
    let fds = std::fs::read_dir(format!("/proc/{pid}/fd")).ok()?.count() as u64;
    // Segments of shared memory: files of /dev/shm and sealed memory.
    let maps = std::fs::read_to_string(format!("/proc/{pid}/maps")).unwrap_or_default();
    let maps = maps.lines().filter(|l| l.contains("/dev/shm/") || l.contains("/memfd:")).count() as u64;
    let sample = Sample {
        t,
        rss_kb: field("VmRSS:"),
        anon_kb: field("RssAnon:"),
        shmem_kb: field("RssShmem:"),
        maps,
        fds,
        threads: field("Threads:"),
    };
    Some((started, sample))
}

// A worker's name in its scenario (from its arguments), or the program's name.
fn name_of(pid: u32) -> String {
    let cmd = std::fs::read(format!("/proc/{pid}/cmdline")).unwrap_or_default();
    let args: Vec<String> = cmd.split(|b| *b == 0).map(|a| String::from_utf8_lossy(a).into_owned()).collect();
    if let Some(at) = args.iter().position(|a| a == "worker") {
        if let Some(json) = args.get(at + 2) {
            if let Ok(v) = crate::jsonl::parse(json) {
                let n = crate::jsonl::str_of(&v, "name");
                if !n.is_empty() {
                    return n.to_string();
                }
            }
        }
    }
    let prog = args.first().map(|a| Path::new(a).file_name().map(|f| f.to_string_lossy().into_owned()));
    prog.flatten().unwrap_or_else(|| format!("pid{pid}"))
}

// Entries and KiB used under `dir`.
fn usage(dir: &Path) -> (u64, u64) {
    let (mut n, mut kib) = (0u64, 0u64);
    let mut stack = vec![dir.to_path_buf()];
    while let Some(d) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&d) else { continue };
        for e in entries.flatten() {
            let Ok(m) = e.metadata() else { continue };
            n += 1;
            kib += m.blocks() / 2;
            if m.is_dir() {
                stack.push(e.path());
            }
        }
    }
    (n, kib)
}

// What `/dev/shm` holds of CROM outside the domain `dir`, named after one of `pids`
// (`crom-<what>-<pid>-...`, as CROM names what a process makes there).
fn shm_outside(dir: &Path, pids: &[u32]) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir("/dev/shm") else { return Vec::new() };
    let mut out = Vec::new();
    for e in entries.flatten() {
        if e.path() == dir {
            continue;
        }
        let name = e.file_name().to_string_lossy().into_owned();
        let named =
            name.starts_with("crom") && name.split('-').any(|p| p.parse::<u32>().is_ok_and(|n| pids.contains(&n)));
        if named {
            out.push(name);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn floors_ignore_spikes_and_see_what_is_kept() {
        let mut v: Vec<u64> = (0..64).map(|i| 1000 + (i % 3) * 50).collect();
        v[10] = 90_000;
        v[50] = 90_000;
        let f = floors(&v, WINDOWS);
        assert!(f.iter().all(|&x| x == 1000), "{f:?}");
        assert_eq!(grows(&f, |_| 0, None::<fn(u64) -> u64>), None);
    }

    #[test]
    fn a_step_past_the_tolerance_grows_and_one_within_does_not() {
        let step = |to: u64| -> Vec<u64> { (0..64).map(|i| if i < 32 { 1000 } else { to }).collect() };
        assert!(grows(&floors(&step(1003), WINDOWS), |_| 2, None::<fn(u64) -> u64>).is_some());
        assert!(grows(&floors(&step(1002), WINDOWS), |_| 2, None::<fn(u64) -> u64>).is_none());
    }

    #[test]
    fn a_slow_leak_under_the_tolerance_is_seen_by_the_trend() {
        let v: Vec<u64> = (0..64).map(|i| 100_000 + i * 40).collect();
        let f = floors(&v, WINDOWS);
        let tol = |f: u64| (8 * 1024).max(f / 10);
        assert!(grows(&f, tol, None::<fn(u64) -> u64>).is_none());
        assert!(grows(&f, tol, Some(|_: u64| 1024u64)).is_some());
        // Rising in all windows but one: noise, not a trend.
        let mut g = f.clone();
        g[4] = g[3];
        assert!(grows(&g, tol, Some(|_: u64| 1024u64)).is_none());
    }

    #[test]
    fn a_heap_that_steps_once_and_holds_stops_growing_and_one_that_keeps_rising_does_not() {
        let tol = |f: u64| (8 * 1024).max(f / 10);
        let slow = |f: u64| 1024u64.max(f / 50);
        // Seen by the soak: one step of 11 MiB, then flat for the second half.
        let step = [3124, 3132, 3148, 14184, 13992, 14184, 14184, 14184];
        assert!(grows(&step, tol, Some(slow)).is_some());
        assert_eq!(stops_growing(&step, tol, slow), None);
        // A step late in the run, still rising in the second half: growth.
        let late = [3124, 3124, 3124, 3124, 3200, 9000, 12000, 14184];
        assert!(stops_growing(&late, tol, slow).is_some());
        // Steady growth past the tolerance.
        let leak: Vec<u64> = (0..8).map(|k| 10_000 + k * 2_000).collect();
        assert!(stops_growing(&leak, tol, slow).is_some());
        // Slow, under the tolerance, in every window: still a leak.
        let slow_leak: Vec<u64> = (0..8).map(|k| 100_000 + k * 400).collect();
        assert!(stops_growing(&slow_leak, tol, slow).is_some());
        // Noise.
        assert_eq!(stops_growing(&[5000, 5100, 4900, 5050, 5000, 5120, 4980, 5100], tol, slow), None);
    }

    #[test]
    fn kinds_drop_the_number() {
        assert_eq!(kind("churn_w12"), "churn_w");
        assert_eq!(kind("client-3"), "client");
        assert_eq!(kind("cromd"), "cromd");
        assert_eq!(kind("42"), "42");
    }

    #[test]
    fn shm_entries_are_attributed_by_pid() {
        let pid = std::process::id();
        let name = format!("crom-watch-unit-{pid}-x");
        let path = Path::new("/dev/shm").join(&name);
        std::fs::write(&path, b"x").unwrap();
        let found = shm_outside(Path::new("/dev/shm/none"), &[pid]);
        let other = shm_outside(Path::new("/dev/shm/none"), &[u32::MAX]);
        let inside = shm_outside(&path, &[pid]);
        std::fs::remove_file(&path).unwrap();
        assert_eq!(found, vec![name]);
        assert!(other.is_empty() && inside.is_empty());
    }
}
