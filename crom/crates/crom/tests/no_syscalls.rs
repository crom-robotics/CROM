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

//! The data path makes no system calls in steady state (D-47): reading, writing and the
//! cycles of a component. Every system call of the thread under test is seen through a
//! seccomp filter that hands it to another thread (`SECCOMP_RET_USER_NOTIF`), which notes
//! it and lets it go on: an exact count, with the name of each call, and no privileges.

use crom::{Begin, Component, Cycle, Domain, Message, MessageError, Options, Schedule};
use crom_idl::MemorySource;
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering::SeqCst};
use std::sync::Mutex;
use std::time::Duration;

/// Seeing the system calls of one thread.
mod watch {
    use super::*;

    /// A system call number as the watch keeps it: `c_long` is 64 bits on some machines and
    /// 32 on others (armv7).
    #[allow(clippy::useless_conversion)] // the same type on 64-bit machines only
    pub fn sys(n: libc::c_long) -> i64 {
        n.into()
    }

    #[repr(C)]
    struct SeccompData {
        nr: i32,
        arch: u32,
        instruction_pointer: u64,
        args: [u64; 6],
    }

    #[repr(C)]
    struct Notif {
        id: u64,
        pid: u32,
        flags: u32,
        data: SeccompData,
    }

    #[repr(C)]
    struct Resp {
        id: u64,
        val: i64,
        error: i32,
        flags: u32,
    }

    // <linux/seccomp.h>; the ioctls are _IOWR('!', n, struct), the same on every architecture.
    const SET_MODE_FILTER: libc::c_ulong = 1;
    const FLAG_NEW_LISTENER: libc::c_ulong = 1 << 3;
    const RET_USER_NOTIF: u32 = 0x7fc0_0000;
    const USER_NOTIF_FLAG_CONTINUE: u32 = 1;
    const IOCTL_NOTIF_RECV: libc::c_ulong = 0xc050_2100;
    const IOCTL_NOTIF_SEND: libc::c_ulong = 0xc018_2101;

    /// What the thread under test uses to say which of its calls count.
    pub struct Gate {
        counting: AtomicBool,
    }

    impl Gate {
        /// From here on, every system call counts. No system call itself.
        pub fn on(&self) {
            self.counting.store(true, SeqCst);
        }

        pub fn off(&self) {
            self.counting.store(false, SeqCst);
        }
    }

    /// Runs `body` on a thread of its own and returns what it returns, with the numbers of
    /// the system calls it made while its gate was on.
    pub fn calls<R: Send>(body: impl FnOnce(&Gate) -> R + Send) -> (R, Vec<i64>) {
        let gate = Gate { counting: AtomicBool::new(false) };
        let listener = AtomicI32::new(-1);
        // The thread under test: only its calls count, not those of threads it made.
        let tid = AtomicI32::new(0);
        let done = AtomicBool::new(false);
        let seen = Mutex::new(Vec::new());
        let result = std::thread::scope(|threads| {
            // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
            let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, SeqCst));
            threads.spawn(|| supervise(&listener, &tid, &done, &gate, &seen));
            let watched = threads.spawn(|| {
                // SAFETY: a plain system call, before the filter.
                tid.store(unsafe { libc::gettid() }, SeqCst);
                let fd = install();
                // The supervisor takes it from here: telling it is no system call.
                listener.store(fd, SeqCst);
                body(&gate)
            });
            let result = watched.join();
            done.store(true, SeqCst);
            result
        });
        let fd = listener.load(SeqCst);
        if fd >= 0 {
            // Threads the body made for good (the process's own, made at first use) carry the
            // filter: their calls go on being let through until none is left, never refused.
            std::thread::spawn(move || let_through_until_unused(fd));
        }
        match result {
            Ok(r) => (r, seen.into_inner().unwrap()),
            Err(panic) => std::panic::resume_unwind(panic),
        }
    }

    // Puts the calling thread under a filter that hands every system call over.
    fn install() -> i32 {
        let filter =
            [libc::sock_filter { code: (libc::BPF_RET | libc::BPF_K) as u16, jt: 0, jf: 0, k: RET_USER_NOTIF }];
        let program = libc::sock_fprog { len: 1, filter: filter.as_ptr().cast_mut() };
        // SAFETY: plain system calls with valid arguments; the filter only covers this thread.
        unsafe {
            assert_eq!(libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), 0, "no_new_privs");
            let fd = libc::syscall(libc::SYS_seccomp, SET_MODE_FILTER, FLAG_NEW_LISTENER, std::ptr::addr_of!(program));
            assert!(
                fd >= 0,
                "seccomp with a listener (Linux 5.5 or later) is needed to count system calls: {}",
                std::io::Error::last_os_error()
            );
            fd as i32
        }
    }

    // Lets every call of the threads still under the filter go on, until the kernel says none
    // is left (POLLHUP); then lets the listener go.
    fn let_through_until_unused(fd: i32) {
        loop {
            let mut poll = libc::pollfd { fd, events: libc::POLLIN, revents: 0 };
            // SAFETY: one valid pollfd.
            let ready = unsafe { libc::poll(&mut poll, 1, -1) };
            if ready > 0 && poll.revents & libc::POLLIN != 0 {
                // SAFETY: the kernel asks for a zeroed notification to fill.
                let mut notif: Notif = unsafe { std::mem::zeroed() };
                // SAFETY: a notification of the size the ioctl says.
                if unsafe { libc::ioctl(fd, IOCTL_NOTIF_RECV, &mut notif) } == 0 {
                    let resp = Resp { id: notif.id, val: 0, error: 0, flags: USER_NOTIF_FLAG_CONTINUE };
                    // SAFETY: a response of the size the ioctl says; an error means the thread is gone.
                    let _ = unsafe { libc::ioctl(fd, IOCTL_NOTIF_SEND, &resp) };
                }
            } else if ready < 0 && std::io::Error::last_os_error().kind() == std::io::ErrorKind::Interrupted {
                continue;
            } else if ready < 0 || poll.revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL) != 0 {
                break;
            }
        }
        // SAFETY: the listener is ours and nothing uses it any more.
        unsafe { libc::close(fd) };
    }

    fn supervise(listener: &AtomicI32, tid: &AtomicI32, done: &AtomicBool, gate: &Gate, seen: &Mutex<Vec<i64>>) {
        let fd = loop {
            let fd = listener.load(SeqCst);
            if fd >= 0 {
                break fd;
            }
            if done.load(SeqCst) {
                return;
            }
            std::thread::yield_now();
        };
        loop {
            let mut poll = libc::pollfd { fd, events: libc::POLLIN, revents: 0 };
            // SAFETY: one valid pollfd.
            let ready = unsafe { libc::poll(&mut poll, 1, 50) };
            if ready > 0 && poll.revents & libc::POLLIN != 0 {
                // SAFETY: the kernel asks for a zeroed notification to fill.
                let mut notif: Notif = unsafe { std::mem::zeroed() };
                // SAFETY: a notification of the size the ioctl says.
                if unsafe { libc::ioctl(fd, IOCTL_NOTIF_RECV, &mut notif) } != 0 {
                    // The thread went away meanwhile.
                    continue;
                }
                // The thread is stopped in this call: its gate cannot change meanwhile.
                if gate.counting.load(SeqCst) && i64::from(notif.pid) == i64::from(tid.load(SeqCst)) {
                    let nr = i64::from(notif.data.nr);
                    if nr == sys(libc::SYS_openat) {
                        // Same address space, and the thread waits in this call: its path
                        // can be read, for the message of a failure.
                        // SAFETY: the second argument of openat is a C string of the thread.
                        let path = unsafe { std::ffi::CStr::from_ptr(notif.data.args[1] as *const libc::c_char) };
                        OPENED.lock().unwrap().push(path.to_string_lossy().into_owned());
                    }
                    seen.lock().unwrap().push(nr);
                }
                let resp = Resp { id: notif.id, val: 0, error: 0, flags: USER_NOTIF_FLAG_CONTINUE };
                // SAFETY: a response of the size the ioctl says. An error means the thread
                // is gone.
                let _ = unsafe { libc::ioctl(fd, IOCTL_NOTIF_SEND, &resp) };
            } else if poll.revents & libc::POLLHUP != 0 || (ready == 0 && done.load(SeqCst)) {
                return;
            }
        }
    }

    // The calls with a 64-bit time of 32-bit Linux (glibc uses them), the same numbers on
    // every 32-bit architecture; libc does not name them yet.
    #[cfg(target_arch = "arm")]
    const CLOCK_GETTIME64: libc::c_long = 403;
    #[cfg(target_arch = "arm")]
    const CLOCK_NANOSLEEP_TIME64: libc::c_long = 407;
    #[cfg(target_arch = "arm")]
    const FUTEX_TIME64: libc::c_long = 422;

    /// The files opened while counting, by the last watch.
    pub static OPENED: Mutex<Vec<String>> = Mutex::new(Vec::new());

    /// The name of a system call, for the message of a failure.
    pub fn name(nr: i64) -> String {
        let mut known = vec![
            (libc::SYS_futex, "futex"),
            (libc::SYS_clock_nanosleep, "clock_nanosleep"),
            (libc::SYS_clock_gettime, "clock_gettime"),
            (libc::SYS_openat, "openat"),
            (libc::SYS_read, "read"),
            (libc::SYS_write, "write"),
            (libc::SYS_pread64, "pread64"),
            (libc::SYS_close, "close"),
            (libc::SYS_munmap, "munmap"),
            (libc::SYS_madvise, "madvise"),
            (libc::SYS_getdents64, "getdents64"),
            (libc::SYS_statx, "statx"),
            (libc::SYS_getpid, "getpid"),
            (libc::SYS_gettid, "gettid"),
            (libc::SYS_sched_yield, "sched_yield"),
            (libc::SYS_kill, "kill"),
            (libc::SYS_getrandom, "getrandom"),
        ];
        // Their names on 64-bit machines, and on 32-bit ARM (with the 64-bit time of glibc).
        #[cfg(target_pointer_width = "64")]
        known.extend([(libc::SYS_mmap, "mmap"), (libc::SYS_newfstatat, "newfstatat")]);
        #[cfg(target_arch = "arm")]
        known.extend([
            (libc::SYS_mmap2, "mmap2"),
            (libc::SYS_fstatat64, "fstatat64"),
            (CLOCK_GETTIME64, "clock_gettime64"),
            (CLOCK_NANOSLEEP_TIME64, "clock_nanosleep_time64"),
            (FUTEX_TIME64, "futex_time64"),
        ]);
        known.iter().find(|(n, _)| sys(*n) == nr).map_or_else(|| format!("syscall {nr}"), |(_, s)| s.to_string())
    }

    /// What sleeping until the next cycle uses: the wait, not the primitive.
    pub fn sleeps(nr: i64) -> bool {
        #[cfg(target_arch = "x86_64")]
        if nr == sys(libc::SYS_nanosleep) {
            return true;
        }
        #[cfg(target_arch = "arm")]
        if nr == sys(CLOCK_NANOSLEEP_TIME64) {
            return true;
        }
        nr == sys(libc::SYS_clock_nanosleep)
    }
}

// A message of fixed size, written straight into the buffer it is given.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Reading {
    count: u64,
    value: f64,
}

impl Message for Reading {
    const TYPE: &'static str = "test_msgs/msg/Reading";
    const IN_PLACE: bool = true;

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.resize(20, 0);
        self.encode_into(out).map(|_| ())
    }

    fn encode_into(&self, buf: &mut [u8]) -> Result<usize, MessageError> {
        if let Some(dst) = buf.get_mut(..20) {
            dst[..4].copy_from_slice(&crom::cdr::HEADER_LE);
            dst[4..12].copy_from_slice(&self.count.to_le_bytes());
            dst[12..20].copy_from_slice(&self.value.to_le_bytes());
        }
        Ok(20)
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let field = |o: usize| -> Result<[u8; 8], MessageError> {
            bytes.get(o..o + 8).and_then(|b| b.try_into().ok()).ok_or(MessageError(String::new()))
        };
        Ok(Reading { count: u64::from_le_bytes(field(4)?), value: f64::from_le_bytes(field(12)?) })
    }
}

fn component(dir: &str, name: &str) -> Component<MemorySource> {
    let mut source = MemorySource::new();
    source.insert(Reading::TYPE, "uint64 count\nfloat64 value");
    let domain = Domain::with_dir(7, std::path::Path::new(dir)).unwrap();
    Component::builder(name).domain(domain).interfaces(source).build().unwrap()
}

// Waits until the watcher has every writer under `dir` in hand, as a daemon has them a
// moment after they come.
fn until_watched(dir: &str) {
    let base = std::path::Path::new(dir);
    let start = std::time::Instant::now();
    loop {
        let watching = crom_shm::lifeline::WatchView::open(base).map_or(0, |w| w.watching());
        let lines = crom_shm::lifeline::listed(base);
        if watching != 0
            && !lines.is_empty()
            && lines.iter().all(|&(pid, start)| {
                crom_shm::lifeline::Lifeline::open(base, pid, start).is_some_and(|l| l.watched_by(watching))
            })
        {
            return;
        }
        assert!(start.elapsed() < Duration::from_secs(5), "the watcher never took the writers");
        std::thread::sleep(Duration::from_millis(5));
    }
}

// What saying a late cycle takes: the line (a write) and, for a real-time cycle, its thread's
// figures, read once for its cause (D-184): never a read without the line.
// A late cycle wakes the thread of the console (D-186), which never waits, and reads the
// figures of its thread to say why (D-184): nothing is written by it.
fn says_late(nr: i64) -> bool {
    nr == watch::sys(libc::SYS_futex) || nr == watch::sys(libc::SYS_pread64)
}

// The wakes of the console and the figures read among `calls`: one line at most, so at most
// one of each (a wake only when the thread of the console sleeps, D-186).
fn late_lines(calls: &[i64]) -> (usize, usize) {
    let count = |n: libc::c_long| calls.iter().filter(|&&nr| nr == watch::sys(n)).count();
    let (woke, read) = (count(libc::SYS_futex), count(libc::SYS_pread64));
    assert!(read <= 1 && woke <= 1, "{woke} wakes, {read} reads of the thread's figures");
    (woke, read)
}

// The calls made, by name, apart from those `allowed` lets through.
fn unexpected(calls: &[i64], allowed: impl Fn(i64) -> bool) -> Vec<String> {
    calls.iter().filter(|&&nr| !allowed(nr)).map(|&nr| watch::name(nr)).collect()
}

// Verifies SR-30.
#[test]
fn reading_and_writing_make_no_system_calls() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-io", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let mut out = c.connect_out::<Reading>("/reading").unwrap();
    let mut other = c.connect_out::<Reading>("/reading").unwrap();
    let mut input = c.connect_in::<Reading>("/reading").unwrap();
    let mut bytes = c.connect_in_bytes("/reading", Reading::TYPE, Options::default()).unwrap();
    // The daemon, come after the component: the death of a writer is marked as soon as it
    // happens, and the readers, once they find it (the first round), need not look at /proc.
    let watcher = crom_shm::lifeline::Watcher::start(std::path::Path::new(&dir)).unwrap();
    until_watched(&dir);
    let (rounds, calls) = watch::calls(|gate| {
        let mut round = |n: u64| {
            out.set(&Reading { count: n, value: 0.5 }).unwrap();
            assert!(input.updated().unwrap());
            assert_eq!(input.get().unwrap().unwrap().count, n);
            assert!(input.get_fresh(Duration::from_secs(60)).unwrap().is_some());
            assert!(bytes.take().unwrap().is_some());
            assert!(bytes.latest().unwrap().is_some() && !bytes.updated().unwrap());
            out.set(&Reading { count: n, value: 1.5 }).unwrap();
            other.set(&Reading { count: n, value: 2.5 }).unwrap();
            let mut sum = 0.0;
            assert_eq!(input.drain(|m, _| sum += m.value).unwrap(), 2);
            assert!(input.has_writer() && input.writers() == 2);
        };
        // The first round finds the writers.
        round(1);
        gate.on();
        // Longer than the 100 ms the writers of a topic are remembered.
        let start = std::time::Instant::now();
        let mut n = 2;
        while start.elapsed() < Duration::from_millis(300) {
            round(n);
            n += 1;
        }
        gate.off();
        n
    });
    assert!(rounds > 100, "only {rounds} rounds");
    assert_eq!(unexpected(&calls, |_| false), Vec::<String>::new(), "the data path made system calls");
    drop((out, other, input, bytes, c, watcher));
    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies SR-30.
#[test]
fn the_cycles_of_a_component_make_no_system_calls_but_to_wait() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-cycle", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    // The daemon, there before the component, as it usually is.
    let watcher = crom_shm::lifeline::Watcher::start(std::path::Path::new(&dir)).unwrap();
    let mut c = component(&dir, "node");
    let mut out = c.connect_out::<Reading>("/reading").unwrap();
    let mut input = c.connect_in::<Reading>("/reading").unwrap();
    let mut starving = c.connect_in::<Reading>("/nobody").unwrap();
    input.set_max_age(Some(Duration::from_secs(60)));
    starving.set_max_age(Some(Duration::from_secs(60)));
    let schedule = Schedule::every(Duration::from_micros(500)).handle_signals(false);
    until_watched(&dir);
    let (steps, calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        let mut held = Cycle::for_component_as(&c, "held", schedule).unwrap();
        let mut one = |n: u64| {
            out.set(&Reading { count: n, value: 0.25 }).unwrap();
            let mut ports = (&mut input,);
            match cycle.begin(&mut ports).unwrap() {
                Begin::Step(_) => {
                    let span = cycle.span("work");
                    assert_eq!(ports.0.get().unwrap().unwrap().count, n);
                    assert!(ports.0.has_writer());
                    drop(span);
                    cycle.end(&mut ports);
                }
                other => panic!("unexpected {other:?}"),
            }
            assert!(matches!(held.begin(&mut &mut starving).unwrap(), Begin::Held(_)));
        };
        // The first cycles make the transitions to the starting state and name the stretch.
        one(1);
        one(2);
        gate.on();
        for n in 3..=600 {
            one(n);
        }
        gate.off();
        let report = cycle.report();
        drop((cycle, held));
        (report.steps, report.deadline_misses)
    });
    assert_eq!(steps.0, 600);
    // A late cycle is said on the console, at once and then at most every ten seconds: the
    // wake of the thread of the console (D-186), which never waits, is the only other call,
    // and only on a busy machine. Nothing is written here.
    let said = calls.iter().filter(|&&nr| nr == watch::sys(libc::SYS_futex)).count();
    assert!(said == 0 || (steps.1 > 0 && said == 1), "{said} lines for {} late cycles", steps.1);
    assert_eq!(
        unexpected(&calls, |nr| watch::sleeps(nr) || (says_late(nr) && late_lines(&calls).0 <= 1)),
        Vec::<String>::new(),
        "a cycle made system calls (opened: {:?})",
        watch::OPENED.lock().unwrap()
    );
    drop((out, input, starving, c, watcher));
    let _ = std::fs::remove_dir_all(&dir);
}

// A late cycle says so with one wake of the thread of the console (D-186), while another
// thread holds the console of the process: it does not wait for it (two tests that warned at
// once on a loaded machine made each other wait on the lock of `std::io::stderr()`).
// Verifies SR-30.
#[test]
fn a_late_cycle_says_so_without_waiting_for_the_console() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-console", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let c = component(&dir, "node");
    let schedule = Schedule::every(Duration::from_millis(2)).deadline(Duration::from_millis(1)).handle_signals(false);
    let (held, done) = (AtomicBool::new(false), AtomicBool::new(false));
    let ((steps, late), calls) = std::thread::scope(|threads| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| held.store(true, SeqCst));
        // Whoever writes on the console of the process, as long as the cycles run.
        threads.spawn(|| {
            let console = std::io::stderr().lock();
            held.store(true, SeqCst);
            let start = std::time::Instant::now();
            while !done.load(SeqCst) && start.elapsed() < Duration::from_secs(1) {
                std::thread::sleep(Duration::from_millis(1));
            }
            drop(console);
        });
        while !held.load(SeqCst) {
            std::thread::yield_now();
        }
        let watched = watch::calls(|gate| {
            let mut cycle = Cycle::for_component(&c, schedule).unwrap();
            let mut one = |n: u32| match cycle.begin(&mut ()).unwrap() {
                Begin::Step(_) => {
                    // Late: busy past the deadline, on the clock that makes no system call.
                    if n == 3 {
                        let start = std::time::Instant::now();
                        while start.elapsed() < Duration::from_millis(3) {}
                    }
                    cycle.end(&mut ());
                }
                other => panic!("unexpected {other:?}"),
            };
            one(0);
            one(1);
            gate.on();
            for n in 2..6 {
                one(n);
            }
            gate.off();
            let report = cycle.report();
            drop(cycle);
            (report.steps, report.deadline_misses)
        });
        done.store(true, SeqCst);
        watched
    });
    assert_eq!(steps, 6);
    assert!(late >= 1, "the busy step was late");
    // Said at once: here, or in the first cycles if a loaded machine made one late already.
    let said = calls.iter().filter(|&&nr| nr == watch::sys(libc::SYS_futex)).count();
    assert!(said <= 1, "{said} lines");
    assert_eq!(
        unexpected(&calls, |nr| watch::sleeps(nr) || (says_late(nr) && late_lines(&calls).0 <= 1)),
        Vec::<String>::new(),
        "a late cycle waited to say so"
    );
    drop(c);
    let _ = std::fs::remove_dir_all(&dir);
}

// A late real-time cycle says its cause (D-184): its thread's figures, read once when it says
// the line, never in a cycle that was not late; and its status page carries the cause.
// Verifies SR-30.
#[test]
fn a_late_real_time_cycle_reads_its_figures_once_to_say_why() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-cause", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let c = component(&dir, "node");
    let schedule = Schedule::every(Duration::from_millis(2))
        .deadline(Duration::from_millis(1))
        .realtime(crom::Realtime::IfPermitted)
        .handle_signals(false);
    let (((late, rt, said), page), calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        let one = |cycle: &mut Cycle, n: u32| match cycle.begin(&mut ()).unwrap() {
            Begin::Step(_) => {
                // Its own work past the deadline, on the clock that makes no system call: in
                // the first counted cycle, so that a line said here is of it.
                if n == 2 {
                    let start = std::time::Instant::now();
                    while start.elapsed() < Duration::from_millis(3) {}
                }
                cycle.end(&mut ());
            }
            other => panic!("unexpected {other:?}"),
        };
        one(&mut cycle, 0);
        one(&mut cycle, 1);
        // Late already (a loaded machine): its line was said then, not in what is watched.
        let before = cycle.report().deadline_misses;
        gate.on();
        for n in 2..8 {
            one(&mut cycle, n);
        }
        gate.off();
        let report = cycle.report();
        let said = usize::from(before == 0 && report.deadline_misses > 0);
        // Its page, while it is there.
        let page = crom_shm::scan_status(&c.domain().status_dir())
            .unwrap()
            .into_iter()
            .map(|(_, i)| i.status)
            .find(|s| s.late_cause != crom_shm::LATE_UNKNOWN);
        drop(cycle);
        ((report.deadline_misses, report.realtime.is_some(), said), page)
    });
    assert!(late >= 1, "the busy step was late");
    assert_eq!(
        unexpected(&calls, |nr| watch::sleeps(nr) || says_late(nr)),
        Vec::<String>::new(),
        "a late cycle made other calls to say why"
    );
    let (_, read) = late_lines(&calls);
    // In real time the line says why: read here if said here (the first miss is said at once).
    assert!(!rt || read == said, "{said} lines, {read} reads");
    if rt && said == 1 {
        assert!(
            page.is_some_and(|s| s.late_cause == crom_shm::LATE_OWN_WORK && s.late_cause_ns >= 3_000_000),
            "{page:?}"
        );
    }
    drop(c);
    let _ = std::fs::remove_dir_all(&dir);
}

// Readers that join and leave its outputs and writers of its input replaced while it runs
// cost a real-time thread no system call, in its steps nor between its cycles: the
// discoverer of the process prepares them, the ports only swap (D-170, MEM-02).
// Verifies SR-30.
#[test]
fn readers_and_writers_that_come_and_go_cost_a_real_time_cycle_no_system_call() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-churn", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let watcher = crom_shm::lifeline::Watcher::start(std::path::Path::new(&dir)).unwrap();
    let mut c = component(&dir, "node");
    let fixed = Options { fixed: true, ..Options::default() };
    let mut out = c.connect_out_with::<Reading>("/mine", fixed).unwrap();
    let mut input = c.connect_in::<Reading>("/theirs").unwrap();
    // Others: readers of its output and writers of its input, made and dropped all along.
    let stop = std::sync::Arc::new(AtomicBool::new(false));
    // How many changes the churn made so far: the cycles go on until it made enough (a thread
    // of no real time on a loaded machine makes fewer in a given time: 16.18).
    let made = std::sync::Arc::new(std::sync::atomic::AtomicU32::new(0));
    let churn = {
        let (dir, stop, fixed, made) = (dir.clone(), stop.clone(), fixed, made.clone());
        std::thread::spawn(move || {
            let mut other = component(&dir, "other");
            let mut writer = other.connect_out_with::<Reading>("/theirs", fixed).unwrap();
            let mut changes = 0u32;
            while !stop.load(SeqCst) {
                let reader = other.connect_in::<Reading>("/mine").unwrap();
                writer.set(&Reading { count: 1, value: 0.0 }).unwrap();
                std::thread::sleep(Duration::from_millis(3));
                drop(reader);
                // A new writer in the place of the old one.
                let next = other.connect_out_with::<Reading>("/theirs", fixed).unwrap();
                drop(std::mem::replace(&mut writer, next));
                writer.set(&Reading { count: 2, value: 0.0 }).unwrap();
                changes += 1;
                made.store(changes, SeqCst);
                std::thread::sleep(Duration::from_millis(3));
            }
            changes
        })
    };
    let schedule =
        Schedule::every(Duration::from_micros(500)).realtime(crom::Realtime::IfPermitted).handle_signals(false);
    until_watched(&dir);
    let (steps, calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        // How many times the step read another writer than before.
        let (mut last, switches) = (None, std::cell::Cell::new(0u32));
        let mut one = |n: u64| {
            let mut ports = (&mut input, &mut out);
            match cycle.begin(&mut ports).unwrap() {
                Begin::Step(_) => {
                    let _ = ports.0.get().unwrap();
                    let writer = ports.0.info().map(|i| i.writer);
                    if writer.is_some() && writer != last {
                        switches.set(switches.get() + 1);
                        last = writer;
                    }
                    ports.1.set(&Reading { count: n, value: 0.25 }).unwrap();
                    cycle.end(&mut ports);
                }
                other => panic!("unexpected {other:?}"),
            }
        };
        // The first cycles enter real time (if allowed) and make the transitions.
        one(1);
        one(2);
        gate.on();
        // A thousand cycles at least, and until the churn made twenty changes and the step read
        // five of its writers: when the discoverer (no real time) gets a processor is the
        // machine's (16.18). At most a hundred thousand: 50 s.
        let mut n = 3;
        while n <= 1000 || ((made.load(SeqCst) < 20 || switches.get() < 5) && n < 100_000) {
            one(n);
            n += 1;
        }
        gate.off();
        drop(one);
        let report = cycle.report();
        drop(cycle);
        (report.steps, report.deadline_misses, switches.get(), n - 1)
    });
    stop.store(true, SeqCst);
    let changes = churn.join().unwrap();
    assert_eq!(steps.0, steps.3);
    assert!(steps.2 >= 5, "the step read only {} writers: the replaced ones were not taken", steps.2);
    assert!(changes >= 20, "only {changes} changes of readers and writers");
    let said = calls.iter().filter(|&&nr| nr == watch::sys(libc::SYS_futex)).count();
    assert!(said == 0 || (steps.1 > 0 && said == 1), "{said} lines for {} late cycles", steps.1);
    assert_eq!(
        unexpected(&calls, |nr| watch::sleeps(nr) || (says_late(nr) && late_lines(&calls).0 <= 1)),
        Vec::<String>::new(),
        "a real-time cycle made system calls while others came and went"
    );
    drop((out, input, c, watcher));
    let _ = std::fs::remove_dir_all(&dir);
}

// Without the daemon, the writers are looked at between cycles, when there is time; a step
// asks without a system call.
// Verifies SR-30.
#[test]
fn without_the_daemon_a_step_still_makes_no_system_calls() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-alone", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let mut out = c.connect_out::<Reading>("/reading").unwrap();
    let mut input = c.connect_in::<Reading>("/reading").unwrap();
    let schedule = Schedule::every(Duration::from_millis(2)).handle_signals(false);
    let (steps, calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        // Long enough for the writers to be looked at again between cycles.
        for n in 1..=150 {
            out.set(&Reading { count: n, value: 0.25 }).unwrap();
            let mut ports = (&mut input,);
            match cycle.begin(&mut ports).unwrap() {
                Begin::Step(_) => {
                    // Only the step counts here: the wait may look at /proc.
                    if n > 2 {
                        gate.on();
                    }
                    assert_eq!(ports.0.get().unwrap().unwrap().count, n);
                    assert!(ports.0.has_writer() && ports.0.writers() == 1);
                    gate.off();
                    cycle.end(&mut ports);
                }
                other => panic!("unexpected {other:?}"),
            }
        }
        let steps = cycle.report().steps;
        drop(cycle);
        steps
    });
    assert_eq!(steps, 150);
    assert_eq!(unexpected(&calls, |_| false), Vec::<String>::new(), "a step made system calls");
    drop((out, input, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// The watch itself: it sees what it must, and only while the gate is on.
#[test]
fn the_watch_sees_every_call_and_only_while_asked() {
    let ((), calls) = watch::calls(|gate| {
        // SAFETY: plain system calls.
        unsafe { libc::getpid() };
        gate.on();
        unsafe {
            libc::getppid();
            libc::sched_yield();
        }
        gate.off();
        unsafe { libc::getpid() };
    });
    assert_eq!(calls, vec![watch::sys(libc::SYS_getppid), watch::sys(libc::SYS_sched_yield)]);
}

// With the black box on (D-109), what a step says goes to memory only: the daemon is woken
// after the step, between cycles.
// D-186: a step that logs never writes the console. Here the console of the process is a
// pipe nobody reads: the steps keep going and make no system call, the lines that find the
// queue full are counted (on the status page too), and the run ends.
#[test]
fn a_step_that_logs_never_waits_for_the_console() {
    use std::io::Read;
    let dir = format!("/dev/shm/crom-nosyscall-{}-pipe", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "a_step_that_logs_into_a_stuck_console", "--nocapture", "--test-threads=1"])
        .env("CROM_STUCK_CONSOLE_DIR", &dir)
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let start = std::time::Instant::now();
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break status;
        }
        if start.elapsed() > Duration::from_secs(30) {
            let _ = child.kill();
            let _ = child.wait();
            panic!("a step waited for the console: the run never ended");
        }
        std::thread::sleep(Duration::from_millis(20));
    };
    let mut said = String::new();
    child.stdout.take().unwrap().read_to_string(&mut said).unwrap();
    assert!(status.success(), "{said}");
    let result = said.lines().find_map(|l| l.split_once("RESULT ").map(|(_, r)| r)).unwrap_or_else(|| panic!("{said}"));
    let numbers: Vec<u64> = result.split(' ').map(|n| n.parse().unwrap()).collect();
    let [steps, calls, lost, on_page] = numbers[..] else { panic!("{said}") };
    assert_eq!((steps, calls), (980, 0), "steps that logged made system calls: {said}");
    // 1000 lines of 900 bytes: the queue keeps 256, the pipe takes about 72, the rest is lost.
    assert!(lost >= 1000 - 256 - 100, "{said}");
    assert!(on_page > 0 && on_page <= lost, "{said}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_step_that_logs_into_a_stuck_console() {
    // Only as the process of the test above, whose console nobody reads.
    let Ok(dir) = std::env::var("CROM_STUCK_CONSOLE_DIR") else { return };
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let mut log = c.logger();
    assert!(!log.publishes());
    let text = "x".repeat(900);
    let schedule = Schedule::every(Duration::from_millis(1)).handle_signals(false);
    let ((steps, on_page), calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        let mut steps = 0;
        for n in 1..=1000u64 {
            match cycle.begin(&mut ()).unwrap() {
                Begin::Step(_) => {
                    // Past the first steps, which make the transitions.
                    if n > 20 {
                        gate.on();
                        steps += 1;
                    }
                    log.warn(&text);
                    gate.off();
                    cycle.end(&mut ());
                }
                other => panic!("unexpected {other:?}"),
            }
        }
        let found = crom_shm::scan_status(&c.domain().status_dir()).unwrap();
        let page = found.into_iter().find(|(_, info)| info.name == "/node").map(|(path, _)| path).unwrap();
        let on_page = crom_shm::read_status(&page).unwrap().unwrap().status.console_lost;
        drop(cycle);
        (steps, on_page)
    });
    let calls = unexpected(&calls, |_| false).len();
    println!("RESULT {steps} {calls} {} {on_page}", crom::console::lost());
    drop((log, c));
    let _ = std::fs::remove_dir_all(&dir);
}

// D-189: the process says things on /rosout, as the node called as the program, and a step
// that does makes no system call (the console is woken after it). In a process of its own:
// the component of the process is one per process, made from its environment.
#[test]
fn a_step_of_the_process_says_it_on_rosout_without_system_calls() {
    use std::io::Read;
    let dir = format!("/dev/shm/crom-nosyscall-{}-process", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "a_step_of_the_process_that_logs", "--nocapture", "--test-threads=1"])
        .env("CROM_PROCESS_LOG_DIR", &dir)
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    let start = std::time::Instant::now();
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break status;
        }
        if start.elapsed() > Duration::from_secs(30) {
            let _ = child.kill();
            let _ = child.wait();
            panic!("the process that logs never ended");
        }
        std::thread::sleep(Duration::from_millis(20));
    };
    let mut said = String::new();
    child.stdout.take().unwrap().read_to_string(&mut said).unwrap();
    assert!(status.success(), "{said}");
    let result = said.lines().find_map(|l| l.split_once("RESULT ").map(|(_, r)| r)).unwrap_or_else(|| panic!("{said}"));
    let (counts, calls) = result.split_once(' ').unwrap_or((result, ""));
    assert_eq!(calls, "calls:", "steps of the process that logged made system calls: {said}");
    // Every line reached /rosout with the name of the program, the 20 warming steps' too.
    assert_eq!(counts, "180/200", "{said}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_step_of_the_process_that_logs() {
    // Only as the process of the test above.
    let Ok(dir) = std::env::var("CROM_PROCESS_LOG_DIR") else { return };
    std::env::set_var("CROM_SHM_DIR", &dir);
    std::env::set_var("ROS_DOMAIN_ID", "44");
    std::env::set_var("CROM_AUTOSTART", "0");
    let me = crom::process::component().unwrap();
    // A reader that does not wait on /rosout: a writer wakes only one that sleeps on it.
    let mut watcher = Component::builder("watcher").build().unwrap();
    let options = Options { depth: 1000, ..Options::default() };
    let mut rosout = watcher.connect_in_with::<crom::msg::Log>("/rosout", options).unwrap();
    let schedule = Schedule::every(Duration::from_millis(1)).handle_signals(false);
    let (steps, calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(me, schedule).unwrap();
        let mut steps = 0;
        for n in 1..=200u64 {
            match cycle.begin(&mut ()).unwrap() {
                Begin::Step(_) => {
                    // Past the first steps, which make the transitions and warm the logger.
                    if n > 20 {
                        gate.on();
                        steps += 1;
                    }
                    crom::process::warn("odd but alive");
                    gate.off();
                    cycle.end(&mut ());
                }
                other => panic!("unexpected {other:?}"),
            }
        }
        drop(cycle);
        steps
    });
    let mut reached = 0;
    rosout.drain(|m, _| reached += usize::from(m.name == me.name() && m.msg == "odd but alive")).unwrap();
    println!("RESULT {steps}/{reached} calls:{}", unexpected(&calls, |_| false).join(","));
    drop((rosout, watcher));
    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies SR-30.
#[test]
fn with_the_black_box_on_a_step_that_warns_makes_no_system_calls() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-box", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        crom::Domain::file_in(std::path::Path::new(&dir), crom::Domain::blackbox_settings),
        "ring\t262144\n",
    )
    .unwrap();
    let watcher = crom_shm::lifeline::Watcher::start(std::path::Path::new(&dir)).unwrap();
    let mut c = component(&dir, "node");
    let mut log = c.logger();
    log.set_console(false);
    let mut input = c.connect_in::<Reading>("/nobody").unwrap();
    let schedule = Schedule::every(Duration::from_millis(1)).handle_signals(false);
    // Nobody writes here: /rosout is not installed in this test, so the warnings go only to the box.
    assert!(!log.publishes());
    let ring = crom_shm::blackbox::BoxRing::open(std::path::Path::new(&dir), 0).unwrap();
    // Like the daemon: woken by an important event, or only after 10 s.
    let seen = ring.important();
    let woken = std::thread::spawn({
        let ring = crom_shm::blackbox::BoxRing::open(std::path::Path::new(&dir), 0).unwrap();
        move || {
            let start = std::time::Instant::now();
            ring.wait_important(seen, Duration::from_secs(10));
            start.elapsed()
        }
    });
    let (counted, calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        let mut counted = 0;
        for n in 1..=200u64 {
            let mut ports = (&mut input,);
            match cycle.begin(&mut ports).unwrap() {
                Begin::Step(_) => {
                    // Past the first steps, which make the transitions and warm the logger.
                    if n > 20 {
                        gate.on();
                        counted += 1;
                    }
                    log.warn("odd but alive");
                    gate.off();
                    cycle.end(&mut ports);
                }
                other => panic!("unexpected {other:?}"),
            }
        }
        drop(cycle);
        counted
    });
    assert_eq!(counted, 180);
    assert_eq!(unexpected(&calls, |_| false), Vec::<String>::new(), "a step that warns made system calls");
    assert!(woken.join().unwrap() < Duration::from_secs(5), "the daemon was never woken after a step");
    let mut pos = 0;
    let mut warnings = 0;
    while let crom_shm::boxring::Read::Good(record, next) = ring.read(pos) {
        let e = crom::blackbox::Entry::of(&record);
        if e.kind == Some(crom::blackbox::Kind::Log) {
            assert_eq!((e.level, e.source.as_str(), e.text.as_str()), (crom::Level::Warn, "node", "odd but alive"));
            warnings += 1;
        }
        pos = next;
    }
    assert_eq!(warnings, 200, "every warning is in the box");
    assert!(ring.important() >= 200);
    drop((log, input, c, watcher, ring));
    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies SR-30.
#[test]
fn with_integrity_signing_checking_and_refusing_in_a_step_make_no_system_calls() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-integrity", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let mut c = component(&dir, "node");
    let checked = Options { history: 4, ..Options::default().integrity() };
    let mut out = c.connect_out_with::<Reading>("/reading", checked).unwrap();
    // A writer that adds no check, next to it: what it writes is refused.
    // Fixed, as in real time: its first message makes no memory again.
    let mut unchecked = c.connect_out_bytes("/reading", Reading::TYPE, Options::default().fixed()).unwrap();
    let mut input = c.connect_in_with::<Reading>("/reading", Options::default().integrity()).unwrap();
    let mut bytes = c.connect_in_bytes("/reading", Reading::TYPE, Options::default().integrity()).unwrap();
    let watcher = crom_shm::lifeline::Watcher::start(std::path::Path::new(&dir)).unwrap();
    until_watched(&dir);
    let mut encoded = Vec::new();
    Reading { count: 0, value: 9.0 }.encode(&mut encoded).unwrap();
    // A writer maps its readers on its first loan: one that publishes nothing, here.
    assert!(unchecked.set_with(|_| Err(MessageError("not yet".into()))).is_err());
    let schedule = Schedule::every(Duration::from_millis(1)).handle_signals(false);
    let (counted, calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        let mut counted = 0u64;
        for n in 1..=200u64 {
            match cycle.begin(&mut ()).unwrap() {
                Begin::Step(_) => {
                    // Past the first steps, which make the transitions.
                    if n > 20 {
                        gate.on();
                        counted += 1;
                    }
                    out.set(&Reading { count: n, value: 0.5 }).unwrap();
                    assert_eq!(input.get().unwrap().unwrap().count, n);
                    assert!(bytes.take().unwrap().is_some_and(|(b, _)| b != encoded.as_slice()), "the checked one");
                    // Only where the calls are counted: the first refusal is the one that
                    // would be said at once outside a step.
                    if n > 20 {
                        unchecked.set(&encoded).unwrap();
                        assert!(bytes.take().unwrap().is_none(), "the unchecked one is refused");
                    }
                    let mut drained = 0;
                    input.drain(|m, _| drained += u64::from(m.count == n)).unwrap();
                    assert!(drained <= 1);
                    gate.off();
                    cycle.end(&mut ());
                }
                other => panic!("unexpected {other:?}"),
            }
        }
        drop(cycle);
        counted
    });
    assert_eq!(counted, 180);
    assert_eq!(unexpected(&calls, |_| false), Vec::<String>::new(), "integrity in a step made system calls");
    assert_eq!(bytes.refused(), 180, "each unchecked message refused once");
    drop((out, unchecked, input, bytes, c, watcher));
    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies SR-30.
#[test]
fn a_guarded_state_free_makes_no_system_calls() {
    let dir = format!("/dev/shm/crom-nosyscall-{}-guarded", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let c = component(&dir, "node");
    let guarded = crom::Guarded::new("costmap", [0u8; 64], &[]).unwrap();
    let schedule =
        Schedule::every(Duration::from_micros(500)).realtime(crom::Realtime::IfPermitted).handle_signals(false);
    let (uses, calls) = watch::calls(|gate| {
        let mut cycle = Cycle::for_component(&c, schedule).unwrap();
        let mut one = |n: u32| match cycle.begin(&mut ()).unwrap() {
            Begin::Step(_) => {
                // Held in a real-time step: measured on the monotonic clock, no system call.
                for k in 0..10u32 {
                    guarded.with(|cells| cells[((n + k) % 64) as usize] += 1).unwrap();
                }
                cycle.end(&mut ());
            }
            other => panic!("unexpected {other:?}"),
        };
        // The first cycles enter real time (if allowed) and the first use learns its thread id.
        one(0);
        one(1);
        gate.on();
        for n in 2..102 {
            one(n);
        }
        gate.off();
        guarded.stats().uses
    });
    assert_eq!(uses, 1020);
    // Only a holder of higher priority, or one already there, goes to the system; a late cycle
    // on a busy machine says one line.
    let said = calls.iter().filter(|&&nr| nr == watch::sys(libc::SYS_futex)).count();
    assert!(said <= 1, "{said} lines");
    assert_eq!(
        unexpected(&calls, |nr| watch::sleeps(nr) || (says_late(nr) && late_lines(&calls).0 <= 1)),
        Vec::<String>::new(),
        "with() in a real-time step made system calls"
    );
    drop(c);
    let _ = std::fs::remove_dir_all(&dir);
}

// Outside a real-time step a hold is measured on the processor clock of its thread (a
// preempted holder holds for what it ran): one clock_gettime when it takes it and one when it
// gives it back, nothing else.
#[test]
fn a_guarded_state_held_outside_real_time_asks_only_its_thread_clock() {
    let guarded = crom::Guarded::new("costmap", [0u8; 64], &[]).unwrap();
    let (uses, calls) = watch::calls(|gate| {
        // The first use, on this thread, learns its thread id.
        guarded.with(|cells| cells[0] = 1).unwrap();
        gate.on();
        for n in 0..100u32 {
            guarded.with(|cells| cells[(n % 64) as usize] += 1).unwrap();
        }
        gate.off();
        guarded.stats().uses
    });
    assert_eq!(uses, 101);
    let clock = watch::sys(libc::SYS_clock_gettime);
    assert_eq!(calls.iter().filter(|&&nr| nr == clock).count(), 200, "{:?}", unexpected(&calls, |_| false));
    assert_eq!(unexpected(&calls, |nr| nr == clock), Vec::<String>::new(), "with() made other system calls");
}
