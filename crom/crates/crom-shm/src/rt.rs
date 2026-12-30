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

//! Real-time scheduling of the calling thread, asked from the operating system.

use std::io;

/// Highest priority this crate asks for. Above it are the threads of the kernel that a
/// component must not starve.
pub const MAX_PRIORITY: i32 = 90;

/// The priority for work with this deadline: the shorter the deadline, the higher
/// (deadline monotonic). Every process computes the same from the same deadline, so
/// components in different processes are ordered without talking to each other.
///
/// 100 µs or less is 90, and each tenfold longer deadline is ten less: 1 ms is 80,
/// 10 ms is 70, 100 ms is 60, 1 s is 50. Never less than 1.
#[must_use]
pub fn priority_for(deadline_ns: u64) -> i32 {
    let ratio = (deadline_ns.max(1) as f64 / 100_000.0).log10();
    let priority = f64::from(MAX_PRIORITY) - (10.0 * ratio).round();
    // In range by construction of the clamp; the cast cannot truncate.
    priority.clamp(1.0, f64::from(MAX_PRIORITY)) as i32
}

/// The calling thread under real-time scheduling; it goes back to how it was when
/// this is dropped. It never leaves its thread (D-168): dropped elsewhere it would give back
/// that other thread and leave this one in real time.
///
/// ```compile_fail
/// let rt = crom_shm::rt::RealTime::enter(10, None).unwrap();
/// std::thread::spawn(move || drop(rt));
/// ```
#[derive(Debug)]
pub struct RealTime {
    scheduled: Prioritized,
    // Dropped after the scheduling is given back (fields drop in order).
    pinned: Option<Pinned>,
}

// Not `Send` nor `Sync`: what holds it stays on the thread that made it.
type Here = std::marker::PhantomData<*const ()>;

/// The calling thread under fixed-priority real-time scheduling (`SCHED_FIFO`), and nothing
/// else: what [`RealTime::enter`] does with the scheduler, on its own. Its memory is not locked
/// nor its stack touched, so a page fault can still delay it; ordinary load cannot. For a
/// thread that carries data to real-time work without bounded steps of its own: cromd's way
/// in and out of ROS 2 (D-193). Threads it makes inherit it, as Linux does; CROM's own workers
/// leave it ([`ordinary`]). It goes back to how it was when dropped, and never leaves its
/// thread (D-168).
///
/// ```compile_fail
/// let p = crom_shm::rt::Prioritized::enter(10).unwrap();
/// std::thread::spawn(move || drop(p));
/// ```
#[derive(Debug)]
pub struct Prioritized {
    priority: i32,
    previous_policy: libc::c_int,
    previous: libc::sched_param,
    _here: Here,
}

impl Prioritized {
    /// Puts the calling thread under `SCHED_FIFO` with `priority` (1 to [`MAX_PRIORITY`]).
    /// On failure the thread is as it was.
    pub fn enter(priority: i32) -> io::Result<Self> {
        if !(1..=MAX_PRIORITY).contains(&priority) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("priority {priority} is not 1 to 90")));
        }
        let (previous_policy, previous) =
            crate::sys::scheduler().map_err(|e| with("cannot read the scheduling of this thread", e))?;
        let param = libc::sched_param { sched_priority: priority };
        crate::sys::set_scheduler(libc::SCHED_FIFO, &param).map_err(|e| {
            with(
                "the system does not allow real-time scheduling (allow it with `ulimit -r 90` \
                 or give the program CAP_SYS_NICE)",
                e,
            )
        })?;
        Ok(Prioritized { priority, previous_policy, previous, _here: Here::default() })
    }

    /// The priority it runs with.
    #[must_use]
    pub fn priority(&self) -> i32 {
        self.priority
    }
}

impl Drop for Prioritized {
    fn drop(&mut self) {
        // Failures cannot be reported from here, and leave the thread with more priority
        // than it had, never with less safety.
        let _ = crate::sys::set_scheduler(self.previous_policy, &self.previous);
    }
}

/// The calling thread tied to one processor; it goes back to the processors it had when
/// this is dropped. What [`RealTime::enter`] does with a processor, on its own: no real time
/// is needed to keep a thread on one processor. It never leaves its thread (D-168).
///
/// ```compile_fail
/// let pinned = crom_shm::rt::Pinned::enter(0).unwrap();
/// std::thread::spawn(move || drop(pinned));
/// ```
#[derive(Debug)]
pub struct Pinned {
    cpu: usize,
    before: libc::cpu_set_t,
    _here: Here,
}

impl Pinned {
    /// Ties the calling thread to processor `cpu`. On failure the thread is as it was.
    pub fn enter(cpu: usize) -> io::Result<Self> {
        // What makes no sense is refused before the system is asked anything.
        if cpu >= libc::CPU_SETSIZE as usize {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("there is no processor {cpu}")));
        }
        let before = crate::sys::affinity().map_err(|e| with("cannot read the processors of this thread", e))?;
        crate::sys::set_affinity(&crate::sys::cpu_set(&[cpu]))
            .map_err(|e| with(&format!("cannot tie this thread to processor {cpu}"), e))?;
        Ok(Pinned { cpu, before, _here: Here::default() })
    }

    /// The processor it is tied to.
    #[must_use]
    pub fn cpu(&self) -> usize {
        self.cpu
    }
}

impl Drop for Pinned {
    fn drop(&mut self) {
        let _ = crate::sys::set_affinity(&self.before);
    }
}

// The processors the process may run on, as it started: what ordinary() gives back.
static PROCESS_AFFINITY: std::sync::OnceLock<libc::cpu_set_t> = std::sync::OnceLock::new();

/// Remembers the processors the process was given (systemd's CPUAffinity=, taskset): those of
/// its main thread, which CROM pins only while it runs a cycle itself (use case 18), after
/// every component was made. The first component calls it; later calls change nothing.
pub fn remember_process_affinity() {
    let main = libc::pid_t::try_from(crate::proc::own_pid()).unwrap_or(0);
    if let Ok(set) = crate::sys::affinity_of(main) {
        let _ = PROCESS_AFFINITY.set(set);
    }
}

/// Puts the calling thread under ordinary scheduling, on every processor it is allowed:
/// for a thread of CROM's own, which must not keep the real time or the processor of the
/// thread that made it. Ordinary scheduling is left as it is (nice, batch, idle).
pub fn ordinary() -> io::Result<()> {
    // The processors the process was given (systemd's CPUAffinity=, taskset), not all of them.
    let given = match PROCESS_AFFINITY.get() {
        Some(set) => *set,
        None => crate::sys::cpu_set(&(0..libc::CPU_SETSIZE as usize).collect::<Vec<_>>()),
    };
    crate::sys::set_affinity(&given).map_err(|e| with("cannot free this thread", e))?;
    let (policy, _) = crate::sys::scheduler().map_err(|e| with("cannot read the scheduling of this thread", e))?;
    if policy == libc::SCHED_FIFO || policy == libc::SCHED_RR {
        let param = libc::sched_param { sched_priority: 0 };
        crate::sys::set_scheduler(libc::SCHED_OTHER, &param)
            .map_err(|e| with("cannot leave real-time scheduling", e))?;
    }
    Ok(())
}

/// The monotonic clock (`CLOCK_MONOTONIC`, the one of [`std::time::Instant`] on Linux), as
/// the time since it started.
#[must_use]
pub fn monotonic_now() -> std::time::Duration {
    crate::sys::monotonic()
}

/// The processor time the calling thread used: what it ran, not what passed while others ran.
/// A system call (`CLOCK_THREAD_CPUTIME_ID` is not in the vDSO): not for real-time steps.
#[must_use]
pub fn thread_cpu_now() -> std::time::Duration {
    crate::sys::thread_cpu()
}

/// The scheduler's figures of the thread that opened it (`/proc/thread-self/schedstat`):
/// read without allocating, one system call (D-184). For what a late real-time cycle says.
#[derive(Debug)]
pub struct ThreadSched(std::fs::File);

impl ThreadSched {
    /// Opens the figures of the calling thread; `None` where `/proc` cannot say them.
    #[must_use]
    pub fn open() -> Option<Self> {
        std::fs::File::open("/proc/thread-self/schedstat").ok().map(ThreadSched)
    }

    /// Time it ran and time it waited, runnable, for a processor, in nanoseconds.
    #[must_use]
    pub fn read(&self) -> Option<(u64, u64)> {
        use std::os::unix::fs::FileExt;
        let mut buf = [0u8; 96];
        let n = self.0.read_at(&mut buf, 0).ok()?;
        parse_schedstat(buf.get(..n)?)
    }
}

// The first two numbers of a schedstat line: run and wait, in nanoseconds.
fn parse_schedstat(text: &[u8]) -> Option<(u64, u64)> {
    let mut numbers = text.split(|b| b.is_ascii_whitespace()).filter(|w| !w.is_empty()).map(|w| {
        w.iter()
            .try_fold(0u64, |n, d| d.is_ascii_digit().then(|| n.saturating_mul(10).saturating_add(u64::from(d - b'0'))))
    });
    Some((numbers.next()??, numbers.next()??))
}

/// Sleeps until `deadline` of [`monotonic_now`], an absolute time: a thread preempted
/// between working out its next wake-up and sleeping does not wake later for it (D-46). It
/// may return early (a signal): the caller looks at the time again.
pub fn sleep_until(deadline: std::time::Duration) {
    crate::sys::sleep_until_monotonic(deadline);
}

/// How much of its stack a thread touches on entering real time ([`prefault_stack`]).
pub const PREFAULT_STACK: usize = 256 * 1024;

/// Touches [`PREFAULT_STACK`] bytes of the stack of the calling thread, one write per page,
/// so that a step that uses that much never page-faults on its stack (D-46: with the memory
/// locked, a page is kept once it is there; it is not there until it is touched). What
/// [`RealTime::enter`] does; for a thread that locks memory by other means.
#[inline(never)]
pub fn prefault_stack() {
    let mut stack = [0u8; PREFAULT_STACK];
    for page in stack.iter_mut().step_by(4096) {
        *page = 1;
    }
    // Not optimized away: the writes are what this is for.
    std::hint::black_box(&mut stack);
}

fn with(what: &str, e: io::Error) -> io::Error {
    io::Error::new(e.kind(), format!("{what}: {e}"))
}

// Locks the memory of the process, once: MCL_FUTURE keeps what is mapped later locked too.
// Locking again would walk all of it (milliseconds per gigabyte), holding the mappings of the
// process while its other real-time threads already run: their first cycles came late.
// A child made by fork is not locked: the process that locked is remembered.
fn lock_memory_once() -> io::Result<()> {
    static LOCKED_BY: std::sync::Mutex<u32> = std::sync::Mutex::new(0);
    let mut locked_by = LOCKED_BY.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let me = std::process::id();
    if *locked_by != me {
        crate::sys::lock_all_memory()?;
        *locked_by = me;
    }
    Ok(())
}

impl RealTime {
    /// Puts the calling thread under fixed-priority real-time scheduling (`SCHED_FIFO`)
    /// with `priority` (1 to [`MAX_PRIORITY`]), keeps the memory of the process in RAM,
    /// and, with `cpu`, ties the thread to that processor.
    ///
    /// Nothing is left half done: on failure the thread is as it was. The memory of
    /// the process stays locked afterwards; that is not undone.
    pub fn enter(priority: i32, cpu: Option<usize>) -> io::Result<Self> {
        if !(1..=MAX_PRIORITY).contains(&priority) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("priority {priority} is not 1 to 90")));
        }
        // What makes no sense is refused before the system is asked anything.
        if let Some(cpu) = cpu.filter(|cpu| *cpu >= libc::CPU_SETSIZE as usize) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("there is no processor {cpu}")));
        }
        // With a limit on locked memory, locking "everything from now on" makes some later
        // allocation or mapping fail, far from here. Refused now instead.
        let limit = crate::sys::memlock_limit().map_err(|e| with("cannot read the limit of locked memory", e))?;
        if limit != libc::RLIM_INFINITY && crate::sys::euid() != 0 {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                format!(
                    "real time needs the memory of the process kept in RAM, and that is limited to {limit} bytes \
                     (allow it with `ulimit -l unlimited`)"
                ),
            ));
        }
        // Memory first: a page fault inside a real-time step is a missed deadline.
        lock_memory_once().map_err(|e| with("cannot keep the memory of the process in RAM (see `ulimit -l`)", e))?;
        // And the stack the steps will use, touched now, so that its pages are there (D-46).
        prefault_stack();
        // Undone on failure below, when it drops.
        let pinned = cpu.map(Pinned::enter).transpose()?;
        let scheduled = Prioritized::enter(priority)?;
        Ok(RealTime { scheduled, pinned })
    }

    /// The priority it runs with.
    #[must_use]
    pub fn priority(&self) -> i32 {
        self.scheduled.priority()
    }

    /// The processor it is tied to, if any.
    #[must_use]
    pub fn cpu(&self) -> Option<usize> {
        self.pinned.as_ref().map(Pinned::cpu)
    }
}

thread_local! {
    // The guards a thread keeps for whoever took them there (see `Kept`), by number.
    static KEPT: std::cell::RefCell<Vec<(u64, Box<dyn std::any::Any>)>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// A real-time guard ([`RealTime`] or [`Pinned`]) kept by the thread that took it, for an
/// owner that may move between threads before it takes it and after (a cycle). Dropped on
/// that thread, it gives the guard back there; dropped on another, the guard stays with its
/// thread and goes when that thread ends: a guard never gives back a thread it was not
/// taken on (D-168).
#[derive(Debug)]
pub struct Kept {
    number: u64,
    thread: std::thread::ThreadId,
    priority: Option<i32>,
    cpu: Option<usize>,
}

impl Kept {
    /// Keeps `rt` on this thread.
    #[must_use]
    pub fn realtime(rt: RealTime) -> Kept {
        let (priority, cpu) = (Some(rt.priority()), rt.cpu());
        Kept::keep(Box::new(rt), priority, cpu)
    }

    /// Keeps `pinned` on this thread.
    #[must_use]
    pub fn pinned(pinned: Pinned) -> Kept {
        let cpu = Some(pinned.cpu());
        Kept::keep(Box::new(pinned), None, cpu)
    }

    fn keep(guard: Box<dyn std::any::Any>, priority: Option<i32>, cpu: Option<usize>) -> Kept {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        let number = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        KEPT.with(|kept| kept.borrow_mut().push((number, guard)));
        Kept { number, thread: std::thread::current().id(), priority, cpu }
    }

    /// The real-time priority it holds, if it is real time.
    #[must_use]
    pub fn priority(&self) -> Option<i32> {
        self.priority
    }

    /// The processor it ties its thread to, if any.
    #[must_use]
    pub fn cpu(&self) -> Option<usize> {
        self.cpu
    }

    /// Whether the calling thread is the one it was taken on.
    #[must_use]
    pub fn here(&self) -> bool {
        std::thread::current().id() == self.thread
    }
}

impl Drop for Kept {
    fn drop(&mut self) {
        if !self.here() {
            return;
        }
        // Taken out before it drops: its drop never runs with the list borrowed.
        let guard = KEPT.try_with(|kept| {
            let mut kept = kept.borrow_mut();
            kept.iter().position(|(n, _)| *n == self.number).map(|at| kept.remove(at))
        });
        drop(guard);
    }
}

/// The real-time priority of the calling thread; `None` under ordinary scheduling.
#[must_use]
pub fn current_priority() -> Option<i32> {
    let (policy, param) = crate::sys::scheduler().ok()?;
    (policy == libc::SCHED_FIFO || policy == libc::SCHED_RR).then_some(param.sched_priority)
}

/// The processor the calling thread is running on right now.
#[must_use]
pub fn current_cpu() -> Option<usize> {
    crate::sys::current_cpu()
}

pub use crate::watch::{marked as marked_now, note as note_allocation, watched as allocations_watched, Watching};

#[cfg(test)]
mod sched_tests {
    use super::{parse_schedstat, ThreadSched};

    // The two figures of a schedstat line, and nothing made up from what is not one.
    #[test]
    fn the_figures_of_a_thread_are_read_and_what_is_not_one_is_not() {
        assert_eq!(parse_schedstat(b"123 456 7\n"), Some((123, 456)));
        assert_eq!(parse_schedstat(b"  9   10 "), Some((9, 10)));
        for wrong in [&b""[..], b"12", b"12 x4 5", b"-1 2 3"] {
            assert_eq!(parse_schedstat(wrong), None, "{:?}", String::from_utf8_lossy(wrong));
        }
        // This thread's, where /proc says them: what it ran grows as it runs.
        if let Some(sched) = ThreadSched::open() {
            let (ran, _) = sched.read().unwrap();
            let start = std::time::Instant::now();
            while start.elapsed() < std::time::Duration::from_millis(5) {
                std::hint::spin_loop();
            }
            assert!(sched.read().unwrap().0 > ran);
        }
    }
}
