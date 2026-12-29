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

//! Every call to the system that crom-shm makes, except mapping memory (`map.rs`), as safe
//! functions (D-89). Each takes references and plain values, never raw pointers, checks
//! what it can, and gives a `Result`; its one `unsafe` line says why it holds. The rest of
//! crom-shm calls the system only through here.

use std::fs::File;
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::sync::atomic::AtomicU32;
use std::time::Duration;

fn os_result(rc: libc::c_long) -> io::Result<libc::c_long> {
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(rc)
    }
}

fn zero(rc: libc::c_int) -> io::Result<()> {
    if rc == 0 {
        Ok(())
    } else {
        Err(io::Error::last_os_error())
    }
}

fn timespec(d: Duration) -> libc::timespec {
    libc::timespec {
        tv_sec: libc::time_t::try_from(d.as_secs()).unwrap_or(libc::time_t::MAX),
        tv_nsec: libc::c_long::from(d.subsec_nanos() as i32),
    }
}

// ---- Time ----

/// Sleeps until `deadline` of the monotonic clock: an absolute time (`clock_nanosleep` with
/// `TIMER_ABSTIME`), so that being preempted between working out the deadline and sleeping
/// adds nothing to the wake-up (D-46). A signal may wake it early: the caller looks again.
pub(crate) fn sleep_until_monotonic(deadline: Duration) {
    let ts = timespec(deadline);
    // SAFETY: `ts` is a valid absolute time read by the kernel; with TIMER_ABSTIME no
    // remaining time is written back, so the null pointer is what the call takes.
    let _ = unsafe { libc::clock_nanosleep(libc::CLOCK_MONOTONIC, libc::TIMER_ABSTIME, &ts, std::ptr::null_mut()) };
}

/// The monotonic clock (`CLOCK_MONOTONIC`).
pub(crate) fn monotonic() -> Duration {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: `ts` is a valid place for the answer; CLOCK_MONOTONIC always exists.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    Duration::new(u64::try_from(ts.tv_sec).unwrap_or(0), u32::try_from(ts.tv_nsec).unwrap_or(0))
}

/// The processor time the calling thread used (`CLOCK_THREAD_CPUTIME_ID`): a system call, not
/// in the vDSO, so never on the way of a real-time step.
pub(crate) fn thread_cpu() -> Duration {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: `ts` is a valid place for the answer; the clock of the calling thread always exists.
    unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut ts) };
    Duration::new(u64::try_from(ts.tv_sec).unwrap_or(0), u32::try_from(ts.tv_nsec).unwrap_or(0))
}

/// Whether the system clock is kept in step by NTP or the like; `None` where that cannot
/// be asked.
pub(crate) fn clock_synced() -> Option<bool> {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        // A timex of zeroes asks nothing to be changed: the call only reads.
        let mut t = libc::timex { modes: 0, ..zeroed_timex() };
        // SAFETY: `t` is a valid timex for the call, which only fills it.
        let state = unsafe { libc::adjtimex(&mut t) };
        if state < 0 {
            return None;
        }
        Some(state != libc::TIME_ERROR && t.status & libc::STA_UNSYNC == 0)
    }
    #[cfg(not(all(target_os = "linux", target_env = "gnu")))]
    {
        None
    }
}

#[cfg(all(target_os = "linux", target_env = "gnu"))]
fn zeroed_timex() -> libc::timex {
    // SAFETY: timex is plain integers (and padding): all zeroes is a valid value.
    unsafe { std::mem::zeroed() }
}

// ---- Futexes ----

/// Sleeps while `word` holds `expected`, at most `timeout`. The answer of the system as it
/// is: the caller says what each error means.
pub(crate) fn futex_wait(word: &AtomicU32, expected: u32, timeout: Duration) -> io::Result<()> {
    let ts = timespec(timeout);
    // SAFETY: `word` is a valid, aligned 32-bit word for the whole call (a reference), and
    // `ts` a valid relative timeout; FUTEX_WAIT only reads both.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            libc::FUTEX_WAIT,
            expected,
            &ts as *const libc::timespec,
            std::ptr::null::<u32>(),
            0u32,
        )
    };
    os_result(rc).map(|_| ())
}

/// Wakes at most `count` sleepers of any process on `word`. Returns how many woke.
pub(crate) fn futex_wake(word: &AtomicU32, count: i32) -> io::Result<usize> {
    // SAFETY: `word` is a valid, aligned 32-bit word; FUTEX_WAKE does not touch it.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            libc::FUTEX_WAKE,
            count,
            std::ptr::null::<libc::timespec>(),
            std::ptr::null::<u32>(),
            0u32,
        )
    };
    os_result(rc).map(|n| usize::try_from(n).unwrap_or(0))
}

// Futexes with priority inheritance (D-98), private to the process: the word holds the
// thread id of its holder; the kernel raises the holder to the priority of whoever waits.
const FUTEX_LOCK_PI_PRIVATE: libc::c_int = 6 | 128;
const FUTEX_UNLOCK_PI_PRIVATE: libc::c_int = 7 | 128;

/// Takes the lock of `word` (holding a thread id, 0 when free) in the kernel, waiting as long
/// as it takes; the holder runs at the priority of the highest waiter meanwhile.
pub(crate) fn futex_lock_pi(word: &AtomicU32) -> io::Result<()> {
    // SAFETY: `word` is a valid, aligned 32-bit word of this process for the whole call (a
    // reference); with no timeout FUTEX_LOCK_PI only reads and writes that word.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            FUTEX_LOCK_PI_PRIVATE,
            0u32,
            std::ptr::null::<libc::timespec>(),
            std::ptr::null::<u32>(),
            0u32,
        )
    };
    os_result(rc).map(|_| ())
}

/// Gives back the lock of `word`, held by this thread, to the waiter the kernel chooses.
pub(crate) fn futex_unlock_pi(word: &AtomicU32) -> io::Result<()> {
    // SAFETY: as in futex_lock_pi; FUTEX_UNLOCK_PI only reads and writes `word`.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex,
            word.as_ptr(),
            FUTEX_UNLOCK_PI_PRIVATE,
            0u32,
            std::ptr::null::<libc::timespec>(),
            std::ptr::null::<u32>(),
            0u32,
        )
    };
    os_result(rc).map(|_| ())
}

/// The thread id of the calling thread (what a lock with priority inheritance holds).
pub(crate) fn gettid() -> u32 {
    // SAFETY: gettid takes no argument and cannot fail.
    let tid = unsafe { libc::syscall(libc::SYS_gettid) };
    u32::try_from(tid).unwrap_or(0)
}

// One entry of futex_waitv(2).
#[repr(C)]
#[derive(Clone, Copy)]
struct WaitV {
    val: u64,
    uaddr: u64,
    flags: u32,
    reserved: u32,
}

// FUTEX_32: the word is 32 bits wide (and shared between processes: no private flag).
const WAITV_U32: u32 = 2;

/// Sleeps while every word holds its expected value, until `deadline` on the monotonic
/// clock. The answer of the system as it is.
pub(crate) fn futex_waitv(words: &[(&AtomicU32, u32)], deadline: Duration) -> io::Result<()> {
    // On the stack: nothing reserved on a wait (the data path, D-131).
    let mut waiters = [WaitV { val: 0, uaddr: 0, flags: 0, reserved: 0 }; crate::futex::WAIT_MANY_MAX];
    let Some(waiters) = waiters.get_mut(..words.len()) else {
        return Err(io::Error::from(io::ErrorKind::InvalidInput));
    };
    for (waiter, (word, expected)) in waiters.iter_mut().zip(words) {
        *waiter =
            WaitV { val: u64::from(*expected), uaddr: word.as_ptr() as usize as u64, flags: WAITV_U32, reserved: 0 };
    }
    let count = libc::c_uint::try_from(waiters.len()).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    let ts = timespec(deadline);
    // SAFETY: `waiters` describes valid, aligned 32-bit words borrowed for the call (`words`
    // outlives it), and `ts` is a valid deadline; the kernel only reads them.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_futex_waitv,
            waiters.as_ptr(),
            count,
            0 as libc::c_uint,
            &ts as *const libc::timespec,
            libc::CLOCK_MONOTONIC,
        )
    };
    os_result(rc).map(|_| ())
}

// ---- Processes and signals ----

/// A descriptor that becomes readable when process `pid` ends; `None` if it cannot be made.
pub(crate) fn pidfd_open(pid: u32) -> Option<OwnedFd> {
    let pid = libc::pid_t::try_from(pid).ok()?;
    // SAFETY: a system call on plain integers.
    let fd = unsafe { libc::syscall(libc::SYS_pidfd_open, pid, 0) };
    let fd = libc::c_int::try_from(fd).ok().filter(|fd| *fd >= 0)?;
    // SAFETY: a descriptor just made by the system and owned by nobody else.
    Some(unsafe { OwnedFd::from_raw_fd(fd) })
}

/// Sends `signal` to `pid` (a negative one names a process group).
pub(crate) fn kill(pid: libc::pid_t, signal: libc::c_int) -> io::Result<()> {
    // SAFETY: a system call on plain integers.
    zero(unsafe { libc::kill(pid, signal) })
}

/// Makes `handler` run on `signal`, once: the next one does what it always did. The
/// handler must only do what is safe in a signal handler (store to an atomic).
pub(crate) fn on_signal_once(signal: libc::c_int, handler: extern "C" fn(libc::c_int)) -> io::Result<()> {
    // SAFETY: sigaction is plain data: all zeroes is a valid value, filled in below.
    let mut action: libc::sigaction = unsafe { std::mem::zeroed() };
    action.sa_sigaction = handler as usize;
    action.sa_flags = libc::SA_RESETHAND;
    // SAFETY: `action.sa_mask` is a valid signal set to empty.
    zero(unsafe { libc::sigemptyset(&mut action.sa_mask) })?;
    // SAFETY: `action` is fully made, and the old action is not asked for.
    zero(unsafe { libc::sigaction(signal, &action, std::ptr::null_mut()) })
}

/// Ends the process at once, without running its exit code.
pub(crate) fn exit_now(code: i32) -> ! {
    // SAFETY: a system call on a plain integer that does not return.
    unsafe { libc::_exit(code) }
}

/// Waits until one of `fds` is ready, at most `timeout_ms` (negative: no limit). Returns
/// how many are; each says which in its `revents`.
pub(crate) fn poll(fds: &mut [libc::pollfd], timeout_ms: i32) -> io::Result<usize> {
    let count = libc::nfds_t::try_from(fds.len()).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    // SAFETY: `fds` is a valid array of `count` pollfds for the call.
    let rc = unsafe { libc::poll(fds.as_mut_ptr(), count, timeout_ms) };
    os_result(libc::c_long::from(rc)).map(|n| usize::try_from(n).unwrap_or(0))
}

// ---- Locks on files ----

fn whole_file(kind: libc::c_short) -> libc::flock {
    libc::flock { l_type: kind, l_whence: libc::SEEK_SET as libc::c_short, l_start: 0, l_len: 0, l_pid: 0 }
}

/// Takes a write lock on the whole of `file` that belongs to this open file (OFD): `false`
/// if somebody else holds one, or a signal came.
pub(crate) fn try_lock(file: &File) -> io::Result<bool> {
    set_lock(file, libc::F_OFD_SETLK)
}

/// Takes that lock, waiting in the kernel while somebody else holds it (D-188).
pub(crate) fn lock(file: &File) -> io::Result<()> {
    while !set_lock(file, libc::F_OFD_SETLKW)? {}
    Ok(())
}

// The write lock on the whole of `file` with `cmd` (F_OFD_SETLK or F_OFD_SETLKW): `false` if
// held by somebody else (the first) or a signal came (either).
fn set_lock(file: &File, cmd: libc::c_int) -> io::Result<bool> {
    let lock = whole_file(libc::F_WRLCK as libc::c_short);
    // SAFETY: a descriptor this process owns, and a valid lock for the call.
    if unsafe { libc::fcntl(file.as_raw_fd(), cmd, &lock) } == 0 {
        return Ok(true);
    }
    let err = io::Error::last_os_error();
    match err.raw_os_error() {
        Some(libc::EAGAIN | libc::EACCES | libc::EINTR) => Ok(false),
        _ => Err(err),
    }
}

/// Whether somebody holds a lock on `file` that [`try_lock`] would not get.
pub(crate) fn is_locked(file: &File) -> io::Result<bool> {
    let mut lock = whole_file(libc::F_WRLCK as libc::c_short);
    // SAFETY: as in `try_lock`; the system writes the answer into `lock`.
    zero(unsafe { libc::fcntl(file.as_raw_fd(), libc::F_OFD_GETLK, &mut lock) })?;
    Ok(i32::from(lock.l_type) != libc::F_UNLCK)
}

// ---- Sealed memory (D-113) ----

/// Anonymous memory that may be sealed, closed on exec; `name` is only what `/proc` shows.
pub(crate) fn memfd(name: &str) -> io::Result<File> {
    let name = std::ffi::CString::new(name).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    // SAFETY: a valid C string for the call, and plain flags.
    let fd = unsafe { libc::memfd_create(name.as_ptr(), libc::MFD_CLOEXEC | libc::MFD_ALLOW_SEALING) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: a descriptor just made by the system and owned by nobody else.
    Ok(File::from(unsafe { OwnedFd::from_raw_fd(fd) }))
}

/// `F_ADD_SEALS` (with the seals to add) or `F_GET_SEALS` (with 0) on `file`: what the
/// system answers (for `F_GET_SEALS`, the seals it has).
pub(crate) fn seals(file: &File, command: libc::c_int, seals: libc::c_int) -> io::Result<libc::c_int> {
    if command != libc::F_ADD_SEALS && command != libc::F_GET_SEALS {
        return Err(io::Error::from(io::ErrorKind::InvalidInput));
    }
    // SAFETY: a descriptor this process owns, one of the two commands, and a plain integer.
    let rc = unsafe { libc::fcntl(file.as_raw_fd(), command, seals) };
    if rc < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(rc)
}

// ---- Files ----

/// Reserves the first `len` bytes of `file` on its file system. The error number as the
/// system gives it, 0 when done.
pub(crate) fn fallocate(file: &File, len: libc::off_t) -> libc::c_int {
    // SAFETY: a descriptor this process owns, and plain integers.
    unsafe { libc::posix_fallocate(file.as_raw_fd(), 0, len) }
}

/// Bytes left for anybody on the file system of `file`.
pub(crate) fn free_bytes(file: &File) -> Option<u64> {
    // SAFETY: statvfs is plain integers: all zeroes is a valid value, filled below.
    let mut s: libc::statvfs = unsafe { std::mem::zeroed() };
    // SAFETY: a descriptor this process owns, and a valid place for the answer.
    zero(unsafe { libc::fstatvfs(file.as_raw_fd(), &mut s) }).ok()?;
    // Their widths depend on the target (32 bits on armv7): widened on every one.
    #[allow(clippy::useless_conversion)]
    let (blocks, size) = (u64::from(s.f_bavail), u64::from(s.f_frsize));
    blocks.checked_mul(size)
}

// ---- The terminal ----

/// The settings of the terminal on `fd`.
pub(crate) fn tcgetattr(fd: libc::c_int) -> io::Result<libc::termios> {
    // SAFETY: termios is plain data: all zeroes is a valid value, filled below.
    let mut settings: libc::termios = unsafe { std::mem::zeroed() };
    // SAFETY: a valid place for the answer; a bad descriptor is an error, not a fault.
    zero(unsafe { libc::tcgetattr(fd, &mut settings) })?;
    Ok(settings)
}

/// Sets the terminal on `fd` to `settings`, now.
pub(crate) fn tcsetattr(fd: libc::c_int, settings: &libc::termios) -> io::Result<()> {
    // SAFETY: valid settings for the call; a bad descriptor is an error, not a fault.
    zero(unsafe { libc::tcsetattr(fd, libc::TCSANOW, settings) })
}

/// Columns and rows of the terminal on `fd`.
pub(crate) fn window_size(fd: libc::c_int) -> Option<(u16, u16)> {
    let mut ws = libc::winsize { ws_row: 0, ws_col: 0, ws_xpixel: 0, ws_ypixel: 0 };
    // SAFETY: a valid winsize for the call; a bad descriptor is an error, not a fault.
    zero(unsafe { libc::ioctl(fd, libc::TIOCGWINSZ, &mut ws) }).ok()?;
    Some((ws.ws_col, ws.ws_row))
}

// ---- Scheduling of the calling thread ----

/// The policy and the parameters of the calling thread.
pub(crate) fn scheduler() -> io::Result<(libc::c_int, libc::sched_param)> {
    // SAFETY: a system call on the calling thread.
    let policy = unsafe { libc::sched_getscheduler(0) };
    if policy < 0 {
        return Err(io::Error::last_os_error());
    }
    let mut param = libc::sched_param { sched_priority: 0 };
    // SAFETY: a valid place for the answer.
    zero(unsafe { libc::sched_getparam(0, &mut param) })?;
    Ok((policy, param))
}

/// Puts the calling thread under `policy` with `param`.
pub(crate) fn set_scheduler(policy: libc::c_int, param: &libc::sched_param) -> io::Result<()> {
    // SAFETY: valid parameters for the call, on the calling thread.
    zero(unsafe { libc::sched_setscheduler(0, policy, param) })
}

/// How much memory the process may keep locked in RAM (its soft limit).
pub(crate) fn memlock_limit() -> io::Result<libc::rlim_t> {
    let mut limit = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
    // SAFETY: a valid place for the answer.
    zero(unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut limit) })?;
    Ok(limit.rlim_cur)
}

/// The effective user of the process.
pub(crate) fn euid() -> libc::uid_t {
    // SAFETY: a system call without arguments that cannot fail.
    unsafe { libc::geteuid() }
}

/// Keeps all the memory of the process in RAM, now and from now on.
pub(crate) fn lock_all_memory() -> io::Result<()> {
    // SAFETY: a system call on plain flags.
    zero(unsafe { libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) })
}

/// A set of processors.
pub(crate) fn cpu_set(cpus: &[usize]) -> libc::cpu_set_t {
    // SAFETY: cpu_set_t is a plain bit mask: all zeroes is the empty set.
    let mut set: libc::cpu_set_t = unsafe { std::mem::zeroed() };
    for &cpu in cpus.iter().filter(|cpu| **cpu < libc::CPU_SETSIZE as usize) {
        // SAFETY: `cpu` is inside the set (checked above), which is a valid one.
        unsafe { libc::CPU_SET(cpu, &mut set) };
    }
    set
}

/// The processors thread `tid` may run on (0: the calling thread).
pub(crate) fn affinity_of(tid: libc::pid_t) -> io::Result<libc::cpu_set_t> {
    let mut set = cpu_set(&[]);
    // SAFETY: a valid set of the size given; the kernel checks the thread id.
    zero(unsafe { libc::sched_getaffinity(tid, std::mem::size_of::<libc::cpu_set_t>(), &mut set) })?;
    Ok(set)
}

/// The processors the calling thread may run on.
pub(crate) fn affinity() -> io::Result<libc::cpu_set_t> {
    affinity_of(0)
}

/// Ties the calling thread to the processors of `set`.
pub(crate) fn set_affinity(set: &libc::cpu_set_t) -> io::Result<()> {
    // SAFETY: a valid set of the size given, for the calling thread.
    zero(unsafe { libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), set) })
}

/// The processor the calling thread runs on now.
pub(crate) fn current_cpu() -> Option<usize> {
    // SAFETY: a system call without arguments.
    usize::try_from(unsafe { libc::sched_getcpu() }).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::Ordering;

    #[test]
    #[cfg_attr(miri, ignore = "opens a pidfd, which Miri does not emulate")]
    fn the_calls_answer_as_the_system_does() {
        // The clock moves forward.
        let (a, b) = (monotonic(), monotonic());
        assert!(b >= a && a > Duration::ZERO);
        // A futex whose word differs does not sleep; nobody is woken where nobody sleeps.
        let word = AtomicU32::new(1);
        let err = futex_wait(&word, 2, Duration::from_secs(5)).unwrap_err();
        assert_eq!(err.raw_os_error(), Some(libc::EAGAIN));
        assert_eq!(futex_wake(&word, i32::MAX).unwrap(), 0);
        // A short sleep times out.
        let started = std::time::Instant::now();
        let err = futex_wait(&word, word.load(Ordering::SeqCst), Duration::from_millis(5)).unwrap_err();
        assert_eq!(err.raw_os_error(), Some(libc::ETIMEDOUT));
        assert!(started.elapsed() >= Duration::from_millis(4));
        // This process is alive, and has a pidfd; signal 0 only asks.
        assert!(pidfd_open(std::process::id()).is_some());
        assert!(kill(libc::pid_t::try_from(std::process::id()).unwrap(), 0).is_ok());
        assert!(pidfd_open(u32::MAX).is_none());
        // Polling nothing, with no time: nothing is ready.
        assert_eq!(poll(&mut [], 0).unwrap(), 0);
        // The scheduling of this thread can be read, and set back as it was.
        let (policy, param) = scheduler().unwrap();
        set_scheduler(policy, &param).unwrap();
        let mine = affinity().unwrap();
        set_affinity(&mine).unwrap();
        assert!(current_cpu().is_some());
        assert!(memlock_limit().is_ok());
        // A set of processors keeps only those that exist.
        let set = cpu_set(&[0, usize::MAX]);
        // SAFETY: processors 0 and 1 are inside a valid set.
        let (zero, one) = unsafe { (libc::CPU_ISSET(0, &set), libc::CPU_ISSET(1, &set)) };
        assert!(zero && !one);
        // Not a terminal: errors, never faults.
        assert!(tcgetattr(-1).is_err() && window_size(-1).is_none());
    }

    #[test]
    #[cfg_attr(miri, ignore = "calls fcntl in a way Miri does not emulate")]
    fn locks_on_files_belong_to_the_open_file() {
        let path = std::env::temp_dir().join(format!("crom-sys-lock-{}", std::process::id()));
        let open = || std::fs::OpenOptions::new().read(true).write(true).create(true).truncate(false).open(&path);
        let (first, second) = (open().unwrap(), open().unwrap());
        assert!(!is_locked(&second).unwrap());
        assert!(try_lock(&first).unwrap());
        // Another open file of the same process does not get it, and sees it held.
        assert!(!try_lock(&second).unwrap());
        assert!(is_locked(&second).unwrap());
        drop(first);
        // Free once nobody shares that open file any more: a child another test is starting
        // shares it between its fork and its exec (which closes it), for microseconds.
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while !try_lock(&second).unwrap() {
            assert!(std::time::Instant::now() < deadline, "the lock was never let go");
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(fallocate(&second, 4096), 0);
        assert!(free_bytes(&second).is_some_and(|free| free > 0));
        let _ = std::fs::remove_file(&path);
    }
}
