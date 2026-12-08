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
/// this is dropped (in the same thread).
#[derive(Debug)]
pub struct RealTime {
    priority: i32,
    previous_policy: libc::c_int,
    previous: libc::sched_param,
    affinity: Option<libc::cpu_set_t>,
}

fn last_error(what: &str) -> io::Error {
    let e = io::Error::last_os_error();
    io::Error::new(e.kind(), format!("{what}: {e}"))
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
        if cpu.is_some_and(|cpu| cpu >= libc::CPU_SETSIZE as usize) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "there is no such processor"));
        }
        // SAFETY: plain system calls on the calling thread, with valid pointers to
        // fully initialized structures that live for the call.
        unsafe {
            let previous_policy = libc::sched_getscheduler(0);
            if previous_policy < 0 {
                return Err(last_error("cannot read the scheduling of this thread"));
            }
            let mut previous: libc::sched_param = std::mem::zeroed();
            if libc::sched_getparam(0, &mut previous) != 0 {
                return Err(last_error("cannot read the scheduling of this thread"));
            }
            // With a limit on locked memory, locking "everything from now on" makes some
            // later allocation or mapping fail, far from here. Refused now instead.
            let mut limit: libc::rlimit = std::mem::zeroed();
            if libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut limit) != 0 {
                return Err(last_error("cannot read the limit of locked memory"));
            }
            if limit.rlim_cur != libc::RLIM_INFINITY && libc::geteuid() != 0 {
                return Err(io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    format!(
                        "real time needs the memory of the process kept in RAM, and that is limited to {} bytes \
                         (allow it with `ulimit -l unlimited`)",
                        limit.rlim_cur
                    ),
                ));
            }
            // Memory first: a page fault inside a real-time step is a missed deadline.
            if libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) != 0 {
                return Err(last_error("cannot keep the memory of the process in RAM (see `ulimit -l`)"));
            }
            let mut affinity = None;
            if let Some(cpu) = cpu {
                let mut before: libc::cpu_set_t = std::mem::zeroed();
                if libc::sched_getaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &mut before) != 0 {
                    return Err(last_error("cannot read the processors of this thread"));
                }
                let mut wanted: libc::cpu_set_t = std::mem::zeroed();
                libc::CPU_SET(cpu, &mut wanted);
                if libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &wanted) != 0 {
                    return Err(last_error(&format!("cannot tie this thread to processor {cpu}")));
                }
                affinity = Some(before);
            }
            let mut param: libc::sched_param = std::mem::zeroed();
            param.sched_priority = priority;
            if libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) != 0 {
                let error = last_error(
                    "the system does not allow real-time scheduling (allow it with `ulimit -r 90` \
                     or give the program CAP_SYS_NICE)",
                );
                if let Some(before) = affinity {
                    libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &before);
                }
                return Err(error);
            }
            Ok(RealTime { priority, previous_policy, previous, affinity })
        }
    }

    /// The priority it runs with.
    #[must_use]
    pub fn priority(&self) -> i32 {
        self.priority
    }
}

impl Drop for RealTime {
    fn drop(&mut self) {
        // SAFETY: as in `enter`; failures cannot be reported from here and leave the
        // thread with more priority than it had, never with less safety.
        unsafe {
            libc::sched_setscheduler(0, self.previous_policy, &self.previous);
            if let Some(before) = self.affinity {
                libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &before);
            }
        }
    }
}

/// The real-time priority of the calling thread; `None` under ordinary scheduling.
#[must_use]
pub fn current_priority() -> Option<i32> {
    // SAFETY: plain system calls on the calling thread with a valid pointer.
    unsafe {
        let policy = libc::sched_getscheduler(0);
        if policy != libc::SCHED_FIFO && policy != libc::SCHED_RR {
            return None;
        }
        let mut param: libc::sched_param = std::mem::zeroed();
        (libc::sched_getparam(0, &mut param) == 0).then_some(param.sched_priority)
    }
}

/// The processor the calling thread is running on right now.
#[must_use]
pub fn current_cpu() -> Option<usize> {
    // SAFETY: a system call without arguments.
    usize::try_from(unsafe { libc::sched_getcpu() }).ok()
}
