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

//! A container whose seccomp profile refuses futex_waitv (Docker's, EPERM): waiting still
//! works, by looking. Alone in its process: once refused, the process does not ask again.

#![cfg(target_os = "linux")]

use crom::testing::msg::StdString;
use crom::{Component, Domain};
use crom_idl::MemorySource;
use std::time::{Duration, Instant};

// Refuses futex_waitv to the calling thread (and the threads it starts) with EPERM, as the
// default profile of Docker does; everything else is allowed.
fn refuse_futex_waitv() {
    const SET_MODE_FILTER: libc::c_ulong = 1;
    const RET_ALLOW: u32 = 0x7fff_0000;
    const RET_ERRNO: u32 = 0x0005_0000;
    // The number of the call is the first word of `struct seccomp_data`.
    let filter = [
        libc::sock_filter { code: (libc::BPF_LD | libc::BPF_W | libc::BPF_ABS) as u16, jt: 0, jf: 0, k: 0 },
        libc::sock_filter {
            code: (libc::BPF_JMP | libc::BPF_JEQ | libc::BPF_K) as u16,
            jt: 0,
            jf: 1,
            k: libc::SYS_futex_waitv as u32,
        },
        libc::sock_filter {
            code: (libc::BPF_RET | libc::BPF_K) as u16,
            jt: 0,
            jf: 0,
            k: RET_ERRNO | libc::EPERM as u32,
        },
        libc::sock_filter { code: (libc::BPF_RET | libc::BPF_K) as u16, jt: 0, jf: 0, k: RET_ALLOW },
    ];
    let program = libc::sock_fprog { len: filter.len() as u16, filter: filter.as_ptr().cast_mut() };
    // SAFETY: plain system calls with valid arguments; the filter only covers this thread.
    unsafe {
        assert_eq!(libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), 0, "no_new_privs");
        let rc = libc::syscall(libc::SYS_seccomp, SET_MODE_FILTER, 0, std::ptr::addr_of!(program));
        assert_eq!(rc, 0, "seccomp: {}", std::io::Error::last_os_error());
    }
}

fn component(dir: &std::path::Path, name: &str) -> Component<MemorySource> {
    let mut source = MemorySource::new();
    source.insert("std_msgs/msg/String", "string data");
    Component::builder(name).domain(Domain::with_dir(7, dir).unwrap()).interfaces(source).build().unwrap()
}

#[test]
#[cfg_attr(miri, ignore = "installs a seccomp filter, which Miri does not emulate")]
fn a_listener_waits_where_futex_waitv_is_refused() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-refused-waitv-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::thread::scope(|threads| {
        threads
            .spawn(|| {
                refuse_futex_waitv();
                let mut listener = component(&dir, "listener");
                let mut talker = component(&dir, "talker");
                let mut chatter = listener.connect_in::<StdString>("/chatter").unwrap();
                let mut out = talker.connect_out::<StdString>("/chatter").unwrap();
                // Nothing yet: the wait ends with its time, not with an error.
                let started = Instant::now();
                assert!(!chatter.wait(Duration::from_millis(50)).unwrap());
                assert!(started.elapsed() >= Duration::from_millis(50));
                // A message from another thread ends it, without futex_waitv.
                let writer = std::thread::spawn(move || {
                    for n in 0..20 {
                        std::thread::sleep(Duration::from_millis(5));
                        out.set(&StdString::new(format!("hello {n}"))).unwrap();
                    }
                    out
                });
                let mut heard = 0;
                let until = Instant::now() + Duration::from_secs(10);
                while heard < 20 && Instant::now() < until {
                    if chatter.wait(Duration::from_secs(1)).unwrap() {
                        heard += chatter.drain(|_, _| {}).unwrap();
                    }
                }
                let _out = writer.join().unwrap();
                assert!(heard >= 1, "nothing heard");
            })
            .join()
            .unwrap();
    });
    let _ = std::fs::remove_dir_all(&dir);
}
