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

//! The modes of the system through the C interface (D-105, D-121), as foreign code uses them:
//! what the domain holds without a daemon, what a daemon that keeps them says (status,
//! history, requests and how they end), and every misuse that must be an error code.

use crom_c::*;
use std::ffi::{c_char, CStr, CString};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

const DOMAIN: u32 = 4;
// nominal needs /pilot, which never runs here; safe_stop needs nobody.
const TABLE: &str = "mode\tnominal\nactive\tnominal\t/pilot\nmode\tsafe_stop\n";

struct TestDir(PathBuf);

impl TestDir {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-modes-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        TestDir(dir)
    }

    fn component(&self, name: &str) -> *mut crom_component_t {
        let (name, dir) = (c(name), c(self.0.to_str().unwrap()));
        let mut component = null_mut();
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), DOMAIN, dir.as_ptr(), &mut component) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        component
    }

    fn modes(&self, component: *mut crom_component_t) -> *mut crom_modes_t {
        let mut modes = null_mut();
        assert_eq!(unsafe { crom_modes_create(component, null(), &mut modes) }, CROM_OK, "{}", last_error());
        assert!(!modes.is_null());
        modes
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn text(p: *const c_char) -> Option<String> {
    (!p.is_null()).then(|| unsafe { CStr::from_ptr(p) }.to_str().unwrap().to_string())
}

fn texts(p: *const *const c_char, n: usize) -> Vec<String> {
    (0..n).map(|i| text(unsafe { *p.add(i) }).unwrap()).collect()
}

// A text the library handed over, read and freed.
fn taken(p: *mut c_char) -> Option<String> {
    let said = text(p);
    unsafe { crom_string_free(p) };
    said
}

struct Status {
    number: u64,
    asked: String,
    reached: Option<String>,
    phase: i32,
    cause: String,
    missing: Vec<String>,
    names: Vec<String>,
}

fn status(modes: *mut crom_modes_t) -> Status {
    try_status(modes).unwrap_or_else(|| panic!("{}", last_error()))
}

// The status, or `None` if it cannot be asked now (a daemon that is starting).
fn try_status(modes: *mut crom_modes_t) -> Option<Status> {
    let (mut answer, mut s) = (null_mut(), null());
    if unsafe { crom_modes_status(modes, &mut answer, &mut s) } != CROM_OK {
        return None;
    }
    let s = unsafe { &*s };
    let got = Status {
        number: s.number,
        asked: text(s.asked).unwrap(),
        reached: text(s.reached),
        phase: s.phase,
        cause: text(s.cause).unwrap(),
        missing: texts(s.missing, s.missing_count),
        names: texts(s.names, s.name_count),
    };
    unsafe { crom_modes_answer_free(answer) };
    Some(got)
}

struct Event {
    from: Option<String>,
    to: String,
    phase: i32,
    detail: Vec<String>,
}

fn history(modes: *mut crom_modes_t, last: usize) -> Vec<Event> {
    let (mut answer, mut events, mut count) = (null_mut(), null(), 0usize);
    assert_eq!(unsafe { crom_modes_history(modes, last, &mut answer, &mut events, &mut count) }, CROM_OK);
    let got = (0..count)
        .map(|i| {
            let e = unsafe { &*events.add(i) };
            assert!(e.wall_ns > 0 && e.took_ns >= 0);
            Event {
                from: text(e.from),
                to: text(e.to).unwrap(),
                phase: e.phase,
                detail: texts(e.detail, e.detail_count),
            }
        })
        .collect();
    unsafe { crom_modes_answer_free(answer) };
    got
}

fn set(modes: *mut crom_modes_t, mode: &str, reason: Option<&str>) -> *mut crom_mode_request_t {
    let (mode, reason) = (c(mode), reason.map(c));
    let mut request = null_mut();
    let reason_ptr = reason.as_ref().map_or(null(), |r| r.as_ptr());
    assert_eq!(unsafe { crom_modes_set(modes, mode.as_ptr(), reason_ptr, &mut request) }, CROM_OK);
    request
}

// How a request ended, never waiting: (status, phase, now, why, how).
fn outcome(request: *mut crom_mode_request_t) -> (crom_status_t, i32, Option<String>, Option<String>, i32) {
    let (mut phase, mut now, mut why, mut how) = (-1, null_mut(), null_mut(), -1);
    let status = unsafe { crom_mode_request_outcome(request, &mut phase, &mut now, &mut why, &mut how) };
    (status, phase, taken(now), taken(why), how)
}

// Waits for it, as crom_mode_request_wait does: (status, phase, now, why, how, error).
fn wait(
    request: *mut crom_mode_request_t,
    timeout: Duration,
) -> (crom_status_t, i32, Option<String>, i32, Option<String>) {
    let (mut phase, mut now, mut why, mut how, mut error) = (-1, null_mut(), null_mut(), -1, null_mut());
    let ns = i64::try_from(timeout.as_nanos()).unwrap();
    let status = unsafe { crom_mode_request_wait(request, ns, &mut phase, &mut now, &mut why, &mut how, &mut error) };
    let _ = taken(why);
    (status, phase, taken(now), how, taken(error))
}

#[test]
fn without_a_daemon_what_the_domain_has_is_read_and_a_request_fails_at_once() {
    let t = TestDir::new();
    let component = t.component("manager");
    let modes = t.modes(component);
    // No table: said as an error, with why.
    let (mut answer, mut s) = (null_mut(), null());
    assert_eq!(unsafe { crom_modes_status(modes, &mut answer, &mut s) }, CROM_ERR_MODE);
    assert!(answer.is_null() && !last_error().is_empty());
    // The table of the domain, and nothing said of it yet.
    std::fs::write(t.0.join(".modes"), TABLE).unwrap();
    let said = status(modes);
    assert_eq!(said.names, ["nominal", "safe_stop"]);
    assert_eq!((said.number, said.asked.as_str(), said.reached, said.phase), (0, "", None, CROM_MODE_CHANGING));
    assert!(history(modes, 10).is_empty());
    // Asked: no daemon to take it (Aud-9), said by its outcome and by its wait.
    let request = set(modes, "safe_stop", Some("a test"));
    let start = Instant::now();
    let failed = loop {
        let (status, ..) = outcome(request);
        if status != CROM_OK {
            break last_error();
        }
        assert!(start.elapsed() < Duration::from_secs(2), "no answer, and no failure either");
        std::thread::sleep(Duration::from_millis(10));
    };
    assert!(failed.contains("no daemon to take it"), "{failed}");
    let (status, .., error) = wait(request, Duration::from_millis(200));
    assert_eq!(status, CROM_ERR_MODE);
    assert!(error.is_some_and(|e| e.contains("no daemon to take it")));
    // A mode there is not, and a reason too long: the request says it.
    let wrong = set(modes, "flying", None);
    let (status, .., error) = wait(wrong, Duration::from_secs(5));
    assert!(status == CROM_ERR_MODE && error.as_deref().is_some_and(|e| e.contains("no mode 'flying'")), "{error:?}");
    let long = set(modes, "safe_stop", Some(&"x".repeat(300)));
    let (status, .., error) = wait(long, Duration::from_secs(5));
    assert!(status == CROM_ERR_MODE && error.as_deref().is_some_and(|e| e.contains("longer than 256")), "{error:?}");
    unsafe {
        crom_mode_request_destroy(request);
        crom_mode_request_destroy(wrong);
        crom_mode_request_destroy(long);
        crom_modes_destroy(modes);
        crom_component_destroy(component);
    }
}

#[test]
fn misuse_is_an_error_code_never_a_crash() {
    let t = TestDir::new();
    let component = t.component("careless");
    let mut modes = null_mut();
    unsafe {
        // Null outputs and handles (a null component is the environment's domain: tool.rs).
        assert_eq!(crom_modes_create(component, null(), null_mut()), CROM_ERR_ARGUMENT);
        let bad = [0xffu8, 0];
        assert_eq!(crom_modes_create(component, bad.as_ptr().cast(), &mut modes), CROM_ERR_ARGUMENT);
        assert!(modes.is_null(), "nothing handed out on a failure");
        let (mut answer, mut s, mut e, mut n) = (null_mut(), null(), null(), 0usize);
        assert_eq!(crom_modes_status(null_mut(), &mut answer, &mut s), CROM_ERR_ARGUMENT);
        assert_eq!(crom_modes_history(null_mut(), 1, &mut answer, &mut e, &mut n), CROM_ERR_ARGUMENT);
        let modes = t.modes(component);
        assert_eq!(crom_modes_status(modes, null_mut(), &mut s), CROM_ERR_ARGUMENT);
        assert_eq!(crom_modes_status(modes, &mut answer, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_modes_history(modes, 1, &mut answer, null_mut(), &mut n), CROM_ERR_ARGUMENT);
        assert_eq!(crom_modes_history(modes, 1, &mut answer, &mut e, null_mut()), CROM_ERR_ARGUMENT);
        let mut request = null_mut();
        let mode = c("safe_stop");
        assert_eq!(crom_modes_set(null_mut(), mode.as_ptr(), null(), &mut request), CROM_ERR_ARGUMENT);
        assert_eq!(crom_modes_set(modes, null(), null(), &mut request), CROM_ERR_ARGUMENT);
        assert_eq!(crom_modes_set(modes, mode.as_ptr(), null(), null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_modes_set(modes, bad.as_ptr().cast(), null(), &mut request), CROM_ERR_ARGUMENT);
        let empty = c("");
        assert_eq!(crom_modes_set(modes, empty.as_ptr(), null(), &mut request), CROM_ERR_ARGUMENT);
        let (mut phase, mut now, mut why, mut how) = (0, null_mut(), null_mut(), 0);
        assert_eq!(crom_mode_request_outcome(null_mut(), &mut phase, &mut now, &mut why, &mut how), CROM_ERR_ARGUMENT);
        let request = set(modes, "safe_stop", None);
        assert_eq!(crom_mode_request_outcome(request, null_mut(), &mut now, &mut why, &mut how), CROM_ERR_ARGUMENT);
        assert_eq!(crom_mode_request_outcome(request, &mut phase, null_mut(), &mut why, &mut how), CROM_ERR_ARGUMENT);
        assert_eq!(crom_mode_request_outcome(request, &mut phase, &mut now, null_mut(), &mut how), CROM_ERR_ARGUMENT);
        // `how` may be null.
        let status = crom_mode_request_outcome(request, &mut phase, &mut now, &mut why, null_mut());
        assert!(status == CROM_OK || status == CROM_ERR_MODE, "{status}");
        let mut error = null_mut();
        let w = crom_mode_request_wait(request, -1, &mut phase, &mut now, &mut why, &mut how, &mut error);
        assert_eq!(w, CROM_ERR_ARGUMENT, "a negative wait");
        assert!(taken(error).is_some_and(|e| e.contains("negative")));
        let w = crom_mode_request_wait(null_mut(), 0, &mut phase, &mut now, &mut why, &mut how, null_mut());
        assert_eq!(w, CROM_ERR_ARGUMENT);
        // Null to destroy and to free: nothing.
        crom_mode_request_destroy(null_mut());
        crom_modes_answer_free(null_mut());
        crom_modes_destroy(null_mut());
        crom_mode_request_destroy(request);
        crom_modes_destroy(modes);
        crom_component_destroy(component);
    }
}

// The cromd built next to these tests, if it was (`cargo test --workspace` builds it).
fn cromd() -> Option<PathBuf> {
    // In the directory of the build (`target/debug`), above wherever this test binary is.
    let exe = std::env::current_exe().ok()?;
    let found = exe.ancestors().skip(1).map(|dir| dir.join("cromd")).find(|c| c.is_file());
    if found.is_none() {
        eprintln!("no cromd above {} (cargo build -p cromd): not tried", exe.display());
    }
    found
}

struct Daemon(Child);

impl Drop for Daemon {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn daemon(cromd: &Path, dir: &Path, table: &Path) -> Daemon {
    Daemon(
        Command::new(cromd)
            .args(["--modes", table.to_str().unwrap()])
            .env("ROS_DOMAIN_ID", DOMAIN.to_string())
            .env("CROM_SHM_DIR", dir)
            .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
            .env("CROM_SECURITY_DIR", dir.join("no-security"))
            .env_remove("ZENOH_SESSION_CONFIG_URI")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap(),
    )
}

fn until<T>(what: &str, mut f: impl FnMut() -> Option<T>) -> T {
    let start = Instant::now();
    loop {
        if let Some(found) = f() {
            return found;
        }
        assert!(start.elapsed() < Duration::from_secs(20), "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn a_daemon_that_keeps_them_says_how_each_change_went() {
    let Some(cromd) = cromd() else { return };
    let t = TestDir::new();
    let table = t.0.join("table.modes");
    std::fs::write(&table, TABLE).unwrap();
    let _daemon = daemon(&cromd, &t.0, &table);
    let component = t.component("manager");
    let modes = t.modes(component);
    // It tries its first mode at once: /pilot is not there, so it fails, says why, and
    // falls to the safe mode.
    let first = until("the first change to end in the safe mode", || {
        // Its first change is its own, not a request: number 0. Between the failed change
        // and the fall to the safe mode it says failed with no mode reached: that is not
        // the end yet.
        let s = try_status(modes)?;
        (!s.asked.is_empty() && s.phase != CROM_MODE_CHANGING && s.reached.is_some()).then_some(s)
    });
    assert_eq!(first.names, ["nominal", "safe_stop"]);
    assert_eq!((first.number, first.reached.as_deref(), first.phase), (0, Some("safe_stop"), CROM_MODE_REACHED));
    assert!(first.cause.contains("failed going to nominal") && first.cause.contains("/pilot"), "{}", first.cause);
    assert!(first.missing.is_empty(), "nothing is missing in the safe mode: {:?}", first.missing);
    // To a mode that needs nobody: reached, with why it was asked.
    let request = set(modes, "safe_stop", Some("checking the brakes"));
    let (status_code, phase, now, how, error) = wait(request, Duration::from_secs(10));
    assert_eq!((status_code, phase, how, error), (CROM_OK, CROM_MODE_REACHED, 0, None));
    assert_eq!(now, None, "now is only said of a change that failed");
    let (o_status, o_phase, ..) = outcome(request);
    assert_eq!((o_status, o_phase), (CROM_OK, CROM_MODE_REACHED), "the same, asked again");
    let reached = status(modes);
    assert_eq!((reached.reached.as_deref(), reached.phase), (Some("safe_stop"), CROM_MODE_REACHED));
    assert!(reached.cause.contains("checking the brakes"), "{}", reached.cause);
    // To one that cannot be: failed, saying where it is and why, and how.
    let request2 = set(modes, "nominal", None);
    let (status_code, phase, now, how, _) = wait(request2, Duration::from_secs(10));
    assert_eq!((status_code, phase, how), (CROM_OK, CROM_MODE_FAILED, CROM_MODE_HOW_FAILED));
    assert_eq!(now.as_deref(), Some("safe_stop"), "it stays in the safe mode");
    // Asked again, without wanting to know how: the same, and `how` left alone.
    let (mut phase, mut now_out, mut why) = (-1, null_mut(), null_mut());
    let again = unsafe { crom_mode_request_outcome(request2, &mut phase, &mut now_out, &mut why, null_mut()) };
    assert_eq!((again, phase), (CROM_OK, CROM_MODE_FAILED));
    let _ = (taken(now_out), taken(why));
    // The history, oldest first: the failed start and its fall to the safe mode, the change
    // asked to it, and the failed one with its own fall.
    let all = history(modes, 100);
    let seen: Vec<(Option<&str>, &str, i32)> =
        all.iter().map(|e| (e.from.as_deref(), e.to.as_str(), e.phase)).collect();
    assert_eq!(
        seen,
        [
            (None, "nominal", CROM_MODE_FAILED),
            (None, "safe_stop", CROM_MODE_REACHED),
            (Some("safe_stop"), "safe_stop", CROM_MODE_REACHED),
            (Some("safe_stop"), "nominal", CROM_MODE_FAILED),
            (None, "safe_stop", CROM_MODE_REACHED),
        ]
    );
    assert!(all[3].detail.iter().any(|d| d.contains("/pilot")), "{:?}", all[3].detail);
    // The last ones only.
    let two = history(modes, 2);
    assert_eq!((two.len(), two[0].to.as_str(), two[1].to.as_str()), (2, "nominal", "safe_stop"));
    assert!(history(modes, 0).is_empty());
    // A handle for one machine: this one, by its name, is the same.
    let host = c(&crom::remote::machine_label(None));
    let mut here = null_mut();
    assert_eq!(unsafe { crom_modes_create(component, host.as_ptr(), &mut here) }, CROM_OK);
    assert_eq!(status(here).reached.as_deref(), Some("safe_stop"));
    unsafe {
        crom_mode_request_destroy(request);
        crom_mode_request_destroy(request2);
        crom_modes_destroy(here);
        crom_modes_destroy(modes);
        crom_component_destroy(component);
    }
}

// A safe mode that cannot be reached: a change that fails says no mode where it is.
// Verifies SR-42.
#[test]
fn a_change_that_ends_in_no_mode_says_none() {
    let Some(cromd) = cromd() else { return };
    let t = TestDir::new();
    let table = t.0.join("table.modes");
    std::fs::write(&table, "mode\tnominal\nmode\tsafe_stop\nactive\tsafe_stop\t/nobody\nwithin\t500000000\n").unwrap();
    let _daemon = daemon(&cromd, &t.0, &table);
    let component = t.component("manager");
    let modes = t.modes(component);
    until("the first change to end", || {
        let s = try_status(modes)?;
        (!s.asked.is_empty() && s.phase != CROM_MODE_CHANGING).then_some(s)
    });
    let request = set(modes, "safe_stop", None);
    let (status_code, phase, now, _, _) = wait(request, Duration::from_secs(10));
    assert_eq!((status_code, phase, now), (CROM_OK, CROM_MODE_FAILED, None), "in no mode");
}
