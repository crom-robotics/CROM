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

//! A domain is of one format of the store (D-114): the first process leaves it in the domain
//! (`.format`), and one of another format does not join it, with one error that says why,
//! instead of failing segment by segment. A format left by processes that are all gone is
//! taken over by the next one.

use crom_core::domain::{Domain, DomainError};
use std::path::Path;

/// The file of a domain with its format.
pub const FILE: &str = ".format";

/// Joins `domain`: its format is this program's, or nobody alive uses it.
pub fn join(domain: &Domain) -> Result<(), DomainError> {
    let ours = crom_shm::STORE_FORMAT;
    let path = domain.shm_dir().join(FILE);
    for _ in 0..3 {
        match read(&path) {
            Some(found) if found == ours => return Ok(()),
            Some(found) if in_use(domain) => return Err(DomainError::OtherFormat { found, ours }),
            // Of processes that are all gone, or nothing: ours from now on.
            _ => {
                if write(&path, ours).is_ok() {
                    return Ok(());
                }
            }
        }
    }
    // Written and rewritten under us: whoever won says what it is.
    match read(&path) {
        Some(found) if found != ours => Err(DomainError::OtherFormat { found, ours }),
        _ => Ok(()),
    }
}

// The format a domain says; `None` if it says none (or what it says does not read).
fn read(path: &Path) -> Option<u32> {
    std::fs::read_to_string(path).ok()?.trim().parse().ok()
}

// Writes it whole, in place of what was there; only for this user, as all of the domain.
fn write(path: &Path, format: u32) -> std::io::Result<()> {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    let tmp = path.with_extension(format!("{}.partial", std::process::id()));
    let mut file = std::fs::OpenOptions::new().write(true).create(true).truncate(true).mode(0o600).open(&tmp)?;
    file.write_all(format!("{format}\n").as_bytes())?;
    drop(file);
    let done = std::fs::rename(&tmp, path);
    let _ = std::fs::remove_file(&tmp);
    done
}

// Whether a process alive uses the domain: its daemon, a component with ports, or one with
// cycles.
fn in_use(domain: &Domain) -> bool {
    let alive = |pid: u32| Path::new("/proc").join(pid.to_string()).exists();
    if crom_shm::FileLock::is_held(&domain.daemon_lock()).unwrap_or(false) {
        return true;
    }
    let records = crom_core::endpoint::scan(&domain.endpoints_dir()).unwrap_or_default();
    if records.into_iter().filter_map(|(_, r)| r.ok()).any(|r| alive(r.pid)) {
        return true;
    }
    crom_shm::scan_status(&domain.status_dir()).unwrap_or_default().into_iter().any(|(_, s)| s.alive)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn domain(tag: &str) -> Domain {
        let dir = std::path::PathBuf::from(format!("/dev/shm/crom-formats-unit-{}-{tag}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Domain::with_dir(3, &dir).unwrap()
    }

    #[test]
    fn the_first_process_says_the_format_and_the_next_ones_agree() {
        let d = domain("first");
        join(&d).unwrap();
        assert_eq!(read(&d.shm_dir().join(FILE)), Some(crom_shm::STORE_FORMAT));
        // Only for this user, as everything of the domain.
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(std::fs::metadata(d.shm_dir().join(FILE)).unwrap().permissions().mode() & 0o777, 0o600);
        join(&d).unwrap();
        let _ = std::fs::remove_dir_all(d.shm_dir());
    }

    #[test]
    fn another_format_left_by_nobody_alive_is_taken_over() {
        let d = domain("gone");
        std::fs::write(d.shm_dir().join(FILE), "999\n").unwrap();
        join(&d).unwrap();
        assert_eq!(read(&d.shm_dir().join(FILE)), Some(crom_shm::STORE_FORMAT));
        // What does not read is no format.
        std::fs::write(d.shm_dir().join(FILE), "nonsense").unwrap();
        join(&d).unwrap();
        let _ = std::fs::remove_dir_all(d.shm_dir());
    }

    #[test]
    fn another_format_in_use_is_refused_with_why() {
        let d = domain("used");
        std::fs::write(d.shm_dir().join(FILE), "999\n").unwrap();
        // A process alive that uses it: a component with a port, here this test's parent.
        let parent = std::os::unix::process::parent_id();
        let record = format!(
            "direction=sub\npid={parent}\nnamespace=/\nnode=old\ntopic=/x\ntype=std_msgs/msg/String\nhash=RIHS01_{}\n\
             capacity=1\ndepth=1\nreliable=true\ntransient_local=false\nbyte_buffer=false\nslot=\n",
            "a".repeat(64)
        );
        std::fs::create_dir_all(d.endpoints_dir()).unwrap();
        std::fs::write(d.endpoints_dir().join("old.ep"), record).unwrap();
        let e = join(&d).unwrap_err();
        assert_eq!(e, DomainError::OtherFormat { found: 999, ours: crom_shm::STORE_FORMAT });
        assert!(e.to_string().contains("format 999 of the CROM store"), "{e}");
        // Untouched: still theirs.
        assert_eq!(read(&d.shm_dir().join(FILE)), Some(999));
        let _ = std::fs::remove_dir_all(d.shm_dir());
    }
}
