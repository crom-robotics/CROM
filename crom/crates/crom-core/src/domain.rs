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

//! The CROM system a process belongs to.
//!
//! Like in ROS 2, processes with the same domain id see each other. On one
//! machine, a domain is also a directory of shared memory files.

use std::fmt;
use std::path::{Path, PathBuf};

/// Highest domain id ROS 2 accepts on its default transports.
pub const MAX_DOMAIN_ID: u32 = 232;

/// A bad domain configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DomainError {
    /// `ROS_DOMAIN_ID` is not an integer in `0..=232`.
    InvalidId(String),
    /// `CROM_SHM_DIR` is empty or not absolute.
    InvalidDir(String),
    /// The domain directory cannot be made private to this user.
    Insecure(String),
    /// The domain is used by processes of another format of the store (D-114).
    OtherFormat {
        /// The format of the domain.
        found: u32,
        /// The format of this program.
        ours: u32,
    },
}

impl fmt::Display for DomainError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DomainError::InvalidId(v) => write!(f, "invalid ROS_DOMAIN_ID '{v}' (expected 0..={MAX_DOMAIN_ID})"),
            DomainError::InvalidDir(v) => write!(f, "invalid CROM_SHM_DIR '{v}' (expected an absolute path)"),
            DomainError::Insecure(why) => write!(f, "the domain directory is not private to this user: {why}"),
            DomainError::OtherFormat { found, ours } => write!(
                f,
                "this domain is used by processes of format {found} of the CROM store, and this program is of format \
                 {ours}: a domain runs one version of CROM; stop its processes (and cromd) and start them again"
            ),
        }
    }
}

impl std::error::Error for DomainError {}

/// Domain id and the directory holding its shared memory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Domain {
    id: u32,
    shm_dir: PathBuf,
}

impl Domain {
    /// Domain `id` in its default directory, `/dev/shm/crom-<uid>-<id>`: one per user.
    pub fn new(id: u32) -> Result<Self, DomainError> {
        Self::from_values(Some(&id.to_string()), None)
    }

    /// Domain `id` in a given directory; mainly for tests.
    pub fn with_dir(id: u32, shm_dir: impl Into<PathBuf>) -> Result<Self, DomainError> {
        let dir: PathBuf = shm_dir.into();
        Self::from_values(Some(&id.to_string()), Some(&dir.to_string_lossy()))
    }

    /// Reads `ROS_DOMAIN_ID` (default 0) and `CROM_SHM_DIR` (default `/dev/shm/crom-<uid>-<id>`).
    pub fn from_env() -> Result<Self, DomainError> {
        let id = std::env::var("ROS_DOMAIN_ID").ok();
        let dir = std::env::var("CROM_SHM_DIR").ok();
        Self::from_values(id.as_deref(), dir.as_deref())
    }

    /// Same as [`Domain::from_env`] with the values given explicitly. An empty id means unset.
    pub fn from_values(domain_id: Option<&str>, shm_dir: Option<&str>) -> Result<Self, DomainError> {
        let id = match domain_id {
            None | Some("") => 0,
            Some(text) => {
                let ok = !text.is_empty() && text.bytes().all(|b| b.is_ascii_digit());
                match text.parse::<u32>() {
                    Ok(v) if ok && v <= MAX_DOMAIN_ID => v,
                    _ => return Err(DomainError::InvalidId(text.to_string())),
                }
            }
        };
        let shm_dir = match shm_dir {
            None => PathBuf::from(format!("/dev/shm/crom-{}-{id}", own_uid())),
            Some(d) if Path::new(d).is_absolute() => PathBuf::from(d),
            Some(d) => return Err(DomainError::InvalidDir(d.to_string())),
        };
        Ok(Domain { id, shm_dir })
    }

    /// The domain id.
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Directory of the data slots.
    pub fn shm_dir(&self) -> &Path {
        &self.shm_dir
    }

    /// Directory of the endpoint records (see [`crate::endpoint`]).
    pub fn endpoints_dir(&self) -> PathBuf {
        self.shm_dir.join("endpoints")
    }

    /// Directory where the components say what their cycles are doing.
    pub fn status_dir(&self) -> PathBuf {
        self.shm_dir.join("status")
    }

    /// Directory of the control pages of the components: their ports, and what is asked
    /// of them from outside (remapping while they run).
    pub fn control_dir(&self) -> PathBuf {
        self.shm_dir.join("control")
    }

    /// Directory where the components leave the traces of what they execute.
    pub fn trace_dir(&self) -> PathBuf {
        self.shm_dir.join("trace")
    }

    /// The mailbox where programs ask the daemon of the domain (what is on other machines).
    pub fn daemon_mailbox(&self) -> PathBuf {
        self.shm_dir.join(".cromd.mailbox")
    }

    /// File the daemon of the domain keeps locked while it runs: there is never more than one.
    pub fn daemon_lock(&self) -> PathBuf {
        self.shm_dir.join(".cromd.lock")
    }

    /// Where a daemon started on demand writes what it has to say.
    pub fn daemon_log(&self) -> PathBuf {
        self.shm_dir.join(".cromd.log")
    }

    /// Where the daemon of the domain says which clock it keeps, and why.
    pub fn daemon_clock(&self) -> PathBuf {
        self.shm_dir.join(".cromd.clock")
    }

    /// Touched by the tools of `crom` each time they look outside this machine: a daemon
    /// they started stays while they are used, as it stays while there are components.
    pub fn observed_mark(&self) -> PathBuf {
        self.shm_dir.join(".cromd.observed")
    }

    /// Where the daemon of the domain says whether it reaches the router, and with which
    /// security.
    pub fn daemon_network(&self) -> PathBuf {
        self.shm_dir.join(".cromd.network")
    }

    /// Where the clock of the domain is pinned (`system` or `sim`) for as long as its
    /// daemon lives; without it, the clock follows `/clock` while a node publishes it.
    pub fn daemon_clock_pin(&self) -> PathBuf {
        self.shm_dir.join(".cromd.clock_pin")
    }

    /// Where a change of mode is asked of the daemon (D-105): a number that only grows,
    /// the mode, and who asks.
    pub fn daemon_mode_request(&self) -> PathBuf {
        self.shm_dir.join(".cromd.mode_request")
    }

    /// Where the daemon says the mode asked for, the one reached, and what is missing.
    pub fn daemon_mode(&self) -> PathBuf {
        self.shm_dir.join(".cromd.mode")
    }

    /// The history of the changes of mode, one per line, the last ones only.
    pub fn modes_log(&self) -> PathBuf {
        self.shm_dir.join(".modes.log")
    }

    /// Creates the directories of the domain if missing and makes sure they are private
    /// to this user: nobody else can read the topics, and nobody else can have prepared
    /// the directory to receive them.
    ///
    /// A directory that belongs to another user, or a symbolic link in its place, is
    /// refused. One of ours that is open to others (left by an older version, or made by
    /// hand) is closed.
    pub fn ensure_private(&self) -> Result<(), DomainError> {
        private_dir(&self.shm_dir)?;
        private_dir(&self.endpoints_dir())?;
        private_dir(&self.status_dir())?;
        private_dir(&self.trace_dir())
    }
}

/// User id of this process.
pub fn own_uid() -> u32 {
    use std::os::unix::fs::MetadataExt;
    // The owner of /proc/self is the effective user of the process.
    std::fs::metadata("/proc/self").map(|m| m.uid()).unwrap_or(0)
}

fn private_dir(dir: &Path) -> Result<(), DomainError> {
    use std::os::unix::fs::{DirBuilderExt, MetadataExt, PermissionsExt};
    let fail = |why: String| DomainError::Insecure(format!("{}: {why}", dir.display()));
    if let Some(parent) = dir.parent() {
        std::fs::create_dir_all(parent).map_err(|e| fail(e.to_string()))?;
    }
    match std::fs::DirBuilder::new().mode(0o700).create(dir) {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
        Err(e) => return Err(fail(e.to_string())),
    }
    // Without following links: a link planted here could point anywhere.
    let meta = std::fs::symlink_metadata(dir).map_err(|e| fail(e.to_string()))?;
    if !meta.file_type().is_dir() {
        return Err(fail("it is not a directory".into()));
    }
    if meta.uid() != own_uid() {
        return Err(fail(format!("it belongs to user {}", meta.uid())));
    }
    if meta.mode() & 0o077 != 0 {
        std::fs::set_permissions(dir, std::fs::Permissions::from_mode(0o700)).map_err(|e| fail(e.to_string()))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults() {
        let d = Domain::from_values(None, None).unwrap();
        let dir = format!("/dev/shm/crom-{}-0", own_uid());
        assert_eq!((d.id(), d.shm_dir()), (0, Path::new(&dir)));
        assert_eq!(d.endpoints_dir(), Path::new(&dir).join("endpoints"));
        assert_eq!(Domain::from_values(Some(""), None).unwrap(), d);
        assert_eq!(Domain::new(0).unwrap(), d);
    }

    #[test]
    fn ids_at_the_limits() {
        let dir = format!("/dev/shm/crom-{}-232", own_uid());
        assert_eq!(Domain::from_values(Some("232"), None).unwrap().shm_dir(), Path::new(&dir));
        assert_eq!(Domain::new(42).unwrap().id(), 42);
        for bad in ["233", "-1", "+1", "1.0", "abc", " 1", "1 ", "0x1", "4294967296", "99999999999999999999"] {
            assert_eq!(Domain::from_values(Some(bad), None), Err(DomainError::InvalidId(bad.into())), "{bad:?}");
        }
        assert_eq!(Domain::new(233), Err(DomainError::InvalidId("233".into())));
        // Leading zeros are still a number.
        assert_eq!(Domain::from_values(Some("007"), None).unwrap().id(), 7);
    }

    #[test]
    fn explicit_directory() {
        let d = Domain::from_values(Some("3"), Some("/tmp/x")).unwrap();
        assert_eq!((d.id(), d.shm_dir()), (3, Path::new("/tmp/x")));
        assert_eq!(Domain::with_dir(3, "/tmp/x").unwrap(), d);
        for bad in ["", "relative/dir", "./x", "x"] {
            assert_eq!(Domain::from_values(None, Some(bad)), Err(DomainError::InvalidDir(bad.into())), "{bad:?}");
        }
    }

    #[test]
    fn from_env_does_not_panic() {
        // Whatever the environment holds, the result is a value or a clean error.
        let _ = Domain::from_env();
    }

    #[test]
    fn the_directory_of_a_domain_is_made_private() {
        use std::os::unix::fs::PermissionsExt;
        let root = std::env::temp_dir().join(format!("crom-domain-private-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let mode = |p: &Path| std::fs::metadata(p).unwrap().permissions().mode() & 0o777;

        // Created, with its parents, closed to everybody else.
        let d = Domain::with_dir(1, root.join("nested/domain")).unwrap();
        d.ensure_private().unwrap();
        assert_eq!((mode(d.shm_dir()), mode(&d.endpoints_dir())), (0o700, 0o700));
        // Again: nothing to do.
        d.ensure_private().unwrap();

        // One of ours that is open to others is closed.
        for open in [0o755, 0o775, 0o777, 0o701, 0o710] {
            std::fs::set_permissions(d.shm_dir(), std::fs::Permissions::from_mode(open)).unwrap();
            std::fs::set_permissions(d.endpoints_dir(), std::fs::Permissions::from_mode(open)).unwrap();
            d.ensure_private().unwrap();
            assert_eq!((mode(d.shm_dir()), mode(&d.endpoints_dir())), (0o700, 0o700), "{open:o}");
        }

        // A symbolic link in its place is refused, even to a directory of ours.
        let link = root.join("link");
        std::os::unix::fs::symlink(d.shm_dir(), &link).unwrap();
        let e = Domain::with_dir(1, &link).unwrap().ensure_private().unwrap_err();
        assert!(matches!(&e, DomainError::Insecure(why) if why.contains("not a directory")), "{e}");
        // So is a file.
        std::fs::write(root.join("file"), "x").unwrap();
        assert!(matches!(
            Domain::with_dir(1, root.join("file")).unwrap().ensure_private(),
            Err(DomainError::Insecure(_))
        ));
        // And a directory that belongs to somebody else (here: root's).
        if own_uid() != 0 {
            for foreign in ["/dev/shm", "/"] {
                let e = Domain::with_dir(1, foreign).unwrap().ensure_private().unwrap_err();
                assert!(
                    matches!(&e, DomainError::Insecure(why) if why.contains("belongs to user 0")),
                    "{foreign}: {e}"
                );
            }
            // Where we cannot even create it.
            assert!(Domain::with_dir(1, "/proc/crom-no-such-place").unwrap().ensure_private().is_err());
        }
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn the_user_id_is_the_owner_of_what_we_create() {
        use std::os::unix::fs::MetadataExt;
        let file = std::env::temp_dir().join(format!("crom-uid-{}", std::process::id()));
        std::fs::write(&file, "x").unwrap();
        assert_eq!(std::fs::metadata(&file).unwrap().uid(), own_uid());
        std::fs::remove_file(&file).unwrap();
    }

    #[test]
    fn error_texts() {
        assert!(DomainError::InvalidId("x".into()).to_string().contains("ROS_DOMAIN_ID"));
        assert!(DomainError::InvalidDir("x".into()).to_string().contains("CROM_SHM_DIR"));
        assert!(DomainError::Insecure("x".into()).to_string().contains("not private"));
    }
}
