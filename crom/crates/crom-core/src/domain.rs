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

/// Who writes a file of a domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Owner {
    /// Its daemon.
    Daemon,
    /// The tools of `crom`, for the processes and the daemon.
    Tools,
    /// The components.
    Components,
    /// The store (`crom-shm`).
    Store,
}

/// What a file of a domain is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// A directory of many of a kind.
    Dir,
    /// Given whole by its owner and read by others ([`crom_shm::files::write_atomic`]).
    Table,
    /// What its owner says now, written whole each time.
    State,
    /// Lines added one after the other.
    Journal,
    /// Shared memory.
    Page,
    /// Held while something is done.
    Lock,
}

/// A file at the top of a domain directory: its name, who writes it, what it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DomainFile {
    /// Its name in the directory of the domain.
    pub name: &'static str,
    /// Who writes it.
    pub owner: Owner,
    /// What it is.
    pub class: Class,
}

// The one table of the names of a domain (D-118): each gives a method of `Domain` with its
// path, and an entry of `FILES`. Nothing at the top of a domain is named anywhere else.
macro_rules! domain_files {
    ($( $(#[$doc:meta])* $method:ident : $name:expr, $owner:expr, $class:expr; )*) => {
        $(
            $(#[$doc])*
            pub fn $method(&self) -> PathBuf {
                self.shm_dir.join($name)
            }
        )*
        /// Every file a domain holds at its top (D-118).
        pub const FILES: &'static [DomainFile] = &[
            $( DomainFile { name: $name, owner: $owner, class: $class }, )*
        ];
    };
}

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

    /// Whether it lives in its default directory, `/dev/shm/crom-<uid>-<id>`, not in one of
    /// its own (`CROM_SHM_DIR`, as tests do).
    pub fn in_default_dir(&self) -> bool {
        self.shm_dir.as_os_str() == format!("/dev/shm/crom-{}-{}", own_uid(), self.id).as_str()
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

    domain_files! {
        // Directories.
        /// Directory of the endpoint records (see [`crate::endpoint`]).
        endpoints_dir: "endpoints", Owner::Components, Class::Dir;
        /// Directory where the components say what their cycles are doing.
        status_dir: "status", Owner::Components, Class::Dir;
        /// Directory of the control pages of the components: their ports, and what is asked
        /// of them from outside (remapping while they run).
        control_dir: "control", Owner::Components, Class::Dir;
        /// Directory where the components leave the traces of what they execute.
        trace_dir: "trace", Owner::Components, Class::Dir;
        /// Directory of the lifelines of the processes.
        lifelines_dir: crom_shm::names::LIFELINES, Owner::Store, Class::Dir;
        /// Directory of the leases of the tools that look outside this machine (D-191): one
        /// file `<pid>-<start>-<n>` each, while they look; the daemon stays while one lives.
        observers_dir: "observers", Owner::Tools, Class::Dir;

        // What the daemon keeps and says.
        /// The mailbox where programs ask the daemon of the domain (what is on other machines).
        daemon_mailbox: ".cromd.mailbox", Owner::Daemon, Class::Page;
        /// File the daemon of the domain keeps locked while it runs: there is never more than one.
        daemon_lock: ".cromd.lock", Owner::Daemon, Class::Lock;
        /// Where a daemon started on demand writes what it has to say.
        daemon_log: ".cromd.log", Owner::Daemon, Class::Journal;
        /// Where the daemon of the domain says which clock it keeps, and why.
        daemon_clock: ".cromd.clock", Owner::Daemon, Class::State;
        /// Where the daemon of the domain says whether it reaches the router, and with which
        /// security.
        daemon_network: ".cromd.network", Owner::Daemon, Class::State;
        /// Where the clock of the domain is pinned (`system` or `sim`) for as long as its
        /// daemon lives; without it, the clock follows `/clock` while a node publishes it.
        daemon_clock_pin: ".cromd.clock_pin", Owner::Tools, Class::State;
        /// Where a change of mode is asked of the daemon (D-105): a number that only grows,
        /// the mode, and who asks.
        daemon_mode_request: ".cromd.mode_request", Owner::Tools, Class::State;
        /// Where the daemon says the mode asked for, the one reached, and what is missing.
        daemon_mode: ".cromd.mode", Owner::Daemon, Class::State;
        /// Where the daemon says how the components it restarts are (D-112).
        daemon_restarts: ".cromd.restart", Owner::Daemon, Class::State;
        /// The graph of the domain as the daemon sees it.
        graph_file: ".graph", Owner::Daemon, Class::State;

        // Tables the tools give the domain, for the processes and the daemon.
        /// The modes of the system (D-105).
        modes_table: ".modes", Owner::Tools, Class::Table;
        /// The history of the changes of mode, one per line, the last ones only.
        modes_log: ".modes.log", Owner::Daemon, Class::Journal;
        /// What is restarted, how often, and how long it is given (D-112).
        restart_table: ".restart", Owner::Tools, Class::Table;
        /// The schedule of the activities of the system.
        schedule_table: ".schedule", Owner::Tools, Class::Table;
        /// The topics the system checks (D-110).
        integrity_table: ".integrity", Owner::Tools, Class::Table;
        /// How long the messages of some topics are good for (Aud-8).
        valid_for_table: ".valid_for", Owner::Tools, Class::Table;
        /// The settings of the black box.
        blackbox_settings: ".blackbox", Owner::Tools, Class::Table;
        /// Where the black box keeps what it saves.
        blackbox_where: "blackbox.where", Owner::Daemon, Class::State;
        /// The record of who did what kept on disk, for a domain in a directory of its own
        /// (D-140); one in its default directory keeps it in `$XDG_STATE_HOME`.
        audit_kept: "audit.kept", Owner::Daemon, Class::Dir;
        /// The seal of the domain (D-102).
        sealed_file: "sealed.yaml", Owner::Tools, Class::Table;
        /// What the seal refused.
        sealed_refused: "sealed.refused", Owner::Components, Class::Journal;
        /// The format of the store of the processes of the domain (D-114).
        format_mark: ".format", Owner::Components, Class::State;

        // The store's own.
        /// The bells of the domain.
        epoch_file: crom_shm::names::EPOCH, Owner::Store, Class::Page;
        /// The clock of the domain.
        clock_file: crom_shm::names::CLOCK, Owner::Store, Class::Page;
        /// Held by whoever drives the clock of the domain.
        clock_lock: crom_shm::names::CLOCK_LOCK, Owner::Store, Class::Lock;
        /// The faults injected in the domain.
        faults_file: crom_shm::names::FAULTS, Owner::Store, Class::Page;
        /// Held while the faults are changed.
        faults_lock: crom_shm::names::FAULTS_LOCK, Owner::Store, Class::Lock;
        /// The ring of the black box.
        blackbox_ring: crom_shm::names::BLACKBOX, Owner::Store, Class::Page;
        /// The ring of who did what (D-140).
        audit_ring: crom_shm::names::AUDIT, Owner::Store, Class::Page;
        /// Who watches the lifelines, and since when.
        lifelines_watch: crom_shm::names::LIFELINES_WATCH, Owner::Store, Class::State;
    }

    /// The file `file` of the domain whose directory is `dir`, for what is given the directory
    /// only: `Domain::file_in(dir, Domain::graph_file)`.
    pub fn file_in(dir: &Path, file: fn(&Domain) -> PathBuf) -> PathBuf {
        file(&Domain { id: 0, shm_dir: dir.to_path_buf() })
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
        private_dir(&self.control_dir())?;
        private_dir(&self.lifelines_dir())?;
        private_dir(&self.observers_dir())?;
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

    // One table of names, and no two the same (D-116 was two files sharing a temporary).
    #[test]
    fn every_file_of_a_domain_has_a_name_of_its_own_at_its_top() {
        let names: std::collections::BTreeSet<&str> = Domain::FILES.iter().map(|f| f.name).collect();
        assert_eq!(names.len(), Domain::FILES.len(), "a name is twice in the table");
        for f in Domain::FILES {
            assert!(!f.name.is_empty() && !f.name.contains('/') && f.name != "." && f.name != "..", "{f:?}");
            // A temporary of crom_shm::files never takes the name of another file.
            assert!(!f.name.ends_with(".partial"), "{f:?}");
            // Nor the lock of one changed in place.
            assert!(!f.name.ends_with(crom_shm::files::WRITING), "{f:?}");
        }
        let d = Domain::with_dir(3, "/x").unwrap();
        assert_eq!(d.daemon_lock(), Path::new("/x/.cromd.lock"));
        assert_eq!(d.epoch_file(), Path::new("/x").join(crom_shm::names::EPOCH));
    }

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
