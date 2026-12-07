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
}

impl fmt::Display for DomainError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DomainError::InvalidId(v) => write!(f, "invalid ROS_DOMAIN_ID '{v}' (expected 0..={MAX_DOMAIN_ID})"),
            DomainError::InvalidDir(v) => write!(f, "invalid CROM_SHM_DIR '{v}' (expected an absolute path)"),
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
    /// Domain `id` in its default directory, `/dev/shm/crom-<id>`.
    pub fn new(id: u32) -> Result<Self, DomainError> {
        Self::from_values(Some(&id.to_string()), None)
    }

    /// Domain `id` in a given directory; mainly for tests.
    pub fn with_dir(id: u32, shm_dir: impl Into<PathBuf>) -> Result<Self, DomainError> {
        let dir: PathBuf = shm_dir.into();
        Self::from_values(Some(&id.to_string()), Some(&dir.to_string_lossy()))
    }

    /// Reads `ROS_DOMAIN_ID` (default 0) and `CROM_SHM_DIR` (default `/dev/shm/crom-<id>`).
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
            None => PathBuf::from(format!("/dev/shm/crom-{id}")),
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults() {
        let d = Domain::from_values(None, None).unwrap();
        assert_eq!((d.id(), d.shm_dir()), (0, Path::new("/dev/shm/crom-0")));
        assert_eq!(d.endpoints_dir(), Path::new("/dev/shm/crom-0/endpoints"));
        assert_eq!(Domain::from_values(Some(""), None).unwrap(), d);
        assert_eq!(Domain::new(0).unwrap(), d);
    }

    #[test]
    fn ids_at_the_limits() {
        assert_eq!(Domain::from_values(Some("232"), None).unwrap().shm_dir(), Path::new("/dev/shm/crom-232"));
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
    fn error_texts() {
        assert!(DomainError::InvalidId("x".into()).to_string().contains("ROS_DOMAIN_ID"));
        assert!(DomainError::InvalidDir("x".into()).to_string().contains("CROM_SHM_DIR"));
    }
}
