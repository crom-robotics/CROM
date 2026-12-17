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

//! A table the tools give a domain, for its processes and its daemon (D-118): read,
//! written and taken away the same way for every one. What a table that does not read
//! means is for whoever reads it to say: it gets the error, with what and where.

use crate::domain::Domain;
use std::path::PathBuf;

/// A table of a domain: its file, and how it is written as text.
pub trait DomainTable: Sized {
    /// What it is, for the messages ("modes", "restart"...).
    const KIND: &'static str;

    /// Its file in `domain`: one of the table of names (`Domain::modes_table`...).
    fn path(domain: &Domain) -> PathBuf;

    /// As text.
    fn encode(&self) -> String;

    /// From its text; why not, if it does not read.
    fn decode(text: &str) -> Result<Self, String>;

    /// The table of `domain`: `None` if there is none; an error naming it and its file if
    /// it cannot be read or does not read.
    fn read(domain: &Domain) -> Result<Option<Self>, String> {
        let path = Self::path(domain);
        match std::fs::read_to_string(&path) {
            Ok(text) => Self::decode(&text).map(Some).map_err(|e| format!("{}: {}: {e}", Self::KIND, path.display())),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(format!("{}: cannot read {}: {e}", Self::KIND, path.display())),
        }
    }

    /// Gives it to `domain`, whole or not at all, in its private directory.
    fn write(&self, domain: &Domain) -> std::io::Result<()> {
        domain.ensure_private().map_err(std::io::Error::other)?;
        crom_shm::files::write_atomic(&Self::path(domain), self.encode().as_bytes(), crom_shm::files::Durable::No)
    }

    /// Takes the table of `domain` away; nothing if there is none.
    fn remove(domain: &Domain) -> std::io::Result<()> {
        match std::fs::remove_file(Self::path(domain)) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
            _ => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, PartialEq)]
    struct Words(Vec<String>);

    impl DomainTable for Words {
        const KIND: &'static str = "words";
        fn path(domain: &Domain) -> PathBuf {
            domain.modes_table()
        }
        fn encode(&self) -> String {
            self.0.iter().map(|w| format!("{w}\n")).collect()
        }
        fn decode(text: &str) -> Result<Self, String> {
            text.lines()
                .map(|l| if l.contains(' ') { Err(format!("'{l}' is not a word")) } else { Ok(l.to_string()) })
                .collect::<Result<_, _>>()
                .map(Words)
        }
    }

    #[test]
    fn a_table_is_written_read_and_taken_away_and_one_that_does_not_read_says_where() {
        let dir = std::env::temp_dir().join(format!("crom-table-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let d = Domain::with_dir(0, &dir).unwrap();
        assert_eq!(Words::read(&d), Ok(None));
        Words::remove(&d).unwrap();
        let w = Words(vec!["a".into(), "b".into()]);
        w.write(&d).unwrap();
        assert_eq!(Words::read(&d), Ok(Some(w)));
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(std::fs::metadata(&dir).unwrap().permissions().mode() & 0o777, 0o700);
        std::fs::write(d.modes_table(), "not a word\n").unwrap();
        let e = Words::read(&d).unwrap_err();
        assert!(e.starts_with("words: ") && e.contains(".modes") && e.contains("'not a word'"), "{e}");
        Words::remove(&d).unwrap();
        assert_eq!(Words::read(&d), Ok(None));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
