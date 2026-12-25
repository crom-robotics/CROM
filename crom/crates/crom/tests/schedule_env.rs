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

//! A process of a release takes the table of its release (CROM_SCHEDULE), not the one of
//! the domain. Alone in its binary: it sets a variable of the whole process.

use crom::schedule::{Entry, Table, VARIABLE};
use crom::{Domain, DomainTable};

#[test]
fn the_table_of_a_release_is_taken_before_the_one_of_the_domain() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-schedule-env-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = Domain::with_dir(9, &dir).unwrap();
    let in_domain = Table { entries: vec![Entry::On { activity: "/a".into(), topic: "/x".into(), at_most: None }] };
    in_domain.write(&domain).unwrap();
    let release = dir.join("release.schedule");
    let of_release = Table { entries: vec![Entry::On { activity: "/b".into(), topic: "/y".into(), at_most: None }] };
    std::fs::write(&release, of_release.encode()).unwrap();
    assert_eq!(Table::effective(&domain), Ok(in_domain.clone()));
    std::env::set_var(VARIABLE, &release);
    assert_eq!(Table::effective(&domain), Ok(of_release));
    // A release whose table is gone: an error that says it, not the one of the domain.
    std::fs::remove_file(&release).unwrap();
    let e = Table::effective(&domain).unwrap_err();
    assert!(e.starts_with("schedule: cannot read ") && e.contains("release.schedule"), "{e}");
    std::env::remove_var(VARIABLE);
    assert_eq!(Table::effective(&domain), Ok(in_domain));
    // One of the domain that does not read: an error naming it.
    std::fs::write(domain.schedule_table(), "nonsense\n").unwrap();
    let e = Table::effective(&domain).unwrap_err();
    assert!(e.starts_with("schedule: ") && e.contains(".schedule"), "{e}");
    Table::remove(&domain).unwrap();
    Table::remove(&domain).unwrap();
    assert_eq!(Table::effective(&domain), Ok(Table::default()));
    let _ = std::fs::remove_dir_all(&dir);
}
