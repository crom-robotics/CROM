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

//! `crom fault` (D-106): what it takes, what it declares in the domain, and where it may.

use crom::faults::Kind;
use crom::{Domain, Transition};
use crom_cli::deploy::system::System;
use crom_cli::fault::{parse, run, Request};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

struct Dir(PathBuf);

impl Dir {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let d = PathBuf::from(format!(
            "/dev/shm/crom-fault-cli-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&d);
        Dir(d)
    }

    // The domain, as a running system has it.
    fn domain(&self) -> Domain {
        let d = Domain::with_dir(5, &self.0).unwrap();
        d.ensure_private().unwrap();
        d
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn add(target: &str, kind: Kind) -> Request {
    Request::Add { target: target.into(), kind, lasting: None, seed: 1 }
}

#[test]
fn every_fault_is_said_as_it_is_written() {
    let ms = Duration::from_millis;
    assert_eq!(parse(&["/scan", "drop", "30%"]).unwrap(), add("/scan", Kind::Drop(0.3)));
    assert_eq!(parse(&["/scan", "drop", "every", "4"]).unwrap(), add("/scan", Kind::DropEvery(4)));
    assert_eq!(
        parse(&["/scan", "stop", "2s"]).unwrap(),
        Request::Add { target: "/scan".into(), kind: Kind::Stop, lasting: Some(Duration::from_secs(2)), seed: 1 }
    );
    assert_eq!(parse(&["/scan", "corrupt"]).unwrap(), add("/scan", Kind::Corrupt));
    assert_eq!(parse(&["/scan", "stamp", "+50ms"]).unwrap(), add("/scan", Kind::Stamp(50_000_000)));
    assert_eq!(parse(&["/scan", "stamp", "-1s"]).unwrap(), add("/scan", Kind::Stamp(-1_000_000_000)));
    assert_eq!(parse(&["/scan", "delay", "40ms"]).unwrap(), add("/scan", Kind::Delay(ms(40))));
    assert_eq!(parse(&["/pilot", "slow", "5ms"]).unwrap(), add("/pilot", Kind::Slow(ms(5))));
    assert_eq!(parse(&["/pilot", "stall"]).unwrap(), add("/pilot", Kind::Stall));
    assert_eq!(parse(&["/pilot", "refuse", "activate"]).unwrap(), add("/pilot", Kind::Refuse(Transition::Activate)));
    assert_eq!(parse(&["/pilot", "kill"]).unwrap(), add("/pilot", Kind::Kill));
    assert_eq!(
        parse(&["/scan", "drop", "10%", "--for", "10s", "--seed", "42"]).unwrap(),
        Request::Add {
            target: "/scan".into(),
            kind: Kind::Drop(0.1),
            lasting: Some(Duration::from_secs(10)),
            seed: 42
        }
    );
    assert_eq!(parse(&["list"]).unwrap(), Request::List);
    assert_eq!(parse(&["clear"]).unwrap(), Request::Clear(None));
    assert_eq!(parse(&["clear", "/scan"]).unwrap(), Request::Clear(Some("/scan".into())));
    assert_eq!(parse(&["clock", "reset"]).unwrap(), Request::ClockReset);
    // What does not read, said.
    let bad = |words: &[&str], says: &str| {
        let e = parse(words).unwrap_err();
        assert!(e.contains(says), "{words:?}: {e}");
    };
    bad(&["/scan", "drop", "130%"], "not a share");
    bad(&["/scan", "drop"], "needs a share");
    bad(&["/scan", "drop", "every", "0"], "not a count");
    bad(&["/scan", "stop"], "stop needs a time");
    bad(&["/scan", "delay", "soon"], "not a time");
    bad(&["/scan", "stamp"], "stamp needs a time");
    bad(&["/pilot", "refuse", "fly"], "not a transition");
    bad(&["/pilot", "explode"], "not a fault");
    bad(&["/scan", "corrupt", "--seed", "x"], "--seed: 'x' is not a whole number");
    bad(&["/scan", "corrupt", "now"], "unexpected argument 'now'");
    bad(&["scan", "corrupt"], "expected a topic or a component");
    bad(&[], "fault: needs <target>");
}

#[test]
fn faults_are_declared_listed_replaced_and_cleared() {
    let d = Dir::new();
    let domain = d.domain();
    assert_eq!(run(&Request::List, &domain).unwrap(), "no faults\n");
    let said = run(&add("/scan", Kind::Drop(0.3)), &domain).unwrap();
    assert!(said.starts_with("fault: /scan drop 30% (seed 1), until cleared"), "{said}");
    run(&add("/pilot", Kind::Slow(Duration::from_millis(5))), &domain).unwrap();
    // The same kind on the same target takes the place of the one before.
    run(&add("/scan", Kind::Drop(0.5)), &domain).unwrap();
    let list = run(&Request::List, &domain).unwrap();
    assert_eq!(list, "/pilot  slow 5ms (seed 1), until cleared\n/scan  drop 50% (seed 1), until cleared\n");
    run(&Request::Clear(Some("/scan".into())), &domain).unwrap();
    assert_eq!(run(&Request::List, &domain).unwrap(), "/pilot  slow 5ms (seed 1), until cleared\n");
    // For a while: listed with what it has left, and gone once over.
    run(
        &Request::Add {
            target: "/odom".into(),
            kind: Kind::Corrupt,
            lasting: Some(Duration::from_millis(200)),
            seed: 1,
        },
        &domain,
    )
    .unwrap();
    assert!(run(&Request::List, &domain).unwrap().contains("/odom  corrupt (seed 1), 0."), "a time left");
    std::thread::sleep(Duration::from_millis(250));
    assert!(!run(&Request::List, &domain).unwrap().contains("/odom"));
    assert_eq!(run(&Request::Clear(None), &domain).unwrap(), "no faults\n");
    assert_eq!(run(&Request::List, &domain).unwrap(), "no faults\n");
}

#[test]
fn a_sealed_domain_takes_faults_only_if_its_seal_says_so() {
    let d = Dir::new();
    let domain = d.domain();
    let mut seal = crom::sealed::Sealed::default();
    crom::sealed::seal(&domain, &seal, crom::sealed::ANY_MACHINE).unwrap();
    let e = run(&add("/scan", Kind::Corrupt), &domain).unwrap_err();
    assert!(e.contains("sealed without faults: allowed"), "{e}");
    assert!(run(&Request::ClockReset, &domain).unwrap_err().contains("sealed without faults"));
    seal.faults = true;
    crom::sealed::seal(&domain, &seal, crom::sealed::ANY_MACHINE).unwrap();
    assert!(run(&add("/scan", Kind::Corrupt), &domain).is_ok());
}

#[test]
fn the_time_starts_again_when_the_clock_is_free_and_not_when_it_is_held() {
    let d = Dir::new();
    let domain = d.domain();
    let epoch = || crom_shm::ClockReader::open(domain.shm_dir()).unwrap().state().epoch;
    let before = epoch();
    let said = run(&Request::ClockReset, &domain).unwrap();
    assert!(said.contains("started again"), "{said}");
    assert!(epoch() > before);
    // Held by a simulator: asked of it, not done here.
    let held =
        crom_shm::ClockWriter::claim(domain.shm_dir(), crom_shm::ClockSource::Simulation, 0, 1.0).unwrap().unwrap();
    let now = epoch();
    let e = run(&Request::ClockReset, &domain).unwrap_err();
    assert!(e.contains("is held by its source"), "{e}");
    assert_eq!(epoch(), now);
    drop(held);
}

#[test]
fn the_system_file_says_whether_its_components_take_faults() {
    let base = "system: s\nmachines:\n  m:\n    ssh: h\n    processes:\n      p:\n        run: x\n";
    assert!(!System::parse(base).unwrap().faults);
    assert!(System::parse(&format!("{base}faults: allowed\n")).unwrap().faults);
    let e = System::parse(&format!("{base}faults: yes\n")).unwrap_err().join("\n");
    assert!(e.contains("faults: 'yes' is not allowed"), "{e}");
    // The seal carries it, under its fingerprint; a seal without it keeps its fingerprint.
    let plain = crom::sealed::Sealed::default();
    let allowed = crom::sealed::Sealed { faults: true, ..plain.clone() };
    assert!(!plain.body().contains("faults"));
    assert!(allowed.body().contains("  faults: allowed\n"));
    assert_ne!(plain.fingerprint(), allowed.fingerprint());
    let back = crom::sealed::Sealed::parse(&allowed.text()).unwrap();
    assert!(back.faults);
    assert!(!crom::sealed::Sealed::parse(&plain.text()).unwrap().faults);
}

#[test]
fn crom_check_seals_what_the_system_says_of_faults() {
    let setup = crom_cli::check::Setup { faults: true, ..crom_cli::check::Setup::default() };
    assert!(crom_cli::check::seal_of(&setup).faults);
    assert!(!crom_cli::check::seal_of(&crom_cli::check::Setup::default()).faults);
}
