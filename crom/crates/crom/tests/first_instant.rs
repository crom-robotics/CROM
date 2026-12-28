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

//! The cycles of a chain begin when its components are at work (D-183). Found by EasyNav's
//! SafetyModuleTest under load: the whole of a chain of a run counted a step in a cycle in
//! which its only stage, of the same rate, rested (its component was not active yet: the
//! driver of the run takes it there in another thread), and max_cycles ended the chain a
//! cycle early.

use crom::{Chain, Component, Domain, Schedule};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

fn component(dir: &PathBuf) -> Component<MemorySource> {
    Component::builder("looper")
        .domain(Domain::with_dir(7, dir).unwrap())
        .interfaces(MemorySource::new())
        .build()
        .unwrap()
}

// Verifies SR-27.
#[test]
fn the_steps_of_a_chain_are_the_cycles_its_stage_ran() {
    static N: AtomicU32 = AtomicU32::new(0);
    let mut disagree = Vec::new();
    // A short period: the chain's first cycle often comes before the activation.
    let rounds: u32 = std::env::var("CROM_TEST_ROUNDS").ok().and_then(|r| r.parse().ok()).unwrap_or(300);
    for round in 0..rounds {
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-e100-repro-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        let c = component(&dir);
        let ran = Arc::new(AtomicU64::new(0));
        let schedule = Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(5);
        let mut chain = Chain::new("rt", schedule);
        {
            let ran = ran.clone();
            chain
                .add(&c, (), move |_, _: &mut ()| {
                    ran.fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap()
                .cycle("work");
        }
        let reports = crom::run(&[&c], vec![], vec![chain]).unwrap();
        let report = &reports.chains[0];
        let (whole, stage, ran) = (report.whole.steps, report.stages[0].1.steps, ran.load(Ordering::SeqCst));
        if whole != ran || stage != ran {
            disagree.push(format!("round {round}: whole {whole}, stage {stage}, ran {ran}"));
        }
        drop(c);
        let _ = std::fs::remove_dir_all(&dir);
    }
    assert!(disagree.is_empty(), "{} of {rounds}: {disagree:?}", disagree.len());
}

// A chain of two components, one of which starts inactive: it begins with the other, whose
// steps are its cycles; the inactive one sits out.
// Verifies SR-27.
#[test]
fn a_chain_begins_with_the_first_of_its_components_at_work() {
    static N: AtomicU32 = AtomicU32::new(0);
    for _ in 0..50 {
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-first-two-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        let domain = Domain::with_dir(7, &dir).unwrap();
        let a = Component::builder("working").domain(domain.clone()).interfaces(MemorySource::new()).build().unwrap();
        let b = Component::builder("waiting").domain(domain).interfaces(MemorySource::new()).build().unwrap();
        b.start_in(crom::State::Inactive);
        let (ran_a, ran_b) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
        let mut chain =
            Chain::new("pair", Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(5));
        for (c, ran, cycle) in [(&a, ran_a.clone(), "a"), (&b, ran_b.clone(), "b")] {
            chain
                .add(c, (), move |_, _: &mut ()| {
                    ran.fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap()
                .cycle(cycle);
        }
        let reports = crom::run(&[&a, &b], vec![], vec![chain]).unwrap();
        let whole = reports.chains[0].whole.steps;
        assert_eq!((whole, ran_a.load(Ordering::SeqCst), ran_b.load(Ordering::SeqCst)), (5, 5, 0));
        drop((a, b));
        let _ = std::fs::remove_dir_all(&dir);
    }
}

// A chain whose only component starts inactive, or unconfigured: it begins once its component
// is where it starts (at once for one that starts unconfigured), and its stage sits out.
// Verifies SR-27.
#[test]
fn a_chain_of_a_component_that_starts_inactive_or_unconfigured_begins_and_its_stage_sits_out() {
    static N: AtomicU32 = AtomicU32::new(0);
    for start in [crom::State::Inactive, crom::State::Unconfigured] {
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-first-start-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        let c = component(&dir);
        c.start_in(start);
        let ran = Arc::new(AtomicU64::new(0));
        let mut chain = Chain::new("rt", Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(5));
        {
            let ran = ran.clone();
            chain
                .add(&c, (), move |_, _: &mut ()| {
                    ran.fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap()
                .cycle("work");
        }
        let reports = crom::run(&[&c], vec![], vec![chain]).unwrap();
        assert_eq!((reports.chains[0].whole.steps, ran.load(Ordering::SeqCst)), (5, 0), "{start:?}");
        drop(c);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
