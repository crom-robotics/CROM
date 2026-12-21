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

//! Every interleaving of a request to a component through its status page (D-108): the
//! requester posts it and, out of time, withdraws it; the component takes it and answers.
//! Whatever the order, a withdrawn request is never done, a taken one is answered with
//! its own result, and the requester ends knowing which of the two it was.

#![cfg(loom)]

use crom_shm_verify::request::{answer, complete, next, post, take, withdraw, AtomicU64, Withdrawn};
use loom::sync::Arc;
use loom::thread;

struct Page {
    state: AtomicU64,
    code: AtomicU64,
    result: AtomicU64,
}

fn page() -> Arc<Page> {
    Arc::new(Page { state: AtomicU64::new(0), code: AtomicU64::new(0), result: AtomicU64::new(0) })
}

// What the requester ended with.
#[derive(Debug, PartialEq, Eq)]
enum Ended {
    Answered(u64),
    Withdrawn,
    UnderWay,
}

// The requester: posts `code`, looks once for the answer, then gives up.
fn ask(p: &Page, code: u64) -> (u64, Ended) {
    let number = next(&p.state).expect("nothing under way");
    post(&p.state, &p.code, number, code);
    if let Some(result) = answer(&p.state, &p.result, number) {
        return (number, Ended::Answered(result));
    }
    let ended = match withdraw(&p.state, &p.result, number) {
        Withdrawn::Yes => Ended::Withdrawn,
        Withdrawn::Taken => Ended::UnderWay,
        Withdrawn::Answered(result) => Ended::Answered(result),
    };
    (number, ended)
}

// The component: looks once between two cycles; what it takes it answers (code + 100).
fn serve(p: &Page) -> Option<u64> {
    let (number, code) = take(&p.state, &p.code)?;
    complete(&p.state, &p.result, number, code + 100);
    Some(code)
}

// Verifies SR-19.
#[test]
fn a_withdrawn_request_is_never_done_and_a_taken_one_is_answered() {
    loom::model(|| {
        let p = page();
        let component = {
            let p = p.clone();
            thread::spawn(move || serve(&p))
        };
        let (number, ended) = ask(&p, 7);
        let done = component.join().unwrap();
        match ended {
            Ended::Withdrawn => assert_eq!(done, None, "withdrawn and done"),
            Ended::Answered(result) => {
                assert_eq!(done, Some(7));
                assert_eq!(result, 107, "the answer of another request");
            }
            Ended::UnderWay => {
                assert_eq!(done, Some(7));
                // Its end is seen once the component answered.
                assert_eq!(answer(&p.state, &p.result, number), Some(107));
            }
        }
        // Whatever happened, a next request may be posted now.
        assert_eq!(next(&p.state), Some(number + 1));
    });
}

// Verifies SR-19.
#[test]
fn a_second_request_never_goes_over_one_under_way() {
    loom::model(|| {
        let p = page();
        let component = {
            let p = p.clone();
            thread::spawn(move || {
                let first = serve(&p);
                let second = serve(&p);
                (first, second)
            })
        };
        let (number, ended) = ask(&p, 1);
        // A second requester comes only once the first one may be followed: never over one
        // being done (it would be lost).
        let second = if next(&p.state).is_some() { Some(ask(&p, 2)) } else { None };
        let (first_done, second_done) = component.join().unwrap();
        let done: Vec<u64> = [first_done, second_done].into_iter().flatten().collect();
        // Nothing was done twice, and nothing but what was asked.
        assert!(done.iter().all(|d| *d == 1 || *d == 2), "{done:?}");
        assert!(!(done.len() == 2 && done[0] == done[1]), "done twice: {done:?}");
        let check = |code: u64, ended: &Ended| match ended {
            Ended::Withdrawn => assert!(!done.contains(&code), "{code} withdrawn and done"),
            Ended::Answered(r) => {
                assert!(done.contains(&code));
                assert_eq!(*r, code + 100, "the answer of another request");
            }
            Ended::UnderWay => assert!(done.contains(&code), "{code} under way and never done"),
        };
        check(1, &ended);
        if let Some((n2, e2)) = &second {
            assert_eq!(*n2, number + 1);
            check(2, e2);
        }
    });
}
