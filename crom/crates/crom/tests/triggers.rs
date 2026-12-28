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

//! Triggers of a sequence (D-144): a stage raises one in its step and the stages after it
//! that listen to it run in that same cycle, whatever their own rate; at most as often as
//! they say; and their next cycle by the clock moves a whole period away.

use crom::{Chain, Component, Domain, Error, Message, MessageError, Schedule, Sequence, State, Trigger};
use crom_idl::MemorySource;
use std::cell::{Cell, RefCell};
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const TEXT: &str = "test_msgs/msg/Text";

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-trigger-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut source = MemorySource::new();
        source.insert(TEXT, "string data");
        Component::builder(name).domain(self.domain()).interfaces(source).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

struct Text(String);

impl Message for Text {
    const TYPE: &'static str = TEXT;

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&(self.0.len() as u32 + 1).to_le_bytes());
        out.extend_from_slice(self.0.as_bytes());
        out.push(0);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let len = bytes.get(4..8).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
        match len.and_then(|l| bytes.get(8..8 + l.checked_sub(1)?)) {
            Some(text) => Ok(Text(String::from_utf8(text.to_vec()).map_err(|e| MessageError(e.to_string()))?)),
            None => Err(MessageError("truncated string".into())),
        }
    }
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

// A rate so slow that, after its first cycle, a stage never runs by the clock in a test.
const NEVER: Duration = Duration::from_secs(3600);

// The cycles of the sequence (counted by its first stage, which runs in all of them) in
// which the other stages ran.
#[derive(Clone, Default)]
struct Seen {
    cycle: Rc<Cell<u64>>,
    ran: Rc<RefCell<Vec<(&'static str, u64)>>>,
}

impl Seen {
    fn of(&self, who: &str) -> Vec<u64> {
        self.ran.borrow().iter().filter(|(name, _)| *name == who).map(|(_, cycle)| *cycle).collect()
    }
    fn note(&self, who: &'static str) {
        self.ran.borrow_mut().push((who, self.cycle.get()));
    }
}

// A sequence of `cycles` cycles every `period_ms`: "a" runs in every cycle and raises
// `trigger` in those of `raise_in`; "b" runs every `b_period` and on `trigger`, with
// `at_most` if given. The cycles in which b ran.
fn a_raises_b_listens(
    period_ms: u64,
    cycles: u64,
    raise_in: &[u64],
    b_period: Duration,
    at_most: Option<f64>,
) -> Vec<u64> {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let seen = Seen::default();
    let mut sequence = Sequence::new();
    let trigger = sequence.trigger("news");
    {
        let (seen, raiser, raise_in) = (seen.clone(), trigger.clone(), raise_in.to_vec());
        sequence
            .add(&a, (), move |ctx, ()| {
                seen.cycle.set(ctx.number());
                if raise_in.contains(&ctx.number()) {
                    raiser.raise()?;
                }
                Ok(())
            })
            .unwrap()
            .raises(&trigger);
    }
    {
        let seen = seen.clone();
        let setup = sequence
            .add(&b, (), move |_, ()| {
                seen.note("b");
                Ok(())
            })
            .unwrap();
        setup.every(b_period).on(&trigger);
        if let Some(hz) = at_most {
            setup.at_most(hz);
        }
    }
    // In real time where permitted: a rate of its own and at_most follow the instants of the
    // clock, which only a real-time sequence keeps (16.18, the rule of time).
    let report = sequence.run(every(period_ms).max_cycles(cycles).realtime(crom::Realtime::IfPermitted)).unwrap();
    assert_eq!(report.whole.steps, cycles);
    assert_eq!(report.stages[1].1.steps as usize, seen.of("b").len());
    seen.of("b")
}

// Whether this machine lets a thread run real time.
fn realtime() -> bool {
    std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap()
}

// The cycles a stage ran by a clock of its own or at most so often: `expected` where real time
// keeps the instants of the clock; elsewhere a skipped period moves them, and only what holds
// on any load is asserted (the first cycle, in order, none twice).
fn on_the_clock(ran: &[u64], expected: &[u64]) {
    if realtime() {
        assert_eq!(ran, expected);
    } else {
        assert!(ran.first() == expected.first() && ran.windows(2).all(|w| w[0] < w[1]), "{ran:?}");
    }
}

#[test]
fn a_stage_with_its_own_rate_loses_no_cycle_to_the_work_between_cycles() {
    // More than a second: the work between cycles that is done every second whatever the
    // time left falls in a cycle of b, and b still runs in every second cycle.
    let ran = a_raises_b_listens(10, 150, &[], Duration::from_millis(20), None);
    let every_second: Vec<u64> = (0..75).map(|k| 1 + 2 * k).collect();
    on_the_clock(&ran, &every_second);
}

#[test]
fn a_stage_that_runs_in_every_cycle_may_listen_to_a_trigger_and_nothing_changes() {
    // No rate of its own, or the rate of its sequence: once per cycle, raised or not.
    let all: Vec<u64> = (1..=40).collect();
    assert_eq!(a_raises_b_listens(5, 40, &[3, 4, 5, 20], Duration::from_millis(5), None), all);
    assert_eq!(a_raises_b_listens(5, 40, &[], Duration::from_millis(5), None), all);
    assert_eq!(a_raises_b_listens(5, 40, &all, Duration::from_millis(5), None), all);
}

#[test]
fn a_cycle_run_for_a_trigger_is_one_however_long_the_sequence_runs() {
    // Raised in every cycle for more than a second: one cycle of b, and one mark, in each.
    let all: Vec<u64> = (1..=150).collect();
    assert_eq!(a_raises_b_listens(10, 150, &all, NEVER, None), all);
}

#[test]
fn a_stage_runs_in_the_very_cycle_a_stage_before_it_raises_its_trigger() {
    // By the clock b runs once (its first cycle) and never again in this test: every other
    // cycle of it is one in which a raised the trigger, and no other.
    let ran = a_raises_b_listens(2, 30, &[5, 11, 12, 20], NEVER, None);
    assert_eq!(ran, [1, 5, 11, 12, 20]);
}

#[test]
fn a_trigger_declared_twice_is_one() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let mut sequence = Sequence::new();
    let news = sequence.trigger("news");
    let raiser = news.clone();
    sequence.add(&a, (), move |_, ()| raiser.raise()).unwrap().raises(&news).raises(&news);
    sequence.add(&b, (), |_, ()| Ok(())).unwrap().every(NEVER).on(&news).on(&news);
    let report = sequence.run(every(1).max_cycles(10)).unwrap();
    assert_eq!(report.stages[1].1.steps, 10, "once in each cycle");
}

#[test]
fn nothing_raised_nothing_runs_but_by_the_clock() {
    assert_eq!(a_raises_b_listens(2, 30, &[], NEVER, None), [1]);
}

#[test]
fn a_trigger_raised_in_every_cycle_runs_the_stage_in_every_cycle() {
    let all: Vec<u64> = (1..=20).collect();
    assert_eq!(a_raises_b_listens(2, 20, &all, NEVER, None), all);
}

#[test]
fn a_trigger_and_the_clock_in_the_same_cycle_are_one_cycle_and_the_clock_keeps_its_place() {
    // b every 4 cycles of the sequence: 1, 5, 9, 13... Raised in 5, when it runs anyway.
    let ran = a_raises_b_listens(10, 14, &[5], Duration::from_millis(40), None);
    on_the_clock(&ran, &[1, 5, 9, 13]);
}

#[test]
fn a_cycle_run_for_a_trigger_puts_the_next_one_by_the_clock_a_whole_period_away() {
    // b every 4 cycles: 1, 5, 9... Raised in 3: it runs then, and next in 7, not in 5.
    let ran = a_raises_b_listens(10, 16, &[3], Duration::from_millis(40), None);
    on_the_clock(&ran, &[1, 3, 7, 11, 15]);
}

#[test]
fn a_stage_runs_at_most_as_often_as_it_says_however_often_its_trigger_is_raised() {
    // Raised in every cycle from the second, b at most every 4 cycles (25 Hz at 10 ms).
    let raised: Vec<u64> = (2..=20).collect();
    let ran = a_raises_b_listens(10, 22, &raised, NEVER, Some(25.0));
    // The one raised in 20 waited: served in 21, though nothing was raised then.
    on_the_clock(&ran, &[1, 5, 9, 13, 17, 21]);
}

#[test]
fn a_trigger_that_came_too_soon_is_served_in_the_first_cycle_it_may() {
    // Raised only in 2, too soon after the cycle of 1: it waits until 5, and is one.
    let ran = a_raises_b_listens(10, 12, &[2, 3], NEVER, Some(25.0));
    on_the_clock(&ran, &[1, 5]);
}

#[test]
fn a_trigger_that_comes_late_enough_does_not_wait() {
    let ran = a_raises_b_listens(10, 14, &[5, 7, 11], NEVER, Some(25.0));
    // 5 is four cycles after 1; 7 is too soon after 5 and waits until 9; 11 too soon after
    // 9 and waits until 13.
    on_the_clock(&ran, &[1, 5, 9, 13]);
}

#[test]
fn at_most_does_not_slow_the_cycles_by_the_clock() {
    // b every 4 cycles by the clock, at most every 2: nothing raised, its rate is its own.
    let ran = a_raises_b_listens(10, 14, &[], Duration::from_millis(40), Some(50.0));
    on_the_clock(&ran, &[1, 5, 9, 13]);
    // Raised right after a cycle by the clock: it waits its two cycles, and the clock then
    // counts from there.
    let ran = a_raises_b_listens(10, 14, &[6], Duration::from_millis(40), Some(50.0));
    on_the_clock(&ran, &[1, 5, 7, 11]);
}

#[test]
fn a_periodic_cycle_of_a_stage_raises_nothing_by_itself() {
    // b runs by its own rate, and declares a trigger it never raises: c, which listens to
    // it, only runs its first cycle.
    let t = TestDomain::new();
    let (a, b, c) = (t.component("a"), t.component("b"), t.component("c"));
    let seen = Seen::default();
    let mut sequence = Sequence::new();
    let pose = sequence.trigger("pose");
    {
        let seen = seen.clone();
        sequence
            .add(&a, (), move |ctx, ()| {
                seen.cycle.set(ctx.number());
                Ok(())
            })
            .unwrap();
    }
    {
        let seen = seen.clone();
        sequence
            .add(&b, (), move |_, ()| {
                seen.note("b");
                Ok(())
            })
            .unwrap()
            .every(Duration::from_millis(4))
            .raises(&pose);
    }
    {
        let seen = seen.clone();
        sequence
            .add(&c, (), move |_, ()| {
                seen.note("c");
                Ok(())
            })
            .unwrap()
            .every(NEVER)
            .on(&pose);
    }
    sequence.run(every(2).max_cycles(20)).unwrap();
    assert!(seen.of("b").len() >= 8, "b ran by its rate: {:?}", seen.of("b"));
    assert_eq!(seen.of("c"), [1]);
}

#[test]
fn a_stage_that_runs_for_a_trigger_can_raise_another_for_the_stages_after_it() {
    // What EasyNav does: the sensors raise "news"; the localizer runs on it and raises
    // "pose" whenever it runs, by its rate too; the controller runs on both.
    let t = TestDomain::new();
    let (sensors, localizer, controller) =
        (t.component("sensors"), t.component("localizer"), t.component("controller"));
    let seen = Seen::default();
    let mut sequence = Sequence::new();
    let news = sequence.trigger("news");
    let pose = sequence.trigger("pose");
    {
        let (seen, news_raiser) = (seen.clone(), news.clone());
        sequence
            .add(&sensors, (), move |ctx, ()| {
                seen.cycle.set(ctx.number());
                if [4, 5].contains(&ctx.number()) {
                    news_raiser.raise()?;
                }
                Ok(())
            })
            .unwrap()
            .raises(&news);
    }
    {
        let (seen, pose_raiser) = (seen.clone(), pose.clone());
        sequence
            .add(&localizer, (), move |_, ()| {
                seen.note("localizer");
                pose_raiser.raise()
            })
            .unwrap()
            .every(Duration::from_millis(60))
            .on(&news)
            .raises(&pose);
    }
    {
        let seen = seen.clone();
        sequence
            .add(&controller, (), move |_, ()| {
                seen.note("controller");
                Ok(())
            })
            .unwrap()
            .every(NEVER)
            .on(&news)
            .on(&pose);
    }
    sequence.run(every(10).max_cycles(14).realtime(crom::Realtime::IfPermitted)).unwrap();
    // The localizer: its first cycle, the two with news, and by its clock six cycles after
    // the last one it ran for a trigger.
    on_the_clock(&seen.of("localizer"), &[1, 4, 5, 11]);
    // The controller, whenever the localizer ran: in 11 nobody had news but the localizer.
    assert_eq!(seen.of("controller"), seen.of("localizer"));
    // In each of those cycles the localizer ran first.
    let order: Vec<&str> = seen.ran.borrow().iter().map(|(name, _)| *name).collect();
    assert_eq!(order, ["localizer", "controller"].repeat(4));
}

#[test]
fn a_trigger_is_raised_only_in_the_step_of_a_stage_that_declared_it() {
    let t = TestDomain::new();
    let (a, b, c) = (t.component("a"), t.component("b"), t.component("c"));
    let seen = Seen::default();
    let mut sequence = Sequence::new();
    let trigger = sequence.trigger("news");
    // Before anything runs.
    assert!(matches!(trigger.raise(), Err(Error::Cycle { .. })));
    assert!(!trigger.raised());
    let refused = Rc::new(Cell::new(0u32));
    {
        // A stage that did not declare it: refused, and nothing is raised.
        let (seen, raiser, refused) = (seen.clone(), trigger.clone(), refused.clone());
        sequence
            .add(&a, (), move |ctx, ()| {
                seen.cycle.set(ctx.number());
                if matches!(raiser.raise(), Err(Error::Cycle { .. })) && !raiser.raised() {
                    refused.set(refused.get() + 1);
                }
                Ok(())
            })
            .unwrap();
    }
    {
        // One that did, but raises nothing in these cycles.
        sequence.add(&b, (), |_, ()| Ok(())).unwrap().raises(&trigger);
    }
    {
        let seen = seen.clone();
        sequence
            .add(&c, (), move |_, ()| {
                seen.note("c");
                Ok(())
            })
            .unwrap()
            .every(NEVER)
            .on(&trigger);
    }
    sequence.run(every(2).max_cycles(10)).unwrap();
    assert_eq!(refused.get(), 10);
    assert_eq!(seen.of("c"), [1]);
    // After the run.
    assert!(matches!(trigger.raise(), Err(Error::Cycle { .. })));
    assert_eq!(trigger.name(), "news");
}

#[test]
fn a_trigger_lasts_the_cycle_it_is_raised_in() {
    // Raised by the last stage, after the one that listens (another one raises it before,
    // or the sequence would not start): it is not there in the next cycle.
    let t = TestDomain::new();
    let (a, b, late) = (t.component("a"), t.component("b"), t.component("late"));
    let seen = Seen::default();
    let mut sequence = Sequence::new();
    let trigger = sequence.trigger("news");
    {
        let seen = seen.clone();
        sequence
            .add(&a, (), move |ctx, ()| {
                seen.cycle.set(ctx.number());
                Ok(())
            })
            .unwrap()
            .raises(&trigger);
    }
    {
        let seen = seen.clone();
        sequence
            .add(&b, (), move |_, ()| {
                seen.note("b");
                Ok(())
            })
            .unwrap()
            .every(NEVER)
            .on(&trigger);
    }
    {
        let raiser = trigger.clone();
        sequence.add(&late, (), move |_, ()| raiser.raise()).unwrap().raises(&trigger);
    }
    sequence.run(every(2).max_cycles(10)).unwrap();
    assert_eq!(seen.of("b"), [1]);
}

#[test]
fn a_stage_that_is_not_active_does_not_run_for_a_trigger() {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let seen = Seen::default();
    let mut sequence = Sequence::new();
    let trigger = sequence.trigger("news");
    {
        let (seen, raiser) = (seen.clone(), trigger.clone());
        sequence
            .add(&a, (), move |ctx, ()| {
                seen.cycle.set(ctx.number());
                raiser.raise()
            })
            .unwrap()
            .raises(&trigger);
    }
    {
        let seen = seen.clone();
        sequence
            .add(&b, (), move |_, ()| {
                seen.note("b");
                Ok(())
            })
            .unwrap()
            .every(NEVER)
            .on(&trigger)
            .start_in(State::Inactive);
    }
    let report = sequence.run(every(2).max_cycles(10)).unwrap();
    assert!(seen.of("b").is_empty());
    assert_eq!(report.stages[1].1.steps, 0);
}

#[test]
fn a_stage_held_by_a_contract_is_held_when_triggered_too() {
    // Its input has a contract nobody fulfils: a trigger does not make its step run.
    let t = TestDomain::new();
    let (a, mut b) = (t.component("a"), t.component("b"));
    let mut input = b.connect_in::<Text>("/never_written").unwrap();
    input.set_max_age(Some(Duration::from_millis(50)));
    let seen = Seen::default();
    let mut sequence = Sequence::new();
    let trigger = sequence.trigger("news");
    {
        let (seen, raiser) = (seen.clone(), trigger.clone());
        sequence
            .add(&a, (), move |ctx, ()| {
                seen.cycle.set(ctx.number());
                raiser.raise()
            })
            .unwrap()
            .raises(&trigger);
    }
    {
        let seen = seen.clone();
        sequence
            .add(&b, &mut input, move |_, _| {
                seen.note("b");
                Ok(())
            })
            .unwrap()
            .every(NEVER)
            .on(&trigger);
    }
    let report = sequence.run(every(2).max_cycles(10)).unwrap();
    assert!(seen.of("b").is_empty());
    assert_eq!((report.stages[1].1.steps, report.stages[1].1.held), (0, 10), "held in each cycle it was asked to run");
}

// What a sequence with triggers that cannot work says, without running anything.
fn refusal(
    build: impl for<'a> FnOnce(&mut Sequence<'a>, &'a Component<MemorySource>, &'a Component<MemorySource>),
) -> String {
    let t = TestDomain::new();
    let (a, b) = (t.component("a"), t.component("b"));
    let mut sequence = Sequence::new();
    build(&mut sequence, &a, &b);
    match sequence.run(every(2).max_cycles(3)) {
        Err(Error::Cycle { name, reason }) => format!("{name}: {reason}"),
        other => panic!("it ran: {other:?}"),
    }
}

#[test]
fn what_cannot_work_is_said_before_anything_runs() {
    // Listening to a trigger no stage before it raises.
    let said = refusal(|s, a, b| {
        let t = s.trigger("news");
        s.add(a, (), |_, ()| Ok(())).unwrap().every(NEVER).on(&t);
        s.add(b, (), |_, ()| Ok(())).unwrap().raises(&t);
    });
    assert_eq!(said, "/a: it runs on the trigger 'news', which no stage before it raises");
    // A stage cannot run on what it raises itself.
    let said = refusal(|s, a, _| {
        let t = s.trigger("news");
        s.add(a, (), |_, ()| Ok(())).unwrap().every(NEVER).on(&t).raises(&t);
    });
    assert_eq!(said, "/a: it runs on the trigger 'news', which no stage before it raises");
    // A trigger nobody raises, or nobody runs on.
    let said = refusal(|s, a, _| {
        s.trigger("orphan");
        s.add(a, (), |_, ()| Ok(())).unwrap();
    });
    assert_eq!(said, "orphan: a trigger no stage raises");
    let said = refusal(|s, a, _| {
        let t = s.trigger("unheard");
        s.add(a, (), |_, ()| Ok(())).unwrap().raises(&t);
    });
    assert_eq!(said, "unheard: a trigger no stage runs on");
    // at_most with nothing to limit, slower than its own rate, faster than the sequence.
    let said = refusal(|s, a, _| {
        s.add(a, (), |_, ()| Ok(())).unwrap().every(NEVER).at_most(10.0);
    });
    assert_eq!(said, "/a: at_most without a trigger to run on");
    let said = refusal(|s, a, b| {
        let t = s.trigger("news");
        s.add(a, (), |_, ()| Ok(())).unwrap().raises(&t);
        s.add(b, (), |_, ()| Ok(())).unwrap().hz(50.0).on(&t).at_most(10.0);
    });
    assert!(said.starts_with("/b: at_most is less often than its own rate"), "{said}");
    let said = refusal(|s, a, b| {
        let t = s.trigger("news");
        s.add(a, (), |_, ()| Ok(())).unwrap().raises(&t);
        s.add(b, (), |_, ()| Ok(())).unwrap().hz(50.0).on(&t).at_most(1000.0);
    });
    assert!(said.starts_with("/b: at_most is more often than its sequence"), "{said}");
    // What is no rate at all.
    for wrong in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let said = refusal(|s, a, b| {
            let t = s.trigger("news");
            s.add(a, (), |_, ()| Ok(())).unwrap().raises(&t);
            s.add(b, (), |_, ()| Ok(())).unwrap().hz(50.0).on(&t).at_most(wrong);
        });
        assert!(said.ends_with("is not a rate for at_most"), "{wrong}: {said}");
    }
}

#[test]
fn a_trigger_of_another_sequence_is_refused() {
    let mut other = Sequence::new();
    let foreign = other.trigger("theirs");
    let said = refusal(|s, a, b| {
        let own = s.trigger("ours");
        s.add(a, (), |_, ()| Ok(())).unwrap().raises(&own).raises(&foreign);
        s.add(b, (), |_, ()| Ok(())).unwrap().every(NEVER).on(&own);
    });
    assert_eq!(said, "/a: the trigger 'theirs' is not of this sequence");
    let said = refusal(|s, a, b| {
        let own = s.trigger("ours");
        s.add(a, (), |_, ()| Ok(())).unwrap().raises(&own);
        s.add(b, (), |_, ()| Ok(())).unwrap().every(NEVER).on(&own).on(&foreign);
    });
    assert_eq!(said, "/b: the trigger 'theirs' is not of this sequence");
}

#[test]
fn copies_are_the_same_trigger_and_two_with_a_name_are_not() {
    let mut sequence = Sequence::new();
    let one = sequence.trigger("news");
    let two = sequence.trigger("news");
    assert!(one.same(&one.clone()));
    assert!(!one.same(&two));
}

#[test]
fn the_cycles_run_for_a_trigger_and_those_that_waited_are_marked_in_the_trace() {
    let t = TestDomain::new();
    let (a, b, reader) = (t.component("a"), t.component("b"), t.component("reader"));
    let trace_dir = t.domain().trace_dir();
    let marks: RefCell<Vec<String>> = RefCell::new(Vec::new());
    let mut sequence = Sequence::new();
    let trigger = sequence.trigger("news");
    {
        let raiser = trigger.clone();
        sequence
            .add(&a, (), move |ctx, ()| if (2..=9).contains(&ctx.number()) { raiser.raise() } else { Ok(()) })
            .unwrap()
            .raises(&trigger);
    }
    sequence.add(&b, (), |_, ()| Ok(())).unwrap().every(NEVER).on(&trigger).at_most(25.0);
    sequence
        .add(&reader, (), |ctx, ()| {
            if ctx.number() == 12 {
                for (_, mut found) in crom_shm::scan_traces(&trace_dir).unwrap() {
                    if found.owner() == "/b" {
                        found.read(|s| marks.borrow_mut().push(s.name.to_string()));
                    }
                }
            }
            Ok(())
        })
        .unwrap();
    sequence.run(every(10).max_cycles(12).realtime(crom::Realtime::IfPermitted)).unwrap();
    let marks = marks.borrow();
    let count = |name: &str| marks.iter().filter(|m| *m == name).count();
    // b ran in 1 (clock), 5 and 9 (triggers that waited); it waited twice: from 2 and from 6.
    // Elsewhere a skipped period moves at_most: every run but the first was for the trigger.
    let counts = (count("step"), count("triggered"), count("deferred"));
    assert!(if realtime() { counts == (3, 2, 2) } else { counts.0 == counts.1 + 1 }, "{marks:?}");
}

#[test]
fn a_chain_of_a_run_has_triggers_as_a_sequence_does() {
    // In its own thread, with the life cycle of a run: the same rules.
    let t = TestDomain::new();
    let system = t.component("system");
    let (a, b) = (t.component("a"), t.component("b"));
    let cycle = Arc::new(AtomicU64::new(0));
    let ran = Arc::new(Mutex::new(Vec::new()));
    let mut fast = Chain::new("fast", every(2));
    let trigger: Trigger = fast.trigger("news");
    {
        let (cycle, raiser) = (cycle.clone(), trigger.clone());
        fast.add(&a, (), move |ctx, ()| {
            cycle.store(ctx.number(), Ordering::SeqCst);
            if ctx.number() % 5 == 0 {
                raiser.raise()?;
            }
            if ctx.number() >= 30 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .raises(&trigger);
    }
    {
        let (cycle, ran) = (cycle.clone(), ran.clone());
        fast.add(&b, (), move |_, ()| {
            ran.lock().unwrap().push(cycle.load(Ordering::SeqCst));
            Ok(())
        })
        .unwrap()
        .every(NEVER)
        .on(&trigger);
    }
    // From another thread, while it runs or not: refused.
    assert!(trigger.raise().is_err());
    crom::run(&[&system], vec![], vec![fast]).unwrap();
    assert_eq!(*ran.lock().unwrap(), [1, 5, 10, 15, 20, 25, 30]);
}
