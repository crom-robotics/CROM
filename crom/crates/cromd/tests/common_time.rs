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

//! One time for the machines of a domain (D-27): what the answers of the reference say,
//! how the clock is brought to it, and who the reference is.

use cromd::common_time::{
    decode_answer, encode_answer, follows, reference, steer, Estimator, Exchange, Peer, Steer, DRIFT_SPAN_NS, FIRST,
    MAX_DELAY_NS, MAX_DRIFT, MAX_SLEW, STEP_NS,
};

const S: i64 = 1_000_000_000;
const MS: i64 = 1_000_000;
// The reference's clock: this machine's monotonic clock plus this, drifting.
const OFFSET: i64 = 1_796_000_000 * S;

// An exchange at monotonic `t` with a reference whose clock drifts at `drift`, the
// question taking `out` and the answer `back`.
fn exchange(t: i64, drift: f64, out: i64, back: i64) -> Exchange {
    let reference = |mono: i64| OFFSET + mono + (mono as f64 * drift) as i64;
    let received = reference(t + out);
    let answered = received + 50_000;
    Exchange { asked_mono: t as u64, received, answered, arrived_mono: (t + out + 50_000 + back) as u64 }
}

#[test]
fn the_shortest_answers_are_believed() {
    let mut e = Estimator::default();
    assert!(e.estimate().is_none());
    // Delays from 1 to 30 ms, one way slower than the other: the best one says the truth
    // within half its delay.
    for i in 0..20 {
        let slow = (i * 7 % 30) * MS;
        assert!(e.add(exchange(10 * S + i * S, 0.0, MS + slow, MS + slow / 3)));
    }
    let est = e.estimate().unwrap();
    let truth = OFFSET + 30 * S;
    let at = est.at(30 * S as u64);
    assert!((at - truth).abs() <= est.uncertainty_ns, "{} ns off, ±{}", at - truth, est.uncertainty_ns);
    assert!(est.uncertainty_ns <= 2 * MS, "the best of the last ones: ±{}", est.uncertainty_ns);
    assert_eq!(est.drift, 0.0);
}

#[test]
fn how_fast_the_clocks_drift() {
    let mut e = Estimator::default();
    let drift = 80e-6;
    // Not far enough apart yet: no drift.
    for i in 0..10 {
        e.add(exchange(i * S, drift, MS, MS));
    }
    assert_eq!(e.estimate().unwrap().drift, 0.0);
    for i in 10..40 {
        e.add(exchange(i * S, drift, MS, MS));
    }
    let est = e.estimate().unwrap();
    assert!((est.drift - drift).abs() < 2e-6, "{}", est.drift);
    // Ten seconds later it is still right.
    let truth = OFFSET + 49 * S + (49.0 * S as f64 * drift) as i64;
    assert!((est.at(49 * S as u64) - truth).abs() < 100_000, "{}", est.at(49 * S as u64) - truth);
    assert!(DRIFT_SPAN_NS >= 10 * S as u64);
    // A drift no clock has is a measurement gone wrong: it is held to what can be.
    let mut wild = Estimator::default();
    for i in 0..40 {
        wild.add(exchange(i * S, 0.01, MS, MS));
    }
    assert_eq!(wild.estimate().unwrap().drift, MAX_DRIFT);
}

// One answer alone may have waited long (a loaded machine): nothing is believed before
// FIRST, and then the shortest of them, even when the long one came first (D-117).
#[test]
fn nothing_is_believed_before_the_first_answers() {
    let mut e = Estimator::default();
    assert!(e.add(exchange(S, 0.0, 35 * MS, 2 * MS)));
    for i in 1..FIRST as i64 {
        assert!(e.estimate().is_none() && !e.knows_enough(), "{i} answers");
        assert!(e.add(exchange(S + i * 50 * MS, 0.0, 500_000, 500_000)));
    }
    assert!(e.knows_enough());
    let est = e.estimate().unwrap();
    let at = 2 * S as u64;
    let truth = OFFSET + 2 * S;
    assert!((est.at(at) - truth).abs() <= MS, "{} ns off", est.at(at) - truth);
    assert!(est.uncertainty_ns <= MS, "±{}", est.uncertainty_ns);
    e.clear();
    assert!(!e.knows_enough() && e.estimate().is_none());
}

// A clock is set at once only for what the last answers all say, not for one gone wrong.
#[test]
fn a_jump_is_made_only_when_the_last_answers_agree() {
    let showing = |mono: i64| OFFSET + mono;
    let mut e = Estimator::default();
    for i in 0..FIRST as i64 - 1 {
        e.add(exchange(i * S, 0.0, MS, MS));
    }
    let mono = 10 * S;
    assert!(!e.confirms(mono as u64, showing(mono) - 3 * S, STEP_NS), "not enough answers");
    e.add(exchange(3 * S, 0.0, MS, MS));
    // All say the clock is 3 s behind, or 3 s ahead.
    assert!(e.confirms(mono as u64, showing(mono) - 3 * S, STEP_NS));
    assert!(e.confirms(mono as u64, showing(mono) + 3 * S, STEP_NS));
    // Close: no jump.
    assert!(!e.confirms(mono as u64, showing(mono) - 30 * MS, STEP_NS));
    // One recent answer of a reference 3 s away, three that agree with the clock: no jump.
    let mut odd = Estimator::default();
    for i in 0..FIRST as i64 - 1 {
        odd.add(exchange(i * S, 0.0, MS, MS));
    }
    let far = exchange(3 * S, 0.0, MS, MS);
    odd.add(Exchange { received: far.received + 3 * S, answered: far.answered + 3 * S, ..far });
    assert!(!odd.confirms(mono as u64, showing(mono), STEP_NS));
}

#[test]
fn answers_that_make_no_sense_are_let_go() {
    let mut e = Estimator::default();
    let good = exchange(S, 0.0, MS, MS);
    assert!(!e.add(Exchange { arrived_mono: good.asked_mono - 1, ..good }), "back in time");
    assert!(!e.add(Exchange { answered: good.received - 1, ..good }), "answered before received");
    assert!(!e.add(exchange(S, 0.0, MAX_DELAY_NS, MS)), "too long");
    // Answered there in longer than the whole exchange here: a negative delay.
    assert!(!e.add(Exchange { answered: good.received + 10 * S, ..good }));
    assert!(e.estimate().is_none());
    assert!(e.add(good));
    e.clear();
    assert!(e.estimate().is_none());
}

#[test]
fn the_clock_is_brought_to_the_reference_without_jumping() {
    // Behind by 30 ms: a bit faster, from where it is.
    match steer(1_000 * S, 1_000 * S + 30 * MS, 0.0) {
        Steer::Pace { base, pace } => {
            assert_eq!(base, 1_000 * S, "it never jumps");
            assert!((pace - 1.003).abs() < 1e-9, "{pace}");
        }
        other => panic!("{other:?}"),
    }
    // Ahead by 400 ms: slower, never more than allowed, never backwards.
    match steer(1_000 * S, 1_000 * S - 400 * MS, 20e-6) {
        Steer::Pace { pace, .. } => assert!((pace - (1.0 + 20e-6 - MAX_SLEW)).abs() < 1e-12 && pace > 0.0),
        other => panic!("{other:?}"),
    }
    // In agreement: the pace of the reference.
    assert_eq!(steer(5 * S, 5 * S, 30e-6), Steer::Pace { base: 5 * S, pace: 1.0 + 30e-6 });
    // More than a second away: set at once.
    assert_eq!(steer(0, STEP_NS + 1, 0.0), Steer::Reset(STEP_NS + 1));
    assert_eq!(steer(OFFSET, OFFSET - 2 * S, 0.0), Steer::Reset(OFFSET - 2 * S));
}

#[test]
fn a_clock_followed_this_way_agrees_with_the_reference() {
    // A whole run: the clock starts 300 ms behind, the reference drifts 50 ppm; every
    // second an exchange, and the clock steered. At 0.5 % at most, 300 ms take a minute,
    // and the rest goes as it is made up in 10 s: from 90 s on they agree.
    let drift = 50e-6;
    let reference = |mono: i64| OFFSET + mono + (mono as f64 * drift) as i64;
    let mut showing_base = reference(0) - 300 * MS;
    let (mut base_mono, mut pace) = (0i64, 1.0f64);
    let mut e = Estimator::default();
    let mut worst_late = 0;
    let mut last_shown = i64::MIN;
    for t in 1..=120 {
        let now = t * S;
        e.add(exchange(now - 3 * MS, drift, MS, 2 * MS));
        let shown = showing_base + ((now - base_mono) as f64 * pace) as i64;
        assert!(shown > last_shown, "it never goes back");
        last_shown = shown;
        // Nothing believed until the first answers are in (D-117).
        let Some(est) = e.estimate() else {
            assert!(t < FIRST as i64);
            continue;
        };
        match steer(shown, est.at(now as u64), est.drift) {
            Steer::Pace { base, pace: p } => {
                showing_base = base;
                base_mono = now;
                pace = p;
            }
            Steer::Reset(_) => panic!("300 ms is followed, not set"),
        }
        if t > 90 {
            worst_late = worst_late.max((reference(now) - shown).abs());
        }
    }
    assert!(worst_late < 2 * MS, "{} ms apart after 90 s", worst_late as f64 / 1e6);
}

#[test]
fn who_the_reference_is() {
    let peer = |zid: &str, host: &str, reference: bool, synchronized: bool| Peer {
        zid: zid.into(),
        host: host.into(),
        reference,
        observer: false,
        synchronized,
    };
    let laptop = peer("z3", "laptop", false, true);
    let robot = peer("z1", "robot", false, false);
    let arm = peer("z2", "arm", false, false);
    // One the system keeps synchronized, before the others.
    assert_eq!(reference(&[robot.clone(), laptop.clone(), arm.clone()]).unwrap().host, "laptop");
    // Otherwise the first name; the same for every one of them, whatever the order.
    assert_eq!(reference(&[robot.clone(), arm.clone()]).unwrap().host, "arm");
    assert_eq!(reference(&[arm.clone(), robot.clone()]).unwrap().host, "arm");
    // The one told to be, before anything.
    let told = peer("z9", "zz", true, false);
    assert_eq!(reference(&[laptop.clone(), told.clone(), arm.clone()]).unwrap().zid, "z9");
    assert!(reference(&[]).is_none());
    // Two of the same name: by session.
    assert_eq!(reference(&[peer("b", "x", false, false), peer("a", "x", false, false)]).unwrap().zid, "a");
    // Who follows.
    assert!(follows(&robot, &laptop));
    assert!(!follows(&laptop, &laptop), "not itself");
    assert!(!follows(&peer("z4", "pc", false, true), &laptop), "both synchronized already");
    assert!(follows(&peer("z4", "pc", false, true), &told), "the one told, if it is not");
}

#[test]
fn tokens_and_answers_go_and_come() {
    let p =
        Peer { zid: "abc".into(), host: "my robot/2".into(), reference: true, observer: false, synchronized: false };
    assert_eq!(p.token_tail(), "ref/nosync/my robot/2");
    assert_eq!(Peer::parse("abc", &p.token_tail()), Some(p));
    assert!(Peer::parse("x", "-/sync/h").unwrap().synchronized);
    for bad in ["", "ref", "ref/maybe/h", "yes/sync/h", "-/sync"] {
        assert!(Peer::parse("x", bad).is_none(), "{bad}");
    }
    // An observer says so, and is read back as one; told to be the reference, it is that
    let obs = Peer { zid: "o".into(), host: "laptop".into(), reference: false, observer: true, synchronized: true };
    assert_eq!(obs.token_tail(), "obs/sync/laptop");
    assert_eq!(Peer::parse("o", &obs.token_tail()), Some(obs.clone()));
    let told = Peer { reference: true, ..obs };
    assert_eq!(told.token_tail(), "ref/sync/laptop");
    assert_eq!(decode_answer(&encode_answer(-5, OFFSET)), Some((-5, OFFSET)));
    assert_eq!(decode_answer(&[1, 2, 3]), None);
}

#[test]
fn an_observer_never_steers_the_time_of_a_systems_machine() {
    let peer = |zid: &str, host: &str, observer: bool, synchronized: bool| Peer {
        zid: zid.into(),
        host: host.into(),
        reference: false,
        observer,
        synchronized,
    };
    // A robot that no system keeps synchronized (it booted in 1970), and a laptop with NTP
    // that came to look: the robot is the reference, and the laptop follows it
    let robot = peer("z1", "robot", false, false);
    let laptop = peer("z0", "a-laptop", true, true);
    for peers in [[robot.clone(), laptop.clone()], [laptop.clone(), robot.clone()]] {
        assert_eq!(reference(&peers).unwrap().zid, "z1");
    }
    assert!(follows(&laptop, &robot), "the laptop shows the robot's time");
    assert!(!follows(&robot, &robot));
    // Two machines of a system: the synchronized one first, as before
    let arm = peer("z2", "arm", false, true);
    assert_eq!(reference(&[robot.clone(), laptop.clone(), arm.clone()]).unwrap().zid, "z2");
    // Only observers (a simulation on a PC): the rule of D-27 among them
    let other = peer("z3", "b-pc", true, false);
    assert_eq!(reference(&[other.clone(), laptop.clone()]).unwrap().zid, "z0");
    // An observer told to be the reference, on purpose, is it
    let told = Peer { reference: true, ..laptop.clone() };
    assert_eq!(reference(&[robot.clone(), told]).unwrap().zid, "z0");
}
