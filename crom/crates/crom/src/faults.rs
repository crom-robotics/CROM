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

//! Faults made on purpose (D-106): what `crom fault` declares in the domain and the
//! components that accept them apply, to see that the system reacts as it was declared
//! to. A component accepts faults only if its process says so (`CROM_FAULTS=1`) or the
//! seal of the domain allows them; otherwise nothing is opened and nothing is applied.
//!
//! Each declared fault is one line, fields apart by tabs: `<target> <kind> <value>
//! <seed> <declared ns> <until ns>` (monotonic clock of the machine; `until` 0: until
//! cleared). Targets are topics, components, or `clock`.

use crom_core::domain::Domain;
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, OnceLock, RwLock};
use std::time::Duration;

/// The variable that makes a process accept faults: `1`.
pub const VARIABLE: &str = "CROM_FAULTS";

/// What a fault does.
#[derive(Debug, Clone, PartialEq)]
pub enum Kind {
    /// A topic loses this share of its messages (0 to 1), chosen by message number.
    Drop(f64),
    /// A topic loses one message in this many.
    DropEvery(u64),
    /// A topic is not published while the fault lasts.
    Stop,
    /// The bytes of each message of a topic are changed.
    Corrupt,
    /// The stamps of a topic are moved by this many nanoseconds (its writer's clock is wrong).
    Stamp(i64),
    /// Each reader sees each message of a topic this much later.
    Delay(Duration),
    /// Each step of a component takes this much more.
    Slow(Duration),
    /// The next step of a component never ends.
    Stall,
    /// A component refuses this transition when it is asked from outside.
    Refuse(crate::run::Transition),
    /// The process of a component dies (SIGKILL), once.
    Kill,
    /// The time of the domain starts again (asked of the daemon, not of components).
    ClockReset,
}

impl Kind {
    /// Its word, as `crom fault` takes it.
    pub fn word(&self) -> &'static str {
        match self {
            Kind::Drop(_) | Kind::DropEvery(_) => "drop",
            Kind::Stop => "stop",
            Kind::Corrupt => "corrupt",
            Kind::Stamp(_) => "stamp",
            Kind::Delay(_) => "delay",
            Kind::Slow(_) => "slow",
            Kind::Stall => "stall",
            Kind::Refuse(_) => "refuse",
            Kind::Kill => "kill",
            Kind::ClockReset => "reset",
        }
    }

    /// Whether it is a fault of a topic (otherwise of a component, or of the clock).
    pub fn of_topic(&self) -> bool {
        matches!(
            self,
            Kind::Drop(_) | Kind::DropEvery(_) | Kind::Stop | Kind::Corrupt | Kind::Stamp(_) | Kind::Delay(_)
        )
    }

    /// Its value, as the line holds it.
    fn value(&self) -> String {
        match self {
            Kind::Drop(p) => format!("{p}"),
            Kind::DropEvery(n) => format!("every:{n}"),
            Kind::Stamp(ns) => ns.to_string(),
            Kind::Delay(d) | Kind::Slow(d) => d.as_nanos().to_string(),
            Kind::Refuse(t) => t.name().to_string(),
            Kind::Stop | Kind::Corrupt | Kind::Stall | Kind::Kill | Kind::ClockReset => "-".into(),
        }
    }

    fn decode(word: &str, value: &str) -> Option<Kind> {
        let ns = |v: &str| v.parse::<u64>().ok().map(Duration::from_nanos);
        Some(match word {
            "drop" => match value.strip_prefix("every:") {
                Some(n) => Kind::DropEvery(n.parse().ok().filter(|n| *n > 0)?),
                None => Kind::Drop(value.parse().ok().filter(|p: &f64| (0.0..=1.0).contains(p))?),
            },
            "stop" => Kind::Stop,
            "corrupt" => Kind::Corrupt,
            "stamp" => Kind::Stamp(value.parse().ok()?),
            "delay" => Kind::Delay(ns(value)?),
            "slow" => Kind::Slow(ns(value)?),
            "stall" => Kind::Stall,
            "refuse" => Kind::Refuse(crate::run::Transition::from_name(value)?),
            "kill" => Kind::Kill,
            "reset" => Kind::ClockReset,
            _ => return None,
        })
    }

    /// In words, for people: `drop 30%`, `slow 5ms`.
    pub fn describe(&self) -> String {
        let ms = |d: &Duration| format!("{}ms", d.as_secs_f64() * 1e3);
        match self {
            Kind::Drop(p) => format!("drop {}%", p * 100.0),
            Kind::DropEvery(n) => format!("drop every {n}"),
            Kind::Stamp(ns) => format!("stamp {:+}ms", *ns as f64 / 1e6),
            Kind::Delay(d) => format!("delay {}", ms(d)),
            Kind::Slow(d) => format!("slow {}", ms(d)),
            Kind::Refuse(t) => format!("refuse {}", t.name()),
            other => other.word().to_string(),
        }
    }
}

/// One fault declared in the domain.
#[derive(Debug, Clone, PartialEq)]
pub struct Fault {
    /// A topic (`/scan`), a component (`/pilot`), or `clock`.
    pub target: String,
    /// What it does.
    pub kind: Kind,
    /// What chooses the messages a share of them falls on: the same seed, the same ones.
    pub seed: u64,
    /// When it was declared, on the monotonic clock of the machine.
    pub declared_ns: u64,
    /// Until when it lasts; 0 until it is cleared.
    pub until_ns: u64,
}

impl Fault {
    /// As the page holds it: one line.
    pub fn encode(&self) -> String {
        let fields = self.fields();
        let escaped: Vec<String> = fields.iter().map(|f| crom_core::record::escape(f)).collect();
        escaped.join("\t") + "\n"
    }

    fn fields(&self) -> [String; 6] {
        [
            self.target.clone(),
            self.kind.word().to_string(),
            self.kind.value().to_string(),
            self.seed.to_string(),
            self.declared_ns.to_string(),
            self.until_ns.to_string(),
        ]
    }

    /// Reads one line [`Fault::encode`] wrote.
    pub fn decode(line: &str) -> Option<Fault> {
        let f: Vec<String> =
            line.trim_end_matches('\n').split('\t').map(crom_core::record::unescape).collect::<Result<_, _>>().ok()?;
        Fault::from_fields(&f)
    }

    fn from_fields(f: &[String]) -> Option<Fault> {
        let [target, word, value, seed, declared, until] = f else { return None };
        Some(Fault {
            target: target.to_string(),
            kind: Kind::decode(word, value)?,
            seed: seed.parse().ok()?,
            declared_ns: declared.parse().ok()?,
            until_ns: until.parse().ok()?,
        })
    }

    /// Whether it lasts at `now` (monotonic nanoseconds).
    pub fn lasts(&self, now: u64) -> bool {
        self.until_ns == 0 || now < self.until_ns
    }
}

/// The faults of a page of text, those that read.
pub fn parse(text: &str) -> Vec<Fault> {
    let Ok((_, lines)) = crom_core::record::read(text, "faults", 1) else { return Vec::new() };
    lines.iter().filter_map(|l| Fault::from_fields(&l.fields)).collect()
}

/// The faults declared in `domain` now (for `crom fault list`).
pub fn declared(domain: &Domain) -> Result<Vec<Fault>, String> {
    match crom_shm::faults::read(domain.shm_dir()) {
        Ok(text) => Ok(parse(&text)),
        // No domain: no faults, and nothing made (D-142).
        Err(crom_shm::Error::Io(e)) if e.kind() == std::io::ErrorKind::NotFound => Ok(Vec::new()),
        Err(e) => Err(e.to_string()),
    }
}

/// Declares `faults` in `domain`, all of them (those there before go).
pub fn declare(domain: &Domain, faults: &[Fault]) -> Result<(), String> {
    let done = declare_asked(domain, faults);
    let detail = if faults.is_empty() { "none".to_string() } else { format!("{} fault(s)", faults.len()) };
    let result = crate::audit::result_of(&done);
    crate::audit::note(domain, "fault", "this domain", &detail, &result, &crate::audit::this_process());
    done
}

fn declare_asked(domain: &Domain, faults: &[Fault]) -> Result<(), String> {
    let mut w = crom_core::record::Writer::new("faults", 1);
    for f in faults {
        w.line(&f.fields());
    }
    let text = w.finish();
    // Whoever declares faults takes part in the domain: it is made if missing (D-142).
    domain.ensure_private().map_err(|e| e.to_string())?;
    crom_shm::faults::write(domain.shm_dir(), &text).map_err(|e| e.to_string())
}

// A number from a seed and a message number, always the same for the same two
// (splitmix64): what chooses the messages a share falls on.
fn mix(seed: u64, n: u64) -> u64 {
    let mut z = seed.wrapping_add(n.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// What a writer does with message `n` of a topic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct Write {
    /// Not published.
    pub(crate) skip: bool,
    /// Its bytes changed.
    pub(crate) corrupt: bool,
    /// Its stamp moved.
    pub(crate) stamp_ns: i64,
}

/// The faults of one domain as a process that accepts them sees them: read again only when
/// the faults epoch changes; while none is declared, one load and a branch.
pub(crate) struct DomainFaults {
    epoch: crom_shm::Epoch,
    page: crom_shm::faults::FaultsReader,
    seen: AtomicU32,
    any: AtomicBool,
    faults: RwLock<Vec<Fault>>,
    // When each fault was said last, by target and kind: at most every ten seconds.
    said: Mutex<HashMap<(String, &'static str), u64>>,
    // When this process began to take faults: a kill declared before it is for it.
    born_ns: u64,
    teller: crate::report::Teller,
}

const SAY_EVERY_NS: u64 = 10_000_000_000;

impl DomainFaults {
    fn open(domain: &Domain) -> Option<DomainFaults> {
        let epoch = crom_shm::Epoch::open(domain.shm_dir()).ok()?;
        let page = crom_shm::faults::FaultsReader::open(domain.shm_dir()).ok()?;
        let faults = DomainFaults {
            seen: AtomicU32::new(epoch.faults().wrapping_sub(1)),
            epoch,
            page,
            any: AtomicBool::new(false),
            faults: RwLock::new(Vec::new()),
            said: Mutex::new(HashMap::new()),
            born_ns: crom_shm::monotonic_now_ns(),
            teller: crate::report::Teller::of(domain),
        };
        faults.look();
        Some(faults)
    }

    // The faults of now, read again if the epoch moved. `None` while none is declared.
    fn look(&self) -> Option<std::sync::RwLockReadGuard<'_, Vec<Fault>>> {
        let epoch = self.epoch.faults();
        if epoch != self.seen.load(Ordering::Acquire) {
            let read = parse(&self.page.read());
            self.any.store(!read.is_empty(), Ordering::Release);
            *self.faults.write().unwrap_or_else(|e| e.into_inner()) = read;
            self.seen.store(epoch, Ordering::Release);
        }
        if !self.any.load(Ordering::Acquire) {
            return None;
        }
        Some(self.faults.read().unwrap_or_else(|e| e.into_inner()))
    }

    // The first lasting fault of `target` that `pick` takes.
    fn find<T>(&self, target: &str, pick: impl Fn(&Fault) -> Option<T>) -> Option<T> {
        let faults = self.look()?;
        let now = crom_shm::monotonic_now_ns();
        faults.iter().filter(|f| f.target == target && f.lasts(now)).find_map(pick)
    }

    // Said on the console of the process, the first time and at most every ten seconds.
    fn say(&self, target: &str, kind: &Kind, what: &str) {
        let now = crom_shm::monotonic_now_ns();
        let mut said = self.said.lock().unwrap_or_else(|e| e.into_inner());
        let key = (target.to_string(), kind.word());
        if said.get(&key).is_some_and(|last| now.saturating_sub(*last) < SAY_EVERY_NS) {
            return;
        }
        said.insert(key, now);
        drop(said);
        self.teller.tell(
            crate::blackbox::Kind::Fault,
            crate::log::Level::Warn,
            target,
            crom_shm::system_now_ns(),
            &format!("fault injected ({}): {what}", kind.describe()),
        );
    }

    /// What the writer of `topic` does with its message number `n`.
    pub(crate) fn write(&self, topic: &str, n: u64) -> Write {
        let Some(faults) = self.look() else { return Write::default() };
        let now = crom_shm::monotonic_now_ns();
        let mut out = Write::default();
        for f in faults.iter().filter(|f| f.target == topic && f.lasts(now)) {
            match &f.kind {
                Kind::Drop(p) => out.skip |= (mix(f.seed, n) as f64 / u64::MAX as f64) < *p,
                Kind::DropEvery(every) => out.skip |= n % every == 0,
                Kind::Stop => out.skip = true,
                Kind::Corrupt => out.corrupt = true,
                Kind::Stamp(ns) => out.stamp_ns = *ns,
                _ => {}
            }
        }
        let kinds: Vec<Kind> =
            faults.iter().filter(|f| f.target == topic && f.lasts(now)).map(|f| f.kind.clone()).collect();
        drop(faults);
        for kind in kinds {
            let what = match kind {
                Kind::Drop(_) | Kind::DropEvery(_) if out.skip => format!("message {n} of {topic} lost"),
                Kind::Stop => format!("{topic} not published"),
                Kind::Corrupt => format!("the bytes of {topic} changed"),
                Kind::Stamp(_) => format!("the stamps of {topic} moved"),
                _ => continue,
            };
            self.say(topic, &kind, &what);
        }
        out
    }

    /// How long a reader of `topic` holds each message back.
    pub(crate) fn delay(&self, topic: &str) -> Option<Duration> {
        let d = self.find(topic, |f| if let Kind::Delay(d) = f.kind { Some(d) } else { None })?;
        self.say(topic, &Kind::Delay(d), &format!("{topic} seen later"));
        Some(d)
    }

    /// What a step of `component` suffers: more time, or never ending.
    pub(crate) fn step(&self, component: &str) -> Option<Kind> {
        let kind = self.find(component, |f| match f.kind {
            Kind::Slow(_) | Kind::Stall => Some(f.kind.clone()),
            Kind::Kill if f.declared_ns > self.born_ns => Some(Kind::Kill),
            _ => None,
        })?;
        let what = match &kind {
            Kind::Slow(_) => format!("a step of {component} takes longer"),
            Kind::Stall => format!("a step of {component} never ends"),
            _ => format!("{component} is killed"),
        };
        self.say(component, &kind, &what);
        Some(kind)
    }

    /// Whether `component` refuses `transition`, asked from outside.
    pub(crate) fn refuses(&self, component: &str, transition: crate::run::Transition) -> bool {
        let refused = self.find(component, |f| (f.kind == Kind::Refuse(transition)).then_some(())).is_some();
        if refused {
            self.say(component, &Kind::Refuse(transition), &format!("{component} refuses to {}", transition.name()));
        }
        refused
    }
}

impl std::fmt::Debug for DomainFaults {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DomainFaults").field("any", &self.any).finish_non_exhaustive()
    }
}

/// Whether this process accepts faults in `domain`: `CROM_FAULTS=1`, or a seal of the
/// domain that allows them. Decided once per domain.
fn accepted(domain: &Domain) -> bool {
    let asked = crom_shm::env::var_flag(VARIABLE, false);
    match crate::sealed::of_domain(domain) {
        // A sealed domain takes faults only if its seal says so, whatever the process says.
        Ok(Some(seal)) => seal.faults,
        _ => asked,
    }
}

/// The faults of `domain` for this process, if it accepts them.
pub(crate) fn of(domain: &Domain) -> Option<Arc<DomainFaults>> {
    type Opened = Mutex<HashMap<PathBuf, Option<Arc<DomainFaults>>>>;
    static OPENED: OnceLock<Opened> = OnceLock::new();
    let opened = OPENED.get_or_init(Opened::default);
    let mut opened = opened.lock().unwrap_or_else(|e| e.into_inner());
    opened
        .entry(domain.shm_dir().to_path_buf())
        .or_insert_with(|| if accepted(domain) { DomainFaults::open(domain).map(Arc::new) } else { None })
        .clone()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fault_reads_back_what_it_wrote() {
        let all = [
            Kind::Drop(0.3),
            Kind::DropEvery(4),
            Kind::Stop,
            Kind::Corrupt,
            Kind::Stamp(-1_500_000),
            Kind::Delay(Duration::from_millis(40)),
            Kind::Slow(Duration::from_millis(5)),
            Kind::Stall,
            Kind::Refuse(crate::run::Transition::Activate),
            Kind::Kill,
            Kind::ClockReset,
        ];
        for kind in all {
            let f = Fault { target: "/scan".into(), kind, seed: 7, declared_ns: 10, until_ns: 0 };
            assert_eq!(Fault::decode(&f.encode()), Some(f.clone()), "{f:?}");
        }
        assert_eq!(Fault::decode("/scan\tdrop\t2\t0\t0\t0"), None, "a share above one");
        assert_eq!(Fault::decode("/scan\tfly\t-\t0\t0\t0"), None);
        assert_eq!(Fault::decode("/scan\tdrop\tevery:0\t0\t0\t0"), None);
        assert_eq!(Fault::decode("short"), None);
    }

    #[test]
    fn a_share_falls_on_the_same_messages_with_the_same_seed() {
        let lost =
            |seed: u64| (0..10_000u64).filter(|n| (mix(seed, *n) as f64 / u64::MAX as f64) < 0.3).collect::<Vec<_>>();
        let (a, b, c) = (lost(1), lost(1), lost(2));
        assert_eq!(a, b);
        assert_ne!(a, c);
        // About the share asked for.
        assert!((2800..3200).contains(&a.len()), "{}", a.len());
    }

    #[test]
    fn a_fault_lasts_until_it_is_over() {
        let f = Fault { target: "/x".into(), kind: Kind::Stop, seed: 0, declared_ns: 0, until_ns: 100 };
        assert!(f.lasts(99) && !f.lasts(100));
        assert!(Fault { until_ns: 0, ..f }.lasts(u64::MAX));
    }
}
