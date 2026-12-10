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

//! Lets something through at most once per period: what a loop would otherwise say in
//! every cycle (a warning, a report). One implementation for every language.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

// The instant every throttle counts from: nanoseconds since it fit in a u64 for ages.
fn origin() -> Instant {
    static ORIGIN: OnceLock<Instant> = OnceLock::new();
    *ORIGIN.get_or_init(Instant::now)
}

/// Lets something through at most once per period, by the monotonic clock of the system.
/// Usable from several threads at once (one of them gets through); no memory is reserved
/// and no system call made but reading the clock.
///
/// ```
/// # use std::time::Duration;
/// let rarely = crom::Throttle::new(Duration::from_secs(2)).unwrap();
/// if rarely.allow() {
///     // say it
/// }
/// ```
#[derive(Debug)]
pub struct Throttle {
    period_ns: u64,
    // When something last went through (ns since the origin, plus one); 0: never.
    last: AtomicU64,
}

impl Throttle {
    /// At most once per `period`, which must be greater than zero.
    pub fn new(period: Duration) -> Result<Throttle, crate::Error> {
        let period_ns = u64::try_from(period.as_nanos()).unwrap_or(u64::MAX);
        if period_ns == 0 {
            return Err(crate::Error::Argument("the period of a throttle must be greater than zero".to_string()));
        }
        Ok(Throttle { period_ns, last: AtomicU64::new(0) })
    }

    /// The period.
    pub fn period(&self) -> Duration {
        Duration::from_nanos(self.period_ns)
    }

    /// Whether this one goes through: the first does, and then one per period.
    pub fn allow(&self) -> bool {
        let now = u64::try_from(origin().elapsed().as_nanos()).unwrap_or(u64::MAX).saturating_add(1);
        let last = self.last.load(Ordering::Relaxed);
        if last != 0 && now.saturating_sub(last) < self.period_ns {
            return false;
        }
        // One of those that come at once goes through.
        self.last.compare_exchange(last, now, Ordering::AcqRel, Ordering::Relaxed).is_ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[test]
    fn the_first_goes_through_and_then_one_per_period() {
        let t = Throttle::new(Duration::from_millis(50)).unwrap();
        assert!(t.allow());
        assert!(!t.allow());
        std::thread::sleep(Duration::from_millis(60));
        assert!(t.allow());
        assert!(!t.allow());
        assert_eq!(t.period(), Duration::from_millis(50));
    }

    #[test]
    fn a_period_of_zero_is_refused() {
        assert!(matches!(Throttle::new(Duration::ZERO), Err(crate::Error::Argument(_))));
        // The largest one works: once, and never again in a lifetime.
        let forever = Throttle::new(Duration::MAX).unwrap();
        assert!(forever.allow() && !forever.allow());
    }

    #[test]
    fn of_many_threads_at_once_one_goes_through() {
        for _ in 0..50 {
            let t = Arc::new(Throttle::new(Duration::from_secs(10)).unwrap());
            let passed: usize = (0..8)
                .map(|_| {
                    let t = t.clone();
                    std::thread::spawn(move || usize::from(t.allow()))
                })
                .collect::<Vec<_>>()
                .into_iter()
                .map(|h| h.join().unwrap())
                .sum();
            assert_eq!(passed, 1);
        }
    }
}
