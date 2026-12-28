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

//! Drift-free periodic sleep.

use std::time::{Duration, Instant};

/// Sleeps so that successive calls return at a fixed rate, without accumulating error.
#[derive(Debug)]
pub struct Rate {
    period: Duration,
    next: Instant,
    missed: u64,
}

impl Rate {
    /// Creates a rate from `hz` cycles per second. Its first tick is one period from now.
    ///
    /// # Panics
    ///
    /// Panics if `hz` is outside the range accepted by [`Rate::try_new`].
    // Documented: a literal rate that is not one is a mistake of the code; try_new for the rest.
    #[allow(clippy::panic)]
    pub fn new(hz: f64) -> Self {
        Self::try_new(hz).unwrap_or_else(|e| panic!("{e}"))
    }

    /// Creates a rate with `period` between ticks, starting one period from now.
    ///
    /// # Panics
    ///
    /// Panics if `period` is zero or the resulting tick is beyond the range of [`Instant`].
    // Documented: a literal period that is not one is a mistake of the code; try_from_period otherwise.
    #[allow(clippy::panic)]
    pub fn from_period(period: Duration) -> Self {
        Self::try_from_period(period).unwrap_or_else(|e| panic!("{e}"))
    }

    /// Creates a rate from `hz` cycles per second.
    ///
    /// # Errors
    ///
    /// Returns an argument error if `hz` is not positive and finite, or its reciprocal
    /// rounds to zero nanoseconds or cannot be represented as a [`Duration`].
    ///
    /// # Panics
    ///
    /// Panics if the computed first tick is beyond the range of [`Instant`].
    pub fn try_new(hz: f64) -> Result<Self, crate::Error> {
        let wrong = || crate::Error::Argument(format!("a rate is a positive number of hertz, not {hz}"));
        if !(hz.is_finite() && hz > 0.0) {
            return Err(wrong());
        }
        let period = Duration::try_from_secs_f64(1.0 / hz).map_err(|_| wrong())?;
        Self::try_from_period(period).map_err(|_| wrong())
    }

    /// Creates a rate with `period` between successive ticks.
    ///
    /// # Errors
    ///
    /// Returns an argument error for a zero duration.
    ///
    /// # Panics
    ///
    /// Panics if the resulting tick is beyond the range of [`Instant`].
    pub fn try_from_period(period: Duration) -> Result<Self, crate::Error> {
        if period.is_zero() {
            return Err(crate::Error::Argument("the period of a rate must be greater than zero".to_string()));
        }
        Ok(Rate { period, next: Instant::now() + period, missed: 0 })
    }

    /// The period.
    pub fn period(&self) -> Duration {
        self.period
    }

    /// Sleeps until the next cycle. If one or more cycles were already missed,
    /// returns at once and realigns to the present instead of bursting to catch up. A stop
    /// asked meanwhile ([`crate::shutdown`], Ctrl-C) wakes it at once (D-129).
    pub fn sleep(&mut self) {
        if let Some(wait) = self.advance(Instant::now()) {
            crom_shm::shutdown::wait(wait);
        }
    }

    // The schedule at `now`: how long to wait for the next cycle (none, when it is already
    // late: the cycles missed are counted and the schedule starts again from `now`).
    fn advance(&mut self, now: Instant) -> Option<Duration> {
        if now < self.next {
            let wait = self.next - now;
            self.next += self.period;
            Some(wait)
        } else {
            let behind = now - self.next;
            self.missed += 1 + (behind.as_nanos() / self.period.as_nanos()) as u64;
            self.next = now + self.period;
            None
        }
    }

    /// Total cycles skipped since creation, initially zero. The count updates during sleep.
    pub fn missed(&self) -> u64 {
        self.missed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[cfg_attr(miri, ignore = "measures real time, and Miri runs far slower")]
    fn keeps_the_rate_without_drift() {
        let mut rate = Rate::new(200.0);
        assert_eq!(rate.period(), Duration::from_millis(5));
        let start = Instant::now();
        for _ in 0..40 {
            std::thread::sleep(Duration::from_micros(700));
            rate.sleep();
        }
        // Never sooner than its schedule, whatever the load; how much later is the machine's
        // (the schedule itself is judged on a clock of its own, below).
        assert!(start.elapsed() >= Duration::from_millis(199), "too fast: {:?}", start.elapsed());
    }

    // The schedule on a clock the test moves (D-173): work of varying length inside the period
    // does not shift it, an overrun is counted and starts it again, never a burst.
    #[test]
    fn the_schedule_does_not_drift_and_overruns_are_not_replayed() {
        let ms = Duration::from_millis;
        let mut rate = Rate::from_period(ms(5));
        let start = rate.next - ms(5);
        for k in 0..40u32 {
            // Work of 0.7 to 4.6 ms: the cycle k + 1 starts at (k + 1) * 5 ms, exactly.
            let now = start + ms(5) * k + Duration::from_micros(700 + 100 * u64::from(k));
            assert_eq!(rate.advance(now), Some(start + ms(5) * (k + 1) - now));
        }
        assert_eq!((rate.missed(), rate.next), (0, start + ms(5) * 41));
        // 23 ms late: four cycles missed, and the next a full period after now.
        let now = rate.next + ms(23);
        assert_eq!(rate.advance(now), None);
        assert_eq!((rate.missed(), rate.next), (5, now + ms(5)));
    }

    #[test]
    #[cfg_attr(miri, ignore = "measures real time, and Miri runs far slower")]
    fn overruns_are_counted_and_not_replayed() {
        let mut rate = Rate::from_period(Duration::from_millis(5));
        std::thread::sleep(Duration::from_millis(23));
        let before = Instant::now();
        rate.sleep();
        assert!(before.elapsed() < Duration::from_millis(3), "an overrun must return at once");
        // 23 ms into a 5 ms schedule: the deadline at 5 ms plus three more periods are gone.
        assert!((4..=5).contains(&rate.missed()), "missed {}", rate.missed());
        // The next cycle is a full period from now, not a burst.
        let before = Instant::now();
        rate.sleep();
        let waited = before.elapsed();
        assert!(waited >= Duration::from_millis(4), "burst after an overrun: {waited:?}");
        assert!((4..=5).contains(&rate.missed()));
    }

    #[test]
    #[should_panic(expected = "positive")]
    fn zero_rate_panics() {
        let _ = Rate::new(0.0);
    }

    #[test]
    #[should_panic(expected = "positive")]
    fn negative_rate_panics() {
        let _ = Rate::new(-5.0);
    }

    #[test]
    #[should_panic(expected = "positive")]
    fn nan_rate_panics() {
        let _ = Rate::new(f64::NAN);
    }

    #[test]
    #[should_panic(expected = "greater than zero")]
    fn zero_period_panics() {
        let _ = Rate::from_period(Duration::ZERO);
    }
}
