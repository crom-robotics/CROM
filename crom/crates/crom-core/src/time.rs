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

//! Instants of the wall clock and how they are written, one way for every tool: in UTC, from
//! nanoseconds since 1970. The clock itself is `crom_shm::system_now_ns`, its only copy.

pub use crom_shm::{ns_of, signed_ns_of, system_now_ns as wall_ns};

/// An instant on the calendar, in UTC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Civil {
    /// The year.
    pub year: i64,
    /// 1 to 12.
    pub month: i64,
    /// 1 to 31.
    pub day: i64,
    /// 0 to 23.
    pub hour: i64,
    /// 0 to 59.
    pub minute: i64,
    /// 0 to 59.
    pub second: i64,
    /// 0 to 999.
    pub milli: i64,
}

/// The calendar instant of `ns` since 1970 (before it, too).
pub fn civil(ns: i64) -> Civil {
    let seconds = ns.div_euclid(1_000_000_000);
    let milli = ns.rem_euclid(1_000_000_000) / 1_000_000;
    let (days, rest) = (seconds.div_euclid(86_400), seconds.rem_euclid(86_400));
    // Days since 1970 to a date of the Gregorian calendar.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let (day, month) = (doy - (153 * mp + 2) / 5 + 1, if mp < 10 { mp + 3 } else { mp - 9 });
    let year = yoe + era * 400 + i64::from(month <= 2);
    Civil { year, month, day, hour: rest / 3600, minute: rest % 3600 / 60, second: rest % 60, milli }
}

/// For programs: `2026-12-17T07:40:55Z`.
pub fn rfc3339(ns: i64) -> String {
    let c = civil(ns);
    format!("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z", c.year, c.month, c.day, c.hour, c.minute, c.second)
}

/// For people: `2026-12-17 07:40:55 UTC`.
pub fn date_text(ns: i64) -> String {
    let c = civil(ns);
    format!("{:04}-{:02}-{:02} {:02}:{:02}:{:02} UTC", c.year, c.month, c.day, c.hour, c.minute, c.second)
}

/// For lines of a log, to the millisecond: `2026-12-17 07:40:55.027`.
pub fn log_stamp(ns: i64) -> String {
    let c = civil(ns);
    format!("{:04}-{:02}-{:02} {:02}:{:02}:{:02}.{:03}", c.year, c.month, c.day, c.hour, c.minute, c.second, c.milli)
}

/// For names of files, that sort by time, as ROS 2 names its recordings:
/// `2026_12_17-07_40_55`.
pub fn file_stem(ns: i64) -> String {
    let c = civil(ns);
    format!("{:04}_{:02}_{:02}-{:02}_{:02}_{:02}", c.year, c.month, c.day, c.hour, c.minute, c.second)
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: i64 = 1_000_000_000;

    #[test]
    fn instants_on_the_calendar() {
        let at =
            |y, mo, d, h, mi, s, ms| Civil { year: y, month: mo, day: d, hour: h, minute: mi, second: s, milli: ms };
        assert_eq!(civil(0), at(1970, 1, 1, 0, 0, 0, 0));
        assert_eq!(civil(1_796_662_956_027_737_493), at(2026, 12, 7, 17, 2, 36, 27));
        // A leap day, the last instant of a year, and before 1970.
        assert_eq!(civil(951_782_400 * S), at(2000, 2, 29, 0, 0, 0, 0));
        assert_eq!(civil(1_798_761_599 * S + 999_999_999), at(2026, 12, 31, 23, 59, 59, 999));
        assert_eq!(civil(-1), at(1969, 12, 31, 23, 59, 59, 999));
        assert_eq!(civil(-86_400 * S), at(1969, 12, 31, 0, 0, 0, 0));
        // The extremes do not overflow.
        let _ = (civil(i64::MAX), civil(i64::MIN));
    }

    #[test]
    fn each_written_for_whom_reads_it() {
        let ns = 1_796_662_956_027_737_493;
        assert_eq!(rfc3339(ns), "2026-12-07T17:02:36Z");
        assert_eq!(date_text(ns), "2026-12-07 17:02:36 UTC");
        assert_eq!(log_stamp(ns), "2026-12-07 17:02:36.027");
        assert_eq!(file_stem(ns), "2026_12_07-17_02_36");
        // Names of files sort as their instants do.
        let (a, b) = (file_stem(9 * S), file_stem(10 * S));
        assert!(a < b, "{a} {b}");
    }
}
