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

//! What the bench publishes: a `std_msgs/msg/UInt8MultiArray` whose data says who wrote
//! it, its number and a checksum of the rest, so that a reader finds torn, corrupt, lost
//! or misplaced messages. Also the seeded random numbers and a latency histogram.

/// The ROS type of every topic of the bench.
pub const TYPE: &str = "std_msgs/msg/UInt8MultiArray";
/// CDR header, empty layout (no dims, offset 0) and the length of the data.
pub const PREFIX: usize = 16;
/// The head of the data: magic, writer, topic, flags, seq, stamp, len, checksum.
pub const HEAD: usize = 40;
/// The smallest message.
pub const MIN_TOTAL: usize = PREFIX + HEAD;

const MAGIC: u32 = 0x4352_5354;
const CDR_LE: [u8; 4] = [0, 1, 0, 0];

/// The last message of a writer on a topic.
pub const FINAL: u32 = 1;
/// A message the writer expects to be refused: never seen by a reader.
pub const REFUSED: u32 = 2;
/// Written in the second phase (paced) of a writer.
pub const PHASE2: u32 = 4;

/// What a message says of itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Head {
    /// Writer id given by the bench.
    pub writer: u32,
    /// Topic id given by the bench.
    pub topic: u32,
    /// `FINAL`, `REFUSED`, `PHASE2`.
    pub flags: u32,
    /// Number per writer and topic, from 1.
    pub seq: u64,
    /// Monotonic time of the write, in ns.
    pub stamp: u64,
}

/// Why a message is not good.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bad {
    /// Shorter than a message of the bench.
    Short,
    /// Not the CDR header and layout the bench writes.
    Prefix,
    /// Its lengths do not match its size.
    Length,
    /// Not a message of the bench.
    Magic,
    /// Its checksum does not match: torn or corrupt.
    Checksum,
}

impl Bad {
    /// Its name in the logs.
    pub fn name(self) -> &'static str {
        match self {
            Bad::Short => "short",
            Bad::Prefix => "prefix",
            Bad::Length => "length",
            Bad::Magic => "magic",
            Bad::Checksum => "checksum",
        }
    }
}

fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

fn u64_at(b: &[u8], at: usize) -> u64 {
    let mut w = [0u8; 8];
    w.copy_from_slice(&b[at..at + 8]);
    u64::from_le_bytes(w)
}

fn mix(h: u64, w: u64) -> u64 {
    let h = (h ^ w).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h ^ (h >> 31)
}

// The checksum of the data, its own field left out.
fn checksum(data: &[u8]) -> u32 {
    let mut h = 0xCBF2_9CE4_8422_2325 ^ data.len() as u64;
    for at in [0, 8, 16, 24] {
        h = mix(h, u64_at(data, at));
    }
    h = mix(h, u64::from(u32_at(data, 32)));
    let mut words = data[HEAD..].chunks_exact(8);
    for w in &mut words {
        h = mix(h, u64::from_le_bytes([w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]]));
    }
    for (i, b) in words.remainder().iter().enumerate() {
        h = mix(h, u64::from(*b) << (8 * i));
    }
    (h ^ (h >> 32)) as u32
}

/// The next of a splitmix64 sequence.
pub fn splitmix(x: u64) -> u64 {
    let mut z = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Writes a message of `total` bytes into `buf` (at least that long); returns `total`.
/// `total` is raised to [`MIN_TOTAL`].
pub fn encode(buf: &mut [u8], total: usize, head: &Head) -> usize {
    let total = total.max(MIN_TOTAL);
    let n = total - PREFIX;
    buf[..4].copy_from_slice(&CDR_LE);
    buf[4..12].fill(0);
    buf[12..16].copy_from_slice(&(n as u32).to_le_bytes());
    let data = &mut buf[PREFIX..total];
    data[0..4].copy_from_slice(&MAGIC.to_le_bytes());
    data[4..8].copy_from_slice(&head.writer.to_le_bytes());
    data[8..12].copy_from_slice(&head.topic.to_le_bytes());
    data[12..16].copy_from_slice(&head.flags.to_le_bytes());
    data[16..24].copy_from_slice(&head.seq.to_le_bytes());
    data[24..32].copy_from_slice(&head.stamp.to_le_bytes());
    data[32..36].copy_from_slice(&(n as u32).to_le_bytes());
    // The fill depends on who and which: two messages mixed do not add up.
    let key = splitmix((u64::from(head.writer) << 40) ^ (u64::from(head.topic) << 20) ^ head.seq);
    let mut words = data[HEAD..].chunks_exact_mut(8);
    let mut i = 0u64;
    for w in &mut words {
        w.copy_from_slice(&splitmix(key ^ i).to_le_bytes());
        i += 1;
    }
    let last = splitmix(key ^ i).to_le_bytes();
    let rest = words.into_remainder();
    let len = rest.len();
    rest.copy_from_slice(&last[..len]);
    let sum = checksum(data);
    data[36..40].copy_from_slice(&sum.to_le_bytes());
    total
}

/// A message in a new vector.
pub fn message(total: usize, head: &Head) -> Vec<u8> {
    let mut buf = vec![0u8; total.max(MIN_TOTAL)];
    encode(&mut buf, total, head);
    buf
}

// Where messages read wrong are kept (the worker's directory) and by whom; how many were.
static BAD_DIR: std::sync::OnceLock<(std::path::PathBuf, String)> = std::sync::OnceLock::new();
static BAD_KEPT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// Messages this process reads wrong are written whole to `dir` (`bad-<name>-<n>.bin`, the
/// first few): what changed in them, and where, tells which hop changed them.
pub fn keep_bad_in(dir: &std::path::Path, name: &str) {
    let _ = BAD_DIR.set((dir.to_path_buf(), name.to_string()));
}

/// What a message read says, if it is good; one that is not is kept (see [`keep_bad_in`]).
pub fn verify(bytes: &[u8]) -> Result<Head, Bad> {
    let verdict = verify_only(bytes);
    if verdict.is_err() {
        if let Some((dir, name)) = BAD_DIR.get() {
            let n = BAD_KEPT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if n < 8 {
                let _ = std::fs::write(dir.join(format!("bad-{name}-{n}.bin")), bytes);
            }
        }
    }
    verdict
}

fn verify_only(bytes: &[u8]) -> Result<Head, Bad> {
    if bytes.len() < MIN_TOTAL {
        return Err(Bad::Short);
    }
    if bytes[..4] != CDR_LE || u32_at(bytes, 4) != 0 || u32_at(bytes, 8) != 0 {
        return Err(Bad::Prefix);
    }
    let n = u32_at(bytes, 12) as usize;
    if n + PREFIX != bytes.len() {
        return Err(Bad::Length);
    }
    let data = &bytes[PREFIX..];
    if u32_at(data, 0) != MAGIC {
        return Err(Bad::Magic);
    }
    if u32_at(data, 32) as usize != n {
        return Err(Bad::Length);
    }
    if checksum(data) != u32_at(data, 36) {
        return Err(Bad::Checksum);
    }
    Ok(Head {
        writer: u32_at(data, 4),
        topic: u32_at(data, 8),
        flags: u32_at(data, 12),
        seq: u64_at(data, 16),
        stamp: u64_at(data, 24),
    })
}

/// Seeded random numbers: the same seed, the same run.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    /// From a seed.
    pub fn new(seed: u64) -> Self {
        Rng(seed)
    }

    /// The next number.
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        splitmix(self.0)
    }

    /// A number in `0..n` (0 if `n` is 0).
    pub fn below(&mut self, n: u64) -> u64 {
        if n == 0 {
            0
        } else {
            self.next_u64() % n
        }
    }

    /// A number in `lo..=hi`.
    pub fn range(&mut self, lo: u64, hi: u64) -> u64 {
        lo + self.below(hi.saturating_sub(lo) + 1)
    }
}

/// Counts of values (latencies in ns) in buckets of about 3 %, for percentiles.
#[derive(Debug, Clone)]
pub struct Histogram {
    buckets: Vec<u64>,
    count: u64,
    max: u64,
}

const SUB: u32 = 32;

fn bucket(v: u64) -> usize {
    if v < u64::from(SUB) {
        return v as usize;
    }
    let e = 63 - v.leading_zeros();
    let sub = (v >> (e - 5)) & u64::from(SUB - 1);
    (SUB + (e - 5) * SUB) as usize + sub as usize
}

fn bucket_low(i: usize) -> u64 {
    let i = i as u64;
    let sub = u64::from(SUB);
    if i < sub {
        return i;
    }
    let e = (i - sub) / sub + 5;
    let s = (i - sub) % sub;
    (sub + s) << (e - 5)
}

impl Default for Histogram {
    fn default() -> Self {
        Histogram { buckets: vec![0; bucket(u64::MAX) + 1], count: 0, max: 0 }
    }
}

impl Histogram {
    /// Counts `v`.
    pub fn add(&mut self, v: u64) {
        self.buckets[bucket(v)] += 1;
        self.count += 1;
        self.max = self.max.max(v);
    }

    /// How many were counted.
    pub fn count(&self) -> u64 {
        self.count
    }

    /// The largest counted.
    pub fn max(&self) -> u64 {
        self.max
    }

    /// The value below which a fraction `q` of them are (the low end of its bucket).
    pub fn quantile(&self, q: f64) -> u64 {
        if self.count == 0 {
            return 0;
        }
        let rank = ((q * self.count as f64).ceil() as u64).clamp(1, self.count);
        let mut seen = 0;
        for (i, n) in self.buckets.iter().enumerate() {
            seen += n;
            if seen >= rank {
                return bucket_low(i).min(self.max);
            }
        }
        self.max
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn head(seq: u64) -> Head {
        Head { writer: 7, topic: 3, flags: 0, seq, stamp: 99 }
    }

    #[test]
    fn a_message_reads_back() {
        for total in [MIN_TOTAL, MIN_TOTAL + 1, MIN_TOTAL + 7, 4096, 100_003] {
            let m = message(total, &head(5));
            assert_eq!(m.len(), total);
            assert_eq!(verify(&m), Ok(head(5)));
        }
    }

    #[test]
    fn any_change_is_found() {
        let m = message(1000, &head(5));
        for at in 0..m.len() {
            let mut bad = m.clone();
            bad[at] ^= 0x10;
            assert!(verify(&bad).is_err(), "byte {at}");
        }
        assert_eq!(verify(&m[..m.len() - 1]), Err(Bad::Length));
        assert_eq!(verify(&m[..10]), Err(Bad::Short));
    }

    #[test]
    fn two_messages_mixed_are_found() {
        let a = message(4096, &head(5));
        let b = message(4096, &head(6));
        let mut torn = a.clone();
        torn[2048..].copy_from_slice(&b[2048..]);
        assert_eq!(verify(&torn), Err(Bad::Checksum));
    }

    #[test]
    fn percentiles_are_close() {
        let mut h = Histogram::default();
        for v in 1..=10_000u64 {
            h.add(v * 1000);
        }
        let p50 = h.quantile(0.5) as f64;
        assert!((p50 - 5e6).abs() / 5e6 < 0.05, "{p50}");
        assert_eq!(h.max(), 10_000_000);
        assert!(h.quantile(1.0) <= h.max());
    }

    #[test]
    fn the_same_seed_gives_the_same_numbers() {
        let (mut a, mut b) = (Rng::new(42), Rng::new(42));
        assert!((0..100).all(|_| a.next_u64() == b.next_u64()));
        assert!((0..1000).all(|_| a.range(3, 9) >= 3 && a.range(3, 9) <= 9));
    }
}
