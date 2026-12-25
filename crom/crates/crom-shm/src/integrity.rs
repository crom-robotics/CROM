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

//! The integrity of a message (D-110): a CRC-32C over what says which message it is (its
//! topic, number, stamp and length) and its bytes. Who reads checks it and refuses what
//! does not match: a damaged message, one of another topic, one that carries no check.
//!
//! Pure: no system call, no allocation. CRC-32C by software, slicing by eight, no `unsafe`.

/// The Castagnoli polynomial, reflected.
const POLY: u32 = 0x82F6_3B78;

const fn tables() -> [[u32; 256]; 8] {
    let mut t = [[0u32; 256]; 8];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { (c >> 1) ^ POLY } else { c >> 1 };
            k += 1;
        }
        t[0][i] = c;
        i += 1;
    }
    let mut i = 0;
    while i < 256 {
        let mut s = 1;
        while s < 8 {
            t[s][i] = (t[s - 1][i] >> 8) ^ t[0][(t[s - 1][i] & 0xFF) as usize];
            s += 1;
        }
        i += 1;
    }
    t
}

static TABLES: [[u32; 256]; 8] = tables();

/// Continues the CRC-32C `crc` (0 to start) with `bytes`.
#[must_use]
pub fn crc32c(crc: u32, bytes: &[u8]) -> u32 {
    let t = &TABLES;
    let mut c = !crc;
    let mut chunks = bytes.chunks_exact(8);
    for ch in &mut chunks {
        let lo = u32::from_le_bytes([ch[0], ch[1], ch[2], ch[3]]) ^ c;
        let hi = u32::from_le_bytes([ch[4], ch[5], ch[6], ch[7]]);
        c = t[7][(lo & 0xFF) as usize]
            ^ t[6][((lo >> 8) & 0xFF) as usize]
            ^ t[5][((lo >> 16) & 0xFF) as usize]
            ^ t[4][(lo >> 24) as usize]
            ^ t[3][(hi & 0xFF) as usize]
            ^ t[2][((hi >> 8) & 0xFF) as usize]
            ^ t[1][((hi >> 16) & 0xFF) as usize]
            ^ t[0][(hi >> 24) as usize];
    }
    for &b in chunks.remainder() {
        c = t[0][((c ^ u32::from(b)) & 0xFF) as usize] ^ (c >> 8);
    }
    !c
}

/// What a topic is in the checks of its messages: its name and its type. A message of
/// another topic, even of the same type, does not pass.
#[must_use]
pub fn topic_id(topic: &str, type_hash: &[u8]) -> u32 {
    crc32c(crc32c(crc32c(0, topic.as_bytes()), &[0]), type_hash)
}

/// Marks a word that holds a check (`CRC1`); any other value is no check.
const MARK: u32 = 0x4352_4331;

/// The check of a message as it is kept next to it: a CRC, or nothing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Check(u64);

impl Check {
    /// A message that carries no check.
    pub const NONE: Check = Check(0);

    /// The check of message `seq` of topic `topic` (see [`topic_id`]), stamped `stamp`,
    /// made of `bytes`.
    #[must_use]
    pub fn of(topic: u32, seq: u64, stamp: i64, bytes: &[u8]) -> Check {
        Check::with_crc(Self::crc(topic, seq, stamp, bytes))
    }

    fn crc(topic: u32, seq: u64, stamp: i64, bytes: &[u8]) -> u32 {
        let mut head = [0u8; 24];
        head[..8].copy_from_slice(&seq.to_le_bytes());
        head[8..16].copy_from_slice(&stamp.to_le_bytes());
        head[16..].copy_from_slice(&(bytes.len() as u64).to_le_bytes());
        crc32c(crc32c(topic, &head), bytes)
    }

    /// A check with this CRC (as it travels between machines).
    #[must_use]
    pub fn with_crc(crc: u32) -> Check {
        Check((u64::from(MARK) << 32) | u64::from(crc))
    }

    /// A check with this CRC, or none (as it travels between machines, if it does).
    #[must_use]
    pub fn from_crc(crc: Option<u32>) -> Check {
        crc.map_or(Check::NONE, Check::with_crc)
    }

    /// Its CRC, if it is a check.
    #[must_use]
    pub fn value(self) -> Option<u32> {
        ((self.0 >> 32) as u32 == MARK).then_some(self.0 as u32)
    }

    /// As it is kept in shared memory.
    #[must_use]
    pub fn word(self) -> u64 {
        self.0
    }

    /// From what is kept in shared memory.
    #[must_use]
    pub fn from_word(word: u64) -> Check {
        Check(word)
    }

    /// Whether message `seq` of `topic`, stamped `stamp`, made of `bytes`, is the one
    /// this check was made of.
    #[must_use]
    pub fn verify(self, topic: u32, seq: u64, stamp: i64, bytes: &[u8]) -> Verdict {
        match self.value() {
            None => Verdict::Unchecked,
            Some(crc) if crc == Self::crc(topic, seq, stamp, bytes) => Verdict::Good,
            Some(_) => Verdict::Wrong,
        }
    }
}

/// The local check of the fields of a buffer header that decide how long its message lives
/// (D-166): its number, the monotonic time of its publication, the `valid_for` of its writer
/// and the nonce of its slot (the writer's generation). Always written; a reader refuses a
/// message whose header does not match, so that damage cannot make a value live longer.
#[must_use]
pub fn header_check(seq: u64, write_mono: u64, valid_for_ns: u64, nonce: u64) -> u64 {
    let mut head = [0u8; 32];
    head[..8].copy_from_slice(&seq.to_le_bytes());
    head[8..16].copy_from_slice(&write_mono.to_le_bytes());
    head[16..24].copy_from_slice(&valid_for_ns.to_le_bytes());
    head[24..].copy_from_slice(&nonce.to_le_bytes());
    Check::with_crc(crc32c(0, &head)).word()
}

/// What a check says of a message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// It is what its writer wrote.
    Good,
    /// It carries no check: its writer gives none.
    Unchecked,
    /// It is not what its writer wrote: damaged, of another topic, or another message.
    Wrong,
}

#[cfg(test)]
mod tests {
    use super::*;

    // A plain bit-by-bit CRC-32C, to check the tables against.
    fn slow(bytes: &[u8]) -> u32 {
        let mut c = !0u32;
        for &b in bytes {
            c ^= u32::from(b);
            for _ in 0..8 {
                c = if c & 1 != 0 { (c >> 1) ^ POLY } else { c >> 1 };
            }
        }
        !c
    }

    // Verifies SR-12.
    #[test]
    fn known_values() {
        // The check value of the standard (RFC 3720, B.4).
        assert_eq!(crc32c(0, b"123456789"), 0xE306_9283);
        assert_eq!(crc32c(0, b""), 0);
        assert_eq!(crc32c(0, &[0u8; 32]), 0x8A91_36AA);
        assert_eq!(crc32c(0, &[0xFFu8; 32]), 0x62A8_AB43);
        let ascending: Vec<u8> = (0..32).collect();
        assert_eq!(crc32c(0, &ascending), 0x46DD_794E);
    }

    #[test]
    fn every_length_and_alignment_agrees_with_the_plain_one() {
        let data: Vec<u8> = (0..300u32).map(|i| (i.wrapping_mul(2_654_435_761) >> 13) as u8).collect();
        for start in 0..9 {
            for len in 0..(data.len() - start) {
                let bytes = &data[start..start + len];
                assert_eq!(crc32c(0, bytes), slow(bytes), "start {start}, length {len}");
            }
        }
        // In pieces, the same as at once.
        let (a, b) = data.split_at(123);
        assert_eq!(crc32c(crc32c(0, a), b), crc32c(0, &data));
    }

    // Verifies SR-12.
    #[test]
    fn a_check_finds_every_change() {
        let topic = topic_id("/cmd_vel", &[7u8; 32]);
        let bytes: Vec<u8> = (0..48).collect();
        let check = Check::of(topic, 5, 1_000, &bytes);
        assert_eq!(check.verify(topic, 5, 1_000, &bytes), Verdict::Good);
        // Every bit of every byte.
        for i in 0..bytes.len() {
            for bit in 0..8 {
                let mut changed = bytes.clone();
                changed[i] ^= 1 << bit;
                assert_eq!(check.verify(topic, 5, 1_000, &changed), Verdict::Wrong, "byte {i}, bit {bit}");
            }
        }
        // What says which message it is.
        assert_eq!(check.verify(topic, 6, 1_000, &bytes), Verdict::Wrong, "another number");
        assert_eq!(check.verify(topic, 5, 1_001, &bytes), Verdict::Wrong, "another stamp");
        assert_eq!(check.verify(topic, 5, 1_000, &bytes[..47]), Verdict::Wrong, "shorter");
        let other = topic_id("/cmd_vel_safe", &[7u8; 32]);
        assert_eq!(check.verify(other, 5, 1_000, &bytes), Verdict::Wrong, "another topic, same type");
        assert_ne!(topic_id("/cmd_vel", &[8u8; 32]), topic, "another type");
        // An empty message is checked too.
        assert_eq!(Check::of(topic, 1, 0, &[]).verify(topic, 1, 0, &[]), Verdict::Good);
    }

    #[test]
    fn the_header_check_covers_what_decides_expiry() {
        let good = header_check(5, 1_000, 300, 77);
        assert_eq!(good, header_check(5, 1_000, 300, 77));
        assert_ne!(good, header_check(6, 1_000, 300, 77), "another number");
        assert_ne!(good, header_check(5, 1_001, 300, 77), "another write time");
        assert_ne!(good, header_check(5, 1_000, 301, 77), "another valid_for");
        assert_ne!(good, header_check(5, 1_000, 300, 78), "another writer");
        assert!(Check::from_word(good).value().is_some(), "marked as a check");
    }

    // Verifies SR-12.
    #[test]
    fn what_is_not_a_check_is_unsigned() {
        assert_eq!(Check::NONE.verify(1, 1, 1, b"x"), Verdict::Unchecked);
        assert_eq!(Check::NONE.value(), None);
        // A word without the mark, whatever its low half says.
        assert_eq!(Check::from_word(0x1234_5678_9ABC_DEF0).value(), None);
        let check = Check::with_crc(0xDEAD_BEEF);
        assert_eq!(check.value(), Some(0xDEAD_BEEF));
        assert_eq!(Check::from_word(check.word()), check);
        // The CRC of a check may be any value, zero and all ones too.
        assert_eq!(Check::with_crc(0).value(), Some(0));
        assert_eq!(Check::with_crc(u32::MAX).value(), Some(u32::MAX));
    }
}
