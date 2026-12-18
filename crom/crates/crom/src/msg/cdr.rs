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

//! CDR writer and reader used by message code, hand-written or generated.
//! Alignment is relative to the end of the 4-byte encapsulation header.
//!
//! This is support code for generated messages, not an API to program against:
//! it may change with the generator.

use crate::MessageError;
use crom_idl::cdr::HEADER_LE;

/// Where encoded bytes go.
pub trait Sink {
    /// Bytes written so far.
    fn position(&self) -> usize;
    /// Appends bytes.
    fn put(&mut self, bytes: &[u8]);
}

impl Sink for Vec<u8> {
    fn position(&self) -> usize {
        self.len()
    }

    fn put(&mut self, bytes: &[u8]) {
        self.extend_from_slice(bytes);
    }
}

/// A fixed buffer. Keeps counting past its end without writing, so the caller
/// learns the size the message needs even when it does not fit.
pub struct SliceSink<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> SliceSink<'a> {
    /// A sink over `buf`.
    pub fn new(buf: &'a mut [u8]) -> Self {
        SliceSink { buf, pos: 0 }
    }
}

impl Sink for SliceSink<'_> {
    fn position(&self) -> usize {
        self.pos
    }

    fn put(&mut self, bytes: &[u8]) {
        if let Some(dst) = self.pos.checked_add(bytes.len()).and_then(|end| self.buf.get_mut(self.pos..end)) {
            dst.copy_from_slice(bytes);
        }
        self.pos = self.pos.saturating_add(bytes.len());
    }
}

/// Writes CDR fields in order.
pub struct Writer<'a, S: Sink> {
    out: &'a mut S,
    start: usize,
}

impl<'a, S: Sink> Writer<'a, S> {
    /// Starts a message: writes the header.
    pub fn new(out: &'a mut S) -> Self {
        out.put(&HEADER_LE);
        let start = out.position();
        Writer { out, start }
    }

    fn align(&mut self, n: usize) {
        const ZEROS: [u8; 8] = [0; 8];
        let pad = (n - (self.out.position() - self.start) % n) % n;
        self.out.put(&ZEROS[..pad]);
    }

    /// `uint8`, `byte` or `char`.
    pub fn u8(&mut self, v: u8) {
        self.out.put(&[v]);
    }

    /// `int8`.
    pub fn i8(&mut self, v: i8) {
        self.out.put(&v.to_le_bytes());
    }

    /// `bool`.
    pub fn bool(&mut self, v: bool) {
        self.out.put(&[v as u8]);
    }

    /// `uint16`.
    pub fn u16(&mut self, v: u16) {
        self.align(2);
        self.out.put(&v.to_le_bytes());
    }

    /// `int16`.
    pub fn i16(&mut self, v: i16) {
        self.align(2);
        self.out.put(&v.to_le_bytes());
    }

    /// `uint32`.
    pub fn u32(&mut self, v: u32) {
        self.align(4);
        self.out.put(&v.to_le_bytes());
    }

    /// `int32`.
    pub fn i32(&mut self, v: i32) {
        self.align(4);
        self.out.put(&v.to_le_bytes());
    }

    /// `uint64`.
    pub fn u64(&mut self, v: u64) {
        self.align(8);
        self.out.put(&v.to_le_bytes());
    }

    /// `int64`.
    pub fn i64(&mut self, v: i64) {
        self.align(8);
        self.out.put(&v.to_le_bytes());
    }

    /// `float32`.
    pub fn f32(&mut self, v: f32) {
        self.align(4);
        self.out.put(&v.to_le_bytes());
    }

    /// `float64`.
    pub fn f64(&mut self, v: f64) {
        self.align(8);
        self.out.put(&v.to_le_bytes());
    }

    /// Bytes without a length prefix: a fixed array of `uint8`.
    pub fn raw(&mut self, b: &[u8]) {
        self.out.put(b);
    }

    /// Checks a sequence or string against its declared bound.
    pub fn bound(&self, len: usize, bound: u64, what: &str) -> Result<(), MessageError> {
        if len as u64 > bound {
            return Err(MessageError(format!("{what}: length {len} exceeds the bound {bound}")));
        }
        Ok(())
    }

    /// Checks that a fixed array has its declared length.
    pub fn exact(&self, len: usize, expected: u64, what: &str) -> Result<(), MessageError> {
        if len as u64 != expected {
            return Err(MessageError(format!("{what}: length {len}, expected {expected}")));
        }
        Ok(())
    }

    /// Length prefix of a sequence.
    pub fn len(&mut self, n: usize) -> Result<(), MessageError> {
        self.u32(u32::try_from(n).map_err(|_| MessageError("sequence too long for CDR".into()))?);
        Ok(())
    }

    /// `string`.
    pub fn string(&mut self, s: &str) -> Result<(), MessageError> {
        text(s.as_bytes())?;
        self.len(s.len() + 1)?;
        self.out.put(s.as_bytes());
        self.out.put(&[0]);
        Ok(())
    }

    /// `wstring`: the count of its UTF-16 units, then each one in four bytes (as ROS 2
    /// puts it on the wire).
    pub fn wstring(&mut self, s: &str) -> Result<(), MessageError> {
        text(s.as_bytes())?;
        self.len(s.encode_utf16().count())?;
        for unit in s.encode_utf16() {
            self.out.put(&u32::from(unit).to_le_bytes());
        }
        Ok(())
    }

    /// A sequence of `uint8`: length prefix and bytes.
    pub fn bytes(&mut self, b: &[u8]) -> Result<(), MessageError> {
        self.len(b.len())?;
        self.out.put(b);
        Ok(())
    }
}

/// Reads CDR fields in order, borrowing from the message.
pub struct Reader<'a> {
    body: &'a [u8],
    pos: usize,
}

fn short() -> MessageError {
    MessageError("truncated message".into())
}

impl<'a> Reader<'a> {
    /// Checks the header and positions at the first field.
    pub fn new(bytes: &'a [u8]) -> Result<Self, MessageError> {
        match bytes.get(..4) {
            Some([0x00, 0x01, _, _]) => Ok(Reader { body: &bytes[4..], pos: 0 }),
            _ => Err(MessageError("not a little-endian CDR message".into())),
        }
    }

    fn take(&mut self, n: usize, align: usize) -> Result<&'a [u8], MessageError> {
        let start = self.pos.checked_add((align - self.pos % align) % align).ok_or_else(short)?;
        let end = start.checked_add(n).ok_or_else(short)?;
        let slice = self.body.get(start..end).ok_or_else(short)?;
        self.pos = end;
        Ok(slice)
    }

    /// `uint8`, `byte` or `char`.
    pub fn u8(&mut self) -> Result<u8, MessageError> {
        Ok(self.take(1, 1)?[0])
    }

    /// `int8`.
    pub fn i8(&mut self) -> Result<i8, MessageError> {
        Ok(self.take(1, 1)?[0] as i8)
    }

    /// `uint16`.
    pub fn u16(&mut self) -> Result<u16, MessageError> {
        let b = self.take(2, 2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    /// `int16`.
    pub fn i16(&mut self) -> Result<i16, MessageError> {
        Ok(self.u16()? as i16)
    }

    /// `uint64`.
    pub fn u64(&mut self) -> Result<u64, MessageError> {
        let b = self.take(8, 8)?;
        Ok(u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
    }

    /// `int64`.
    pub fn i64(&mut self) -> Result<i64, MessageError> {
        Ok(self.u64()? as i64)
    }

    /// `float32`.
    pub fn f32(&mut self) -> Result<f32, MessageError> {
        Ok(f32::from_bits(self.u32()?))
    }

    /// `float64`.
    pub fn f64(&mut self) -> Result<f64, MessageError> {
        Ok(f64::from_bits(self.u64()?))
    }

    /// `n` bytes without a length prefix: a fixed array of `uint8`.
    pub fn raw(&mut self, n: usize) -> Result<&'a [u8], MessageError> {
        self.take(n, 1)
    }

    /// Length prefix of a sequence whose elements take at least `min_size` bytes
    /// each. Refuses counts the rest of the message cannot hold, before any allocation.
    pub fn count(&mut self, min_size: usize) -> Result<usize, MessageError> {
        let n = self.u32()? as usize;
        if n > self.remaining() / min_size.max(1) {
            return Err(short());
        }
        Ok(n)
    }

    /// Checks a decoded length against its declared bound.
    pub fn bound(&self, len: usize, bound: u64, what: &str) -> Result<(), MessageError> {
        if len as u64 > bound {
            return Err(MessageError(format!("{what}: length {len} exceeds the bound {bound}")));
        }
        Ok(())
    }

    /// `bool`.
    pub fn bool(&mut self) -> Result<bool, MessageError> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(MessageError("invalid boolean".into())),
        }
    }

    /// `uint32`.
    pub fn u32(&mut self) -> Result<u32, MessageError> {
        let b = self.take(4, 4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    /// `int32`.
    pub fn i32(&mut self) -> Result<i32, MessageError> {
        Ok(self.u32()? as i32)
    }

    /// `string`, copied.
    pub fn string(&mut self) -> Result<String, MessageError> {
        self.str().map(str::to_string)
    }

    /// A string borrowed from the message.
    pub fn str(&mut self) -> Result<&'a str, MessageError> {
        let len = self.u32()? as usize;
        let raw = self.take(len, 1)?;
        // The length counts a terminating NUL; zero means an empty string without one.
        let text = match raw.split_last() {
            None => raw,
            Some((0, text)) => text,
            Some(_) => return Err(MessageError("string without terminator".into())),
        };
        self::text(text)
    }

    /// `wstring`: UTF-16 units of four bytes each, decoded (it cannot be borrowed).
    pub fn wstring(&mut self) -> Result<String, MessageError> {
        let units = self.u32()? as usize;
        if units > self.remaining() / 4 {
            return Err(MessageError("the message is truncated".into()));
        }
        let mut code = Vec::with_capacity(units);
        for _ in 0..units {
            let unit = self.u32()?;
            code.push(u16::try_from(unit).map_err(|_| MessageError(format!("{unit:#x} is not a UTF-16 unit")))?);
        }
        let s = String::from_utf16(&code).map_err(|_| MessageError("a wstring that is not UTF-16".into()))?;
        text(s.as_bytes())?;
        Ok(s)
    }

    /// A sequence of `uint8`, borrowed.
    pub fn bytes(&mut self) -> Result<&'a [u8], MessageError> {
        let len = self.u32()? as usize;
        self.take(len, 1)
    }

    /// Bytes left, to reject element counts the buffer cannot hold.
    pub fn remaining(&self) -> usize {
        self.body.len() - self.pos
    }
}

/// The one rule for the text of a CDR string ([`crom_idl::cdr::text`]): UTF-8 without NUL.
pub fn text(bytes: &[u8]) -> Result<&str, MessageError> {
    crom_idl::cdr::text(bytes).map_err(|e| MessageError(e.into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Writes one of each into a vector and into a slice; both must agree.
    fn write_all<S: Sink>(out: &mut S) -> Result<(), MessageError> {
        let mut w = Writer::new(out);
        w.bool(true);
        w.u8(0xab);
        w.i8(-2);
        w.u16(0x1234);
        w.i16(-3);
        w.u32(0xdead_beef);
        w.i32(-4);
        w.u8(1);
        w.u64(0x0102_0304_0506_0708);
        w.i64(-5);
        w.f32(1.5);
        w.f64(-2.25);
        w.string("ñu")?;
        w.bytes(&[9, 8, 7])?;
        w.raw(&[6, 5]);
        w.len(3)?;
        Ok(())
    }

    // A wstring as ROS 2 puts it: its UTF-16 units, four bytes each, after their count.
    #[test]
    fn a_wstring_is_written_and_read_as_ros_2_puts_it() {
        let mut bytes = Vec::new();
        let mut w = Writer::new(&mut bytes);
        w.u8(1);
        w.wstring("a😀").unwrap();
        assert!(w.wstring("a\0b").is_err(), "the rule of every text: no NUL");
        assert_eq!(
            bytes[4..],
            [1, 0, 0, 0, 3, 0, 0, 0, 0x61, 0, 0, 0, 0x3d, 0xd8, 0, 0, 0, 0xde, 0, 0],
            "aligned count of units, then each unit"
        );
        let mut r = Reader::new(&bytes).unwrap();
        assert_eq!(r.u8().unwrap(), 1);
        assert_eq!(r.wstring().unwrap(), "a😀");
        // Not a unit, half a pair, more units than bytes: errors, never a panic.
        for body in [&[1, 0, 0, 0, 0, 0, 1, 0][..], &[1, 0, 0, 0, 0x3d, 0xd8, 0, 0], &[9, 0, 0, 0, 0x61, 0, 0, 0]] {
            let mut message = HEADER_LE.to_vec();
            message.extend_from_slice(body);
            assert!(Reader::new(&message).unwrap().wstring().is_err(), "{body:?}");
        }
    }

    #[test]
    fn every_primitive_round_trips_with_its_alignment() {
        let mut bytes = Vec::new();
        write_all(&mut bytes).unwrap();
        // Hand-computed layout of the first fields: header, bool, u8, i8, pad, u16, i16, u32, i32, u8, pad(7), u64.
        assert_eq!(bytes[..4], HEADER_LE);
        assert_eq!(bytes[4..8], [1, 0xab, 0xfe, 0]);
        assert_eq!(bytes[8..12], [0x34, 0x12, 0xfd, 0xff]);
        assert_eq!(bytes[12..16], 0xdead_beefu32.to_le_bytes());
        assert_eq!(bytes[16..20], (-4i32).to_le_bytes());
        assert_eq!(bytes[20..28], [1, 0, 0, 0, 0, 0, 0, 0], "padding before a 64-bit value is zero");
        assert_eq!(bytes[28..36], 0x0102_0304_0506_0708u64.to_le_bytes());

        let mut r = Reader::new(&bytes).unwrap();
        assert!(r.bool().unwrap());
        assert_eq!(r.u8().unwrap(), 0xab);
        assert_eq!(r.i8().unwrap(), -2);
        assert_eq!(r.u16().unwrap(), 0x1234);
        assert_eq!(r.i16().unwrap(), -3);
        assert_eq!(r.u32().unwrap(), 0xdead_beef);
        assert_eq!(r.i32().unwrap(), -4);
        assert_eq!(r.u8().unwrap(), 1);
        assert_eq!(r.u64().unwrap(), 0x0102_0304_0506_0708);
        assert_eq!(r.i64().unwrap(), -5);
        assert_eq!(r.f32().unwrap(), 1.5);
        assert_eq!(r.f64().unwrap(), -2.25);
        assert_eq!(r.str().unwrap(), "ñu");
        assert_eq!(r.bytes().unwrap(), [9, 8, 7]);
        assert_eq!(r.raw(2).unwrap(), [6, 5]);
        assert_eq!(r.u32().unwrap(), 3);
        assert_eq!(r.remaining(), 0);
        assert!(r.u8().is_err(), "nothing left");
    }

    #[test]
    fn slice_sink_matches_the_vector_and_counts_past_its_end() {
        let mut expected = Vec::new();
        write_all(&mut expected).unwrap();
        let mut buf = vec![0xeeu8; expected.len() + 4];
        let mut sink = SliceSink::new(&mut buf);
        write_all(&mut sink).unwrap();
        assert_eq!(sink.position(), expected.len());
        assert_eq!(buf[..expected.len()], expected[..]);
        assert_eq!(buf[expected.len()..], [0xee; 4]);
        // Too small, at every size: the needed length still comes out and nothing is written past the end.
        for size in 0..expected.len() {
            let mut small = vec![0xeeu8; size + 2];
            let mut sink = SliceSink::new(&mut small[..size]);
            write_all(&mut sink).unwrap();
            assert_eq!(sink.position(), expected.len(), "size {size}");
            assert_eq!(small[size..], [0xee; 2], "size {size}: wrote past the buffer");
        }
    }

    #[test]
    fn extreme_values() {
        let mut bytes = Vec::new();
        let mut w = Writer::new(&mut bytes);
        w.i8(i8::MIN);
        w.u16(u16::MAX);
        w.i16(i16::MIN);
        w.i64(i64::MIN);
        w.u64(u64::MAX);
        w.f32(f32::NAN);
        w.f64(f64::NEG_INFINITY);
        let mut r = Reader::new(&bytes).unwrap();
        assert_eq!(r.i8().unwrap(), i8::MIN);
        assert_eq!(r.u16().unwrap(), u16::MAX);
        assert_eq!(r.i16().unwrap(), i16::MIN);
        assert_eq!(r.i64().unwrap(), i64::MIN);
        assert_eq!(r.u64().unwrap(), u64::MAX);
        assert_eq!(r.f32().unwrap().to_bits(), f32::NAN.to_bits(), "the bits of a NaN are kept");
        assert_eq!(r.f64().unwrap(), f64::NEG_INFINITY);
    }

    #[test]
    fn bounds_and_counts() {
        let mut bytes = Vec::new();
        let w = Writer::new(&mut bytes);
        assert!(w.bound(3, 3, "f").is_ok());
        assert_eq!(w.bound(4, 3, "f").unwrap_err().0, "f: length 4 exceeds the bound 3");
        assert!(w.exact(3, 3, "f").is_ok());
        assert_eq!(w.exact(2, 3, "f").unwrap_err().0, "f: length 2, expected 3");

        // A count the rest of the message cannot hold is refused before allocating.
        let mut msg = HEADER_LE.to_vec();
        msg.extend_from_slice(&5u32.to_le_bytes());
        msg.extend_from_slice(&[0; 20]);
        assert_eq!(Reader::new(&msg).unwrap().count(4).unwrap(), 5);
        assert!(Reader::new(&msg).unwrap().count(5).is_err(), "5 elements of 5 bytes do not fit in 20");
        assert_eq!(Reader::new(&msg).unwrap().count(0).unwrap(), 5, "a zero size is treated as one byte");
        let mut huge = HEADER_LE.to_vec();
        huge.extend_from_slice(&u32::MAX.to_le_bytes());
        assert!(Reader::new(&huge).unwrap().count(1).is_err());
        let r = Reader::new(&msg).unwrap();
        assert!(r.bound(1, 1, "g").is_ok());
        assert!(r.bound(2, 1, "g").is_err());
    }

    #[test]
    fn malformed_input() {
        for bad in [&[][..], &[0, 1, 0], &[0, 0, 0, 0], &[1, 1, 0, 0]] {
            assert!(Reader::new(bad).is_err(), "{bad:?}");
        }
        let with = |body: &[u8]| {
            let mut m = HEADER_LE.to_vec();
            m.extend_from_slice(body);
            m
        };
        assert!(Reader::new(&with(&[2])).unwrap().bool().is_err(), "a boolean is 0 or 1");
        assert!(Reader::new(&with(&[1, 0, 0])).unwrap().u32().is_err(), "truncated");
        assert!(Reader::new(&with(&[0; 7])).unwrap().u64().is_err());
        assert!(Reader::new(&with(&[1])).unwrap().u16().is_err());
        assert!(Reader::new(&with(&[9, 0, 0, 0, b'a'])).unwrap().str().is_err(), "length beyond the message");
        assert!(Reader::new(&with(&[2, 0, 0, 0, b'a', b'b'])).unwrap().str().is_err(), "no terminator");
        assert!(Reader::new(&with(&[2, 0, 0, 0, 0xff, 0])).unwrap().str().is_err(), "not UTF-8");
        assert_eq!(Reader::new(&with(&[0, 0, 0, 0])).unwrap().str().unwrap(), "", "length zero is an empty string");
        assert!(Reader::new(&with(&[3, 0, 0, 0, 1])).unwrap().bytes().is_err());
        assert!(Reader::new(&with(&[1, 2])).unwrap().raw(3).is_err());
        let mut out = Vec::new();
        assert!(Writer::new(&mut out).string("a\0b").is_err());
    }
}
