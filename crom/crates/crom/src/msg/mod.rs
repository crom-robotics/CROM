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

//! A few hand-written message types, enough for examples and interoperability
//! tests until message code is generated from the interface definitions.

pub mod cdr;
pub mod sensor;

use crate::{Message, MessageError};

fn encode_string<S: cdr::Sink>(s: &str, out: &mut S) -> Result<(), MessageError> {
    // Checked first, so that a refused message writes nothing.
    if s.as_bytes().contains(&0) {
        return Err(MessageError("a string cannot contain a NUL character".into()));
    }
    cdr::Writer::new(out).string(s)
}

fn decode_string(bytes: &[u8]) -> Result<String, MessageError> {
    decode_str(bytes).map(str::to_string)
}

fn decode_str(bytes: &[u8]) -> Result<&str, MessageError> {
    let short = || MessageError("truncated string message".into());
    if !matches!(bytes.get(..2), Some([0x00, 0x01])) {
        return Err(MessageError("not a little-endian CDR message".into()));
    }
    let len_bytes: [u8; 4] = bytes.get(4..8).and_then(|b| b.try_into().ok()).ok_or_else(short)?;
    let len = u32::from_le_bytes(len_bytes) as usize;
    let raw = bytes.get(8..8usize.checked_add(len).ok_or_else(short)?).ok_or_else(short)?;
    // The length counts a terminating NUL; zero means an empty string without one.
    let text = match raw.split_last() {
        None => raw,
        Some((0, text)) => text,
        Some(_) => return Err(MessageError("string without terminator".into())),
    };
    std::str::from_utf8(text).map_err(|_| MessageError("string is not UTF-8".into()))
}

macro_rules! string_message {
    ($(#[$doc:meta])* $name:ident, $ros_type:literal) => {
        $(#[$doc])*
        #[derive(Debug, Clone, PartialEq, Eq, Default)]
        pub struct $name {
            /// The text.
            pub data: String,
        }

        impl $name {
            /// A message with the given text.
            pub fn new(data: impl Into<String>) -> Self {
                $name { data: data.into() }
            }
        }

        impl Message for $name {
            const TYPE: &'static str = $ros_type;

            fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
                encode_string(&self.data, out)
            }

            fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
                Ok($name { data: decode_string(bytes)? })
            }

            fn decode_into(&mut self, bytes: &[u8]) -> Result<(), MessageError> {
                let text = decode_str(bytes)?;
                self.data.clear();
                self.data.push_str(text);
                Ok(())
            }

            const IN_PLACE: bool = true;

            fn encode_into(&self, buf: &mut [u8]) -> Result<usize, MessageError> {
                let mut sink = cdr::SliceSink::new(buf);
                encode_string(&self.data, &mut sink)?;
                Ok(cdr::Sink::position(&sink))
            }
        }
    };
}

string_message!(
    /// `std_msgs/msg/String`.
    StdString,
    "std_msgs/msg/String"
);
string_message!(
    /// `example_interfaces/msg/String`, the type of the ROS 2 demo talker and listener.
    ExampleString,
    "example_interfaces/msg/String"
);

#[cfg(test)]
mod tests {
    use super::*;
    use crom_idl::cdr::{Codec, Value};
    use crom_idl::{MemorySource, Registry};

    fn codec(ros_type: &str) -> Codec {
        let mut s = MemorySource::new();
        s.insert(ros_type, "string data");
        Codec::new(&mut Registry::new(s), ros_type).unwrap()
    }

    // The hand-written encoding must be exactly what the generic CDR codec produces.
    #[test]
    fn same_bytes_as_the_generic_codec() {
        for text in ["", "a", "Hello World: 3", "ñandú €", "with\nnewline", &"x".repeat(1000)] {
            let mut bytes = Vec::new();
            StdString::new(text).encode(&mut bytes).unwrap();
            let expected = codec(StdString::TYPE).encode(&Value::Struct(vec![Value::String(text.into())])).unwrap();
            assert_eq!(bytes, expected, "{text:?}");
            assert_eq!(StdString::decode(&bytes).unwrap().data, text);
            assert_eq!(ExampleString::decode(&bytes).unwrap(), ExampleString::new(text));
        }
        assert_eq!(StdString::default().data, "");
        assert_ne!(StdString::TYPE, ExampleString::TYPE);
    }

    #[test]
    fn bytes_from_a_ros_talker_decode() {
        let wire = [
            0x00, 0x01, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x48, 0x65, 0x6c, 0x6c, 0x6f, 0x20, 0x57, 0x6f, 0x72, 0x6c,
            0x64, 0x3a, 0x20, 0x33, 0x00,
        ];
        assert_eq!(ExampleString::decode(&wire).unwrap().data, "Hello World: 3");
        // Bytes after the message are ignored, as ROS leaves some.
        let mut padded = wire.to_vec();
        padded.extend_from_slice(&[0xaa; 5]);
        assert_eq!(ExampleString::decode(&padded).unwrap().data, "Hello World: 3");
    }

    #[test]
    fn malformed_input_is_an_error_not_a_panic() {
        let mut good = Vec::new();
        StdString::new("abc").encode(&mut good).unwrap();
        for cut in 0..good.len() {
            assert!(StdString::decode(&good[..cut]).is_err(), "cut at {cut}");
        }
        let with = |i: usize, v: u8| {
            let mut b = good.clone();
            b[i] = v;
            StdString::decode(&b)
        };
        assert!(with(0, 1).is_err(), "bad header");
        assert!(with(1, 0).is_err(), "big-endian is not handled here");
        assert!(with(11, b'x').is_err(), "missing terminator");
        assert!(with(8, 0xff).is_err(), "not UTF-8");
        assert!(with(7, 0xff).is_err(), "length beyond the buffer");
        let huge = [0, 1, 0, 0, 0xff, 0xff, 0xff, 0xff];
        assert!(StdString::decode(&huge).is_err());
        // Length zero: an empty string with no terminator.
        assert_eq!(StdString::decode(&[0, 1, 0, 0, 0, 0, 0, 0]).unwrap().data, "");
    }

    // Encoding into a buffer gives the same bytes, and reports the size when it does not fit.
    #[test]
    fn in_place_encoding() {
        for text in ["", "a", "Hello World: 3", "ñandú €"] {
            let m = StdString::new(text);
            let mut expected = Vec::new();
            m.encode(&mut expected).unwrap();
            let mut buf = vec![0xaa; expected.len() + 3];
            assert_eq!(m.encode_into(&mut buf), Ok(expected.len()));
            assert_eq!(buf[..expected.len()], expected[..]);
            assert_eq!(buf[expected.len()..], [0xaa; 3], "bytes past the message are untouched");
            // Every shorter buffer: the needed size comes back and nothing overflows.
            for short in 0..expected.len() {
                let mut small = vec![0u8; short];
                assert_eq!(m.encode_into(&mut small), Ok(expected.len()), "{text:?} into {short}");
            }
        }
        assert!(StdString::new("a\0").encode_into(&mut [0u8; 32]).is_err());
        const _: () = assert!(StdString::IN_PLACE && ExampleString::IN_PLACE);
    }

    #[test]
    fn text_with_nul_is_refused() {
        let mut out = Vec::new();
        assert!(StdString::new("a\0b").encode(&mut out).is_err());
        assert!(out.is_empty(), "nothing is written for a refused message");
    }
}

/// `rcl_interfaces/msg/Log`: a message of a node for people, as `/rosout` carries it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Log {
    /// When it was said, nanoseconds since the Unix epoch.
    pub stamp_ns: i64,
    /// How serious it is: 10 debug, 20 info, 30 warn, 40 error, 50 fatal.
    pub level: u8,
    /// The logger that said it: by convention, the node.
    pub name: String,
    /// The text.
    pub msg: String,
    /// Source file it comes from, if known.
    pub file: String,
    /// Function it comes from, if known.
    pub function: String,
    /// Line it comes from, if known.
    pub line: u32,
}

impl Log {
    fn write<S: cdr::Sink>(&self, out: &mut S) -> Result<(), MessageError> {
        // Checked first, so that a refused message writes nothing.
        if [&self.name, &self.msg, &self.file, &self.function].iter().any(|s| s.as_bytes().contains(&0)) {
            return Err(MessageError("a string cannot contain a NUL character".into()));
        }
        let mut w = cdr::Writer::new(out);
        // builtin_interfaces/Time: seconds and the nanoseconds within the second.
        w.i32(i32::try_from(self.stamp_ns.div_euclid(1_000_000_000)).unwrap_or(i32::MAX));
        w.u32(self.stamp_ns.rem_euclid(1_000_000_000) as u32);
        w.u8(self.level);
        w.string(&self.name)?;
        w.string(&self.msg)?;
        w.string(&self.file)?;
        w.string(&self.function)?;
        w.u32(self.line);
        Ok(())
    }
}

impl Message for Log {
    const TYPE: &'static str = "rcl_interfaces/msg/Log";
    const IN_PLACE: bool = true;

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        self.write(out)
    }

    fn encode_into(&self, buf: &mut [u8]) -> Result<usize, MessageError> {
        let mut sink = cdr::SliceSink::new(buf);
        self.write(&mut sink)?;
        Ok(cdr::Sink::position(&sink))
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let mut r = cdr::Reader::new(bytes)?;
        let (seconds, nanos) = (r.i32()?, r.u32()?);
        Ok(Log {
            stamp_ns: i64::from(seconds) * 1_000_000_000 + i64::from(nanos),
            level: r.u8()?,
            name: r.string()?,
            msg: r.string()?,
            file: r.string()?,
            function: r.string()?,
            line: r.u32()?,
        })
    }
}

/// What `example_interfaces/srv/AddTwoInts` asks: two numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AddTwoIntsRequest {
    /// The first number.
    pub a: i64,
    /// The second number.
    pub b: i64,
}

/// What `example_interfaces/srv/AddTwoInts` answers: their sum.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AddTwoIntsResponse {
    /// The sum.
    pub sum: i64,
}

impl Message for AddTwoIntsRequest {
    const TYPE: &'static str = "example_interfaces/srv/AddTwoInts_Request";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        let mut w = cdr::Writer::new(out);
        w.i64(self.a);
        w.i64(self.b);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let mut r = cdr::Reader::new(bytes)?;
        Ok(AddTwoIntsRequest { a: r.i64()?, b: r.i64()? })
    }
}

impl Message for AddTwoIntsResponse {
    const TYPE: &'static str = "example_interfaces/srv/AddTwoInts_Response";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        cdr::Writer::new(out).i64(self.sum);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        Ok(AddTwoIntsResponse { sum: cdr::Reader::new(bytes)?.i64()? })
    }
}

/// `example_interfaces/srv/AddTwoInts`: the service of the ROS 2 demos.
#[derive(Debug, Clone, Copy)]
pub struct AddTwoInts;

impl crate::Service for AddTwoInts {
    const TYPE: &'static str = "example_interfaces/srv/AddTwoInts";
    type Request = AddTwoIntsRequest;
    type Response = AddTwoIntsResponse;
}

/// What `example_interfaces/action/Fibonacci` asks for: how many numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FibonacciGoal {
    /// How many numbers of the sequence, after the first two.
    pub order: i32,
}

/// The numbers of the Fibonacci sequence: the result of the action, and the news while
/// it is being computed.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct FibonacciSequence {
    /// The numbers so far.
    pub sequence: Vec<i32>,
}

impl Message for FibonacciGoal {
    const TYPE: &'static str = "example_interfaces/action/Fibonacci_Goal";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        cdr::Writer::new(out).i32(self.order);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        Ok(FibonacciGoal { order: cdr::Reader::new(bytes)?.i32()? })
    }
}

impl FibonacciSequence {
    fn write(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        let mut w = cdr::Writer::new(out);
        w.len(self.sequence.len())?;
        self.sequence.iter().for_each(|n| w.i32(*n));
        Ok(())
    }

    fn read(bytes: &[u8]) -> Result<Self, MessageError> {
        let mut r = cdr::Reader::new(bytes)?;
        let count = r.count(4)?;
        Ok(FibonacciSequence { sequence: (0..count).map(|_| r.i32()).collect::<Result<_, _>>()? })
    }
}

/// The result of `example_interfaces/action/Fibonacci`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct FibonacciResult(pub FibonacciSequence);

/// The news of `example_interfaces/action/Fibonacci` while a goal is pursued.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct FibonacciFeedback(pub FibonacciSequence);

impl Message for FibonacciResult {
    const TYPE: &'static str = "example_interfaces/action/Fibonacci_Result";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        self.0.write(out)
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        FibonacciSequence::read(bytes).map(FibonacciResult)
    }
}

impl Message for FibonacciFeedback {
    const TYPE: &'static str = "example_interfaces/action/Fibonacci_Feedback";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        self.0.write(out)
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        FibonacciSequence::read(bytes).map(FibonacciFeedback)
    }
}

/// `example_interfaces/action/Fibonacci`: the action of the ROS 2 tutorials.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fibonacci;

impl crate::Action for Fibonacci {
    const TYPE: &'static str = "example_interfaces/action/Fibonacci";
    type Goal = FibonacciGoal;
    type Result = FibonacciResult;
    type Feedback = FibonacciFeedback;
}
