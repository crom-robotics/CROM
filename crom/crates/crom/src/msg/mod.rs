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

//! What the core itself encodes: CDR (`cdr`) and `rcl_interfaces/msg/Log` for `/rosout`.
//! The types of ROS 2 interfaces come from the crates `crom_<package>` (D-136).

pub mod cdr;

use crate::{Message, MessageError};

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
        for text in [&self.name, &self.msg, &self.file, &self.function] {
            cdr::text(text.as_bytes())?;
        }
        let mut w = cdr::Writer::new(out);
        // builtin_interfaces/Time: seconds and the nanoseconds within the second.
        let (sec, nanosec) = crate::time::ns_to_msg(self.stamp_ns);
        w.i32(sec);
        w.u32(nanosec);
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
