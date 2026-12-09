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

//! Generated Rust code for every installed ROS interface, compiled for real.
//!
//! This crate exists to prove two things the generator's unit tests cannot:
//! that its output compiles for every interface of a ROS installation, and
//! that the compiled code reads and writes what ROS itself writes.

use crom::{Message, Viewable};
use std::fmt::Debug;

/// The generated modules: `generated::<package>::<msg|srv|action>::<Name>`.
pub mod generated {
    include!(concat!(env!("OUT_DIR"), "/crom_messages.rs"));
}

include!(concat!(env!("OUT_DIR"), "/dispatch.rs"));

/// Decodes `bytes` as `T` and re-encodes it every way the type offers, checking
/// that they agree. Returns the re-encoded message.
pub fn check_type<T>(bytes: &[u8]) -> Result<Vec<u8>, String>
where
    T: Message + Viewable + PartialEq + Debug + Default,
{
    let value = T::decode(bytes).map_err(|e| format!("decode: {e}"))?;
    let mut encoded = Vec::new();
    value.encode(&mut encoded).map_err(|e| format!("encode: {e}"))?;

    // In place, into a buffer of the exact size and into one too small.
    let mut exact = vec![0xaau8; encoded.len()];
    let n = value.encode_into(&mut exact).map_err(|e| format!("encode_into: {e}"))?;
    if n != encoded.len() || exact != encoded {
        return Err("encode_into differs from encode".into());
    }
    let mut short = vec![0u8; encoded.len() / 2];
    if value.encode_into(&mut short).map_err(|e| format!("encode_into (short): {e}"))? != encoded.len() {
        return Err("encode_into into a short buffer reports another size".into());
    }
    if !T::IN_PLACE {
        return Err("generated types must encode in place".into());
    }

    // What we wrote reads back as the same value, also through a view.
    let again = T::decode(&encoded).map_err(|e| format!("decode of our own bytes: {e}"))?;
    if again != value {
        return Err(format!("round trip changed the value: {value:?} != {again:?}"));
    }
    T::view(bytes).map_err(|e| format!("view: {e}"))?;
    T::view(&encoded).map_err(|e| format!("view of our own bytes: {e}"))?;

    // The default value is a valid message too.
    let mut default_bytes = Vec::new();
    let default = T::default();
    default.encode(&mut default_bytes).map_err(|e| format!("encode of the default: {e}"))?;
    if T::decode(&default_bytes).map_err(|e| format!("decode of the default: {e}"))? != default {
        return Err("the default value does not round trip".into());
    }

    // Decoded into a value that held something else, larger or smaller, reusing what it
    // has: the same value as decoding anew.
    let mut reused = T::default();
    reused.decode_into(bytes).map_err(|e| format!("decode_into a default: {e}"))?;
    if reused != value {
        return Err(format!("decode_into a default differs: {reused:?} != {value:?}"));
    }
    reused.decode_into(&default_bytes).map_err(|e| format!("decode_into, shrinking: {e}"))?;
    if reused != default {
        return Err(format!("decode_into, shrinking, differs: {reused:?} != {default:?}"));
    }
    reused.decode_into(&encoded).map_err(|e| format!("decode_into, growing: {e}"))?;
    if reused != value {
        return Err(format!("decode_into, growing, differs: {reused:?} != {value:?}"));
    }
    reused.decode_into(bytes).map_err(|e| format!("decode_into the same: {e}"))?;
    if reused != value {
        return Err("decode_into the same message twice differs".into());
    }
    Ok(encoded)
}
