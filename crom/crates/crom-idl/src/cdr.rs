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

//! CDR (XCDR1) encoding and decoding of ROS 2 messages, driven by the type
//! definition at run time.
//!
//! This is the generic path used by tools and by the gateway for types without
//! generated code. It is not the fast path: it allocates.

use crate::{Arity, BaseType, Error, Primitive, Registry, Source};
use std::fmt;

/// The one rule for the text of a CDR string, for every language and both directions
/// (the C interface gives it to the others): UTF-8 without NUL, which would end it early
/// for whoever reads it as a C string. `Err` says which of the two it broke.
pub fn text(bytes: &[u8]) -> Result<&str, &'static str> {
    if bytes.contains(&0) {
        return Err("a string cannot contain a NUL character");
    }
    std::str::from_utf8(bytes).map_err(|_| "string is not UTF-8")
}

/// Encapsulation header of little-endian plain CDR, as ROS 2 writes it.
pub const HEADER_LE: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

/// A message value.
#[derive(Debug, Clone, PartialEq)]
#[allow(missing_docs)]
pub enum Value {
    Bool(bool),
    I8(i8),
    /// Also `byte` and `char`.
    U8(u8),
    I16(i16),
    U16(u16),
    I32(i32),
    U32(u32),
    I64(i64),
    U64(u64),
    F32(f32),
    F64(f64),
    String(String),
    /// Array or sequence of `uint8`, `byte` or `char`.
    Bytes(Vec<u8>),
    /// Any other array or sequence.
    List(Vec<Value>),
    /// Fields in declaration order; empty for a structure without members.
    Struct(Vec<Value>),
}

/// CDR errors. `at` is the dotted path of the offending field.
#[derive(Debug, Clone, PartialEq)]
pub enum CdrError {
    /// The type could not be resolved.
    Idl(Error),
    /// Missing or unknown encapsulation header.
    BadHeader,
    /// The buffer ends before the value does.
    Truncated {
        /// Field being read.
        at: String,
    },
    /// A boolean that is neither 0 nor 1.
    InvalidBool {
        /// Field being read.
        at: String,
    },
    /// A string without terminator or that is not UTF-8.
    InvalidString {
        /// Field being read.
        at: String,
    },
    /// The value does not have the shape of the type.
    TypeMismatch {
        /// Field being written.
        at: String,
        /// What the type requires.
        expected: String,
    },
    /// Wrong array length, or a bound exceeded.
    Length {
        /// Field involved.
        at: String,
        /// Maximum or exact length allowed.
        limit: u64,
        /// Length found.
        found: u64,
    },
}

impl fmt::Display for CdrError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CdrError::Idl(e) => write!(f, "{e}"),
            CdrError::BadHeader => write!(f, "missing or unknown CDR header"),
            CdrError::Truncated { at } => write!(f, "{at}: buffer too short"),
            CdrError::InvalidBool { at } => write!(f, "{at}: invalid boolean"),
            CdrError::InvalidString { at } => write!(f, "{at}: invalid string"),
            CdrError::TypeMismatch { at, expected } => write!(f, "{at}: expected {expected}"),
            CdrError::Length { at, limit, found } => write!(f, "{at}: length {found}, limit {limit}"),
        }
    }
}

impl std::error::Error for CdrError {}

impl From<Error> for CdrError {
    fn from(e: Error) -> Self {
        CdrError::Idl(e)
    }
}

#[derive(Debug, Clone)]
enum Elem {
    Prim(Primitive),
    Str(Option<u64>),
    // A wstring: UTF-16 units of 4 bytes each, after their count (what ROS 2 puts on the
    // wire); a bound counts those units.
    WStr(Option<u64>),
    // The full name of the type, and its fields.
    Struct(String, Vec<(String, Slot)>),
}

#[derive(Debug, Clone)]
struct Slot {
    elem: Elem,
    arity: Arity,
}

impl Elem {
    // Lower bound of the encoded size of one element; guards sequence counts.
    fn min_size(&self) -> usize {
        match self {
            Elem::Prim(p) => p.size(),
            Elem::Str(_) | Elem::WStr(_) => 4,
            Elem::Struct(..) => 1,
        }
    }

    fn is_byte(&self) -> bool {
        matches!(self, Elem::Prim(Primitive::Uint8 | Primitive::Byte | Primitive::Char))
    }
}

/// Encoder and decoder for one message type.
#[derive(Debug, Clone)]
pub struct Codec {
    type_name: String,
    fields: Vec<(String, Slot)>,
}

impl Codec {
    /// Resolves `type_name` and everything it contains.
    pub fn new<S: Source>(registry: &mut Registry<S>, type_name: &str) -> Result<Self, CdrError> {
        // Rejects cycles and missing types before the recursive walk.
        registry.description(type_name)?;
        let fields = plan(registry, type_name, type_name)?;
        Ok(Codec { type_name: type_name.to_string(), fields })
    }

    /// The type this codec handles.
    pub fn type_name(&self) -> &str {
        &self.type_name
    }

    /// Encodes a value, header included.
    pub fn encode(&self, value: &Value) -> Result<Vec<u8>, CdrError> {
        let mut w = Writer { buf: HEADER_LE.to_vec() };
        let mut path = vec![self.type_name.as_str()];
        write_struct(&mut w, &self.fields, value, &mut path)?;
        Ok(w.buf)
    }

    /// The value of this type with nothing in it: numbers at zero, texts and sequences
    /// empty, arrays full of zeros.
    pub fn zero(&self) -> Value {
        zero_struct(&self.fields)
    }

    /// Decodes a message, header included. Accepts both byte orders.
    ///
    /// Bytes after the last field are ignored: ROS 2 sizes some buffers from an
    /// estimate and leaves unused bytes at the end.
    pub fn decode(&self, bytes: &[u8]) -> Result<Value, CdrError> {
        self.decode_prefix(bytes).map(|(v, _)| v)
    }

    /// Where each structure of type `type_name` (a full name, `std_msgs/msg/Header`) starts
    /// in the bytes of a message, header included, in the order they come: the offset of
    /// its first field. Nothing is decoded or copied. A message that does not hold it gives
    /// an empty list; one that is cut short, an error.
    pub fn find(&self, bytes: &[u8], type_name: &str) -> Result<Vec<usize>, CdrError> {
        let big_endian = match bytes.get(..4) {
            Some([0x00, 0x00, _, _]) => true,
            Some([0x00, 0x01, _, _]) => false,
            _ => return Err(CdrError::BadHeader),
        };
        let mut r = Reader { buf: &bytes[4..], pos: 0, big_endian };
        let mut walk = Walk { target: type_name, pending: false, found: Vec::new() };
        let mut path = vec![self.type_name.as_str()];
        if self.type_name == type_name {
            walk.pending = true;
        }
        walk.fields(&mut r, &self.fields, &mut path)?;
        Ok(walk.found)
    }

    /// Whether `bytes` decode as this type, header included, without decoding them: what
    /// [`Codec::decode`] accepts, and the same error when it does not. Nothing is allocated
    /// for a message that is good (D-166: the core checks what a binding will decode).
    pub fn validate(&self, bytes: &[u8]) -> Result<(), CdrError> {
        let big_endian = match bytes.get(..4) {
            Some([0x00, 0x00, _, _]) => true,
            Some([0x00, 0x01, _, _]) => false,
            _ => return Err(CdrError::BadHeader),
        };
        let mut r = Reader { buf: &bytes[4..], pos: 0, big_endian };
        // Where it failed is found again by decoding: only for a message that is bad.
        check_struct(&mut r, &self.fields).map_err(|e| self.decode(bytes).err().unwrap_or(e))
    }

    /// Like [`Codec::decode`], also returning how many bytes the message took.
    pub fn decode_prefix(&self, bytes: &[u8]) -> Result<(Value, usize), CdrError> {
        let big_endian = match bytes.get(..4) {
            Some([0x00, 0x00, _, _]) => true,
            Some([0x00, 0x01, _, _]) => false,
            _ => return Err(CdrError::BadHeader),
        };
        let mut r = Reader { buf: &bytes[4..], pos: 0, big_endian };
        let mut path = vec![self.type_name.as_str()];
        let v = read_struct(&mut r, &self.fields, &mut path)?;
        Ok((v, 4 + r.pos))
    }
}

// The largest an encoding can be, without its header: where it is exactly (while nothing
// before it varies), and how far it can reach.
#[derive(Debug, Clone, Copy)]
struct Bound {
    exact: Option<u64>,
    max: u64,
}

impl Bound {
    fn align(&mut self, to: u64) {
        match self.exact {
            Some(at) => {
                let aligned = at.div_ceil(to) * to;
                (self.exact, self.max) = (Some(aligned), aligned);
            }
            // Not known exactly: the largest padding it could take.
            None => self.max += to - 1,
        }
    }

    fn fixed(&mut self, n: u64) {
        self.exact = self.exact.map(|at| at + n);
        self.max += n;
    }

    fn up_to(&mut self, n: u64) {
        self.exact = None;
        self.max += n;
    }

    fn fields(&mut self, fields: &[(String, Slot)]) -> Option<()> {
        if fields.is_empty() {
            // Placeholder member of an empty structure.
            self.fixed(1);
        }
        fields.iter().try_for_each(|(_, slot)| self.slot(slot))
    }

    fn slot(&mut self, slot: &Slot) -> Option<()> {
        let count = match slot.arity {
            Arity::Single => return self.elem(&slot.elem),
            Arity::UnboundedSequence => return None,
            Arity::Array(n) => n,
            Arity::BoundedSequence(n) => {
                self.align(4);
                self.fixed(4);
                // How many there are varies: what follows is not known exactly.
                self.exact = None;
                n
            }
        };
        match &slot.elem {
            // Bytes go as they are, without alignment.
            Elem::Prim(_) if slot.elem.is_byte() => {
                self.fixed(count);
                Some(())
            }
            elem => (0..count).try_for_each(|_| self.elem(elem)),
        }
    }

    fn elem(&mut self, elem: &Elem) -> Option<()> {
        match elem {
            Elem::Prim(p) => {
                self.align(p.size() as u64);
                self.fixed(p.size() as u64);
            }
            Elem::Str(bound) => {
                self.align(4);
                self.fixed(4);
                // A bound counts characters: up to four bytes each, and the NUL.
                self.up_to(bound.as_ref()?.checked_mul(4)?.checked_add(1)?);
            }
            Elem::WStr(bound) => {
                self.align(4);
                self.fixed(4);
                // A bound counts UTF-16 units, of four bytes each.
                self.up_to(bound.as_ref()?.checked_mul(4)?);
            }
            Elem::Struct(_, fields) => self.fields(fields)?,
        }
        Some(())
    }
}

impl Codec {
    /// The largest a message of this type can be once encoded, header included; `None`
    /// if it has no limit (a string or a sequence without a bound). A bound on it, never
    /// less than what any message of the type takes.
    pub fn max_size(&self) -> Option<usize> {
        let mut bound = Bound { exact: Some(0), max: 0 };
        bound.fields(&self.fields)?;
        usize::try_from(bound.max).ok()?.checked_add(4)
    }
}

fn zero_struct(fields: &[(String, Slot)]) -> Value {
    Value::Struct(fields.iter().map(|(_, slot)| zero_slot(slot)).collect())
}

fn zero_slot(slot: &Slot) -> Value {
    let count = match slot.arity {
        Arity::Single => return zero_elem(&slot.elem),
        Arity::Array(n) => usize::try_from(n).unwrap_or(0),
        Arity::BoundedSequence(_) | Arity::UnboundedSequence => 0,
    };
    if slot.elem.is_byte() {
        Value::Bytes(vec![0; count])
    } else {
        Value::List((0..count).map(|_| zero_elem(&slot.elem)).collect())
    }
}

fn zero_elem(elem: &Elem) -> Value {
    match elem {
        Elem::Struct(_, fields) => zero_struct(fields),
        Elem::Str(_) | Elem::WStr(_) => Value::String(String::new()),
        Elem::Prim(p) => match p {
            Primitive::Bool => Value::Bool(false),
            Primitive::Int8 => Value::I8(0),
            Primitive::Uint8 | Primitive::Byte | Primitive::Char => Value::U8(0),
            Primitive::Int16 => Value::I16(0),
            Primitive::Uint16 => Value::U16(0),
            Primitive::Int32 => Value::I32(0),
            Primitive::Uint32 => Value::U32(0),
            Primitive::Int64 => Value::I64(0),
            Primitive::Uint64 => Value::U64(0),
            Primitive::Float32 => Value::F32(0.0),
            Primitive::Float64 => Value::F64(0.0),
        },
    }
}

fn plan<S: Source>(registry: &mut Registry<S>, type_name: &str, at: &str) -> Result<Vec<(String, Slot)>, CdrError> {
    let spec = registry.spec(type_name)?.clone();
    let mut out = Vec::with_capacity(spec.fields.len());
    for f in &spec.fields {
        let at = format!("{}.{}", at, f.name);
        let elem = match &f.ty.base {
            BaseType::Primitive(p) => Elem::Prim(*p),
            BaseType::String { bound } => Elem::Str(*bound),
            BaseType::WString { bound } => Elem::WStr(*bound),
            BaseType::Nested(n) => Elem::Struct(n.clone(), plan(registry, n, &at)?),
        };
        out.push((f.name.clone(), Slot { elem, arity: f.ty.arity }));
    }
    Ok(out)
}

fn join(path: &[&str]) -> String {
    path.join(".")
}

struct Writer {
    buf: Vec<u8>,
}

impl Writer {
    // Alignment is relative to the end of the 4-byte header.
    fn align(&mut self, n: usize) {
        while (self.buf.len() - 4) % n != 0 {
            self.buf.push(0);
        }
    }

    fn put(&mut self, bytes: &[u8]) {
        self.align(bytes.len());
        self.buf.extend_from_slice(bytes);
    }

    fn put_u32(&mut self, v: u32) {
        self.put(&v.to_le_bytes());
    }
}

fn len_u32(n: usize, path: &[&str]) -> Result<u32, CdrError> {
    u32::try_from(n).map_err(|_| CdrError::Length { at: join(path), limit: u32::MAX as u64, found: n as u64 })
}

fn write_struct<'a>(
    w: &mut Writer,
    fields: &'a [(String, Slot)],
    value: &Value,
    path: &mut Vec<&'a str>,
) -> Result<(), CdrError> {
    let Value::Struct(values) = value else {
        return Err(CdrError::TypeMismatch { at: join(path), expected: "struct".into() });
    };
    if values.len() != fields.len() {
        return Err(CdrError::Length { at: join(path), limit: fields.len() as u64, found: values.len() as u64 });
    }
    if fields.is_empty() {
        // Placeholder member of an empty structure.
        w.buf.push(0);
        return Ok(());
    }
    for ((name, slot), v) in fields.iter().zip(values) {
        path.push(name);
        write_slot(w, slot, v, path)?;
        path.pop();
    }
    Ok(())
}

fn write_slot<'a>(w: &mut Writer, slot: &'a Slot, value: &Value, path: &mut Vec<&'a str>) -> Result<(), CdrError> {
    if slot.arity == Arity::Single {
        return write_elem(w, &slot.elem, value, path);
    }
    let found = match value {
        Value::Bytes(b) if slot.elem.is_byte() => b.len(),
        Value::List(l) if !slot.elem.is_byte() => l.len(),
        _ => {
            let expected = if slot.elem.is_byte() { "bytes" } else { "list" };
            return Err(CdrError::TypeMismatch { at: join(path), expected: expected.into() });
        }
    };
    match slot.arity {
        Arity::Array(n) if found as u64 != n => {
            return Err(CdrError::Length { at: join(path), limit: n, found: found as u64 });
        }
        Arity::BoundedSequence(n) if found as u64 > n => {
            return Err(CdrError::Length { at: join(path), limit: n, found: found as u64 });
        }
        _ => {}
    }
    if !matches!(slot.arity, Arity::Array(_)) {
        w.put_u32(len_u32(found, path)?);
    }
    match value {
        Value::Bytes(b) => w.buf.extend_from_slice(b),
        Value::List(l) => {
            for v in l {
                write_elem(w, &slot.elem, v, path)?;
            }
        }
        _ => {}
    }
    Ok(())
}

fn write_elem<'a>(w: &mut Writer, elem: &'a Elem, value: &Value, path: &mut Vec<&'a str>) -> Result<(), CdrError> {
    let mismatch = |expected: &str| CdrError::TypeMismatch { at: join(path), expected: expected.into() };
    match elem {
        Elem::Struct(_, fields) => write_struct(w, fields, value, path),
        Elem::Str(bound) => {
            let Value::String(s) = value else { return Err(mismatch("string")) };
            let chars = s.chars().count() as u64;
            if let Some(b) = bound {
                if chars > *b {
                    return Err(CdrError::Length { at: join(path), limit: *b, found: chars });
                }
            }
            text(s.as_bytes()).map_err(|_| CdrError::InvalidString { at: join(path) })?;
            // Length counts the terminating NUL.
            w.put_u32(len_u32(s.len() + 1, path)?);
            w.buf.extend_from_slice(s.as_bytes());
            w.buf.push(0);
            Ok(())
        }
        Elem::WStr(bound) => {
            let Value::String(s) = value else { return Err(mismatch("string")) };
            text(s.as_bytes()).map_err(|_| CdrError::InvalidString { at: join(path) })?;
            let units = s.encode_utf16().count();
            if let Some(b) = bound {
                if units as u64 > *b {
                    return Err(CdrError::Length { at: join(path), limit: *b, found: units as u64 });
                }
            }
            w.put_u32(len_u32(units, path)?);
            for unit in s.encode_utf16() {
                w.buf.extend_from_slice(&u32::from(unit).to_le_bytes());
            }
            Ok(())
        }
        Elem::Prim(p) => {
            match (p, value) {
                (Primitive::Bool, Value::Bool(v)) => w.put(&[*v as u8]),
                (Primitive::Int8, Value::I8(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Uint8 | Primitive::Byte | Primitive::Char, Value::U8(v)) => w.put(&[*v]),
                (Primitive::Int16, Value::I16(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Uint16, Value::U16(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Int32, Value::I32(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Uint32, Value::U32(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Int64, Value::I64(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Uint64, Value::U64(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Float32, Value::F32(v)) => w.put(&v.to_le_bytes()),
                (Primitive::Float64, Value::F64(v)) => w.put(&v.to_le_bytes()),
                _ => return Err(mismatch(p.keyword())),
            }
            Ok(())
        }
    }
}

struct Reader<'b> {
    buf: &'b [u8],
    pos: usize,
    big_endian: bool,
}

impl<'b> Reader<'b> {
    fn take(&mut self, n: usize, align: usize, path: &[&str]) -> Result<&'b [u8], CdrError> {
        let start = self.pos.checked_add((align - self.pos % align) % align);
        let end = start.and_then(|s| s.checked_add(n));
        match (start, end) {
            (Some(s), Some(e)) if e <= self.buf.len() => {
                self.pos = e;
                Ok(&self.buf[s..e])
            }
            _ => Err(CdrError::Truncated { at: join(path) }),
        }
    }

    fn array<const N: usize>(&mut self, path: &[&str]) -> Result<[u8; N], CdrError> {
        let mut a = [0u8; N];
        a.copy_from_slice(self.take(N, N, path)?);
        if self.big_endian {
            a.reverse();
        }
        Ok(a)
    }

    fn u32(&mut self, path: &[&str]) -> Result<u32, CdrError> {
        Ok(u32::from_le_bytes(self.array(path)?))
    }

    fn remaining(&self) -> usize {
        self.buf.len() - self.pos
    }
}

// Goes over a message without decoding it, saying where the structures of one type start.
struct Walk<'t> {
    target: &'t str,
    // A structure of the type was entered: its first field is where it starts.
    pending: bool,
    found: Vec<usize>,
}

impl Walk<'_> {
    fn take(&mut self, r: &mut Reader<'_>, n: usize, align: usize, path: &[&str]) -> Result<(), CdrError> {
        r.take(n, align, path)?;
        if self.pending {
            // Offsets are of the whole message: the 4 bytes of its header come first.
            self.found.push(4 + r.pos - n);
            self.pending = false;
        }
        Ok(())
    }

    fn fields<'a>(
        &mut self,
        r: &mut Reader<'_>,
        fields: &'a [(String, Slot)],
        path: &mut Vec<&'a str>,
    ) -> Result<(), CdrError> {
        if fields.is_empty() {
            return self.take(r, 1, 1, path);
        }
        for (name, slot) in fields {
            path.push(name);
            self.slot(r, slot, path)?;
            path.pop();
        }
        Ok(())
    }

    fn slot<'a>(&mut self, r: &mut Reader<'_>, slot: &'a Slot, path: &mut Vec<&'a str>) -> Result<(), CdrError> {
        let count = match slot.arity {
            Arity::Single => return self.elem(r, &slot.elem, path),
            Arity::Array(n) => n,
            Arity::BoundedSequence(_) | Arity::UnboundedSequence => {
                let before = r.pos;
                let n = r.u32(path)? as u64;
                if self.pending {
                    self.found.push(4 + before + (4 - before % 4) % 4);
                    self.pending = false;
                }
                n
            }
        };
        if let Arity::BoundedSequence(n) = slot.arity {
            if count > n {
                return Err(CdrError::Length { at: join(path), limit: n, found: count });
            }
        }
        let need = count.checked_mul(slot.elem.min_size() as u64);
        if !matches!(need, Some(n) if n <= r.remaining() as u64) {
            return Err(CdrError::Truncated { at: join(path) });
        }
        let count = count as usize;
        match &slot.elem {
            // Primitives in one go: they are aligned to their size, and so is each of them.
            Elem::Prim(p) if count > 0 => self.take(r, count * p.size(), p.size(), path),
            Elem::Prim(_) => Ok(()),
            elem => {
                for _ in 0..count {
                    self.elem(r, elem, path)?;
                }
                Ok(())
            }
        }
    }

    fn elem<'a>(&mut self, r: &mut Reader<'_>, elem: &'a Elem, path: &mut Vec<&'a str>) -> Result<(), CdrError> {
        match elem {
            Elem::Struct(name, fields) => {
                if name == self.target {
                    self.pending = true;
                }
                self.fields(r, fields, path)
            }
            Elem::Str(_) => {
                let before = r.pos;
                let len = r.u32(path)? as usize;
                if self.pending {
                    self.found.push(4 + before + (4 - before % 4) % 4);
                    self.pending = false;
                }
                r.take(len, 1, path).map(|_| ())
            }
            Elem::WStr(_) => {
                let before = r.pos;
                let units = r.u32(path)? as usize;
                if self.pending {
                    self.found.push(4 + before + (4 - before % 4) % 4);
                    self.pending = false;
                }
                let bytes = units.checked_mul(4).ok_or_else(|| CdrError::Truncated { at: join(path) })?;
                r.take(bytes, 4, path).map(|_| ())
            }
            Elem::Prim(p) => self.take(r, p.size(), p.size(), path),
        }
    }
}

// What `read_struct` accepts, read the same way and kept nowhere.
fn check_struct(r: &mut Reader<'_>, fields: &[(String, Slot)]) -> Result<(), CdrError> {
    if fields.is_empty() {
        return r.take(1, 1, &[]).map(|_| ());
    }
    fields.iter().try_for_each(|(_, slot)| check_slot(r, slot))
}

fn check_slot(r: &mut Reader<'_>, slot: &Slot) -> Result<(), CdrError> {
    let count = match slot.arity {
        Arity::Single => return check_elem(r, &slot.elem),
        Arity::Array(n) => n,
        Arity::BoundedSequence(_) | Arity::UnboundedSequence => r.u32(&[])? as u64,
    };
    if let Arity::BoundedSequence(n) = slot.arity {
        if count > n {
            return Err(CdrError::Length { at: String::new(), limit: n, found: count });
        }
    }
    let need = count.checked_mul(slot.elem.min_size() as u64);
    if !matches!(need, Some(n) if n <= r.remaining() as u64) {
        return Err(CdrError::Truncated { at: String::new() });
    }
    let count = count as usize;
    match &slot.elem {
        // Numbers in one go: each is aligned to its size, and so is the first; a boolean is
        // looked at one by one.
        Elem::Prim(p) if *p != Primitive::Bool && count > 0 => r.take(count * p.size(), p.size(), &[]).map(|_| ()),
        elem => (0..count).try_for_each(|_| check_elem(r, elem)),
    }
}

fn check_elem(r: &mut Reader<'_>, elem: &Elem) -> Result<(), CdrError> {
    let invalid = || CdrError::InvalidString { at: String::new() };
    match elem {
        Elem::Struct(_, fields) => check_struct(r, fields),
        Elem::Str(bound) => {
            let len = r.u32(&[])? as usize;
            let raw = r.take(len, 1, &[])?;
            let text = match raw.split_last() {
                None => &raw[..0],
                Some((0, text)) => text,
                Some(_) => return Err(invalid()),
            };
            let s = self::text(text).map_err(|_| invalid())?;
            match bound {
                Some(b) if s.chars().count() as u64 > *b => {
                    Err(CdrError::Length { at: String::new(), limit: *b, found: s.chars().count() as u64 })
                }
                _ => Ok(()),
            }
        }
        Elem::WStr(bound) => {
            let units = r.u32(&[])? as usize;
            if let Some(b) = bound {
                if units as u64 > *b {
                    return Err(CdrError::Length { at: String::new(), limit: *b, found: units as u64 });
                }
            }
            if units > r.remaining() / 4 {
                return Err(CdrError::Truncated { at: String::new() });
            }
            // UTF-16 that makes text without a NUL, as `read_elem` asks; read as it goes.
            let mut failed = None;
            let code = (0..units).map(|_| match r.u32(&[]).map(u16::try_from) {
                Ok(Ok(unit)) => unit,
                Ok(Err(_)) => {
                    failed.get_or_insert_with(invalid);
                    0
                }
                Err(e) => {
                    failed.get_or_insert(e);
                    0
                }
            });
            let good = char::decode_utf16(code).all(|c| c.is_ok_and(|c| c != '\0'));
            match failed {
                Some(e) => Err(e),
                None if good => Ok(()),
                None => Err(invalid()),
            }
        }
        Elem::Prim(Primitive::Bool) => match r.take(1, 1, &[])?[0] {
            0 | 1 => Ok(()),
            _ => Err(CdrError::InvalidBool { at: String::new() }),
        },
        Elem::Prim(p) => r.take(p.size(), p.size(), &[]).map(|_| ()),
    }
}

fn read_struct<'a>(
    r: &mut Reader<'_>,
    fields: &'a [(String, Slot)],
    path: &mut Vec<&'a str>,
) -> Result<Value, CdrError> {
    if fields.is_empty() {
        r.take(1, 1, path)?;
        return Ok(Value::Struct(vec![]));
    }
    let mut values = Vec::with_capacity(fields.len());
    for (name, slot) in fields {
        path.push(name);
        values.push(read_slot(r, slot, path)?);
        path.pop();
    }
    Ok(Value::Struct(values))
}

fn read_slot<'a>(r: &mut Reader<'_>, slot: &'a Slot, path: &mut Vec<&'a str>) -> Result<Value, CdrError> {
    let count = match slot.arity {
        Arity::Single => return read_elem(r, &slot.elem, path),
        Arity::Array(n) => n,
        Arity::BoundedSequence(_) | Arity::UnboundedSequence => r.u32(path)? as u64,
    };
    if let Arity::BoundedSequence(n) = slot.arity {
        if count > n {
            return Err(CdrError::Length { at: join(path), limit: n, found: count });
        }
    }
    // A count the buffer cannot possibly hold is rejected before allocating.
    let need = count.checked_mul(slot.elem.min_size() as u64);
    if !matches!(need, Some(n) if n <= r.remaining() as u64) {
        return Err(CdrError::Truncated { at: join(path) });
    }
    let count = count as usize;
    if slot.elem.is_byte() {
        return Ok(Value::Bytes(r.take(count, 1, path)?.to_vec()));
    }
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(read_elem(r, &slot.elem, path)?);
    }
    Ok(Value::List(out))
}

fn read_elem<'a>(r: &mut Reader<'_>, elem: &'a Elem, path: &mut Vec<&'a str>) -> Result<Value, CdrError> {
    match elem {
        Elem::Struct(_, fields) => read_struct(r, fields, path),
        Elem::Str(bound) => {
            let len = r.u32(path)? as usize;
            let raw = r.take(len, 1, path)?;
            // Length 0 (no terminator at all) is accepted as an empty string.
            let text = match raw.split_last() {
                None => &raw[..0],
                Some((0, text)) => text,
                Some(_) => return Err(CdrError::InvalidString { at: join(path) }),
            };
            let s = self::text(text).map_err(|_| CdrError::InvalidString { at: join(path) })?;
            if let Some(b) = bound {
                let chars = s.chars().count() as u64;
                if chars > *b {
                    return Err(CdrError::Length { at: join(path), limit: *b, found: chars });
                }
            }
            Ok(Value::String(s.to_string()))
        }
        Elem::WStr(bound) => {
            let units = r.u32(path)? as usize;
            if let Some(b) = bound {
                if units as u64 > *b {
                    return Err(CdrError::Length { at: join(path), limit: *b, found: units as u64 });
                }
            }
            // A count the rest cannot hold is refused before anything is reserved for it.
            if units > r.remaining() / 4 {
                return Err(CdrError::Truncated { at: join(path) });
            }
            let mut code = Vec::with_capacity(units);
            for _ in 0..units {
                let unit = r.u32(path)?;
                code.push(u16::try_from(unit).map_err(|_| CdrError::InvalidString { at: join(path) })?);
            }
            let s = String::from_utf16(&code).map_err(|_| CdrError::InvalidString { at: join(path) })?;
            text(s.as_bytes()).map_err(|_| CdrError::InvalidString { at: join(path) })?;
            Ok(Value::String(s))
        }
        Elem::Prim(p) => Ok(match p {
            Primitive::Bool => match r.take(1, 1, path)?[0] {
                0 => Value::Bool(false),
                1 => Value::Bool(true),
                _ => return Err(CdrError::InvalidBool { at: join(path) }),
            },
            Primitive::Int8 => Value::I8(r.take(1, 1, path)?[0] as i8),
            Primitive::Uint8 | Primitive::Byte | Primitive::Char => Value::U8(r.take(1, 1, path)?[0]),
            Primitive::Int16 => Value::I16(i16::from_le_bytes(r.array(path)?)),
            Primitive::Uint16 => Value::U16(u16::from_le_bytes(r.array(path)?)),
            Primitive::Int32 => Value::I32(i32::from_le_bytes(r.array(path)?)),
            Primitive::Uint32 => Value::U32(u32::from_le_bytes(r.array(path)?)),
            Primitive::Int64 => Value::I64(i64::from_le_bytes(r.array(path)?)),
            Primitive::Uint64 => Value::U64(u64::from_le_bytes(r.array(path)?)),
            Primitive::Float32 => Value::F32(f32::from_le_bytes(r.array(path)?)),
            Primitive::Float64 => Value::F64(f64::from_le_bytes(r.array(path)?)),
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::MemorySource;

    fn codec(defs: &[(&str, &str)], name: &str) -> Codec {
        try_codec(defs, name).unwrap()
    }

    fn try_codec(defs: &[(&str, &str)], name: &str) -> Result<Codec, CdrError> {
        let mut s = MemorySource::new();
        for (n, t) in defs {
            s.insert(n, t);
        }
        Codec::new(&mut Registry::new(s), name)
    }

    fn one(def: &str) -> Codec {
        codec(&[("p/msg/M", def)], "p/msg/M")
    }

    #[test]
    fn a_type_without_anything_that_varies_takes_exactly_its_largest_size() {
        let twist = codec(
            &[
                ("g/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z"),
                ("g/msg/Twist", "g/Vector3 linear\ng/Vector3 angular"),
            ],
            "g/msg/Twist",
        );
        assert_eq!(twist.max_size(), Some(4 + 48));
        assert_eq!(twist.encode(&twist.zero()).unwrap().len(), 52);
        // Alignment inside: a byte, then a number of eight, in arrays of structures.
        let mixed =
            codec(&[("p/msg/P", "bool b\nfloat64 d\nuint8[3] raw"), ("p/msg/M", "p/P[2] two\nint16 last")], "p/msg/M");
        assert_eq!(Some(mixed.encode(&mixed.zero()).unwrap().len()), mixed.max_size());
        // A structure without members still takes its placeholder byte.
        let empty = one("");
        assert_eq!(empty.max_size(), Some(5));
        assert_eq!(empty.encode(&empty.zero()).unwrap().len(), 5);
    }

    #[test]
    fn a_type_with_something_unbounded_has_no_largest_size() {
        assert_eq!(one("string name").max_size(), None);
        assert_eq!(one("int32[] values").max_size(), None);
        let nested = codec(&[("p/msg/In", "uint8[] data"), ("p/msg/M", "p/In[2] two")], "p/msg/M");
        assert_eq!(nested.max_size(), None);
    }

    #[test]
    fn what_varies_within_its_bounds_never_goes_past_the_largest_size() {
        let c = codec(
            &[
                ("p/msg/In", "uint8 b\nfloat64 d"),
                ("p/msg/M", "string<=5 s\nint32[<=3] v\np/In[<=2] items\nfloat64 last"),
            ],
            "p/msg/M",
        );
        let max = c.max_size().unwrap();
        let mut largest = 0;
        // Every length of each part, with characters of one byte and of four.
        for text in ["", "a", "abcde", "ñ", "😀😀😀😀😀"] {
            for n in 0..=3 {
                for k in 0..=2 {
                    let items = (0..k).map(|_| st(vec![Value::U8(1), Value::F64(2.0)])).collect();
                    let v = st(vec![
                        Value::String(text.into()),
                        Value::List((0..n).map(Value::I32).collect()),
                        Value::List(items),
                        Value::F64(3.0),
                    ]);
                    let len = c.encode(&v).unwrap().len();
                    assert!(len <= max, "{text:?} {n} {k}: {len} > {max}");
                    largest = largest.max(len);
                }
            }
        }
        // A bound, not a guess far above: within the padding it cannot know.
        assert!(max - largest < 32, "{max} for at most {largest}");
    }

    fn st(v: Vec<Value>) -> Value {
        Value::Struct(v)
    }

    fn round_trip(c: &Codec, v: &Value) -> Vec<u8> {
        let bytes = c.encode(v).unwrap();
        assert_eq!(&c.decode(&bytes).unwrap(), v);
        bytes
    }

    #[test]
    fn the_zero_of_a_type_is_a_value_of_it() {
        let c = codec(
            &[
                ("p/msg/Inner", "uint8[4] id\nstring name"),
                (
                    "p/msg/Outer",
                    "bool flag\nint8 a\nuint16 b\nint32 c\nuint64 d\nfloat32 e\nfloat64 f\nstring text\n\
                     byte[] bytes\nint32[] numbers\nint16[3] three\nInner inner\nInner[] many\nInner[2] two",
                ),
                ("p/msg/Nothing", ""),
            ],
            "p/msg/Outer",
        );
        let zero = c.zero();
        let inner = || st(vec![Value::Bytes(vec![0; 4]), Value::String(String::new())]);
        assert_eq!(
            zero,
            st(vec![
                Value::Bool(false),
                Value::I8(0),
                Value::U16(0),
                Value::I32(0),
                Value::U64(0),
                Value::F32(0.0),
                Value::F64(0.0),
                Value::String(String::new()),
                Value::Bytes(vec![]),
                Value::List(vec![]),
                Value::List(vec![Value::I16(0); 3]),
                inner(),
                Value::List(vec![]),
                Value::List(vec![inner(), inner()]),
            ])
        );
        // It encodes, and comes back as it went.
        round_trip(&c, &zero);
        let nothing = codec(&[("p/msg/Nothing", "")], "p/msg/Nothing");
        assert_eq!(nothing.zero(), st(vec![]));
        round_trip(&nothing, &nothing.zero());
    }

    #[test]
    fn string_matches_ros_talker_bytes() {
        // Captured from demo_nodes_cpp talker through rmw_zenoh.
        let wire = [
            0x00, 0x01, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x48, 0x65, 0x6c, 0x6c, 0x6f, 0x20, 0x57, 0x6f, 0x72, 0x6c,
            0x64, 0x3a, 0x20, 0x33, 0x00,
        ];
        let c = one("string data");
        let v = st(vec![Value::String("Hello World: 3".into())]);
        assert_eq!(c.encode(&v).unwrap(), wire);
        assert_eq!(c.decode(&wire).unwrap(), v);
        assert_eq!(c.type_name(), "p/msg/M");
    }

    #[test]
    fn primitive_extremes_round_trip() {
        let c = one(concat!(
            "bool a\nbyte b\nchar c\nint8 d\nuint8 e\nint16 f\nuint16 g\nint32 h\nuint32 i\n",
            "int64 j\nuint64 k\nfloat32 l\nfloat64 m\n"
        ));
        for (lo, flag) in [(true, false), (false, true)] {
            let v = st(vec![
                Value::Bool(flag),
                Value::U8(if lo { 0 } else { 255 }),
                Value::U8(if lo { 0 } else { 255 }),
                Value::I8(if lo { i8::MIN } else { i8::MAX }),
                Value::U8(if lo { u8::MIN } else { u8::MAX }),
                Value::I16(if lo { i16::MIN } else { i16::MAX }),
                Value::U16(if lo { u16::MIN } else { u16::MAX }),
                Value::I32(if lo { i32::MIN } else { i32::MAX }),
                Value::U32(if lo { u32::MIN } else { u32::MAX }),
                Value::I64(if lo { i64::MIN } else { i64::MAX }),
                Value::U64(if lo { u64::MIN } else { u64::MAX }),
                Value::F32(if lo { f32::MIN } else { f32::MAX }),
                Value::F64(if lo { f64::MIN_POSITIVE } else { f64::INFINITY }),
            ]);
            round_trip(&c, &v);
        }
    }

    #[test]
    fn nan_keeps_its_bits() {
        let c = one("float32 a\nfloat64 b");
        let bytes = c.encode(&st(vec![Value::F32(f32::NAN), Value::F64(-0.0)])).unwrap();
        let Value::Struct(v) = c.decode(&bytes).unwrap() else { panic!() };
        assert!(matches!(v[0], Value::F32(x) if x.to_bits() == f32::NAN.to_bits()));
        assert!(matches!(v[1], Value::F64(x) if x.to_bits() == (-0.0f64).to_bits()));
    }

    // Each primitive is aligned to its own size, relative to the end of the header.
    #[test]
    fn alignment_after_one_byte() {
        for (ty, value, size) in [
            ("int16", Value::I16(-2), 2usize),
            ("uint32", Value::U32(7), 4),
            ("float32", Value::F32(1.0), 4),
            ("int64", Value::I64(-9), 8),
            ("float64", Value::F64(2.5), 8),
            ("string", Value::String("x".into()), 4),
        ] {
            let c = one(&format!("uint8 pad\n{ty} v"));
            let bytes = round_trip(&c, &st(vec![Value::U8(0xff), value]));
            let body = &bytes[4..];
            assert_eq!(body[0], 0xff);
            assert!(body[1..size].iter().all(|b| *b == 0), "{ty}: padding must be zero");
            let payload = if ty == "string" { 4 + 2 } else { size };
            assert_eq!(body.len(), size + payload, "{ty}");
        }
    }

    #[test]
    fn exact_layout_of_a_mixed_message() {
        let c = one("uint8 a\nuint16 b\nuint8 c\nuint64 d\nbool e");
        let bytes = c
            .encode(&st(vec![
                Value::U8(1),
                Value::U16(0x0302),
                Value::U8(4),
                Value::U64(0x0c0b0a0908070605),
                Value::Bool(true),
            ]))
            .unwrap();
        assert_eq!(
            bytes,
            // a, pad, b (at 2), c (at 4), pad to 8, d, e.
            [0, 1, 0, 0, 1, 0, 2, 3, 4, 0, 0, 0, 5, 6, 7, 8, 9, 10, 11, 12, 1]
        );
    }

    #[test]
    fn sequences_arrays_and_bounds() {
        let c = one("int32[] seq\nint16[3] arr\nint8[<=2] bounded\nuint8[] blob\nbyte[2] two\nstring[] names");
        let v = st(vec![
            Value::List(vec![Value::I32(1), Value::I32(-1)]),
            Value::List(vec![Value::I16(1), Value::I16(2), Value::I16(3)]),
            Value::List(vec![Value::I8(-5)]),
            Value::Bytes(vec![9, 8, 7]),
            Value::Bytes(vec![1, 2]),
            Value::List(vec![Value::String(String::new()), Value::String("ñ".into())]),
        ]);
        round_trip(&c, &v);
        // Empty sequences everywhere they are allowed.
        let empty = st(vec![
            Value::List(vec![]),
            Value::List(vec![Value::I16(0), Value::I16(0), Value::I16(0)]),
            Value::List(vec![]),
            Value::Bytes(vec![]),
            Value::Bytes(vec![0, 0]),
            Value::List(vec![]),
        ]);
        let bytes = round_trip(&c, &empty);
        // seq count, 3 int16, pad, bounded count, blob count, 2 bytes, pad, names count.
        assert_eq!(bytes.len(), 4 + 4 + 6 + 2 + 4 + 4 + 2 + 2 + 4);
    }

    #[test]
    fn array_has_no_length_prefix_and_sequence_has() {
        let arr = one("uint8[2] a").encode(&st(vec![Value::Bytes(vec![5, 6])])).unwrap();
        assert_eq!(arr, [0, 1, 0, 0, 5, 6]);
        let seq = one("uint8[] a").encode(&st(vec![Value::Bytes(vec![5, 6])])).unwrap();
        assert_eq!(seq, [0, 1, 0, 0, 2, 0, 0, 0, 5, 6]);
    }

    #[test]
    fn encode_length_errors() {
        let c = one("int16[3] arr\nint8[<=2] bounded\nstring<=2 s\nuint8[2] two");
        let ok = [
            Value::List(vec![Value::I16(0); 3]),
            Value::List(vec![]),
            Value::String("ab".into()),
            Value::Bytes(vec![0, 0]),
        ];
        assert!(c.encode(&st(ok.to_vec())).is_ok());
        let with = |i: usize, v: Value| {
            let mut f = ok.to_vec();
            f[i] = v;
            c.encode(&st(f)).unwrap_err()
        };
        assert_eq!(
            with(0, Value::List(vec![Value::I16(0); 2])),
            CdrError::Length { at: "p/msg/M.arr".into(), limit: 3, found: 2 }
        );
        assert_eq!(
            with(0, Value::List(vec![Value::I16(0); 4])),
            CdrError::Length { at: "p/msg/M.arr".into(), limit: 3, found: 4 }
        );
        assert_eq!(
            with(1, Value::List(vec![Value::I8(0); 3])),
            CdrError::Length { at: "p/msg/M.bounded".into(), limit: 2, found: 3 }
        );
        assert_eq!(
            with(2, Value::String("abc".into())),
            CdrError::Length { at: "p/msg/M.s".into(), limit: 2, found: 3 }
        );
        // The bound counts characters, not bytes.
        assert!(c
            .encode(&st({
                let mut f = ok.to_vec();
                f[2] = Value::String("ñ€".into());
                f
            }))
            .is_ok());
        assert_eq!(with(3, Value::Bytes(vec![0])), CdrError::Length { at: "p/msg/M.two".into(), limit: 2, found: 1 });
    }

    #[test]
    fn encode_type_mismatches() {
        let c = one("int32 a\nstring s\nuint8[] blob\nint32[] list\nbool b");
        let ok = [
            Value::I32(0),
            Value::String(String::new()),
            Value::Bytes(vec![]),
            Value::List(vec![]),
            Value::Bool(false),
        ];
        let with = |i: usize, v: Value| {
            let mut f = ok.to_vec();
            f[i] = v;
            c.encode(&st(f)).unwrap_err()
        };
        let mismatch = |at: &str, expected: &str| CdrError::TypeMismatch {
            at: format!("p/msg/M.{at}"),
            expected: expected.into(),
        };
        assert_eq!(with(0, Value::U32(0)), mismatch("a", "int32"));
        assert_eq!(with(0, Value::I64(0)), mismatch("a", "int32"));
        assert_eq!(with(1, Value::Bytes(vec![])), mismatch("s", "string"));
        assert_eq!(with(2, Value::List(vec![])), mismatch("blob", "bytes"));
        assert_eq!(with(3, Value::Bytes(vec![])), mismatch("list", "list"));
        assert_eq!(with(3, Value::List(vec![Value::U32(1)])), mismatch("list", "int32"));
        assert_eq!(with(4, Value::U8(1)), mismatch("b", "bool"));
        assert_eq!(
            c.encode(&Value::I32(0)).unwrap_err(),
            CdrError::TypeMismatch { at: "p/msg/M".into(), expected: "struct".into() }
        );
        assert_eq!(
            c.encode(&st(ok[..4].to_vec())).unwrap_err(),
            CdrError::Length { at: "p/msg/M".into(), limit: 5, found: 4 }
        );
        assert_eq!(with(1, Value::String("a\0b".into())), CdrError::InvalidString { at: "p/msg/M.s".into() });
    }

    #[test]
    fn nested_and_empty_structures() {
        let defs = [
            ("p/msg/Empty", ""),
            ("p/msg/Inner", "uint8 a\nfloat64 b"),
            ("p/msg/Outer", "uint8 x\nInner one\nInner[] many\nEmpty e\nEmpty[2] es\nuint32 tail"),
        ];
        let c = codec(&defs, "p/msg/Outer");
        let inner = |a, b| st(vec![Value::U8(a), Value::F64(b)]);
        let v = st(vec![
            Value::U8(1),
            inner(2, 0.5),
            Value::List(vec![inner(3, 1.5), inner(4, 2.5)]),
            st(vec![]),
            Value::List(vec![st(vec![]), st(vec![])]),
            Value::U32(0xdeadbeef),
        ]);
        let bytes = round_trip(&c, &v);
        // x@0, one{a@1, b@8}, count@16, many{a@20,b@24}{a@32,b@40}, e@48, es@49..50, tail@52.
        assert_eq!(bytes.len(), 4 + 56);
        assert_eq!(bytes[4 + 52..], 0xdeadbeefu32.to_le_bytes());
        // An empty message is one zero byte.
        let e = codec(&defs, "p/msg/Empty");
        assert_eq!(e.encode(&st(vec![])).unwrap(), [0, 1, 0, 0, 0]);
        assert_eq!(e.decode(&[0, 1, 0, 0, 0]).unwrap(), st(vec![]));
        // ROS pads it to four bytes; the padding content is not ours to judge.
        assert_eq!(e.decode(&[0, 1, 0, 0, 0, 0x5d, 0, 0]).unwrap(), st(vec![]));
        assert_eq!(e.decode(&[0, 1, 0, 0]).unwrap_err(), CdrError::Truncated { at: "p/msg/Empty".into() });
        // Errors name the nested field.
        let bad = st(vec![
            Value::U8(1),
            inner(2, 0.5),
            Value::List(vec![inner(3, 1.5), st(vec![Value::U8(4), Value::F32(2.5)])]),
            st(vec![]),
            Value::List(vec![st(vec![]), st(vec![])]),
            Value::U32(0),
        ]);
        assert_eq!(
            c.encode(&bad).unwrap_err(),
            CdrError::TypeMismatch { at: "p/msg/Outer.many.b".into(), expected: "float64".into() }
        );
    }

    #[test]
    fn decode_header_errors() {
        let c = one("uint8 a");
        for bad in [&[][..], &[0], &[0, 1, 0], &[1, 0, 0, 0, 5], &[0, 2, 0, 0, 5], &[0xff, 0xff, 0, 0, 5]] {
            assert_eq!(c.decode(bad).unwrap_err(), CdrError::BadHeader, "{bad:?}");
        }
        // Options bytes are ignored.
        assert_eq!(c.decode(&[0, 1, 0xaa, 0xbb, 5]).unwrap(), st(vec![Value::U8(5)]));
    }

    #[test]
    fn decode_big_endian() {
        let c = one("uint8 a\nuint32 b\nint16 c\nfloat64 d\nstring s\nuint16[] l");
        let mut be = vec![0, 0, 0, 0, 7, 0, 0, 0];
        be.extend_from_slice(&0x01020304u32.to_be_bytes());
        be.extend_from_slice(&(-2i16).to_be_bytes());
        be.extend_from_slice(&[0; 6]);
        be.extend_from_slice(&1.5f64.to_be_bytes());
        be.extend_from_slice(&3u32.to_be_bytes());
        be.extend_from_slice(b"hi\0");
        be.push(0);
        be.extend_from_slice(&2u32.to_be_bytes());
        be.extend_from_slice(&0x0a0bu16.to_be_bytes());
        be.extend_from_slice(&0x0c0du16.to_be_bytes());
        assert_eq!(
            c.decode(&be).unwrap(),
            st(vec![
                Value::U8(7),
                Value::U32(0x01020304),
                Value::I16(-2),
                Value::F64(1.5),
                Value::String("hi".into()),
                Value::List(vec![Value::U16(0x0a0b), Value::U16(0x0c0d)]),
            ])
        );
    }

    // Every strict prefix of a valid message must fail cleanly, never panic.
    #[test]
    fn every_truncation_is_an_error() {
        let defs = [
            ("p/msg/In", "uint8 a\nfloat64 b\nstring s"),
            ("p/msg/M", "In[] items\nuint16[2] arr\nstring name\nuint8[] blob\nint64 last"),
        ];
        let c = codec(&defs, "p/msg/M");
        let v = st(vec![
            Value::List(vec![st(vec![Value::U8(1), Value::F64(2.0), Value::String("abc".into())])]),
            Value::List(vec![Value::U16(1), Value::U16(2)]),
            Value::String("name".into()),
            Value::Bytes(vec![1, 2, 3]),
            Value::I64(-1),
        ]);
        let bytes = c.encode(&v).unwrap();
        for cut in 0..bytes.len() {
            let r = c.decode(&bytes[..cut]);
            assert!(matches!(r, Err(CdrError::Truncated { .. }) | Err(CdrError::BadHeader)), "cut at {cut}: {r:?}");
        }
        assert_eq!(c.decode(&bytes).unwrap(), v);
    }

    // Flipping any single byte must never panic or allocate without bound.
    #[test]
    fn corrupted_bytes_never_panic() {
        let defs =
            [("p/msg/In", "bool a\nstring s"), ("p/msg/M", "In[] items\nstring[] names\nuint8[] blob\nfloat32[<=3] f")];
        let c = codec(&defs, "p/msg/M");
        let v = st(vec![
            Value::List(vec![st(vec![Value::Bool(true), Value::String("x".into())])]),
            Value::List(vec![Value::String("abc".into())]),
            Value::Bytes(vec![1, 2, 3]),
            Value::List(vec![Value::F32(1.0)]),
        ]);
        let bytes = c.encode(&v).unwrap();
        for i in 0..bytes.len() {
            for flip in [0x01u8, 0x80, 0xff] {
                let mut b = bytes.clone();
                b[i] ^= flip;
                let _ = c.decode(&b);
            }
        }
    }

    // What validating says is what decoding says, for every cut and every byte changed of
    // messages with each kind of field, in both byte orders.
    #[test]
    fn validating_says_what_decoding_says() {
        let defs = [
            ("p/msg/In", "bool a\nstring s\nwstring w"),
            (
                "p/msg/M",
                "In[] items\nstring<=3 short\nwstring<=2 wide\nbool[3] flags\nbool[] more\nuint8[] blob\n\
                 float32[<=3] f\nint64 last\nstring[] names\nIn[1] one",
            ),
        ];
        let c = codec(&defs, "p/msg/M");
        let inner = |a: bool, t: &str| st(vec![Value::Bool(a), Value::String(t.into()), Value::String("wé".into())]);
        let v = st(vec![
            Value::List(vec![inner(true, "x"), inner(false, "")]),
            Value::String("abc".into()),
            Value::String("zé".into()),
            Value::List(vec![Value::Bool(true), Value::Bool(false), Value::Bool(true)]),
            Value::List(vec![Value::Bool(true)]),
            Value::Bytes(vec![1, 2, 3]),
            Value::List(vec![Value::F32(1.0), Value::F32(2.0)]),
            Value::I64(-1),
            Value::List(vec![Value::String("n".into())]),
            Value::List(vec![inner(true, "y")]),
        ]);
        let little = c.encode(&v).unwrap();
        assert_eq!(c.validate(&little), Ok(()));
        let mut cases = vec![little.clone()];
        for cut in 0..little.len() {
            cases.push(little[..cut].to_vec());
        }
        for i in 0..little.len() {
            for flip in [0x01u8, 0x02, 0x80, 0xff] {
                let mut b = little.clone();
                b[i] ^= flip;
                cases.push(b);
            }
        }
        for (n, bytes) in cases.iter().enumerate() {
            assert_eq!(c.validate(bytes), c.decode(bytes).map(|_| ()), "case {n}: {bytes:?}");
        }
        // Big endian, as another machine may write it.
        let numbers = codec(&[("p/msg/E", "uint32[] xs\nbool b")], "p/msg/E");
        let mut big = vec![0x00, 0x00, 0x00, 0x00];
        big.extend_from_slice(&2u32.to_be_bytes());
        big.extend_from_slice(&7u32.to_be_bytes());
        big.extend_from_slice(&9u32.to_be_bytes());
        big.push(1);
        assert_eq!(numbers.validate(&big), Ok(()));
        for cut in 0..big.len() {
            assert_eq!(numbers.validate(&big[..cut]), numbers.decode(&big[..cut]).map(|_| ()), "cut {cut}");
        }
        *big.last_mut().unwrap() = 2;
        assert_eq!(numbers.validate(&big), numbers.decode(&big).map(|_| ()));
        assert!(numbers.validate(&big).is_err());
        // A huge count, refused before anything is read.
        let mut huge = HEADER_LE.to_vec();
        huge.extend_from_slice(&u32::MAX.to_le_bytes());
        assert_eq!(c.validate(&huge), c.decode(&huge).map(|_| ()));
    }

    #[test]
    fn huge_counts_are_rejected_without_allocating() {
        for def in ["uint8[] a", "float64[] a", "string[] a", "p/In[] a"] {
            let c = codec(&[("p/msg/In", "uint8 x"), ("p/msg/M", def)], "p/msg/M");
            let mut b = HEADER_LE.to_vec();
            b.extend_from_slice(&u32::MAX.to_le_bytes());
            b.extend_from_slice(&[0; 16]);
            assert_eq!(c.decode(&b).unwrap_err(), CdrError::Truncated { at: "p/msg/M.a".into() }, "{def}");
        }
        // String length beyond the buffer.
        let c = one("string s");
        let mut b = HEADER_LE.to_vec();
        b.extend_from_slice(&u32::MAX.to_le_bytes());
        assert_eq!(c.decode(&b).unwrap_err(), CdrError::Truncated { at: "p/msg/M.s".into() });
    }

    #[test]
    fn decode_value_errors() {
        let c = one("bool b");
        assert_eq!(c.decode(&[0, 1, 0, 0, 2]).unwrap_err(), CdrError::InvalidBool { at: "p/msg/M.b".into() });
        let c = one("string s");
        let msg = |len: u32, body: &[u8]| {
            let mut b = HEADER_LE.to_vec();
            b.extend_from_slice(&len.to_le_bytes());
            b.extend_from_slice(body);
            b
        };
        let bad = CdrError::InvalidString { at: "p/msg/M.s".into() };
        assert_eq!(c.decode(&msg(2, b"ab")).unwrap_err(), bad, "no terminator");
        assert_eq!(c.decode(&msg(3, &[0xff, 0xfe, 0])).unwrap_err(), bad, "not UTF-8");
        assert_eq!(c.decode(&msg(3, b"a\0\0")).unwrap_err(), bad, "embedded NUL");
        assert_eq!(c.decode(&msg(1, b"\0")).unwrap(), st(vec![Value::String(String::new())]));
        assert_eq!(c.decode(&msg(0, b"")).unwrap(), st(vec![Value::String(String::new())]));
        let c = one("string<=2 s");
        assert_eq!(
            c.decode(&msg(4, b"abc\0")).unwrap_err(),
            CdrError::Length { at: "p/msg/M.s".into(), limit: 2, found: 3 }
        );
        let c = one("uint8[<=2] a");
        assert_eq!(
            c.decode(&msg(3, &[1, 2, 3])).unwrap_err(),
            CdrError::Length { at: "p/msg/M.a".into(), limit: 2, found: 3 }
        );
    }

    #[test]
    fn trailing_bytes() {
        let c = one("uint8 a");
        let v = st(vec![Value::U8(5)]);
        assert_eq!(c.decode_prefix(&[0, 1, 0, 0, 5]).unwrap(), (v.clone(), 5));
        assert_eq!(c.decode_prefix(&[0, 1, 0, 0, 5, 9, 9, 9, 9, 9, 9, 9, 9, 9]).unwrap(), (v.clone(), 5));
        assert_eq!(c.decode(&[0, 1, 0, 0, 5, 9]).unwrap(), v);
        // The count includes alignment padding inside the message, not after it.
        let c = one("uint8 a\nuint32 b");
        let bytes = c.encode(&st(vec![Value::U8(1), Value::U32(2)])).unwrap();
        assert_eq!(c.decode_prefix(&bytes).unwrap().1, bytes.len());
        assert_eq!(bytes.len(), 12);
    }

    // A wstring as ROS 2 puts it on the wire (rclpy's serialize_message, the same with Zenoh
    // and Fast DDS): the count of UTF-16 units, then each unit in four bytes.
    #[test]
    fn a_wstring_goes_as_utf16_units_of_four_bytes() {
        let c = one("wstring w");
        let s = |t: &str| st(vec![Value::String(t.into())]);
        for (text, wire) in [
            ("", "00 01 00 00 00 00 00 00"),
            ("a", "00 01 00 00 01 00 00 00 61 00 00 00"),
            ("ab", "00 01 00 00 02 00 00 00 61 00 00 00 62 00 00 00"),
            ("ñ€", "00 01 00 00 02 00 00 00 f1 00 00 00 ac 20 00 00"),
            ("😀", "00 01 00 00 02 00 00 00 3d d8 00 00 00 de 00 00"),
        ] {
            let bytes: Vec<u8> = wire.split(' ').map(|b| u8::from_str_radix(b, 16).unwrap()).collect();
            assert_eq!(c.encode(&s(text)).unwrap(), bytes, "{text:?}");
            assert_eq!(c.decode(&bytes).unwrap(), s(text), "{text:?}");
        }
        // What Fast DDS pads the message with is not the field's.
        assert_eq!(c.decode(&[0, 1, 0, 0, 1, 0, 0, 0, 0x61, 0, 0, 0, 0x65, 0x73, 0x3a, 0x3a]).unwrap(), s("a"));
        // A unit that is not one, half a surrogate pair, a NUL, or more units than bytes: refused.
        let bad = CdrError::InvalidString { at: "p/msg/M.w".into() };
        assert_eq!(c.decode(&[0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0]).unwrap_err(), bad);
        assert_eq!(c.decode(&[0, 1, 0, 0, 1, 0, 0, 0, 0x3d, 0xd8, 0, 0]).unwrap_err(), bad);
        assert_eq!(c.decode(&[0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]).unwrap_err(), bad);
        assert_eq!(
            c.decode(&[0, 1, 0, 0, 0xff, 0xff, 0xff, 0xff, 0x61, 0, 0, 0]).unwrap_err(),
            CdrError::Truncated { at: "p/msg/M.w".into() }
        );
        assert_eq!(c.encode(&s("a\0b")).unwrap_err(), bad);
        // A bound counts UTF-16 units: an emoji is two.
        let b = one("wstring<=2 w");
        assert!(b.encode(&s("😀")).is_ok());
        assert!(matches!(b.encode(&s("a😀")), Err(CdrError::Length { limit: 2, found: 3, .. })));
        let three = one("wstring w").encode(&s("abc")).unwrap();
        assert!(matches!(b.decode(&three), Err(CdrError::Length { limit: 2, found: 3, .. })));
        // In arrays, sequences and nested types, and big endian too.
        let seq = one("wstring[] ws\nwstring[2] pair");
        let v = st(vec![
            Value::List(vec![Value::String("x".into()), Value::String("😀".into())]),
            Value::List(vec![Value::String(String::new()), Value::String("y".into())]),
        ]);
        assert_eq!(seq.decode(&seq.encode(&v).unwrap()).unwrap(), v);
        assert_eq!(c.decode(&[0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0x61]).unwrap(), s("a"));
    }

    #[test]
    fn construction_errors() {
        assert_eq!(try_codec(&[], "p/msg/M").unwrap_err(), CdrError::Idl(Error::NotFound("p/msg/M".into())));
        assert_eq!(
            try_codec(&[("p/msg/M", "M[] again")], "p/msg/M").unwrap_err(),
            CdrError::Idl(Error::Cycle("p/msg/M".into()))
        );
        assert!(matches!(try_codec(&[("p/msg/M", "int8 Bad")], "p/msg/M"), Err(CdrError::Idl(Error::Parse { .. }))));
    }

    #[test]
    fn errors_have_readable_text() {
        let texts = [
            CdrError::Idl(Error::NotFound("a/msg/B".into())).to_string(),
            CdrError::BadHeader.to_string(),
            CdrError::Truncated { at: "x".into() }.to_string(),
            CdrError::InvalidBool { at: "x".into() }.to_string(),
            CdrError::InvalidString { at: "x".into() }.to_string(),
            CdrError::TypeMismatch { at: "x".into(), expected: "int8".into() }.to_string(),
            CdrError::Length { at: "x".into(), limit: 1, found: 2 }.to_string(),
        ];
        assert!(texts.iter().all(|t| !t.is_empty()));
        let mut unique = texts.to_vec();
        unique.sort();
        unique.dedup();
        assert_eq!(unique.len(), texts.len());
    }

    // The ROS 2 types a header is found in.
    const ROS: &[(&str, &str)] = &[
        ("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec"),
        ("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id"),
        ("geometry_msgs/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z"),
        ("geometry_msgs/msg/Quaternion", "float64 x\nfloat64 y\nfloat64 z\nfloat64 w"),
        ("geometry_msgs/msg/Transform", "geometry_msgs/Vector3 translation\ngeometry_msgs/Quaternion rotation"),
        (
            "geometry_msgs/msg/TransformStamped",
            "std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/Transform transform",
        ),
        ("tf2_msgs/msg/TFMessage", "geometry_msgs/TransformStamped[] transforms"),
        (
            "sensor_msgs/msg/LaserScan",
            "std_msgs/Header header\nfloat32 angle_min\nfloat32 angle_max\nfloat32 angle_increment\nfloat32 time_increment\nfloat32 scan_time\nfloat32 range_min\nfloat32 range_max\nfloat32[] ranges\nfloat32[] intensities",
        ),
        ("p/msg/Late", "uint8 flag\nfloat64[] values\nstring note\nstd_msgs/Header header\nstd_msgs/Header[2] pair"),
        ("p/msg/Plain", "uint8 a\nstring b\nfloat64 c"),
    ];

    fn header(sec: i32, nanosec: u32, frame: &str) -> Value {
        st(vec![st(vec![Value::I32(sec), Value::U32(nanosec)]), Value::String(frame.into())])
    }

    fn transform(sec: i32, frame: &str, child: &str) -> Value {
        let v3 = st(vec![Value::F64(1.0), Value::F64(2.0), Value::F64(3.0)]);
        let q = st(vec![Value::F64(0.0), Value::F64(0.0), Value::F64(0.0), Value::F64(1.0)]);
        st(vec![header(sec, 7, frame), Value::String(child.into()), st(vec![v3, q])])
    }

    // The seconds of the stamps found, read back from the bytes.
    fn stamps_at(bytes: &[u8], found: &[usize]) -> Vec<i32> {
        found.iter().map(|&o| i32::from_le_bytes(bytes[o..o + 4].try_into().unwrap())).collect()
    }

    #[test]
    fn find_the_headers_of_a_message() {
        const H: &str = "std_msgs/msg/Header";
        // First: right after the CDR header, whatever the rest.
        let scan = codec(ROS, "sensor_msgs/msg/LaserScan");
        let mut value = scan.zero();
        if let Value::Struct(f) = &mut value {
            f[0] = header(1700, 5, "laser_with_a_long_frame_name");
            f[8] = Value::List((0..360).map(|i| Value::F32(i as f32)).collect());
        }
        let bytes = scan.encode(&value).unwrap();
        assert_eq!(scan.find(&bytes, H).unwrap(), [4]);
        assert_eq!(stamps_at(&bytes, &[4]), [1700]);

        // Every transform of a TF message, behind strings of any length.
        let tf = codec(ROS, "tf2_msgs/msg/TFMessage");
        let frames = ["map", "odom_frame_x", "b", "a_very_long_frame_for_alignment"];
        let list = (0..4).map(|i| transform(100 + i, frames[i as usize], frames[(i as usize + 1) % 4])).collect();
        let bytes = tf.encode(&st(vec![Value::List(list)])).unwrap();
        let found = tf.find(&bytes, H).unwrap();
        assert_eq!(stamps_at(&bytes, &found), [100, 101, 102, 103]);
        assert_eq!(found.len(), 4);
        // None at all.
        let empty = tf.encode(&st(vec![Value::List(vec![])])).unwrap();
        assert!(tf.find(&empty, H).unwrap().is_empty());

        // After other fields, alone and in a fixed array.
        let late = codec(ROS, "p/msg/Late");
        let value = st(vec![
            Value::U8(1),
            Value::List(vec![Value::F64(0.5); 3]),
            Value::String("abc".into()),
            header(42, 1, "x"),
            Value::List(vec![header(43, 2, "yy"), header(44, 3, "")]),
        ]);
        let bytes = late.encode(&value).unwrap();
        assert_eq!(stamps_at(&bytes, &late.find(&bytes, H).unwrap()), [42, 43, 44]);
        // A type without it, and the message type itself.
        let plain = codec(ROS, "p/msg/Plain");
        let bytes = plain.encode(&plain.zero()).unwrap();
        assert!(plain.find(&bytes, H).unwrap().is_empty());
        let only = codec(ROS, H);
        let bytes = only.encode(&header(9, 9, "f")).unwrap();
        assert_eq!(only.find(&bytes, H).unwrap(), [4]);
        // Time inside the header is found too: where the stamps are.
        let bytes = tf.encode(&st(vec![Value::List(vec![transform(5, "a", "b")])])).unwrap();
        assert_eq!(tf.find(&bytes, "builtin_interfaces/msg/Time").unwrap(), tf.find(&bytes, H).unwrap());
    }

    #[test]
    fn find_in_big_endian_and_in_what_is_cut_short() {
        const H: &str = "std_msgs/msg/Header";
        let tf = codec(ROS, "tf2_msgs/msg/TFMessage");
        // By hand, big endian: one transform, stamp 77 s, frames "m" and "c".
        let mut b = vec![0x00, 0x00, 0x00, 0x00];
        b.extend_from_slice(&1u32.to_be_bytes());
        b.extend_from_slice(&77i32.to_be_bytes());
        b.extend_from_slice(&5u32.to_be_bytes());
        b.extend_from_slice(&2u32.to_be_bytes());
        b.extend_from_slice(b"m\0\0\0");
        b.extend_from_slice(&2u32.to_be_bytes());
        b.extend_from_slice(b"c\0\0\0");
        // Then the transform: aligned to 8 after "c", 7 doubles.
        b.extend_from_slice(&[0u8; 4 + 56]);
        assert_eq!(tf.find(&b, H).unwrap(), [8]);
        assert_eq!(i32::from_be_bytes(b[8..12].try_into().unwrap()), 77);
        assert!(tf.decode(&b).is_ok(), "the same as the decoder reads");
        // Every cut of a good message is an error or finds what is there, never a panic.
        let list = (0..3).map(|i| transform(i, "frame", "child")).collect();
        let bytes = tf.encode(&st(vec![Value::List(list)])).unwrap();
        for cut in 0..bytes.len() {
            if let Ok(found) = tf.find(&bytes[..cut], H) {
                assert!(found.iter().all(|&o| o + 8 <= cut), "cut {cut}: {found:?}");
            }
        }
        assert!(matches!(tf.find(&[1, 2], H), Err(CdrError::BadHeader)));
        // A count no buffer could hold.
        let mut huge = vec![0x00, 0x01, 0x00, 0x00];
        huge.extend_from_slice(&u32::MAX.to_le_bytes());
        assert!(matches!(tf.find(&huge, H), Err(CdrError::Truncated { .. })));
    }
}
