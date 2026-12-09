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

//! `sensor_msgs` types for heavy data: images and point clouds.

use super::cdr::{Reader, Sink, SliceSink, Writer};
use crate::{Message, MessageError, Viewable};

/// `builtin_interfaces/msg/Time`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Time {
    /// Seconds.
    pub sec: i32,
    /// Nanoseconds.
    pub nanosec: u32,
}

impl Time {
    /// From nanoseconds since the epoch. Saturates at the limits of the type.
    pub fn from_nanos(ns: i64) -> Self {
        let sec = ns.div_euclid(1_000_000_000);
        Time {
            sec: i32::try_from(sec).unwrap_or(if sec < 0 { i32::MIN } else { i32::MAX }),
            nanosec: ns.rem_euclid(1_000_000_000) as u32,
        }
    }

    /// Nanoseconds since the epoch.
    pub fn as_nanos(&self) -> i64 {
        i64::from(self.sec) * 1_000_000_000 + i64::from(self.nanosec)
    }
}

/// `std_msgs/msg/Header`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Header {
    /// Acquisition time.
    pub stamp: Time,
    /// Coordinate frame.
    pub frame_id: String,
}

impl Header {
    fn write<S: Sink>(&self, w: &mut Writer<'_, S>) -> Result<(), MessageError> {
        w.i32(self.stamp.sec);
        w.u32(self.stamp.nanosec);
        w.string(&self.frame_id)
    }
}

// Puts `text` in `s`, reusing what it holds.
fn set(s: &mut String, text: &str) {
    s.clear();
    s.push_str(text);
}

// Puts `bytes` in `v`, reusing what it holds.
fn set_bytes(v: &mut Vec<u8>, bytes: &[u8]) {
    v.clear();
    v.extend_from_slice(bytes);
}

/// A [`Header`] read in place.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HeaderView<'a> {
    /// Acquisition time.
    pub stamp: Time,
    /// Coordinate frame.
    pub frame_id: &'a str,
}

impl<'a> HeaderView<'a> {
    fn read(r: &mut Reader<'a>) -> Result<Self, MessageError> {
        Ok(HeaderView { stamp: Time { sec: r.i32()?, nanosec: r.u32()? }, frame_id: r.str()? })
    }
}

/// `sensor_msgs/msg/Image`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Image {
    /// Header.
    pub header: Header,
    /// Rows.
    pub height: u32,
    /// Columns.
    pub width: u32,
    /// Pixel encoding, e.g. `rgb8`.
    pub encoding: String,
    /// Whether the data is big endian.
    pub is_bigendian: u8,
    /// Row length in bytes.
    pub step: u32,
    /// Pixel data, `step * height` bytes.
    pub data: Vec<u8>,
}

impl Image {
    fn write<S: Sink>(&self, out: &mut S) -> Result<(), MessageError> {
        let mut w = Writer::new(out);
        self.header.write(&mut w)?;
        w.u32(self.height);
        w.u32(self.width);
        w.string(&self.encoding)?;
        w.u8(self.is_bigendian);
        w.u32(self.step);
        w.bytes(&self.data)
    }
}

impl Message for Image {
    const TYPE: &'static str = "sensor_msgs/msg/Image";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        self.write(out)
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let v = Self::view(bytes)?;
        Ok(Image {
            header: Header { stamp: v.header.stamp, frame_id: v.header.frame_id.to_string() },
            height: v.height,
            width: v.width,
            encoding: v.encoding.to_string(),
            is_bigendian: v.is_bigendian,
            step: v.step,
            data: v.data.to_vec(),
        })
    }

    fn decode_into(&mut self, bytes: &[u8]) -> Result<(), MessageError> {
        let v = Self::view(bytes)?;
        self.header.stamp = v.header.stamp;
        set(&mut self.header.frame_id, v.header.frame_id);
        (self.height, self.width, self.is_bigendian, self.step) = (v.height, v.width, v.is_bigendian, v.step);
        set(&mut self.encoding, v.encoding);
        set_bytes(&mut self.data, v.data);
        Ok(())
    }

    const IN_PLACE: bool = true;

    fn encode_into(&self, buf: &mut [u8]) -> Result<usize, MessageError> {
        let mut sink = SliceSink::new(buf);
        self.write(&mut sink)?;
        Ok(sink.position())
    }
}

/// An [`Image`] read in place: the pixels are not copied.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImageView<'a> {
    /// Header.
    pub header: HeaderView<'a>,
    /// Rows.
    pub height: u32,
    /// Columns.
    pub width: u32,
    /// Pixel encoding.
    pub encoding: &'a str,
    /// Whether the data is big endian.
    pub is_bigendian: u8,
    /// Row length in bytes.
    pub step: u32,
    /// Pixel data.
    pub data: &'a [u8],
}

impl Viewable for Image {
    type View<'a> = ImageView<'a>;

    fn view(bytes: &[u8]) -> Result<ImageView<'_>, MessageError> {
        let mut r = Reader::new(bytes)?;
        Ok(ImageView {
            header: HeaderView::read(&mut r)?,
            height: r.u32()?,
            width: r.u32()?,
            encoding: r.str()?,
            is_bigendian: r.u8()?,
            step: r.u32()?,
            data: r.bytes()?,
        })
    }
}

/// `sensor_msgs/msg/PointField`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PointField {
    /// Field name, e.g. `x`.
    pub name: String,
    /// Offset from the start of the point.
    pub offset: u32,
    /// Data type code (`FLOAT32` is 7).
    pub datatype: u8,
    /// Number of elements.
    pub count: u32,
}

impl PointField {
    /// `datatype` of a 32-bit float.
    pub const FLOAT32: u8 = 7;
    /// `datatype` of a 32-bit unsigned integer.
    pub const UINT32: u8 = 6;

    /// A single-element field.
    pub fn new(name: &str, offset: u32, datatype: u8) -> Self {
        PointField { name: name.to_string(), offset, datatype, count: 1 }
    }
}

/// `sensor_msgs/msg/PointCloud2`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PointCloud2 {
    /// Header.
    pub header: Header,
    /// Rows; 1 for an unorganized cloud.
    pub height: u32,
    /// Points per row.
    pub width: u32,
    /// Layout of one point.
    pub fields: Vec<PointField>,
    /// Whether the data is big endian.
    pub is_bigendian: bool,
    /// Size of one point in bytes.
    pub point_step: u32,
    /// Size of one row in bytes.
    pub row_step: u32,
    /// Point data, `row_step * height` bytes.
    pub data: Vec<u8>,
    /// True if there are no invalid points.
    pub is_dense: bool,
}

impl PointCloud2 {
    fn write<S: Sink>(&self, out: &mut S) -> Result<(), MessageError> {
        let mut w = Writer::new(out);
        self.header.write(&mut w)?;
        w.u32(self.height);
        w.u32(self.width);
        w.len(self.fields.len())?;
        for f in &self.fields {
            w.string(&f.name)?;
            w.u32(f.offset);
            w.u8(f.datatype);
            w.u32(f.count);
        }
        w.bool(self.is_bigendian);
        w.u32(self.point_step);
        w.u32(self.row_step);
        w.bytes(&self.data)?;
        w.bool(self.is_dense);
        Ok(())
    }
}

impl Message for PointCloud2 {
    const TYPE: &'static str = "sensor_msgs/msg/PointCloud2";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        self.write(out)
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let v = Self::view(bytes)?;
        Ok(PointCloud2 {
            header: Header { stamp: v.header.stamp, frame_id: v.header.frame_id.to_string() },
            height: v.height,
            width: v.width,
            fields: v.fields,
            is_bigendian: v.is_bigendian,
            point_step: v.point_step,
            row_step: v.row_step,
            data: v.data.to_vec(),
            is_dense: v.is_dense,
        })
    }

    fn decode_into(&mut self, bytes: &[u8]) -> Result<(), MessageError> {
        let mut r = Reader::new(bytes)?;
        let header = HeaderView::read(&mut r)?;
        self.header.stamp = header.stamp;
        set(&mut self.header.frame_id, header.frame_id);
        (self.height, self.width) = (r.u32()?, r.u32()?);
        let n = r.u32()? as usize;
        // Each field takes at least 13 bytes: refuse counts the buffer cannot hold.
        if n > r.remaining() / 13 {
            return Err(MessageError("truncated message".into()));
        }
        self.fields.truncate(n);
        self.fields.resize_with(n, PointField::default);
        for f in &mut self.fields {
            set(&mut f.name, r.str()?);
            (f.offset, f.datatype, f.count) = (r.u32()?, r.u8()?, r.u32()?);
        }
        (self.is_bigendian, self.point_step, self.row_step) = (r.bool()?, r.u32()?, r.u32()?);
        set_bytes(&mut self.data, r.bytes()?);
        self.is_dense = r.bool()?;
        Ok(())
    }

    const IN_PLACE: bool = true;

    fn encode_into(&self, buf: &mut [u8]) -> Result<usize, MessageError> {
        let mut sink = SliceSink::new(buf);
        self.write(&mut sink)?;
        Ok(sink.position())
    }
}

/// A [`PointCloud2`] read in place: the points are not copied.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PointCloud2View<'a> {
    /// Header.
    pub header: HeaderView<'a>,
    /// Rows; 1 for an unorganized cloud.
    pub height: u32,
    /// Points per row.
    pub width: u32,
    /// Layout of one point (a handful of small entries, copied).
    pub fields: Vec<PointField>,
    /// Whether the data is big endian.
    pub is_bigendian: bool,
    /// Size of one point in bytes.
    pub point_step: u32,
    /// Size of one row in bytes.
    pub row_step: u32,
    /// Point data.
    pub data: &'a [u8],
    /// True if there are no invalid points.
    pub is_dense: bool,
}

impl Viewable for PointCloud2 {
    type View<'a> = PointCloud2View<'a>;

    fn view(bytes: &[u8]) -> Result<PointCloud2View<'_>, MessageError> {
        let mut r = Reader::new(bytes)?;
        let header = HeaderView::read(&mut r)?;
        let (height, width) = (r.u32()?, r.u32()?);
        let n = r.u32()? as usize;
        // Each field takes at least 13 bytes: refuse counts the buffer cannot hold.
        if n > r.remaining() / 13 {
            return Err(MessageError("truncated message".into()));
        }
        let mut fields = Vec::with_capacity(n);
        for _ in 0..n {
            fields.push(PointField { name: r.string()?, offset: r.u32()?, datatype: r.u8()?, count: r.u32()? });
        }
        Ok(PointCloud2View {
            header,
            height,
            width,
            fields,
            is_bigendian: r.bool()?,
            point_step: r.u32()?,
            row_step: r.u32()?,
            data: r.bytes()?,
            is_dense: r.bool()?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom_idl::cdr::{Codec, Value};
    use crom_idl::{MemorySource, Registry};

    // The real ROS 2 definitions, comments removed.
    fn registry() -> Registry<MemorySource> {
        let mut s = MemorySource::new();
        s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
            .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
            .insert(
                "sensor_msgs/msg/Image",
                "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\n\
                 uint32 step\nuint8[] data",
            )
            .insert(
                "sensor_msgs/msg/PointField",
                "uint8 INT8=1\nuint8 FLOAT32=7\nstring name\nuint32 offset\nuint8 datatype\nuint32 count",
            )
            .insert(
                "sensor_msgs/msg/PointCloud2",
                "std_msgs/Header header\nuint32 height\nuint32 width\nPointField[] fields\nbool is_bigendian\n\
                 uint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense",
            );
        Registry::new(s)
    }

    fn header_value(h: &Header) -> Value {
        Value::Struct(vec![
            Value::Struct(vec![Value::I32(h.stamp.sec), Value::U32(h.stamp.nanosec)]),
            Value::String(h.frame_id.clone()),
        ])
    }

    fn image_value(m: &Image) -> Value {
        Value::Struct(vec![
            header_value(&m.header),
            Value::U32(m.height),
            Value::U32(m.width),
            Value::String(m.encoding.clone()),
            Value::U8(m.is_bigendian),
            Value::U32(m.step),
            Value::Bytes(m.data.clone()),
        ])
    }

    fn cloud_value(m: &PointCloud2) -> Value {
        let fields = m
            .fields
            .iter()
            .map(|f| {
                Value::Struct(vec![
                    Value::String(f.name.clone()),
                    Value::U32(f.offset),
                    Value::U8(f.datatype),
                    Value::U32(f.count),
                ])
            })
            .collect();
        Value::Struct(vec![
            header_value(&m.header),
            Value::U32(m.height),
            Value::U32(m.width),
            Value::List(fields),
            Value::Bool(m.is_bigendian),
            Value::U32(m.point_step),
            Value::U32(m.row_step),
            Value::Bytes(m.data.clone()),
            Value::Bool(m.is_dense),
        ])
    }

    fn images() -> Vec<Image> {
        // Frame ids and encodings of every length mod 4 move the alignment padding around.
        let mut out = vec![Image::default()];
        for (frame, encoding, n) in
            [("", "", 0usize), ("a", "rgb8", 1), ("ab", "mono8", 2), ("abc", "bgra8", 3), ("camera_link", "16UC1", 97)]
        {
            out.push(Image {
                header: Header { stamp: Time { sec: -5, nanosec: 999_999_999 }, frame_id: frame.into() },
                height: 480,
                width: u32::MAX,
                encoding: encoding.into(),
                is_bigendian: 1,
                step: 1920,
                data: (0..n).map(|i| i as u8).collect(),
            });
        }
        out
    }

    fn clouds() -> Vec<PointCloud2> {
        let xyz = vec![
            PointField::new("x", 0, PointField::FLOAT32),
            PointField::new("y", 4, PointField::FLOAT32),
            PointField::new("z", 8, PointField::FLOAT32),
            PointField { name: "rgb".into(), offset: 16, datatype: PointField::UINT32, count: 1 },
        ];
        let mut out = vec![PointCloud2::default()];
        for (frame, fields, n, dense) in [
            ("", vec![], 0usize, false),
            ("lidar", xyz.clone(), 64, true),
            ("ab", xyz[..1].to_vec(), 5, false),
            ("abc", xyz, 3, true),
        ] {
            out.push(PointCloud2 {
                header: Header { stamp: Time { sec: i32::MAX, nanosec: 1 }, frame_id: frame.into() },
                height: 1,
                width: 2,
                fields,
                is_bigendian: !dense,
                point_step: 32,
                row_step: 64,
                data: (0..n).map(|i| (i * 7) as u8).collect(),
                is_dense: dense,
            });
        }
        out
    }

    // The hand-written encoding must be byte for byte what the generic codec produces
    // from the ROS definition, and must read back what the codec wrote.
    #[test]
    fn image_matches_the_generic_codec() {
        let codec = Codec::new(&mut registry(), Image::TYPE).unwrap();
        for m in images() {
            let mut ours = Vec::new();
            m.encode(&mut ours).unwrap();
            assert_eq!(ours, codec.encode(&image_value(&m)).unwrap(), "{m:?}");
            assert_eq!(Image::decode(&ours).unwrap(), m);
            assert_eq!(codec.decode(&ours).unwrap(), image_value(&m));
        }
    }

    #[test]
    fn point_cloud_matches_the_generic_codec() {
        let codec = Codec::new(&mut registry(), PointCloud2::TYPE).unwrap();
        for m in clouds() {
            let mut ours = Vec::new();
            m.encode(&mut ours).unwrap();
            assert_eq!(ours, codec.encode(&cloud_value(&m)).unwrap(), "{m:?}");
            assert_eq!(PointCloud2::decode(&ours).unwrap(), m);
            assert_eq!(codec.decode(&ours).unwrap(), cloud_value(&m));
        }
    }

    // Encoding into a buffer gives the same bytes as encoding into a vector, for every
    // message, and reports the needed size for every buffer that is too small.
    #[test]
    fn in_place_encoding_matches() {
        fn check<M: Message>(m: &M) {
            let mut expected = Vec::new();
            m.encode(&mut expected).unwrap();
            let mut buf = vec![0xaa; expected.len() + 5];
            assert_eq!(m.encode_into(&mut buf), Ok(expected.len()));
            assert_eq!(buf[..expected.len()], expected[..]);
            assert_eq!(buf[expected.len()..], [0xaa; 5], "bytes past the message are untouched");
            for short in [0, 1, 4, expected.len() / 2, expected.len() - 1] {
                let mut small = vec![0u8; short];
                assert_eq!(m.encode_into(&mut small), Ok(expected.len()), "into {short} bytes");
            }
            assert!(M::IN_PLACE);
        }
        images().iter().for_each(check);
        clouds().iter().for_each(check);
    }

    // A view shows exactly what a full decode gives, and its data points into the input.
    #[test]
    fn views_borrow_the_input() {
        for m in images() {
            let mut bytes = Vec::new();
            m.encode(&mut bytes).unwrap();
            let v = Image::view(&bytes).unwrap();
            assert_eq!((v.header.stamp, v.header.frame_id), (m.header.stamp, m.header.frame_id.as_str()));
            assert_eq!(
                (v.height, v.width, v.encoding, v.is_bigendian, v.step),
                (m.height, m.width, m.encoding.as_str(), m.is_bigendian, m.step)
            );
            assert_eq!(v.data, &m.data[..]);
            if !m.data.is_empty() {
                let range = bytes.as_ptr_range();
                assert!(range.contains(&v.data.as_ptr()), "the data must not be copied");
            }
        }
        for m in clouds() {
            let mut bytes = Vec::new();
            m.encode(&mut bytes).unwrap();
            let v = PointCloud2::view(&bytes).unwrap();
            assert_eq!((v.height, v.width, v.point_step, v.row_step), (m.height, m.width, m.point_step, m.row_step));
            assert_eq!((v.is_bigendian, v.is_dense, &v.fields), (m.is_bigendian, m.is_dense, &m.fields));
            assert_eq!((v.header.frame_id, v.data), (m.header.frame_id.as_str(), &m.data[..]));
            if !m.data.is_empty() {
                assert!(bytes.as_ptr_range().contains(&v.data.as_ptr()), "the data must not be copied");
            }
        }
    }

    // Every strict prefix and every single-byte corruption fails cleanly or decodes: never a panic.
    #[test]
    fn malformed_input_never_panics() {
        let mut image = Vec::new();
        images().pop().unwrap().encode(&mut image).unwrap();
        let mut cloud = Vec::new();
        clouds().pop().unwrap().encode(&mut cloud).unwrap();
        for cut in 0..image.len() {
            assert!(Image::decode(&image[..cut]).is_err(), "image cut at {cut}");
        }
        for cut in 0..cloud.len() {
            assert!(PointCloud2::decode(&cloud[..cut]).is_err(), "cloud cut at {cut}");
        }
        for i in 0..cloud.len() {
            for flip in [0x01u8, 0x80, 0xff] {
                let mut b = cloud.clone();
                b[i] ^= flip;
                let _ = PointCloud2::decode(&b);
                if i < image.len() {
                    let mut b = image.clone();
                    b[i] ^= flip;
                    let _ = Image::decode(&b);
                }
            }
        }
        // A field count far beyond the buffer is refused before allocating.
        let mut huge = Vec::new();
        PointCloud2::default().encode(&mut huge).unwrap();
        // 4 header + stamp (8) + empty frame_id (5, padded to 8) + height + width = offset 28.
        huge[28..32].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(PointCloud2::decode(&huge).is_err());
    }

    #[test]
    fn strings_with_nul_are_refused() {
        let mut out = Vec::new();
        let bad = Image { encoding: "rg\0b8".into(), ..Image::default() };
        assert!(bad.encode(&mut out).is_err());
        let bad = PointCloud2 { fields: vec![PointField::new("x\0", 0, 7)], ..PointCloud2::default() };
        assert!(bad.encode(&mut Vec::new()).is_err());
    }

    #[test]
    fn time_conversions() {
        for ns in [0i64, 1, 999_999_999, 1_000_000_000, 1_796_590_000_123_456_789, -1, -1_000_000_001] {
            assert_eq!(Time::from_nanos(ns).as_nanos(), ns, "{ns}");
            assert!(Time::from_nanos(ns).nanosec < 1_000_000_000);
        }
        assert_eq!(Time::from_nanos(-1), Time { sec: -1, nanosec: 999_999_999 });
        // Beyond what int32 seconds can hold: saturates instead of wrapping.
        assert_eq!(Time::from_nanos(i64::MAX).sec, i32::MAX);
        assert_eq!(Time::from_nanos(i64::MIN).sec, i32::MIN);
    }
}
