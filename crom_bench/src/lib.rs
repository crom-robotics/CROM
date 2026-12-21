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

//! Shared pieces of the benchmark programs: workloads, arguments, statistics.
//!
//! The ROS 2 counterparts (`crom_bench_ros`, in C++) implement the same
//! workloads and print the same report, so both sides can be mixed freely.
//!
//! Every message carries its sequence number in the first 8 bytes of `data`
//! and the wall-clock time of publication in `header.stamp`.

#![forbid(unsafe_code)]

/// The worst case of the primitives: `crom_bench_wcet`.
pub mod wcet;

use crom::testing::msg::sensor::{Header, Image, PointCloud2, PointField, Time};
use std::collections::BTreeMap;
use std::time::{SystemTime, UNIX_EPOCH};

/// Which message type a workload uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// `sensor_msgs/msg/Image`
    Image,
    /// `sensor_msgs/msg/PointCloud2`
    Cloud,
}

/// A fixed message shape.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Workload {
    /// Name used on the command line and in reports.
    pub name: String,
    /// Message type.
    pub kind: Kind,
    /// Rows (images, organized clouds) or 1.
    pub height: u32,
    /// Columns, or points per row.
    pub width: u32,
    /// Bytes per row element: pixel size or point size.
    pub step: u32,
}

impl Workload {
    /// A named workload, or `blob:<bytes>` for an image with that many bytes of data.
    pub fn parse(name: &str) -> Result<Self, String> {
        let make = |kind, height, width, step| Workload { name: name.to_string(), kind, height, width, step };
        Ok(match name {
            // 640x480 colour image.
            "image_vga" => make(Kind::Image, 480, 640, 3),
            // 1920x1080 colour image.
            "image_1080p" => make(Kind::Image, 1080, 1920, 3),
            // One revolution of a 16-beam lidar: x, y, z, intensity.
            "cloud_lidar16" => make(Kind::Cloud, 1, 30_000, 16),
            // One revolution of a 64-beam lidar with per-point extras.
            "cloud_lidar64" => make(Kind::Cloud, 1, 131_072, 32),
            // Organized cloud of a 640x480 RGB-D camera: x, y, z, rgb.
            "cloud_rgbd" => make(Kind::Cloud, 480, 640, 32),
            other => {
                let bytes = other.strip_prefix("blob:").and_then(|n| n.parse::<u32>().ok());
                match bytes {
                    Some(n) if n >= 8 => make(Kind::Image, 1, n, 1),
                    _ => return Err(format!("unknown workload '{other}'")),
                }
            }
        })
    }

    /// Size of the `data` field in bytes.
    pub fn data_len(&self) -> usize {
        self.height as usize * self.width as usize * self.step as usize
    }

    /// Capacity a topic needs for this workload: the data plus room for the other fields.
    pub fn capacity(&self) -> usize {
        self.data_len() + 1024
    }

    /// An image of this shape; `data` holds a fixed pattern.
    pub fn image(&self) -> Image {
        Image {
            header: Header { stamp: Time::default(), frame_id: "camera_optical_frame".into() },
            height: self.height,
            width: self.width,
            encoding: if self.step == 3 { "rgb8".into() } else { "mono8".into() },
            is_bigendian: 0,
            step: self.width * self.step,
            data: pattern(self.data_len()),
        }
    }

    /// A point cloud of this shape; `data` holds a fixed pattern.
    pub fn cloud(&self) -> PointCloud2 {
        let mut fields = vec![
            PointField::new("x", 0, PointField::FLOAT32),
            PointField::new("y", 4, PointField::FLOAT32),
            PointField::new("z", 8, PointField::FLOAT32),
        ];
        if self.step >= 32 {
            fields.push(PointField::new("rgb", 16, PointField::UINT32));
        } else {
            fields.push(PointField::new("intensity", 12, PointField::FLOAT32));
        }
        PointCloud2 {
            header: Header { stamp: Time::default(), frame_id: "sensor_frame".into() },
            height: self.height,
            width: self.width,
            fields,
            is_bigendian: false,
            point_step: self.step,
            row_step: self.width * self.step,
            data: pattern(self.data_len()),
            is_dense: true,
        }
    }
}

fn pattern(len: usize) -> Vec<u8> {
    (0..len).map(|i| (i % 251) as u8).collect()
}

/// Wall-clock nanoseconds since the Unix epoch.
pub fn now_ns() -> i64 {
    let d = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    i64::try_from(d.as_nanos()).unwrap_or(i64::MAX)
}

/// Writes a sequence number into the first 8 bytes of a data buffer.
pub fn put_seq(data: &mut [u8], seq: u64) {
    data[..8].copy_from_slice(&seq.to_le_bytes());
}

/// Reads the sequence number from a data buffer; `None` if it is too short.
pub fn get_seq(data: &[u8]) -> Option<u64> {
    Some(u64::from_le_bytes(data.get(..8)?.try_into().ok()?))
}

/// `--key value` command line arguments.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Args(BTreeMap<String, String>);

impl Args {
    /// Parses `--key value` pairs.
    pub fn parse(args: impl IntoIterator<Item = String>) -> Result<Self, String> {
        let mut map = BTreeMap::new();
        let mut it = args.into_iter();
        while let Some(key) = it.next() {
            let name = key.strip_prefix("--").ok_or_else(|| format!("expected --option, got '{key}'"))?;
            let value = it.next().ok_or_else(|| format!("--{name} needs a value"))?;
            if map.insert(name.to_string(), value).is_some() {
                return Err(format!("--{name} given twice"));
            }
        }
        Ok(Args(map))
    }

    /// A text option, or its default.
    pub fn text(&self, name: &str, default: &str) -> String {
        self.0.get(name).cloned().unwrap_or_else(|| default.to_string())
    }

    /// A numeric option, or its default.
    pub fn number(&self, name: &str, default: f64) -> Result<f64, String> {
        match self.0.get(name) {
            None => Ok(default),
            Some(v) => v
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite() && *x >= 0.0)
                .ok_or_else(|| format!("--{name}: bad number '{v}'")),
        }
    }
}

/// Latency statistics, in microseconds.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Summary {
    /// Samples counted.
    pub count: usize,
    /// Smallest.
    pub min: f64,
    /// Arithmetic mean.
    pub mean: f64,
    /// Median.
    pub p50: f64,
    /// 90th percentile.
    pub p90: f64,
    /// 99th percentile.
    pub p99: f64,
    /// 99.9th percentile.
    pub p999: f64,
    /// Largest.
    pub max: f64,
    /// Standard deviation.
    pub stddev: f64,
}

/// Summarizes latencies given in nanoseconds. Percentiles use the nearest-rank method.
pub fn summarize(latencies_ns: &mut [i64]) -> Summary {
    if latencies_ns.is_empty() {
        return Summary::default();
    }
    latencies_ns.sort_unstable();
    let n = latencies_ns.len();
    let us = |ns: i64| ns as f64 / 1000.0;
    let rank = |p: f64| us(latencies_ns[((p * n as f64).ceil() as usize).clamp(1, n) - 1]);
    let mean = latencies_ns.iter().map(|v| us(*v)).sum::<f64>() / n as f64;
    let var = latencies_ns.iter().map(|v| (us(*v) - mean).powi(2)).sum::<f64>() / n as f64;
    Summary {
        count: n,
        min: us(latencies_ns[0]),
        mean,
        p50: rank(0.50),
        p90: rank(0.90),
        p99: rank(0.99),
        p999: rank(0.999),
        max: us(latencies_ns[n - 1]),
        stddev: var.sqrt(),
    }
}

/// CPU seconds (user + system) and peak resident memory in KiB of this process, from `/proc`.
pub fn process_usage() -> (f64, u64) {
    let stat = std::fs::read_to_string("/proc/self/stat").unwrap_or_default();
    // Fields after the command name, which is in parentheses and may contain spaces.
    let fields: Vec<&str> = stat.rsplit(')').next().unwrap_or("").split_whitespace().collect();
    let ticks = |i: usize| fields.get(i).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
    // utime and stime are fields 14 and 15 of the file, 11 and 12 after the name; 100 ticks per second.
    let cpu = (ticks(11) + ticks(12)) / 100.0;
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let peak = status
        .lines()
        .find_map(|l| l.strip_prefix("VmHWM:"))
        .and_then(|v| v.split_whitespace().next())
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    (cpu, peak)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom::Message;

    #[test]
    fn workload_sizes() {
        let size = |n: &str| Workload::parse(n).unwrap().data_len();
        assert_eq!(size("image_vga"), 921_600);
        assert_eq!(size("image_1080p"), 6_220_800);
        assert_eq!(size("cloud_lidar16"), 480_000);
        assert_eq!(size("cloud_lidar64"), 4_194_304);
        assert_eq!(size("cloud_rgbd"), 9_830_400);
        assert_eq!(size("blob:64"), 64);
        assert_eq!(size("blob:8"), 8);
        for bad in ["", "blob:", "blob:7", "blob:x", "blob:-1", "image", "blob:99999999999"] {
            assert!(Workload::parse(bad).is_err(), "{bad:?}");
        }
    }

    // The encoded message must fit the capacity the programs ask for, and carry the shape.
    #[test]
    fn messages_fit_and_are_consistent() {
        for name in ["blob:8", "blob:64", "image_vga", "image_1080p", "cloud_lidar16", "cloud_lidar64", "cloud_rgbd"] {
            let w = Workload::parse(name).unwrap();
            let mut out = Vec::new();
            match w.kind {
                Kind::Image => {
                    let m = w.image();
                    assert_eq!(m.data.len(), (m.step * m.height) as usize, "{name}");
                    m.encode(&mut out).unwrap();
                }
                Kind::Cloud => {
                    let m = w.cloud();
                    assert_eq!(m.data.len(), (m.row_step * m.height) as usize, "{name}");
                    assert_eq!(m.row_step, m.point_step * m.width);
                    assert!(m.fields.iter().all(|f| f.offset + 4 <= m.point_step));
                    m.encode(&mut out).unwrap();
                }
            }
            assert!(out.len() <= w.capacity(), "{name}: {} > {}", out.len(), w.capacity());
            assert!(out.len() > w.data_len());
        }
    }

    #[test]
    fn sequence_numbers_in_data() {
        let mut data = vec![0xaa; 16];
        for seq in [0, 1, u64::MAX, 0x0102030405060708] {
            put_seq(&mut data, seq);
            assert_eq!(get_seq(&data), Some(seq));
        }
        assert_eq!(data[8..], [0xaa; 8], "only the first 8 bytes are touched");
        assert_eq!(get_seq(&[1, 2, 3]), None);
    }

    #[test]
    fn argument_parsing() {
        let args = |v: &[&str]| Args::parse(v.iter().map(|s| s.to_string()));
        let a = args(&["--rate", "100", "--topic", "/bench"]).unwrap();
        assert_eq!(a.number("rate", 1.0), Ok(100.0));
        assert_eq!(a.number("duration", 10.0), Ok(10.0));
        assert_eq!(a.text("topic", "/x"), "/bench");
        assert_eq!(a.text("workload", "blob:64"), "blob:64");
        assert!(a.number("topic", 0.0).is_err());
        assert!(args(&["rate", "1"]).is_err());
        assert!(args(&["--rate"]).is_err());
        assert!(args(&["--rate", "1", "--rate", "2"]).is_err());
        assert!(args(&["--rate", "-1"]).unwrap().number("rate", 0.0).is_err());
        assert!(args(&["--rate", "nan"]).unwrap().number("rate", 0.0).is_err());
        assert_eq!(args(&[]).unwrap(), Args::default());
    }

    #[test]
    fn statistics() {
        assert_eq!(summarize(&mut []), Summary::default());
        let s = summarize(&mut [5_000]);
        assert_eq!((s.count, s.min, s.p50, s.p999, s.max, s.stddev), (1, 5.0, 5.0, 5.0, 5.0, 0.0));
        // 1..=1000 microseconds, shuffled.
        let mut v: Vec<i64> = (1..=1000).map(|i| ((i * 7919) % 1000 + 1) * 1000).collect();
        let s = summarize(&mut v);
        assert_eq!((s.count, s.min, s.max), (1000, 1.0, 1000.0));
        assert_eq!((s.p50, s.p90, s.p99, s.p999), (500.0, 900.0, 990.0, 999.0));
        assert!((s.mean - 500.5).abs() < 1e-9);
        assert!((s.stddev - 288.675).abs() < 0.01);
        // Negative values (a clock that stepped back) do not break anything.
        let s = summarize(&mut [-2_000, 4_000]);
        assert_eq!((s.min, s.max, s.mean), (-2.0, 4.0, 1.0));
    }

    #[test]
    fn own_usage_is_readable() {
        let (cpu, peak) = process_usage();
        assert!(cpu >= 0.0);
        assert!(peak > 0, "peak memory of a running process");
        assert!(now_ns() > 1_700_000_000_000_000_000);
    }
}
