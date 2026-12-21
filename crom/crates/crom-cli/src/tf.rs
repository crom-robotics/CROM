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

//! `crom tf` (D-90): the frames of the domain as the core sees them (`Tf`,
//! `TfTree::frame_info`), drawn, listed, echoed, and a static transform told. What comes
//! from ROS 2 through cromd is seen the same.

use crate::json::Value;
use crom::types::Source;
use crom::{Component, FrameInfo, StampedTransform, Tf, TfTree, Time, Transform};
use std::collections::BTreeMap;
use std::time::{Duration, Instant};

// How often the transforms are taken in while listening.
const LOOK_EVERY: Duration = Duration::from_millis(20);

/// Listens to `/tf` and `/tf_static` for `wait`: what was told by then.
pub fn listen<S: Source>(component: &mut Component<S>, wait: Duration) -> Result<Tf, String> {
    let mut tf = component.tf().map_err(|e| e.to_string())?;
    let until = Instant::now() + wait;
    loop {
        // A message that is not a transform is its sender's business: the rest are in.
        let _ = tf.update();
        let left = until.saturating_duration_since(Instant::now());
        if left.is_zero() || !crom::ok() {
            break;
        }
        std::thread::sleep(left.min(LOOK_EVERY));
    }
    Ok(tf)
}

/// What is known of every frame, sorted by name.
pub fn frames(tree: &TfTree) -> Vec<FrameInfo> {
    tree.frames().into_iter().filter_map(|f| tree.frame_info(f)).collect()
}

// The children of each frame, sorted, and the roots.
fn children(frames: &[FrameInfo]) -> (BTreeMap<&str, Vec<&str>>, Vec<&str>) {
    let mut kids: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    let mut roots = Vec::new();
    for f in frames {
        match &f.parent {
            Some(p) => kids.entry(p.as_str()).or_default().push(&f.name),
            None => roots.push(f.name.as_str()),
        }
    }
    (kids, roots)
}

// How a frame is told: static, or its rate and age.
fn how(f: &FrameInfo, now: Time) -> String {
    if f.fixed {
        return "static".to_string();
    }
    let rate = f.hz.map(|hz| format!("{hz:.1} Hz"));
    let age = f.newest.map(|t| age_text(now.nanoseconds().saturating_sub(t.nanoseconds())));
    match (rate, age) {
        (Some(r), Some(a)) => format!("{r}, {a} old"),
        (None, Some(a)) => format!("told once, {a} old"),
        _ => String::new(),
    }
}

fn age_text(ns: i64) -> String {
    let ns = ns.max(0);
    if ns < 1_000_000_000 {
        format!("{} ms", ns / 1_000_000)
    } else {
        format!("{:.1} s", ns as f64 / 1e9)
    }
}

/// `crom tf tree`: the frames drawn as trees, from `root` if given (an error that lists the
/// frames if there is none of that name). Vertical, each frame with how it is told; or
/// horizontal, the names only.
pub fn tree_text(frames: &[FrameInfo], root: Option<&str>, horizontal: bool, now: Time) -> Result<String, String> {
    if frames.is_empty() {
        return Err("no transforms were told on /tf or /tf_static".to_string());
    }
    let (kids, roots) = children(frames);
    let roots: Vec<&str> = match root {
        Some(r) => {
            let r = r.trim_start_matches('/');
            if !frames.iter().any(|f| f.name == r) {
                let names: Vec<&str> = frames.iter().map(|f| f.name.as_str()).collect();
                return Err(format!("no frame '{r}': there are {}", names.join(", ")));
            }
            vec![frames.iter().find(|f| f.name == r).map(|f| f.name.as_str()).unwrap_or(r)]
        }
        None => roots,
    };
    let info: BTreeMap<&str, &FrameInfo> = frames.iter().map(|f| (f.name.as_str(), f)).collect();
    let mut out = String::new();
    for (i, root) in roots.iter().enumerate() {
        if i > 0 {
            out.push('\n');
        }
        let lines = if horizontal {
            across(root, &kids)
        } else {
            let mut lines = vec![root.to_string()];
            down(root, &kids, &info, now, "", &mut lines);
            lines
        };
        for line in lines {
            out.push_str(line.trim_end());
            out.push('\n');
        }
    }
    if root.is_none() && roots.len() > 1 {
        out.push_str(&format!("\n{} trees that are not joined: {}\n", roots.len(), roots.join(", ")));
    }
    Ok(out)
}

// The children of `frame`, one per line below it.
fn down(
    frame: &str,
    kids: &BTreeMap<&str, Vec<&str>>,
    info: &BTreeMap<&str, &FrameInfo>,
    now: Time,
    prefix: &str,
    lines: &mut Vec<String>,
) {
    let Some(list) = kids.get(frame) else { return };
    for (i, kid) in list.iter().enumerate() {
        let last = i + 1 == list.len();
        let what = info.get(kid).map(|f| how(f, now)).unwrap_or_default();
        let label = if what.is_empty() { kid.to_string() } else { format!("{kid}  {what}") };
        lines.push(format!("{prefix}{}{label}", if last { "└── " } else { "├── " }));
        let deeper = format!("{prefix}{}", if last { "    " } else { "│   " });
        down(kid, kids, info, now, &deeper, lines);
    }
}

// `frame` and its children to the right: `map ── odom ─┬─ a`, the others below.
fn across(frame: &str, kids: &BTreeMap<&str, Vec<&str>>) -> Vec<String> {
    let list = kids.get(frame).map(Vec::as_slice).unwrap_or(&[]);
    let pad = " ".repeat(frame.chars().count());
    match list {
        [] => vec![frame.to_string()],
        [only] => {
            let sub = across(only, kids);
            let mut lines = vec![format!("{frame} ── {}", sub[0])];
            lines.extend(sub[1..].iter().map(|l| format!("{pad}    {l}")));
            lines
        }
        many => {
            let mut lines = Vec::new();
            for (i, kid) in many.iter().enumerate() {
                let sub = across(kid, kids);
                let last = i + 1 == many.len();
                let (head, rest) = match (i, last) {
                    (0, _) => (format!("{frame} ─┬─ "), "  │  "),
                    (_, false) => (format!("{pad}  ├─ "), "  │  "),
                    (_, true) => (format!("{pad}  └─ "), "     "),
                };
                lines.push(format!("{head}{}", sub[0]));
                lines.extend(sub[1..].iter().map(|l| format!("{pad}{rest}{l}")));
            }
            lines
        }
    }
}

/// `crom tf list`: one line per frame: its parent and how it is told.
pub fn list_text(frames: &[FrameInfo], now: Time) -> Result<String, String> {
    if frames.is_empty() {
        return Err("no transforms were told on /tf or /tf_static".to_string());
    }
    let width = |f: fn(&FrameInfo) -> usize| frames.iter().map(f).max().unwrap_or(0);
    let name_w = width(|f| f.name.chars().count()).max("frame".len());
    let parent_w = width(|f| f.parent.as_deref().map_or(1, |p| p.chars().count())).max("parent".len());
    let mut out = format!("{:name_w$}  {:parent_w$}  told\n", "frame", "parent");
    for f in frames {
        let told = if f.parent.is_none() { "root".to_string() } else { how(f, now) };
        out.push_str(&format!("{:name_w$}  {:parent_w$}  {told}\n", f.name, f.parent.as_deref().unwrap_or("-")));
    }
    Ok(out)
}

/// The frames as JSON, for `tree --json` and `list --json`: one line, checked against its shape.
pub fn frames_json(frames: &[FrameInfo], now: Time) -> String {
    let list = Value::List(
        frames
            .iter()
            .map(|f| {
                Value::obj(vec![
                    ("frame", Value::Str(f.name.clone())),
                    ("parent", f.parent.clone().map_or(Value::Null, Value::Str)),
                    ("static", Value::Bool(f.fixed)),
                    ("hz", f.hz.map_or(Value::Null, Value::Num)),
                    (
                        "age_s",
                        f.newest.map_or(Value::Null, |t| {
                            Value::Num(now.nanoseconds().saturating_sub(t.nanoseconds()).max(0) as f64 / 1e9)
                        }),
                    ),
                ])
            })
            .collect(),
    );
    crom::system::shape::say(&crom::system::shape::TF_FRAMES, &Value::answer(vec![("frames", list)]))
}

/// `crom tf echo <source> <target>`, as `tf2_echo`: where `target` is in `source`.
pub fn echo_text(source: &str, target: &str, found: &StampedTransform, now: Time) -> String {
    let t = found.transform;
    let [x, y, z] = t.translation;
    let [qx, qy, qz, qw] = t.rotation;
    let [r, p, w] = t.rpy();
    let deg = |a: f64| a.to_degrees();
    let at = found.stamp.nanoseconds();
    // Between frames that never move, the transform holds at any instant.
    let when = if at == 0 {
        "Static".to_string()
    } else {
        format!("At {:.3} s ({} old)", at as f64 / 1e9, age_text(now.nanoseconds().saturating_sub(at)))
    };
    format!(
        "{when}{}, {target} in {source}:\n\
         - Translation: [{x:.3}, {y:.3}, {z:.3}]\n\
         - Rotation: in Quaternion [{qx:.3}, {qy:.3}, {qz:.3}, {qw:.3}]\n\
         \x20           in RPY (radian) [{r:.3}, {p:.3}, {w:.3}]\n\
         \x20           in RPY (degree) [{:.3}, {:.3}, {:.3}]\n",
        if found.extrapolated { ", extrapolated" } else { "" },
        deg(r),
        deg(p),
        deg(w),
    )
}

/// One transform of `echo` as a line of JSON, checked against its shape.
pub fn echo_json(source: &str, target: &str, found: &StampedTransform, now: Time) -> String {
    let t = found.transform;
    let at = found.stamp.nanoseconds();
    let list = |v: &[f64]| Value::List(v.iter().map(|x| Value::Num(*x)).collect());
    let said = Value::answer(vec![
        ("source", Value::Str(source.to_string())),
        ("target", Value::Str(target.to_string())),
        ("static", Value::Bool(at == 0)),
        ("stamp_s", if at == 0 { Value::Null } else { Value::Num(at as f64 / 1e9) }),
        (
            "age_s",
            if at == 0 { Value::Null } else { Value::Num(now.nanoseconds().saturating_sub(at).max(0) as f64 / 1e9) },
        ),
        ("extrapolated", Value::Bool(found.extrapolated)),
        ("translation", list(&t.translation)),
        ("quaternion", list(&t.rotation)),
        ("rpy", list(&t.rpy())),
    ]);
    crom::system::shape::say(&crom::system::shape::TF_ECHO, &said)
}

/// What `echo` shows until a transform is found: why there is none (said once while it lasts).
pub fn echo<S: Source>(
    component: &mut Component<S>,
    source: &str,
    target: &str,
    every: Duration,
    limits: crate::Limits,
    mut found: impl FnMut(&StampedTransform, Time),
    mut waiting: impl FnMut(&str),
) -> Result<u64, String> {
    // Ctrl-C ends it in order.
    crom::init();
    let mut tf = listen(component, Duration::ZERO)?;
    let start = Instant::now();
    let mut said = 0u64;
    let mut last_why = String::new();
    let mut next = Instant::now();
    while crom::ok() && limits.count.map_or(true, |n| said < n) && limits.timeout.map_or(true, |t| start.elapsed() < t)
    {
        let _ = tf.update();
        if Instant::now() >= next {
            next += every;
            match tf.latest(source, target) {
                Ok(stamped) => {
                    found(&stamped, component.now());
                    said += 1;
                    last_why.clear();
                }
                Err(e) => {
                    let why = e.to_string();
                    if why != last_why {
                        waiting(&why);
                        last_why = why;
                    }
                }
            }
        }
        std::thread::sleep(
            LOOK_EVERY.min(next.saturating_duration_since(Instant::now())).max(Duration::from_millis(1)),
        );
    }
    Ok(said)
}

/// `crom tf static set`: tells `child` where it is in `parent`, for good, and stays until
/// asked to stop (Ctrl-C) or `timeout`, as `static_transform_publisher`.
pub fn static_set<S: Source>(
    component: &mut Component<S>,
    parent: &str,
    child: &str,
    transform: Transform,
    timeout: Option<Duration>,
) -> Result<(), String> {
    crom::init();
    let mut tell = component.tf_broadcaster().map_err(|e| e.to_string())?;
    tell.send_static(parent, child, transform).map_err(|e| e.to_string())?;
    let start = Instant::now();
    while crom::ok() && timeout.map_or(true, |t| start.elapsed() < t) {
        std::thread::sleep(Duration::from_millis(100));
    }
    Ok(())
}
