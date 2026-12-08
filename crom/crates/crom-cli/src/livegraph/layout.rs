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

//! Where everything goes: boxes in columns, from who writes to who reads, and every link
//! drawn with straight segments that never cross a box.
//!
//! A link to the next column turns once, in the gap between the two. Any other link (one
//! that skips columns, goes back, or stays in its column) goes down to a lane below every
//! box, along it, and up again: longer, but always clear.
//!
//! Links with the same source, kind and name are one bus: they leave by the same port and
//! share the track after it and the lane, and branch where their targets part.

use super::model::{Link, Model, NodeBox};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

/// The widest a box gets; longer names are cut.
pub const MAX_BOX_WIDTH: usize = 34;
const MIN_BOX_WIDTH: usize = 14;
// Rows between two boxes of a column.
const BOX_GAP: usize = 1;
// Widest label written on a link; longer names are cut.
const MAX_LABEL: usize = 20;

/// A box, placed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Placed {
    /// Its column.
    pub column: usize,
    /// Column of its left side, in cells.
    pub x: usize,
    /// Row of its top side.
    pub y: usize,
    /// Its width, borders included.
    pub width: usize,
    /// Its height, borders included.
    pub height: usize,
}

/// A link, routed: the corners of its path, from just outside its source to just outside
/// its destination, each segment horizontal or vertical.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Route {
    /// The corners of its path: start, turns, end.
    pub points: Vec<(usize, usize)>,
    /// Where its label starts.
    pub label_at: (usize, usize),
    /// How long its label may be.
    pub label_room: usize,
}

/// The whole picture's geometry.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Layout {
    /// One per box of the model, in its order.
    pub boxes: Vec<Placed>,
    /// One per link of the model, in its order; `None` for a link from a box to itself.
    pub routes: Vec<Option<Route>>,
    /// Width of the whole picture, in cells.
    pub width: usize,
    /// Height of the whole picture.
    pub height: usize,
}

fn chars(text: &str) -> usize {
    text.chars().count()
}

/// The text of a line that fits in `room` cells, cut with `…`.
pub fn fit(text: &str, room: usize) -> String {
    if chars(text) <= room {
        return text.to_string();
    }
    if room == 0 {
        return String::new();
    }
    // A count of joined links (" +2") is kept: the name is cut before it.
    if let Some((name, count)) = text.rsplit_once(" +") {
        if !count.is_empty() && count.chars().all(|c| c.is_ascii_digit()) && chars(count) + 3 < room {
            let mut cut = fit(name, room - chars(count) - 2);
            let _ = write!(cut, " +{count}");
            return cut;
        }
    }
    let mut cut: String = text.chars().take(room - 1).collect();
    cut.push('…');
    cut
}

// Columns: a link goes to the right when it can. The links that close a cycle are the
// fewest the Eades heuristic finds: boxes that only write go first, boxes that only read
// last, and otherwise the box that writes most more than it reads (a driver, a bridge).
// Each box then goes one column after the furthest box that feeds it.
fn columns(n: usize, edges: &[(usize, usize)]) -> Vec<usize> {
    let mut alive = vec![true; n];
    let weight = |v: usize, alive: &[bool], outgoing: bool| {
        edges.iter().filter(|&&(a, b)| a != b && alive[a] && alive[b] && if outgoing { a == v } else { b == v }).count()
            as i64
    };
    let (mut head, mut tail) = (Vec::new(), Vec::new());
    while alive.iter().any(|&a| a) {
        let live = || (0..n).filter(|&v| alive[v]);
        let next = live()
            .find(|&v| weight(v, &alive, true) == 0)
            .map(|v| (v, false))
            .or_else(|| live().find(|&v| weight(v, &alive, false) == 0).map(|v| (v, true)))
            .unwrap_or_else(|| {
                let best =
                    live().max_by_key(|&v| (weight(v, &alive, true) - weight(v, &alive, false), std::cmp::Reverse(v)));
                (best.unwrap_or(0), true)
            });
        match next {
            (v, false) => tail.push(v),
            (v, true) => head.push(v),
        }
        alive[next.0] = false;
    }
    tail.reverse();
    head.extend(tail);
    let mut rank = vec![0usize; n];
    for (i, &v) in head.iter().enumerate() {
        rank[v] = i;
    }
    let forward: Vec<(usize, usize)> = edges.iter().copied().filter(|&(a, b)| rank[a] < rank[b]).collect();
    let mut column = vec![0usize; n];
    // Longest path over the links that go forward: repeat until nothing moves (a DAG).
    for _ in 0..n {
        let mut moved = false;
        for &(a, b) in &forward {
            if column[b] < column[a] + 1 {
                column[b] = column[a] + 1;
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    column
}

/// Places the boxes of `model` and routes its links.
pub fn layout(model: &Model) -> Layout {
    let n = model.boxes.len();
    let index: BTreeMap<&str, usize> = model.boxes.iter().enumerate().map(|(i, b)| (b.id.as_str(), i)).collect();
    let ends: Vec<Option<(usize, usize)>> =
        model.links.iter().map(|l| Some((*index.get(l.from.as_str())?, *index.get(l.to.as_str())?))).collect();
    let edges: Vec<(usize, usize)> = ends.iter().flatten().copied().collect();
    let column = columns(n, &edges);
    // The bus of each link: same source, kind and name.
    let mut buses: BTreeMap<(usize, super::model::LinkKind, &str), usize> = BTreeMap::new();
    let bus: Vec<usize> = ends
        .iter()
        .zip(&model.links)
        .map(|(end, l)| {
            let key = (end.map_or(usize::MAX, |(a, _)| a), l.kind, l.name.as_str());
            let next = buses.len();
            *buses.entry(key).or_insert(next)
        })
        .collect();
    let ncols = column.iter().copied().max().map_or(0, |c| c + 1);

    // Order inside each column: by name first, then near what they connect to.
    let mut order: Vec<Vec<usize>> = vec![Vec::new(); ncols];
    for v in 0..n {
        order[column[v]].push(v);
    }
    let mut position = vec![0f64; n];
    let refresh = |order: &Vec<Vec<usize>>, position: &mut Vec<f64>| {
        for col in order {
            for (i, &v) in col.iter().enumerate() {
                position[v] = i as f64;
            }
        }
    };
    refresh(&order, &mut position);
    for sweep in 0..4 {
        for col in &mut order {
            let mut keyed: Vec<(f64, usize)> = col
                .iter()
                .map(|&v| {
                    let near: Vec<f64> = edges
                        .iter()
                        .filter_map(|&(a, b)| match (a == v, b == v) {
                            (true, false) if sweep % 2 == 1 => Some(position[b]),
                            (false, true) if sweep % 2 == 0 => Some(position[a]),
                            _ => None,
                        })
                        .collect();
                    let key = if near.is_empty() { position[v] } else { near.iter().sum::<f64>() / near.len() as f64 };
                    (key, v)
                })
                .collect();
            keyed.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            *col = keyed.into_iter().map(|(_, v)| v).collect();
        }
        refresh(&order, &mut position);
    }

    // Sizes: wide enough for their text, tall enough for one port per link on each side.
    // Ports that leave are on odd rows and ports that arrive on even ones: the segment that
    // leaves a box and the one that reaches the box beside it never share a row.
    let outs = |v: usize| {
        let leaving = (0..ends.len()).filter(|&k| matches!(ends[k], Some((a, b)) if a == v && a != b));
        leaving.map(|k| bus[k]).collect::<BTreeSet<_>>().len()
    };
    let ins = |v: usize| ends.iter().flatten().filter(|&&(a, b)| b == v && a != b).count();
    let size = |b: &NodeBox, v: usize| {
        let text = b.lines.iter().map(|l| chars(l)).max().unwrap_or(0);
        let width = (text + 4).clamp(MIN_BOX_WIDTH, MAX_BOX_WIDTH);
        let height = 2 + b.lines.len().max(2 * outs(v)).max(2 * ins(v));
        (width, height)
    };
    let sizes: Vec<(usize, usize)> = model.boxes.iter().enumerate().map(|(v, b)| size(b, v)).collect();
    let col_width: Vec<usize> = order.iter().map(|col| col.iter().map(|&v| sizes[v].0).max().unwrap_or(0)).collect();

    // Which links turn in which gap: gap g is right of column g (gap 0 is the left margin
    // for column 0's inputs: columns are shifted by one gap).
    // A link to the next column: one track in the gap between them. Any other: a track in
    // the gap after its source, a lane below everything, a track in the gap before its target.
    // A track is the bus that leaves by it, or the one link that arrives by it.
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum Track {
        Out(usize),
        In(usize),
    }
    let mut tracks: Vec<Vec<Track>> = vec![Vec::new(); ncols + 1];
    let mut lanes: Vec<usize> = Vec::new();
    for (k, end) in ends.iter().enumerate() {
        let Some((a, b)) = *end else { continue };
        if a == b {
            continue;
        }
        let (ca, cb) = (column[a], column[b]);
        if !tracks[ca + 1].contains(&Track::Out(bus[k])) {
            tracks[ca + 1].push(Track::Out(bus[k]));
        }
        if cb != ca + 1 {
            tracks[cb].push(Track::In(k));
            if !lanes.contains(&bus[k]) {
                lanes.push(bus[k]);
            }
        }
    }
    // Labels are written on the segment that leaves the source: room for them in the gap.
    let mut label_room = vec![0usize; ncols + 1];
    for (k, end) in ends.iter().enumerate() {
        let Some((a, b)) = *end else { continue };
        if a != b {
            let room = &mut label_room[column[a] + 1];
            *room = (*room).max(chars(&model.links[k].name).min(MAX_LABEL));
        }
    }
    let gap_width: Vec<usize> = (0..=ncols)
        .map(|g| {
            let tracks = tracks[g].len();
            if g == 0 && tracks == 0 {
                1
            } else {
                // A space, the label, a space, the tracks, and room for the arrow.
                2 + label_room[g] + tracks + 2
            }
        })
        .collect();
    let mut col_x = vec![0usize; ncols];
    let mut x = gap_width[0];
    for c in 0..ncols {
        col_x[c] = x;
        x += col_width[c] + gap_width[c + 1];
    }
    let width = x;
    // Where the tracks of a gap start: after its label room.
    let gap_start = |g: usize| if g == 0 { 0 } else { col_x[g - 1] + col_width[g - 1] };
    let track_x = |g: usize, t: Track| {
        let i = tracks[g].iter().position(|&x| x == t).unwrap_or(0);
        gap_start(g) + 1 + label_room[g] + 1 + i
    };

    let mut placed = vec![Placed { column: 0, x: 0, y: 0, width: 0, height: 0 }; n];
    let mut bottom = 0;
    for (c, col) in order.iter().enumerate() {
        // Boxes start on even rows (see the ports).
        let mut y = 2;
        for &v in col {
            placed[v] = Placed { column: c, x: col_x[c], y, width: sizes[v].0, height: sizes[v].1 };
            y += sizes[v].1 + BOX_GAP;
            y += y % 2;
        }
        bottom = bottom.max(y);
    }

    // Ports: each link leaves its source from the right side and reaches its target from
    // the left side, one row each, in the order of the other end.
    let mut out_row = vec![0usize; ends.len()];
    let mut in_row = vec![0usize; ends.len()];
    for v in 0..n {
        let mut leaving: Vec<usize> =
            (0..ends.len()).filter(|&k| matches!(ends[k], Some((a, b)) if a == v && a != b)).collect();
        leaving.sort_by_key(|&k| ends[k].map_or(0, |(_, b)| placed[b].y));
        // One port for each bus, in the order of its first target.
        let mut ports: Vec<usize> = Vec::new();
        for k in leaving {
            let i = ports.iter().position(|&p| p == bus[k]).unwrap_or_else(|| {
                ports.push(bus[k]);
                ports.len() - 1
            });
            out_row[k] = placed[v].y + 1 + 2 * i;
        }
        let mut arriving: Vec<usize> =
            (0..ends.len()).filter(|&k| matches!(ends[k], Some((a, b)) if b == v && a != b)).collect();
        arriving.sort_by_key(|&k| ends[k].map_or(0, |(a, _)| placed[a].y));
        for (i, k) in arriving.into_iter().enumerate() {
            in_row[k] = placed[v].y + 2 + 2 * i;
        }
    }

    let lane_y = |k: usize| bottom + 1 + lanes.iter().position(|&l| l == bus[k]).unwrap_or(0);
    let routes = ends
        .iter()
        .enumerate()
        .map(|(k, end)| {
            let (a, b) = (*end)?;
            if a == b {
                return None;
            }
            let (pa, pb) = (&placed[a], &placed[b]);
            let start = (pa.x + pa.width, out_row[k]);
            let end_at = (pb.x - 1, in_row[k]);
            let gap_out = pa.column + 1;
            let points = if pb.column == pa.column + 1 {
                let tx = track_x(gap_out, Track::Out(bus[k]));
                vec![start, (tx, start.1), (tx, end_at.1), end_at]
            } else {
                let (to, ti, ly) = (track_x(gap_out, Track::Out(bus[k])), track_x(pb.column, Track::In(k)), lane_y(k));
                vec![start, (to, start.1), (to, ly), (ti, ly), (ti, end_at.1), end_at]
            };
            Some(Route { points, label_at: (start.0 + 1, start.1), label_room: label_room[gap_out] })
        })
        .collect();
    let height = bottom + lanes.len() + 2;
    Layout { boxes: placed, routes, width, height }
}

/// The cells a route goes through, in order, from its source to its destination.
pub fn cells(route: &Route) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    for pair in route.points.windows(2) {
        let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
        let steps = x0.abs_diff(x1).max(y0.abs_diff(y1));
        for i in 0..steps {
            let at = |a: usize, b: usize| if b >= a { a + i } else { a - i };
            let cell = if x0 == x1 { (x0, at(y0, y1)) } else { (at(x0, x1), y0) };
            out.push(cell);
        }
    }
    if let Some(&last) = route.points.last() {
        out.push(last);
    }
    out.dedup();
    out
}

/// The link of `links` a box index is an end of.
pub fn touches(link: &Link, model: &Model, v: usize) -> bool {
    model.boxes.get(v).is_some_and(|b| b.id == link.from || b.id == link.to)
}
