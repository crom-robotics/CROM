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

//! The picture: cells with a character and a colour, boxes over links, and what moves
//! along the links while data flows.

use super::layout::{cells, fit, Layout};
use super::model::{BoxKind, Health, LinkKind, Model};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

/// A colour of the picture.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Color {
    /// The colour of the terminal.
    Plain,
    /// Fine.
    Green,
    /// To look at.
    Yellow,
    /// Wrong.
    Red,
    /// Quiet.
    Grey,
    /// Outside: seen, not measured.
    Cyan,
}

impl Color {
    fn ansi(self) -> &'static str {
        match self {
            Color::Plain => "39",
            Color::Green => "32",
            Color::Yellow => "33",
            Color::Red => "31",
            Color::Grey => "90",
            Color::Cyan => "36",
        }
    }
}

/// The colour of a health.
pub fn color_of(health: Health) -> Color {
    match health {
        Health::Ok => Color::Green,
        Health::Idle => Color::Grey,
        Health::Outside => Color::Cyan,
        Health::Warn => Color::Yellow,
        Health::Bad => Color::Red,
    }
}

/// One cell of the picture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cell {
    /// What is written.
    pub ch: char,
    /// In which colour.
    pub color: Color,
    /// Bold.
    pub bold: bool,
    /// Background and foreground swapped.
    pub reverse: bool,
}

const EMPTY: Cell = Cell { ch: ' ', color: Color::Plain, bold: false, reverse: false };

/// What is chosen in the picture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Selected {
    /// The box with this index in the model.
    Box(usize),
    /// The link with this index in the model.
    Link(usize),
}

/// The picture, as cells.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Canvas {
    /// Columns.
    pub width: usize,
    /// Rows.
    pub height: usize,
    /// The cells, row by row.
    pub cells: Vec<Vec<Cell>>,
}

// The sides of a cell a line touches, as bits.
const LEFT: u8 = 1;
const RIGHT: u8 = 2;
const UP: u8 = 4;
const DOWN: u8 = 8;

// The character for the sides a line touches, drawn with the pen of a kind of link.
fn glyph(kind: LinkKind, sides: u8) -> char {
    // Indexed by the sides: none, L, R, LR, U, LU, RU, LRU, D, LD, RD, LRD, UD, LUD, RUD, all.
    let table: [char; 16] = match kind {
        LinkKind::Topic => ['─', '─', '─', '─', '│', '┘', '└', '┴', '│', '┐', '┌', '┬', '│', '┤', '├', '┼'],
        LinkKind::Service => ['═', '═', '═', '═', '║', '╝', '╚', '╩', '║', '╗', '╔', '╦', '║', '╣', '╠', '╬'],
        LinkKind::Action => ['≡', '≡', '≡', '≡', '┃', '┛', '┗', '┻', '┃', '┓', '┏', '┳', '┃', '┫', '┣', '╋'],
    };
    table[usize::from(sides & 15)]
}

impl Canvas {
    fn new(width: usize, height: usize) -> Self {
        Canvas { width, height, cells: vec![vec![EMPTY; width]; height] }
    }

    fn put(&mut self, x: usize, y: usize, cell: Cell) {
        if let Some(c) = self.cells.get_mut(y).and_then(|row| row.get_mut(x)) {
            *c = cell;
        }
    }

    fn text(&mut self, x: usize, y: usize, text: &str, color: Color, bold: bool, reverse: bool) {
        for (i, ch) in text.chars().enumerate() {
            self.put(x + i, y, Cell { ch, color, bold, reverse });
        }
    }

    /// The picture as lines of text, with colours if asked for, from column `x0` on and
    /// `width` cells wide.
    pub fn lines(&self, x0: usize, width: usize, colors: bool) -> Vec<String> {
        self.cells
            .iter()
            .map(|row| {
                let mut out = String::new();
                let mut current: Option<Cell> = None;
                for cell in row.iter().skip(x0).take(width) {
                    let same = current
                        .is_some_and(|c| c.color == cell.color && c.bold == cell.bold && c.reverse == cell.reverse);
                    if colors && !same {
                        let _ = write!(
                            out,
                            "\x1b[0;{}{}{}m",
                            cell.color.ansi(),
                            if cell.bold { ";1" } else { "" },
                            if cell.reverse { ";7" } else { "" }
                        );
                        current = Some(*cell);
                    }
                    out.push(cell.ch);
                }
                if colors {
                    out.push_str("\x1b[0m");
                }
                out.trim_end().to_string()
            })
            .collect()
    }
}

/// What moves: for each link, whether it had traffic a moment ago, and the instant.
#[derive(Debug, Clone, Copy)]
pub struct Motion {
    /// Seconds since the picture started: where the moving marks are.
    pub t: f64,
    /// Whether marks are drawn at all.
    pub on: bool,
}

// Cells per second a mark moves at, from the messages per second: faster for more, never
// too slow to be seen nor too fast to be followed.
fn speed(rate: f64) -> f64 {
    (6.0 + 6.0 * (1.0 + rate).log10()).clamp(6.0, 30.0)
}

/// Draws the model.
pub fn draw(model: &Model, layout: &Layout, selected: Option<Selected>, motion: Motion) -> Canvas {
    let mut canvas = Canvas::new(layout.width.max(1), layout.height.max(1));
    // Links first, the selected one last so that it is on top.
    let mut order: Vec<usize> = (0..model.links.len()).collect();
    if let Some(Selected::Link(k)) = selected {
        order.retain(|&i| i != k);
        order.push(k);
    }
    // Lines first: each cell keeps the sides every line through it touches, so that a bus
    // that branches shows a T and two lines that cross show a crossing.
    let mut sides: BTreeMap<(usize, usize), (u8, LinkKind, Color, bool)> = BTreeMap::new();
    for &k in &order {
        let (link, Some(route)) = (&model.links[k], &layout.routes[k]) else { continue };
        let chosen = selected == Some(Selected::Link(k));
        let path = cells(route);
        for (i, &(x, y)) in path.iter().enumerate() {
            let side = |o: (usize, usize)| match () {
                _ if o.0 < x => LEFT,
                _ if o.0 > x => RIGHT,
                _ if o.1 < y => UP,
                _ => DOWN,
            };
            // The first cell leaves the box on its left.
            let mut touched = if i == 0 { LEFT } else { side(path[i - 1]) };
            touched |= path.get(i + 1).map_or(RIGHT, |&n| side(n));
            let cell = sides.entry((x, y)).or_insert((0, link.kind, color_of(link.health), chosen));
            *cell = (cell.0 | touched, link.kind, color_of(link.health), chosen || cell.3);
        }
    }
    for (&(x, y), &(touched, kind, color, bold)) in &sides {
        canvas.put(x, y, Cell { ch: glyph(kind, touched), color, bold, reverse: false });
    }
    // Arrows, names and what moves along each link.
    let mut label_cells: BTreeSet<(usize, usize)> = BTreeSet::new();
    for &k in &order {
        let (link, Some(route)) = (&model.links[k], &layout.routes[k]) else { continue };
        let chosen = selected == Some(Selected::Link(k));
        if let Some(&(x, y)) = route.points.last() {
            canvas.put(x, y, Cell { ch: '▶', color: color_of(link.health), bold: chosen, reverse: false });
        }
        // The name, on the segment that leaves the source.
        let (lx, ly) = route.label_at;
        let label = fit(&link.name, route.label_room);
        let label_color = if chosen { color_of(link.health) } else { Color::Plain };
        canvas.text(lx, ly, &label, label_color, chosen, false);
        label_cells.extend((0..label.chars().count()).map(|i| (lx + i, ly)));
    }
    if motion.on {
        for &k in &order {
            let (link, Some(route)) = (&model.links[k], &layout.routes[k]) else { continue };
            let free: Vec<(usize, usize)> = cells(route).into_iter().filter(|c| !label_cells.contains(c)).collect();
            let len = free.len().max(1) as f64;
            let mark = |canvas: &mut Canvas, rate: f64, ch: char, backwards: bool| {
                if rate <= 0.0 || free.is_empty() {
                    return;
                }
                let at = (motion.t * speed(rate)) % len;
                let i = if backwards { free.len() - 1 - (at as usize).min(free.len() - 1) } else { at as usize };
                if let Some(&(x, y)) = free.get(i) {
                    canvas.put(x, y, Cell { ch, color: color_of(link.health), bold: true, reverse: false });
                }
            };
            match link.kind {
                LinkKind::Topic => mark(&mut canvas, link.rate, '*', false),
                LinkKind::Service => {
                    mark(&mut canvas, link.rate, '?', false);
                    mark(&mut canvas, link.back_rate, '!', true);
                }
                LinkKind::Action => {
                    mark(&mut canvas, link.rate, '>', false);
                    mark(&mut canvas, link.back_rate, '<', true);
                }
            }
        }
    }

    // Boxes over everything.
    for (v, b) in model.boxes.iter().enumerate() {
        let p = &layout.boxes[v];
        let chosen = selected == Some(Selected::Box(v));
        let color = color_of(b.health);
        let border = Cell { ch: ' ', color, bold: chosen, reverse: false };
        let (tl, tr, bl, br, h, vv) = match b.kind {
            BoxKind::Component => ('╭', '╮', '╰', '╯', '─', '│'),
            BoxKind::Ros2 | BoxKind::OtherCrom => ('╔', '╗', '╚', '╝', '═', '║'),
            BoxKind::Nobody => ('┌', '┐', '└', '┘', '╌', '╎'),
        };
        let (x0, y0, x1, y1) = (p.x, p.y, p.x + p.width - 1, p.y + p.height - 1);
        for x in x0..=x1 {
            for y in y0..=y1 {
                canvas.put(x, y, EMPTY);
            }
        }
        for x in x0 + 1..x1 {
            canvas.put(x, y0, Cell { ch: h, ..border });
            canvas.put(x, y1, Cell { ch: h, ..border });
        }
        for y in y0 + 1..y1 {
            canvas.put(x0, y, Cell { ch: vv, ..border });
            canvas.put(x1, y, Cell { ch: vv, ..border });
        }
        canvas.put(x0, y0, Cell { ch: tl, ..border });
        canvas.put(x1, y0, Cell { ch: tr, ..border });
        canvas.put(x0, y1, Cell { ch: bl, ..border });
        canvas.put(x1, y1, Cell { ch: br, ..border });
        for (i, line) in b.lines.iter().enumerate() {
            let y = y0 + 1 + i;
            if y >= y1 {
                break;
            }
            let text = fit(line, p.width - 4);
            let (c, bold) = if i == 0 { (Color::Plain, true) } else { (color, false) };
            canvas.text(x0 + 2, y, &text, c, bold, chosen && i == 0);
        }
    }
    canvas
}
