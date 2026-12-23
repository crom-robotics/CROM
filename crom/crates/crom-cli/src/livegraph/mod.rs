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

//! `crom graph`: the map of a system, alive in the terminal.
//!
//! A box per component (green: fine; yellow: held, late or not active; red: dead, stalled,
//! or reading what nobody writes), a line per connection (`─` topics, `═` services, `≡`
//! actions) coloured the same way, and marks running along them while data flows, in the
//! direction it flows. Nothing is subscribed to: it reads what `crom ps`, `top` and `why`
//! read.

pub mod layout;
pub mod model;
pub mod render;

use crate::monitor::View;
use crom::Domain;
use layout::Layout;
use model::{Health, LinkKind, Model};
use render::{Motion, Selected};
use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How often the system is looked at, and how far back the rates are measured.
const LOOK_EVERY: Duration = Duration::from_millis(500);
const RATE_OVER: Duration = Duration::from_millis(1000);
/// How often the picture is drawn: what moves needs it.
const FRAME: Duration = Duration::from_millis(80);
/// Lines below the picture: the detail of what is selected.
const DETAIL_LINES: usize = 6;

/// The map of `now`, laid out.
pub fn map(before: Option<&View>, now: &View, all: bool, filter: &str) -> (Model, Layout) {
    let mut model = model::model(before, now, all);
    if !filter.is_empty() {
        let keep: std::collections::BTreeSet<String> = model
            .links
            .iter()
            .filter(|l| {
                l.name.contains(filter)
                    || l.from.contains(filter)
                    || l.to.contains(filter)
                    || l.detail.iter().any(|d| d.contains(filter))
            })
            .flat_map(|l| [l.from.clone(), l.to.clone()])
            .chain(model.boxes.iter().filter(|b| b.id.contains(filter)).map(|b| b.id.clone()))
            .collect();
        model.boxes.retain(|b| keep.contains(&b.id));
        model.links.retain(|l| keep.contains(&l.from) && keep.contains(&l.to));
    }
    let layout = layout::layout(&model);
    (model, layout)
}

/// `crom graph --once`: one picture, with colours if asked for.
pub fn picture(before: Option<&View>, now: &View, all: bool, colors: bool) -> String {
    let (model, layout) = map(before, now, all, "");
    let canvas = render::draw(&model, &layout, None, Motion { t: 0.0, on: false });
    let mut out = canvas.lines(0, canvas.width, colors).join("\n");
    out.push('\n');
    out.push_str(&legend(&model, colors));
    out.push('\n');
    out
}

fn legend(model: &Model, colors: bool) -> String {
    let paint = |health: Health, text: &str| {
        if colors {
            format!(
                "\x1b[{}m{text}\x1b[0m",
                match render::color_of(health) {
                    render::Color::Green => "32",
                    render::Color::Yellow => "33",
                    render::Color::Red => "31",
                    render::Color::Grey => "90",
                    render::Color::Cyan => "36",
                    render::Color::Plain => "39",
                }
            )
        } else {
            text.to_string()
        }
    };
    let count = |h: Health| {
        model.boxes.iter().filter(|b| b.health == h).count() + model.links.iter().filter(|l| l.health == h).count()
    };
    let mut out = format!(
        "{} components and nodes, {} links: {} {} {} {}",
        model.boxes.len(),
        model.links.len(),
        paint(Health::Ok, &format!("{} fine", count(Health::Ok))),
        paint(Health::Warn, &format!("{} to look at", count(Health::Warn))),
        paint(Health::Bad, &format!("{} wrong", count(Health::Bad))),
        paint(Health::Idle, &format!("{} quiet", count(Health::Idle))),
    );
    out.push_str("   ─ topic  ═ service  ≡ action");
    if !model.daemon {
        out.push_str(&paint(Health::Warn, "   (cromd is not running: nothing outside this machine is seen)"));
    } else if let Some(why) = &model.unreached {
        out.push_str(&paint(Health::Warn, &format!("   ({why})")));
    }
    for s in &model.silent {
        out.push_str(&paint(Health::Warn, &format!("   (crom@{}: no answer, {})", s.host, s.why())));
    }
    out
}

// The terminal while the map is shown: raw, on the other screen, without a cursor; given
// back as it was, whatever happens.
struct Terminal {
    _raw: crom_shm::terminal::RawMode,
}

impl Terminal {
    fn enter() -> Result<Self, String> {
        let raw = crom_shm::terminal::RawMode::enter()
            .map_err(|_| "crom graph needs a terminal (try crom graph --once)".to_string())?;
        print!("\x1b[?1049h\x1b[?25l");
        let _ = std::io::stdout().flush();
        Ok(Terminal { _raw: raw })
    }

    fn size() -> (usize, usize) {
        crom_shm::terminal::size().unwrap_or((120, 40))
    }

    fn keys(wait: Duration) -> Vec<u8> {
        crom_shm::terminal::read_keys(wait)
    }
}

impl Drop for Terminal {
    fn drop(&mut self) {
        print!("\x1b[0m\x1b[?25h\x1b[?1049l");
        let _ = std::io::stdout().flush();
    }
}

/// What a key does.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Key {
    /// Tab: the next box or link.
    Next,
    /// Shift-Tab: the previous one.
    Previous,
    /// The arrows: move the picture.
    Left,
    /// See [`Key::Left`].
    Right,
    /// See [`Key::Left`].
    Up,
    /// See [`Key::Left`].
    Down,
    /// Any other key.
    Char(char),
    /// Enter.
    Enter,
    /// Backspace.
    Erase,
    /// Escape.
    Escape,
}

/// The keys in some bytes read from the terminal.
pub fn keys(bytes: &[u8]) -> Vec<Key> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        let rest = &bytes[i..];
        let (key, used) = match rest {
            [0x1b, b'[', b'A', ..] => (Key::Up, 3),
            [0x1b, b'[', b'B', ..] => (Key::Down, 3),
            [0x1b, b'[', b'C', ..] => (Key::Right, 3),
            [0x1b, b'[', b'D', ..] => (Key::Left, 3),
            [0x1b, b'[', b'Z', ..] => (Key::Previous, 3),
            [0x1b, ..] => (Key::Escape, 1),
            [b'\t', ..] => (Key::Next, 1),
            [b'\r' | b'\n', ..] => (Key::Enter, 1),
            [0x7f | 0x08, ..] => (Key::Erase, 1),
            [b, ..] => (Key::Char(char::from(*b)), 1),
            [] => break,
        };
        out.push(key);
        i += used;
    }
    out
}

/// What the person looking at the live map chose: what is selected, where the picture is
/// moved to, whether it is paused, which topics it shows, and what is typed after `/`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct State {
    /// The box or link chosen.
    pub selected: Option<Selected>,
    /// How far the picture is moved: columns, rows.
    pub scroll: (usize, usize),
    /// The picture holds still.
    pub paused: bool,
    /// Every topic, those of every component too.
    pub all: bool,
    /// Only what has this in its name.
    pub filter: String,
    /// What is being typed after `/`, if anything.
    pub typing: Option<String>,
}

impl State {
    // The things that can be chosen, in order: boxes, then links.
    fn choices(model: &Model) -> Vec<Selected> {
        (0..model.boxes.len()).map(Selected::Box).chain((0..model.links.len()).map(Selected::Link)).collect()
    }

    fn step(&mut self, model: &Model, forward: bool) {
        let choices = Self::choices(model);
        if choices.is_empty() {
            self.selected = None;
            return;
        }
        let now = self.selected.and_then(|s| choices.iter().position(|c| *c == s));
        let next = match (now, forward) {
            (None, true) => 0,
            (None, false) => choices.len() - 1,
            (Some(i), true) => (i + 1) % choices.len(),
            (Some(i), false) => (i + choices.len() - 1) % choices.len(),
        };
        self.selected = Some(choices[next]);
    }

    /// What `key` does, on the picture of `model`; `true` when it is to end.
    pub fn key(&mut self, key: Key, model: &Model) -> bool {
        if let Some(typing) = self.typing.as_mut() {
            match key {
                Key::Enter => {
                    self.filter = self.typing.take().unwrap_or_default();
                    self.selected = None;
                }
                Key::Escape => self.typing = None,
                Key::Erase => {
                    typing.pop();
                }
                Key::Char(c) if !c.is_control() => typing.push(c),
                _ => {}
            }
            return false;
        }
        match key {
            Key::Char('q') => return true,
            Key::Next => self.step(model, true),
            Key::Previous => self.step(model, false),
            Key::Char('p') => self.paused = !self.paused,
            Key::Char('a') => self.all = !self.all,
            Key::Char('/') => self.typing = Some(self.filter.clone()),
            Key::Escape => {
                self.selected = None;
                self.filter.clear();
            }
            Key::Left | Key::Char('h') => self.scroll.0 = self.scroll.0.saturating_sub(8),
            Key::Right | Key::Char('l') => self.scroll.0 += 8,
            Key::Up | Key::Char('k') => self.scroll.1 = self.scroll.1.saturating_sub(4),
            Key::Down | Key::Char('j') => self.scroll.1 += 4,
            _ => {}
        }
        false
    }

    /// Kept to the picture of `model` drawn as `layout` in `cols` by `rows` of picture: what
    /// is selected still there and in sight, and the picture never moved past its edges.
    pub fn fit(&mut self, model: &Model, layout: &Layout, cols: usize, rows: usize) {
        self.selected = self.selected.filter(|s| match *s {
            Selected::Box(v) => v < model.boxes.len(),
            Selected::Link(k) => k < model.links.len(),
        });
        if let Some(p) = self.selected.and_then(|s| match s {
            Selected::Box(v) => layout.boxes.get(v),
            Selected::Link(_) => None,
        }) {
            if p.x < self.scroll.0 || p.x + p.width > self.scroll.0 + cols {
                self.scroll.0 = p.x.saturating_sub(2);
            }
            if p.y < self.scroll.1 || p.y + p.height > self.scroll.1 + rows {
                self.scroll.1 = p.y.saturating_sub(1);
            }
        }
        self.scroll.0 = self.scroll.0.min(layout.width.saturating_sub(cols));
        self.scroll.1 = self.scroll.1.min(layout.height.saturating_sub(rows));
    }
}

/// What the pane under the picture says: of what is selected, or the keys.
pub fn detail(model: &Model, selected: Option<Selected>) -> Vec<String> {
    match selected {
        Some(Selected::Box(v)) => model.boxes.get(v).map(|b| b.detail.clone()).unwrap_or_default(),
        Some(Selected::Link(k)) => model
            .links
            .get(k)
            .map(|l| {
                let kind = match l.kind {
                    LinkKind::Topic => "topic",
                    LinkKind::Service => "service",
                    LinkKind::Action => "action",
                };
                let mut lines = vec![format!("{kind} {}: {} → {}", l.name, l.from, l.to)];
                lines.extend(l.detail.iter().skip(1).cloned());
                lines
            })
            .unwrap_or_default(),
        None => vec!["Tab/Shift-Tab: choose a box or a link   arrows: move the picture   /: filter   a: all topics   p: pause   q: quit".to_string()],
    }
}

/// What the live map knows of the other machines: the last view of each, the ones that
/// stopped answering marked, and those that told nothing.
#[derive(Default)]
pub struct Machines {
    /// One view per machine, by name.
    pub views: Vec<View>,
    /// The machines that told nothing this time.
    pub silent: Vec<crom::remote::Silent>,
}

impl Machines {
    /// Takes what the machines told now: a silent one keeps its last view, marked with why;
    /// one whose daemon left long ago, or that answers again, loses the mark.
    pub fn update(&mut self, told: crom::remote::Machines) {
        let mut views: Vec<View> = told.pictures.into_iter().map(View::of_picture).collect();
        for s in &told.silent {
            let last = self.views.iter().find(|v| v.host.as_deref() == Some(s.host.as_str()));
            if let Some(last) = last {
                views.push(View { no_answer: Some(s.why()), ..last.clone() });
            }
        }
        views.sort_by(|a, b| a.host.cmp(&b.host));
        self.views = views;
        self.silent = told.silent;
    }
}

/// The rows of the picture on a terminal of `rows` rows: the title, the legend and the
/// pane under it take the rest.
pub fn picture_rows(rows: usize) -> usize {
    rows.saturating_sub(DETAIL_LINES + 2).max(3)
}

/// One frame of the live map of domain `id` on a terminal of `size` (columns, rows), drawn
/// from its top left corner: the title, the picture as `state` has it, the legend, and the pane.
pub fn frame(id: u32, model: &Model, layout: &Layout, state: &State, motion: Motion, size: (usize, usize)) -> String {
    let (cols, picture_rows) = (size.0, picture_rows(size.1));
    let canvas = render::draw(model, layout, state.selected, motion);
    let mut frame = String::from("\x1b[H");
    let title = format!(
        " crom graph — domain {}{}{}",
        id,
        if state.paused { "  [paused]" } else { "" },
        if state.filter.is_empty() { String::new() } else { format!("  [filter: {}]", state.filter) }
    );
    frame.push_str(&format!("\x1b[1m{}\x1b[0m\x1b[K\r\n", layout::fit(&title, cols)));
    let lines = canvas.lines(state.scroll.0, cols, true);
    for row in 0..picture_rows {
        let line = lines.get(state.scroll.1 + row).map_or("", String::as_str);
        frame.push_str(line);
        frame.push_str("\x1b[K\r\n");
    }
    frame.push_str(&legend(model, true));
    frame.push_str("\x1b[K\r\n");
    let mut below = detail(model, state.selected);
    if let Some(typing) = &state.typing {
        below = vec![format!("filter: {typing}_   (Enter: apply, Esc: cancel)")];
    }
    for i in 0..DETAIL_LINES {
        let line = below.get(i).map_or("", String::as_str);
        frame.push_str(&layout::fit(line, cols));
        frame.push_str("\x1b[K");
        if i + 1 < DETAIL_LINES {
            frame.push_str("\r\n");
        }
    }
    frame
}

/// `crom graph`: the live map, until `q` or Ctrl-C.
pub fn run(domain: &Domain, all: bool) -> Result<(), String> {
    crom::init();
    let terminal = Terminal::enter()?;
    let start = Instant::now();
    // The other machines are asked by a thread of their own: one that does not answer
    // makes the map wait for nothing. What a silent machine said last stays, marked.
    let machines = Arc::new(Mutex::new(Machines::default()));
    // Stopped and joined when the map is closed.
    let _asking = {
        let (machines, domain) = (machines.clone(), domain.clone());
        crom_shm::Worker::spawn("crom-graph-machines", move |stop| loop {
            let told = crom::remote::pictures(&domain);
            machines.lock().unwrap_or_else(|e| e.into_inner()).update(told);
            // Until the next look, or until the map is closed.
            if stop.sleep(LOOK_EVERY) {
                break;
            }
        })
        .map_err(|e| format!("cannot ask the other machines: {e}"))?
    };
    let mut pictures = crom::picture::Reader::new(domain);
    let mut take = || -> Result<View, String> {
        let mut view = View::read(domain, &mut pictures)?;
        if view.outside.is_some() {
            let known = machines.lock().unwrap_or_else(|e| e.into_inner());
            view.machines = known.views.clone();
            view.silent = known.silent.clone();
        }
        Ok(view)
    };
    let mut views: Vec<View> = vec![take()?];
    let mut looked = Instant::now();
    let mut state = State { all, ..State::default() };
    loop {
        if !crom::ok() {
            break;
        }
        if looked.elapsed() >= LOOK_EVERY {
            views.push(take()?);
            looked = Instant::now();
            // Keep what the rates are measured against, and no more.
            let newest = views.last().map_or(0, |v| v.mono_ns);
            let over = crom_shm::ns_of(RATE_OVER);
            while views.len() > 2 && newest.saturating_sub(views[1].mono_ns) >= over {
                views.remove(0);
            }
        }
        // One was taken before the loop and they are only ever trimmed to two.
        let Some(now) = views.last() else { break };
        let before = if views.len() > 1 { views.first() } else { None };
        let (model, layout) = map(before, now, state.all, &state.filter);
        let (cols, rows) = Terminal::size();
        state.fit(&model, &layout, cols, picture_rows(rows));
        let motion = Motion { t: start.elapsed().as_secs_f64(), on: !state.paused };
        print!("{}", frame(domain.id(), &model, &layout, &state, motion, (cols, rows)));
        let _ = std::io::stdout().flush();
        for key in keys(&Terminal::keys(FRAME)) {
            if state.key(key, &model) {
                drop(terminal);
                return Ok(());
            }
        }
    }
    drop(terminal);
    Ok(())
}
