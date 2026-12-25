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

//! A cell of the matrix of D-173 in Rust: `matrix_rust <feature> <model>`.

use crom::{
    ActionServer, Chain, Component, Ctx, Error, In, InputPort, Options, Out, Param, Ports, Schedule, Server, State, Tf,
    Transition, Trigger,
};
use example_interfaces::action::{Fibonacci, Fibonacci_Feedback, Fibonacci_Result};
use example_interfaces::srv::{AddTwoInts, AddTwoInts_Request, AddTwoInts_Response};
use std::time::Duration;
use std_msgs::msg::String as Text;

mod table {
    include!(concat!(env!("MATRIX_GENERATED"), "/matrix_table.rs"));
}

/// How the step of a feature runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Model {
    Run,
    Schedule,
    Activity,
    CallingThread,
    Chain,
    OnData,
    OnDataCalling,
}

type Code = Box<dyn FnMut(Transition) -> Result<(), Error> + Send>;
type Helper = Box<dyn FnMut(&Ctx<'_>) -> Result<(), Error> + Send>;

/// Where a feature makes its ports, and what the model makes for it.
pub struct Making {
    model: Model,
    cell: &'static mut Component,
    head: &'static Component,
    chain: Option<Chain<'static>>,
    out: Option<Out<Text>>,
    tick: Option<In<Text>>,
}

impl Making {
    // A trigger between the steps: of the component, or of the chain.
    fn trigger(&mut self, name: &str) -> Result<Trigger, Error> {
        match &mut self.chain {
            Some(chain) => Ok(chain.trigger(name)),
            None => self.cell.trigger(name),
        }
    }

    // The report output and the input of the ticks, which every step has.
    fn common(&mut self) -> (In<Text>, Out<Text>) {
        (self.tick.take().expect("taken once"), self.out.take().expect("taken once"))
    }
}

/// What a feature puts in the step; the model decides how it runs.
pub struct Cell<P> {
    clock: f64,
    ports: P,
    step: Box<dyn FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + Send>,
    data: bool,
    requests: bool,
    on: Vec<Trigger>,
    data_of: Option<fn(&P) -> Vec<&dyn InputPort>>,
    topics: Vec<&'static str>,
    rate: Option<Box<dyn FnMut() -> f64 + Send>>,
    helper: Option<(Helper, Vec<Trigger>)>,
    start: Option<State>,
    code: Option<Code>,
    before: Option<Box<dyn FnOnce(&Component) -> Result<(), Error>>>,
    ends_by_error: bool,
}

impl<P> Cell<P> {
    fn new(ports: P, step: impl FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + Send + 'static) -> Self {
        Cell {
            clock: 20.0,
            ports,
            step: Box::new(step),
            data: false,
            requests: false,
            on: Vec::new(),
            data_of: None,
            topics: Vec::new(),
            rate: None,
            helper: None,
            start: None,
            code: None,
            before: None,
            ends_by_error: false,
        }
    }
}

fn say(out: &mut Out<Text>, text: String) -> Result<(), Error> {
    out.set(&Text { data: text }).map(|_| ())
}

fn print_transition(t: Transition) {
    println!("T {}", t.name());
}

// The transitions said, accepted.
fn saying() -> Code {
    Box::new(|t| {
        print_transition(t);
        Ok(())
    })
}

fn text_of(value: Option<&Text>) -> String {
    value.map_or_else(|| "None".to_string(), |t| t.data.clone())
}

fn schedule_of<P>(cell: &Cell<P>, base: Schedule) -> Schedule {
    let mut s = base;
    if cell.data {
        s = s.on_new_data();
    }
    if cell.requests {
        s = s.on_request();
    }
    // What wakes it besides a slow clock wakes it at most 20 times a second.
    if cell.clock < 20.0 {
        s = s.at_most(20.0);
    }
    s
}

impl Making {
    fn run<P: Ports + Send + 'static>(self, mut cell: Cell<P>) -> Result<(), Error> {
        let Making { model, cell: component, head, chain, .. } = self;
        component.start_in(cell.start.unwrap_or(State::Active));
        component.on_transition(cell.code.take().unwrap_or_else(saying));
        if let Some(before) = cell.before.take() {
            before(component)?;
        }
        let ends_by_error = cell.ends_by_error;
        let (done, state) = if model == Model::Run {
            let done = Self::run_alone(&mut *component, cell);
            (done, component.state())
        } else {
            let component: &'static Component = component;
            (Self::run_model(model, component, head, chain, cell), component.state())
        };
        match done {
            // A feature that ends the run with an error says how, and in which state.
            Err(e) if ends_by_error => {
                println!("END {e}");
                println!("STATE {}", state.name());
                Ok(())
            }
            done => done,
        }
    }

    // Component::run: the step given to run().
    fn run_alone<P: Ports + Send + 'static>(component: &mut Component, cell: Cell<P>) -> Result<(), Error> {
        let schedule = schedule_of(&cell, crom::hz(cell.clock));
        let mut step = cell.step;
        let report = component.run(schedule, cell.ports, move |ctx, ports| step(ctx, ports))?;
        println!("REPORT {report:?}");
        Ok(())
    }

    fn run_model<P: Ports + Send + 'static>(
        model: Model,
        component: &'static Component,
        head: &'static Component,
        chain: Option<Chain<'static>>,
        mut cell: Cell<P>,
    ) -> Result<(), Error> {
        let clock = crom::hz(cell.clock);
        match model {
            Model::Run => unreachable!("run alone"),
            Model::Schedule | Model::OnDataCalling => {
                let base = if model == Model::OnDataCalling { Schedule::on_data() } else { clock };
                let mut work = component.schedule(schedule_of(&cell, base))?;
                Self::wakes(&mut work, &mut cell)?;
                let mut step = cell.step;
                work.step(cell.ports, move |ctx, ports| step(ctx, ports))?;
                println!("REPORT {:?}", crom::run(&[component], vec![work], vec![])?);
            }
            Model::Activity | Model::CallingThread | Model::OnData => {
                let base = if model == Model::OnData { Schedule::on_data() } else { clock };
                let base = if model == Model::CallingThread { base.in_calling_thread() } else { base };
                let mut work = component.activity("work", schedule_of(&cell, base))?;
                Self::wakes(&mut work, &mut cell)?;
                let mut step = cell.step;
                work.step(cell.ports, move |ctx, ports| step(ctx, ports))?;
                let mut beat = component.activity("beat", crom::hz(10.0))?;
                let (mut helper, raises) = cell.helper.take().unwrap_or((Box::new(|_| Ok(())), Vec::new()));
                for trigger in &raises {
                    beat.raises(trigger)?;
                }
                beat.step((), move |ctx, _| helper(ctx))?;
                println!("REPORT {:?}", crom::run(&[component], vec![work, beat], vec![])?);
            }
            Model::Chain => {
                let mut chain = chain.expect("made for a chain");
                let rate = cell.clock.max(10.0);
                let (mut helper, raises) = cell.helper.take().unwrap_or((Box::new(|_| Ok(())), Vec::new()));
                // A component of the run has its main cycles there: its steps in the chain have a name.
                let first = chain.add(head, (), move |ctx, _| helper(ctx))?;
                first.cycle("line");
                for trigger in &raises {
                    first.raises(trigger);
                }
                let mut data = Vec::new();
                if let Some(of) = cell.data_of {
                    data.push(chain.trigger_on_ports("data", &of(&cell.ports))?);
                }
                if !cell.topics.is_empty() {
                    data.push(chain.trigger_on("data", &cell.topics)?);
                }
                let mut step = cell.step;
                let stage = chain.add(component, cell.ports, move |ctx, ports| step(ctx, ports))?;
                stage.cycle("line");
                if cell.data {
                    stage.on_new_data();
                }
                if cell.requests {
                    stage.on_request();
                }
                for trigger in &cell.on {
                    stage.on(trigger);
                }
                for trigger in &data {
                    stage.on(trigger.trigger());
                }
                match cell.rate.take() {
                    Some(mut rate) => {
                        stage.hz_from(move || rate());
                    }
                    None if cell.clock < rate => {
                        stage.hz(cell.clock);
                    }
                    None => {}
                }
                println!("REPORT {:?}", crom::run(&[component, head], vec![], vec![chain])?);
            }
        }
        Ok(())
    }

    // What else wakes the step of an activity, and the rate it asks.
    fn wakes<P>(work: &mut crom::Activity<'static>, cell: &mut Cell<P>) -> Result<(), Error> {
        for trigger in &cell.on {
            work.on(trigger)?;
        }
        if let Some(of) = cell.data_of {
            work.on_new_data_of(&of(&cell.ports))?;
        }
        if !cell.topics.is_empty() {
            work.on_topics(&cell.topics)?;
        }
        if let Some(mut rate) = cell.rate.take() {
            work.hz_from(move || rate())?;
        }
        Ok(())
    }
}

/// The features, each building its step and handing it to the model.
pub mod features {
    use super::*;

    pub fn topic(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let input = m.cell.connect_in::<Text>("/m/in")?;
        m.run(Cell::new((tick, input, out), |_, (_, input, out)| match input.get()? {
            Some(value) => say(out, format!("echo {}", value.data)),
            None => Ok(()),
        }))
    }

    pub fn drain(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let input = m.cell.connect_in::<Text>("/m/in")?;
        m.run(Cell::new((tick, input, out), |_, (_, input, out)| {
            let mut got = Vec::new();
            input.drain(|value, _| got.push(value.data.clone()))?;
            got.into_iter().try_for_each(|value| say(out, format!("got {value}")))
        }))
    }

    fn adding(server: &mut Server<AddTwoInts>) -> Result<(), Error> {
        server.serve(|r: &AddTwoInts_Request| AddTwoInts_Response { sum: r.a + r.b }).map(|_| ())
    }

    pub fn service(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let server = m.cell.serve::<AddTwoInts>("/m/add")?;
        m.run(Cell::new((tick, server, out), |_, (_, server, _)| adding(server)))
    }

    pub fn trigger_request(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let server = m.cell.serve::<AddTwoInts>("/m/add")?;
        let mut cell = Cell::new((tick, server, out), |_, (_, server, _)| adding(server));
        cell.clock = 1.0;
        cell.requests = true;
        m.run(cell)
    }

    pub fn action(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let server: ActionServer<Fibonacci> = m.cell.serve_action::<Fibonacci>("/m/fib")?;
        let mut sequence: Vec<i32> = Vec::new();
        m.run(Cell::new((tick, server, out), move |_, (_, server, _)| {
            let Some(order) = server.goal()?.map(|g| g.order) else { return Ok(()) };
            if server.started() {
                sequence = vec![0, 1];
            }
            if sequence.len() as i32 > order {
                server.succeed(&Fibonacci_Result { sequence: sequence[..=order as usize].to_vec() })
            } else {
                server.feedback(&Fibonacci_Feedback { sequence: sequence.clone() })?;
                let next = sequence[sequence.len() - 1] + sequence[sequence.len() - 2];
                sequence.push(next);
                Ok(())
            }
        }))
    }

    pub fn parameter(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let mut gain: Param<f64> = m.cell.param("gain", 1.0)?;
        m.run(Cell::new((tick, out), move |_, (_, out)| say(out, format!("gain {:.1}", *gain.get()))))
    }

    pub fn rate_param(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let mut rate: Param<f64> = m.cell.param("rate", 5.0)?;
        let mut cell = Cell::new((tick, out), |ctx, (_, out)| say(out, format!("tick {}", ctx.now().nanoseconds())));
        cell.clock = 50.0;
        cell.rate = Some(Box::new(move || *rate.get()));
        m.run(cell)
    }

    fn x(tf: &Tf) -> Option<String> {
        tf.latest("odom", "base").ok().map(|found| format!("{:.3}", found.transform.translation[0]))
    }

    pub fn tf(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let tf = m.cell.tf()?;
        m.run(Cell::new((tick, tf, out), |_, (_, tf, out)| match x(tf) {
            Some(x) => say(out, format!("tf {x}")),
            None => Ok(()),
        }))
    }

    pub fn tf_view(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let tf = m.cell.tf()?;
        m.run(Cell::new((tick, tf, out), |_, (_, tf, out)| {
            let first = x(tf);
            std::thread::sleep(Duration::from_millis(120));
            match (first, x(tf)) {
                (Some(a), Some(b)) => say(out, format!("view {a} {b}")),
                _ => Ok(()),
            }
        }))
    }

    pub fn lifecycle(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let mut steps = 0;
        let mut cell = Cell::new((tick, out), move |_, (_, out)| {
            steps += 1;
            say(out, format!("active {steps}"))
        });
        cell.start = Some(State::Inactive);
        // By hand, before the run: the component's own code makes it.
        cell.before = Some(Box::new(|c| c.transition(Transition::Configure).map(|_| ())));
        m.run(cell)
    }

    pub fn lifecycle_error(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let mut cell = Cell::new((tick, out), |_, (_, out)| say(out, "stepped".into()));
        cell.code = Some(Box::new(|t| {
            print_transition(t);
            match t {
                Transition::Configure => Err(Error::Argument("no device".into())),
                _ => Ok(()),
            }
        }));
        cell.ends_by_error = true;
        m.run(cell)
    }

    pub fn modes(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let modes = m.cell.modes()?;
        let mut steps = 0;
        let mut asked = Vec::new();
        m.run(Cell::new((tick, out), move |ctx, (_, out)| {
            steps += 1;
            if steps == 5 {
                // Never waits: what it says is looked at by whoever wants (here, nobody).
                asked.push(modes.set("degraded"));
                say(out, "asked degraded".into())?;
            }
            if steps > 5 && ctx.mode_changed() {
                say(out, "mode_changed".into())?;
            }
            Ok(())
        }))
    }

    pub fn shared(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let state = crom::Shared::with_capacity("state", Text::default(), 64)?;
        let notices = crom::Mailbox::with_size("notices", 64, Text::default(), 64)?;
        let (mut writer, reader) = (state.writer()?, state.reader()?);
        let (mut sender, receiver) = (notices.sender(), notices.receiver()?);
        let mut count = 0;
        let mut cell = Cell::new((tick, reader, receiver, out), |_, (_, reader, receiver, out)| {
            if let Some(value) = reader.get()?.map(|v| v.data.clone()) {
                say(out, format!("shared {value}"))?;
            }
            let mut got = Vec::new();
            receiver.drain(|n| got.push(n.data.clone()))?;
            got.into_iter().try_for_each(|n| say(out, format!("notice {n}")))
        });
        cell.helper = Some((
            Box::new(move |_| {
                count += 1;
                writer.write().data = format!("s{count}");
                writer.publish()?;
                sender.send(&Text { data: format!("n{count}") }).map(|_| ())
            }),
            Vec::new(),
        ));
        m.run(cell)
    }

    pub fn trigger_data(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let input = m.cell.connect_in::<Text>("/m/in")?;
        let mut cell = Cell::new((tick, input, out), |_, (_, input, out)| match input.get()? {
            Some(value) => say(out, format!("seen {}", value.data)),
            None => Ok(()),
        });
        cell.clock = 1.0;
        cell.data = true;
        m.run(cell)
    }

    // The input is not the step's: it drains it where the program keeps it.
    fn draining(mut m: Making, by_name: bool) -> Result<(), Error> {
        let (tick, out) = m.common();
        let mut input = m.cell.connect_in::<Text>("/m/in")?;
        let mut cell = Cell::new((tick, out), move |_, (_, out)| {
            let mut got = Vec::new();
            input.drain(|value, _| got.push(value.data.clone()))?;
            got.into_iter().try_for_each(|value| say(out, format!("seen {value}")))
        });
        cell.clock = 1.0;
        if by_name {
            cell.topics = vec!["/m/in"];
        } else {
            // The trigger takes the topic of an input it does not own: the one the step drains
            // reads "/m/in", as this one does.
            let watched: &'static In<Text> = Box::leak(Box::new(m.cell.connect_in::<Text>("/m/in")?));
            WATCHED.with(|w| w.set(Some(watched)));
            cell.data_of = Some(|_| WATCHED.with(|w| vec![w.get().expect("set") as &dyn InputPort]));
        }
        m.run(cell)
    }

    thread_local! {
        static WATCHED: std::cell::Cell<Option<&'static In<Text>>> = const { std::cell::Cell::new(None) };
    }

    pub fn trigger_port(m: Making) -> Result<(), Error> {
        draining(m, false)
    }

    pub fn trigger_topic(m: Making) -> Result<(), Error> {
        draining(m, true)
    }

    pub fn trigger_named(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let news = m.trigger("news")?;
        let mut count = 0;
        let mut cell = Cell::new((tick, out), move |_, (_, out)| {
            count += 1;
            say(out, format!("woken {count}"))
        });
        cell.clock = 1.0;
        cell.on = vec![news.clone()];
        let raised = news.clone();
        cell.helper = Some((Box::new(move |_| raised.raise()), vec![news]));
        m.run(cell)
    }

    pub fn max_age(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let mut input = m.cell.connect_in::<Text>("/m/in")?;
        input.set_max_age(Some(Duration::from_millis(200)));
        m.run(Cell::new((tick, input, out), |ctx, (_, input, out)| {
            let value = text_of(input.get()?);
            let age = input.info().map_or(-1, |i| (ctx.now() - i.stamp).nanoseconds() / 1_000_000);
            say(out, format!("fresh {value} {age}"))
        }))
    }

    pub fn valid_for(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let input = m.cell.connect_in::<Text>("/m/in")?;
        // Held once the message expired: a step never sees it after that.
        m.run(Cell::new((tick, input, out), |ctx, (_, input, out)| {
            let value = text_of(input.get()?);
            say(out, format!("valid {value} {}", ctx.now().nanoseconds()))
        }))
    }

    pub fn integrity(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let input = m.cell.connect_in_with::<Text>("/m/in", Options::default().integrity())?;
        m.run(Cell::new((tick, input, out), |_, (_, input, out)| {
            let value = text_of(input.get()?);
            let refused = input.refused();
            say(out, format!("integrity {value} {refused}"))
        }))
    }

    pub fn acceptance(mut m: Making) -> Result<(), Error> {
        let (tick, out) = m.common();
        let input = m.cell.connect_in::<Text>("/m/in")?;
        m.run(Cell::new((tick, input, out), |_, (_, input, out)| {
            let Some(value) = input.get()?.map(|v| v.data.clone()) else { return Ok(()) };
            let (refused, seq) = (input.refused(), input.info().map_or(0, |i| i.seq));
            say(out, format!("accept {value} {refused} {seq}"))
        }))
    }
}

pub mod models {
    pub use super::Model;
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() != 3 {
        eprintln!("usage: matrix_rust <feature> <model>");
        std::process::exit(2);
    }
    let (Some(run), Some(model)) = (table::feature(&args[1]), table::model(&args[2])) else {
        eprintln!("matrix_rust: no cell {} {}", args[1], args[2]);
        std::process::exit(2);
    };
    crom::init();
    let made = (|| -> Result<Making, Error> {
        let cell: &'static mut Component = Box::leak(Box::new(Component::new("cell")?));
        let head: &'static Component = Box::leak(Box::new(Component::new("head")?));
        let out = cell.connect_out_with::<Text>("/m/out", Options { history: 64, ..Options::default() })?;
        let tick = cell.connect_in::<Text>("/m/tick")?;
        let chain = (model == Model::Chain).then(|| Chain::new("line", crom::hz(10.0)));
        Ok(Making { model, cell, head, chain, out: Some(out), tick: Some(tick) })
    })();
    let ending = made.and_then(run);
    if let Err(e) = ending {
        eprintln!("matrix_rust: {e}");
        std::process::exit(1);
    }
}
