#!/usr/bin/env node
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

// A cell of the matrix of D-173 in TypeScript: `matrix_ts <feature> <model>`.

import {
  ActionServer, Component, Cycle, In, init, ModeRequest, Modes, Out, Param, run, Server, Tf, Trigger,
} from '@crom/node';

type Step = (cycle: Cycle) => void | Promise<void>;
type Wakes = { onNewData?: In[]; onRequest?: (Server | ActionServer)[]; onNewDataOf?: In[]; onTopics?: string[]; on?: Trigger[] };

// What a feature puts in the step; the model decides how the step runs.
class Feature {
  clock = 20;
  start: 'inactive' | 'unconfigured' | undefined = undefined;
  endsByError = false;
  inputs: In[] = [];
  outputs: Out[] = [];
  wakes: Wakes = {};
  helperRaises: Trigger[] = [];
  out!: Out<{ data: string }>;

  ports(_cell: Component): void {}
  step(_cycle: Cycle): void | Promise<void> {}
  helper(_cycle: Cycle): void {}
  beforeRun(_cell: Component): void {}
  onTransition(name: string): boolean {
    console.log(`T ${name}`);
    return true;
  }
  say(text: string): void {
    this.out.set({ data: text });
  }
}

const textOf = (m: { data: string } | undefined): string => (m === undefined ? 'None' : m.data);

class Topic extends Feature {
  input!: In<{ data: string }>;
  override ports(c: Component): void {
    this.input = c.connectIn('/m/in', 'std_msgs/msg/String');
    this.inputs = [this.input];
  }
  override step(_cycle?: Cycle): void {
    const v = this.input.get();
    if (v !== undefined) this.say(`echo ${v.data}`);
  }
}

class Drain extends Topic {
  override step(): void {
    for (const [m] of this.input.drain()) this.say(`got ${m.data}`);
  }
}

class ServiceFeature extends Feature {
  server!: Server<{ a: bigint; b: bigint }, { sum: bigint }>;
  override ports(c: Component): void {
    this.server = c.serve('/m/add', 'example_interfaces/srv/AddTwoInts') as never;
    this.wakes = {};
  }
  override step(): void {
    this.server.serve((r) => ({ sum: r.a + r.b }));
  }
}

class TriggerRequest extends ServiceFeature {
  override clock = 1;
  override ports(c: Component): void {
    super.ports(c);
    this.wakes = { onRequest: [this.server as never] };
  }
}

class ActionFeature extends Feature {
  server!: ActionServer<{ order: number }, { sequence: number[] }, { sequence: number[] }>;
  sequence: number[] = [];
  override ports(c: Component): void {
    this.server = c.serveAction('/m/fib', 'example_interfaces/action/Fibonacci') as never;
  }
  override step(): void {
    const goal = this.server.goal();
    if (goal === undefined) return;
    if (this.server.started) this.sequence = [0, 1];
    if (this.sequence.length > goal.order) {
      this.server.succeed({ sequence: this.sequence.slice(0, goal.order + 1) });
    } else {
      this.server.feedback({ sequence: [...this.sequence] });
      this.sequence.push(this.sequence.at(-1)! + this.sequence.at(-2)!);
    }
  }
}

class Parameter extends Feature {
  gain!: Param;
  override ports(c: Component): void {
    this.gain = c.param('gain', 1.0);
  }
  override step(): void {
    this.say(`gain ${Number(this.gain.get()).toFixed(1)}`);
  }
}

class RateParam extends Feature {
  override clock = 50;
  override step(cycle: Cycle): void {
    this.say(`tick ${cycle.nowNs}`);
  }
}

class TfFeature extends Feature {
  tf!: Tf;
  override ports(c: Component): void {
    this.tf = c.tf();
  }
  x(): string | undefined {
    const found = this.tf.latest('odom', 'base');
    return found === undefined ? undefined : found.transform.translation[0].toFixed(3);
  }
  override step(): void {
    const x = this.x();
    if (x !== undefined) this.say(`tf ${x}`);
  }
}

class TfView extends TfFeature {
  override async step(): Promise<void> {
    const first = this.x();
    await new Promise<void>((r) => setTimeout(() => r(), 120));
    const second = this.x();
    if (first !== undefined && second !== undefined) this.say(`view ${first} ${second}`);
  }
}

class Lifecycle extends Feature {
  steps = 0;
  override start = 'inactive' as const;
  // By hand, before the run: the component's own code makes it.
  override beforeRun(c: Component): void {
    c.transition('configure');
  }
  override step(): void {
    this.say(`active ${++this.steps}`);
  }
}

class LifecycleError extends Feature {
  override endsByError = true;
  override onTransition(name: string): boolean {
    super.onTransition(name);
    if (name === 'configure') throw new Error('no device');
    return true;
  }
  override step(): void {
    this.say('stepped');
  }
}

class ModesFeature extends Feature {
  modes!: Modes;
  asked: ModeRequest[] = [];
  steps = 0;
  override beforeRun(c: Component): void {
    this.modes = c.modes();
  }
  override step(cycle: Cycle): void {
    if (++this.steps === 5) {
      this.asked.push(this.modes.set('degraded', 'the matrix'));
      this.say('asked degraded');
    }
    if (this.steps > 5 && cycle.modeChanged) this.say('mode_changed');
  }
}

class TriggerData extends Topic {
  override clock = 1;
  override ports(c: Component): void {
    super.ports(c);
    this.wakes = { onNewData: [this.input] };
  }
  override step(): void {
    const v = this.input.get();
    if (v !== undefined) this.say(`seen ${v.data}`);
  }
}

// The input is not the step's: it drains it where the program keeps it.
class TriggerPort extends Feature {
  override clock = 1;
  input!: In<{ data: string }>;
  override ports(c: Component): void {
    this.input = c.connectIn('/m/in', 'std_msgs/msg/String');
    this.wakes = { onNewDataOf: [this.input] };
  }
  override step(): void {
    for (const [m] of this.input.drain()) this.say(`seen ${m.data}`);
  }
}

class TriggerTopic extends TriggerPort {
  override ports(c: Component): void {
    this.input = c.connectIn('/m/in', 'std_msgs/msg/String');
    this.wakes = { onTopics: ['/m/in'] };
  }
}

class TriggerNamed extends Feature {
  override clock = 1;
  news!: Trigger;
  count = 0;
  override ports(c: Component): void {
    this.news = c.trigger('news');
    this.wakes = { on: [this.news] };
    this.helperRaises = [this.news];
  }
  override helper(): void {
    this.news.raise();
  }
  override step(): void {
    this.say(`woken ${++this.count}`);
  }
}

class MaxAge extends Topic {
  override ports(c: Component): void {
    super.ports(c);
    this.input.maxAge = 0.2;
  }
  override step(cycle: Cycle): void {
    const v = this.input.get();
    const info = this.input.info();
    const age = info === undefined ? -1n : (cycle.nowNs - info.stampNs) / 1000000n;
    this.say(`fresh ${textOf(v)} ${age}`);
  }
}

class ValidFor extends Topic {
  // Held once the message expired: a step never sees it after that.
  override step(cycle: Cycle): void {
    this.say(`valid ${textOf(this.input.get())} ${cycle.nowNs}`);
  }
}

class Integrity extends Topic {
  override ports(c: Component): void {
    this.input = c.connectIn('/m/in', 'std_msgs/msg/String', { integrity: true });
    this.inputs = [this.input];
  }
  override step(): void {
    this.say(`integrity ${textOf(this.input.get())} ${this.input.refused()}`);
  }
}

class Acceptance extends Topic {
  override step(): void {
    const v = this.input.get();
    if (v !== undefined) this.say(`accept ${v.data} ${this.input.refused()} ${this.input.info()!.seq}`);
  }
}

const FEATURES: Record<string, () => Feature> = {
  topic: () => new Topic(), drain: () => new Drain(), service: () => new ServiceFeature(),
  action: () => new ActionFeature(), parameter: () => new Parameter(), rate_param: () => new RateParam(),
  tf: () => new TfFeature(), tf_view: () => new TfView(), lifecycle: () => new Lifecycle(),
  lifecycle_error: () => new LifecycleError(), modes: () => new ModesFeature(), shared: () => new Feature(),
  trigger_data: () => new TriggerData(), trigger_port: () => new TriggerPort(),
  trigger_topic: () => new TriggerTopic(), trigger_named: () => new TriggerNamed(),
  trigger_request: () => new TriggerRequest(), max_age: () => new MaxAge(), valid_for: () => new ValidFor(),
  integrity: () => new Integrity(), acceptance: () => new Acceptance(),
};

// The report output and the feature's ports; its start and code when not a class.
function make(f: Feature, cell: Component, code: boolean): void {
  f.ports(cell);
  f.out = cell.connectOut('/m/out', 'std_msgs/msg/String', { history: 64 });
  if (f.start !== undefined) cell.startIn(f.start);
  if (code) cell.setOnTransition((t) => f.onTransition(t));
}

// What the step of the feature is given and woken by, besides its base.
function options(f: Feature, extra: In[]): Record<string, unknown> {
  const w = f.wakes;
  const onNewData = [...(w.onNewData ?? []), ...extra];
  return {
    inputs: f.inputs, outputs: [f.out, ...f.outputs],
    ...(onNewData.length ? { onNewData } : {}), ...(w.onRequest ? { onRequest: w.onRequest } : {}),
    ...(w.onNewDataOf ? { onNewDataOf: w.onNewDataOf } : {}), ...(w.onTopics ? { onTopics: w.onTopics } : {}),
    ...(w.on ? { on: w.on } : {}),
    // What wakes it besides a slow clock wakes it at most 20 times a second.
    ...(f.clock < 20 ? { atMost: 20 } : {}),
  };
}

// Runs `body`; a feature that ends the run with an error says how, and in which state.
async function running(f: Feature, cell: Component, body: () => Promise<unknown>): Promise<void> {
  try {
    console.log(`REPORT ${JSON.stringify(await body(), (_, v) => (typeof v === 'bigint' ? String(v) : v))}`);
  } catch (e) {
    if (!f.endsByError) throw e;
    console.log(`END ${e instanceof Error ? e.message : String(e)}`);
    console.log(`STATE ${cell.state}`);
  }
}

async function modelRun(f: Feature): Promise<void> {
  const cell = new Component('cell');
  make(f, cell, true);
  f.beforeRun(cell);
  const { onNewData, onRequest } = options(f, []) as Wakes;
  const step: Step = (c) => f.step(c);
  await running(f, cell, () => cell.run({
    hz: f.clock, inputs: f.inputs, start: f.start, onTransition: (t) => f.onTransition(t),
    ...(onNewData ? { onNewData } : {}), ...(onRequest ? { onRequest: onRequest as Server[] } : {}),
    ...(f.clock < 20 ? { atMost: 20 } : {}),
  }, step));
}

// The class form (D-157, D-174): step() and onTransition() of the class.
class CellNode extends Component {
  constructor(readonly f: Feature, tick: boolean) {
    super('cell');
    make(f, this, false);
    if (tick) {
      this.schedule(options(f, [this.connectIn('/m/tick', 'std_msgs/msg/String')]));
    } else {
      this.schedule({ hz: f.clock, ...options(f, []) });
    }
  }
  step(cycle: Cycle): void | Promise<void> {
    return this.f.step(cycle);
  }
  onTransition(name: string): boolean {
    return this.f.onTransition(name);
  }
}

async function classForm(f: Feature, tick: boolean): Promise<void> {
  const cell = new CellNode(f, tick);
  f.beforeRun(cell);
  await running(f, cell, () => cell.run());
}

async function twoActivities(f: Feature, tick: boolean): Promise<void> {
  const cell = new Component('cell');
  make(f, cell, true);
  const base = tick ? options(f, [cell.connectIn('/m/tick', 'std_msgs/msg/String')]) : { hz: f.clock, ...options(f, []) };
  cell.activity('work', base, (c) => f.step(c));
  cell.activity('beat', { hz: 10, raises: f.helperRaises }, (c) => f.helper(c));
  f.beforeRun(cell);
  await running(f, cell, () => run(cell));
}

const MODELS: Record<string, (f: Feature) => Promise<void>> = {
  run: modelRun,
  schedule: (f) => classForm(f, false),
  activity: (f) => twoActivities(f, false),
  on_data: (f) => twoActivities(f, true),
  on_data_calling: (f) => classForm(f, true),
  // Not applicable in TypeScript (matrix.yaml says why): no chains, every step in Node's thread.
  calling_thread: async () => {
    throw new Error('not applicable in TypeScript');
  },
  chain: async () => {
    throw new Error('not applicable in TypeScript');
  },
};

// Every feature and model of matrix.yaml has its code here (generate.py writes the list).
function checkTable(): void {
  const generated = process.env['MATRIX_GENERATED'];
  if (!generated) return;
  const fs = require('node:fs') as { readFileSync(path: string, encoding: 'utf8'): string };
  const table = fs.readFileSync(`${generated}/matrix_table.ts`, 'utf8');
  const listed = (name: string): string[] =>
    [...(table.match(new RegExp(`${name} = \\[([^\\]]*)\\]`))?.[1] ?? '').matchAll(/'([a-z_]+)'/g)].map((m) => m[1]!);
  const missing = [...listed('FEATURES').filter((n) => !(n in FEATURES)), ...listed('MODELS').filter((n) => !(n in MODELS))];
  if (missing.length) {
    throw new Error(`no code for ${missing.join(', ')} of matrix.yaml`);
  }
}

async function main(): Promise<void> {
  checkTable();
  const [feature, model] = process.argv.slice(2);
  const make = FEATURES[feature ?? ''];
  const runModel = MODELS[model ?? ''];
  if (!make || !runModel) throw new Error('usage: matrix_ts <feature> <model>');
  init();
  await runModel(make());
}

main().catch((e: unknown) => {
  console.error(`matrix_ts: ${e instanceof Error ? e.stack ?? e.message : String(e)}`);
  process.exitCode = 1;
});
