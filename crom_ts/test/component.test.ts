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

// Components, topics and cycles from Node (D-120): the steps run in the thread of Node,
// a thread of the core runs each cycle, and two runs go on at once.

import { existsSync, readdirSync, readFileSync, rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { spawn, spawnSync } from 'node:child_process';
import { Component, CromError, Status, message } from '@crom/node';

const dir = `/dev/shm/crom-ts-test-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '44';
process.env['CROM_AUTOSTART'] = '0';

test('a talker and a listener run at once, each step in the thread of Node', async () => {
  const talker = new Component('ts_talker');
  const listener = new Component('ts_listener');
  const out = talker.connectOut('/ts_chatter', 'std_msgs/msg/String');
  const input = listener.connectIn('/ts_chatter', 'std_msgs/msg/String');
  const heard = new Set<string>();
  let ticks = 0;
  const timer = setInterval(() => ticks++, 5);
  const [said, listened] = await Promise.all([
    talker.run({ hz: 100, maxCycles: 30 }, (cycle) => {
      out.set({ data: `hello ${cycle.number}` });
    }),
    listener.run({ hz: 100, maxCycles: 30, inputs: [input] }, () => {
      const m = input.get();
      if (m) heard.add(m['data'] as string);
    }),
  ]);
  clearInterval(timer);
  assert.equal(said.steps, 30);
  assert.equal(said.stop, 'max_cycles');
  assert.equal(listened.steps, 30);
  assert(heard.size >= 10, `heard ${heard.size}`);
  // The event loop went on all the time: about 300 ms of runs, a tick every 5 ms.
  assert(ticks >= 20, `the event loop ticked ${ticks} times`);
  talker.close();
  listener.close();
});

test('a step stops the run, and what a step throws leaves run', async () => {
  const node = new Component('ts_stopper');
  const report = await node.run({ hz: 200 }, (cycle) => {
    if (cycle.number === 5) cycle.stop();
  });
  assert.equal(report.steps, 5);
  await assert.rejects(
    node.run({ hz: 200 }, (cycle) => {
      if (cycle.number === 3) throw new Error('on purpose');
    }),
    /on purpose/,
  );
  // An async step: the next cycle waits for it.
  let open = 0;
  let overlapped = false;
  await node.run({ hz: 200, maxCycles: 5 }, async () => {
    open++;
    if (open > 1) overlapped = true;
    await new Promise((r) => setTimeout(r, 10));
    open--;
  });
  assert(!overlapped, 'two steps at once');
  node.close();
});

// A program that runs until it is told: a signal ends its run in order.
const RUNNER = `
const { Component } = require('@crom/node');
const node = new Component('ts_signalled');
node.run({ hz: 100 }, (cycle) => { if (cycle.number === 3) console.log('running'); })
  .then((r) => { console.log('stop ' + r.stop + ', ' + require('@crom/node').why().text); node.close(); });
`;

function signalled(signals: string[]): Promise<{ code: number | null; signal: string | null; out: string }> {
  return new Promise((resolve) => {
    const child = spawn(process.execPath, ['-e', RUNNER], { env: process.env });
    let out = '';
    child.stdout.on('data', (chunk) => {
      out += String(chunk);
      if (out.includes('running') && signals.length) {
        for (const s of signals.splice(0)) child.kill(s);
      }
    });
    child.on('exit', (code, signal) => resolve({ code, signal, out }));
  });
}

test('a listener waits for messages without a rate of its own, and is not used meanwhile', async () => {
  const node = new Component('ts_waiting_listener');
  const input = node.connectIn('/ts_waited', 'std_msgs/msg/String');
  const out = node.connectOut('/ts_waited', 'std_msgs/msg/String');
  const started = Date.now();
  assert.equal(await input.wait(0.1), false);
  assert(Date.now() - started >= 90, `took ${Date.now() - started} ms`);
  assert.equal(await input.wait(0), false);
  assert.throws(() => input.wait(-1), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  // While it waits: other calls, closing it and a run that would take it are refused.
  const waiting = input.wait(5);
  const busy = (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock;
  assert.throws(() => input.get(), busy);
  assert.throws(() => input.close(), busy);
  await assert.rejects(node.run({ hz: 100, maxCycles: 1, inputs: [input] }, () => undefined), busy);
  out.set({ data: 'hello' });
  assert.equal(await waiting, true);
  assert.deepEqual(input.drain().map(([m]) => m['data']), ['hello']);
  assert.equal(await input.wait(0.01), false, 'drained: waits for the next one');
  // A run that takes pictures of it: there the step looks, it does not wait.
  let refused = 0;
  await node.run({ hz: 200, maxCycles: 2, inputs: [input] }, () => {
    try {
      void input.wait(0.01);
    } catch (e) {
      if (busy(e)) refused++;
    }
  });
  assert.equal(refused, 2);
  input.close();
  assert.throws(() => input.wait(1), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  node.close();
});

test('get takes the message: updated says whether a newer one came, in a step and outside', async () => {
  const node = new Component('ts_taker');
  const out = node.connectOut('/ts_taken', 'std_msgs/msg/String');
  const input = node.connectIn('/ts_taken', 'std_msgs/msg/String');
  out.set({ data: 'one' });
  assert.equal(input.updated(), true);
  assert.equal(input.get()?.data, 'one');
  assert.equal(input.updated(), false, 'taken: nothing newer');
  assert.equal(input.get()?.data, 'one', 'the value stays');
  out.set({ data: 'two' });
  // In a run: new in the cycle after it was written, then the same again.
  const seen: [boolean, string | undefined][] = [];
  await node.run({ hz: 100, maxCycles: 4, inputs: [input] }, (cycle) => {
    seen.push([input.updated(), input.get()?.data]);
    if (cycle.number === 2) out.set({ data: 'three' });
  });
  assert.deepEqual(seen, [[true, 'two'], [false, 'two'], [true, 'three'], [false, 'three']]);
  node.close();
});

test('a step names its stretches in the trace: what the work returns, only inside the step', async () => {
  const node = new Component('ts_spans');
  const results: unknown[] = [];
  let kept: { span<T>(name: string, work: () => T): T } | undefined;
  await node.run({ hz: 200, maxCycles: 3 }, async (cycle) => {
    kept = cycle;
    results.push(cycle.span('plan', () => cycle.number * 10));
    // A promise: the stretch ends when it settles, and what it gives is given back.
    results.push(await cycle.span('wait', () => new Promise((done) => setTimeout(() => done('waited'), 2))));
    await assert.rejects(
      cycle.span('fails', () => Promise.reject(new Error('on purpose'))),
      (e: unknown) => e instanceof Error && e.message === 'on purpose',
    );
    assert.throws(() => cycle.span('', () => 1), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
    assert.throws(() => cycle.span('x', 7 as never), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
    assert.throws(() => cycle.span('a\0b', () => 1), (e: unknown) => e instanceof CromError);
    // What the work throws leaves span, the stretch recorded.
    assert.throws(() => cycle.span('throws', () => { throw new RangeError('on purpose'); }), (e: unknown) => e instanceof RangeError);
    if (cycle.number === 3) {
      // At most 64 in one step: 4 so far.
      for (let i = 4; i < 64; i++) cycle.span('many', () => undefined);
      assert.throws(() => cycle.span('many', () => undefined), (e: unknown) => e instanceof CromError && /more than 64/.test(e.message));
    }
  });
  assert.deepEqual(results, [10, 'waited', 20, 'waited', 30, 'waited']);
  // Once its step is over, the cycle names nothing.
  assert.throws(() => kept!.span('late', () => 1), (e: unknown) => e instanceof CromError && /only inside a step/.test(e.message));
  node.close();
});

test('a topic by the name of its type: CDR bytes in and out, checked by the core', async () => {
  const node = new Component('ts_raw');
  const String = message('std_msgs/msg/String');
  const typedOut = node.connectOut('/ts_raw', 'std_msgs/msg/String');
  const rawIn = node.connectInGeneric('/ts_raw', 'std_msgs/msg/String');
  const rawOut = node.connectOutGeneric('/ts_raw_copy', 'std_msgs/msg/String');
  const typedIn = node.connectIn('/ts_raw_copy', 'std_msgs/msg/String');
  assert.equal(rawIn.get(), undefined, 'nothing written yet');
  typedOut.set({ data: 'hello' });
  // What a typed writer wrote, as ROS 2 sends it; passed on unopened.
  const bytes = rawIn.get();
  assert(bytes instanceof Uint8Array);
  assert.deepEqual([...bytes], [...String.encode({ data: 'hello' })]);
  rawOut.set(bytes);
  assert.equal(typedIn.get()?.data, 'hello');
  assert.deepEqual(rawIn.drain().map(([b]) => b.length), [bytes.length]);
  // Not CDR, refused by the core (D-163): too short, a big-endian or a wrong header; not bytes.
  const refused = (e: unknown) => e instanceof CromError && e.status === Status.Argument && /CDR/.test(e.message);
  for (const wrong of [new Uint8Array([0, 1]), new Uint8Array([0, 0, 0, 0, 1, 0, 0, 0]), new Uint8Array([7, 1, 0, 0])]) {
    assert.throws(() => rawOut.set(wrong), refused);
  }
  // @ts-expect-error a string is not bytes
  assert.throws(() => rawOut.set('hello'), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  // A type that is not installed, and another type than the topic has.
  const status = (s: Status) => (e: unknown) => e instanceof CromError && e.status === s;
  assert.throws(() => node.connectInGeneric('/ts_raw_none', 'no_such_pkg/msg/Nothing'), status(Status.Type));
  assert.throws(() => node.connectInGeneric('/ts_raw', 'std_msgs/msg/Empty'), status(Status.TypeMismatch));
  node.close();
});

test('SIGINT and SIGTERM end a run in order', async () => {
  for (const s of ['SIGINT', 'SIGTERM']) {
    const r = await signalled([s]);
    assert.equal(r.code, 0, `${s}: ${r.code} ${r.signal} ${r.out}`);
    assert(r.out.includes(`stop shutdown, ${s === 'SIGINT' ? 'SIGINT (Ctrl-C)' : 'SIGTERM'}`), r.out);
  }
});

test('what a run uses is not closed under it, and a component closes what it made', async () => {
  const node = new Component('ts_closer');
  const input = node.connectIn('/ts_closer', 'std_msgs/msg/String');
  const out = node.connectOut('/ts_closer', 'std_msgs/msg/String');
  let refused = 0;
  await node.run({ hz: 200, maxCycles: 3, inputs: [input] }, () => {
    try {
      input.close();
    } catch {
      refused++;
    }
    try {
      node.close();
    } catch {
      refused++;
    }
  });
  assert.equal(refused, 6);
  node.close();
  assert.equal(input.handle, null);
  assert.equal(out.handle, null);
  await assert.rejects(node.run({ hz: 10 }, () => undefined), /closed/);
  node.close();
});

test('inputs and outputs are pointed elsewhere while they run, and used only in the steps', async () => {
  const node = new Component('ts_remapper');
  const out = node.connectOut('/ts_remap_a', 'std_msgs/msg/String');
  const input = node.connectIn('/ts_remap_b', 'std_msgs/msg/String');
  let heard: string | undefined;
  let refused = false;
  const timer = setInterval(() => {
    try {
      input.get();
    } catch {
      refused = true;
    }
  }, 2);
  await node.run({ hz: 200, maxCycles: 200, inputs: [input] }, (cycle) => {
    if (cycle.number === 2) {
      out.remap('/ts_remap_b');
      assert.equal(input.remap('/ts_remap_b'), true);
      assert.throws(() => input.remap('/ts_remap_c', 0.1), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
    }
    out.set({ data: `at ${out.topic}` });
    const m = input.get();
    if (m) {
      heard = m['data'] as string;
      cycle.stop();
    }
  });
  clearInterval(timer);
  assert.equal(heard, 'at /ts_remap_b');
  assert.equal(input.topic, '/ts_remap_b');
  assert(refused, 'an input of a run was used outside its steps');
  // Out of the run, it is the program's again; a topic with a NUL is refused.
  assert.equal(input.remap('/ts_remap_a'), true);
  assert.throws(() => out.remap('bad\0'), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  node.close();
  assert.throws(() => out.set({ data: 'x' }), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
});

test('a life cycle by hand: made, refused, failed, and from the wrong state not made', () => {
  const node = new Component('ts_by_hand');
  assert.equal(node.state, 'unconfigured');
  const seen: string[] = [];
  assert.equal(node.transition('configure', (t) => (seen.push(t), true)), true);
  assert.equal(node.state, 'inactive');
  // Refused going up: it stays where it was.
  assert.equal(node.transition('activate', () => false), false);
  assert.equal(node.state, 'inactive');
  // What the code throws is thrown here: the transition is not made, and its error processing
  // (which accepts) takes it back to unconfigured.
  const broken = new Error('no camera');
  const told: string[] = [];
  const camera = (t: string) => {
    told.push(t);
    if (t === 'activate') throw broken;
    return true;
  };
  assert.throws(() => node.transition('activate', camera), (e) => e === broken);
  assert.deepEqual(told, ['activate', 'error']);
  assert.equal(node.state, 'unconfigured');
  assert.equal(node.transition('configure'), true);
  assert.equal(node.transition('activate'), true);
  assert.equal(node.state, 'active');
  // Not from where it is: not made, nothing run.
  assert.equal(node.transition('configure', (t) => (seen.push(t), true)), false);
  assert.deepEqual(seen, ['configure']);
  for (const bad of ['jump', 'error']) {
    assert.throws(
      () => node.transition(bad as never),
      (e) => e instanceof CromError && e.status === Status.Argument,
      bad,
    );
  }
  assert.equal(node.transition('shutdown'), true);
  assert.equal(node.state, 'finalized');
  node.close();
  assert.throws(() => node.state, (e) => e instanceof CromError && e.status === Status.Closed);
  assert.throws(() => node.transition('configure'), (e) => e instanceof CromError && e.status === Status.Closed);
  // The code runs at once: it cannot be async. A failure, and its error processing (async too)
  // fails: finalized for good, made anew to be used again.
  const hasty = new Component('ts_by_hand_async');
  assert.throws(
    () => hasty.transition('configure', (() => Promise.resolve(true)) as unknown as () => boolean),
    (e) => e instanceof CromError && e.status === Status.Argument,
  );
  assert.equal(hasty.state, 'finalized');
  assert.throws(() => hasty.transition('configure'), (e) => e instanceof CromError && /make the component anew/.test(e.message));
  hasty.close();
});

// `crom lifecycle set`, as a program that manages others asks it.
function lifecycleSet(node: string, transition: string): Promise<number | null> {
  const prefix = (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').find((p) => p.endsWith('/crom'));
  assert(prefix, 'the crom package is not in AMENT_PREFIX_PATH');
  return new Promise((resolve) => {
    const child = spawn(`${prefix}/bin/crom`, ['lifecycle', 'set', node, transition], { env: process.env });
    child.on('exit', (code) => resolve(code));
  });
}

test('a run that starts unconfigured is taken to work from outside, its code for each transition', async () => {
  const node = new Component('ts_managed');
  const seen: string[] = [];
  let steps = 0;
  const running = node.run(
    {
      hz: 100,
      start: 'unconfigured',
      onTransition: async (t) => {
        seen.push(t);
        await new Promise((resolve) => setTimeout(resolve, 5));
        return t !== 'cleanup';
      },
    },
    (cycle) => {
      steps++;
      if (steps === 5) cycle.stop();
    },
  );
  const until = async (what: () => boolean, why: string) => {
    for (let i = 0; i < 300 && !what(); i++) await new Promise((resolve) => setTimeout(resolve, 10));
    assert(what(), why);
  };
  await until(() => node.state === 'unconfigured', 'unconfigured at the start');
  assert.equal(steps, 0, 'no step while it is not active');
  assert.equal(await lifecycleSet('/ts_managed', 'configure'), 0);
  assert.equal(node.state, 'inactive');
  // Refused by its code: crom says so, and it stays.
  assert.notEqual(await lifecycleSet('/ts_managed', 'cleanup'), 0);
  assert.equal(node.state, 'inactive');
  assert.equal(steps, 0);
  assert.equal(await lifecycleSet('/ts_managed', 'activate'), 0);
  const report = await running;
  assert.equal(report.steps, 5);
  assert.deepEqual(seen, ['configure', 'cleanup', 'activate']);
  // While it runs, by hand is refused; and a start that is not one, said.
  await assert.rejects(
    node.run({ hz: 10, start: 'finalized' as never }, () => undefined),
    (e: unknown) => e instanceof CromError && e.status === Status.Argument,
  );
  node.close();
});

test('activities: named runs of one component at once, each at its rate, following its life', async () => {
  const base = new Component('ts_base');
  let plans = 0;
  let commands = 0;
  let done = false;
  const until = async (what: () => boolean, why: string) => {
    for (let i = 0; i < 300 && !what(); i++) await new Promise((resolve) => setTimeout(resolve, 10));
    assert(what(), why);
  };
  // The main run drives the life cycle: inactive until it is taken to work from outside.
  const plan = base.run({ hz: 20, start: 'inactive', onTransition: () => true }, (cycle) => {
    plans++;
    if (plans === 6) {
      done = true;
      cycle.stop();
    }
  });
  const control = base.run({ hz: 200, name: 'control' }, (cycle) => {
    commands++;
    if (done) cycle.stop();
  });
  await new Promise((resolve) => setTimeout(resolve, 150));
  assert.equal(commands, 0, 'no step of an activity while the component is not active');
  // Not twice with one name, and an activity has no life cycle of its own.
  await assert.rejects(base.run({ hz: 10, name: 'control' }, () => undefined), (e: unknown) => e instanceof CromError);
  await assert.rejects(
    base.run({ hz: 10, name: 'other', start: 'inactive' }, () => undefined),
    (e: unknown) => e instanceof CromError && e.status === Status.Argument,
  );
  await assert.rejects(base.run({ hz: 10, name: 'not a name' }, () => undefined), (e: unknown) => e instanceof CromError);
  assert.equal(await lifecycleSet('/ts_base', 'activate'), 0);
  const [planned, controlled] = await Promise.all([plan, control]);
  assert.equal(planned.steps, 6);
  // Six plans at 20 Hz are about 0.3 s: tens of commands at 200 Hz, all in Node's thread.
  assert(controlled.steps > 20, `${controlled.steps} commands`);
  await until(() => commands === controlled.steps, 'the steps counted');
  base.close();
});

test('a group: a follower lives where the main run of its leader takes it', async () => {
  const leader = new Component('ts_leader');
  const follower = new Component('ts_follower');
  assert.throws(() => follower.follow({} as never), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  follower.follow(leader);
  const seen: string[] = [];
  let led = 0;
  let followed = 0;
  const leading = leader.run(
    { hz: 50, start: 'unconfigured', onTransition: (t) => (seen.push(t), true) },
    (cycle) => {
      led++;
      if (led === 10) cycle.stop();
    },
  );
  const following = follower.run({ hz: 50 }, (cycle) => {
    followed++;
    if (led >= 10) cycle.stop();
  });
  await new Promise((resolve) => setTimeout(resolve, 100));
  assert.equal(follower.state, 'unconfigured');
  assert.equal(followed, 0);
  assert.equal(await lifecycleSet('/ts_leader', 'configure'), 0);
  assert.equal(follower.state, 'inactive');
  assert.equal(await lifecycleSet('/ts_leader', 'activate'), 0);
  await Promise.all([leading, following]);
  assert.deepEqual(seen, ['configure', 'activate']);
  assert(followed > 0, 'the follower worked once its leader did');
  // A follower has no life cycle of its own to drive by hand.
  assert.throws(() => follower.transition('configure'), (e: unknown) => e instanceof CromError);
  follower.close();
  leader.close();
});

test('a run makes every step it reports', async () => {
  const component = new Component('ts_failing');
  let steps = 0;
  const report = await component.run({ hz: 200 }, (cycle) => {
    steps++;
    if (steps === 5) cycle.stop();
  });
  assert.equal(steps, 5);
  assert.equal(report.steps, 5);
  component.close();
});

// Whether `node` offers the services of a ROS 2 managed node, by the records of the domain.
function offersLifecycle(node: string): boolean {
  const endpoints = `${dir}/endpoints`;
  if (!existsSync(endpoints)) return false;
  return readdirSync(endpoints).some((name) => {
    try {
      return readFileSync(`${endpoints}/${name}`, 'utf8').includes(`${node}/get_state`);
    } catch {
      return false;
    }
  });
}

test('the services of a managed node are offered as the run says (D-157)', async () => {
  const offered = new Component('ts_offered');
  let seen = false;
  await offered.run({ hz: 200, maxCycles: 20, lifecycleServices: true }, () => {
    seen ||= offersLifecycle('/ts_offered');
  });
  assert(seen, 'lifecycleServices: true offers them');
  const quiet = new Component('ts_quiet');
  let none = true;
  await quiet.run({ hz: 200, maxCycles: 20, onTransition: () => true, lifecycleServices: false }, () => {
    none &&= !offersLifecycle('/ts_quiet');
  });
  assert(none, 'lifecycleServices: false offers none, though it has onTransition');
  await assert.rejects(
    quiet.run({ hz: 10, lifecycleServices: 'yes' as never }, () => undefined),
    (e: unknown) => e instanceof CromError && e.status === Status.Argument,
  );
  offered.close();
  quiet.close();
});

const isStatus = (s: Status) => (e: unknown) => e instanceof CromError && e.status === s;

test('names come from the core: fully qualified, after remaps; readers, mode epoch, parameters served', () => {
  const node = new Component('ts_names', '/ts_space');
  assert.equal(node.name, 'ts_names');
  const input = node.connectIn('relative_in', 'std_msgs/msg/String');
  const out = node.connectOut('relative_out', 'std_msgs/msg/String');
  assert.equal(input.topic, '/ts_space/relative_in');
  assert.equal(out.topic, '/ts_space/relative_out');
  // Nobody reads it, then one input does.
  assert.equal(out.readers, 0);
  const reader = node.connectIn('relative_out', 'std_msgs/msg/String');
  assert.equal(out.readers, 1);
  reader.close();
  input.remap('moved_in');
  out.remap('moved_out');
  assert.equal(input.topic, '/ts_space/moved_in');
  assert.equal(out.topic, '/ts_space/moved_out');
  assert.equal(typeof node.modeEpoch, 'number');
  node.serveParameters();
  const speed = node.param('speed', 1.5);
  assert.equal(speed.given, false);
  assert.equal(node.paramGiven('speed'), false);
  assert.equal(node.paramGiven('never_declared'), false);
  assert.throws(() => node.paramGiven('bad\0name'), isStatus(Status.Argument));
  // Closed, what it was called is still said; what needs the core is refused.
  input.close();
  out.close();
  assert.equal(input.topic, '/ts_space/moved_in');
  assert.equal(out.topic, '/ts_space/moved_out');
  assert.throws(() => out.readers, isStatus(Status.Closed));
  node.close();
  assert.equal(node.name, 'ts_names');
  assert.throws(() => node.modeEpoch, isStatus(Status.Closed));
  assert.throws(() => node.serveParameters(), isStatus(Status.Closed));
  assert.throws(() => node.paramGiven('speed'), isStatus(Status.Closed));
});

test('names follow the remaps of the arguments, and given parameters are told', () => {
  const code = `
const crom = require('@crom/node');
crom.init(['x', '--ros-args', '-r', '__node:=ts_renamed', '-r', 'chatter:=/ts_talk', '-p', 'speed:=2.5']);
const node = new crom.Component('ts_original');
const input = node.connectIn('chatter', 'std_msgs/msg/String');
const out = node.connectOut('chatter', 'std_msgs/msg/String');
const speed = node.param('speed', 1.0);
console.log(JSON.stringify([node.name, input.topic, out.topic, speed.given, speed.get(), node.paramGiven('speed'), node.paramGiven('other')]));
node.close();
`;
  const done = spawnSync(process.execPath, ['-e', code], { env: process.env, encoding: 'utf8', timeout: 30000 });
  assert.equal(done.status, 0, done.stderr);
  assert.deepEqual(JSON.parse(done.stdout.trim()), ['ts_renamed', '/ts_talk', '/ts_talk', true, 2.5, true, false]);
});

test('a run whose code for a transition throws goes through the error processing, then rejects', async () => {
  const node = new Component('ts_run_error_processing');
  const told: string[] = [];
  const broken = new Error('no camera');
  await assert.rejects(
    node.run(
      {
        hz: 100,
        handleSignals: false,
        onTransition: async (t) => {
          told.push(t);
          if (t === 'activate') throw broken;
          return true;
        },
      },
      () => {},
    ),
    (e) => e === broken,
  );
  assert.deepEqual(told, ['configure', 'activate', 'error']);
  assert.equal(node.state, 'unconfigured', 'its error processing recovered it');
  node.close();
});

test('an option a run or an activity does not know is an error, the same rule for both', async () => {
  const node = new Component('ts_unknown_options');
  const unknown = (e: unknown) => e instanceof CromError && e.status === Status.Argument && /unknown option 'realtime'/.test(e.message);
  await assert.rejects(node.run({ hz: 10, realtime: true } as never, () => {}), unknown);
  assert.throws(() => node.activity('work', { hz: 10, realtime: true } as never, () => {}), unknown);
  node.close();
});

test('a drain says what its writer lost, and the input counts it (D-171)', () => {
  const node = new Component('ts_losses');
  const out = node.connectOut('/ts_events', 'std_msgs/msg/String', { history: 4, capacity: 32, fixed: true });
  const input = node.connectIn('/ts_events', 'std_msgs/msg/String');
  out.set({ data: 'm1' });
  assert.deepEqual(input.drain().map(([, i]) => i.lost), [0n]);
  for (let n = 2; n <= 31; n++) out.set({ data: `m${n}` });
  const got = input.drain();
  const lost = got[0]![1].lost;
  assert(lost > 0n, 'the history keeps about four');
  assert.equal(got[0]![1].seq, 2n + lost);
  assert(got.slice(1).every(([, i]) => i.lost === 0n));
  assert.equal(BigInt(got.length) + lost, 30n);
  assert.equal(input.lost(), Number(lost));
  node.close();
});

test('a cycle with a freshness contract does not run on what cannot be decoded (D-166)', async () => {
  const node = new Component('ts_checked');
  const raw = node.connectOutGeneric('/ts_checked', 'std_msgs/msg/String');
  const out = node.connectOut('/ts_checked', 'std_msgs/msg/String');
  const input = node.connectIn('/ts_checked', 'std_msgs/msg/String');
  input.maxAge = 0.05;
  // A CDR header and nothing of a string: the core checks it against the type and refuses it.
  raw.set(new Uint8Array([0, 1, 0, 0]));
  let ran = 0;
  const held = await node.run({ hz: 1000, maxCycles: 2, inputs: [input] }, () => {
    ran++;
  });
  assert.equal(ran, 0);
  assert.equal(held.held, 2);
  assert.equal(input.refused(), 1);
  out.set({ data: 'good' });
  const seen: string[] = [];
  await node.run({ hz: 1000, maxCycles: 1, inputs: [input] }, () => {
    seen.push(input.get()?.['data'] as string);
  });
  assert.deepEqual(seen, ['good']);
  node.close();
});

// The waits of the program run each in a thread of CROM of its own, rung on a socket the event
// loop watches (D-168): fifty at once each end at their own deadline (none queued behind four
// in the pool of libuv), and one with no limit ends by its event.
test('fifty waits at once each end at their own deadline, and one with no limit by its event', async () => {
  const node = new Component('ts_fifty_waits');
  const inputs = Array.from({ length: 50 }, (_, i) => node.connectIn(`/ts_fifty_${i}`, 'std_msgs/msg/String'));
  const t0 = Date.now();
  const ended = await Promise.all(
    inputs.map(async (input, i) => {
      const deadline = 0.3 + 0.02 * (i % 5);
      const got = await input.wait(deadline);
      return [got, Date.now() - t0, deadline * 1000] as const;
    }),
  );
  for (const [got, at, deadline] of ended) {
    assert.equal(got, false);
    assert(at >= deadline - 5 && at < deadline + 1500, `ended at ${at} ms, its deadline ${deadline} ms`);
  }
  assert(Date.now() - t0 < 2500, `together: ${Date.now() - t0} ms`);
  const news = node.connectIn('/ts_fifty_news', 'std_msgs/msg/String');
  const out = node.connectOut('/ts_fifty_news', 'std_msgs/msg/String');
  const forever = news.wait(Infinity);
  setTimeout(() => out.set({ data: 'now' }), 200);
  assert.equal(await forever, true, 'ended by its data');
  node.close();
});
