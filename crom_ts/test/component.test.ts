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

import { test } from 'node:test';
import assert = require('node:assert/strict');
import { spawn } from 'node:child_process';
import { Component, CromError, Status } from '@crom/node';

const dir = `/dev/shm/crom-ts-test-${process.pid}`;
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '44';
process.env['CROM_AUTOSTART'] = '0';

test('a talker and a listener run at once, each step in the thread of Node', async () => {
  const talker = new Component('ts_talker');
  const listener = new Component('ts_listener');
  const out = talker.connectOut('/ts_chatter', 'std_msgs/msg/String');
  const input = listener.connect('/ts_chatter', 'std_msgs/msg/String');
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
  .then((r) => { console.log('stop ' + r.stop); node.close(); });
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

test('SIGINT and SIGTERM end a run in order', async () => {
  for (const s of ['SIGINT', 'SIGTERM']) {
    const r = await signalled([s]);
    assert.equal(r.code, 0, `${s}: ${r.code} ${r.signal} ${r.out}`);
    assert(r.out.includes('stop shutdown'), r.out);
  }
});

test('what a run uses is not closed under it, and a component closes what it made', async () => {
  const node = new Component('ts_closer');
  const input = node.connect('/ts_closer', 'std_msgs/msg/String');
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
  const input = node.connect('/ts_remap_b', 'std_msgs/msg/String');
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
