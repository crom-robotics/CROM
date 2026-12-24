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

// Other components seen and asked (D-123) from TypeScript: what `crom ps` and `crom top`
// read, and requests that never wait, followed or waited for away from Node's thread.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, Status, systemManager, systemModes, systemView, systemWatch, type AskedOutcome, type AskedRequest, type SystemAnswers } from '@crom/node';

const dir = `/dev/shm/crom-ts-observe-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '46';
process.env['CROM_AUTOSTART'] = '0';

const pause = (ms: number) => new Promise((resolve) => setTimeout(resolve, ms));
async function until(what: () => boolean, why: string): Promise<void> {
  for (let i = 0; i < 300 && !what(); i++) await pause(10);
  assert(what(), why);
}

test('a component and a topic are seen as crom ps and crom top see them, never subscribing', async () => {
  const pilot = new Component('ts_pilot');
  const out = pilot.connectOut('/ts_seen', 'std_msgs/msg/String');
  const watcher = new Component('ts_watcher');
  const watch = watcher.topicWatch('/ts_seen');
  let stop = false;
  const running = pilot.run({ hz: 50 }, (cycle) => {
    out.set({ data: `${cycle.number}` });
    if (stop) cycle.stop();
  });
  await until(() => watcher.observe('/ts_pilot').cycles[0]?.steps !== undefined && watcher.observe('/ts_pilot').cycles[0]!.steps > 5n, 'the pilot to step');
  const seen = watcher.observe('/ts_pilot');
  assert.equal(seen.node, '/ts_pilot');
  assert.equal(seen.state, 'active');
  assert.equal(seen.stuck, undefined);
  assert.equal(seen.pid, process.pid);
  assert.equal(seen.cycles[0]!.name, '/ts_pilot');
  assert(Math.abs(seen.cycles[0]!.period - 0.02) < 1e-9, `${seen.cycles[0]!.period}`);
  // The first look has no rate; the next one, what was published between the two.
  const first = watch.look();
  assert.equal(first.writers, 1);
  assert.equal(first.hz, undefined);
  assert(first.age !== undefined && first.size !== undefined && first.memory > 0n, JSON.stringify(first, (_, v) => (typeof v === 'bigint' ? `${v}` : v)));
  await pause(300);
  const second = watch.look();
  assert(second.hz !== undefined && second.hz > 30 && second.hz < 70, `${second.hz} Hz`);
  // What is not there is said, as are bad names.
  assert.throws(() => watcher.observe('/ts_nobody'), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  assert.throws(() => watcher.observe('bad name!'), (e: unknown) => e instanceof CromError);
  stop = true;
  await running;
  watch.close();
  assert.throws(() => watch.look(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  watcher.close();
  pilot.close();
});

test('a manager takes another component through its life and gives it parameters, never waiting', async () => {
  const pilot = new Component('ts_managed_pilot');
  const speed = pilot.param('max_speed', 1.0, { range: [0, 2] });
  const boss = new Component('ts_boss');
  const manager = boss.manager(2);
  let stop = false;
  let steps = 0;
  let slow = false;
  let inSlowStep = false;
  const running = pilot.run({ hz: 50, onTransition: () => true }, async (cycle) => {
    steps++;
    if (slow) {
      inSlowStep = true;
      await pause(800);
      inSlowStep = false;
    }
    if (stop) cycle.stop();
  });
  await until(() => steps > 2, 'the pilot to step');

  const down = manager.transition('/ts_managed_pilot', 'deactivate');
  assert.deepEqual(await down.wait(5), { done: true });
  assert.deepEqual(down.outcome(), { done: true });
  assert.equal(boss.observe('/ts_managed_pilot').state, 'inactive');
  // From where it is, a transition that is not one is not done, and says why.
  const wrong = await manager.transition('/ts_managed_pilot', 'deactivate').wait(5);
  assert.equal(wrong.done, false);
  assert(wrong.why && wrong.why.length > 0, JSON.stringify(wrong));
  assert.deepEqual(await manager.transition('/ts_managed_pilot', 'activate').wait(5), { done: true });

  // Parameters, judged by the component as when given any other way.
  assert.deepEqual(await manager.setParameters('/ts_managed_pilot', { max_speed: 0.5 }).wait(5), { done: true });
  await until(() => speed.get() === 0.5, 'the new value');
  const refused = await manager.setParameters('/ts_managed_pilot', { max_speed: 7.0 }).wait(5);
  assert.equal(refused.done, false);
  assert(refused.why && /max_speed/.test(refused.why), JSON.stringify(refused));
  assert.equal(speed.get(), 0.5);

  // Nobody there: not done, at once, and why.
  const nobody = await manager.transition('/ts_nobody', 'activate').wait(5);
  assert.equal(nobody.done, false);
  assert(nobody.why && /ts_nobody/.test(nobody.why), JSON.stringify(nobody));
  // A transition waits for the step in progress: a wait shorter than that ends unanswered,
  // with the core's text (D-120).
  slow = true;
  await until(() => inSlowStep, 'a slow step');
  const late = manager.transition('/ts_managed_pilot', 'deactivate');
  await assert.rejects(
    late.wait(0.1),
    (e: unknown) => e instanceof CromError && e.status === Status.Unanswered && e.message.length > 0 && !/said nothing more/.test(e.message),
  );
  slow = false;
  assert.deepEqual(await late.wait(5), { done: true });
  assert.deepEqual(await manager.transition('/ts_managed_pilot', 'activate').wait(5), { done: true });
  // What makes no sense is refused at once.
  assert.throws(() => manager.transition('/ts_managed_pilot', 'jump' as never), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  assert.throws(() => manager.setParameters('/ts_managed_pilot', {}), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  assert.throws(() => manager.setParameters('/ts_managed_pilot', { x: [] }), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  const asked = manager.transition('/ts_managed_pilot', 'activate');
  await assert.rejects(asked.wait(Number.NaN), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  const waiting = asked.wait(5);
  assert.throws(() => asked.close(), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  await waiting;
  asked.close();
  assert.throws(() => asked.outcome(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  assert.throws(() => boss.manager(0), (e: unknown) => e instanceof CromError && e.status === Status.Argument);

  stop = true;
  await running;
  boss.close();
  pilot.close();
});

test('what the commands of crom say is read as their --json says it (D-125)', () => {
  const asker = new Component('ts_asker');
  const out = asker.connectOut('/ts_answers', 'std_msgs/msg/String');
  out.set({ data: 'hi' });
  const topics = asker.systemView('topic list');
  assert.equal(topics.version, 1);
  assert(topics.topics.some((t) => t.name === '/ts_answers'), JSON.stringify(topics));
  const info = asker.systemView('topic info', '/ts_answers');
  assert.equal(info.topic, '/ts_answers');
  assert(asker.systemView('ps').nodes.some((n) => n.node === '/ts_asker'));
  for (const [what, argument] of [['tops', undefined], ['topic info', undefined], ['ps', 'x']] as const) {
    assert.throws(
      // A `what` outside the types is what a program written in JavaScript could send.
      () => asker.systemView(what as 'ps', argument),
      (e: unknown) => e instanceof CromError && e.status === Status.Argument,
    );
  }
  // A tool sees the same without being a component: the domain of the environment.
  assert(systemView('topic list').topics.some((t) => t.name === '/ts_answers'));
  const free = systemWatch();
  assert.equal(free.look().version, 1);
  free.close();
  const watch = asker.systemWatch();
  for (let i = 0; i < 2; i++) {
    out.set({ data: 'again' });
    assert.equal(watch.look().version, 1);
  }
  watch.close();
  asker.close();
});

test('a view of the system is asked in a step and looked at in a later one, read and typed (D-151)', async () => {
  const watcher = new Component('ts_view_watcher');
  const out = watcher.connectOut('/ts_viewed', 'std_msgs/msg/String');
  out.set({ data: 'hi' });
  const manager = watcher.manager(3);
  let asked: AskedRequest<SystemAnswers['ps']> | undefined;
  let seen: AskedOutcome<SystemAnswers['ps']> | undefined;
  let askedIn = 0;
  let toldIn = 0;
  await watcher.run({ hz: 200, maxCycles: 2000 }, (cycle) => {
    if (!asked) {
      asked = manager.systemView('ps');
      askedIn = cycle.number;
    } else if ((seen = asked.outcome())) {
      toldIn = cycle.number;
      cycle.stop();
    }
  });
  assert(seen, 'never told');
  assert(toldIn > askedIn);
  assert.equal(seen.done, true);
  assert.equal(seen.why, undefined);
  assert(seen.told?.nodes.some((n) => n.node === '/ts_view_watcher'), JSON.stringify(seen));
  // Told again by the same request, also when waited for.
  assert.deepEqual(asked!.outcome(), seen);
  assert.deepEqual(await asked!.wait(5), seen);
  // With an argument, the type of its answer; the same as the view that waits.
  const info = await manager.systemView('topic info', '/ts_viewed').wait(5);
  assert.equal(info.told?.topic, '/ts_viewed');
  assert.equal(info.told?.version, watcher.systemView('topic info', '/ts_viewed').version);
  // What cannot be told: not done, and why.
  const nobody = await manager.systemView('lifecycle get', '/ts_nobody').wait(5);
  assert.equal(nobody.done, false);
  assert.equal(nobody.told, undefined);
  assert(nobody.why?.includes('/ts_nobody'), JSON.stringify(nobody));
  // What is not a view is refused at once.
  const argument = (e: unknown) => e instanceof CromError && e.status === Status.Argument;
  assert.throws(() => manager.systemView('nothing' as 'ps'), argument);
  assert.throws(() => manager.systemView('topic info'), argument);
  assert.throws(() => manager.systemView('ps', 'x'), argument);
  assert.throws(() => manager.systemView('topic info', 'a\0b'), argument);
  manager.close();
  assert.throws(() => manager.systemView('ps'), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  watcher.close();
});

test('a tool that is not a component manages the domain and reads what it kept (D-149)', async () => {
  process.env['CROM_ACTOR'] = 'crom-manager:ts';
  const pilot = new Component('ts_tool_pilot');
  pilot.param('max_speed', 1.5, { range: [0, 2], description: 'how fast at most' });
  let stop = false;
  const running = pilot.run({ hz: 50 }, (cycle) => {
    if (stop) cycle.stop();
  });
  const manager = systemManager(3);
  try {
    // Every parameter, with its value and what the node says of it.
    const described = await manager.systemView('param describe', 'ts_tool_pilot').wait(10);
    assert.equal(described.done, true, JSON.stringify(described));
    const speed = described.told?.parameters.find((p) => p.name === 'max_speed');
    assert.deepEqual(speed, { name: 'max_speed', type: 'double', value: '1.5', description: 'how fast at most', read_only: false, range: [0, 2] });
    // A change, audited for the actor of the tool.
    assert.deepEqual(await manager.setParameters('/ts_tool_pilot', { max_speed: 0.5 }).wait(5), { done: true });
    const audit = systemView('audit', '1h');
    // (The pilot, in this same process, notes what it was given too.)
    const actors = audit.entries.filter((e) => e.op === 'parameter' && e.target === '/ts_tool_pilot').map((e) => e.actor);
    assert(actors.includes('crom-manager:ts'), JSON.stringify(audit));
    // Alone, a view that asks the node says how to ask it.
    assert.throws(() => systemView('param describe', '/ts_tool_pilot'), (e: unknown) => e instanceof CromError && /through a Manager/.test(e.message));
    assert.equal(systemView('blackbox incidents').version, 1);
  } finally {
    manager.close();
    stop = true;
    await running;
    pilot.close();
    delete process.env['CROM_ACTOR'];
  }
  // The modes of the domain, with no component: none here, said.
  const modes = systemModes();
  assert.throws(() => modes.status(), (e: unknown) => e instanceof CromError);
  modes.close();
});
