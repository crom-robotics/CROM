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

// The drift-free rate of the library, for a program with a loop of its own.

import { test } from 'node:test';
import assert = require('node:assert/strict');
import { CromError, Rate, Status } from '@crom/node';

const isStatus = (s: Status) => (e: unknown) => e instanceof CromError && e.status === s;

test('a rate keeps its period without drift, away from the thread of Node', async () => {
  const rate = new Rate(50);
  assert.equal(rate.period, 0.02);
  assert.equal(new Rate({ period: 0.25 }).period, 0.25);
  let ticks = 0;
  const timer = setInterval(() => ticks++, 2);
  const started = Date.now();
  for (let i = 0; i < 10; i++) await rate.sleep();
  clearInterval(timer);
  const took = Date.now() - started;
  // Ten ticks of 20 ms, the first maybe sooner: never less than nine periods.
  assert(took >= 150, `took ${took} ms`);
  // Away from the thread of Node: the event loop went on between the sleeps (a sleep that held
  // the thread would give it no turn). How often it went on, how late the sleeps came and how
  // many ticks were missed are the machine's (D-173): the schedule itself is judged on a clock
  // of its own in the core (rate.rs).
  assert(ticks > 0, 'the event loop stood still');
  assert(Number.isInteger(rate.missed) && rate.missed >= 0, `missed ${rate.missed}`);
  // One sleep at a time, and not closed under it.
  const sleeping = rate.sleep();
  await assert.rejects(rate.sleep(), isStatus(Status.WouldBlock));
  assert.throws(() => rate.close(), isStatus(Status.WouldBlock));
  await sleeping;
  // Late: the ticks that passed are counted as missed, which only a sleep that does not wait
  // does, and it goes on from now.
  await new Promise((r) => setTimeout(r, 100));
  const missed = rate.missed;
  await rate.sleep();
  assert(rate.missed - missed >= 3, `missed ${rate.missed - missed}`);
  rate.close();
  rate.close();
  await assert.rejects(rate.sleep(), isStatus(Status.Closed));
  assert.throws(() => rate.period, isStatus(Status.Closed));
  assert.throws(() => rate.missed, isStatus(Status.Closed));
});

test('what a rate cannot be is refused', () => {
  for (const bad of [0, -1, Number.NaN, Number.POSITIVE_INFINITY]) {
    assert.throws(() => new Rate(bad), isStatus(Status.Argument), `hz ${bad}`);
  }
  for (const bad of [0, -1, Number.NaN, Number.POSITIVE_INFINITY, 1e10]) {
    assert.throws(() => new Rate({ period: bad }), isStatus(Status.Argument), `period ${bad}`);
  }
  for (const bad of ['10', null, undefined, {}, { period: '1' }]) {
    assert.throws(() => new Rate(bad as never), isStatus(Status.Argument), String(bad));
  }
});
