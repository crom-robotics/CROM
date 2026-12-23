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

import { describe, expect, it } from 'vitest';
import { matches } from '../Components';
import { parseInfo, parseSample } from '../live';
import { attention, counts, placeOf, psOf, stateOf, stateTone, topicCounts, topOf } from '../system';
import { componentsLink, selectOf, viewOf } from '../view';
import { INFO, node, PS, sample, TOP, topic } from './fixtures';

describe('what crom says, in words', () => {
  it('places: this machine, ROS 2, another machine', () => {
    expect(placeOf('local')).toBe('local');
    expect(placeOf('ros2')).toBe('ros2');
    expect(placeOf('crom@robot-b')).toBe('machine');
  });

  it('the state crom ps says, and a colour that always goes with its word', () => {
    expect(PS.nodes.map(stateOf)).toEqual(['running', 'held', 'dead', 'alive', 'stalled', 'alive', 'alive']);
    expect(['dead', 'stalled', 'held', 'unconfigured', 'inactive', 'finalized', 'running', 'alive'].map(stateTone)).toEqual(['bad', 'bad', 'warn', 'warn', 'warn', 'idle', 'ok', 'ok']);
  });

  it('the answers of a look, and none for a failed one or the other command', () => {
    expect(psOf(sample('ps', PS))).toBe(PS);
    expect(topOf(sample('top', TOP))).toBe(TOP);
    expect(psOf(sample('top', TOP))).toBeNull();
    expect(topOf(sample('ps', PS))).toBeNull();
    expect(psOf(sample('ps', null, 'gone'))).toBeNull();
    expect(psOf(null)).toBeNull();
  });

  it('counts by place and, here, by state', () => {
    expect(counts(PS)).toEqual({ local: 5, ros2: 1, machines: 1, dead: 1, states: [['alive', 1], ['dead', 1], ['held', 1], ['running', 1], ['stalled', 1]] });
    expect(counts({ ...PS, nodes: [] })).toEqual({ local: 0, ros2: 0, machines: 0, dead: 0, states: [] });
  });

  it('counts topics: flowing, read and written by nobody, memory', () => {
    expect(topicCounts(TOP)).toEqual({ topics: 3, flowing: 2, unwritten: 1, memory: 1887436 + 39845888 });
    expect(topicCounts({ ...TOP, topics: [topic('/x', { hz: 0, writers: 0, readers: 0 })] })).toEqual({ topics: 1, flowing: 0, unwritten: 0, memory: 1887436 });
  });

  it('what needs a look, worst first, each in the words of crom', () => {
    const notes = attention(sample('ps', PS), sample('top', TOP));
    expect(notes).toEqual([
      { tone: 'bad', text: '/planner is dead (its process is gone)' },
      { tone: 'bad', text: '/stuck is stalled: no cycle has finished for much longer than its period' },
      { tone: 'warn', text: 'robot-c is silent for 12 s: no answer from its daemon' },
      { tone: 'warn', text: '/localizer is held: an input has no data recent enough for its contract: deactivated: no scan' },
      { tone: 'note', text: '/goal is read, but nobody writes it' },
    ]);
  });

  it('what needs a look: failed looks, no daemon, a cause on a running one, a silence of unknown length', () => {
    const ps = { ...PS, daemon: false, silent: [{ host: 'x', gone_for: null, why: 'never seen' }], nodes: [node('/a', { cycle: { ...PS.nodes[0]!.cycle!, cause: 'deactivated: battery' } })] };
    expect(attention(sample('ps', ps), sample('top', null, 'crom was not found'))).toEqual([
      { tone: 'bad', text: 'crom top: crom was not found' },
      { tone: 'warn', text: 'x is silent: never seen' },
      { tone: 'warn', text: '/a: deactivated: battery' },
      { tone: 'note', text: 'cromd is not running: only this machine is seen (no ROS 2 nodes, no other machines)' },
    ]);
    expect(attention(null, null)).toEqual([]);
  });

  it('the filter of components: by name or state, and by place', () => {
    const [controller, localizer] = PS.nodes as [never, never];
    expect(matches(controller, '', 'all')).toBe(true);
    expect(matches(controller, ' CONTROL ', 'all')).toBe(true);
    expect(matches(localizer, 'held', 'local')).toBe(true);
    expect(matches(localizer, 'held', 'ros2')).toBe(false);
    expect(matches(controller, 'planner', 'all')).toBe(false);
  });

  it('the view in the address, overview otherwise', () => {
    expect(viewOf('#components')).toBe('components');
    expect(viewOf('topics')).toBe('topics');
    expect(viewOf('')).toBe('overview');
    expect(viewOf('#graph')).toBe('graph');
    expect(viewOf('#trace')).toBe('overview');
    expect(viewOf('#components?select=x')).toBe('components');
    expect(selectOf('#components?select=local%20%2Fplanner')).toBe('local /planner');
    expect(selectOf('#components')).toBeNull();
    expect(selectOf('#components?other=1')).toBeNull();
    expect(componentsLink('crom@robot-b', '/driver')).toBe('#components?select=crom%40robot-b%20%2Fdriver');
  });
});

describe('events', () => {
  it('takes only an answer of version 1 with its instance', () => {
    expect(parseInfo(JSON.stringify(INFO))).toEqual(INFO);
    expect(parseInfo('{"version":2,"instance":"x"}')).toBeNull();
    expect(parseInfo('{"version":1}')).toBeNull();
    expect(parseInfo('not json')).toBeNull();
  });

  it('takes only a look of version 1 of a known command', () => {
    expect(parseSample(JSON.stringify(sample('ps', PS)))).toEqual(sample('ps', PS));
    expect(parseSample(JSON.stringify(sample('top', null, 'gone')))).toEqual(sample('top', null, 'gone'));
    expect(parseSample('{"version":1,"command":"graph","taken_ms":1,"answer":null,"error":"x"}')?.command).toBe('graph');
    expect(parseSample('{"version":1,"command":"trace","taken_ms":1,"answer":null}')).toBeNull();
    expect(parseSample('{"version":2,"command":"ps","taken_ms":1,"answer":null}')).toBeNull();
    expect(parseSample('{"version":1,"command":"ps","answer":null}')).toBeNull();
    expect(parseSample('{"version":1,"command":"ps","taken_ms":1}')).toBeNull();
    expect(parseSample('nope')).toBeNull();
  });
});
