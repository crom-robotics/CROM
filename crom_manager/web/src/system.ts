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

// What the answers of crom say, put in words for the pages. Only what they say: no health
// is worked out here (that is the core's, as crom graph has it, and comes with the graph).

import type { GraphAnswer, PsAnswer, PsNode, Sample, TopAnswer } from './live';

/** Where a component or node is: this machine, a node of ROS 2, or CROM on another machine. */
export type Place = 'local' | 'ros2' | 'machine';

export function placeOf(where: string): Place {
  return where === 'local' ? 'local' : where === 'ros2' ? 'ros2' : 'machine';
}

/** The state as crom ps says it: dead, the state of its cycle, or alive. */
export function stateOf(n: PsNode): string {
  if (!n.alive) return 'dead';
  return n.cycle ? n.cycle.state : 'alive';
}

/** The colour of a state word: the word itself is always written next to it. */
export function stateTone(state: string): 'ok' | 'warn' | 'bad' | 'idle' {
  if (state === 'dead' || state === 'stalled') return 'bad';
  if (state === 'held' || state === 'unconfigured' || state === 'inactive') return 'warn';
  if (state === 'finalized') return 'idle';
  return 'ok';
}

export const psOf = (s: Sample | null): PsAnswer | null => (s?.answer && 'nodes' in s.answer ? s.answer : null);
export const topOf = (s: Sample | null): TopAnswer | null => (s?.answer && 'topics' in s.answer ? s.answer : null);
export const graphOf = (s: Sample | null): GraphAnswer | null => (s?.answer && 'boxes' in s.answer ? s.answer : null);

export interface Counts {
  local: number;
  ros2: number;
  machines: number;
  dead: number;
  /** Local components by the state of their cycle; `alive` for those that run no cycle. */
  states: [string, number][];
}

export function counts(ps: PsAnswer): Counts {
  const states = new Map<string, number>();
  const c = { local: 0, ros2: 0, machines: 0, dead: 0 };
  for (const n of ps.nodes) {
    const place = placeOf(n.where);
    c[place === 'machine' ? 'machines' : place]++;
    if (!n.alive) c.dead++;
    if (place === 'local') states.set(stateOf(n), (states.get(stateOf(n)) ?? 0) + 1);
  }
  return { ...c, states: [...states].sort(([a], [b]) => a.localeCompare(b)) };
}

export interface TopicCounts {
  topics: number;
  flowing: number;
  /** Read here or outside, written by nobody. */
  unwritten: number;
  memory: number;
}

export function topicCounts(top: TopAnswer): TopicCounts {
  let flowing = 0;
  let unwritten = 0;
  let memory = 0;
  for (const t of top.topics) {
    if (t.hz !== null && t.hz > 0) flowing++;
    if (t.writers + t.outside_writers === 0 && t.readers + t.outside_readers > 0) unwritten++;
    memory += t.memory;
  }
  return { topics: top.topics.length, flowing, unwritten, memory };
}

export interface Note {
  tone: 'bad' | 'warn' | 'note';
  text: string;
}

/** What the answers say that someone should look at, in the order of how bad it is. */
export function attention(ps: Sample | null, top: Sample | null): Note[] {
  const out: Note[] = [];
  for (const s of [ps, top]) if (s?.error) out.push({ tone: 'bad', text: `crom ${s.command}: ${s.error}` });
  const p = psOf(ps);
  if (p) {
    if (!p.daemon) out.push({ tone: 'note', text: 'cromd is not running: only this machine is seen (no ROS 2 nodes, no other machines)' });
    for (const m of p.silent) {
      out.push({ tone: 'warn', text: `${m.host} is silent${m.gone_for === null ? '' : ` for ${Math.round(m.gone_for)} s`}: ${m.why}` });
    }
    for (const n of p.nodes) {
      const state = stateOf(n);
      const cause = n.cycle?.cause ? `: ${n.cycle.cause}` : '';
      if (state === 'dead') out.push({ tone: 'bad', text: `${n.node} is dead (its process is gone)` });
      else if (state === 'stalled') out.push({ tone: 'bad', text: `${n.node} is stalled: no cycle has finished for much longer than its period${cause}` });
      else if (state === 'held') out.push({ tone: 'warn', text: `${n.node} is held: an input has no data recent enough for its contract${cause}` });
      else if (cause) out.push({ tone: 'warn', text: `${n.node}${cause}` });
    }
  }
  const t = topOf(top);
  if (t) {
    for (const x of t.topics) {
      if (x.writers + x.outside_writers === 0 && x.readers + x.outside_readers > 0) {
        out.push({ tone: 'note', text: `${x.topic} is read, but nobody writes it` });
      }
    }
  }
  const rank = { bad: 0, warn: 1, note: 2 };
  return out.sort((a, b) => rank[a.tone] - rank[b.tone]);
}
