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

// What the tests show the pages: answers as crom gives them, and a browser's pieces.

import { vi } from 'vitest';
import type { CycleStatus, GraphAnswer, ManagerInfo, MapBox, MapLink, PsAnswer, PsNode, Sample, TopAnswer, TopTopic } from '../live';

export const INFO: ManagerInfo = { version: 1, manager: '0.0.1', instance: 'a'.repeat(32), pid: 42, started_ms: Date.UTC(2026, 11, 23, 10), node: 'v18.19.1', domain: 0, fixed_dir: null, system: null };

export function cycle(over: Partial<CycleStatus> = {}): CycleStatus {
  return {
    state: 'running', lifecycle: 'active', rt_priority: null, period: 0.01, deadline: 0.01, cycle: 100, steps: 99, held: 1, withheld: 0, late_cause: null, late_cause_s: 0,
    deadline_misses: 0, skipped: 0, last_step: 24e-6, max_step: 34e-6, last_late: 1e-6, max_late: 5e-6, lock_waits: 0,
    lock_max_wait: 0, lock_max_hold: 0, allocations: null, lost: 0, console_lost: 0, busy: 0, cause: null, role: null, ...over,
  };
}

export function node(name: string, over: Partial<PsNode> = {}): PsNode {
  return { node: name, where: 'local', pid: 1000, alive: true, inputs: 1, outputs: 1, services: 0, retries: 0, lost: 0, cycle: null, ...over };
}

export const PS: PsAnswer = {
  version: 1,
  daemon: true,
  nodes: [
    node('/controller', { cycle: cycle({ rt_priority: 80, deadline_misses: 3, allocations: 0, role: 'chain rt' }) }),
    node('/localizer', { cycle: cycle({ state: 'held', cause: 'deactivated: no scan' }) }),
    node('/planner', { alive: false }),
    node('/listener'),
    node('/stuck', { cycle: cycle({ state: 'stalled', period: 0 }) }),
    node('/rviz', { where: 'ros2', pid: null, inputs: 3, services: 7 }),
    node('/driver', { where: 'crom@robot-b', pid: null }),
  ],
  silent: [{ host: 'robot-c', gone_for: 12.4, why: 'no answer from its daemon' }],
};

export function topic(name: string, over: Partial<TopTopic> = {}): TopTopic {
  return { topic: name, type: 'std_msgs/msg/String', writers: 1, outside_writers: 0, readers: 1, outside_readers: 0, hz: 2, age_s: 0.769, size: 24, memory: 1887436, lag: 0, ...over };
}

export const TOP: TopAnswer = {
  version: 1,
  daemon: true,
  topics: [
    topic('/chatter', { outside_writers: 1, outside_readers: 2 }),
    topic('/cloud', { type: 'sensor_msgs/msg/PointCloud2', hz: 30, age_s: 0.012, size: 9856000, memory: 39845888 }),
    topic('/goal', { writers: 0, hz: null, age_s: null, size: null, memory: 0, lag: null }),
  ],
  machines: [{ machine: 'robot-b', topics: [topic('/odom', { hz: null })] }],
  silent: [],
};

export const box = (id: string, over: Partial<MapBox> = {}): MapBox => ({ id, kind: 'component', lines: [id, 'running 10 Hz'], health: 'ok', detail: [`${id}: CROM component, pid 7`], ...over });

export const link = (name: string, from: string, to: string, over: Partial<MapLink> = {}): MapLink => ({
  kind: 'topic', name, from, to, health: 'ok', rate: 10, back_rate: 0, detail: [`${name} [std_msgs/msg/String]: ${from} -> ${to} via shm`], ...over,
});

export const GRAPH: GraphAnswer = {
  version: 1,
  daemon: true,
  connections: [],
  ends: [],
  boxes: [
    box('/talker'),
    box('/listener', { health: 'warn', lines: ['/listener', 'held 10 Hz'] }),
    box('/rviz', { kind: 'ros2', health: 'outside', lines: ['/rviz', 'ROS 2'] }),
    box('/nobody serves', { kind: 'nobody', health: 'bad', lines: ['nobody', 'serves'], detail: ['nobody serves /map'] }),
  ],
  links: [
    link('/chatter', '/talker', '/listener'),
    link('/chatter', '/talker', '/rviz', { rate: 0, health: 'idle' }),
    link('/map', '/listener', '/nobody serves', { kind: 'service', health: 'bad', rate: 0, back_rate: 0 }),
    link('/goto', '/rviz', '/talker', { kind: 'action', rate: 1, back_rate: 5 }),
    link('/ghost', '/talker', '/gone'),
  ],
  unreached: null,
  silent: [],
};

export const sample = (command: 'ps' | 'top' | 'graph', answer: PsAnswer | TopAnswer | GraphAnswer | null, error: string | null = null, taken_ms = Date.UTC(2026, 11, 23, 10, 0, 5)): Sample =>
  ({ version: 1, command, taken_ms, answer, error });

/** A browser's EventSource, driven by the test. */
export class FakeSource {
  static last: FakeSource | null = null;
  closed = false;
  private readonly handlers = new Map<string, ((e: { data?: string }) => void)[]>();
  constructor(readonly url: string) {
    FakeSource.last = this;
  }
  addEventListener(type: string, f: (e: { data?: string }) => void) {
    this.handlers.set(type, [...(this.handlers.get(type) ?? []), f]);
  }
  emit(type: string, data?: unknown) {
    for (const f of this.handlers.get(type) ?? []) f({ data: typeof data === 'string' || data === undefined ? data : JSON.stringify(data) });
  }
  close() {
    this.closed = true;
  }
}

/** matchMedia of a system in dark or light, whose change the test makes. */
export function media(dark: boolean) {
  const listeners: ((e: { matches: boolean }) => void)[] = [];
  const list = {
    matches: dark,
    addEventListener: (_: string, f: (e: { matches: boolean }) => void) => listeners.push(f),
    removeEventListener: (_: string, f: (e: { matches: boolean }) => void) => listeners.splice(listeners.indexOf(f), 1),
  };
  vi.stubGlobal('matchMedia', () => list);
  return {
    flip(to: boolean) {
      list.matches = to;
      for (const f of [...listeners]) f({ matches: to });
    },
    get listening() {
      return listeners.length;
    },
  };
}
