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

// The machines of the domain: gathered from crom ps, the map and top; the health the core's.

import { cleanup, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';
import { Machines, machinesOf } from '../Machines';
import { box, GRAPH, PS, sample, TOP } from './fixtures';

afterEach(cleanup);

const MAP = {
  ...GRAPH,
  boxes: [...GRAPH.boxes, box('/driver [crom@robot-b]', { health: 'bad' }), box('/arm [crom@robot-b]', { health: 'idle' })],
};

describe('machines', () => {
  it('this machine first, the others by name, each with its components, dead, worst health, topics and silence', () => {
    const rows = machinesOf(PS, MAP, TOP);
    expect(rows.map((r) => r.name)).toEqual(['this machine', 'robot-b', 'robot-c']);
    const [here, b, c] = rows;
    expect(here!.components.map((n) => n.node)).toEqual(['/controller', '/localizer', '/planner', '/listener', '/stuck']);
    expect([here!.dead, here!.worst, here!.topics]).toEqual([1, 'warn', 3]);
    expect([b!.components.length, b!.worst, b!.topics, b!.silent]).toEqual([1, 'bad', 1, null]);
    expect([c!.components.length, c!.worst, c!.topics, c!.silent?.why]).toEqual([0, null, null, 'no answer from its daemon']);
  });

  it('nothing known yet: this machine alone, unknown', () => {
    expect(machinesOf(null, null, null)).toEqual([
      { name: 'this machine', where: 'local', components: [], dead: 0, worst: null, topics: null, silent: null },
    ]);
  });

  it('the page: a row each, the silence said, and ROS 2 counted apart', () => {
    render(<Machines ps={sample('ps', { ...PS, daemon: false })} graph={sample('graph', MAP)} top={sample('top', TOP)} />);
    const rows = screen.getAllByRole('row');
    expect(rows).toHaveLength(4);
    expect(within(rows[2]!).getByText('bad')).toBeTruthy();
    expect(rows[3]!.textContent).toContain('no, for 12 s: no answer from its daemon');
    expect(screen.getByText('ROS 2 nodes seen: 1.')).toBeTruthy();
    expect(screen.getByText(/cromd is not running here/)).toBeTruthy();
  });
});
