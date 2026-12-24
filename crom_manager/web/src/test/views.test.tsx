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

import { cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Components } from '../Components';
import type { Live } from '../live';
import { Overview } from '../Overview';
import { Topics } from '../Topics';
import { INFO, node, PS, sample, TOP } from './fixtures';

// The inspector asks the server for the ports: none here.
beforeEach(() => {
  vi.stubGlobal('fetch', () => Promise.resolve({ ok: true, status: 200, json: () => Promise.resolve({ version: 1, components: [] }) }));
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

const NONE: Live = { connection: 'connecting', info: null, ps: null, top: null, graph: null, 'graph-all': null, usage: null };
const ALL: Live = { connection: 'live', info: INFO, ps: sample('ps', PS), top: sample('top', TOP), graph: null, 'graph-all': null, usage: null };
const rows = () => [...document.querySelectorAll('tbody tr')] as HTMLTableRowElement[];

describe('Overview', () => {
  it('says not known until crom has said, never a made-up zero', () => {
    render(<Overview live={NONE} connection="connecting" />);
    expect(screen.getAllByTitle('not known').length).toBeGreaterThanOrEqual(5 + 4 + 1);
    expect(screen.getByText('Nothing known yet.')).toBeTruthy();
    expect(screen.getByText('Not known.')).toBeTruthy();
    expect(screen.getByText('Components: not looked at yet')).toBeTruthy();
    expect(screen.queryByRole('alert')).toBeNull();
  });

  it('the figures, what needs a look and the states, as crom says them', () => {
    render(<Overview live={ALL} connection="live" now={INFO.started_ms + 200_000} />);
    const figure = (label: string) => screen.getByText(label).parentElement?.textContent;
    expect(figure('CROM components here')).toBe('5CROM components here');
    expect(figure('ROS 2 nodes')).toBe('1ROS 2 nodes');
    expect(figure('on other machines')).toBe('1on other machines');
    expect(figure('topics here')).toBe('3topics here');
    expect(figure('with data flowing')).toBe('2with data flowing');
    expect(screen.getByText('CROM components here').closest('a')?.getAttribute('href')).toBe('#components');
    const notes = within(screen.getByText('Needs a look').parentElement as HTMLElement).getAllByRole('listitem');
    expect(notes.map((n) => n.className)).toEqual(['bad', 'bad', 'warn', 'warn', 'note']);
    expect(screen.getByText('stalled').nextSibling?.textContent).toBe('1');
    expect(screen.getByText(/Shared memory of the topics/).textContent).toBe('Shared memory of the topics: 39.8 MiB');
    expect(screen.getByText(/\(3 min 20 s\)$/)).toBeTruthy();
    expect(screen.getByText('pid 42, Node v18.19.1')).toBeTruthy();
  });

  it('nothing to look at, no component here, and a lost connection', () => {
    const quiet: Live = { ...ALL, ps: sample('ps', { ...PS, nodes: [node('/r', { where: 'ros2' })], silent: [] }), top: sample('top', { ...TOP, topics: [] }) };
    render(<Overview live={quiet} connection="lost" />);
    expect(screen.getByText('Nothing that crom ps and crom top report.')).toBeTruthy();
    expect(screen.getByText('No CROM component runs on this machine.')).toBeTruthy();
    expect(screen.getByRole('alert').textContent).toMatch(/does not answer/);
  });

  it('a failed look says why, where it would have said when', () => {
    render(<Overview live={{ ...ALL, top: sample('top', null, 'crom was not found') }} connection="live" />);
    expect(screen.getByText('Topics: crom was not found').className).toBe('source bad');
    expect(screen.getByText('crom top: crom was not found').className).toBe('bad');
  });
});

describe('Components', () => {
  it('every component and node, by name; the figures with their units; dashes where there are none', () => {
    render(<Components sample={sample('ps', PS)} />);
    expect(rows().map((r) => r.cells[0]?.textContent)).toEqual(['/controller', '/driver', '/listener', '/localizer', '/planner', '/rviz', '/stuck']);
    const controller = rows()[0] as HTMLTableRowElement;
    expect([...controller.cells].map((c) => c.textContent)).toEqual(['/controller', 'local', 'runningrt80', '100 Hz', '24 µs', '10 ms', '3', '1', '0', '1', '1']);
    expect(within(controller).getByText('running').className).toBe('state ok');
    const listener = rows()[2] as HTMLTableRowElement;
    expect(within(listener).getAllByTitle('not known')).toHaveLength(6);
    // A period of zero has no rate.
    expect(within(rows()[6] as HTMLElement).getAllByTitle('not known')).toHaveLength(1);
    expect(within(rows()[4] as HTMLElement).getByText('dead').className).toBe('state bad');
  });

  it('filters by name or state and by place, and says when none matches', () => {
    render(<Components sample={sample('ps', PS)} />);
    fireEvent.change(screen.getByLabelText('Filter by name or state'), { target: { value: 'held' } });
    expect(rows().map((r) => r.cells[0]?.textContent)).toEqual(['/localizer']);
    fireEvent.change(screen.getByLabelText('Where'), { target: { value: 'ros2' } });
    expect(rows()).toHaveLength(0);
    expect(screen.getByText('None matches.')).toBeTruthy();
    fireEvent.change(screen.getByLabelText('Filter by name or state'), { target: { value: '' } });
    expect(rows().map((r) => r.cells[0]?.textContent)).toEqual(['/rviz']);
    fireEvent.change(screen.getByLabelText('Where'), { target: { value: 'machine' } });
    expect(rows().map((r) => r.cells[0]?.textContent)).toEqual(['/driver']);
  });

  it('one in detail: its cycle with units, and never a maximum taken for a proven worst case', () => {
    render(<Components sample={sample('ps', PS)} />);
    fireEvent.click(screen.getByRole('button', { name: '/controller' }));
    const inspector = screen.getByRole('complementary', { name: 'Details of /controller' });
    const fact = (name: string) => within(inspector).getByText(name).nextSibling?.textContent;
    expect(fact('Real time')).toBe('priority 80');
    expect(fact('Period, rate')).toBe('10 ms (100 Hz)');
    expect(fact('Last step, longest')).toBe('24 µs, 34 µs (observed, not a proven worst case)');
    expect(fact('Role')).toBe('chain rt');
    expect(fact('Allocations in steps')).toBe('0');
    expect(fact('Cause')).toBe('—');
    expect(rows()[0]?.className).toBe('chosen');
    fireEvent.click(rows()[3] as HTMLElement);
    expect(within(screen.getByRole('complementary', { name: 'Details of /localizer' })).getByText('Real time').nextSibling?.textContent).toBe('no');
    fireEvent.click(screen.getByRole('button', { name: '/rviz' }));
    const rviz = screen.getByRole('complementary', { name: 'Details of /rviz' });
    expect(within(rviz).getByText(/figures are only seen here/)).toBeTruthy();
    expect(within(rviz).getByText('Inputs, outputs').nextSibling?.textContent).toBe('3 topics in, 1 out, 7 services');
    fireEvent.click(screen.getByRole('button', { name: '/listener' }));
    expect(within(screen.getByRole('complementary')).getByText('It does not hand a cycle to CROM.')).toBeTruthy();
  });

  it('not known yet, and nothing running', () => {
    const { rerender } = render(<Components sample={null} />);
    expect(screen.getByText('Not known yet.')).toBeTruthy();
    rerender(<Components sample={sample('ps', { ...PS, nodes: [] })} />);
    expect(screen.getByText('None is running.')).toBeTruthy();
  });
});

describe('Topics', () => {
  it('this machine and the others, with units; what is not measured is a dash', () => {
    render(<Topics sample={sample('top', TOP)} />);
    expect(screen.getAllByRole('heading', { level: 2 }).map((h) => h.textContent)).toEqual(['This machine', 'robot-b']);
    const [chatter, cloud, goal, odom] = rows() as HTMLTableRowElement[];
    expect([...chatter!.cells].map((c) => c.textContent)).toEqual(['/chatter', 'std_msgs/msg/String', '1 + 1', '1 + 2', '2 Hz', '769 ms', '24 B', '1.8 MiB', '0']);
    expect(cloud!.cells[4]?.textContent).toBe('30 Hz');
    expect(within(goal!).getAllByTitle('not known')).toHaveLength(4);
    expect(odom!.cells).toHaveLength(7);
  });

  it('filters by name or type, and waits for crom top', () => {
    const { rerender } = render(<Topics sample={sample('top', TOP)} />);
    fireEvent.change(screen.getByLabelText('Filter by name or type'), { target: { value: 'pointcloud' } });
    expect(rows().map((r) => r.cells[0]?.textContent)).toEqual(['/cloud']);
    rerender(<Topics sample={null} />);
    expect(screen.getByText('Not known yet.')).toBeTruthy();
  });
});
