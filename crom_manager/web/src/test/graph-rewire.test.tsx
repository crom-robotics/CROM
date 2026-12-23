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

// Rewiring by dragging a connection in the graph (D-149): what a drag means, and the view.

import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import type { ReactNode } from 'react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { Graph } from '../graph/Graph';
import { linkId, toFlow } from '../graph/model';
import { dragged, plan, reconnectable, resolve, topicsOf, typeOf } from '../graph/rewire';
import type { GraphAnswer, PsAnswer, RemoteComponent, TopAnswer } from '../live';
import { box, link, node, PS, sample, topic, TOP } from './fixtures';
import { FakeServer } from './server';

type Props = {
  nodes: { id: string; data: { rewire?: boolean } }[];
  edges: { id: string; source: string; target: string; className: string; reconnectable: unknown; data: unknown }[];
  edgesReconnectable: boolean;
  nodesConnectable: boolean;
  onReconnect: (old: unknown, to: { source: string; target: string }) => void;
  onReconnectStart: (e: unknown, edge: { id: string }) => void;
  onReconnectEnd: () => void;
  onConnect: () => void;
  children: ReactNode;
};
const seen: { props: Props | null } = { props: null };

vi.mock('@xyflow/react', () => ({
  ReactFlowProvider: ({ children }: { children: ReactNode }) => <>{children}</>,
  ReactFlow: (props: Props) => {
    seen.props = props;
    return <div data-testid="flow">{props.children}</div>;
  },
  Background: () => null,
  MiniMap: () => null,
  Controls: () => null,
  Handle: () => null,
  Position: { Left: 'left', Right: 'right' },
  MarkerType: { ArrowClosed: 'arrowclosed' },
}));

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  seen.props = null;
});

const STRING = 'std_msgs/msg/String';
// Two talkers of strings, a listener of the first, a ROS 2 node that reads it too, and a
// talker of numbers.
const G: GraphAnswer = {
  version: 1,
  daemon: true,
  connections: [
    { from: '/talker', topic: '/chatter', to: '/listener', via: 'shm' },
    { from: '/talker', topic: '/chatter', to: '/rviz [ros2]', via: 'cromd' },
    { from: '/talker2', topic: '/chatter2', to: '/echo', via: 'shm' },
    { from: '/counter', topic: '/count', to: '/echo', via: 'shm' },
  ],
  ends: [],
  boxes: [
    box('/talker'),
    box('/talker2'),
    box('/listener'),
    box('/echo'),
    box('/counter'),
    box('/rviz [ros2]', { kind: 'ros2', health: 'outside' }),
    box('/driver [crom@robot-b]', { kind: 'crom' }),
  ],
  links: [
    link('/chatter', '/talker', '/listener'),
    link('/chatter', '/talker', '/rviz [ros2]'),
    link('/chatter2', '/talker2', '/echo'),
    link('/count', '/counter', '/echo'),
    link('/get_map', '/listener', '/talker', { kind: 'service' }),
  ],
  unreached: null,
  silent: [],
};
const port = (kind: string, declared: string, rosType = STRING, current = declared) => ({ kind, declared, current, rosType });
const PORTS: RemoteComponent[] = [
  { node: '/talker', pid: 11, machine: 'here', ports: [port('out', '/chatter')] },
  { node: '/talker2', pid: 12, machine: 'here', ports: [port('out', '/chatter2')] },
  { node: '/listener', pid: 13, machine: 'here', ports: [port('in', '/chatter')] },
  { node: '/echo', pid: 14, machine: 'here', ports: [port('in', '/chatter2'), port('in', '/count', 'std_msgs/msg/Int32')] },
  { node: '/counter', pid: 15, machine: 'here', ports: [port('out', '/count', 'std_msgs/msg/Int32')] },
  { node: '/driver', pid: 3, machine: 'robot-b', ports: [port('in', '/cmd', 'geometry_msgs/msg/Twist')] },
];
const PSA: PsAnswer = { ...PS, nodes: PORTS.filter((c) => c.machine === 'here').map((c) => node(c.node, { pid: c.pid })) };
const TOPS: TopAnswer = {
  ...TOP,
  topics: [topic('/chatter'), topic('/chatter2'), topic('/count', { type: 'std_msgs/msg/Int32' })],
};
const L = (name: string, from: string, to: string) => G.links.find((l) => l.name === name && l.from === from && l.to === to)!;

describe('what dragging a connection means', () => {
  it('the ends that may be dragged: those that move a port of a CROM component, of topics only', () => {
    expect(reconnectable(G, L('/chatter', '/talker', '/listener'))).toBe(true);
    expect(reconnectable(G, L('/chatter', '/talker', '/rviz [ros2]'))).toBe('target');
    expect(reconnectable({ ...G, boxes: G.boxes.map((b) => (b.id === '/talker' ? { ...b, kind: 'ros2' as const } : b)) }, L('/chatter', '/talker', '/listener'))).toBe('source');
    expect(reconnectable(G, { ...L('/chatter', '/talker', '/rviz [ros2]'), from: '/rviz [ros2]', to: '/rviz [ros2]' })).toBe(false);
    expect(reconnectable(G, G.links[4]!)).toBe(false);
  });

  it('a box is a component that takes rules: here by its process, there by its machine', () => {
    expect(resolve(G, PORTS, PSA, '/listener')?.pid).toBe(13);
    const twins = [...PORTS, { node: '/listener', pid: 99, machine: 'robot-c', ports: [] }];
    expect(resolve(G, twins, PSA, '/listener')?.pid).toBe(13);
    expect(resolve(G, twins, null, '/listener')).toBeNull();
    expect(resolve(G, PORTS, null, '/listener')?.pid).toBe(13);
    expect(resolve(G, PORTS, PSA, '/driver [crom@robot-b]')?.machine).toBe('robot-b');
    expect(resolve({ ...G, boxes: [box('/odd', { kind: 'crom' })] }, PORTS, PSA, '/odd')).toBeNull();
    expect(resolve(G, PORTS, PSA, '/rviz [ros2]')).toBeNull();
    expect(resolve(G, PORTS, PSA, '/nowhere')).toBeNull();
  });

  it('the topics a connection carries, and the type of a topic', () => {
    expect(topicsOf(G, L('/chatter', '/talker', '/listener'))).toEqual(['/chatter']);
    expect(topicsOf({ ...G, connections: [] }, link('/odom +2', '/a', '/b'))).toEqual(['/odom']);
    expect(typeOf(TOPS, PORTS, '/count')).toBe('std_msgs/msg/Int32');
    expect(typeOf(null, PORTS, '/cmd')).toBe('geometry_msgs/msg/Twist');
    expect(typeOf(null, PORTS, '/nothing')).toBeNull();
  });

  it('the start dropped on another writer: the reader reads what it writes, of the same type', () => {
    const p = plan(G, PORTS, PSA, TOPS, L('/chatter', '/talker', '/listener'), 'source', '/talker2');
    expect(p).toMatchObject({ mover: '/listener', onto: '/talker2', choices: ['/chatter2'], from: '/talker2', to: '/listener' });
    expect(p && 'port' in p && p.port.declared).toBe('/chatter');
    // On a writer of another type only: said.
    expect(plan(G, PORTS, PSA, TOPS, L('/chatter', '/talker', '/listener'), 'source', '/counter')).toEqual({
      why: '/counter writes no topic of type std_msgs/msg/String, which /chatter of /listener carries',
    });
  });

  it('the end dropped on another reader: the writer writes where it reads, of the same type', () => {
    const p = plan(G, PORTS, PSA, TOPS, L('/chatter', '/talker', '/listener'), 'target', '/echo');
    expect(p).toMatchObject({ mover: '/talker', onto: '/echo', choices: ['/chatter2'], from: '/talker', to: '/echo' });
  });

  it('what cannot be: back where it was, a ROS 2 node, a service, a port not found', () => {
    expect(plan(G, PORTS, PSA, TOPS, L('/chatter', '/talker', '/listener'), 'source', '/talker')).toBeNull();
    expect(plan(G, PORTS, PSA, TOPS, L('/chatter', '/talker', '/listener'), 'target', '/listener')).toBeNull();
    expect(plan(G, PORTS, PSA, TOPS, L('/chatter', '/talker', '/rviz [ros2]'), 'source', '/talker2')).toEqual({
      why: '/rviz [ros2] is not a CROM component that takes rules: it is not rewired from here',
    });
    expect(plan(G, PORTS, PSA, TOPS, G.links[4]!, 'source', '/echo')).toEqual({
      why: '/get_map is a service: from the graph, only topics are dragged; its ports are in Components',
    });
    const moved = PORTS.map((c) => (c.node === '/listener' ? { ...c, ports: [port('in', '/chatter', STRING, '/other')] } : c));
    expect(plan(G, moved, PSA, TOPS, L('/chatter', '/talker', '/listener'), 'source', '/talker2')).toEqual({
      why: '/listener has no input on /chatter that can be pointed elsewhere',
    });
  });

  it('which end was dragged: the end of the old connection still in the new one stayed, in either order', () => {
    const old = { source: '/talker', target: '/listener' };
    expect(dragged(old, { source: '/talker2', target: '/listener' })).toEqual({ end: 'source', onto: '/talker2' });
    expect(dragged(old, { source: '/listener', target: '/talker2' })).toEqual({ end: 'source', onto: '/talker2' });
    expect(dragged(old, { source: '/talker', target: '/echo' })).toEqual({ end: 'target', onto: '/echo' });
    expect(dragged(old, { source: '/echo', target: '/talker' })).toEqual({ end: 'target', onto: '/echo' });
    expect(dragged(old, { source: '/talker', target: '/listener' })).toBeNull();
    expect(dragged(old, { source: '/listener', target: '/talker' })).toBeNull();
    expect(dragged(old, { source: '/a', target: '/b' })).toBeNull();
  });

  it('the proposal is drawn until the map shows the connection made', () => {
    const at = new Map();
    const drawn = toFlow(G, at, null, '', true, { from: '/talker2', to: '/listener' });
    expect(drawn.edges.at(-1)).toMatchObject({ id: 'proposal', source: '/talker2', target: '/listener', className: 'link proposal', reconnectable: false });
    expect(drawn.edges.find((e) => e.id === linkId(L('/chatter', '/talker', '/listener')))?.reconnectable).toBe(true);
    expect(drawn.nodes.every((n) => n.data.rewire)).toBe(true);
    const made = { ...G, links: [...G.links, link('/chatter2', '/talker2', '/listener')] };
    expect(toFlow(made, at, null, '', true, { from: '/talker2', to: '/listener' }).edges.some((e) => e.id === 'proposal')).toBe(false);
    expect(toFlow(G, at, null, '', false, null).edges.every((e) => e.reconnectable === false)).toBe(true);
  });
});

describe('the graph in rewire mode', () => {
  const show = (server: FakeServer) => {
    server.install();
    return render(<Graph sample={sample('graph', G)} theme="light" ps={sample('ps', PSA)} top={TOPS} verifyMs={200} />);
  };
  const drop = (from: string, to: string, onto: { source: string; target: string }) => {
    const edge = seen.props!.edges.find((e) => e.source === from && e.target === to)!;
    act(() => seen.props!.onReconnect(edge, onto));
  };

  it('a connection dragged to another writer: proposed, checked, confirmed, applied and verified', async () => {
    const server = new FakeServer(PORTS);
    show(server);
    expect(seen.props!.edgesReconnectable).toBe(false);
    fireEvent.click(screen.getByRole('button', { name: 'Rewire' }));
    expect(screen.getByRole('note').textContent).toMatch(/take the orange circle at the start of a line/);
    await waitFor(() => expect(server.asked.some((a) => a.url === '/api/v1/ports')).toBe(true));
    expect(seen.props!.edgesReconnectable).toBe(true);
    drop('/talker', '/listener', { source: '/talker2', target: '/listener' });
    expect(seen.props!.edges.find((e) => e.id === 'proposal')).toMatchObject({ source: '/talker2', target: '/listener' });
    const panel = screen.getByRole('complementary', { name: 'Rewire' });
    expect(within(panel).getByText(/Its input \/chatter would read, instead of \/chatter, a topic \/talker2 writes/)).toBeTruthy();
    expect((within(panel).getByRole('combobox') as HTMLSelectElement).value).toBe('/chatter2');
    fireEvent.click(within(panel).getByRole('button', { name: 'Check' }));
    await within(panel).findByText(/CROM checked it/);
    fireEvent.click(within(panel).getByRole('button', { name: 'Apply…' }));
    fireEvent.click(within(panel).getByRole('button', { name: 'Apply' }));
    expect(await within(panel).findByText('Verified: /chatter points to /chatter2.')).toBeTruthy();
    expect(server.asked.find((a) => a.url === '/api/v1/remap/apply')?.body).toMatchObject({ node: 'here:/listener', rules: { '/chatter': '/chatter2' } });
    fireEvent.click(within(panel).getByRole('button', { name: 'Close' }));
    expect(screen.queryByRole('complementary', { name: 'Rewire' })).toBeNull();
    expect(seen.props!.edges.some((e) => e.id === 'proposal')).toBe(false);
  });

  it('a drag that makes no sense is said; back on its place, nothing; leaving rewire forgets it all', async () => {
    const server = new FakeServer(PORTS);
    show(server);
    fireEvent.click(screen.getByRole('button', { name: 'Rewire' }));
    await waitFor(() => expect(seen.props!.edgesReconnectable).toBe(true));
    drop('/talker', '/listener', { source: '/counter', target: '/listener' });
    expect(screen.getByRole('alert').textContent).toMatch(/writes no topic of type std_msgs\/msg\/String/);
    drop('/talker', '/listener', { source: '/talker', target: '/listener' });
    expect(screen.getByRole('alert').textContent).toMatch(/writes no topic/); // a drop in place changes nothing
    // Dropped on any point of /echo, in whichever order React Flow gives it.
    drop('/talker', '/listener', { source: '/echo', target: '/talker' });
    expect(screen.getByRole('complementary', { name: 'Rewire' }).textContent).toMatch(/Its output \/chatter would write/);
    expect(screen.queryByRole('alert')).toBeNull();
    fireEvent.click(screen.getByRole('button', { name: 'Close the rewiring' }));
    fireEvent.click(screen.getByRole('button', { name: 'Rewire' }));
    expect(seen.props!.edgesReconnectable).toBe(false);
    expect(screen.queryByRole('note')).toBeNull();
  });

  it('while a line is dragged, the old one is faint and the new one follows; a point of a box is not a line', async () => {
    const server = new FakeServer(PORTS);
    show(server);
    expect(seen.props!.nodesConnectable).toBe(false);
    fireEvent.click(screen.getByRole('button', { name: 'Rewire' }));
    await waitFor(() => expect(seen.props!.nodesConnectable).toBe(true));
    const id = seen.props!.edges.find((e) => e.source === '/talker' && e.target === '/listener')!.id;
    act(() => seen.props!.onReconnectStart(null, { id }));
    expect(seen.props!.edges.find((e) => e.id === id)!.className).toMatch(/ dragged$/);
    act(() => seen.props!.onReconnectEnd());
    expect(seen.props!.edges.find((e) => e.id === id)!.className).not.toMatch(/dragged/);
    act(() => seen.props!.onConnect());
    expect(screen.getByRole('alert').textContent).toBe('To rewire, drag the orange circle at an end of a line, not a point of a box');
  });

  it('without the ports, nothing can be dragged, and it is said why', async () => {
    const server = new FakeServer(PORTS);
    server.refuse.set('/api/v1/ports', { status: 502, body: { version: 1, error: 'no cromd' } });
    show(server);
    fireEvent.click(screen.getByRole('button', { name: 'Rewire' }));
    expect((await screen.findByRole('alert')).textContent).toBe('The ports are not known: no cromd');
    drop('/talker', '/listener', { source: '/talker2', target: '/listener' });
    expect(screen.queryByRole('complementary', { name: 'Rewire' })).toBeNull();
  });
});
