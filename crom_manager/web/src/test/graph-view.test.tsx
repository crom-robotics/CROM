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

// The Graph view, with React Flow in its place: jsdom measures nothing, so the canvas is
// replaced by one that draws each node with our own component and each edge as a button.

import { cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import type { ComponentType, ReactNode } from 'react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { Graph, placeOf } from '../graph/Graph';
import { box, GRAPH, sample } from './fixtures';

type Props = {
  nodes: { id: string; type: string; data: unknown; position: { x: number; y: number } }[];
  edges: { id: string; label: string; className: string }[];
  nodeTypes: Record<string, ComponentType<{ id: string; data: unknown }>>;
  forceColorMode: string;
  onNodeClick: (e: unknown, n: unknown) => void;
  onEdgeClick: (e: unknown, n: unknown) => void;
  onPaneClick: () => void;
  onNodeDragStop: (e: unknown, n: unknown) => void;
  children: ReactNode;
};

const seen: { props: Props | null } = { props: null };

vi.mock('@xyflow/react', () => ({
  ReactFlowProvider: ({ children }: { children: ReactNode }) => <>{children}</>,
  ReactFlow: (props: Props) => {
    seen.props = props;
    return (
      <div data-testid="flow">
        {props.nodes.map((n) => {
          const Box = props.nodeTypes[n.type]!;
          return (
            <div key={n.id} data-testid={`node ${n.id}`} onClick={(e) => props.onNodeClick(e, n)}>
              <Box id={n.id} data={n.data} />
              <button type="button" onClick={(e) => props.onNodeDragStop(e, { ...n, position: { x: 1, y: 2 } })}>
                drag {n.id}
              </button>
            </div>
          );
        })}
        {props.edges.map((e) => (
          <button key={e.id} type="button" className={e.className} onClick={(ev) => props.onEdgeClick(ev, e)}>
            {e.label}
          </button>
        ))}
        <button type="button" onClick={props.onPaneClick}>
          pane
        </button>
        {props.children}
      </div>
    );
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
  seen.props = null;
});

const inspector = () => screen.getByRole('complementary');

describe('Graph', () => {
  it('waits for crom graph, and says why there is no map', () => {
    const { rerender } = render(<Graph sample={null} theme="light" />);
    expect(screen.getByText('Not known yet.')).toBeTruthy();
    expect(screen.getByText('crom graph: not looked at yet')).toBeTruthy();
    rerender(<Graph sample={sample('graph', null, "crom graph gave an answer without 'boxes': this crom is older than the map (D-149)")} theme="light" />);
    expect(screen.getByText(/this crom is older than the map/).className).toBe('source bad');
    rerender(<Graph sample={sample('graph', { ...GRAPH, boxes: [], links: [] })} theme="light" />);
    expect(screen.getByText('Nothing to draw: no component, and nothing connected.')).toBeTruthy();
  });

  it('draws every box with its health in colour and in words, in the theme of the page', () => {
    render(<Graph sample={sample('graph', GRAPH)} theme="dark" />);
    expect(seen.props?.forceColorMode).toBe('dark');
    const talker = screen.getByTestId('node /talker').firstElementChild as HTMLElement;
    expect(talker.className).toBe('box component ok');
    expect(talker.title).toBe('/talker: fine');
    expect(talker.textContent).toBe('/talkerCROMrunning 10 Hz');
    expect(talker.style.width).toBe('150px');
    expect((screen.getByTestId('node /rviz').firstElementChild as HTMLElement).className).toBe('box ros2 outside');
    expect(screen.getByTestId('node /rviz').textContent).toContain('ROS 2');
    const nobody = screen.getByTestId('node /nobody serves').firstElementChild as HTMLElement;
    expect(nobody.className).toBe('box nobody bad');
    expect(nobody.textContent).toBe('nobodyserves');
    expect(screen.getByRole('button', { name: '/chatter · 10 Hz' }).className).toBe('link topic ok');
    const legend = screen.getByLabelText('Legend');
    expect(within(legend).getByText('wrong').className).toBe('health bad');
    expect(within(legend).getByText('service').className).toBe('legend-line service');
  });

  it('a box or a link in detail, as the core says it; closed, or by clicking elsewhere', () => {
    render(<Graph sample={sample('graph', GRAPH)} theme="light" />);
    fireEvent.click(screen.getByTestId('node /listener'));
    expect(inspector().getAttribute('aria-label')).toBe('Details of /listener');
    expect(within(inspector()).getByText('to look at').className).toBe('health warn');
    expect(within(inspector()).getByText('CROM')).toBeTruthy();
    expect(inspector().querySelector('pre')?.textContent).toBe('/listener: CROM component, pid 7');
    fireEvent.click(screen.getByRole('button', { name: '/goto · 1 Hz (5 Hz back)' }));
    expect(inspector().getAttribute('aria-label')).toBe('Details of /goto');
    expect(within(inspector()).getByText('action')).toBeTruthy();
    expect(within(inspector()).getByText('Rate: 1 Hz, back: 5 Hz')).toBeTruthy();
    fireEvent.click(screen.getByRole('button', { name: '/chatter · 10 Hz' }));
    expect(within(inspector()).getByText('Rate: 10 Hz')).toBeTruthy();
    fireEvent.click(screen.getByRole('button', { name: 'Close the details' }));
    expect(screen.queryByRole('complementary')).toBeNull();
    fireEvent.click(screen.getByTestId('node /nobody serves'));
    expect(within(inspector()).getByText('wrong')).toBeTruthy();
    expect(within(inspector()).queryByText('CROM')).toBeNull();
    fireEvent.click(screen.getByRole('button', { name: 'pane' }));
    expect(screen.queryByRole('complementary')).toBeNull();
  });

  it('a rate not known says so; a box chosen that goes away closes its details', () => {
    const once = { ...GRAPH, links: GRAPH.links.map((l) => ({ ...l, rate: null, back_rate: null })) };
    const { rerender } = render(<Graph sample={sample('graph', once)} theme="light" />);
    fireEvent.click(screen.getByRole('button', { name: '/map' }));
    expect(within(inspector()).getByText('Rate: not known (one look)')).toBeTruthy();
    fireEvent.click(screen.getByTestId('node /rviz'));
    rerender(<Graph sample={sample('graph', { ...GRAPH, boxes: GRAPH.boxes.filter((b) => b.id !== '/rviz') })} theme="light" />);
    expect(screen.queryByRole('complementary')).toBeNull();
  });

  it('a box moved by hand stays where it was left, while nothing comes or goes', () => {
    const { rerender } = render(<Graph sample={sample('graph', GRAPH)} theme="light" />);
    const before = seen.props!.nodes.find((n) => n.id === '/talker')!.position;
    fireEvent.click(screen.getByRole('button', { name: 'drag /talker' }));
    expect(seen.props!.nodes.find((n) => n.id === '/talker')!.position).toEqual({ x: 1, y: 2 });
    rerender(<Graph sample={sample('graph', { ...GRAPH, links: GRAPH.links.map((l) => ({ ...l, rate: 3 })) })} theme="light" />);
    expect(seen.props!.nodes.find((n) => n.id === '/talker')!.position).toEqual({ x: 1, y: 2 });
    expect(before).not.toEqual({ x: 1, y: 2 });
  });

  it('looks for a name; what cromd cannot see is said', () => {
    render(<Graph sample={sample('graph', { ...GRAPH, daemon: false, unreached: 'cromd does not reach the router (tcp/10.0.0.1:7447)' })} theme="light" />);
    fireEvent.change(screen.getByLabelText('Look for a name'), { target: { value: 'talker' } });
    expect((screen.getByTestId('node /rviz').firstElementChild as HTMLElement).className).toBe('box ros2 outside dim');
    expect((screen.getByTestId('node /talker').firstElementChild as HTMLElement).className).toBe('box component ok');
    expect(screen.getByText(/cromd is not running: only this machine is seen/)).toBeTruthy();
    expect(screen.getByText(/does not reach the router/)).toBeTruthy();
  });
});

describe('from a box to its ports', () => {
  it('a CROM component, here or on another machine, has a place in crom ps; the others none', () => {
    expect(placeOf(box('/talker'))).toEqual({ where: 'local', node: '/talker' });
    expect(placeOf(box('/driver [crom@robot-b]', { kind: 'crom' }))).toEqual({ where: 'crom@robot-b', node: '/driver' });
    expect(placeOf(box('/odd', { kind: 'crom' }))).toBeNull();
    expect(placeOf(box('/rviz', { kind: 'ros2' }))).toBeNull();
    expect(placeOf(box('nobody', { kind: 'nobody' }))).toBeNull();
  });

  it('the details of a component lead to its ports in Components', () => {
    render(<Graph sample={sample('graph', GRAPH)} theme="light" />);
    fireEvent.click(screen.getByTestId('node /talker'));
    const link = within(screen.getByRole('complementary')).getByRole('link', { name: /Its ports/ });
    expect(link.getAttribute('href')).toBe('#components?select=local%20%2Ftalker');
    fireEvent.click(screen.getByTestId('node /rviz'));
    expect(within(screen.getByRole('complementary')).queryByRole('link')).toBeNull();
  });
});

describe('as crom graph in the terminal', () => {
  it('the keys of the terminal: Tab and Shift-Tab choose, Esc closes, / looks for a name, a, p and r', () => {
    const onAll = vi.fn();
    const onPause = vi.fn();
    render(<Graph sample={sample('graph', GRAPH)} theme="light" onAll={onAll} onPause={onPause} />);
    const map = screen.getByLabelText('The map');
    expect(screen.getByText(/Tab\/Shift-Tab: choose a box or a link/)).toBeTruthy();
    fireEvent.keyDown(map, { key: 'Tab' });
    expect(screen.getByRole('complementary').getAttribute('aria-label')).toBe('Details of /talker');
    fireEvent.keyDown(map, { key: 'Tab' });
    expect(screen.getByRole('complementary').getAttribute('aria-label')).toBe('Details of /listener');
    fireEvent.keyDown(map, { key: 'Tab', shiftKey: true });
    fireEvent.keyDown(map, { key: 'Tab', shiftKey: true });
    // Before the first, the last: the last link.
    expect(screen.getByRole('complementary').getAttribute('aria-label')).toBe('Details of /goto');
    fireEvent.keyDown(map, { key: 'Escape' });
    expect(screen.queryByRole('complementary')).toBeNull();
    fireEvent.keyDown(map, { key: '/' });
    expect(document.activeElement).toBe(screen.getByLabelText('Look for a name'));
    fireEvent.keyDown(map, { key: 'a' });
    fireEvent.keyDown(map, { key: 'p' });
    expect([onAll.mock.calls.length, onPause.mock.calls.length]).toEqual([1, 1]);
    fireEvent.keyDown(map, { key: 'r' });
    expect(screen.getByRole('button', { name: 'Rewire' }).getAttribute('aria-pressed')).toBe('true');
    fireEvent.keyDown(map, { key: 'x' });
    // Keys typed in the search are the search's.
    fireEvent.keyDown(screen.getByLabelText('Look for a name'), { key: 'a' });
    expect(onAll.mock.calls.length).toBe(1);
  });

  it('all topics on and off, paused with nothing running, and the machines that told nothing', () => {
    const onAll = vi.fn();
    const silent = { ...GRAPH, silent: [{ host: 'robot-c', gone_for: 12.4, why: 'its daemon left' }, { host: 'robot-d', gone_for: null, why: 'no answer' }] };
    const { rerender } = render(<Graph sample={sample('graph', silent)} theme="light" all onAll={onAll} paused />);
    const all = screen.getByRole('button', { name: 'All topics' });
    expect(all.getAttribute('aria-pressed')).toBe('true');
    fireEvent.click(all);
    expect(onAll).toHaveBeenCalledOnce();
    expect(seen.props!.edges.every((e) => (e as unknown as { data: { marks: unknown[] } }).data.marks.length === 0)).toBe(true);
    expect(screen.getByText(/robot-c told nothing for 12 s: its daemon left/)).toBeTruthy();
    expect(screen.getByText(/robot-d told nothing: no answer/)).toBeTruthy();
    rerender(<Graph sample={sample('graph', GRAPH)} theme="light" />);
    expect(screen.getByRole('button', { name: 'All topics' }).getAttribute('aria-pressed')).toBe('false');
    expect(seen.props!.edges.some((e) => (e as unknown as { data: { marks: unknown[] } }).data.marks.length > 0)).toBe(true);
  });
});
