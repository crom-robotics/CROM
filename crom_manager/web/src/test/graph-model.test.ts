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
import { crossing } from '../graph/FlowEdge';
import { boxWidth, layout, linkId, linkLabel, marks, matchesText, speed, structure, toFlow } from '../graph/model';
import { graphOf } from '../system';
import { box, GRAPH, link, sample } from './fixtures';

describe('the map as React Flow draws it', () => {
  it('lays boxes out left to right, in the direction data flows', () => {
    const at = layout(GRAPH);
    expect([...at.keys()].sort()).toEqual(['/listener', '/nobody serves', '/rviz', '/talker']);
    expect(at.get('/talker')!.x).toBeLessThan(at.get('/listener')!.x);
    expect(at.get('/listener')!.x).toBeLessThan(at.get('/nobody serves')!.x);
    expect(layout({ ...GRAPH, boxes: [], links: [] }).size).toBe(0);
  });

  it('a box is wide enough for its longest line', () => {
    expect(boxWidth(box('/a'))).toBe(150);
    expect(boxWidth(box('/a', { lines: ['/a/very/long/name/of/a/component/that/goes/on'] }))).toBeGreaterThan(300);
    expect(boxWidth(box('/a', { lines: [] }))).toBe(150);
  });

  it('its structure changes only when boxes or links come or go, never with their health or rate', () => {
    const s = structure(GRAPH);
    expect(structure({ ...GRAPH, boxes: GRAPH.boxes.map((b) => ({ ...b, health: 'bad' as const })), links: [...GRAPH.links].reverse() })).toBe(s);
    expect(structure({ ...GRAPH, links: GRAPH.links.map((l) => ({ ...l, rate: 99 })) })).toBe(s);
    expect(structure({ ...GRAPH, boxes: GRAPH.boxes.slice(1) })).not.toBe(s);
    expect(structure({ ...GRAPH, links: GRAPH.links.slice(1) })).not.toBe(s);
  });

  it('labels: the name, the rate when known and not zero, what comes back', () => {
    expect(linkLabel(link('/a', 'x', 'y', { rate: 30 }))).toBe('/a · 30 Hz');
    expect(linkLabel(link('/a', 'x', 'y', { rate: 0 }))).toBe('/a');
    expect(linkLabel(link('/a', 'x', 'y', { rate: null, back_rate: null }))).toBe('/a');
    expect(linkLabel(link('/s', 'x', 'y', { kind: 'service', rate: 2, back_rate: 2 }))).toBe('/s · 2 Hz (2 Hz back)');
    expect(linkId(link('/a', 'x', 'y'))).toBe('topic x -> y');
  });

  it('nodes and edges with the health of the core, marks running only while data flows', () => {
    const at = layout(GRAPH);
    const { nodes, edges } = toFlow(GRAPH, at, '/listener', '');
    expect(nodes.map((n) => [n.id, n.type, n.selected, n.data.dim])).toEqual([
      ['/talker', 'box', false, false],
      ['/listener', 'box', true, false],
      ['/rviz', 'box', false, false],
      ['/nobody serves', 'box', false, false],
    ]);
    expect(nodes[0]!.position).toEqual(at.get('/talker'));
    // A link to a box that is not there is not drawn.
    const glyphs = (e: (typeof edges)[number]) => (e.data?.marks ?? []).map((m) => `${m.glyph}${m.back ? ' back' : ''}`);
    expect(edges.map((e) => [e.source, e.target, e.className, e.type, glyphs(e)])).toEqual([
      ['/talker', '/listener', 'link topic ok', 'flow', ['*']],
      ['/talker', '/rviz', 'link topic idle', 'flow', []],
      ['/listener', '/nobody serves', 'link service bad', 'flow', []],
      ['/rviz', '/talker', 'link action ok', 'flow', ['>', '< back']],
    ]);
    expect(edges.every((e) => e.animated === false)).toBe(true);
    // Paused: nothing runs.
    expect(toFlow(GRAPH, at, null, '', false, null, false).edges.every((e) => e.data?.marks?.length === 0)).toBe(true);
    expect(edges[0]!.label).toBe('/chatter · 10 Hz');
    expect(toFlow(GRAPH, new Map(), linkId(GRAPH.links[0]!), '').edges[0]!.selected).toBe(true);
    expect(toFlow(GRAPH, new Map(), null, '').nodes[0]!.position).toEqual({ x: 0, y: 0 });
    // A rate not known: still, never a mark as if data flowed.
    const once = { ...GRAPH, links: GRAPH.links.map((l) => ({ ...l, rate: null, back_rate: null })) };
    expect(toFlow(once, at, null, '').edges.every((e) => e.data?.marks?.length === 0)).toBe(true);
  });

  it('the marks of the terminal and their pace: faster the higher the rate, from 6 to 30 cells/s', () => {
    expect(speed(0)).toBe(6);
    expect(speed(9)).toBe(12);
    expect(speed(99)).toBe(18);
    expect(speed(1e9)).toBe(30);
    expect(marks(link('/s', 'a', 'b', { kind: 'service', rate: 2, back_rate: 0 }))).toEqual([{ glyph: '?', back: false, speed: speed(2) }]);
    expect(marks(link('/s', 'a', 'b', { kind: 'service', rate: 0, back_rate: 2 }))).toEqual([{ glyph: '!', back: true, speed: speed(2) }]);
    expect(marks(link('/t', 'a', 'b', { rate: 5, back_rate: 5 }))).toEqual([{ glyph: '*', back: false, speed: speed(5) }]);
    expect(marks(link('/g', 'a', 'b', { kind: 'action', rate: null, back_rate: null }))).toEqual([]);
    expect(crossing(300, 6)).toBe(5);
    expect(crossing(300, 30)).toBe(1);
    expect(crossing(1, 30)).toBe(0.2);
  });

  it('what is looked for stands out; the rest is dimmed', () => {
    const { nodes, edges } = toFlow(GRAPH, layout(GRAPH), null, 'RVIZ');
    expect(nodes.filter((n) => !n.data.dim).map((n) => n.id)).toEqual(['/rviz']);
    expect(edges.filter((e) => !(e.className as string).includes('dim')).map((e) => e.id)).toEqual(['topic /talker -> /rviz', 'action /rviz -> /talker']);
    expect(matchesText('', 'x')).toBe(true);
    expect(matchesText(' cha ', '/chatter')).toBe(true);
    expect(matchesText('zz', '/chatter', '/a')).toBe(false);
  });

  it('only a look of graph is a map', () => {
    expect(graphOf(sample('graph', GRAPH))).toBe(GRAPH);
    expect(graphOf(sample('graph', null, 'gone'))).toBeNull();
    expect(graphOf(null)).toBeNull();
  });
});
