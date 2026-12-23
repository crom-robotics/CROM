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

// The map of crom graph --json as React Flow draws it: where each box goes, and what each box
// and link looks like. The health of each is the core's (D-149): drawn, never judged here.

import dagre from '@dagrejs/dagre';
import type { Edge, Node } from '@xyflow/react';
import { MarkerType } from '@xyflow/react';
import type { GraphAnswer, MapBox, MapLink } from '../live';
import { hz } from '../units';
import { reconnectable } from './rewire';

export type Position = { x: number; y: number };

export const BOX_HEIGHT = 58;

/** How wide a box is: enough for its longest line. */
export const boxWidth = (b: MapBox) => Math.max(150, 24 + 7.2 * Math.max(...b.lines.map((l) => l.length), 0));

export const linkId = (l: MapLink) => `${l.kind} ${l.from} -> ${l.to}`;

/** What the map is made of: its boxes and which are joined. Positions change only with it. */
export function structure(g: GraphAnswer): string {
  const boxes = g.boxes.map((b) => b.id).sort();
  const links = g.links.map(linkId).sort();
  return JSON.stringify([boxes, links]);
}

/** Where each box goes, left to right in the direction data flows. */
export function layout(g: GraphAnswer): Map<string, Position> {
  const d = new dagre.graphlib.Graph({ multigraph: true });
  d.setGraph({ rankdir: 'LR', nodesep: 28, ranksep: 110, marginx: 20, marginy: 20 });
  d.setDefaultEdgeLabel(() => ({}));
  const ids = new Set(g.boxes.map((b) => b.id));
  for (const b of g.boxes) d.setNode(b.id, { width: boxWidth(b), height: BOX_HEIGHT });
  for (const l of g.links) if (ids.has(l.from) && ids.has(l.to)) d.setEdge(l.from, l.to, {}, linkId(l));
  dagre.layout(d);
  const out = new Map<string, Position>();
  for (const b of g.boxes) {
    const n = d.node(b.id);
    out.set(b.id, { x: n.x - boxWidth(b) / 2, y: n.y - BOX_HEIGHT / 2 });
  }
  return out;
}

/** Whether a box or link matches what is looked for (by name, case aside); all if nothing. */
export function matchesText(text: string, ...names: string[]): boolean {
  const t = text.trim().toLowerCase();
  return !t || names.some((n) => n.toLowerCase().includes(t));
}

export interface BoxData extends Record<string, unknown> {
  box: MapBox;
  dim: boolean;
  /** In rewire mode its handles take the end of a connection dragged onto it. */
  rewire?: boolean;
}

/** A mark that runs along a link while something flows, as `crom graph` draws it. */
export interface Mark {
  glyph: string;
  /** Against the direction of the link: answers, news. */
  back: boolean;
  /** Cells per second, as the terminal moves it. */
  speed: number;
}

export interface LinkData extends Record<string, unknown> {
  link: MapLink | null;
  /** What runs along it now (none while paused, or when nothing flows). */
  marks?: Mark[];
}

/** How fast a mark runs for a rate, as `crom graph` in the terminal: 6 to 30 cells/s. */
export const speed = (rate: number) => Math.min(30, Math.max(6, 6 + 6 * Math.log10(1 + rate)));

/** What runs along a link, as the terminal draws it: `*` on a topic; `?` out and `!` back
 * on a service; `>` out and `<` back on an action. Nothing where nothing flows. */
export function marks(link: MapLink): Mark[] {
  const [out, back] = link.kind === 'topic' ? ['*', ''] : link.kind === 'service' ? ['?', '!'] : ['>', '<'];
  const m: Mark[] = [];
  if (link.rate !== null && link.rate > 0) m.push({ glyph: out as string, back: false, speed: speed(link.rate) });
  if (back && link.back_rate !== null && link.back_rate > 0) m.push({ glyph: back, back: true, speed: speed(link.back_rate) });
  return m;
}

/** The id of the connection a drag proposes, drawn until the map shows it. */
export const PROPOSAL = 'proposal';

/** The label of a link: its name, and what flows when it is known. */
export function linkLabel(l: MapLink): string {
  const flow = l.rate === null ? '' : l.rate > 0 ? ` · ${hz(l.rate)}` : '';
  const back = l.back_rate !== null && l.back_rate > 0 ? ` (${hz(l.back_rate)} back)` : '';
  return `${l.name}${flow}${back}`;
}

/** The nodes and edges of React Flow for the map, at these positions. */
export function toFlow(
  g: GraphAnswer,
  at: Map<string, Position>,
  selected: string | null,
  text: string,
  rewire = false,
  proposal: { from: string; to: string } | null = null,
  moving = true,
): { nodes: Node<BoxData>[]; edges: Edge<LinkData>[] } {
  const ids = new Set(g.boxes.map((b) => b.id));
  const nodes = g.boxes.map((box) => ({
    id: box.id,
    type: 'box',
    position: at.get(box.id) ?? { x: 0, y: 0 },
    data: { box, dim: !matchesText(text, ...box.lines), rewire },
    selected: selected === box.id,
  }));
  const edges: Edge<LinkData>[] = g.links
    .filter((l) => ids.has(l.from) && ids.has(l.to))
    .map((link) => ({
      id: linkId(link),
      source: link.from,
      target: link.to,
      type: 'flow',
      label: linkLabel(link),
      animated: false,
      className: `link ${link.kind} ${link.health}${matchesText(text, link.name, link.from, link.to) ? '' : ' dim'}`,
      markerEnd: { type: MarkerType.ArrowClosed, width: 16, height: 16 },
      data: { link, marks: moving ? marks(link) : [] },
      selected: selected === linkId(link),
      reconnectable: rewire ? reconnectable(g, link) : false,
    }));
  // What a drag proposes, until the map shows it made.
  const made = proposal && g.links.some((l) => l.kind === 'topic' && l.from === proposal.from && l.to === proposal.to);
  if (proposal && !made && ids.has(proposal.from) && ids.has(proposal.to)) {
    edges.push({
      id: PROPOSAL,
      source: proposal.from,
      target: proposal.to,
      label: 'proposed',
      animated: false,
      className: 'link proposal',
      markerEnd: { type: MarkerType.ArrowClosed, width: 16, height: 16 },
      data: { link: null },
      selected: false,
      reconnectable: false,
    });
  }
  return { nodes, edges };
}
