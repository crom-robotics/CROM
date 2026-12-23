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

// What dragging an end of a connection means (D-149). The start of a connection (who writes)
// dropped on another box: the reader reads, instead, a topic of the same type that box
// writes. Its end (who reads) dropped on another box: the writer writes, instead, to a topic
// of the same type that box reads. Only a CROM component is rewired; CROM checks it all.

import type { GraphAnswer, MapLink, PsAnswer, RemoteComponent, RemotePort, TopAnswer } from '../live';

/** Which end of a connection was dragged: its start (the writer) or its end (the reader). */
export type End = 'source' | 'target';

/** A change a drag proposes: the port of a component, the topics it may go to, and the new
 * connection to draw meanwhile. */
export interface Proposal {
  component: RemoteComponent;
  port: RemotePort;
  choices: string[];
  /** The box rewired, and the one dropped on. */
  mover: string;
  onto: string;
  /** The connection it would make, drawn as a proposal until the map shows it. */
  from: string;
  to: string;
}

const isCrom = (g: GraphAnswer, id: string) => g.boxes.some((b) => b.id === id && (b.kind === 'component' || b.kind === 'crom'));

/** Which ends of a connection may be dragged: those that move a port of a CROM component. */
export function reconnectable(g: GraphAnswer, link: MapLink): boolean | End {
  if (link.kind !== 'topic') return false;
  const reader = isCrom(g, link.to);
  const writer = isCrom(g, link.from);
  return reader && writer ? true : reader ? 'source' : writer ? 'target' : false;
}

/** The component a box of the map is, among those that can be rewired. */
export function resolve(g: GraphAnswer, ports: RemoteComponent[], ps: PsAnswer | null, id: string): RemoteComponent | null {
  const box = g.boxes.find((b) => b.id === id);
  if (!box) return null;
  if (box.kind === 'component') {
    // Here: by its process, as crom ps tells it; by its name if only one has it.
    const here = ps?.nodes.find((n) => n.where === 'local' && n.node === id);
    const named = ports.filter((c) => c.node === id);
    return (here && named.find((c) => c.pid === here.pid)) ?? (named.length === 1 ? (named[0] as RemoteComponent) : null);
  }
  if (box.kind === 'crom') {
    const m = /^(.*) \[crom@([^\]]+)\]$/.exec(id);
    return m ? (ports.find((c) => c.node === m[1] && c.machine === m[2]) ?? null) : null;
  }
  return null;
}

/** The topics a connection between two boxes carries (one line may stand for several). */
export function topicsOf(g: GraphAnswer, link: MapLink): string[] {
  const named = g.connections.filter((c) => c.from === link.from && c.to === link.to).map((c) => c.topic);
  return named.length > 0 ? [...new Set(named)] : [link.name.replace(/ \+\d+$/, '')];
}

/** The type of a topic, as an end of it says it (the map, D-151), top or a port; null if
 * nobody says. */
export function typeOf(top: TopAnswer | null, ports: RemoteComponent[], topic: string, g?: GraphAnswer): string | null {
  const end = g?.ends?.find((e) => e.topic === topic);
  if (end) return end.type;
  const t = top?.topics.find((x) => x.topic === topic);
  if (t) return t.type;
  for (const c of ports) for (const p of c.ports) if (p.current === topic && (p.kind === 'in' || p.kind === 'out')) return p.rosType;
  return null;
}

// The topics a box writes (or reads): its connections, and its own ports if it is CROM.
function topicsAt(g: GraphAnswer, ports: RemoteComponent[], ps: PsAnswer | null, id: string, writes: boolean): string[] {
  const seen = g.connections.filter((c) => (writes ? c.from === id : c.to === id)).map((c) => c.topic);
  const own = resolve(g, ports, ps, id)?.ports.filter((p) => p.kind === (writes ? 'out' : 'in')).map((p) => p.current) ?? [];
  return [...new Set([...seen, ...own])].sort();
}

/** Which end of a connection was dragged, and onto which box, from the connection React Flow
 * gives back (a drop on any point of a box may come in either order): the end of the old one
 * still in it stayed. Null if nothing moved. */
export function dragged(old: { source: string; target: string }, to: { source: string; target: string }): { end: End; onto: string } | null {
  const ends = [to.source, to.target];
  const other = (stayed: string) => (to.source === stayed ? to.target : to.source);
  if (ends.includes(old.source) && ends.includes(old.target)) return null;
  if (ends.includes(old.source)) return { end: 'target', onto: other(old.source) };
  if (ends.includes(old.target)) return { end: 'source', onto: other(old.target) };
  return null;
}

/** What dragging `end` of `link` onto box `onto` proposes, or why it cannot be. */
export function plan(
  g: GraphAnswer,
  ports: RemoteComponent[],
  ps: PsAnswer | null,
  top: TopAnswer | null,
  link: MapLink,
  end: End,
  onto: string,
): Proposal | { why: string } | null {
  if (link.kind !== 'topic') return { why: `${link.name} is a ${link.kind}: from the graph, only topics are dragged; its ports are in Components` };
  // The start dragged: the reader moves its input; the end dragged: the writer its output.
  const reading = end === 'source';
  const mover = reading ? link.to : link.from;
  if (onto === (reading ? link.from : link.to) || onto === mover) return null;
  const component = resolve(g, ports, ps, mover);
  if (!component) return { why: `${mover} is not a CROM component that takes rules: it is not rewired from here` };
  const carried = topicsOf(g, link);
  const candidates = topicsAt(g, ports, ps, onto, reading);
  for (const port of component.ports.filter((p) => p.kind === (reading ? 'in' : 'out') && carried.includes(p.current))) {
    const choices = candidates.filter((t) => t !== port.current && typeOf(top, ports, t, g) === port.rosType);
    if (choices.length > 0) {
      return { component, port, choices, mover, onto, from: reading ? onto : link.from, to: reading ? link.to : onto };
    }
  }
  const port = component.ports.find((p) => p.kind === (reading ? 'in' : 'out') && carried.includes(p.current));
  if (!port) return { why: `${mover} has no ${reading ? 'input' : 'output'} on ${carried.join(', ')} that can be pointed elsewhere` };
  return { why: `${onto} ${reading ? 'writes' : 'reads'} no topic of type ${port.rosType}, which ${port.declared} of ${mover} carries` };
}
