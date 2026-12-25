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

// Graph: the system as crom graph sees it, with CROM components, ROS 2 nodes and other
// machines; the health of each box and link is the core's (D-149).

import '@xyflow/react/dist/style.css';
import { Background, Controls, MiniMap, ReactFlow, ReactFlowProvider } from '@xyflow/react';
import type { Connection, Edge, Node } from '@xyflow/react';
import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type { MapBox, MapLink, RemoteComponent, Sample, TopAnswer } from '../live';
import { useEvidence } from '../live';
import { Source, staleClass } from '../parts';
import { RemapFlow } from '../RemapFlow';
import { fetchPorts, Refused } from '../rewire';
import { graphOf, psOf } from '../system';
import type { Theme } from '../theme';
import { hz } from '../units';
import { componentsLink } from '../view';
import { BoxNode, HEALTH, KIND } from './BoxNode';
import { FlowEdge } from './FlowEdge';
import type { BoxData, LinkData, Position } from './model';
import { layout, linkId, structure, toFlow } from './model';
import type { Proposal } from './rewire';
import { dragged, plan } from './rewire';

const NODE_TYPES = { box: BoxNode };
const EDGE_TYPES = { flow: FlowEdge };

const LINK_KIND: Record<string, string> = { topic: 'topic', service: 'service', action: 'action' };

type Chosen = { box: MapBox } | { link: MapLink } | null;

/** Where a box of a CROM component is in crom ps: `local`, or `crom@host` with its name. */
export function placeOf(box: MapBox): { where: string; node: string } | null {
  if (box.kind === 'component') return { where: 'local', node: box.id };
  if (box.kind !== 'crom') return null;
  const m = /^(.*) \[(crom@[^\]]+)\]$/.exec(box.id);
  return m ? { where: m[2] as string, node: m[1] as string } : null;
}

function Inspector({ chosen, onClose }: { chosen: Exclude<Chosen, null>; onClose: () => void }) {
  const title = 'box' in chosen ? chosen.box.lines[0] ?? chosen.box.id : chosen.link.name;
  const health = 'box' in chosen ? chosen.box.health : chosen.link.health;
  const detail = 'box' in chosen ? chosen.box.detail : chosen.link.detail;
  return (
    <aside className="card inspector graph-inspector" aria-label={`Details of ${title}`}>
      <div className="inspector-head">
        <h2>{title}</h2>
        <button type="button" className="close" onClick={onClose} aria-label="Close the details">
          ×
        </button>
      </div>
      <p>
        <span className={`health ${health}`}>{HEALTH[health] ?? health}</span>
        {'box' in chosen ? (
          KIND[chosen.box.kind] && <span className="tag">{KIND[chosen.box.kind]}</span>
        ) : (
          <>
            <span className="tag">{LINK_KIND[chosen.link.kind]}</span>
            <span className="small">
              {' '}
              {chosen.link.from} → {chosen.link.to}
            </span>
          </>
        )}
      </p>
      {'link' in chosen && (
        <p className="small">
          {chosen.link.rate === null ? 'Rate: not known (one look)' : `Rate: ${hz(chosen.link.rate)}`}
          {chosen.link.kind !== 'topic' && chosen.link.back_rate !== null && `, back: ${hz(chosen.link.back_rate)}`}
        </p>
      )}
      <pre className="detail">{detail.join('\n')}</pre>
      {'box' in chosen && placeOf(chosen.box) && (
        <p>
          <a href={componentsLink(placeOf(chosen.box)!.where, placeOf(chosen.box)!.node)}>Its ports, and pointing them elsewhere →</a>
        </p>
      )}
    </aside>
  );
}

function Legend() {
  return (
    <div className="legend" aria-label="Legend">
      {Object.entries(HEALTH).map(([h, words]) => (
        <span key={h} className={`health ${h}`}>
          {words}
        </span>
      ))}
      <span className="legend-line topic">topic</span>
      <span className="legend-line service">service</span>
      <span className="legend-line action">action</span>
    </div>
  );
}

/** What dragging a connection proposes, and the four steps to make it. */
function Rewiring({ proposal, top, onClose, verifyMs }: { proposal: Proposal; top: TopAnswer | null; onClose: () => void; verifyMs?: number }) {
  const { component, port, mover, onto } = proposal;
  const reading = port.kind === 'in';
  return (
    <aside className="card inspector graph-inspector" aria-label="Rewire">
      <div className="inspector-head">
        <h2>Rewire {mover}</h2>
        <button type="button" className="close" onClick={onClose} aria-label="Close the rewiring">
          ×
        </button>
      </div>
      <p>
        {reading
          ? `Its input ${port.declared} would read, instead of ${port.current}, a topic ${onto} writes.`
          : `Its output ${port.declared} would write, instead of to ${port.current}, to a topic ${onto} reads.`}{' '}
        <span className="small">Type {port.rosType}.</span>
      </p>
      <RemapFlow
        key={`${mover} ${port.declared} ${onto}`}
        component={component}
        port={port}
        top={top}
        choices={proposal.choices}
        target={proposal.choices[0]}
        verifyMs={verifyMs}
        onClose={onClose}
      />
    </aside>
  );
}

/** What Graph is given besides its map. */
interface Shown {
  ps: Sample | null;
  top: TopAnswer | null;
  verifyMs?: number;
  /** Paused: the picture stays, and nothing runs along the links. */
  paused: boolean;
  onPause: () => void;
  /** With the topics and services every node has (`a` in the terminal). */
  all: boolean;
  onAll: () => void;
}

/** The keys of the map, as `crom graph` has them in the terminal. */
export const KEYS = 'Tab/Shift-Tab: choose a box or a link   /: look for a name   a: all topics   p: pause   r: rewire   Esc: close';

function Map({ sample, theme, ps, top, verifyMs, paused, onPause, all, onAll }: { sample: Sample | null; theme: Theme } & Shown) {
  const g = graphOf(sample);
  const current = useEvidence(sample) === 'current';
  const search = useRef<HTMLInputElement>(null);
  const [text, setText] = useState('');
  // Rewire mode: the ends of connections can be dragged; nothing changes until confirmed.
  const [rewire, setRewire] = useState(false);
  const [ports, setPorts] = useState<RemoteComponent[] | null>(null);
  const [proposal, setProposal] = useState<Proposal | null>(null);
  const [notice, setNotice] = useState<string | null>(null);
  // The connection being dragged: drawn faint while the new one follows the pointer.
  const [dragging, setDragging] = useState<string | null>(null);
  const loadPorts = useCallback(async () => {
    try {
      setPorts((await fetchPorts()).components);
    } catch (e) {
      setPorts(null);
      setNotice(`The ports are not known: ${e instanceof Refused ? e.message : String(e)}`);
    }
  }, []);
  useEffect(() => {
    if (rewire) void loadPorts();
    else {
      setProposal(null);
      setNotice(null);
    }
  }, [rewire, loadPorts]);
  const dropped = (old: Edge<LinkData>, to: Connection) => {
    const link = old.data?.link;
    if (!g || !link || !ports) return;
    const moved = dragged(old, to);
    if (!moved) return;
    const p = plan(g, ports, psOf(ps), top, link, moved.end, moved.onto);
    if (p === null) return;
    if ('why' in p) {
      setNotice(p.why);
      return;
    }
    setNotice(null);
    setChosenId(null);
    setProposal(p);
  };
  const [chosenId, setChosenId] = useState<string | null>(null);
  const [moved, setMoved] = useState<Record<string, Position>>({});
  const shape = g ? structure(g) : '';
  // Laid out again only when boxes or links come or go: what moves is what changed.
  const placed = useMemo(() => (g ? layout(g) : new globalThis.Map<string, Position>()), [shape]);
  const at = useMemo(() => {
    const all = new globalThis.Map(placed);
    for (const [id, p] of Object.entries(moved)) if (all.has(id)) all.set(id, p);
    return all;
  }, [placed, moved]);
  const shown = proposal ? { from: proposal.from, to: proposal.to } : null;
  const drawn = useMemo(
    () => (g ? toFlow(g, at, chosenId, text, rewire, shown, !paused) : { nodes: [], edges: [] }),
    [g, at, chosenId, text, rewire, shown?.from, shown?.to, paused],
  );
  const flow = dragging
    ? { ...drawn, edges: drawn.edges.map((e) => (e.id === dragging ? { ...e, className: `${e.className} dragged` } : e)) }
    : drawn;
  // Boxes, then links, as drawn: what Tab goes through.
  const order = [...flow.nodes.map((n) => n.id), ...flow.edges.filter((e) => e.data?.link).map((e) => e.id)];
  const keys = (e: { key: string; shiftKey: boolean; preventDefault: () => void; target: unknown }) => {
    if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement) return;
    if (e.key === 'Tab' && order.length > 0) {
      e.preventDefault();
      const at = chosenId === null ? -1 : order.indexOf(chosenId);
      const next = e.shiftKey ? (at <= 0 ? order.length - 1 : at - 1) : (at + 1) % order.length;
      setChosenId(order[next] as string);
    } else if (e.key === 'Escape') setChosenId(null);
    else if (e.key === '/') {
      e.preventDefault();
      search.current?.focus();
    } else if (e.key === 'a') onAll();
    else if (e.key === 'p') onPause();
    else if (e.key === 'r') setRewire(!rewire);
  };
  const chosen: Chosen = !g || chosenId === null
    ? null
    : (() => {
        const box = g.boxes.find((b) => b.id === chosenId);
        if (box) return { box };
        const link = g.links.find((l) => linkId(l) === chosenId);
        return link ? { link } : null;
      })();
  return (
    <>
      <p className="sources">
        <Source sample={sample} label="crom graph" />
        {g && !g.daemon && ' · cromd is not running: only this machine is seen'}
        {g?.unreached && ` · ${g.unreached}`}
      </p>
      {(g?.silent ?? []).map((m) => (
        <p key={m.host} className="warning">
          {m.host} told nothing{m.gone_for === null ? '' : ` for ${Math.round(m.gone_for)} s`}: {m.why}. What it said last is shown grey.
        </p>
      ))}
      <div className="filters">
        <input ref={search} type="search" placeholder="Look for a name" aria-label="Look for a name" value={text} onChange={(e) => setText(e.target.value)} />
        <button type="button" className={`pause${all ? ' on' : ''}`} aria-pressed={all} onClick={onAll}>
          All topics
        </button>
        <button type="button" className={`pause${rewire ? ' on' : ''}`} aria-pressed={rewire} onClick={() => setRewire(!rewire)}>
          Rewire
        </button>
        <Legend />
      </div>
      {rewire && (
        <p className="paused" role="note">
          Rewire: take the orange circle at the start of a line and drop it on another box that writes (the reader reads what that box
          writes), or the one at its end on another box that reads (the writer writes where that box reads). Nothing changes until CROM
          checks it and you confirm.
        </p>
      )}
      {notice && (
        <p className="warning" role="alert">
          {notice}
        </p>
      )}
      {g === null ? (
        <p className="unknown">Not known yet.</p>
      ) : g.boxes.length === 0 ? (
        <p>Nothing to draw: no component, and nothing connected.</p>
      ) : (
        <div className={`split${staleClass(current)}`}>
          <div className={`canvas${rewire ? ' rewiring' : ''}`} tabIndex={0} aria-label="The map" aria-keyshortcuts="Tab Shift+Tab / a p r Escape" onKeyDown={keys}>
            <ReactFlow<Node<BoxData>, Edge<LinkData>>
              nodes={flow.nodes}
              edges={flow.edges}
              nodeTypes={NODE_TYPES}
              edgeTypes={EDGE_TYPES}
              forceColorMode={theme}
              fitView
              minZoom={0.1}
              // React Flow draws the line being dragged only where nodes are connectable.
              nodesConnectable={rewire}
              edgesReconnectable={rewire}
              onReconnectStart={(_, e) => setDragging(e.id)}
              onReconnectEnd={() => setDragging(null)}
              onConnect={() => setNotice('To rewire, drag the orange circle at an end of a line, not a point of a box')}
              onReconnect={dropped}
              // The ends are big enough to take, and a drop near a box takes any of its points.
              reconnectRadius={16}
              connectionRadius={24}
              connectionMode={'loose' as never}
              elementsSelectable
              onNodeClick={(_, n) => setChosenId(n.id)}
              onEdgeClick={(_, e) => setChosenId(e.id)}
              onPaneClick={() => setChosenId(null)}
              onNodeDragStop={(_, n) => setMoved((m) => ({ ...m, [n.id]: n.position }))}
              proOptions={{ hideAttribution: true }}
            >
              <Background />
              <MiniMap pannable zoomable />
              <Controls showInteractive={false} />
            </ReactFlow>
            <p className="keys small">{KEYS}</p>
          </div>
          {proposal ? (
            <Rewiring
              proposal={proposal}
              top={top}
              verifyMs={verifyMs}
              onClose={() => {
                setProposal(null);
                void loadPorts();
              }}
            />
          ) : (
            chosen && <Inspector chosen={chosen} onClose={() => setChosenId(null)} />
          )}
        </div>
      )}
    </>
  );
}

export function Graph({
  sample,
  theme,
  ps = null,
  top = null,
  verifyMs,
  paused = false,
  onPause = () => undefined,
  all = false,
  onAll = () => undefined,
}: {
  sample: Sample | null;
  theme: Theme;
} & Partial<Shown>) {
  return (
    <section aria-labelledby="graph-title" className="graph-view">
      <h1 id="graph-title">Graph</h1>
      <ReactFlowProvider>
        <Map sample={sample} theme={theme} ps={ps} top={top} verifyMs={verifyMs} paused={paused} onPause={onPause} all={all} onAll={onAll} />
      </ReactFlowProvider>
    </section>
  );
}
