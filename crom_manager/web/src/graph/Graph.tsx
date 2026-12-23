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
import type { Edge, Node } from '@xyflow/react';
import { useMemo, useState } from 'react';
import type { MapBox, MapLink, Sample } from '../live';
import { Source } from '../parts';
import { graphOf } from '../system';
import type { Theme } from '../theme';
import { hz } from '../units';
import { componentsLink } from '../view';
import { BoxNode, HEALTH, KIND } from './BoxNode';
import type { BoxData, LinkData, Position } from './model';
import { layout, linkId, structure, toFlow } from './model';

const NODE_TYPES = { box: BoxNode };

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

function Map({ sample, theme }: { sample: Sample | null; theme: Theme }) {
  const g = graphOf(sample);
  const [text, setText] = useState('');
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
  const flow = useMemo(() => (g ? toFlow(g, at, chosenId, text) : { nodes: [], edges: [] }), [g, at, chosenId, text]);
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
      <div className="filters">
        <input type="search" placeholder="Look for a name" aria-label="Look for a name" value={text} onChange={(e) => setText(e.target.value)} />
        <Legend />
      </div>
      {g === null ? (
        <p className="unknown">Not known yet.</p>
      ) : g.boxes.length === 0 ? (
        <p>Nothing to draw: no component, and nothing connected.</p>
      ) : (
        <div className="split">
          <div className="canvas">
            <ReactFlow<Node<BoxData>, Edge<LinkData>>
              nodes={flow.nodes}
              edges={flow.edges}
              nodeTypes={NODE_TYPES}
              forceColorMode={theme}
              fitView
              minZoom={0.1}
              nodesConnectable={false}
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
          </div>
          {chosen && <Inspector chosen={chosen} onClose={() => setChosenId(null)} />}
        </div>
      )}
    </>
  );
}

export function Graph({ sample, theme }: { sample: Sample | null; theme: Theme }) {
  return (
    <section aria-labelledby="graph-title" className="graph-view">
      <h1 id="graph-title">Graph</h1>
      <ReactFlowProvider>
        <Map sample={sample} theme={theme} />
      </ReactFlowProvider>
    </section>
  );
}
