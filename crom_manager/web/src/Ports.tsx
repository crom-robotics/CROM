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

// The ports of a component, and pointing one elsewhere (RemapFlow) or all of them back.

import { useCallback, useEffect, useRef, useState } from 'react';
import type { PsNode, RemoteComponent, TopAnswer } from './live';
import { RemapFlow, verify, VERIFY_MS } from './RemapFlow';
import { address, change, componentOf, fetchPorts, Refused } from './rewire';

export { VERIFY_EVERY_MS, VERIFY_MS } from './RemapFlow';

const why = (e: unknown) => (e instanceof Refused ? e.message : String(e));

export function Ports({ node, top, verifyMs = VERIFY_MS }: { node: PsNode; top: TopAnswer | null; verifyMs?: number }) {
  const [component, setComponent] = useState<RemoteComponent | null | undefined>(undefined);
  const [error, setError] = useState<string | null>(null);
  const [editing, setEditing] = useState<string | null>(null);
  const [reset, setReset] = useState<'idle' | 'confirm' | 'busy' | 'verified' | 'unseen' | string>('idle');
  // Each look of ps brings a new object for the same component: what it is, not the object.
  const identity = `${node.where} ${node.node} ${node.pid}`;
  const current = useRef(node);
  current.current = node;
  const load = useCallback(async () => {
    try {
      setComponent(componentOf((await fetchPorts()).components, current.current));
      setError(null);
    } catch (e) {
      setError(why(e));
    }
  }, []);
  useEffect(() => {
    setEditing(null);
    setReset('idle');
    void load();
  }, [identity, load]);

  if (node.where === 'ros2') return <p className="small">A ROS 2 node: seen, not rewired from here.</p>;
  if (error) return <p className="bad">The ports are not known: {error}</p>;
  if (component === undefined) return <p className="unknown">Looking at its ports…</p>;
  if (component === null) return <p className="small">It takes no rules from outside (no ports CROM can point elsewhere).</p>;

  const moved = component.ports.some((p) => p.current !== p.declared);
  const doReset = async () => {
    setReset('busy');
    try {
      await change('reset', { node: address(component) });
    } catch (e) {
      setReset(`Refused: ${why(e)}`);
      return;
    }
    const seen = await verify(component, (k) => k.ports.every((p) => p.current === p.declared), verifyMs);
    setReset(seen ? 'verified' : 'unseen');
    void load();
  };
  return (
    <div className="ports">
      <ul className="port-list">
        {component.ports.map((p) => (
          <li key={p.declared}>
            <span className="tag">{p.kind}</span> {p.declared}
            {p.current !== p.declared && <span className="moved"> → {p.current}</span>}
            <span className="type"> {p.rosType}</span>
            {editing !== p.declared && (
              <button type="button" className="link small-button" disabled={editing !== null} onClick={() => setEditing(p.declared)}>
                Point elsewhere
              </button>
            )}
            {editing === p.declared && (
              <RemapFlow component={component} port={p} top={top} verifyMs={verifyMs} onClose={() => setEditing(null)} onDone={() => void load()} />
            )}
          </li>
        ))}
      </ul>
      {component.ports.length === 0 && <p className="small">No ports.</p>}
      {moved && reset === 'idle' && (
        <button type="button" onClick={() => setReset('confirm')}>
          Reset to declared…
        </button>
      )}
      {reset === 'confirm' && (
        <div className="confirm" role="alertdialog" aria-label="Confirm the reset">
          <p>Point every port of {component.node} back where it was declared?</p>
          <button type="button" className="primary" onClick={() => void doReset()}>
            Reset
          </button>
          <button type="button" onClick={() => setReset('idle')}>
            Cancel
          </button>
        </div>
      )}
      {reset === 'busy' && <p role="status">Putting them back…</p>}
      {reset === 'verified' && <p className="ok" role="status">Verified: every port where it was declared.</p>}
      {reset === 'unseen' && <p className="warning" role="status">CROM said it was done, but the ports do not show it yet.</p>}
      {reset.startsWith('Refused') && <p className="bad" role="alert">{reset}</p>}
      <p className="small">Changes made here last while the components run: they are not saved in crom.system.yaml.</p>
    </div>
  );
}
