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

// The ports of a component, and changing where they point, in four steps (D-149):
// prepared, checked by CROM, confirmed and applied, and verified by looking again.

import { useCallback, useEffect, useState } from 'react';
import type { PsNode, RemoteChange, RemoteComponent, RemotePort, TopAnswer } from './live';
import { address, change, compatible, componentOf, effects, fetchPorts, Refused, takesTopics } from './rewire';

/** How long a change is looked for in the ports before it is said not seen. */
export const VERIFY_MS = 5000;
export const VERIFY_EVERY_MS = 300;

type Phase = 'edit' | 'checking' | 'checked' | 'confirm' | 'applying' | 'verifying' | 'verified' | 'unseen' | 'refused';

interface Change {
  port: RemotePort;
  target: string;
  wait: boolean;
  waitS: number;
  phase: Phase;
  would: RemoteChange[];
  message: string;
}

const why = (e: unknown) => (e instanceof Refused ? e.message : String(e));
const sleep = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));

// Looks at the ports again until `holds` says the change is there, or the time is over.
async function verify(node: PsNode, holds: (c: RemoteComponent) => boolean, ms: number): Promise<boolean> {
  const end = Date.now() + ms;
  for (;;) {
    try {
      const c = componentOf((await fetchPorts()).components, node);
      if (c && holds(c)) return true;
    } catch {
      // Looked at again below.
    }
    if (Date.now() >= end) return false;
    await sleep(Math.min(VERIFY_EVERY_MS, ms));
  }
}

function Editor({ node, component, top, c, set, done, verifyMs }: {
  verifyMs: number;
  node: PsNode;
  component: RemoteComponent;
  top: TopAnswer | null;
  c: Change;
  set: (c: Change | null) => void;
  done: () => void;
}) {
  const port = c.port;
  const rules = { [port.declared]: c.target };
  const body = () => ({ node: address(component), rules, when_ready_s: port.kind === 'in' && c.wait ? c.waitS : undefined });
  const busy = c.phase === 'checking' || c.phase === 'applying' || c.phase === 'verifying';
  const listId = `targets-${port.declared}`;
  const check = async () => {
    set({ ...c, phase: 'checking', message: '' });
    try {
      const r = await change('check', body());
      set({ ...c, phase: 'checked', would: r.rules, message: '' });
    } catch (e) {
      set({ ...c, phase: 'refused', message: why(e) });
    }
  };
  const apply = async () => {
    set({ ...c, phase: 'applying', message: '' });
    try {
      await change('apply', { ...body(), timeout_s: c.wait ? c.waitS + 5 : 5 });
    } catch (e) {
      set({ ...c, phase: 'refused', message: why(e) });
      return;
    }
    set({ ...c, phase: 'verifying', message: '' });
    const seen = await verify(node, (k) => k.ports.some((p) => p.declared === port.declared && p.current === c.target), verifyMs);
    set({ ...c, phase: seen ? 'verified' : 'unseen', message: '' });
    done();
  };
  const would = c.would[0];
  return (
    <div className="change" aria-label={`Point ${port.declared} elsewhere`}>
      <div className="change-row">
        <label>
          To
          <input
            list={listId}
            value={c.target}
            disabled={busy || c.phase === 'confirm'}
            placeholder={takesTopics(port) ? 'a topic of the same type' : `a ${port.kind.replace('_', ' ')} name`}
            onChange={(e) => set({ ...c, target: e.target.value.trim(), phase: 'edit', would: [], message: '' })}
          />
        </label>
        <datalist id={listId}>
          {compatible(top, port).map((t) => (
            <option key={t} value={t} />
          ))}
        </datalist>
        {port.kind === 'in' && (
          <label className="inline">
            <input type="checkbox" checked={c.wait} disabled={busy} onChange={(e) => set({ ...c, wait: e.target.checked, phase: 'edit' })} />
            Wait until it has data, at most
            <input
              type="number"
              min={0.1}
              max={60}
              step={0.5}
              value={c.waitS}
              disabled={busy || !c.wait}
              aria-label="Seconds to wait for data"
              onChange={(e) => set({ ...c, waitS: Number(e.target.value), phase: 'edit' })}
            />
            s
          </label>
        )}
      </div>
      {c.phase === 'refused' && (
        <p className="bad" role="alert">
          Refused: {c.message}
        </p>
      )}
      {(c.phase === 'checked' || c.phase === 'confirm') && would && (
        <div className="checked">
          <p>
            CROM checked it: {port.declared} would point to <strong>{would.now}</strong> (now {would.before}).
          </p>
          <ul className="small">
            {effects(top, port, c.target).map((e) => (
              <li key={e}>{e}</li>
            ))}
          </ul>
        </div>
      )}
      {c.phase === 'confirm' && (
        <div className="confirm" role="alertdialog" aria-label="Confirm the change">
          <p>
            Point {port.declared} of {component.node} on {component.machine} to {c.target}? It changes the running system, between two cycles of
            the component. It is not saved in crom.system.yaml: a restart takes it back.
          </p>
          <button type="button" className="primary" onClick={() => void apply()}>
            Apply
          </button>
          <button type="button" onClick={() => set({ ...c, phase: 'checked' })}>
            Cancel
          </button>
        </div>
      )}
      {c.phase === 'applying' && <p role="status">Asking the component…</p>}
      {c.phase === 'verifying' && <p role="status">Done by CROM; looking at the ports to see it…</p>}
      {c.phase === 'verified' && (
        <p className="ok" role="status">
          Verified: {port.declared} points to {c.target}.
        </p>
      )}
      {c.phase === 'unseen' && (
        <p className="warning" role="status">
          CROM said it was done, but the ports do not show it yet: look again.
        </p>
      )}
      <div className="change-row">
        {(c.phase === 'edit' || c.phase === 'refused') && (
          <button type="button" disabled={!c.target || c.target === port.current} onClick={() => void check()}>
            Check
          </button>
        )}
        {c.phase === 'checked' && (
          <button type="button" className="primary" onClick={() => set({ ...c, phase: 'confirm' })}>
            Apply…
          </button>
        )}
        <button type="button" disabled={busy} onClick={() => set(null)}>
          {c.phase === 'verified' || c.phase === 'unseen' ? 'Close' : 'Cancel'}
        </button>
      </div>
    </div>
  );
}

export function Ports({ node, top, verifyMs = VERIFY_MS }: { node: PsNode; top: TopAnswer | null; verifyMs?: number }) {
  const [component, setComponent] = useState<RemoteComponent | null | undefined>(undefined);
  const [error, setError] = useState<string | null>(null);
  const [edit, setEdit] = useState<Change | null>(null);
  const [reset, setReset] = useState<'idle' | 'confirm' | 'busy' | 'verified' | 'unseen' | string>('idle');
  const load = useCallback(async () => {
    try {
      setComponent(componentOf((await fetchPorts()).components, node));
      setError(null);
    } catch (e) {
      setError(why(e));
    }
  }, [node]);
  useEffect(() => {
    setEdit(null);
    setReset('idle');
    void load();
  }, [load]);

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
    const seen = await verify(node, (k) => k.ports.every((p) => p.current === p.declared), verifyMs);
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
            {(!edit || edit.port.declared !== p.declared) && (
              <button
                type="button"
                className="link small-button"
                disabled={edit !== null}
                onClick={() => setEdit({ port: p, target: '', wait: p.kind === 'in', waitS: 2, phase: 'edit', would: [], message: '' })}
              >
                Point elsewhere
              </button>
            )}
            {edit && edit.port.declared === p.declared && (
              <Editor node={node} component={component} top={top} c={edit} set={setEdit} done={() => void load()} verifyMs={verifyMs} />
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
