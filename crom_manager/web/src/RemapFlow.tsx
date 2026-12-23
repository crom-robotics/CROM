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

// A change of where a port points, in four steps (D-149): prepared, checked by CROM,
// confirmed and applied, and verified by looking at the ports again. Used by the ports of
// a component and by a connection dragged in the graph.

import { useState } from 'react';
import type { RemoteChange, RemoteComponent, RemotePort, TopAnswer } from './live';
import { address, change, compatible, effects, fetchPorts, Refused, takesTopics } from './rewire';

/** How long a change is looked for in the ports before it is said not seen. */
export const VERIFY_MS = 5000;
export const VERIFY_EVERY_MS = 300;

type Phase = 'edit' | 'checking' | 'checked' | 'confirm' | 'applying' | 'verifying' | 'verified' | 'unseen' | 'refused';

const why = (e: unknown) => (e instanceof Refused ? e.message : String(e));
const sleep = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));

/** The same component in another look at the ports: its machine, its name, its process. */
export const same = (a: RemoteComponent, b: RemoteComponent) => a.machine === b.machine && a.node === b.node && a.pid === b.pid;

/** Looks at the ports again until `holds` says the change is there, or the time is over. */
export async function verify(component: RemoteComponent, holds: (c: RemoteComponent) => boolean, ms: number): Promise<boolean> {
  const end = Date.now() + ms;
  for (;;) {
    try {
      const c = (await fetchPorts()).components.find((x) => same(x, component));
      if (c && holds(c)) return true;
    } catch {
      // Looked at again below.
    }
    if (Date.now() >= end) return false;
    await sleep(Math.min(VERIFY_EVERY_MS, ms));
  }
}

export interface RemapFlowProps {
  component: RemoteComponent;
  port: RemotePort;
  top: TopAnswer | null;
  /** Where it would go first; with `choices`, one of them. */
  target?: string;
  /** Only these (a connection dragged in the graph); otherwise any name, topics offered. */
  choices?: string[];
  verifyMs?: number;
  onClose: () => void;
  /** Once applied and looked for (verified or not). */
  onDone?: (verified: boolean, target: string) => void;
}

export function RemapFlow({ component, port, top, target: first = '', choices, verifyMs = VERIFY_MS, onClose, onDone }: RemapFlowProps) {
  const [target, setTarget] = useState(first);
  const [wait, setWait] = useState(port.kind === 'in');
  const [waitS, setWaitS] = useState(2);
  const [phase, setPhase] = useState<Phase>('edit');
  const [would, setWould] = useState<RemoteChange | null>(null);
  const [message, setMessage] = useState('');
  const busy = phase === 'checking' || phase === 'applying' || phase === 'verifying';
  const listId = `targets-${port.declared}`;
  const edited = (f: () => void) => {
    f();
    setPhase('edit');
    setWould(null);
    setMessage('');
  };
  const body = () => ({
    node: address(component),
    rules: { [port.declared]: target },
    when_ready_s: port.kind === 'in' && wait ? waitS : undefined,
  });
  const check = async () => {
    setPhase('checking');
    try {
      const r = await change('check', body());
      setWould(r.rules[0] ?? null);
      setPhase('checked');
    } catch (e) {
      setMessage(why(e));
      setPhase('refused');
    }
  };
  const apply = async () => {
    setPhase('applying');
    try {
      await change('apply', { ...body(), timeout_s: wait && port.kind === 'in' ? waitS + 5 : 5 });
    } catch (e) {
      setMessage(why(e));
      setPhase('refused');
      return;
    }
    setPhase('verifying');
    const seen = await verify(component, (k) => k.ports.some((p) => p.declared === port.declared && p.current === target), verifyMs);
    setPhase(seen ? 'verified' : 'unseen');
    onDone?.(seen, target);
  };
  return (
    <div className="change" aria-label={`Point ${port.declared} elsewhere`}>
      <div className="change-row">
        <label>
          To
          {choices ? (
            <select value={target} disabled={busy || phase === 'confirm'} onChange={(e) => edited(() => setTarget(e.target.value))}>
              {choices.map((t) => (
                <option key={t} value={t}>
                  {t}
                </option>
              ))}
            </select>
          ) : (
            <input
              list={listId}
              value={target}
              disabled={busy || phase === 'confirm'}
              placeholder={takesTopics(port) ? 'a topic of the same type' : `a ${port.kind.replace('_', ' ')} name`}
              onChange={(e) => edited(() => setTarget(e.target.value.trim()))}
            />
          )}
        </label>
        {!choices && (
          <datalist id={listId}>
            {compatible(top, port).map((t) => (
              <option key={t} value={t} />
            ))}
          </datalist>
        )}
        {port.kind === 'in' && (
          <label className="inline">
            <input type="checkbox" checked={wait} disabled={busy} onChange={(e) => edited(() => setWait(e.target.checked))} />
            Wait until it has data, at most
            <input
              type="number"
              min={0.1}
              max={60}
              step={0.5}
              value={waitS}
              disabled={busy || !wait}
              aria-label="Seconds to wait for data"
              onChange={(e) => edited(() => setWaitS(Number(e.target.value)))}
            />
            s
          </label>
        )}
      </div>
      {phase === 'refused' && (
        <p className="bad" role="alert">
          Refused: {message}
        </p>
      )}
      {(phase === 'checked' || phase === 'confirm') && would && (
        <div className="checked">
          <p>
            CROM checked it: {port.declared} would point to <strong>{would.now}</strong> (now {would.before}).
          </p>
          <ul className="small">
            {effects(top, port, target).map((e) => (
              <li key={e}>{e}</li>
            ))}
          </ul>
        </div>
      )}
      {phase === 'confirm' && (
        <div className="confirm" role="alertdialog" aria-label="Confirm the change">
          <p>
            Point {port.declared} of {component.node} on {component.machine} to {target}? It changes the running system, between two cycles of the
            component. It is not saved in crom.system.yaml: a restart takes it back.
          </p>
          <button type="button" className="primary" onClick={() => void apply()}>
            Apply
          </button>
          <button type="button" onClick={() => setPhase('checked')}>
            Cancel
          </button>
        </div>
      )}
      {phase === 'applying' && <p role="status">Asking the component…</p>}
      {phase === 'verifying' && <p role="status">Done by CROM; looking at the ports to see it…</p>}
      {phase === 'verified' && (
        <p className="ok" role="status">
          Verified: {port.declared} points to {target}.
        </p>
      )}
      {phase === 'unseen' && (
        <p className="warning" role="status">
          CROM said it was done, but the ports do not show it yet: look again.
        </p>
      )}
      <div className="change-row">
        {(phase === 'edit' || phase === 'refused') && (
          <button type="button" disabled={!target || target === port.current} onClick={() => void check()}>
            Check
          </button>
        )}
        {phase === 'checked' && (
          <button type="button" className="primary" onClick={() => setPhase('confirm')}>
            Apply…
          </button>
        )}
        <button type="button" disabled={busy} onClick={onClose}>
          {phase === 'verified' || phase === 'unseen' ? 'Close' : 'Cancel'}
        </button>
      </div>
    </div>
  );
}
