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

// The life cycle and the parameters of a component, in its inspector: seen, and changed after
// a confirmation. CROM judges each change; what it answered is said.

import { useState } from 'react';
import type { PsNode } from './live';
import type { ParamDescribeAnswer, ParamDescribed, TransitionName } from './manage';
import { ask, transitionsFrom, useRead, why } from './manage';
import { Known, State } from './parts';

type Step = { phase: 'idle' } | { phase: 'confirm' | 'busy'; what: string } | { phase: 'done' | 'refused'; text: string };

const WORDS: Record<TransitionName, string> = {
  configure: 'Configure',
  activate: 'Activate',
  deactivate: 'Deactivate',
  cleanup: 'Clean up',
  shutdown: 'Shut down',
};

/** The life cycle of a component that drives one: its state, and the transitions from it. */
export function LifeCycle({ node }: { node: PsNode }) {
  const [step, setStep] = useState<Step>({ phase: 'idle' });
  const state = node.cycle?.lifecycle ?? null;
  // A named cycle (a step of an activity or a chain) follows the life of its component: it is not taken through one alone.
  if (!node.cycle || node.node.includes(':') || node.where === 'ros2') {
    return <p className="small">{node.where === 'ros2' ? 'A ROS 2 node: its life cycle is not changed from here.' : 'It has no life cycle of its own here.'}</p>;
  }
  const go = async (t: TransitionName) => {
    setStep({ phase: 'busy', what: t });
    try {
      await ask('/api/v1/lifecycle/transition', { node: node.node, transition: t });
      setStep({ phase: 'done', text: `${WORDS[t]}: done. The state shown changes with the next look.` });
    } catch (e) {
      setStep({ phase: 'refused', text: `${WORDS[t]}: refused: ${why(e)}` });
    }
  };
  return (
    <div className="lifecycle">
      <p>
        State: {state ? <State state={state} /> : <Known value={null} />}
      </p>
      {step.phase !== 'confirm' && step.phase !== 'busy' && (
        <div className="buttons">
          {transitionsFrom(state).map((t) => (
            <button key={t} type="button" onClick={() => setStep({ phase: 'confirm', what: t })}>
              {WORDS[t]}…
            </button>
          ))}
        </div>
      )}
      {step.phase === 'confirm' && (
        <div className="confirm" role="alertdialog" aria-label="Confirm the transition">
          <p>
            {WORDS[step.what as TransitionName]} {node.node}? {step.what === 'shutdown' ? 'It will not run again until it is started again.' : ''}
          </p>
          <button type="button" className="primary" onClick={() => void go(step.what as TransitionName)}>
            {WORDS[step.what as TransitionName]}
          </button>
          <button type="button" onClick={() => setStep({ phase: 'idle' })}>
            Cancel
          </button>
        </div>
      )}
      {step.phase === 'busy' && <p role="status">Asking {node.node}…</p>}
      {step.phase === 'done' && <p className="ok" role="status">{step.text}</p>}
      {step.phase === 'refused' && <p className="bad" role="alert">{step.text}</p>}
    </div>
  );
}

function limits(p: ParamDescribed): string {
  const parts: string[] = [];
  if (p.range) parts.push(`${p.range[0]} to ${p.range[1]}`);
  if (p.read_only) parts.push('read only');
  return parts.join(', ');
}

function Row({ node, p, editing, onEdit, onDone }: { node: string; p: ParamDescribed; editing: boolean; onEdit: (on: boolean) => void; onDone: () => void }) {
  const [text, setText] = useState(p.value ?? '');
  const [step, setStep] = useState<Step>({ phase: 'idle' });
  const set = async () => {
    setStep({ phase: 'busy', what: text });
    try {
      await ask('/api/v1/params/set', { node, values: { [p.name]: { type: p.type, value: text } } });
      setStep({ phase: 'done', text: `${p.name} = ${text}: done` });
      onEdit(false);
      onDone();
    } catch (e) {
      setStep({ phase: 'refused', text: `Refused: ${why(e)}` });
    }
  };
  return (
    <tr>
      <td>
        <code>{p.name}</code>
        {p.description && <div className="small">{p.description}</div>}
      </td>
      <td>{p.type}</td>
      <td>
        {!editing && <Known value={p.value} />}
        {editing && (
          <form
            className="param-edit"
            onSubmit={(e) => {
              e.preventDefault();
              setStep({ phase: 'confirm', what: text });
            }}
          >
            <input aria-label={`New value of ${p.name}`} value={text} onChange={(e) => setText(e.target.value)} autoFocus />
            {step.phase !== 'confirm' && (
              <>
                <button type="submit">Set…</button>
                <button type="button" onClick={() => onEdit(false)}>
                  Cancel
                </button>
              </>
            )}
          </form>
        )}
        {step.phase === 'confirm' && (
          <div className="confirm" role="alertdialog" aria-label={`Confirm ${p.name}`}>
            <p>
              Give {node} {p.name} = {text}? It judges the value as any other given to it.
            </p>
            <button type="button" className="primary" onClick={() => void set()}>
              Set
            </button>
            <button type="button" onClick={() => setStep({ phase: 'idle' })}>
              Back
            </button>
          </div>
        )}
        {step.phase === 'busy' && <p role="status">Asking {node}…</p>}
        {step.phase === 'done' && <p className="ok small" role="status">{step.text}</p>}
        {step.phase === 'refused' && <p className="bad small" role="alert">{step.text}</p>}
      </td>
      <td className="small">{limits(p)}</td>
      <td>
        {!editing && !p.read_only && (
          <button
            type="button"
            className="link small-button"
            onClick={() => {
              setText(p.value ?? '');
              setStep({ phase: 'idle' });
              onEdit(true);
            }}
          >
            Change
          </button>
        )}
      </td>
    </tr>
  );
}

/** Every parameter of a component, as it says them, and one changed at a time. */
export function Parameters({ node }: { node: PsNode }) {
  const [editing, setEditing] = useState<string | null>(null);
  const local = node.where !== 'ros2' && !node.node.includes(':');
  // Read once and when asked: a value being written is not replaced under the hand.
  const { value, error, again } = useRead<ParamDescribeAnswer>(local ? `/api/v1/params?node=${encodeURIComponent(node.node)}` : null, 0);
  if (!local) return <p className="small">Its parameters are those of its component.</p>;
  if (error) return <p className="small">No parameters seen: {error}</p>;
  if (!value) return <p className="unknown">Asking for its parameters…</p>;
  if (!Array.isArray(value.parameters)) return <p className="bad">Its parameters came in an answer not understood.</p>;
  if (value.parameters.length === 0) return <p className="small">It has no parameters.</p>;
  return (
    <div className="parameters">
      <table>
        <thead>
          <tr>
            <th>Name</th>
            <th>Type</th>
            <th>Value</th>
            <th>Limits</th>
            <th />
          </tr>
        </thead>
        <tbody>
          {value.parameters.map((p) => (
            <Row
              key={p.name}
              node={node.node}
              p={p}
              editing={editing === p.name}
              onEdit={(on) => setEditing(on ? p.name : null)}
              onDone={again}
            />
          ))}
        </tbody>
      </table>
      <button type="button" className="link small-button" onClick={again}>
        Read again
      </button>
      <p className="small">Changes made here last while the component runs: they are not saved in crom.system.yaml.</p>
    </div>
  );
}
