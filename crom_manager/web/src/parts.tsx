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

// Pieces every view uses: a value that may not be known, a state with its word, where a look
// comes from and how much it says of now, and the confirmation every change goes through.

import type { ReactNode } from 'react';
import type { Sample } from './live';
import { useContext } from 'react';
import { evidenceOf, SeenContext, useWaiting } from './live';
import { stateTone } from './system';
import { duration, timeOfDay } from './units';

/** A value, or a dash that says it is not known (never a zero standing for nothing). */
export function Known<T>({ value, show }: { value: T | null | undefined; show?: (v: T) => ReactNode }) {
  if (value === null || value === undefined) {
    return (
      <span className="unknown" title="not known">
        —
      </span>
    );
  }
  return <>{show ? show(value) : String(value)}</>;
}

/** A state with its colour and its word: never the colour alone. */
export function State({ state }: { state: string }) {
  return <span className={`state ${stateTone(state)}`}>{state}</span>;
}

/** When a look was taken and how much it says of now (old, stale: shown, but its health is not
 * that of now), or why there is none. */
export function Source({ sample, label }: { sample: Sample | null; label: string }) {
  const seen = useContext(SeenContext);
  const evidence = evidenceOf(sample, seen);
  if (!sample) return <span className="source unknown">{label}: not looked at yet</span>;
  if (sample.error) return <span className="source bad">{label}: {sample.error}</span>;
  const at = `${label} at ${timeOfDay(sample.taken_ms)}`;
  if (evidence === 'old') return <span className="source old">{at}: from before the connection was lost, not current</span>;
  if (evidence === 'stale') return <span className="source old">{at}: {duration((seen.now as number) - sample.taken_ms)} old, not current</span>;
  return <span className="source">{at}</span>;
}

/** The class of a view whose look is not of now: what it shows stays, its colours of health go. */
export const staleClass = (current: boolean) => (current ? '' : ' stale');

/** The confirmation every change of the system goes through: its action waits, with the reason,
 * while the server and its domain are not confirmed on this connection. */
export function Confirm({
  label,
  children,
  act,
  onAct,
  onCancel,
  cancel = 'Cancel',
  busy = false,
  ready = true,
}: {
  label: string;
  children: ReactNode;
  act: string;
  onAct: () => void;
  onCancel: () => void;
  cancel?: string;
  busy?: boolean;
  /** Whether what the change needs is given (a name typed, a reason). */
  ready?: boolean;
}) {
  const waiting = useWaiting();
  return (
    <div className="confirm" role="alertdialog" aria-label={label}>
      {children}
      {waiting && (
        <p className="warning" role="status">
          {waiting}
        </p>
      )}
      <button type="button" className="primary" disabled={busy || !ready || waiting !== null} onClick={onAct}>
        {act}
      </button>
      <button type="button" disabled={busy} onClick={onCancel}>
        {cancel}
      </button>
    </div>
  );
}
