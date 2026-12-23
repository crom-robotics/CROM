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
// comes from.

import type { ReactNode } from 'react';
import type { Sample } from './live';
import { stateTone } from './system';
import { timeOfDay } from './units';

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

/** When a look was taken, or why there is none. */
export function Source({ sample, label }: { sample: Sample | null; label: string }) {
  if (!sample) return <span className="source unknown">{label}: not looked at yet</span>;
  if (sample.error) return <span className="source bad">{label}: {sample.error}</span>;
  return <span className="source">{label} at {timeOfDay(sample.taken_ms)}</span>;
}
