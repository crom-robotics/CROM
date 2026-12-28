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

/** Read or change the source of the CROM domain clock.
 * @module */
// The clock of the domain, from outside (D-125): what `crom clock pin|unpin` and
// `crom fault clock-reset` do. A pin lasts while the daemon of the domain lives.

import { check, lib, taken, text } from './lib.ts';

const pinIt = lib.func('int crom_clock_pin(const char *)');
const pinnedNow = lib.func('int crom_clock_pinned(_Out_ void **)');
const restartIt = lib.func('int crom_clock_restart(_Out_ uint32_t *, _Out_ uint32_t *)');

/** Keeps the clock with `which` ('system', 'sim', 'gazebo' or 'gazebo <world>') while the daemon lives. */
export function pin(which: string): void {
  check(pinIt(text(which, 'the pin')));
}

/** Back to following /clock while a node publishes it. */
export function unpin(): void {
  check(pinIt(null));
}

/** The pin, or null. */
export function pinned(): string | null {
  const out: unknown[] = [null];
  check(pinnedNow(out));
  return out[0] === null ? null : taken(out[0]);
}

/** Starts the time of the domain again, as the system's: the epochs before and after. */
export function restart(): { before: number; after: number } {
  const before: number[] = [0];
  const after: number[] = [0];
  check(restartIt(before, after));
  return { before: before[0]!, after: after[0]! };
}
